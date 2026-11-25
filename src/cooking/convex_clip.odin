// bounded local-space convex cutting preparation. no World or allocator owner
package cooking

import memory "entasis:memory"

import "core:math"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Convex_Clip_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Invalid_Hull,
	Invalid_Plane,
	Capacity_Missing,
	Numerical_Failure,
	Ambiguous_Cut,
}

Convex_Plane_Side :: enum i8
{
	Back = -1,
	On_Plane = 0,
	Front = 1,
}

Convex_Cut_Kind :: enum u8
{
	Unspecified,
	Split,
	Front,
	Back,
	Coplanar,
}

// local equation dot(normal, point) = offset. normal need not be unit length.
// f64 offset avoids narrowing a local plane's scalar before normalization
Convex_Clip_Plane :: struct
{
	normal: physics.Vector3,
	offset: f64,
}

Convex_Clip_Intersection :: struct
{
	position: physics.Vector3,
	edge: i32,
}

Convex_Clip_Layout :: struct
{
	sides, edge_intersections, intersections, word_count: int,
}

// bind once for actual worker capacity. disjoint scratch per concurrent cut.
// the topology can be shared read-only. a prepare call invalidates prior views
// into this workspace, including when that new attempt fails. only a successful
// result publishes lengths. capacity failure never publishes a partial cut
Convex_Clip_Workspace :: struct
{
	distances: []f64,
	sides: []Convex_Plane_Side,
	edge_intersections: []i32,
	intersections: []Convex_Clip_Intersection,
}

Convex_Clip_Result :: struct
{
	kind: Convex_Cut_Kind,
	topology: ^Convex_Clip_Topology,
	normal: [3]f64,
	local_offset, tolerance: f64,
	distances: []f64,
	sides: []Convex_Plane_Side,
	edge_intersections: []i32,
	intersections: []Convex_Clip_Intersection,
}

convex_clip_storage_layout :: proc "contextless" (
	vertex_capacity, edge_capacity, intersection_capacity: int,
) -> (Convex_Clip_Layout, Convex_Clip_Status)
{
	if vertex_capacity < 0 || edge_capacity < 0 || intersection_capacity < 0
	{
		return {}, .Invalid_Argument;
	}
	maximum_bytes: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if vertex_capacity > (maximum_bytes - 7) / (size_of(f64) + size_of(Convex_Plane_Side)) ||
		edge_capacity > maximum_bytes / size_of(i32) ||
		intersection_capacity > maximum_bytes / size_of(Convex_Clip_Intersection)
	{
		return {}, .Capacity_Missing;
	}
	layout: Convex_Clip_Layout;
	layout.sides = vertex_capacity * size_of(f64);
	layout.edge_intersections = (layout.sides + vertex_capacity * size_of(Convex_Plane_Side) + 3) & ~int(3);
	layout.intersections = layout.edge_intersections + edge_capacity * size_of(i32);
	byte_count: int = layout.intersections + intersection_capacity * size_of(Convex_Clip_Intersection);
	if byte_count > maximum_bytes
	{
		return {}, .Capacity_Missing;
	}
	layout.word_count = (byte_count + 7) >> 3;
	return layout, .Ok;
}

Convex_Split_Workspace_Layout :: struct
{
	points_per_half, faces_per_half, indices_per_half: int,
	topology_words, clip_words, halves_words: int,
}

// bound the three clipping workspaces from source counts before reading geometry
convex_split_workspace_layout :: proc "contextless" (
	points, faces, indices: int,
) -> (Convex_Split_Workspace_Layout, Convex_Clip_Status)
{
	if points < 4 || faces < 4 || indices < 12 || (indices & 1) != 0
	{
		return {}, .Invalid_Argument;
	}
	span: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if points > span / 64 || faces > span / 64 || indices > span / 64
	{
		return {}, .Capacity_Missing;
	}
	edges: int = indices / 2;
	half_points, half_faces: int = points + edges, faces + 1;
	half_indices: int = 2 * indices + half_points;
	topology: Convex_Clip_Topology_Layout;
	clip: Convex_Clip_Layout;
	halves: Convex_Clip_Halves_Layout;
	topology_status, clip_status, halves_status: Convex_Clip_Status;
	topology, topology_status = convex_clip_topology_layout(indices);
	clip, clip_status = convex_clip_storage_layout(points, edges, edges);
	halves, halves_status = convex_clip_halves_layout(half_points, half_faces, half_indices);
	if topology_status != .Ok || clip_status != .Ok || halves_status != .Ok
	{
		return {}, .Capacity_Missing;
	}
	return {half_points, half_faces, half_indices, topology.word_count, clip.word_count, halves.word_count}, .Ok;
}

convex_clip_workspace_bind :: proc "contextless" (
	backing: []u64, vertex_capacity, edge_capacity, intersection_capacity: int,
) -> (Convex_Clip_Workspace, Convex_Clip_Status)
{
	layout: Convex_Clip_Layout;
	status: Convex_Clip_Status;
	layout, status = convex_clip_storage_layout(vertex_capacity, edge_capacity, intersection_capacity);
	if status != .Ok
	{
		return {}, status;
	}
	if len(backing) < layout.word_count
	{
		return {}, .Capacity_Missing;
	}
	if layout.word_count == 0
	{
		return {}, .Ok;
	}
	bytes: [^]u8 = ([^]u8)(raw_data(backing));
	return {
		distances=([^]f64)(bytes)[:vertex_capacity],
		sides=([^]Convex_Plane_Side)(&bytes[layout.sides])[:vertex_capacity],
		edge_intersections=([^]i32)(&bytes[layout.edge_intersections])[:edge_capacity],
		intersections=([^]Convex_Clip_Intersection)(&bytes[layout.intersections])[:intersection_capacity],
	}, .Ok;
}

@(private)
Convex_Clip_Plane_Frame :: struct
{
	normal: [3]f64,
	offset, tolerance: f64,
}

@(private)
convex_clip_plane_frame :: proc "contextless" (
	plane: Convex_Clip_Plane, origin: [3]f64, scale: f64,
) -> (Convex_Clip_Plane_Frame, Convex_Clip_Status)
{
	if !(abs(plane.normal.x) <= math.F32_MAX) || !(abs(plane.normal.y) <= math.F32_MAX) ||
		!(abs(plane.normal.z) <= math.F32_MAX) || !(abs(plane.offset) <= math.F64_MAX)
	{
		return {}, .Invalid_Plane;
	}
	normal: [3]f64 = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
	length: f64 = math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
	if length == 0
	{
		return {}, .Invalid_Plane;
	}
	normal /= length;
	offset: f64 = plane.offset / length;
	origin_dot: [3]f64 = normal * origin;
	local_offset: f64 = ((offset - origin_dot[0]) - origin_dot[1]) - origin_dot[2];
	tolerance: f64 = 8 * f64(math.F32_EPSILON) * scale +
		16 * math.F64_EPSILON * (abs(offset) + abs(origin_dot[0]) + abs(origin_dot[1]) + abs(origin_dot[2]));
	if !(abs(local_offset) <= math.F64_MAX) || !(abs(tolerance) <= math.F64_MAX)
	{
		return {}, .Invalid_Plane;
	}
	return {normal, local_offset, tolerance}, .Ok;
}

@(private)
convex_clip_plane_side :: proc "contextless" (
	point: physics.Vector3, origin: [3]f64, frame: Convex_Clip_Plane_Frame,
) -> (f64, Convex_Plane_Side)
{
	local: [3]f64 = {f64(point.x) - origin[0], f64(point.y) - origin[1], f64(point.z) - origin[2]};
	normal: [3]f64 = frame.normal;
	distance: f64 = ((normal[0] * local[0] + normal[1] * local[1]) + normal[2] * local[2]) - frame.offset;
	if distance > frame.tolerance
	{
		return distance, .Front;
	}
	if distance < -frame.tolerance
	{
		return distance, .Back;
	}
	return distance, .On_Plane;
}

convex_clip_kind :: proc "contextless" (mask: u8) -> Convex_Cut_Kind
{
	switch mask
	{
		case 1: return .Front;
		case 2: return .Back;
		case 3: return .Split;
		case: return .Coplanar;
	}
}

// classify the face vertices of a validated cooked hull without allocating cut
// workspace. nonsplitting planes do not consume a fracture job
convex_clip_hull_classify :: proc "contextless" (
	source: ^simulation.Convex_Hull, plane: Convex_Clip_Plane,
) -> (Convex_Cut_Kind, Convex_Clip_Status)
{
	origin, scale, status := convex_clip_hull_frame(source);
	if status != .Ok
	{
		return .Unspecified, status;
	}
	frame: Convex_Clip_Plane_Frame;
	frame, status = convex_clip_plane_frame(plane, origin, scale);
	if status != .Ok
	{
		return .Unspecified, status;
	}
	mask: u8;
	for vertex in source.face_vertex_indices.memory[:int(source.face_vertex_indices.length)]
	{
		_, side := convex_clip_plane_side(simulation.convex_hull_get_point(source, int(vertex)), origin, frame);
		switch side
		{
			case .Front: mask |= 1;
			case .Back: mask |= 2;
			case .On_Plane:
		}
		if mask == 3
		{
			break;
		}
	}
	return convex_clip_kind(mask), .Ok;
}

// a successfully emitted raw half was tested at the source scale. its new
// native hull must accept the same cap at the smaller half's own scale
cooked_cut_cap_precision :: proc "contextless" (half: ^Convex_Clip_Polytope) -> Convex_Clip_Status
{
	vertices: []Convex_Clip_Vertex = half.vertices;
	face: Convex_Clip_Face = half.faces[len(half.faces)-1];
	cap: []i32 = half.indices[int(face.start):int(face.start)+int(face.count)];
	anchor: physics.Vector3 = vertices[cap[0]].position;
	lower, upper: [3]f64;
	for vertex in vertices
	{
		point: [3]f64 = convex_clip_relative64(vertex.position, anchor, 1);
		for value, axis in point
		{
			lower[axis], upper[axis] = min(lower[axis], value), max(upper[axis], value);
		}
	}
	extent: [3]f64 = upper - lower;
	tolerance: f64 = 32*f64(math.F32_EPSILON)*max(extent.x, extent.y, extent.z);
	first: [3]f64 = convex_clip_relative64(vertices[cap[1]].position, anchor, 1);
	area: [3]f64;
	for id in cap[2:]
	{
		next: [3]f64 = convex_clip_relative64(vertices[id].position, anchor, 1);
		area += convex_clip_cross64(first, next);
		first = next;
	}
	length: f64 = math.sqrt(convex_clip_dot64(area, area));
	if !(length > 0)
	{
		return .Numerical_Failure;
	}
	normal: [3]f64 = area/length;
	for id in cap
	{
		point: [3]f64 = convex_clip_relative64(vertices[id].position, anchor, 1);
		if abs(convex_clip_dot64(normal, point)) > tolerance
		{
			return .Numerical_Failure;
		}
	}
	return .Ok;
}

// each signed distance is evaluated once in a recentered f64 frame. tolerance
// is 8 f32 eps * local extent, plus 16 f64 eps covering plane-offset cancellation.
// no fast math, approximate reciprocal, clamp, projection or epsilon push is
// used. finite nonzero normals are normalized without modifying the input.
// On_Plane retains the original vertex. no edge intersection is made at an
// On_Plane endpoint. Front/Back/Coplanar are explicit successful non-cuts.
// Split classification uses face-referenced endpoints, not unused support points
convex_clip_prepare :: proc "contextless" (
	topology: ^Convex_Clip_Topology, plane: Convex_Clip_Plane,
	workspace: ^Convex_Clip_Workspace,
) -> (Convex_Clip_Result, Convex_Clip_Status)
{
	if topology == nil || topology.source == nil || workspace == nil
	{
		return {}, .Invalid_Argument;
	}
	frame: Convex_Clip_Plane_Frame;
	status: Convex_Clip_Status;
	frame, status = convex_clip_plane_frame(plane, topology.origin, topology.scale);
	if status != .Ok
	{
		return {}, status;
	}
	normal, origin, local_offset, tolerance := frame.normal, topology.origin, frame.offset, frame.tolerance;
	vertex_count: int = int(topology.source.point_count);
	edge_count: int = len(topology.edges);
	if vertex_count > len(workspace.distances) || vertex_count > len(workspace.sides) ||
		edge_count > len(workspace.edge_intersections)
	{
		return {}, .Capacity_Missing;
	}
	distances: []f64 = workspace.distances[:vertex_count];
	sides: []Convex_Plane_Side = workspace.sides[:vertex_count];
	for index: int = 0; index < vertex_count; index += 1
	{
		point: physics.Vector3 = simulation.convex_hull_get_point(topology.source, index);
		distances[index], sides[index] = convex_clip_plane_side(point, origin, frame);
	}
	crossing_count: int = 0;
	side_mask: u8 = 0;
	for index: int = 0; index < edge_count; index += 1
	{
		edge: Convex_Clip_Edge = topology.edges[index];
		a: Convex_Plane_Side = sides[int(edge.a)];
		b: Convex_Plane_Side = sides[int(edge.b)];
		if a == .Front || b == .Front
		{
			side_mask |= 1;
		}
		if a == .Back || b == .Back
		{
			side_mask |= 2;
		}
		if int(a) * int(b) == -1
		{
			crossing_count += 1;
		}
	}
	if crossing_count > len(workspace.intersections)
	{
		return {}, .Capacity_Missing;
	}
	intersection_count: int = 0;
	for index: int = 0; index < edge_count; index += 1
	{
		edge: Convex_Clip_Edge = topology.edges[index];
		workspace.edge_intersections[index] = -1;
		if int(sides[int(edge.a)]) * int(sides[int(edge.b)]) != -1
		{
			continue;
		}
		da: f64 = distances[int(edge.a)];
		db: f64 = distances[int(edge.b)];
		t: f64 = da / (da - db);
		a: physics.Vector3 = simulation.convex_hull_get_point(topology.source, int(edge.a));
		b: physics.Vector3 = simulation.convex_hull_get_point(topology.source, int(edge.b));
		// f64 differences of f32 endpoints cannot overflow. convex interpolation
		// remains within the endpoint interval, even for maximum-f32 magnitudes
		point: physics.Vector3 = {
			f32(f64(a.x) + (f64(b.x) - f64(a.x)) * t),
			f32(f64(a.y) + (f64(b.y) - f64(a.y)) * t),
			f32(f64(a.z) + (f64(b.z) - f64(a.z)) * t),
		};
		local: [3]f64 = {f64(point.x) - origin[0], f64(point.y) - origin[1], f64(point.z) - origin[2]};
		residual: f64 = ((normal[0] * local[0] + normal[1] * local[1]) + normal[2] * local[2]) - local_offset;
		if !(abs(point.x) <= math.F32_MAX) || !(abs(point.y) <= math.F32_MAX) || !(abs(point.z) <= math.F32_MAX) || abs(residual) > tolerance
		{
			// recenter the source outside this operation rather than increasing a
			// local tolerance to hide f32 representability loss from translation
			return {}, .Numerical_Failure;
		}
		workspace.intersections[intersection_count] = {position=point, edge=i32(index)};
		workspace.edge_intersections[index] = i32(intersection_count);
		intersection_count += 1;
	}
	return {
		kind=convex_clip_kind(side_mask), topology=topology, normal=normal, local_offset=local_offset, tolerance=tolerance,
		distances=distances, sides=sides, edge_intersections=workspace.edge_intersections[:edge_count],
		intersections=workspace.intersections[:intersection_count],
	}, .Ok;
}
