// cold shared-interface measurement. recipes stay immutable. all output/scratch
// belongs to the caller. no World, graph rebuild, geometry cooker or allocator
package cooking

import memory "entasis:memory"

import "base:intrinsics"
import "core:math"
import "core:slice"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Fracture_Bond_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Capacity_Missing,
	Work_Exceeded,
	Ambiguous_Geometry,
	Unrepresentable,
}

// a < b are recipe node IDs, not a dense leaf ordinal. normal points a -> b.
// strength = measured area * explicit caller damage-units per unit area
Fracture_Bond :: struct
{
	a, b, cut: i32,
	area, strength: f32,
	centroid, normal: physics.Vector3,
}

Fracture_Bond_Face :: struct
{
	cut, node, face, start, count: i32,
	side: Convex_Plane_Side,
	lower, upper: [2]f64,
}

Fracture_Bond_Layout :: struct
{
	faces, points, polygon_vertices, bonds: int,
	point_offset, polygon_offset, bond_offset, word_count: int,
}

Fracture_Bond_Workspace :: struct
{
	faces: []Fracture_Bond_Face,
	points: [][2]f64,
	polygons: [2][][2]f64,
	bonds: []Fracture_Bond,
}

// optional caller-owned polygons are in asset coordinates and ordered with bonds
Fracture_Bond_Ring :: struct
{
	a, b: i32,
	start, count: int,
}

Fracture_Bond_Ring_Output :: struct
{
	rings: []Fracture_Bond_Ring,
	vertices: []physics.Vector3,
}

Fracture_Bond_Work :: struct
{
	// candidate interval visits (including same-side visits) and polygon edge
	// classifications are bounded separately. a retry restarts this cold pass
	pairs, clip_tests: u64,
}

Fracture_Bond_Report :: struct
{
	status: Fracture_Bond_Status,
	work: Fracture_Bond_Work,
	faces, intersections, vertices: int,
}

Fracture_Bonds :: struct
{
	recipe: ^Cooked_Fracture_Recipe,
	bonds: []Fracture_Bond,
}

// a borrowed indexed geometry view. recipes supply contiguous cuts and complete
// face ancestry. a dependent runtime chain supplies stable cut pointers and
// follows their immediate face provenance to the generating cut
Fracture_Bond_Geometry :: struct
{
	nodes: []Fracture_Recipe_Node,
	steps: []Fracture_Recipe_Step,
	cuts: []Cooked_Cut,
	cut_refs: []^Cooked_Cut,
	excluded_leaf: i32,
}

@(private)
fracture_bond_geometry_cut :: proc "contextless" (geometry: Fracture_Bond_Geometry, cut: int) -> ^Cooked_Cut
{
	if geometry.cut_refs != nil
	{
		return geometry.cut_refs[cut];
	}
	return &geometry.cuts[cut];
}

fracture_bond_geometry_face :: proc "contextless" (
	geometry: Fracture_Bond_Geometry, node_index, face_index: int,
) -> Fracture_Recipe_Face
{
	if geometry.cut_refs == nil
	{
		return geometry.nodes[node_index].faces[face_index];
	}
	node, face: int = node_index, face_index;
	for geometry.nodes[node].parent >= 0
	{
		child: Fracture_Recipe_Node = geometry.nodes[node];
		parent: Fracture_Recipe_Node = geometry.nodes[int(child.parent)];
		side: int = node - int(parent.first_child);
		cut: ^Cooked_Cut = geometry.cut_refs[int(child.created_by)];
		source_face: i32 = cut.provenance.faces[side][face].source_face;
		if source_face < 0
		{
			return {cut=child.created_by, source_face=-1, side=.Front if side == 0 else .Back};
		}
		node = int(child.parent);
		face = int(source_face);
	}
	return {source_face=i32(face), cut=-1};
}

// measurement uses the originating cut local frame, not application plane_id.
// exact retained COM shifts recover its centered coordinates without applying
// and cancelling the common rotation per vertex. native pose rounding is checked
// separately. numerical uncertainty never expands polygon halfspaces
Fracture_Bond_Frame :: struct
{
	origin, normal, u, v: [3]f64,
	asset_origin: physics.Vector3,
	orientation: physics.Quaternion,
	source_node: i32,
	scale, area_scale: f64,
	asset_u, asset_v, asset_normal: [3]f64,
}

fracture_bond_rotate :: proc "contextless" (q: physics.Quaternion, p: [3]f64) -> [3]f64
{
	x, y, z, w: f64 = f64(q.x), f64(q.y), f64(q.z), f64(q.w);
	return {
		(1-2*(y*y+z*z))*p[0] + 2*(x*y-z*w)*p[1] + 2*(x*z+y*w)*p[2],
		2*(x*y+z*w)*p[0] + (1-2*(x*x+z*z))*p[1] + 2*(y*z-x*w)*p[2],
		2*(x*z-y*w)*p[0] + 2*(y*z+x*w)*p[1] + (1-2*(x*x+y*y))*p[2],
	};
}

fracture_bond_frame :: proc "contextless" (geometry: Fracture_Bond_Geometry, cut: int) -> Fracture_Bond_Frame
{
	step: Fracture_Recipe_Step = geometry.steps[cut];
	node: ^Fracture_Recipe_Node = &geometry.nodes[int(step.node)];
	n: [3]f64 = {f64(step.plane.normal.x), f64(step.plane.normal.y), f64(step.plane.normal.z)};
	length: f64 = math.sqrt(convex_clip_dot64(n, n));
	n /= length;
	frame: Fracture_Bond_Frame;
	frame.asset_origin = node.local_pose.position;
	frame.origin = n*(step.plane.offset/length);
	frame.normal = n;
	frame.orientation = node.local_pose.orientation;
	frame.source_node = step.node;
	axis: [3]f64 = {1, 0, 0};
	if abs(frame.normal[1]) <= abs(frame.normal[0]) && abs(frame.normal[1]) <= abs(frame.normal[2])
	{
		axis = {0, 1, 0};
	}
	else if abs(frame.normal[2]) <= abs(frame.normal[0])
	{
		axis = {0, 0, 1};
	}
	frame.u = convex_clip_cross64(axis, frame.normal);
	frame.u /= math.sqrt(convex_clip_dot64(frame.u, frame.u));
	frame.v = convex_clip_cross64(frame.normal, frame.u);
	// only the originating cap's points are needed for its measurement scale
	originating_cut: ^Cooked_Cut = fracture_bond_geometry_cut(geometry, cut);
	cap: ^Cooked_Cut_Half = &originating_cut.front;
	for vertex: int = 0; vertex < int(cap.cooked.hull.point_count); vertex += 1
	{
		p: physics.Vector3 = simulation.convex_hull_get_point(&cap.cooked.hull, vertex);
		frame.scale = max(frame.scale, max(abs(f64(p.x)), max(abs(f64(p.y)), abs(f64(p.z)))));
	}
	frame.asset_u = fracture_bond_rotate(frame.orientation, frame.u);
	frame.asset_v = fracture_bond_rotate(frame.orientation, frame.v);
	frame.asset_normal = convex_clip_cross64(frame.asset_u, frame.asset_v);
	jacobian: f64 = math.sqrt(convex_clip_dot64(frame.asset_normal, frame.asset_normal));
	frame.asset_normal /= jacobian;
	frame.area_scale = frame.scale*frame.scale*jacobian;
	return frame;
}

// count exact cap incidences only. original external faces and independent roots
// contribute no candidates. integer capacity checks precede narrowing/offsets
fracture_bonds_layout :: proc "contextless" (
	recipe: ^Cooked_Fracture_Recipe, bond_capacity: int,
) -> (Fracture_Bond_Layout, Fracture_Bond_Status)
{
	if recipe == nil || recipe.state != .Ready
	{
		return {}, .Invalid_Argument;
	}
	return fracture_bond_geometry_layout({nodes=recipe.nodes, steps=recipe.steps, cuts=recipe.cuts, excluded_leaf=-1}, bond_capacity);
}

fracture_bond_geometry_layout :: proc "contextless" (
	geometry: Fracture_Bond_Geometry, bond_capacity: int,
) -> (Fracture_Bond_Layout, Fracture_Bond_Status)
{
	if bond_capacity < 0
	{
		return {}, .Invalid_Argument;
	}
	span: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if bond_capacity > span / size_of(Fracture_Bond)
	{
		return {}, .Capacity_Missing;
	}
	layout: Fracture_Bond_Layout = {bonds=bond_capacity};
	for node, node_index in geometry.nodes
	{
		if node.first_child != -1 || node_index == int(geometry.excluded_leaf)
		{
			continue;
		}
		for index: int = 0; index < int(node.hull.face_start_indices.length); index += 1
		{
			face: Fracture_Recipe_Face = fracture_bond_geometry_face(geometry, node_index, index);
			if face.cut < 0
			{
				continue;
			}
			end: i32 = node.hull.face_vertex_indices.length;
			if index+1 < int(node.hull.face_start_indices.length)
			{
				end = node.hull.face_start_indices.memory[index+1];
			}
			count: int = int(end-node.hull.face_start_indices.memory[index]);
			if layout.faces == span / size_of(Fracture_Bond_Face) || count > span/16-layout.points
			{
				return {}, .Capacity_Missing;
			}
			layout.faces += 1;
			layout.points += count;
			layout.polygon_vertices = max(layout.polygon_vertices, 2*count);
		}
	}
	layout.point_offset = layout.faces*size_of(Fracture_Bond_Face);
	layout.polygon_offset = layout.point_offset+layout.points*16;
	layout.bond_offset = layout.polygon_offset+2*layout.polygon_vertices*16;
	bytes: int = layout.bond_offset+bond_capacity*size_of(Fracture_Bond);
	if bytes > span-7
	{
		return {}, .Capacity_Missing;
	}
	layout.word_count = (bytes+7)/8;
	return layout, .Ok;
}

fracture_bonds_bind :: proc "contextless" (
	recipe: ^Cooked_Fracture_Recipe, bond_capacity: int, backing: []u64,
) -> (Fracture_Bond_Workspace, Fracture_Bond_Status)
{
	layout: Fracture_Bond_Layout;
	status: Fracture_Bond_Status;
	layout, status = fracture_bonds_layout(recipe, bond_capacity);
	if status != .Ok
	{
		return {}, status;
	}
	return fracture_bond_geometry_bind(layout, backing);
}

fracture_bond_geometry_bind :: proc "contextless" (
	layout: Fracture_Bond_Layout, backing: []u64,
) -> (Fracture_Bond_Workspace, Fracture_Bond_Status)
{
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
		faces=([^]Fracture_Bond_Face)(bytes)[:layout.faces],
		points=([^][2]f64)(&bytes[layout.point_offset])[:layout.points],
		polygons={
			([^][2]f64)(&bytes[layout.polygon_offset])[:layout.polygon_vertices],
			([^][2]f64)(&bytes[layout.polygon_offset+layout.polygon_vertices*16])[:layout.polygon_vertices],
		},
		bonds=([^]Fracture_Bond)(&bytes[layout.bond_offset])[:layout.bonds],
	}, .Ok;
}

fracture_bond_face_order :: proc (a, b: Fracture_Bond_Face) -> slice.Ordering
{
	if a.cut < b.cut
	{
		return .Less;
	}
	if a.cut > b.cut
	{
		return .Greater;
	}
	if a.lower[0] < b.lower[0]
	{
		return .Less;
	}
	if a.lower[0] > b.lower[0]
	{
		return .Greater;
	}
	if a.node < b.node
	{
		return .Less;
	}
	if a.node > b.node
	{
		return .Greater;
	}
	return .Equal;
}

fracture_bond_pair_order :: proc (a, b: Fracture_Bond) -> slice.Ordering
{
	if a.a < b.a || (a.a == b.a && a.b < b.b)
	{
		return .Less;
	}
	if a.a > b.a || (a.a == b.a && a.b > b.b)
	{
		return .Greater;
	}
	return .Equal;
}

fracture_bond_ring_order :: proc (a, b: Fracture_Bond_Ring) -> slice.Ordering
{
	if a.a < b.a || (a.a == b.a && a.b < b.b)
	{
		return .Less;
	}
	if a.a > b.a || (a.a == b.a && a.b > b.b)
	{
		return .Greater;
	}
	return .Equal;
}

fracture_bond_cross :: proc "contextless" (a, b: [2]f64) -> f64
{
	return a[0]*b[1]-a[1]*b[0];
}

// sources are already validated recipe convex faces. this is 2D intersection
// of surviving shared regions, not another 3D hull/cutting implementation.
// no epsilon-expanded inside test: a gap is not turned into positive overlap
fracture_bond_intersect :: proc "contextless" (
	a, b: [][2]f64, scratch: [2][][2]f64, work: ^Fracture_Bond_Work, limit: Fracture_Bond_Work,
) -> ([][2]f64, Fracture_Bond_Status)
{
	intrinsics.mem_copy_non_overlapping(raw_data(scratch[0]), raw_data(a), len(a) * size_of((a)[0]));
	count, source: int = len(a), 0;
	for edge: int = 0; edge < len(b); edge += 1
	{
		if count < 3
		{
			return nil, .Ok;
		}
		next: int = edge+1;
		if next == len(b)
		{
			next = 0;
		}
		origin, tangent: [2]f64 = b[edge], b[next]-b[edge];
		if tangent[0] == 0 && tangent[1] == 0
		{
			continue;
		}
		if u64(count) > limit.clip_tests-work.clip_tests
		{
			return nil, .Work_Exceeded;
		}
		work.clip_tests += u64(count);
		output: int;
		previous: [2]f64 = scratch[source][count-1];
		d0: f64 = fracture_bond_cross(tangent, previous-origin);
		for vertex: int = 0; vertex < count; vertex += 1
		{
			current: [2]f64 = scratch[source][vertex];
			d1: f64 = fracture_bond_cross(tangent, current-origin);
			candidates: [2][2]f64;
			n: int;
			if (d0 < 0 && d1 >= 0) || (d1 < 0 && d0 >= 0)
			{
				candidates[n] = previous+(current-previous)*(d0/(d0-d1));
				n += 1;
			}
			if d1 >= 0
			{
				candidates[n] = current;
				n += 1;
			}
			for index: int = 0; index < n; index += 1
			{
				if output > 0 && scratch[1-source][output-1] == candidates[index]
				{
					continue;
				}
				if output == len(scratch[1-source])
				{
					return nil, .Capacity_Missing;
				}
				scratch[1-source][output] = candidates[index];
				output += 1;
			}
			previous = current;
			d0 = d1;
		}
		if output > 1 && scratch[1-source][0] == scratch[1-source][output-1]
		{
			output -= 1;
		}
		count = output;
		source = 1-source;
	}
	return scratch[source][:count], .Ok;
}

fracture_bond_measure :: proc "contextless" (points: [][2]f64) -> (f64, [2]f64, f64)
{
	if len(points) < 3
	{
		return 0, {}, 0;
	}
	area2, perimeter: f64;
	moment: [2]f64;
	for index: int = 1; index+1 < len(points); index += 1
	{
		a, b: [2]f64 = points[index]-points[0], points[index+1]-points[0];
		weight: f64 = fracture_bond_cross(a, b);
		area2 += weight;
		moment += (a+b)*weight;
	}
	previous: [2]f64 = points[len(points)-1];
	for point in points
	{
		d: [2]f64 = point-previous;
		perimeter += math.sqrt(d[0]*d[0]+d[1]*d[1]);
		previous = point;
	}
	if area2 == 0
	{
		return 0, {}, perimeter;
	}
	return area2*0.5, points[0]+moment/(3*area2), perimeter;
}

// success publishes the complete prefix only. any attempt, including a failed
// retry, invalidates older workspace views. backing is exclusive/disjoint from
// the frozen recipe and other readers. no allocation occurs in this operation
fracture_bonds_prepare :: proc (
	recipe: ^Cooked_Fracture_Recipe, strength_per_area: f32,
	workspace: ^Fracture_Bond_Workspace, limit: Fracture_Bond_Work,
	rings: Fracture_Bond_Ring_Output = {},
) -> (Fracture_Bonds, Fracture_Bond_Report)
{
	if recipe == nil || recipe.state != .Ready
	{
		return {}, {status=.Invalid_Argument};
	}
	geometry: Fracture_Bond_Geometry = {nodes=recipe.nodes, steps=recipe.steps, cuts=recipe.cuts, excluded_leaf=-1};
	bonds: []Fracture_Bond;
	report: Fracture_Bond_Report;
	bonds, report = fracture_bond_geometry_prepare(geometry, strength_per_area, workspace, limit, rings);
	if report.status != .Ok
	{
		return {}, report;
	}
	return {recipe=recipe, bonds=bonds}, report;
}

fracture_bond_geometry_prepare :: proc (
	geometry: Fracture_Bond_Geometry, strength_per_area: f32,
	workspace: ^Fracture_Bond_Workspace, limit: Fracture_Bond_Work,
	rings: Fracture_Bond_Ring_Output = {},
) -> ([]Fracture_Bond, Fracture_Bond_Report)
{
	if workspace == nil || !(strength_per_area > 0 && strength_per_area <= math.F32_MAX)
	{
		return nil, {status=.Invalid_Argument};
	}
	layout: Fracture_Bond_Layout;
	status: Fracture_Bond_Status;
	layout, status = fracture_bond_geometry_layout(geometry, len(workspace.bonds));
	if status != .Ok
	{
		return nil, {status=status};
	}
	if len(workspace.faces) < layout.faces || len(workspace.points) < layout.points ||
		len(workspace.polygons[0]) < layout.polygon_vertices || len(workspace.polygons[1]) < layout.polygon_vertices
	{
		return nil, {status=.Capacity_Missing};
	}
	count, start: int;
	for node, node_index in geometry.nodes
	{
		if node.first_child != -1 || node_index == int(geometry.excluded_leaf)
		{
			continue;
		}
		for index: int = 0; index < int(node.hull.face_start_indices.length); index += 1
		{
			face: Fracture_Recipe_Face = fracture_bond_geometry_face(geometry, node_index, index);
			if face.cut < 0
			{
				continue;
			}
			end: i32 = node.hull.face_vertex_indices.length;
			if index+1 < int(node.hull.face_start_indices.length)
			{
				end = node.hull.face_start_indices.memory[index+1];
			}
			n: int = int(end-node.hull.face_start_indices.memory[index]);
			workspace.faces[count] = {cut=face.cut, node=i32(node_index), face=i32(index), start=i32(start), count=i32(n), side=face.side};
			count += 1;
			start += n;
		}
	}
	faces: []Fracture_Bond_Face = workspace.faces[:count];
	// first sort groups by cut. lower is zero until projection, so this pass
	// orders node IDs. the second pass uses the measured X interval for sweep
	slice.sort_by_cmp(faces, fracture_bond_face_order);
	report: Fracture_Bond_Report = {faces=count};
	cut: i32 = -1;
	frame: Fracture_Bond_Frame;
	for &face in faces
	{
		if face.cut != cut
		{
			cut = face.cut;
			frame = fracture_bond_frame(geometry, int(cut));
		}
		node: ^Fracture_Recipe_Node = &geometry.nodes[int(face.node)];
		// the fracture recipe never rotates a descendant relative to its root. recover the
		// preserved COM translation chain in the originating cut's axes. this
		// avoids fictitious sliver overlaps from subtracting rounded World poses
		origin: [3]f64;
		ancestor: i32 = face.node;
		for ancestor != frame.source_node
		{
			child: ^Fracture_Recipe_Node = &geometry.nodes[int(ancestor)];
			parent: ^Fracture_Recipe_Node = &geometry.nodes[int(child.parent)];
			child_cut: ^Cooked_Cut = fracture_bond_geometry_cut(geometry, int(child.created_by));
			half: ^Cooked_Cut_Half = &child_cut.front if ancestor == parent.first_child else &child_cut.back;
			origin += [3]f64{f64(half.cooked.center.x), f64(half.cooked.center.y), f64(half.cooked.center.z)};
			ancestor = child.parent;
		}
		expected_delta: [3]f64 = fracture_bond_rotate(frame.orientation, origin);
		actual_delta: [3]f64 = {
			f64(node.local_pose.position.x)-f64(frame.asset_origin.x),
			f64(node.local_pose.position.y)-f64(frame.asset_origin.y),
			f64(node.local_pose.position.z)-f64(frame.asset_origin.z),
		};
		for axis: int = 0; axis < 3; axis += 1
		{
			if !(abs(expected_delta[axis]-actual_delta[axis])/frame.scale <= 64*math.F32_EPSILON)
			{
				report.status = .Ambiguous_Geometry;
				return nil, report;
			}
		}
		origin -= frame.origin;
		face.lower = {math.F64_MAX, math.F64_MAX};
		face.upper = {-math.F64_MAX, -math.F64_MAX};
		points: [][2]f64 = workspace.points[int(face.start):int(face.start+face.count)];
		index_start: int = int(node.hull.face_start_indices.memory[int(face.face)]);
		for &point, index in points
		{
			p: physics.Vector3 = simulation.convex_hull_get_point(node.hull, int(node.hull.face_vertex_indices.memory[index_start+index]));
			local: [3]f64 = (origin+[3]f64{f64(p.x), f64(p.y), f64(p.z)})/frame.scale;
			// recentered f32 outputs may not be exactly coplanar in f64. measure
			// on the original plane only within its bounded float uncertainty
			if !(abs(convex_clip_dot64(local, frame.normal)) <= 64*math.F32_EPSILON)
			{
				report.status = .Ambiguous_Geometry;
				return nil, report;
			}
			point = {convex_clip_dot64(local, frame.u), convex_clip_dot64(local, frame.v)};
			for axis: int = 0; axis < 2; axis += 1
			{
				face.lower[axis] = min(face.lower[axis], point[axis]);
				face.upper[axis] = max(face.upper[axis], point[axis]);
			}
		}
		area: f64;
		area, _, _ = fracture_bond_measure(points);
		if area < 0
		{
			for index: int = 0; index < len(points)/2; index += 1
			{
				points[index], points[len(points)-1-index] = points[len(points)-1-index], points[index];
			}
		}
		if area == 0
		{
			report.status = .Ambiguous_Geometry;
			return nil, report;
		}
	}
	// choose the interval axis with more endpoint spread within each cut.
	// strips perpendicular to the initial U axis would otherwise all remain
	// active together despite having disjoint V ranges. swap bounds only.
	// polygon coordinates, clipping arithmetic and output normals do not change
	group: int;
	for group < len(faces)
	{
		end: int = group+1;
		lower_min, lower_max: [2]f64 = faces[group].lower, faces[group].lower;
		upper_min, upper_max: [2]f64 = faces[group].upper, faces[group].upper;
		for end < len(faces) && faces[end].cut == faces[group].cut
		{
			for axis: int = 0; axis < 2; axis += 1
			{
				lower_min[axis] = min(lower_min[axis], faces[end].lower[axis]);
				lower_max[axis] = max(lower_max[axis], faces[end].lower[axis]);
				upper_min[axis] = min(upper_min[axis], faces[end].upper[axis]);
				upper_max[axis] = max(upper_max[axis], faces[end].upper[axis]);
			}
			end += 1;
		}
		spread: [2]f64 = (lower_max-lower_min)+(upper_max-upper_min);
		if spread[1] > spread[0]
		{
			for index: int = group; index < end; index += 1
			{
				faces[index].lower[0], faces[index].lower[1] = faces[index].lower[1], faces[index].lower[0];
				faces[index].upper[0], faces[index].upper[1] = faces[index].upper[1], faces[index].upper[0];
			}
		}
		group = end;
	}
	slice.sort_by_cmp(faces, fracture_bond_face_order);
	bond_count: int;
	cut = -1;
	for a, index in faces
	{
		if a.cut != cut
		{
			cut = a.cut;
			frame = fracture_bond_frame(geometry, int(cut));
		}
		for other: int = index+1; other < len(faces); other += 1
		{
			b: Fracture_Bond_Face = faces[other];
			if b.cut != a.cut || b.lower[0] >= a.upper[0]
			{
				break;
			}
			if report.work.pairs == limit.pairs
			{
				report.status = .Work_Exceeded;
				return nil, report;
			}
			report.work.pairs += 1;
			if a.side == b.side || b.lower[1] >= a.upper[1] || b.upper[1] <= a.lower[1]
			{
				continue;
			}
			polygon: [][2]f64;
			polygon, status = fracture_bond_intersect(
				workspace.points[int(a.start):int(a.start+a.count)], workspace.points[int(b.start):int(b.start+b.count)],
				workspace.polygons, &report.work, limit);
			if status != .Ok
			{
				report.status = status;
				return nil, report;
			}
			report.intersections += 1;
			area, perimeter: f64;
			center: [2]f64;
			area, center, perimeter = fracture_bond_measure(polygon);
			if area == 0
			{
				continue;
			}
			// do not invent tiny uncertain bridges or silently remove material.
			// exact edge/point-only contact is zero. positive unresolved area
			// rejects the complete pass for explicit authoring resolution
			if !(area > 32*math.F32_EPSILON*perimeter+128*math.F64_EPSILON)
			{
				report.status = .Ambiguous_Geometry;
				return nil, report;
			}
			if bond_count == len(workspace.bonds)
			{
				report.status = .Capacity_Missing;
				return nil, report;
			}
			area *= frame.area_scale;
			strength: f64 = area*f64(strength_per_area);
			asset_offset: [3]f64 = [3]f64{f64(frame.asset_origin.x), f64(frame.asset_origin.y), f64(frame.asset_origin.z)};
			plane_origin: [3]f64 = fracture_bond_rotate(frame.orientation, frame.origin);
			asset_center: [3]f64 = plane_origin+(frame.asset_u*center[0]+frame.asset_v*center[1])*frame.scale+asset_offset;
			if !(area <= math.F32_MAX && f32(area) > 0 && strength <= math.F32_MAX && f32(strength) > 0) ||
				!(abs(asset_center[0]) <= math.F32_MAX && abs(asset_center[1]) <= math.F32_MAX && abs(asset_center[2]) <= math.F32_MAX)
			{
				report.status = .Unrepresentable;
				return nil, report;
			}
			normal: [3]f64 = frame.asset_normal;
			if a.side == .Front
			{
				normal = -normal;
			}
			a_id, b_id: i32 = a.node, b.node;
			if a_id > b_id
			{
				a_id, b_id = b_id, a_id;
				normal = -normal;
			}
			workspace.bonds[bond_count] = {
				a=a_id, b=b_id, cut=a.cut, area=f32(area), strength=f32(strength),
				centroid={f32(asset_center[0]), f32(asset_center[1]), f32(asset_center[2])},
				normal={f32(normal[0]), f32(normal[1]), f32(normal[2])},
			};
			if rings.rings != nil
			{
				if bond_count == len(rings.rings) || len(polygon) > len(rings.vertices) - report.vertices
				{
					report.status = .Capacity_Missing;
					return nil, report;
				}
				ring_start: int = report.vertices;
				for point in polygon
				{
					value: [3]f64 = plane_origin+(frame.asset_u*point[0]+frame.asset_v*point[1])*frame.scale+asset_offset;
					if !(abs(value[0]) <= math.F32_MAX && abs(value[1]) <= math.F32_MAX && abs(value[2]) <= math.F32_MAX)
					{
						report.status = .Unrepresentable;
						return nil, report;
					}
					narrowed: physics.Vector3 = {f32(value[0]), f32(value[1]), f32(value[2])};
					if report.vertices == ring_start || rings.vertices[report.vertices-1] != narrowed
					{
						rings.vertices[report.vertices] = narrowed;
						report.vertices += 1;
					}
				}
				if report.vertices > ring_start + 1 && rings.vertices[report.vertices-1] == rings.vertices[ring_start]
				{
					report.vertices -= 1;
				}
				if report.vertices - ring_start < 3
				{
					report.status = .Unrepresentable;
					return nil, report;
				}
				rings.rings[bond_count] = {a=a_id, b=b_id, start=ring_start, count=report.vertices-ring_start};
			}
			bond_count += 1;
		}
	}
	bonds: []Fracture_Bond = workspace.bonds[:bond_count];
	slice.sort_by_cmp(bonds, fracture_bond_pair_order);
	for index: int = 1; index < len(bonds); index += 1
	{
		if bonds[index].a == bonds[index-1].a && bonds[index].b == bonds[index-1].b
		{
			report.status = .Ambiguous_Geometry;
			return nil, report;
		}
	}
	if rings.rings != nil
	{
		slice.sort_by_cmp(rings.rings[:bond_count], fracture_bond_ring_order);
	}
	return bonds, report;
}
