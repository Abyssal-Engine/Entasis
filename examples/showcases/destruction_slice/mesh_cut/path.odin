package mesh_cut

import "core:math"

Path_Point :: struct
{
	u, v: f64,
}

Path_Seam :: struct
{
	position: [3]f32,
	joint_plus_one: uint,
}

// views borrow one caller-owned allocation set for the complete split
Path_Workspace :: struct
{
	points: []Path_Point,
	positions: [][3]f32,
	seams: []Path_Seam,
	cap_indices: []int,
}

Path_Workspace_Counts :: struct
{
	points, positions, seams, cap_indices: int,
}

Path_Frame :: struct
{
	origin, u, v, forward: [3]f64,
	points: []Path_Point,
	seams: []Path_Seam,
	cap_indices: []int,
}

// each triangle/slab adds at most four clipped vertices and two crossings
// for each of at most four fan triangles. source positions contribute at most V
path_workspace_requirements :: proc "contextless" (vertices, triangles, rays: int) -> (Path_Workspace_Counts, Status)
{
	if vertices < 0 || triangles < 0 || rays < 2
	{
		return {}, .Invalid_Geometry;
	}
	if rays > max(int)/size_of(Path_Point) || vertices > max(int)/size_of([3]f32)
	{
		return {}, .Out_Of_Memory;
	}
	counts: Path_Workspace_Counts = {points=rays, positions=vertices};
	// every contour segment has two endpoints. degree and order each need
	// at most eight points per triangle/slab, reused for each cap sector
	if triangles > max(int)/size_of(int)/16/(rays-1)
	{
		return {}, .Out_Of_Memory;
	}
	counts.cap_indices = 16*triangles*(rays-1);
	if rays == 2
	{
		return counts, .Ok;
	}
	if triangles > (max(int)-vertices)/12/(rays-1)
	{
		return {}, .Out_Of_Memory;
	}
	keys: int = vertices+12*triangles*(rays-1);
	if keys == 0
	{
		return counts, .Ok;
	}
	if keys > max(int)/2
	{
		return {}, .Out_Of_Memory;
	}
	counts.seams = 1;
	for counts.seams < keys*2
	{
		if counts.seams > max(int)/2
		{
			return {}, .Out_Of_Memory;
		}
		counts.seams *= 2;
	}
	if counts.seams > max(int)/size_of(Path_Seam)
	{
		return {}, .Out_Of_Memory;
	}
	return counts, .Ok;
}

path_seam_hash :: proc "contextless" (position: [3]f32) -> uint
{
	hash: u64 = 14695981039346656037;
	for value in position
	{
		bits: u32 = 0;
		if value != 0
		{
			bits = transmute(u32)value;
		}
		hash = (hash~u64(bits))*1099511628211;
	}
	hash ~= hash>>33;
	hash *= 0xff51afd7ed558ccd;
	hash ~= hash>>33;
	hash *= 0xc4ceb9fe1a85ec53;
	hash ~= hash>>33;
	return uint(hash);
}

path_seam_joint :: proc "contextless" (frame: ^Path_Frame, position: [3]f32) -> int
{
	if len(frame.seams) == 0
	{
		return -1;
	}
	mask: uint = uint(len(frame.seams)-1);
	slot: uint = path_seam_hash(position)&mask;
	for visited: int = 0; visited < len(frame.seams); visited += 1
	{
		entry: ^Path_Seam = &frame.seams[slot];
		if entry.joint_plus_one == 0
		{
			return -1;
		}
		if entry.position == position
		{
			return int(entry.joint_plus_one-1);
		}
		slot = (slot+1)&mask;
	}
	return -1;
}

path_seam_set :: proc "contextless" (frame: ^Path_Frame, position: [3]f32, joint: int) -> Status
{
	if len(frame.seams) == 0
	{
		return .Out_Of_Memory;
	}
	mask: uint = uint(len(frame.seams)-1);
	slot: uint = path_seam_hash(position)&mask;
	for visited: int = 0; visited < len(frame.seams); visited += 1
	{
		entry: ^Path_Seam = &frame.seams[slot];
		if entry.joint_plus_one == 0 || entry.position == position
		{
			entry.position, entry.joint_plus_one = position, uint(joint)+1;
			return .Ok;
		}
		slot = (slot+1)&mask;
	}
	return .Out_Of_Memory;
}

path_dot :: proc "contextless" (a, b: [3]f64) -> f64
{
	return a.x*b.x+a.y*b.y+a.z*b.z;
}

path_unit :: proc "contextless" (value: [3]f64) -> [3]f64
{
	return value/math.sqrt(path_dot(value, value));
}

path_coordinates :: proc "contextless" (frame: ^Path_Frame, point: [3]f32) -> [3]f64
{
	delta: [3]f64 = {f64(point.x)-frame.origin.x, f64(point.y)-frame.origin.y, f64(point.z)-frame.origin.z};
	return {path_dot(delta, frame.u), path_dot(delta, frame.v), path_dot(delta, frame.forward)};
}

// a monotonic camera-plane axis makes the swept sheet a single-valued graph
path_frame :: proc(origin: [3]f32, rays: [][3]f32, points: []Path_Point) -> (Path_Frame, Status)
{
	if len(rays) < 2
	{
		return {}, .Invalid_Geometry;
	}
	if len(points) < len(rays)
	{
		return {}, .Out_Of_Memory;
	}
	for value in origin
	{
		if !(abs(value) <= math.F32_MAX)
		{
			return {}, .Invalid_Geometry;
		}
	}
	for ray in rays
	{
		for value in ray
		{
			if !(abs(value) <= math.F32_MAX)
			{
				return {}, .Invalid_Geometry;
			}
		}
		if ray == {}
		{
			return {}, .Invalid_Geometry;
		}
	}
	first: [3]f64 = {f64(rays[0].x), f64(rays[0].y), f64(rays[0].z)};
	last: [3]f64 = {f64(rays[len(rays)-1].x), f64(rays[len(rays)-1].y), f64(rays[len(rays)-1].z)};
	forward: [3]f64 = path_unit(first)+path_unit(last);
	if path_dot(forward, forward) == 0
	{
		return {}, .Unsupported_Path;
	}
	forward = path_unit(forward);
	axis: [3]f64;
	least: int;
	for index: int = 1; index < 3; index += 1
	{
		if abs(forward[index]) < abs(forward[least])
		{
			least = index;
		}
	}
	axis[least] = 1;
	u: [3]f64 = path_unit(cross64(axis, forward));
	v: [3]f64 = cross64(forward, u);
	count: int;
	for ray in rays
	{
		direction: [3]f64 = {f64(ray.x), f64(ray.y), f64(ray.z)};
		depth: f64 = path_dot(direction, forward);
		if depth <= 0
		{
			return {}, .Unsupported_Path;
		}
		point: Path_Point = {path_dot(direction, u)/depth, path_dot(direction, v)/depth};
		if count == 0 || points[count-1] != point
		{
			points[count], count = point, count+1;
		}
	}
	if count < 2
	{
		return {}, .Unsupported_Path;
	}
	anchor: f64 = math.atan2(points[1].v-points[0].v, points[1].u-points[0].u);
	lower, upper: f64 = anchor, anchor;
	for index: int = 1; index < count; index += 1
	{
		angle: f64 = math.atan2(points[index].v-points[index-1].v, points[index].u-points[index-1].u);
		for angle-anchor > math.PI
		{
			angle -= 2*math.PI;
		}
		for angle-anchor < -math.PI
		{
			angle += 2*math.PI;
		}
		lower, upper = min(lower, angle), max(upper, angle);
	}
	if upper-lower >= math.PI
	{
		return {}, .Unsupported_Path;
	}
	angle: f64 = (lower+upper)/2;
	graph_u: [3]f64 = u*math.cos(angle)+v*math.sin(angle);
	graph_v: [3]f64 = cross64(forward, graph_u);
	cap_normal: [3]f32 = {f32(graph_v.x), f32(graph_v.y), f32(graph_v.z)};
	graph_v = path_unit({f64(cap_normal.x), f64(cap_normal.y), f64(cap_normal.z)});
	forward = path_unit(forward-graph_v*path_dot(forward, graph_v));
	graph_u = cross64(graph_v, forward);
	count = 0;
	for ray in rays
	{
		direction: [3]f64 = {f64(ray.x), f64(ray.y), f64(ray.z)};
		depth: f64 = path_dot(direction, forward);
		if depth <= 0
		{
			return {}, .Unsupported_Path;
		}
		point: Path_Point = {path_dot(direction, graph_u)/depth, path_dot(direction, graph_v)/depth};
		if count > 0 && points[count-1] == point
		{
			continue;
		}
		if count > 0 && points[count-1].u >= point.u
		{
			return {}, .Unsupported_Path;
		}
		points[count], count = point, count+1;
	}
	return {origin={f64(origin.x), f64(origin.y), f64(origin.z)}, u=graph_u, v=graph_v,
		forward=forward, points=points[:count]}, .Ok;
}

path_segment :: proc "contextless" (frame: ^Path_Frame, coordinate: f64) -> int
{
	lower, upper: int = 0, len(frame.points)-1;
	for lower+1 < upper
	{
		middle: int = (lower+upper)/2;
		if coordinate < frame.points[middle].u
		{
			upper = middle;
		}
		else
		{
			lower = middle;
		}
	}
	return lower;
}

path_coefficients :: proc "contextless" (frame: ^Path_Frame, segment: int) -> (f64, f64)
{
	a, b: Path_Point = frame.points[segment], frame.points[segment+1];
	slope: f64 = (b.v-a.v)/(b.u-a.u);
	return slope, a.v-slope*a.u;
}

path_distance :: proc "contextless" (frame: ^Path_Frame, point: [3]f32) -> f64
{
	coordinate: [3]f64 = path_coordinates(frame, point);
	slope, intercept: f64 = path_coefficients(frame, path_segment(frame, coordinate.x/coordinate.z));
	return coordinate.y-slope*coordinate.x-intercept*coordinate.z;
}

path_surface_position :: proc "contextless" (frame: ^Path_Frame, point: [3]f32) -> [3]f32
{
	coordinate: [3]f64 = path_coordinates(frame, point);
	slope, intercept: f64 = path_coefficients(frame, path_segment(frame, coordinate.x/coordinate.z));
	delta: f64 = slope*coordinate.x+intercept*coordinate.z-coordinate.y;
	return {f32(f64(point.x)+frame.v.x*delta), f32(f64(point.y)+frame.v.y*delta), f32(f64(point.z)+frame.v.z*delta)};
}

path_normal :: proc "contextless" (frame: ^Path_Frame, segment: int) -> [3]f32
{
	slope, intercept: f64 = path_coefficients(frame, segment);
	normal: [3]f64 = path_unit(frame.v-frame.u*slope-frame.forward*intercept);
	return {f32(normal.x), f32(normal.y), f32(normal.z)};
}

path_bound_position :: proc "contextless" (frame: ^Path_Frame, point: [3]f32, bound: f64) -> [3]f32
{
	normal: [3]f64 = frame.u-frame.forward*bound;
	dominant: int;
	for axis: int = 1; axis < 3; axis += 1
	{
		if abs(normal[axis]) > abs(normal[dominant])
		{
			dominant = axis;
		}
	}
	coordinate: f64 = path_dot(normal, frame.origin);
	for axis: int = 0; axis < 3; axis += 1
	{
		if axis != dominant
		{
			coordinate -= normal[axis]*f64(point[axis]);
		}
	}
	result: [3]f32 = point;
	result[dominant] = f32(coordinate/normal[dominant]);
	return result;
}

// both neighboring slabs evaluate and solve the same boundary equation
path_bound_intersection :: proc "contextless" (frame: ^Path_Frame, a, b: Vertex, bound: f64) -> (Vertex, Status)
{
	coordinate_a, coordinate_b: [3]f64 = path_coordinates(frame, a.position), path_coordinates(frame, b.position);
	da, db: f64 = coordinate_a.x-bound*coordinate_a.z, coordinate_b.x-bound*coordinate_b.z;
	if joint: int = path_seam_joint(frame, a.position); joint >= 0
	{
		da = (frame.points[joint].u-bound)*coordinate_a.z;
	}
	if joint: int = path_seam_joint(frame, b.position); joint >= 0
	{
		db = (frame.points[joint].u-bound)*coordinate_b.z;
	}
	vertex: Vertex;
	status: Status;
	vertex, status = vertex_interpolate(a, b, da, db);
	if status != .Ok
	{
		return {}, status;
	}
	vertex.position = path_bound_position(frame, vertex.position, bound);
	return vertex, .Ok;
}

// source vertices within their float32 positional error share one joint identity
// before clipping. all seams receive the same copied position. the source stays immutable
path_source_joint :: proc "contextless" (frame: ^Path_Frame, point: [3]f32, tolerance: f64) -> ([3]f32, int)
{
	delta: [3]f64 = {f64(point.x)-frame.origin.x, f64(point.y)-frame.origin.y, f64(point.z)-frame.origin.z};
	closest: f64 = tolerance;
	joint: int = -1;
	for index: int = 1; index+1 < len(frame.points); index += 1
	{
		normal: [3]f64 = frame.u-frame.forward*frame.points[index].u;
		distance: f64 = abs(path_dot(normal, delta))/math.sqrt(path_dot(normal, normal));
		if distance <= closest
		{
			closest, joint = distance, index;
		}
	}
	if joint >= 0
	{
		return path_bound_position(frame, point, frame.points[joint].u), joint;
	}
	return point, -1;
}

// a rounded point keeps the identity of the ray slab that created it
path_intersection :: proc(frame: ^Path_Frame, a, b: Vertex, da, db: f64) -> (Vertex, Status)
{
	vertex: Vertex;
	status: Status;
	vertex, status = vertex_interpolate(a, b, da, db);
	if status != .Ok
	{
		return {}, status;
	}
	vertex.position = path_surface_position(frame, vertex.position);
	if joint: int = path_seam_joint(frame, a.position); joint >= 0
	{
		if other: int = path_seam_joint(frame, b.position); other == joint
		{
			status = path_seam_set(frame, vertex.position, joint);
			if status != .Ok
			{
				return {}, status;
			}
		}
	}
	return vertex, .Ok;
}

path_slab :: proc(frame: ^Path_Frame, triangle: [3]Vertex, segment: int) -> ([6]Vertex, int, Status)
{
	polygon: [6]Vertex;
	for vertex, index in triangle
	{
		polygon[index] = vertex;
	}
	count: int = 3;
	// each label identifies the original edge entering this polygon vertex,
	// zero identifies a synthetic edge along the previous clipping boundary
	incoming: [6]u8 = {5, 3, 6, 0, 0, 0};
	for side: int = 0; side < 2; side += 1
	{
		if (side == 0 && segment == 0) || (side == 1 && segment+2 == len(frame.points))
		{
			continue;
		}
		bound: f64 = frame.points[segment+side].u;
		clipped: [6]Vertex;
		clipped_incoming: [6]u8;
		written: int;
		for index: int = 0; index < count; index += 1
		{
			next: int = (index+1)%count;
			a: [3]f64 = path_coordinates(frame, polygon[index].position);
			b: [3]f64 = path_coordinates(frame, polygon[next].position);
			da, db: f64 = a.x-bound*a.z, b.x-bound*b.z;
			if joint: int = path_seam_joint(frame, polygon[index].position); joint >= 0
			{
				da = (frame.points[joint].u-bound)*a.z;
			}
			if joint: int = path_seam_joint(frame, polygon[next].position); joint >= 0
			{
				db = (frame.points[joint].u-bound)*b.z;
			}
			if da == 0
			{
				status: Status = path_seam_set(frame, polygon[index].position, segment+side);
				if status != .Ok
				{
					return {}, 0, status;
				}
			}
			if db == 0
			{
				status: Status = path_seam_set(frame, polygon[next].position, segment+side);
				if status != .Ok
				{
					return {}, 0, status;
				}
			}
			if side == 1
			{
				da, db = -da, -db;
			}
			if da >= 0 && (written == 0 || clipped[written-1].position != polygon[index].position)
			{
				label: u8 = incoming[index];
				if da == 0
				{
					previous: int = (index+count-1)%count;
					coordinate: [3]f64 = path_coordinates(frame, polygon[previous].position);
					distance: f64 = coordinate.x-bound*coordinate.z;
					if joint: int = path_seam_joint(frame, polygon[previous].position); joint >= 0
					{
						distance = (frame.points[joint].u-bound)*coordinate.z;
					}
					if side == 1
					{
						distance = -distance;
					}
					if distance < 0
					{
						label = 0;
					}
				}
				clipped_incoming[written] = label;
				clipped[written], written = polygon[index], written+1;
			}
			if (da < 0 && db > 0) || (da > 0 && db < 0)
			{
				vertex: Vertex;
				status: Status;
				edge: u8 = incoming[next];
				source: [2]int;
				switch edge
				{
				case 3: source = {0, 1};
				case 5: source = {0, 2};
				case 6: source = {1, 2};
				case:
					// the previous slab's joint edge stays wholly on one side
					return {}, 0, .Invalid_Geometry;
				}
				// neighboring slabs intersect the same original edge, even after
				// lower clipping has shortened the current polygon's edge
				vertex, status = path_bound_intersection(frame, triangle[source[0]], triangle[source[1]], bound);
				if status != .Ok
				{
					return {}, 0, status;
				}
				status = path_seam_set(frame, vertex.position, segment+side);
				if status != .Ok
				{
					return {}, 0, status;
				}
				if written == 0 || clipped[written-1].position != vertex.position
				{
					clipped_incoming[written] = edge if da > 0 else 0;
					clipped[written], written = vertex, written+1;
				}
			}
		}
		if written > 1 && clipped[0].position == clipped[written-1].position
		{
			clipped_incoming[0] = clipped_incoming[written-1];
			written -= 1;
		}
		polygon, incoming, count = clipped, clipped_incoming, written;
		// a rounded two-point polygon still carries two distinct original edges
		// the next bound can separate their intersections into a nonzero section
		if count == 0
		{
			break;
		}
	}
	return polygon, count, .Ok;
}

// positive depths make homogeneous bound distances the min/max progress test
// closed bounds preserve both neighboring slabs at a shared joint
path_slab_range :: proc "contextless" (frame: ^Path_Frame, triangle: [3]Vertex) -> (int, int)
{
	last: int = len(frame.points)-2;
	if last == 0
	{
		return 0, 0;
	}
	coordinates: [3][3]f64;
	joints: [3]int = {-1, -1, -1};
	for vertex, corner in triangle
	{
		coordinates[corner] = path_coordinates(frame, vertex.position);
		if coordinates[corner].z <= 0
		{
			// source-joint rounding must not narrow a triangle across the camera plane
			return 0, last;
		}
		if joint: int = path_seam_joint(frame, vertex.position); joint >= 0
		{
			joints[corner] = joint;
		}
	}
	lower, upper: int = 0, last;
	for lower < upper
	{
		middle: int = (lower+upper)/2;
		bound: f64 = frame.points[middle+1].u;
		minimum: f64 = math.F64_MAX;
		for coordinate, corner in coordinates
		{
			distance: f64 = coordinate.x-bound*coordinate.z;
			if joints[corner] >= 0
			{
				distance = (frame.points[joints[corner]].u-bound)*coordinate.z;
			}
			minimum = min(minimum, distance);
		}
		if minimum > 0
		{
			lower = middle+1;
		}
		else
		{
			upper = middle;
		}
	}
	first: int = lower;
	upper = last;
	for lower < upper
	{
		middle: int = (lower+upper+1)/2;
		bound: f64 = frame.points[middle].u;
		maximum: f64 = -math.F64_MAX;
		for coordinate, corner in coordinates
		{
			distance: f64 = coordinate.x-bound*coordinate.z;
			if joints[corner] >= 0
			{
				distance = (frame.points[joints[corner]].u-bound)*coordinate.z;
			}
			maximum = max(maximum, distance);
		}
		if maximum < 0
		{
			upper = middle-1;
		}
		else
		{
			lower = middle;
		}
	}
	return first, lower;
}

path_emit_triangle :: proc(builder: ^Builder, triangle: [3]Vertex, surface: Surface, part: Part, budget: ^Output_Budget = nil) -> Status
{
	a, b, c: [3]f32 = triangle[0].position, triangle[1].position, triangle[2].position;
	if cross64({f64(b.x)-f64(a.x), f64(b.y)-f64(a.y), f64(b.z)-f64(a.z)},
		{f64(c.x)-f64(a.x), f64(c.y)-f64(a.y), f64(c.z)-f64(a.z)}) == {}
	{
		return .Ok;
	}
	return builder_triangle(builder, triangle, surface, part, budget=budget);
}

// field distances are shared across slab seams. interpolation retains donor attributes
path_triangle :: proc(frame: ^Path_Frame, triangle: [3]Vertex, surface: Surface,
	front, back: ^Builder, contours: ^Contours, part: Part, budget: ^Output_Budget = nil) -> Status
{
	distances: [3]f64;
	positive, negative: int;
	for vertex, index in triangle
	{
		distances[index] = path_distance(frame, vertex.position);
		if distances[index] > 0
		{
			positive += 1;
		}
		else if distances[index] < 0
		{
			negative += 1;
		}
	}
	intersections: [3]Vertex;
	intersection_count: int;
	for index: int = 0; index < 3; index += 1
	{
		next: int = (index+1)%3;
		if distances[index] == 0
		{
			intersections[intersection_count], intersection_count = triangle[index], intersection_count+1;
		}
		else if (distances[index] < 0 && distances[next] > 0) || (distances[index] > 0 && distances[next] < 0)
		{
			vertex: Vertex;
			status: Status;
			vertex, status = path_intersection(frame, triangle[index], triangle[next], distances[index], distances[next]);
			if status != .Ok
			{
				return status;
			}
			intersections[intersection_count], intersection_count = vertex, intersection_count+1;
		}
	}
	if intersection_count == 2 && positive+negative > 0
	{
		sides: Sides;
		if positive > 0
		{
			sides += {.Front};
		}
		if negative > 0
		{
			sides += {.Back};
		}
		a, b, c: [3]f32 = triangle[0].position, triangle[1].position, triangle[2].position;
		surface_normal: [3]f64 = cross64({f64(b.x)-f64(a.x), f64(b.y)-f64(a.y), f64(b.z)-f64(a.z)},
			{f64(c.x)-f64(a.x), f64(c.y)-f64(a.y), f64(c.z)-f64(a.z)});
		coordinate: [3]f64 = path_coordinates(frame, intersections[0].position);
		normal: [3]f32 = path_normal(frame, path_segment(frame, coordinate.x/coordinate.z));
		direction: [3]f64 = cross64(surface_normal, {f64(normal.x), f64(normal.y), f64(normal.z)});
		delta: [3]f32 = intersections[1].position-intersections[0].position;
		if f64(delta.x)*direction.x+f64(delta.y)*direction.y+f64(delta.z)*direction.z < 0
		{
			intersections[0], intersections[1] = intersections[1], intersections[0];
		}
		status: Status = contour_segment(contours, intersections[0].position, intersections[1].position, sides, budget=budget);
		if status != .Ok
		{
			return status;
		}
	}
	for side: int = 0; side < 2; side += 1
	{
		polygon: [4]Vertex;
		count: int;
		for index: int = 0; index < 3; index += 1
		{
			next: int = (index+1)%3;
			distance: f64 = distances[index] if side == 0 else -distances[index];
			next_distance: f64 = distances[next] if side == 0 else -distances[next];
			if distance >= 0
			{
				polygon[count], count = triangle[index], count+1;
			}
			if (distance < 0 && next_distance > 0) || (distance > 0 && next_distance < 0)
			{
				// find the canonical crossing on this edge, including zero endpoints
				vertex: Vertex;
				status: Status;
				vertex, status = path_intersection(frame, triangle[index], triangle[next], distances[index], distances[next]);
				if status != .Ok
				{
					return status;
				}
				polygon[count], count = vertex, count+1;
			}
		}
		builder: ^Builder = front if side == 0 else back;
		for index: int = 1; index+1 < count; index += 1
		{
			status: Status = path_emit_triangle(builder, {polygon[0], polygon[index], polygon[index+1]}, surface, part, budget=budget);
			if status != .Ok
			{
				return status;
			}
		}
	}
	return .Ok;
}


// rays and geometry share one immutable frame. unsupported reversals and endpoint
// extensions return Unsupported_Path without substituting a straight chord
split_path :: proc(source: ^Mesh, origin: [3]f32, rays: [][3]f32,
	workspace: ^Path_Workspace, budget: ^Output_Budget = nil) -> (Mesh, Mesh, Status)
{
	if source == nil || source.ownership == .Empty || len(source.exterior)%3 != 0 || len(source.interior)%3 != 0 ||
		(len(source.parts) != 0 && len(source.parts) != len(source.vertices))
	{
		return {}, {}, .Invalid_Geometry;
	}
	counts: Path_Workspace_Counts;
	status: Status;
	counts, status = path_workspace_requirements(len(source.vertices), len(source.exterior)/3+len(source.interior)/3, len(rays));
	if status != .Ok
	{
		return {}, {}, status;
	}
	if workspace == nil || len(workspace.points) < counts.points ||
		len(workspace.positions) < counts.positions || len(workspace.seams) < counts.seams ||
		len(workspace.cap_indices) < counts.cap_indices
	{
		return {}, {}, .Out_Of_Memory;
	}
	frame: Path_Frame;
	frame, status = path_frame(origin, rays, workspace.points[:counts.points]);
	if status != .Ok
	{
		return {}, {}, status;
	}
	lower: [3]f32 = {math.F32_MAX, math.F32_MAX, math.F32_MAX};
	upper: [3]f32 = {-math.F32_MAX, -math.F32_MAX, -math.F32_MAX};
	for vertex in source.vertices
	{
		for axis: int = 0; axis < 3; axis += 1
		{
			if !(abs(vertex.position[axis]) <= math.F32_MAX && abs(vertex.normal[axis]) <= math.F32_MAX)
			{
				return {}, {}, .Invalid_Geometry;
			}
			lower[axis], upper[axis] = min(lower[axis], vertex.position[axis]), max(upper[axis], vertex.position[axis]);
		}
		if path_coordinates(&frame, vertex.position).z <= 0
		{
			return {}, {}, .Unsupported_Path;
		}
	}
	frame.seams = workspace.seams[:counts.seams];
	frame.cap_indices = workspace.cap_indices[:counts.cap_indices];
	for &entry in frame.seams
	{
		entry.joint_plus_one = 0;
	}
	positions: [][3]f32 = workspace.positions[:counts.positions];
	positional_error: f64 = f64(max(upper.x-lower.x, upper.y-lower.y, upper.z-lower.z))*8*f64(math.F32_EPSILON);
	for vertex, index in source.vertices
	{
		joint: int;
		positions[index], joint = path_source_joint(&frame, vertex.position, positional_error);
		if joint >= 0
		{
			status = path_seam_set(&frame, positions[index], joint);
			if status != .Ok
			{
				return {}, {}, status;
			}
		}
	}
	builders: [2]Builder;
	contours: [Part]Contours;
	defer
	{
		builder_destroy(&builders[0]);
		builder_destroy(&builders[1]);
		for &contour in contours
		{
			contours_destroy(&contour);
		}
	}
	for &contour in contours
	{
		contour.tolerance = f64(max(upper.x-lower.x, upper.y-lower.y, upper.z-lower.z))*8*f64(math.F32_EPSILON);
	}
	for indices, surface in ([2][]u32{source.exterior, source.interior})
	{
		for index: int = 0; index < len(indices); index += 3
		{
			triangle: [3]Vertex;
			part: Part;
			for corner: int = 0; corner < 3; corner += 1
			{
				vertex: u32 = indices[index+corner];
				if u64(vertex) >= u64(len(source.vertices))
				{
					return {}, {}, .Invalid_Geometry;
				}
				triangle[corner] = source.vertices[vertex];
				triangle[corner].position = positions[vertex];
				if len(source.parts) != 0
				{
					if u8(source.parts[vertex]) >= u8(len(Part)) || (corner > 0 && source.parts[vertex] != part)
					{
						return {}, {}, .Invalid_Geometry;
					}
					part = source.parts[vertex];
				}
			}
			first_segment, last_segment: int = path_slab_range(&frame, triangle);
			for segment: int = first_segment; segment <= last_segment; segment += 1
			{
				polygon: [6]Vertex;
				count: int;
				polygon, count, status = path_slab(&frame, triangle, segment);
				if status != .Ok
				{
					return {}, {}, status;
				}
				for corner: int = 1; corner+1 < count; corner += 1
				{
					status = path_triangle(&frame, {polygon[0], polygon[corner], polygon[corner+1]}, Surface(surface),
						&builders[0], &builders[1], &contours[part], part, budget=budget);
					if status != .Ok
					{
						return {}, {}, status;
					}
				}
			}
		}
	}
	cap_start: int = len(builders[0].interior);
	for part in Part
	{
		for point in contours[part].points
		{
			coordinate: [3]f64 = path_coordinates(&frame, point);
			progress: f64 = coordinate.x/coordinate.z;
			tolerance: f64 = 16*f64(math.F32_EPSILON)*max(1, abs(progress), abs(frame.points[0].u), abs(frame.points[len(frame.points)-1].u));
			if progress < frame.points[0].u-tolerance || progress > frame.points[len(frame.points)-1].u+tolerance
			{
				return {}, {}, .Unsupported_Path;
			}
		}
		status = path_caps(&frame, &contours[part], part, &builders[0], &builders[1], budget=budget);
		if status != .Ok
		{
			return {}, {}, status;
		}
	}
	if len(builders[0].interior) == cap_start
	{
		return {}, {}, .No_Cut;
	}
	return builder_publish_pair(&builders, budget);
}
