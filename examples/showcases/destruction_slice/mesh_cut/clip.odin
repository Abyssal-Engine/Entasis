package mesh_cut

import "core:math"

Plane :: struct
{
	normal: [3]f32,
	offset: f64,
	part: Part,
}

plane_distance :: proc "contextless" (plane: Plane, point: [3]f32) -> f64
{
	return f64(plane.normal.x)*f64(point.x)+f64(plane.normal.y)*f64(point.y)+
		f64(plane.normal.z)*f64(point.z)-plane.offset;
}

cross64 :: proc "contextless" (a, b: [3]f64) -> [3]f64
{
	return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}

vertex_interpolate :: proc "contextless" (a, b: Vertex, distance_a, distance_b: f64) -> (Vertex, Status)
{
	t: f64 = distance_a/(distance_a-distance_b);
	start, end: [3]f32 = a.position, b.position;
	start_distance, end_distance: f64 = distance_a, distance_b;
	// opposite triangle windings must produce identical shared positions
	// authored normal seams retain their own endpoint interpolation
	for axis: int = 0; axis < 3; axis += 1
	{
		if start[axis] < end[axis]
		{
			break;
		}
		if start[axis] > end[axis]
		{
			start, end = end, start;
			start_distance, end_distance = end_distance, start_distance;
			break;
		}
	}
	position_t: f64 = start_distance/(start_distance-end_distance);
	vertex: Vertex;
	normal: [3]f64;
	for axis: int = 0; axis < 3; axis += 1
	{
		vertex.position[axis] = f32(f64(start[axis])+(f64(end[axis])-f64(start[axis]))*position_t);
		normal[axis] = f64(a.normal[axis])+(f64(b.normal[axis])-f64(a.normal[axis]))*t;
	}
	for axis: int = 0; axis < 2; axis += 1
	{

	}
	length: f64 = math.sqrt(normal.x*normal.x+normal.y*normal.y+normal.z*normal.z);
	if !(length > 0)
	{
		return {}, .Invalid_Geometry;
	}
	vertex.normal = {f32(normal.x/length), f32(normal.y/length), f32(normal.z/length)};
	return vertex, .Ok;
}

// one solved plane coordinate prevents off-plane roundoff from giving one
// projected contour corner several distinct original-space point identities
vertex_intersect :: proc "contextless" (a, b: Vertex, distance_a, distance_b: f64, plane: Plane) -> (Vertex, Status)
{
	vertex: Vertex;
	status: Status;
	vertex, status = vertex_interpolate(a, b, distance_a, distance_b);
	if status != .Ok
	{
		return {}, status;
	}
	dominant: int;
	for axis: int = 1; axis < 3; axis += 1
	{
		if abs(plane.normal[axis]) > abs(plane.normal[dominant])
		{
			dominant = axis;
		}
	}
	coordinate: f64 = plane.offset;
	for axis: int = 0; axis < 3; axis += 1
	{
		if axis != dominant
		{
			coordinate -= f64(plane.normal[axis])*f64(vertex.position[axis]);
		}
	}
	vertex.position[dominant] = f32(coordinate/f64(plane.normal[dominant]));
	return vertex, .Ok;
}

triangle_clip :: proc (
	triangle: [3]Vertex, plane: Plane, surface: Surface,
	front, back: ^Builder, contours: ^Contours, part: Part = .Primary, budget: ^Output_Budget = nil
) -> Status
{
	distances: [3]f64;
	positive, negative: int;
	for vertex, index in triangle
	{
		distances[index] = plane_distance(plane, vertex.position);
		if distances[index] > 0
		{
			positive += 1;
		}
		else if distances[index] < 0
		{
			negative += 1;
		}
	}
	status: Status;
	if negative == 0
	{
		status = builder_triangle(front, triangle, surface, part, budget=budget);
		if status != .Ok
		{
			return status;
		}
	}
	if positive == 0
	{
		status = builder_triangle(back, triangle, surface, part, budget=budget);
		if status != .Ok
		{
			return status;
		}
	}
	intersection: [2][3]f32;
	intersection_count: int;
	for index: int = 0; index < 3; index += 1
	{
		next: int = (index+1)%3;
		if distances[index] == 0
		{
			if intersection_count < 2
			{
				intersection[intersection_count] = triangle[index].position;
				intersection_count += 1;
			}
		}
		else if (distances[index] < 0 && distances[next] > 0) || (distances[index] > 0 && distances[next] < 0)
		{
			vertex: Vertex;
			vertex, status = vertex_intersect(triangle[index], triangle[next], distances[index], distances[next], plane);
			if status != .Ok
			{
				return status;
			}
			intersection[intersection_count] = vertex.position;
			intersection_count += 1;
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
		surface_normal: [3]f64 = cross64(
			{f64(b.x)-f64(a.x), f64(b.y)-f64(a.y), f64(b.z)-f64(a.z)},
			{f64(c.x)-f64(a.x), f64(c.y)-f64(a.y), f64(c.z)-f64(a.z)});
		direction: [3]f64 = cross64(surface_normal,
			{f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)});
		projection: f64;
		for axis: int = 0; axis < 3; axis += 1
		{
			projection += (f64(intersection[1][axis])-f64(intersection[0][axis]))*direction[axis];
		}
		if projection < 0
		{
			intersection[0], intersection[1] = intersection[1], intersection[0];
		}
		status = contour_segment(contours, intersection[0], intersection[1], sides, budget=budget);
		if status != .Ok
		{
			return status;
		}
	}
	if positive == 0 || negative == 0
	{
		return .Ok;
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
				polygon[count] = triangle[index];
				count += 1;
			}
			if (distance < 0 && next_distance > 0) || (distance > 0 && next_distance < 0)
			{
				polygon[count], status = vertex_intersect(triangle[index], triangle[next], distances[index], distances[next], plane);
				if status != .Ok
				{
					return status;
				}
				count += 1;
			}
		}
		builder: ^Builder = front if side == 0 else back;
		for index: int = 1; index+1 < count; index += 1
		{
			status = builder_triangle(builder, {polygon[0], polygon[index], polygon[index+1]}, surface, part, budget=budget);
			if status != .Ok
			{
				return status;
			}
		}
	}
	return .Ok;
}

// mesh and plane admission precede all output allocation and source mutation
split :: proc (source: ^Mesh, normal: [3]f32, offset: f64, budget: ^Output_Budget = nil) -> (Mesh, Mesh, Status)
{
	if source == nil || source.ownership == .Empty || len(source.exterior)%3 != 0 || len(source.interior)%3 != 0 ||
		(len(source.parts) != 0 && len(source.parts) != len(source.vertices)) || !(abs(offset) <= math.F64_MAX)
	{
		return {}, {}, .Invalid_Geometry;
	}
	normal_length: f64 = math.sqrt(f64(normal.x)*f64(normal.x)+f64(normal.y)*f64(normal.y)+f64(normal.z)*f64(normal.z));
	if !(normal_length > 0 && normal_length <= math.F64_MAX)
	{
		return {}, {}, .Invalid_Geometry;
	}
	plane: Plane = {normal={f32(f64(normal.x)/normal_length), f32(f64(normal.y)/normal_length),
		f32(f64(normal.z)/normal_length)}, offset=offset/normal_length};
	lower: [3]f32 = {math.F32_MAX, math.F32_MAX, math.F32_MAX};
	upper: [3]f32 = {-math.F32_MAX, -math.F32_MAX, -math.F32_MAX};
	for vertex in source.vertices
	{
		for axis: int = 0; axis < 3; axis += 1
		{
			if !(abs(vertex.position[axis]) <= math.F32_MAX) || !(abs(vertex.normal[axis]) <= math.F32_MAX)
			{
				return {}, {}, .Invalid_Geometry;
			}
			lower[axis], upper[axis] = min(lower[axis], vertex.position[axis]), max(upper[axis], vertex.position[axis]);
		}
	}
	positive, negative: int;
	for indices in ([2][]u32{source.exterior, source.interior})
	{
		for index in indices
		{
			if u64(index) >= u64(len(source.vertices))
			{
				return {}, {}, .Invalid_Geometry;
			}
			distance: f64 = plane_distance(plane, source.vertices[index].position);
			if distance > 0
			{
				positive += 1;
			}
			else if distance < 0
			{
				negative += 1;
			}
		}
		if len(source.parts) > 0
		{
			for triangle: int = 0; triangle < len(indices); triangle += 3
			{
				part: Part = source.parts[indices[triangle]];
				if u8(part) >= u8(len(Part)) || source.parts[indices[triangle+1]] != part ||
					source.parts[indices[triangle+2]] != part
				{
					return {}, {}, .Invalid_Geometry;
				}
			}
		}
	}
	if positive == 0 || negative == 0
	{
		return {}, {}, .No_Cut;
	}
	builders: [2]Builder;
	status: Status;
	contours: [Part]Contours;
	for &contour in contours
	{
		contour.tolerance = f64(max(upper.x-lower.x, upper.y-lower.y, upper.z-lower.z))*8*f64(math.F32_EPSILON);
	}
	defer
	{
		builder_destroy(&builders[0]);
		builder_destroy(&builders[1]);
		for &contour in contours
		{
			contours_destroy(&contour);
		}
	}
	for indices, surface in ([2][]u32{source.exterior, source.interior})
	{
		for index: int = 0; index < len(indices); index += 3
		{
			triangle: [3]Vertex = {source.vertices[indices[index]], source.vertices[indices[index+1]], source.vertices[indices[index+2]]};
			part: Part = source.parts[indices[index]] if len(source.parts) > 0 else .Primary;
			status = triangle_clip(triangle, plane, Surface(surface), &builders[0], &builders[1], &contours[part], part, budget=budget);
			if status != .Ok
			{
				return {}, {}, status;
			}
		}
	}
	for part in Part
	{
		if len(contours[part].segments) == 0
		{
			continue;
		}
		cap_plane: Plane = plane;
		cap_plane.part = part;
		status = contours_cap(&contours[part], cap_plane, &builders[0], &builders[1], budget=budget);
		if status != .Ok
		{
			return {}, {}, status;
		}
	}
	return builder_publish_pair(&builders, budget);
}
