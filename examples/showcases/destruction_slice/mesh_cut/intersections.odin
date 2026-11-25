package mesh_cut

import "base:runtime"

// a crossing divides an existing clipped boundary edge, including an inherited cap
// both output builders receive the same original-space point and interpolated attributes
builder_split_boundary :: proc(builder: ^Builder, a, b, point: [3]f32, budget: ^Output_Budget = nil) -> Status
{
	if point == a || point == b
	{
		return .Ok;
	}
	axis: int;
	for candidate: int = 1; candidate < 3; candidate += 1
	{
		if abs(b[candidate]-a[candidate]) > abs(b[axis]-a[axis])
		{
			axis = candidate;
		}
	}
	t: f64 = (f64(point[axis])-f64(a[axis]))/(f64(b[axis])-f64(a[axis]));
	found: int;
	for surface: int = 0; surface < 2; surface += 1
	{
		count: int = len(builder.exterior) if surface == 0 else len(builder.interior);
		for index: int = 0; index < count; index += 3
		{
			indices: [3]u32;
			for corner: int = 0; corner < 3; corner += 1
			{
				indices[corner] = builder.exterior[index+corner] if surface == 0 else builder.interior[index+corner];
			}
			for edge: int = 0; edge < 3; edge += 1
			{
				next, opposite: int = (edge+1)%3, (edge+2)%3;
				start, end: Vertex = builder.vertices[indices[edge]], builder.vertices[indices[next]];
				if !((start.position == a && end.position == b) || (start.position == b && end.position == a))
				{
					continue;
				}
				parameter: f64 = t if start.position == a else 1-t;
				intersection: Vertex;
				status: Status;
				intersection, status = vertex_interpolate(start, end, parameter, parameter-1);
				if status != .Ok
				{
					return status;
				}
				intersection.position = point;
				third: Vertex = builder.vertices[indices[opposite]];
				part: Part = builder.parts[indices[edge]];
				builder.vertices[indices[edge]] = start;
				builder.vertices[indices[next]] = intersection;
				builder.vertices[indices[opposite]] = third;
				status = builder_triangle(builder, {intersection, end, third}, Surface(surface), part, budget=budget);
				if status != .Ok
				{
					return status;
				}
				found += 1;
				break;
			}
		}
	}
	return .Ok if found > 0 else .Invalid_Geometry;
}

// an anchored sum retains signed regions whose translated shoelace terms cancel
loop_area :: proc "contextless" (projected: [][2]f64, order: []int) -> f64
{
	if len(order) < 3
	{
		return 0;
	}
	area: f64;
	anchor: [2]f64 = projected[order[0]];
	for index: int = 1; index+1 < len(order); index += 1
	{
		area += area2(anchor, projected[order[index]], projected[order[index+1]]);
	}
	return area;
}

// a rotated chart can give an exactly collinear stored triple a tiny determinant
// stored incidence remains authoritative before projected cap topology is filled
contour_stored_incidence :: proc "contextless" (a, b, point: [3]f32) -> Visibility
{
	for axis: int = 0; axis < 3; axis += 1
	{
		if point[axis] < min(a[axis], b[axis]) || point[axis] > max(a[axis], b[axis])
		{
			return .Visible;
		}
	}
	ab: [3]f64 = {f64(b.x)-f64(a.x), f64(b.y)-f64(a.y), f64(b.z)-f64(a.z)};
	ap: [3]f64 = {f64(point.x)-f64(a.x), f64(point.y)-f64(a.y), f64(point.z)-f64(a.z)};
	normal: [3]f64 = cross64(ab, ap);
	return .Blocked if normal.x == 0 && normal.y == 0 && normal.z == 0 else .Visible;
}

// replace every current incidence, including an opposite traversal of a shared edge
// each later split therefore addresses a live subedge in both builders and walks
contours_split_edge :: proc(contours: ^Contours, order: ^[dynamic]int,
	loops: ^[dynamic]Loop, a, b, point: int, front, back: ^Builder, budget: ^Output_Budget = nil) -> Status
{
	error: runtime.Allocator_Error;
	defer if budget != nil && error != nil
	{
		budget.allocation = error;
	}
	if point == a || point == b
	{
		return .Ok;
	}
	status: Status = builder_split_boundary(front, contours.points[a], contours.points[b], contours.points[point], budget=budget);
	if status == .Ok
	{
		status = builder_split_boundary(back, contours.points[a], contours.points[b], contours.points[point], budget=budget);
	}
	if status != .Ok
	{
		return status;
	}
	for loop_index: int = 0; loop_index < len(loops^); loop_index += 1
	{
		loop: Loop = loops^[loop_index];
		incidences: int;
		for slot: int = 0; slot < loop.count; slot += 1
		{
			start, end: int = order^[loop.start+slot], order^[loop.start+(slot+1)%loop.count];
			if (start == a && end == b) || (start == b && end == a)
			{
				incidences += 1;
			}
		}
		if incidences == 0
		{
			continue;
		}
		if loop.count > max(int)-incidences || len(order^) > max(int)-loop.count-incidences
		{
			return .Out_Of_Memory;
		}
		needed: int = len(order^)+loop.count+incidences;
		if needed > cap(order^)
		{
			error = reserve(order, max(needed, cap(order^)*2));
		}
		if error != nil
		{
			return .Out_Of_Memory;
		}
		replacement: Loop = {start=len(order^), count=loop.count+incidences, cap_winding=loop.cap_winding};
		for slot: int = 0; slot < loop.count; slot += 1
		{
			start, end: int = order^[loop.start+slot], order^[loop.start+(slot+1)%loop.count];
			append(order, start);
			if (start == a && end == b) || (start == b && end == a)
			{
				append(order, point);
			}
		}
		loops^[loop_index] = replacement;
	}
	return .Ok;
}

// a repeated canonical vertex separates signed walks before any area is discarded
// two-edge components are exactly opposite retraces and have no cap region
contours_split_walk :: proc(projected: [][2]f64, order: ^[dynamic]int, loops: ^[dynamic]Loop,
	loop_index, first, second: int, budget: ^Output_Budget = nil) -> Status
{
	error: runtime.Allocator_Error;
	defer if budget != nil && error != nil
	{
		budget.allocation = error;
	}
	loop: Loop = loops^[loop_index];
	if len(order^) > max(int)-loop.count
	{
		return .Out_Of_Memory;
	}
	needed: int = len(order^)+loop.count;
	if needed > cap(order^)
	{
		error = reserve(order, max(needed, cap(order^)*2));
	}
	if error == nil && len(loops^) == cap(loops^)
	{
		error = reserve(loops, max(1, cap(loops^)*2));
	}
	if error != nil
	{
		return .Out_Of_Memory;
	}
	left: Loop = {start=len(order^), count=second-first};
	for slot: int = first; slot < second; slot += 1
	{
		append(order, order^[loop.start+slot]);
	}
	right: Loop = {start=len(order^), count=loop.count-left.count};
	for slot: int = second; slot < loop.count+first; slot += 1
	{
		append(order, order^[loop.start+slot%loop.count]);
	}
	left.area = loop_area(projected, order^[left.start:left.start+left.count]);
	right.area = loop_area(projected, order^[right.start:right.start+right.count]);
	left.cap_winding = 1 if left.area > 0 else -1;
	right.cap_winding = 1 if right.area > 0 else -1;
	loops^[loop_index] = left;
	append(loops, right);
	return .Ok;
}

// normalize every current directed walk before decomposition can remove an excursion
// shared edge splits update all incidences before the next pair is examined
contours_normalize_geometry :: proc(contours: ^Contours, projected: ^[dynamic][2]f64,
	order: ^[dynamic]int, loops: ^[dynamic]Loop, u, v: [3]f64, front, back: ^Builder, budget: ^Output_Budget = nil) -> Status
{
	error: runtime.Allocator_Error;
	defer if budget != nil && error != nil
	{
		budget.allocation = error;
	}
	for
	{
		changed: int;
		for loop_index: int = 0; loop_index < len(loops^) && changed == 0; loop_index += 1
		{
			loop: Loop = loops^[loop_index];
			if loop.count < 2
			{
				continue;
			}
			for edge: int = 0; edge < loop.count && changed == 0; edge += 1
			{
				a_id, b_id: int = order^[loop.start+edge], order^[loop.start+(edge+1)%loop.count];
				a, b: [2]f64 = projected^[a_id], projected^[b_id];
				for other_loop_index: int = loop_index; other_loop_index < len(loops^) && changed == 0; other_loop_index += 1
				{
					other_loop: Loop = loops^[other_loop_index];
					if other_loop.count < 2
					{
						continue;
					}
					first_other: int = edge+1 if other_loop_index == loop_index else 0;
					for other: int = first_other; other < other_loop.count; other += 1
					{
						end: int = (other+1)%other_loop.count;
						c_id, d_id: int = order^[other_loop.start+other], order^[other_loop.start+end];
						c, d: [2]f64 = projected^[c_id], projected^[d_id];
						start_id, end_id, point_id: int = -1, -1, -1;
						for incidence in ([4][3]int{{a_id, b_id, c_id}, {a_id, b_id, d_id},
							{c_id, d_id, a_id}, {c_id, d_id, b_id}})
						{
							if incidence[2] != incidence[0] && incidence[2] != incidence[1] &&
								(point_on_segment(projected^[incidence[0]], projected^[incidence[1]], projected^[incidence[2]], 0) == .Blocked ||
								contour_stored_incidence(contours.points[incidence[0]], contours.points[incidence[1]], contours.points[incidence[2]]) == .Blocked)
							{
								start_id, end_id, point_id = incidence[0], incidence[1], incidence[2];
								break;
							}
						}
						if point_id >= 0
						{
							status: Status = contours_split_edge(contours, order, loops, start_id, end_id, point_id, front, back, budget=budget);
							if status != .Ok
							{
								return status;
							}
							changed = 1;
							break;
						}
						r, s: [2]f64 = b-a, d-c;
						denominator: f64 = r.x*s.y-r.y*s.x;
						if denominator == 0
						{
							continue;
						}
						delta: [2]f64 = c-a;
						parameter: f64 = (delta.x*s.y-delta.y*s.x)/denominator;
						other_parameter: f64 = (delta.x*r.y-delta.y*r.x)/denominator;
						if !(parameter > 0 && parameter < 1 && other_parameter > 0 && other_parameter < 1)
						{
							continue;
						}
						point: [3]f32;
						for axis: int = 0; axis < 3; axis += 1
						{
							point[axis] = f32(f64(contours.points[a_id][axis])+
								(f64(contours.points[b_id][axis])-f64(contours.points[a_id][axis]))*parameter);
						}
						status: Status;
						point_id, status = contour_point(contours, point, budget=budget);
						if status != .Ok
						{
							return status;
						}
						if (point_id == a_id || point_id == b_id) && (point_id == c_id || point_id == d_id)
						{
							continue;
						}
						if len(contours.points) > cap(projected^)
						{
							error = reserve(projected, max(len(contours.points), cap(projected^)*2));
						}
						if error != nil
						{
							return .Out_Of_Memory;
						}
						resize(projected, len(contours.points));
						projected^[point_id] = {f64(point.x)*u.x+f64(point.y)*u.y+f64(point.z)*u.z,
							f64(point.x)*v.x+f64(point.y)*v.y+f64(point.z)*v.z};
						status = contours_split_edge(contours, order, loops, a_id, b_id, point_id, front, back, budget=budget);
						if status == .Ok
						{
							status = contours_split_edge(contours, order, loops, c_id, d_id, point_id, front, back, budget=budget);
						}
						if status != .Ok
						{
							return status;
						}
						changed = 1;
						break;
					}
				}
			}
		}
		if changed == 0
		{
			return .Ok;
		}
	}
}

// stored f32 identity and complete common subdivision precede signed decomposition
contours_arrange :: proc(contours: ^Contours, projected: ^[dynamic][2]f64,
	order: ^[dynamic]int, loops: ^[dynamic]Loop, u, v: [3]f64, front, back: ^Builder, budget: ^Output_Budget = nil) -> Status
{
	// only zero-length incidences are removed before geometry normalization
	for &loop in loops^
	{
		written: int;
		for slot: int = 0; slot < loop.count; slot += 1
		{
			point: int = order^[loop.start+slot];
			if written == 0 || order^[loop.start+written-1] != point
			{
				order^[loop.start+written], written = point, written+1;
			}
		}
		if written > 1 && order^[loop.start] == order^[loop.start+written-1]
		{
			written -= 1;
		}
		loop.count = written;
	}
	status: Status = contours_normalize_geometry(contours, projected, order, loops, u, v, front, back, budget=budget);
	if status != .Ok
	{
		return status;
	}
	loop_index: int;
	for loop_index < len(loops^)
	{
		loop: Loop = loops^[loop_index];
		if loop.count < 3
		{
			for index: int = loop_index; index+1 < len(loops^); index += 1
			{
				loops^[index] = loops^[index+1];
			}
			resize(loops, len(loops^)-1);
			continue;
		}
		first, second: int = -1, -1;
		for slot: int = 0; slot < loop.count && first < 0; slot += 1
		{
			for other: int = slot+1; other < loop.count; other += 1
			{
				if order^[loop.start+slot] == order^[loop.start+other]
				{
					first, second = slot, other;
					break;
				}
			}
		}
		if first >= 0
		{
			status = contours_split_walk(projected^[:], order, loops, loop_index, first, second, budget=budget);
			if status != .Ok
			{
				return status;
			}
			continue;
		}
		loop.area = loop_area(projected^[:], order^[loop.start:loop.start+loop.count]);
		if loop.area == 0
		{
			return .Invalid_Geometry;
		}
		loops^[loop_index] = loop;
		loop_index += 1;
	}
	return .Ok;
}
