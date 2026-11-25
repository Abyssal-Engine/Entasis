package mesh_cut

import "base:runtime"
import "core:math"

Side :: enum u8
{
	Front,
	Back,
}
Sides :: bit_set[Side; u8];

Segment_State :: enum u8
{
	Discarded,
	Retained,
	Used,
}

Segment :: struct
{
	a, b: int,
	sides: Sides,
	state: Segment_State,
}

Contours :: struct
{
	points: [dynamic][3]f32,
	segments: [dynamic]Segment,
	tolerance: f64,
}

Loop :: struct
{
	start, count: int,
	area: f64,
	cap_winding: i8,
}

contours_destroy :: proc (contours: ^Contours)
{
	delete(contours.points);
	delete(contours.segments);
	contours^ = {};
}

// canonical edge intersections share position identity across render seams
// nearby distinct coordinates must remain distinct contour corners
contour_point :: proc (contours: ^Contours, point: [3]f32, budget: ^Output_Budget = nil) -> (int, Status)
{
	for existing, index in contours.points
	{
		if existing == point
		{
			return index, .Ok;
		}
	}
	index: int = len(contours.points);
	error: runtime.Allocator_Error;
	_, error = append(&contours.points, point);
	if budget != nil && error != nil
	{
		budget.allocation = error;
	}
	return index, .Out_Of_Memory if error != nil else .Ok;
}

contour_segment :: proc (contours: ^Contours, start, end: [3]f32, sides: Sides, budget: ^Output_Budget = nil) -> Status
{
	a, b: int;
	status: Status;
	a, status = contour_point(contours, start, budget=budget);
	if status != .Ok
	{
		return status;
	}
	b, status = contour_point(contours, end, budget=budget);
	if status != .Ok
	{
		return status;
	}
	if a == b
	{
		return .Ok;
	}
	for &segment in contours.segments
	{
		if (segment.a == a && segment.b == b) || (segment.a == b && segment.b == a)
		{
			segment.sides += sides;
			return .Ok;
		}
	}
	error: runtime.Allocator_Error;
	_, error = append(&contours.segments, Segment{a=a, b=b, sides=sides});
	if budget != nil && error != nil
	{
		budget.allocation = error;
	}
	return .Out_Of_Memory if error != nil else .Ok;
}

area2 :: proc "contextless" (a, b, c: [2]f64) -> f64
{
	return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);
}

loop_contains :: proc "contextless" (points: [][2]f64, order: []int, loop: Loop, point: [2]f64) -> Side
{
	inside: Side = .Back;
	previous: int = loop.start+loop.count-1;
	for index: int = loop.start; index < loop.start+loop.count; index += 1
	{
		a, b: [2]f64 = points[order[previous]], points[order[index]];
		if (a.y > point.y) != (b.y > point.y)
		{
			if point.x < (b.x-a.x)*(point.y-a.y)/(b.y-a.y)+a.x
			{
				inside = .Front if inside == .Back else .Back;
			}
		}
		previous = index;
	}
	return inside;
}

cap_triangle_points :: proc (points: [3][3]f32, plane: Plane, front, back: ^Builder, budget: ^Output_Budget = nil) -> Status
{
	triangle: [3]Vertex;
	for point, slot in points
	{
		triangle[slot] = {position=point, normal=-plane.normal};
	}
	status: Status = builder_triangle(front, triangle, .Interior, plane.part, budget=budget);
	if status != .Ok
	{
		return status;
	}
	triangle[0], triangle[2] = triangle[2], triangle[0];
	for &vertex in triangle
	{
		vertex.normal = plane.normal;
	}
	return builder_triangle(back, triangle, .Interior, plane.part, budget=budget);
}

cap_triangle :: proc (contours: ^Contours, plane: Plane, a, b, c: int, front, back: ^Builder, budget: ^Output_Budget = nil) -> Status
{
	return cap_triangle_points({contours.points[a], contours.points[b], contours.points[c]}, plane, front, back, budget=budget);
}

Kernel_State :: enum u8
{
	Missing,
	Present,
}

// the rounded stored center must lie strictly inside every oriented edge
// a single winding then proves the fan wedges cover the ring exactly once
loop_kernel :: proc "contextless" (
	contours: ^Contours, projected: [][2]f64, order: []int, loop: Loop, u, v: [3]f64,
) -> ([3]f32, Kernel_State)
{
	sum: [3]f64;
	for index: int = loop.start; index < loop.start+loop.count; index += 1
	{
		point: [3]f32 = contours.points[order[index]];
		sum += [3]f64{f64(point.x), f64(point.y), f64(point.z)};
	}
	center: [3]f32 = {f32(sum.x/f64(loop.count)), f32(sum.y/f64(loop.count)), f32(sum.z/f64(loop.count))};
	point: [2]f64 = {f64(center.x)*u.x+f64(center.y)*u.y+f64(center.z)*u.z,
		f64(center.x)*v.x+f64(center.y)*v.y+f64(center.z)*v.z};
	direction: int = 1 if loop.area > 0 else -1;
	winding: int;
	for index: int = loop.start; index < loop.start+loop.count; index += 1
	{
		next: int = loop.start if index+1 == loop.start+loop.count else index+1;
		a, b: [2]f64 = projected[order[index]], projected[order[next]];
		oriented: f64 = area2(a, b, point);
		if oriented*f64(direction) <= 0
		{
			return {}, .Missing;
		}
		if a.y <= point.y && b.y > point.y && oriented > 0
		{
			winding += 1;
		}
		else if a.y > point.y && b.y <= point.y && oriented < 0
		{
			winding -= 1;
		}
	}
	return center, .Present if winding == direction else .Missing;
}

// ear clipping retains collinear boundary vertices by treating points on an
// ear edge as occupied. this keeps cap boundaries aligned with clipped faces
loop_cap :: proc (
	contours: ^Contours, projected: [][2]f64, order: []int, loop: Loop,
	plane: Plane, u, v: [3]f64, front, back: ^Builder, budget: ^Output_Budget = nil
) -> Status
{
	cap_winding: f64 = f64(loop.cap_winding) if loop.cap_winding != 0 else -1;
	cap_plane: Plane = plane;
	if cap_winding > 0
	{
		cap_plane.normal = -plane.normal;
	}
	center: [3]f32;
	kernel: Kernel_State;
	center, kernel = loop_kernel(contours, projected, order, loop, u, v);
	if kernel == .Present
	{
		for index: int = loop.start; index < loop.start+loop.count; index += 1
		{
			next: int = loop.start if index+1 == loop.start+loop.count else index+1;
			a, b: [3]f32 = contours.points[order[index]], contours.points[order[next]];
			if loop.area*cap_winding < 0
			{
				a, b = b, a;
			}
			status: Status = cap_triangle_points({center, a, b}, cap_plane, front, back, budget=budget);
			if status != .Ok
			{
				return status;
			}
		}
		return .Ok;
	}
	// callers finish hierarchy and bridge selection before consuming this disjoint walk
	remaining: []int = order[loop.start:loop.start+loop.count];
	count: int = loop.count;
	winding: f64 = 1 if loop.area > 0 else -1;
	// positional welding must not widen orientation or containment predicates
	// representable thin ears still own every boundary subdivision
	tolerance: f64 = 0;
	for count > 2
	{
		ear: int = -1;
		for index: int = 0; index < count; index += 1
		{
			previous, next: int = (index+count-1)%count, (index+1)%count;
			a, b, c: [2]f64 = projected[remaining[previous]], projected[remaining[index]], projected[remaining[next]];
			pa, pb, pc: [3]f32 = contours.points[remaining[previous]], contours.points[remaining[index]], contours.points[remaining[next]];
			ab: [3]f64 = {f64(pb.x)-f64(pa.x), f64(pb.y)-f64(pa.y), f64(pb.z)-f64(pa.z)};
			ac: [3]f64 = {f64(pc.x)-f64(pa.x), f64(pc.y)-f64(pa.y), f64(pc.z)-f64(pa.z)};
			normal: [3]f64 = cross64(ab, ac);
			if normal.x == 0 && normal.y == 0 && normal.z == 0
			{
				continue;
			}
			if area2(a, b, c)*winding <= tolerance
			{
				continue;
			}
			if count > 3 && ring_diagonal_visible(projected, remaining[:count], remaining[previous], remaining[next], tolerance) == .Blocked
			{
				continue;
			}
			occupied: int;
			for candidate: int = 0; candidate < count; candidate += 1
			{
				if candidate == previous || candidate == index || candidate == next
				{
					continue;
				}
				if remaining[candidate] == remaining[previous] || remaining[candidate] == remaining[index] ||
					remaining[candidate] == remaining[next]
				{
					continue;
				}
				point: [2]f64 = projected[remaining[candidate]];
				if area2(a, b, point)*winding >= -tolerance && area2(b, c, point)*winding >= -tolerance &&
					area2(c, a, point)*winding >= -tolerance
				{
					occupied += 1;
					break;
				}
			}
			if occupied == 0
			{
				ear = index;
				break;
			}
		}
		if ear < 0
		{
			// exact bridge backtracks own no material after their neighboring ears
			retrace: int = -1;
			for index: int = 0; index < count; index += 1
			{
				if remaining[(index+count-1)%count] == remaining[(index+1)%count]
				{
					retrace = index;
					break;
				}
			}
			if retrace >= 0
			{
				next: int = (retrace+1)%count;
				written: int;
				for index: int = 0; index < count; index += 1
				{
					if index != retrace && index != next
					{
						remaining[written], written = remaining[index], written+1;
					}
				}
				count = written;
				continue;
			}
			return .Invalid_Geometry;
		}
		a, b, c: int = remaining[(ear+count-1)%count], remaining[ear], remaining[(ear+1)%count];
		if winding*cap_winding < 0
		{
			a, c = c, a;
		}
		status: Status = cap_triangle(contours, cap_plane, a, b, c, front, back, budget=budget);
		if status != .Ok
		{
			return status;
		}
		for index: int = ear; index+1 < count; index += 1
		{
			remaining[index] = remaining[index+1];
		}
		count -= 1;
	}
	return .Ok;
}

contours_cap :: proc (contours: ^Contours, plane: Plane, front, back: ^Builder, budget: ^Output_Budget = nil) -> Status
{
	projected: [dynamic][2]f64;
	order: [dynamic]int;
	loops: [dynamic]Loop;
	error: runtime.Allocator_Error;
	defer if budget != nil && error != nil
	{
		budget.allocation = error;
	}
	defer
	{
		delete(projected);
		delete(order);
		delete(loops);
	}
	// the final walk storage first supplies degree counters, then retains its capacity
	error = reserve(&order, max(len(contours.points), len(contours.segments)));
	if error == nil
	{
		error = reserve(&projected, len(contours.points));
	}
	if error == nil
	{
		error = reserve(&loops, len(contours.segments)/3);
	}
	if error != nil
	{
		return .Out_Of_Memory;
	}
	resize(&projected, len(contours.points));
	{
		resize(&order, len(contours.points));
		degree: []int = order[:];
		for &count in degree
		{
			count = 0;
		}
		for &segment in contours.segments
		{
			if .Front in segment.sides && .Back in segment.sides
			{
				segment.state = .Retained;
				degree[segment.a] += 1;
				degree[segment.b] += 1;
			}
		}
		// peel open chains, including decorative chains attached to a closed loop
		for
		{
			removed: int;
			for &segment in contours.segments
			{
				if segment.state == .Retained && (degree[segment.a] < 2 || degree[segment.b] < 2)
				{
					segment.state = .Discarded;
					degree[segment.a] -= 1;
					degree[segment.b] -= 1;
					removed += 1;
				}
			}
			if removed == 0
			{
				break;
			}
		}
		for count in degree
		{
			if count%2 != 0
			{
				return .Invalid_Geometry;
			}
		}
	}
	clear(&order);
	normal: [3]f64 = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
	axis: [3]f64;
	least: int;
	for candidate: int = 1; candidate < 3; candidate += 1
	{
		if abs(normal[candidate]) < abs(normal[least])
		{
			least = candidate;
		}
	}
	axis[least] = 1;
	u: [3]f64 = cross64(axis, normal);
	u /= math.sqrt(u.x*u.x+u.y*u.y+u.z*u.z);
	v: [3]f64 = cross64(normal, u);
	for point, index in contours.points
	{
		projected[index] = {f64(point.x)*u.x+f64(point.y)*u.y+f64(point.z)*u.z,
			f64(point.x)*v.x+f64(point.y)*v.y+f64(point.z)*v.z};
	}
	for &segment in contours.segments
	{
		if segment.state != .Retained
		{
			continue;
		}
		loop: Loop = {start=len(order)};
		start, current: int = segment.a, segment.b;
		segment.state = .Used;
		_, error = append(&order, start);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		for current != start
		{
			_, error = append(&order, current);
			if error != nil
			{
				return .Out_Of_Memory;
			}
			for &edge in contours.segments
			{
				if edge.state == .Retained && (edge.a == current || edge.b == current)
				{
					current = edge.b if edge.a == current else edge.a;
					edge.state = .Used;
					break;
				}
			}
		}
		loop.count = len(order)-loop.start;
		for index: int = loop.start; index < len(order); index += 1
		{
			next: int = loop.start if index+1 == len(order) else index+1;
			a, b: [2]f64 = projected[order[index]], projected[order[next]];
			loop.area += a.x*b.y-a.y*b.x;
		}
		if loop.count < 3
		{
			return .Invalid_Geometry;
		}
		_, error = append(&loops, loop);
		if error != nil
		{
			return .Out_Of_Memory;
		}
	}
	status: Status = contours_arrange(contours, &projected, &order, &loops, u, v, front, back, budget=budget);
	if status != .Ok
	{
		return status;
	}
	return contours_fill(contours, projected[:], order[:], loops[:], plane, u, v, front, back, budget=budget);
}
