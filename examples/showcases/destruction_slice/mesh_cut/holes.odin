package mesh_cut

import "base:runtime"

Visibility :: enum u8
{
	Visible,
	Blocked,
}

point_on_segment :: proc "contextless" (a, b, point: [2]f64, tolerance: f64) -> Visibility
{
	if abs(area2(a, b, point)) <= tolerance &&
		point.x >= min(a.x, b.x) && point.x <= max(a.x, b.x) &&
		point.y >= min(a.y, b.y) && point.y <= max(a.y, b.y)
	{
		return .Blocked;
	}
	return .Visible;
}

segments_visible :: proc "contextless" (points: [][2]f64, a, b, c, d: int, tolerance: f64) -> Visibility
{
	p, q, r, s: [2]f64 = points[a], points[b], points[c], points[d];
	pr, ps, rp, rq: f64 = area2(p, q, r), area2(p, q, s), area2(r, s, p), area2(r, s, q);
	if ((pr > tolerance && ps < -tolerance) || (pr < -tolerance && ps > tolerance)) &&
		((rp > tolerance && rq < -tolerance) || (rp < -tolerance && rq > tolerance))
	{
		return .Blocked;
	}
	if c != a && c != b && point_on_segment(p, q, r, tolerance) == .Blocked ||
		d != a && d != b && point_on_segment(p, q, s, tolerance) == .Blocked ||
		a != c && a != d && point_on_segment(r, s, p, tolerance) == .Blocked ||
		b != c && b != d && point_on_segment(r, s, q, tolerance) == .Blocked
	{
		return .Blocked;
	}
	return .Visible;
}

ring_visible :: proc "contextless" (points: [][2]f64, order: []int, loop: Loop, a, b: int, tolerance: f64) -> Visibility
{
	for slot: int = 0; slot < loop.count; slot += 1
	{
		c, d: int = order[loop.start+slot], order[loop.start+(slot+1)%loop.count];
		if segments_visible(points, a, b, c, d, tolerance) == .Blocked
		{
			return .Blocked;
		}
	}
	return .Visible;
}

ring_diagonal_visible :: proc "contextless" (points: [][2]f64, ring: []int, a, b: int, tolerance: f64) -> Visibility
{
	loop: Loop = {count=len(ring)};
	if ring_visible(points, ring, loop, a, b, tolerance) == .Blocked
	{
		return .Blocked;
	}
	midpoint: [2]f64 = (points[a]+points[b])*0.5;
	if loop_contains(points, ring, loop, midpoint) == .Front
	{
		return .Visible;
	}
	for slot: int = 0; slot < len(ring); slot += 1
	{
		if point_on_segment(points[ring[slot]], points[ring[(slot+1)%len(ring)]], midpoint, tolerance) == .Blocked
		{
			return .Visible;
		}
	}
	return .Blocked;
}

loop_nested :: proc "contextless" (points: [][2]f64, order: []int, inner, outer: Loop, tolerance: f64) -> Visibility
{
	if abs(inner.area) >= abs(outer.area)
	{
		return .Blocked;
	}
	for slot: int = 0; slot < inner.count; slot += 1
	{
		a, b: int = order[inner.start+slot], order[inner.start+(slot+1)%inner.count];
		if loop_contains(points, order, outer, points[a]) != .Front ||
			ring_visible(points, order, outer, a, b, tolerance) == .Blocked
		{
			return .Blocked;
		}
	}
	return .Visible;
}

// a visible bridge uses existing contour vertices, so clipped exterior edges
// need no new subdivision. repeated endpoint IDs describe its two directions
hole_bridge :: proc (
	points: [][2]f64, order: []int, loops: []Loop, pending: []int,
	hole: Loop, ring: ^[dynamic]int, tolerance: f64, budget: ^Output_Budget = nil
) -> Status
{
	hole_slot: int;
	for slot: int = 1; slot < hole.count; slot += 1
	{
		point, best: [2]f64 = points[order[hole.start+slot]], points[order[hole.start+hole_slot]];
		if point.x > best.x || (point.x == best.x && point.y < best.y)
		{
			hole_slot = slot;
		}
	}
	hole_point: int = order[hole.start+hole_slot];
	bridge_slot: int = -1;
	best_distance: f64 = 0;
	for point, slot in ring^
	{
		delta: [2]f64 = points[point]-points[hole_point];
		distance: f64 = delta.x*delta.x+delta.y*delta.y;
		if distance <= tolerance || (bridge_slot >= 0 && distance >= best_distance) ||
			ring_visible(points, ring^[:], {count=len(ring^)}, hole_point, point, tolerance) == .Blocked
		{
			continue;
		}
		midpoint: [2]f64 = (points[point]+points[hole_point])*0.5;
		if loop_contains(points, ring^[:], {count=len(ring^)}, midpoint) != .Front
		{
			continue;
		}
		blocked: int;
		for index in pending
		{
			if ring_visible(points, order, loops[index], hole_point, point, tolerance) == .Blocked ||
				loop_contains(points, order, loops[index], midpoint) == .Front
			{
				blocked += 1;
				break;
			}
		}
		if blocked == 0
		{
			bridge_slot, best_distance = slot, distance;
		}
	}
	if bridge_slot < 0
	{
		return .Invalid_Geometry;
	}
	previous_count: int = len(ring^);
	bridge_point: int = ring^[bridge_slot];
	added: int = hole.count+2;
	for slot: int = 0; slot < added; slot += 1
	{
		error: runtime.Allocator_Error;
		_, error = append(ring, 0);
		if error != nil
		{
			if budget != nil
			{
				budget.allocation = error;
			}
			return .Out_Of_Memory;
		}
	}
	for slot: int = previous_count-1; slot > bridge_slot; slot -= 1
	{
		ring^[slot+added] = ring^[slot];
	}
	for slot: int = 0; slot < hole.count; slot += 1
	{
		ring^[bridge_slot+1+slot] = order[hole.start+(hole_slot+slot)%hole.count];
	}
	ring^[bridge_slot+1+hole.count], ring^[bridge_slot+2+hole.count] = hole_point, bridge_point;
	return .Ok;
}

// ordinary disjoint contours retain the existing allocation path. only nested
// opposite boundaries need hierarchy and bridge storage
contours_fill :: proc (
	contours: ^Contours, projected: [][2]f64, order: []int, loops: []Loop,
	plane: Plane, u, v: [3]f64, front, back: ^Builder, budget: ^Output_Budget = nil
) -> Status
{
	tolerance: f64 = contours.tolerance*contours.tolerance;
	nested: int;
	for inner, index in loops
	{
		for outer, other in loops
		{
			if index != other && inner.area*outer.area < 0 &&
				loop_nested(projected, order, inner, outer, tolerance) == .Visible
			{
				nested += 1;
			}
		}
	}
	if nested == 0
	{
		for loop in loops
		{
			status: Status = loop_cap(contours, projected, order, loop, plane, u, v, front, back, budget=budget);
			if status != .Ok
			{
				return status;
			}
		}
		return .Ok;
	}
	parents: []int;
	holes: []int;
	pending: [dynamic]int;
	ring: [dynamic]int;
	error: runtime.Allocator_Error;
	defer if budget != nil && error != nil
	{
		budget.allocation = error;
	}
	parents, error = make([]int, len(loops));
	if error != nil
	{
		return .Out_Of_Memory;
	}
	defer
	{
		delete(parents);
		delete(holes);
		delete(pending);
		delete(ring);
	}
	holes, error = make([]int, len(loops));
	if error != nil
	{
		return .Out_Of_Memory;
	}
	for inner, index in loops
	{
		parents[index] = -1;
		for outer, other in loops
		{
			if index != other && (parents[index] < 0 || abs(outer.area) < abs(loops[parents[index]].area)) &&
				loop_nested(projected, order, inner, outer, tolerance) == .Visible
			{
				parents[index] = other;
			}
		}
	}
	for _, index in loops
	{
		ancestor: int = index;
		for parents[ancestor] >= 0
		{
			if loops[ancestor].area*loops[parents[ancestor]].area < 0
			{
				holes[index] += 1;
			}
			ancestor = parents[ancestor];
		}
		holes[index] %= 2;
	}
	for outer, index in loops
	{
		if holes[index] != 0
		{
			continue;
		}
		clear(&pending);
		needed: int = outer.count;
		for hole, other in loops
		{
			if holes[other] == 0
			{
				continue;
			}
			parent: int = parents[other];
			for parent >= 0 && holes[parent] != 0
			{
				parent = parents[parent];
			}
			if parent == index
			{
				_, error = append(&pending, other);
				if error != nil
				{
					return .Out_Of_Memory;
				}
				needed += hole.count+2;
			}
		}
		clear(&ring);
		error = reserve(&ring, needed);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		for slot: int = outer.start; slot < outer.start+outer.count; slot += 1
		{
			_, error = append(&ring, order[slot]);
			if error != nil
			{
				return .Out_Of_Memory;
			}
		}
		for len(pending) > 0
		{
			chosen: int;
			rightmost: f64 = projected[order[loops[pending[0]].start]].x;
			for other, slot in pending
			{
				for corner: int = loops[other].start; corner < loops[other].start+loops[other].count; corner += 1
				{
					if projected[order[corner]].x > rightmost
					{
						chosen, rightmost = slot, projected[order[corner]].x;
					}
				}
			}
			status: Status = hole_bridge(projected, order, loops, pending[:], loops[pending[chosen]], &ring, tolerance, budget=budget);
			if status != .Ok
			{
				return status;
			}
			pending[chosen] = pending[len(pending)-1];
			resize(&pending, len(pending)-1);
		}
		status: Status = loop_cap(contours, projected, ring[:], {count=len(ring), area=outer.area}, plane, u, v, front, back, budget=budget);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}
