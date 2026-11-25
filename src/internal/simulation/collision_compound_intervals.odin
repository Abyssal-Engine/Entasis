package simulation

import core_math "core:math"
import "core:math/linalg"

boundary_prepare_active :: proc "contextless" (pair: ^Compound_Boundary_Pair) -> Physics_Status
{
	geometry := pair.geometry;
	if geometry == nil || geometry.active_state != .Unprepared
	{
		return .Ok;
	}
	geometry.active_state = .Uncached;
	if len(pair.leaves_a) == 0 || len(pair.leaves_b) == 0 || len(geometry.active) == 0
	{
		return .Ok;
	}
	count: int;
	all_positive := Reference_State.Present;
	for &a in pair.leaves_a
	{
		for &b in pair.leaves_b
		{
			_, relation, status := boundary_extension(pair, a.leaf, b.leaf, {1, 0, 0}, 0, .Relation);
			if status != .Ok
			{
				return status;
			}
			if relation != .Positive && relation != .Unresolved
			{
				continue;
			}
			if count == len(geometry.active)
			{
				return .Ok;
			}
			sat: ^Boundary_SAT_Entry;
			if relation == .Positive
			{
				sat, _ = boundary_sat_lookup(geometry, &a, &b);
			}
			else
			{
				all_positive = .Missing;
			}
			geometry.active[count] = {a=&a, b=&b, sat=sat};
			count += 1;
		}
	}
	tail := geometry.active[count:];
	geometry.active = geometry.active[:count];
	geometry.active_all_positive = all_positive;
	geometry.active_state = .Ready;
	if pair.a.type_id == SPHERE_TYPE_ID || pair.b.type_id == SPHERE_TYPE_ID
	{
		boundary_prepare_finite_hulls(geometry, tail);
	}
	return .Ok;
}

boundary_incumbent_blocked :: proc "contextless" (pair: ^Compound_Boundary_Pair, dir: [3]f64, limit: f64) -> Reference_State
{
	geometry := pair.geometry;
	if geometry == nil || geometry.active_state != .Ready || limit == core_math.F64_MAX
	{
		return .Missing;
	}
	if pair.a.type_id == SPHERE_TYPE_ID || pair.b.type_id == SPHERE_TYPE_ID
	{
		if len(geometry.active) <= 1 || !(0 < limit && limit < core_math.F64_MAX)
		{
			return .Missing;
		}
		shift := dir*limit;
		for entry in geometry.active
		{
			a, b := entry.a.leaf, entry.b.leaf;
			if (pair.fixed_a != nil && boundary_same_leaf(a, pair.fixed_a^) == .Missing) ||
				(pair.fixed_b != nil && boundary_same_leaf(b, pair.fixed_b^) == .Missing) || boundary_region_omits(pair, a, b) == .Present
			{
				continue;
			}
			// preserve the original status order for other leaf types
			if boundary_sphere_hull_pair(a, b) == .Missing
			{
				break;
			}
			// a mixed active set still needs the actual starting relation
			if boundary_sphere_hull_endpoint_positive(boundary_translated(a, shift), b, geometry) == .Present &&
				(geometry.active_all_positive == .Present || boundary_sphere_hull_relation(a, b, geometry) == .Positive)
			{
				return .Present;
			}
		}
		return .Missing;
	}
	for j in 0..<len(geometry.active)
	{
		i := geometry.blocker+j;
		if i >= len(geometry.active)
		{
			i -= len(geometry.active);
		}
		entry := &geometry.active[i];
		if entry.sat == nil || (pair.fixed_a != nil && boundary_same_leaf(entry.a.leaf, pair.fixed_a^) == .Missing) ||
		(pair.fixed_b != nil && boundary_same_leaf(entry.b.leaf, pair.fixed_b^) == .Missing) ||
		boundary_region_omits(pair, entry.a.leaf, entry.b.leaf) == .Present
		{
			continue;
		}
		inside: Reference_State = .Present;
		for axis in entry.sat.axes
		{
			projected := limit*linalg.dot(dir, axis.normal);
			error := 4*f64(core_math.F64_EPSILON)*max(abs(projected), abs(axis.lo), abs(axis.hi)) + core_math.F64_MIN;
			if projected-axis.lo <= error || axis.hi-projected <= error
			{
				inside = .Missing;
				break;
			}
		}
		if inside == .Present
		{
			// this same convex pair strictly overlaps at zero and at the
			// incumbent distance. it overlaps throughout their open segment
			geometry.blocker = i;
			return .Present;
		}
	}
	return .Missing;
}

Boundary_Recovery_Pairs :: struct
{
	outer, inner: Compound_Boundary_Cursor,
	a: Compound_Boundary_Leaf,
	has_a: Reference_State,
}

boundary_recovery_pair_next :: proc "contextless" (cursor: ^Boundary_Recovery_Pairs, pair: ^Compound_Boundary_Pair,
) -> (Compound_Boundary_Leaf, Compound_Boundary_Leaf, Reference_State, Physics_Status)
{
	for
	{
		if cursor.has_a == .Missing
		{
			a, found, status := collision_boundary_next(&cursor.outer, pair);
			if status != .Ok || found == .Missing
			{
				return {}, {}, .Missing, status;
			}
			if pair.fixed_a != nil && boundary_same_leaf(a, pair.fixed_a^) == .Missing
			{
				continue;
			}
			status = boundary_recovery_cursor(&cursor.inner, pair.b, pair);
			if status != .Ok
			{
				return {}, {}, .Missing, status;
			}
			cursor.a, cursor.has_a = a, .Present;
		}
		b, found, status := collision_boundary_next(&cursor.inner, pair);
		if status != .Ok
		{
			return {}, {}, .Missing, status;
		}
		if found == .Missing
		{
			cursor.has_a = .Missing;
			continue;
		}
		if (pair.fixed_b != nil && boundary_same_leaf(b, pair.fixed_b^) == .Missing) ||
			boundary_region_omits(pair, cursor.a, b) == .Present
		{
			continue;
		}
		return cursor.a, b, .Present, .Ok;
	}
}

boundary_recovery_search_limit :: proc "contextless" (pair: ^Compound_Boundary_Pair, direction: [3]f64, incumbent: f64,
) -> (f64, Physics_Status)
{
	if incumbent < core_math.F64_MAX
	{
		return incumbent, .Ok;
	}
	first, last := f64(core_math.F64_MAX), -f64(core_math.F64_MAX);
	// in the signed translation direction no pair can remain in overlap
	// beyond the two roots' finite support span
	for root, side in ([2]Compound_Boundary_Root{pair.a, pair.b})
	{
		cursor: Compound_Boundary_Cursor;
		status := boundary_recovery_cursor(&cursor, root, pair);
		if status != .Ok
		{
			return 0, status;
		}
		for
		{
			leaf, found, next := collision_boundary_next(&cursor, pair);
			if next != .Ok
			{
				return 0, next;
			}
			if found == .Missing
			{
				break;
			}
			low, high := boundary_projection(leaf, direction);
			extent := abs(leaf.center.x)+abs(leaf.center.y)+abs(leaf.center.z);
			for axis in 0..<3
			{
				lo, hi: f64;
				if leaf.resolved != nil
				{
					lo, hi = leaf.resolved.minimum[axis], leaf.resolved.maximum[axis];
				}
				else
				{
					normal: [3]f64;
					normal[axis] = 1;
					lo, hi = boundary_projection(leaf, normal);
				}
				extent += max(abs(lo), abs(hi));
			}
			error := 128*core_math.F64_EPSILON*extent+core_math.F64_MIN;
			if side == 0
			{
				first = min(first, low-error);
			}
			else
			{
				last = max(last, high+error);
			}
		}
	}
	return max(last-first, 0)/linalg.dot(direction, direction), .Ok;
}

boundary_recovery_swept_candidate :: #force_inline proc "contextless" (
	a, b: Compound_Boundary_Leaf, lower, upper: [3]f64,
) -> Reference_State
{
	// the existing resolved bounds enclose their registered rotated geometry
	// in the pair frame. outside that cache the finite SAT/curved paths own
	// admission. widen only this broad candidate test for arithmetic roundoff
	if a.resolved == nil || b.resolved == nil
	{
		return .Present;
	}
	extent: f64;
	for i in 0..<3
	{
		extent += max(abs(a.resolved.minimum[i]), abs(a.resolved.maximum[i]))+
			max(abs(b.resolved.minimum[i]), abs(b.resolved.maximum[i]));
	}
	for i in 0..<3
	{
		lo_a, hi_a := a.resolved.minimum[i], a.resolved.maximum[i];
		lo_b, hi_b := b.resolved.minimum[i], b.resolved.maximum[i];
		ca, cb := a.center[i], b.center[i];
		scale := extent+abs(ca)+abs(cb)+max(abs(lower[i]), abs(upper[i]));
		error := 64*core_math.F64_EPSILON*scale+core_math.F64_MIN;
		if ca+lo_a+lower[i] > cb+hi_b+error || ca+hi_a+upper[i] < cb+lo_b-error
		{
			return .Missing;
		}
	}
	return .Present;
}

Boundary_Recovery_Interval :: struct
{
	span: Boundary_Interval,
	ordinal: int,
}

Boundary_Recovery_Curve :: struct
{
	a, b: Compound_Boundary_Leaf,
	ordinal: int,
}

Boundary_Recovery_Sweep :: struct
{
	intervals: []Boundary_Recovery_Interval,
	count: int,
	heap, overflow: Reference_State,
	curves: [16]Boundary_Recovery_Curve,
	curve_count: int,
	curve_overflow: Reference_State,
}

boundary_recovery_interval_less :: #force_inline proc "contextless" (a, b: Boundary_Recovery_Interval) -> Reference_State
{
	return .Present if a.span.lo < b.span.lo || (a.span.lo == b.span.lo && a.ordinal < b.ordinal) else .Missing;
}

boundary_recovery_heap_down :: proc "contextless" (values: []Boundary_Recovery_Interval, start: int)
{
	index := start;
	for child := 2*index+1; child < len(values); child = 2*index+1
	{
		if child+1 < len(values) && boundary_recovery_interval_less(values[child], values[child+1]) == .Present
		{
			child += 1;
		}
		if boundary_recovery_interval_less(values[index], values[child]) == .Missing
		{
			break;
		}
		values[index], values[child] = values[child], values[index];
		index = child;
	}
}

boundary_recovery_heapify :: proc "contextless" (values: []Boundary_Recovery_Interval)
{
	for i := len(values)/2-1; i >= 0; i -= 1
	{
		boundary_recovery_heap_down(values, i);
	}
}

boundary_recovery_interval_add :: proc "contextless" (sweep: ^Boundary_Recovery_Sweep, value: Boundary_Recovery_Interval)
{
	if sweep.count < len(sweep.intervals)
	{
		sweep.intervals[sweep.count] = value;
		sweep.count += 1;
		return;
	}
	if sweep.heap == .Missing
	{
		boundary_recovery_heapify(sweep.intervals);
		sweep.heap = .Present;
	}
	sweep.overflow = .Present;
	if boundary_recovery_interval_less(value, sweep.intervals[0]) == .Present
	{
		sweep.intervals[0] = value;
		boundary_recovery_heap_down(sweep.intervals, 0);
	}
}

boundary_recovery_interval_sort :: proc "contextless" (sweep: ^Boundary_Recovery_Sweep)
{
	values := sweep.intervals[:sweep.count];
	if sweep.heap == .Missing
	{
		boundary_recovery_heapify(values);
	}
	for i := len(values)-1; i > 0; i -= 1
	{
		values[0], values[i] = values[i], values[0];
		boundary_recovery_heap_down(values[:i], 0);
	}
}

boundary_recovery_exact :: #force_inline proc "contextless" (a, b: Compound_Boundary_Leaf) -> Reference_State
{
	return .Present if (a.type_id == SPHERE_TYPE_ID && b.type_id == SPHERE_TYPE_ID) ||
		(boundary_face_count(a) != 0 && boundary_face_count(b) != 0) else .Missing;
}

boundary_recovery_collect :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, direction: [3]f64, first, last: f64,
	previous: ^Boundary_Recovery_Interval, sweep: ^Boundary_Recovery_Sweep,
) -> Physics_Status
{
	start, end := direction*first, direction*last;
	lower, upper := linalg.min(start, end), linalg.max(start, end);
	sweep.count, sweep.heap, sweep.overflow = 0, .Missing, .Missing;
	cursor: Boundary_Recovery_Pairs;
	status := boundary_recovery_cursor(&cursor.outer, pair.a, pair);
	if status != .Ok
	{
		return status;
	}
	for ordinal := 0; ; ordinal += 1
	{
		a, b, found, next := boundary_recovery_pair_next(&cursor, pair);
		if next != .Ok || found == .Missing
		{
			if next == .Ok
			{
				boundary_recovery_interval_sort(sweep);
			}
			return next;
		}
		if boundary_recovery_swept_candidate(a, b, lower, upper) == .Missing
		{
			continue;
		}
		if boundary_recovery_exact(a, b) == .Missing
		{
			if previous == nil && sweep.curve_overflow == .Missing
			{
				if sweep.curve_count == len(sweep.curves)
				{
					sweep.curve_overflow = .Present;
				}
				else
				{
					sweep.curves[sweep.curve_count] = {a, b, ordinal};
					sweep.curve_count += 1;
				}
			}
			continue;
		}
		span: Boundary_Interval;
		if a.type_id == SPHERE_TYPE_ID
		{
			radius := f64((^Sphere)(a.view.shape).radius)+f64((^Sphere)(b.view.shape).radius);
			span = boundary_ball_line(a.center-b.center, direction, radius);
		}
		else
		{
			// SAT can exit early only when the current clipped range has
			// already missed this whole segment or has no positive interior
			span = boundary_poly_interval(a, b, direction, first, pair.geometry, last);
		}
		value := Boundary_Recovery_Interval{span, ordinal};
		if span.lo < span.hi && span.hi > first && span.lo < last &&
			(previous == nil || boundary_recovery_interval_less(previous^, value) == .Present)
		{
			boundary_recovery_interval_add(sweep, value);
		}
	}
}

boundary_recovery_curve_offer :: #force_inline proc "contextless" (
	pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf, direction: [3]f64, t, incumbent: f64,
	furthest: ^f64, unresolved: ^Reference_State,
) -> Physics_Status
{
	exit, state, status := boundary_extension(pair, a, b, direction, t, .Exit, incumbent);
	if state == .Positive
	{
		furthest^ = max(furthest^, exit);
	}
	else if state == .Unresolved
	{
		unresolved^ = .Present;
	}
	return status;
}

boundary_recovery_curved :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, sweep: ^Boundary_Recovery_Sweep, direction: [3]f64, t, limit: f64,
	stop_ordinal: int, furthest: ^f64, unresolved: ^Reference_State,
) -> Physics_Status
{
	if sweep.curve_overflow == .Missing
	{
		for curve in sweep.curves[:sweep.curve_count]
		{
			if curve.ordinal >= stop_ordinal
			{
				break;
			}
			status := boundary_recovery_curve_offer(pair, curve.a, curve.b, direction, t, limit, furthest, unresolved);
			if status != .Ok || furthest^ >= limit
			{
				return status;
			}
		}
		return .Ok;
	}
	cursor: Boundary_Recovery_Pairs;
	status := boundary_recovery_cursor(&cursor.outer, pair.a, pair);
	if status != .Ok
	{
		return status;
	}
	for ordinal := 0; ordinal < stop_ordinal; ordinal += 1
	{
		a, b, found, next := boundary_recovery_pair_next(&cursor, pair);
		if next != .Ok || found == .Missing
		{
			return next;
		}
		if boundary_recovery_exact(a, b) == .Missing
		{
			status = boundary_recovery_curve_offer(pair, a, b, direction, t, limit, furthest, unresolved);
			if status != .Ok || furthest^ >= limit
			{
				return status;
			}
		}
	}
	return .Ok;
}

boundary_component_exit :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, dir: [3]f64, limit: f64,
) -> (f64, Boundary_Relation, Physics_Status)
{
	if boundary_incumbent_blocked(pair, dir, limit) == .Present
	{
		return limit, .Positive, .Ok;
	}
	t: f64;
	geometry := pair.geometry;
	if geometry != nil && geometry.active_state == .Ready
	{
		unresolved: Reference_State;
		for entry in geometry.active
		{
			a, b := entry.a.leaf, entry.b.leaf;
			if (pair.fixed_a != nil && boundary_same_leaf(a, pair.fixed_a^) == .Missing) ||
				(pair.fixed_b != nil && boundary_same_leaf(b, pair.fixed_b^) == .Missing) || boundary_region_omits(pair, a, b) == .Present
			{
				continue;
			}
			status := boundary_recovery_curve_offer(pair, a, b, dir, 0, limit, &t, &unresolved);
			if status != .Ok
			{
				return 0, .Unresolved, status;
			}
			if t >= limit
			{
				return t, .Positive, .Ok;
			}
		}
		if t == 0
		{
			return 0, .Unresolved if unresolved == .Present else .Separated, .Ok;
		}
	}
	last, status := boundary_recovery_search_limit(pair, dir, limit);
	if status != .Ok
	{
		return t, .Unresolved, status;
	}
	local: [48]Boundary_Recovery_Interval = ---;
	sweep := Boundary_Recovery_Sweep{intervals=local[:]};
	available: []Boundary_SAT_Axis;
	reserved: int;
	if geometry != nil
	{
		available = geometry.available;
		// keep the prefix available for full SAT-axis entries. the interval
		// block borrows part of the unused tail only for this direction
		reserved = min(len(available)/4, 512);
		if reserved*size_of(Boundary_SAT_Axis) > size_of(local)
		{
			start := len(available)-reserved;
			sweep.intervals = boundary_scratch_view(Boundary_Recovery_Interval, raw_data(available[start:]),
				reserved*size_of(Boundary_SAT_Axis));
			geometry.available = available[:start];
		}
		else
		{
			reserved = 0;
		}
	}
	defer if reserved > 0
	{
		geometry.available = available[len(available)-reserved-len(geometry.available):];
	}
	status = boundary_recovery_collect(pair, dir, t, last, nil, &sweep);
	if status != .Ok
	{
		return t, .Unresolved, status;
	}
	index := 0;
	for t < limit
	{
		furthest := t;
		stop_ordinal := max(int);
		stop_exit: f64;
		unresolved: Reference_State;
		for
		{
			if index == sweep.count
			{
				if sweep.overflow == .Missing
				{
					break;
				}
				previous := sweep.intervals[index-1];
				status = boundary_recovery_collect(pair, dir, t, last, &previous, &sweep);
				if status != .Ok
				{
					return t, .Unresolved, status;
				}
				index = 0;
				continue;
			}
			value := sweep.intervals[index];
			span := value.span;
			if !(span.lo < t)
			{
				break;
			}
			if span.hi < limit
			{
				furthest = max(furthest, span.hi);
			}
			else if value.ordinal < stop_ordinal
			{
				stop_ordinal, stop_exit = value.ordinal, span.hi;
			}
			index += 1;
		}
		status = boundary_recovery_curved(pair, &sweep, dir, t, limit, stop_ordinal, &furthest, &unresolved);
		if status != .Ok
		{
			return t, .Unresolved, status;
		}
		if furthest >= limit
		{
			return furthest, .Positive, .Ok;
		}
		if stop_ordinal != max(int)
		{
			return stop_exit, .Positive, .Ok;
		}
		if furthest == t
		{
			return t, .Unresolved if unresolved == .Present else .Separated, .Ok;
		}
		t = furthest;
	}
	return t, .Positive, .Ok;
}
