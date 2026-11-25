package simulation

import math "entasis:math"
import engine_memory "entasis:memory"

import "base:intrinsics"
import core_math "core:math"
import "core:math/linalg"

// child callbacks observe their original convex manifold. only the subsequent
// reduction of an unfiltered pair of built-in solids may replace a buried row
collision_compound_boundary_policy :: proc "contextless" (batcher: ^Collision_Batcher) -> Reference_State
{
	p := batcher.procedures;
	if p.child_pair_completed == nil && p.allow_child_pair == nil
	{
		return .Present;
	}
	if p.pair_completed == query_overlap_pair_completed && p.allow_child_pair == query_overlap_allow_child &&
	p.child_pair_completed == nil
	{
		query := (^Query_Overlap_Batcher)(batcher.user_context);
		return .Present if query.collector.filter.allow_child == nil else .Missing;
	}
	if p.pair_completed == collision_hierarchy_completed && p.allow_child_pair == collision_hierarchy_allow &&
	p.child_pair_completed == collision_hierarchy_child_completed
	{
		return (^Collision_Hierarchy_Callbacks)(batcher.user_context).boundary;
	}
	if p.pair_completed != narrow_phase_pair_completed || p.allow_child_pair != narrow_phase_allow_child ||
	p.child_pair_completed != narrow_phase_child_completed
	{
		return .Missing;
	}
	narrow := (^Narrow_Phase_Worker_Context)(batcher.user_context).narrow;
	if narrow.callbacks.allow_child == narrow_phase_default_allow_child &&
	narrow.callbacks.configure_child == narrow_phase_default_configure_child
	{
		return .Present;
	}
	if narrow.compound_boundary_policy != nil
	{
		return narrow.compound_boundary_policy(narrow.callbacks.user_context);
	}
	return .Missing;
}

Compound_Boundary_Root :: struct
{
	shape: rawptr,
	type_id: int,
	pose: Rigid_Pose,
}

Compound_Boundary_Pair :: struct
{
	a, b: Compound_Boundary_Root,
	origin: math.Vector3,
	shapes: ^Shape_Registry,
	tasks: ^Collision_Task_Registry,
	pool: ^engine_memory.Buffer_Pool,
	margin: f32,
	fixed_a, fixed_b: ^Compound_Boundary_Leaf,
	leaves_a, leaves_b: []Boundary_Resolved_Leaf,
	geometry: ^Boundary_Geometry,
	region: ^Boundary_Contact_Region,
	window: ^Boundary_Recovery_Window,
	motion: Collision_Reduction_Motion,
	polyhedral: Reference_State,
}

collision_boundary_types :: proc "contextless" (
	root: Compound_Boundary_Root, shapes: ^Shape_Registry, depth: int, mask: ^u16, leaves: ^int,
) -> Reference_State
{
	type_id := root.type_id;
	if depth > MAXIMUM_COMPOUND_HIERARCHY_DEPTH + 1 || type_id < 0 || type_id > BIG_COMPOUND_TYPE_ID ||
	type_id == TRIANGLE_TYPE_ID
	{
		return .Missing;
	}
	batch := &shapes.batches[type_id];
	if batch.state != .Registered || batch.dispatch != .Native || batch.metadata != SHAPE_BUILT_IN_REGISTRATIONS[type_id]
	{
		return .Missing;
	}
	mask^ |= u16(1) << uint(type_id);
	if type_id < COMPOUND_TYPE_ID
	{
		leaves^ += 1;
		return .Present;
	}
	children := (^Compound)(root.shape).children if type_id == COMPOUND_TYPE_ID else (^Big_Compound)(root.shape).children;
	for child in children.memory[:children.length]
	{
		data, _, status := shape_registry_resolve(shapes, child.shape_index);
		if status != .Ok ||
		collision_boundary_types({shape=data, type_id=int(typed_index_type(child.shape_index))}, shapes, depth+1, mask, leaves) == .Missing
		{
			return .Missing;
		}
	}
	return .Present;
}

collision_boundary_native_task :: proc "contextless" (
	task: ^Collision_Task, type_a, type_b: int, route: Collision_Task_Reference,
) -> Reference_State
{
	lo, hi := min(type_a, type_b), max(type_a, type_b);
	if task == nil || lo < 0 || hi > CONVEX_HULL_TYPE_ID || lo == TRIANGLE_TYPE_ID || hi == TRIANGLE_TYPE_ID ||
	task.dispatch != .Native || task.kind != .Convex || int(task.shape_type_a) != lo || int(task.shape_type_b) != hi ||
	route.order != (.Expected if type_a == lo else .Flipped)
	{
		return .Missing;
	}
	expected := COLLISION_BUILT_IN_CONVEX_TASKS[lo*(13-lo)/2+hi-lo];
	return .Present if task.convex_test == expected.test && task.convex_wide_test == expected.wide_test &&
		task.convex_wide_test_into == expected.wide_test_into else .Missing;
}

collision_boundary_qualified :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, require_siblings: Reference_State = .Present, leaf_counts: ^[2]int = nil,
	polyhedral: ^Reference_State = nil,
) -> Reference_State
{
	types_a, types_b: u16;
	leaves_a, leaves_b: int;
	if collision_boundary_types(pair.a, pair.shapes, 0, &types_a, &leaves_a) == .Missing ||
	collision_boundary_types(pair.b, pair.shapes, 0, &types_b, &leaves_b) == .Missing || (require_siblings == .Present && leaves_a <= 1 && leaves_b <= 1)
	{
		return .Missing;
	}
	for a in 0..=BIG_COMPOUND_TYPE_ID
	{
		if types_a & (u16(1) << uint(a)) == 0
		{
			continue;
		}
		for b in 0..=BIG_COMPOUND_TYPE_ID
		{
			if types_b & (u16(1) << uint(b)) == 0
			{
				continue;
			}
			task, route, status := collision_task_registry_lookup(pair.tasks, a, b);
			if status != .Ok
			{
				return .Missing;
			}
			if max(a, b) < COMPOUND_TYPE_ID
			{
				if collision_boundary_native_task(task, a, b, route) == .Missing
				{
					return .Missing;
				}
			}
			else if task.dispatch != .Native || task.kind != (.Compound_Pair if min(a, b) >= COMPOUND_TYPE_ID else .Convex_Compound) ||
			int(task.shape_type_a) != min(a, b) || int(task.shape_type_b) != max(a, b) ||
			task.pair_type != .Bounds_Tested || task.capabilities != {.Subtask_Generator, .Child_Order} ||
			route.order != (.Expected if a <= b else .Flipped)
			{
				return .Missing;
			}
		}
	}
	if leaf_counts != nil
	{
		leaf_counts^ = {leaves_a, leaves_b};
	}
	if polyhedral != nil
	{
		supported := u16(1<<BOX_TYPE_ID | 1<<CONVEX_HULL_TYPE_ID | 1<<COMPOUND_TYPE_ID | 1<<BIG_COMPOUND_TYPE_ID);
		polyhedral^ = .Present if (types_a | types_b) & ~supported == 0 else .Missing;
	}
	return .Present;
}

Compound_Boundary_Leaf :: struct
{
	using leaf: Query_Hierarchy_Leaf,
	center: [3]f64,
	resolved: ^Boundary_Resolved_Leaf,
	ordinal: int,
}

Boundary_Resolved_Leaf :: struct
{
	leaf: Compound_Boundary_Leaf,
	minimum, maximum: [3]f64,
}

Compound_Boundary_Cursor :: struct
{
	cursor: Query_Hierarchy_Cursor,
	resolved: []Boundary_Resolved_Leaf,
	selected: []^Boundary_Resolved_Leaf,
	ordinals: []i32,
	selection: Reference_State,
	next: int,
}

collision_boundary_cursor :: proc "contextless" (
	cursor: ^Compound_Boundary_Cursor, root: Compound_Boundary_Root, pair: ^Compound_Boundary_Pair,
) -> Physics_Status
{
	cursor.resolved = nil;
	cursor.selected = nil;
	cursor.ordinals = nil;
	cursor.selection = .Missing;
	cursor.next = 0;
	if root == pair.a
	{
		cursor.resolved = pair.leaves_a;
	}
	else if root == pair.b
	{
		cursor.resolved = pair.leaves_b;
	}
	if len(cursor.resolved) > 0
	{
		return .Ok;
	}
	return query_hierarchy_initialize(&cursor.cursor, root.shape, root.type_id, root.pose, pair.shapes);
}

collision_boundary_next :: proc "contextless" (
	cursor: ^Compound_Boundary_Cursor, pair: ^Compound_Boundary_Pair,
) -> (leaf: Compound_Boundary_Leaf, found: Reference_State, status: Physics_Status)
{
	// all parents were qualified before the cursor was initialized. no mesh
	// triangle or extension callback can be reached on this route
	if cursor.selection == .Present
	{
		if cursor.ordinals != nil
		{
			if cursor.next == len(cursor.ordinals)
			{
				return {}, .Missing, .Ok;
			}
			leaf = cursor.resolved[cursor.ordinals[cursor.next]].leaf;
			cursor.next += 1;
			return leaf, .Present, .Ok;
		}
		if cursor.next == len(cursor.selected)
		{
			return {}, .Missing, .Ok;
		}
		leaf = cursor.selected[cursor.next].leaf;
		cursor.next += 1;
		return leaf, .Present, .Ok;
	}
	if len(cursor.resolved) > 0
	{
		if cursor.next == len(cursor.resolved)
		{
			return {}, .Missing, .Ok;
		}
		leaf = cursor.resolved[cursor.next].leaf;
		cursor.next += 1;
		return leaf, .Present, .Ok;
	}
	registered: Query_Hierarchy_Leaf;
	if pair.polyhedral == .Present
	{
		registered, found, status = query_hierarchy_next(&cursor.cursor, nil, pair.shapes, .Present);
	}
	else
	{
		registered, found, status = query_hierarchy_next(&cursor.cursor, nil, pair.shapes, .Missing);
	}
	if found == .Present
	{
		leaf.leaf = registered;
		leaf.center = boundary_f64(registered.view.pose.position)-boundary_f64(pair.origin);
		leaf.view.pose.position = boundary_f32(leaf.center);
		leaf.ordinal = cursor.next;
		cursor.next += 1;
	}
	return;
}

boundary_scratch_view :: proc "contextless" ($T: typeid, memory: rawptr, bytes: int) -> []T
{
	if bytes < size_of(T) || memory == nil
	{
		return nil;
	}
	address := uintptr(memory);
	padding := int((-address) & (align_of(T)-1));
	return ([^]T)(address+uintptr(padding))[:(bytes-padding)/size_of(T)];
}

boundary_resolve_leaves :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, root: Compound_Boundary_Root, output: []Boundary_Resolved_Leaf,
) -> Physics_Status
{
	cursor: Compound_Boundary_Cursor;
	status := collision_boundary_cursor(&cursor, root, pair);
	if status != .Ok
	{
		return status;
	}
	for &item in output
	{
		leaf, found, s := collision_boundary_next(&cursor, pair);
		if s != .Ok || found == .Missing
		{
			return s if s != .Ok else .Invalid_Description;
		}
		item.leaf = leaf;
		item.leaf.resolved = &item;
		// bounds stay relative to the resolved Float32 center. all virtual
		// translations use that same solid and add their own f64 center
		leaf.center = {};
		for k in 0..<3
		{
			n: [3]f64;
			n[k] = 1;
			item.minimum[k], item.maximum[k] = boundary_projection(leaf, n);
		}
	}
	return .Ok;
}

boundary_f64 :: #force_inline proc "contextless" (p: math.Vector3) -> [3]f64
{
	return {f64(p.x), f64(p.y), f64(p.z)};
}

boundary_f32 :: #force_inline proc "contextless" (p: [3]f64) -> math.Vector3
{
	return {f32(p.x), f32(p.y), f32(p.z)};
}

boundary_rotate :: #force_inline proc "contextless" (q: math.Quaternion, p: [3]f64) -> [3]f64
{
	v: [3]f64 = {f64(q.x), f64(q.y), f64(q.z)};
	c := linalg.cross(v, p);
	return p + 2*(f64(q.w)*c + linalg.cross(v, c));
}

boundary_face_count :: #force_inline proc "contextless" (leaf: Compound_Boundary_Leaf) -> int
{
	if leaf.type_id == BOX_TYPE_ID
	{
		return 6;
	}
	if leaf.type_id == CONVEX_HULL_TYPE_ID
	{
		return int((^Convex_Hull)(leaf.view.shape).face_start_indices.length);
	}
	return 0;
}

boundary_local_plane :: proc "contextless" (leaf: Compound_Boundary_Leaf, face: int) -> ([3]f64, f64)
{
	if leaf.type_id == BOX_TYPE_ID
	{
		box := (^Box)(leaf.view.shape);
		extents := [3]f64{f64(box.half_width), f64(box.half_height), f64(box.half_length)};
		normal: [3]f64;
		normal[face/2] = 1 if face%2 == 0 else -1;
		return normal, extents[face/2];
	}
	normal, offset := convex_hull_get_face_plane((^Convex_Hull)(leaf.view.shape), face);
	return boundary_f64(normal), f64(offset);
}

boundary_edge_count :: proc "contextless" (leaf: Compound_Boundary_Leaf) -> int
{
	if leaf.type_id == BOX_TYPE_ID
	{
		return 3;
	}
	return int((^Convex_Hull)(leaf.view.shape).face_vertex_indices.length);
}

boundary_edge :: proc "contextless" (leaf: Compound_Boundary_Leaf, index: int) -> [3]f64
{
	if leaf.type_id == BOX_TYPE_ID
	{
		axis: [3]f64;
		axis[index] = 1;
		return boundary_rotate(leaf.view.pose.orientation, axis);
	}
	hull := (^Convex_Hull)(leaf.view.shape);
	// face starts are increasing. wrap the last edge of each polygon to its
	// own first vertex, including hull faces larger than a box face
	lo, hi := 0, int(hull.face_start_indices.length);
	for lo+1 < hi
	{
		mid := (lo+hi)/2;
		if int(hull.face_start_indices.memory[mid]) <= index
		{
			lo = mid;
		}
		else
		{
			hi = mid;
		}
	}
	start, end, _ := convex_hull_face_range_validated(hull, lo);
	next := index+1 if index+1 < end else start;
	a := convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index]));
	b := convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[next]));
	return boundary_rotate(leaf.view.pose.orientation, boundary_f64(b)-boundary_f64(a));
}

Boundary_Edges :: struct
{
	axes: [32][3]f64,
	count, scanned, total: int,
}

boundary_edges :: proc "contextless" (leaf: Compound_Boundary_Leaf, edges: ^Boundary_Edges)
{
	edges.count, edges.scanned, edges.total = 0, 0, boundary_edge_count(leaf);
	for edges.scanned < edges.total && edges.count < len(edges.axes)
	{
		edge := boundary_edge(leaf, edges.scanned);
		edges.scanned += 1;
		duplicate: Reference_State;
		for axis in edges.axes[:edges.count]
		{
			if axis == edge || axis == -edge
			{
				duplicate = .Present;
				break;
			}
		}
		if duplicate == .Missing && edge != {}
		{
			edges.axes[edges.count] = edge;
			edges.count += 1;
		}
	}
}

boundary_edge_at :: #force_inline proc "contextless" (leaf: Compound_Boundary_Leaf, edges: ^Boundary_Edges, i: int) -> [3]f64
{
	if i < edges.count
	{
		return edges.axes[i];
	}
	// larger hulls still stream every remaining physical edge
	return boundary_edge(leaf, edges.scanned+i-edges.count);
}

boundary_projection_extents :: proc "contextless" (leaf: Compound_Boundary_Leaf, n: [3]f64) -> (f64, f64)
{
	d := boundary_rotate(math.quaternion_conjugate(leaf.view.pose.orientation), n);
	radius: f64;
	switch leaf.type_id
	{
	case SPHERE_TYPE_ID:
		radius = f64((^Sphere)(leaf.view.shape).radius)*linalg.length(n);
	case CAPSULE_TYPE_ID:
		s := (^Capsule)(leaf.view.shape);
		radius = f64(s.radius)*linalg.length(n) + f64(s.half_length)*abs(d.y);
	case CYLINDER_TYPE_ID:
		s := (^Cylinder)(leaf.view.shape);
		radius = f64(s.radius)*core_math.sqrt(d.x*d.x+d.z*d.z) + f64(s.half_length)*abs(d.y);
	case BOX_TYPE_ID:
		s := (^Box)(leaf.view.shape);
		radius = f64(s.half_width)*abs(d.x) + f64(s.half_height)*abs(d.y) + f64(s.half_length)*abs(d.z);
	case CONVEX_HULL_TYPE_ID:
		s := (^Convex_Hull)(leaf.view.shape);
		lo, hi := core_math.inf_f64(1), core_math.inf_f64(-1);
		for i in 0..<int(s.point_count)
		{
			p := linalg.dot(boundary_f64(convex_hull_get_point(s, i)), d);
			lo, hi = min(lo, p), max(hi, p);
		}
		return lo, hi;
	}
	return -radius, radius;
}

boundary_projection :: #force_inline proc "contextless" (leaf: Compound_Boundary_Leaf, n: [3]f64) -> (f64, f64)
{
	lo, hi := boundary_projection_extents(leaf, n);
	center := linalg.dot(leaf.center, n);
	return center+lo, center+hi;
}

Boundary_Interval :: struct
{
	lo, hi: f64,
}

boundary_unbounded :: #force_inline proc "contextless" () -> Boundary_Interval
{
	return {core_math.inf_f64(-1), core_math.inf_f64(1)};
}

boundary_clip_plane :: #force_inline proc "contextless" (interval: ^Boundary_Interval, residual, slope: f64)
{
	if slope > 0
	{
		interval.hi = min(interval.hi, -residual/slope);
	}
	else if slope < 0
	{
		interval.lo = max(interval.lo, -residual/slope);
	}
	else if residual > 0
	{
		interval^ = {1, 0};
	}
}

boundary_ball_line :: proc "contextless" (p, d: [3]f64, radius: f64) -> Boundary_Interval
{
	a := linalg.dot(d, d);
	b := linalg.dot(p, d);
	c := linalg.dot(p, p)-radius*radius;
	if a == 0
	{
		return boundary_unbounded() if c <= 0 else {1, 0};
	}
	root := b*b-a*c;
	if root < 0
	{
		return {1, 0};
	}
	offset := core_math.sqrt(root);
	return {(-b-offset)/a, (-b+offset)/a};
}

boundary_line :: proc "contextless" (leaf: Compound_Boundary_Leaf, point, direction: [3]f64, allowance: f64 = 0) -> Boundary_Interval
{
	q := math.quaternion_conjugate(leaf.view.pose.orientation);
	p := boundary_rotate(q, point-leaf.center);
	d := boundary_rotate(q, direction);
	interval := boundary_unbounded();
	count := boundary_face_count(leaf);
	if count > 0
	{
		for i in 0..<count
		{
			n, offset := boundary_local_plane(leaf, i);
			boundary_clip_plane(&interval, linalg.dot(n, p)-offset-allowance, linalg.dot(n, d));
			if interval.lo > interval.hi
			{
				break;
			}
		}
		return interval;
	}
	if leaf.type_id == SPHERE_TYPE_ID
	{
		return boundary_ball_line(p, d, f64((^Sphere)(leaf.view.shape).radius)+allowance);
	}
	radius, half: f64;
	if leaf.type_id == CAPSULE_TYPE_ID
	{
		s := (^Capsule)(leaf.view.shape);
		radius, half = f64(s.radius), f64(s.half_length);
	}
	else
	{
		s := (^Cylinder)(leaf.view.shape);
		radius, half = f64(s.radius), f64(s.half_length);
	}
	interval = boundary_ball_line({p.x, 0, p.z}, {d.x, 0, d.z}, radius+allowance);
	boundary_clip_plane(&interval, p.y-half-allowance, d.y);
	boundary_clip_plane(&interval, -p.y-half-allowance, -d.y);
	if leaf.type_id == CAPSULE_TYPE_ID
	{
		for sign in ([2]f64{-1, 1})
		{
			cap := boundary_ball_line(p-[3]f64{0, sign*half, 0}, d, radius+allowance);
			if cap.lo <= cap.hi
			{
				if interval.lo > interval.hi
				{
					interval = cap;
				}
				else
				{
					interval.lo, interval.hi = min(interval.lo, cap.lo), max(interval.hi, cap.hi);
				}
			}
		}
	}
	return interval;
}

boundary_error :: proc "contextless" (leaf: Compound_Boundary_Leaf, point: [3]f64) -> f64
{
	// the projected point and plane each use a three-component Float32
	// rotation, translation and dot product. gamma bounds their accumulated
	// rounding in this pair frame. large absolute world positions were removed
	// only after the native child poses had been composed in Float32
	q := point-leaf.center;
	s := abs(q.x)+abs(q.y)+abs(q.z)+abs(point.x)+abs(point.y)+abs(point.z);
	return (12*f64(core_math.F32_EPSILON))*s + f64(core_math.F32_MIN);
}

boundary_witness :: proc "contextless" (leaf: Compound_Boundary_Leaf, point, outward: [3]f64) -> ([3]f64, Reference_State)
{
	center := leaf.center;
	if leaf.type_id == SPHERE_TYPE_ID
	{
		return center + f64((^Sphere)(leaf.view.shape).radius)*outward, .Present;
	}
	if leaf.type_id == CAPSULE_TYPE_ID || leaf.type_id == CYLINDER_TYPE_ID
	{
		q := leaf.view.pose.orientation;
		d := boundary_rotate(math.quaternion_conjugate(q), outward);
		p := boundary_rotate(math.quaternion_conjugate(q), point-center);
		local: [3]f64;
		if leaf.type_id == CAPSULE_TYPE_ID
		{
			cap := (^Capsule)(leaf.view.shape);
			half := f64(cap.half_length);
			y := clamp(p.y, -half, half) if abs(d.y) <= 12*f64(core_math.F32_EPSILON) else (half if d.y > 0 else -half);
			local = d*f64(cap.radius) + [3]f64{0, y, 0};
		}
		else
		{
			cyl := (^Cylinder)(leaf.view.shape);
			half, r := f64(cyl.half_length), f64(cyl.radius);
			radial := core_math.sqrt(d.x*d.x+d.z*d.z);
			if radial <= 12*f64(core_math.F32_EPSILON)
			{
				extent := core_math.sqrt(p.x*p.x+p.z*p.z);
				scale := r/extent if extent > r else 1;
				local.x, local.z = p.x*scale, p.z*scale;
			}
			else
			{
				local.x, local.z = r*d.x/radial, r*d.z/radial;
			}
			local.y = clamp(p.y, -half, half) if abs(d.y) <= 12*f64(core_math.F32_EPSILON) else (half if d.y > 0 else -half);
		}
		return center+boundary_rotate(q, local), .Present;
	}
	count := boundary_face_count(leaf);
	if count > 0
	{
		_, support := boundary_projection(leaf, outward);
		candidate := point+outward*((support-linalg.dot(point, outward))/linalg.dot(outward, outward));
		local := boundary_rotate(math.quaternion_conjugate(leaf.view.pose.orientation), candidate-center);
		error := boundary_error(leaf, candidate);
		inside: Reference_State = .Present;
		for i in 0..<count
		{
			n, h := boundary_local_plane(leaf, i);
			if linalg.dot(n, local) > h+error
			{
				inside = .Missing;
				break;
			}
		}
		if inside == .Present
		{
			return candidate, .Present;
		}
	}
	line := boundary_line(leaf, point, outward);
	if line.lo <= line.hi
	{
		return point+outward*line.hi, .Present;
	}
	// a rounded corner can miss the exact surface along this line. start at
	// the local outer endpoint and move back only as far as its planes require
	tolerance := boundary_error(leaf, point);
	line = boundary_line(leaf, point, outward, tolerance);
	if line.lo > line.hi || abs(line.hi) > core_math.F64_MAX
	{
		return {}, .Missing;
	}
	q := math.quaternion_conjugate(leaf.view.pose.orientation);
	p := boundary_rotate(q, point-center);
	d := boundary_rotate(q, outward);
	exit := core_math.inf_f64(1);
	for i in 0..<count
	{
		n, h := boundary_local_plane(leaf, i);
		slope := linalg.dot(n, d);
		if slope > 0
		{
			exit = min(exit, (h-linalg.dot(n, p))/slope);
		}
	}
	if exit >= line.lo && exit <= line.hi
	{
		return point+outward*exit, .Present;
	}
	// a nearly tangent plane can make exact axial correction unbounded.
	// recover the nearest point toward an interior reference instead
	endpoint := point+outward*line.hi;
	local_end := boundary_rotate(q, endpoint-center);
	interior: [3]f64;
	for i in 0..<count
	{
		_, h := boundary_local_plane(leaf, i);
		if h <= 0
		{
			if leaf.type_id != CONVEX_HULL_TYPE_ID
			{
				return {}, .Missing;
			}
			hull := (^Convex_Hull)(leaf.view.shape);
			for vertex_index in 0..<int(hull.point_count)
			{
				interior += boundary_f64(convex_hull_get_point(hull, vertex_index));
			}
			interior /= f64(hull.point_count);
			break;
		}
	}
	fraction: f64;
	for i in 0..<count
	{
		n, h := boundary_local_plane(leaf, i);
		center_height := linalg.dot(n, interior);
		height := linalg.dot(n, local_end);
		if !(center_height < h)
		{
			return {}, .Missing;
		}
		if height > h
		{
			fraction = max(fraction, (height-h)/(height-center_height));
		}
	}
	local_witness := local_end+fraction*(interior-local_end);
	witness := center+boundary_rotate(leaf.view.pose.orientation, local_witness);
	error := boundary_error(leaf, witness);
	delta := witness-endpoint;
	// either reconstructed position can contribute a per-coordinate error
	if max(abs(delta.x), abs(delta.y), abs(delta.z)) > tolerance+error
	{
		return {}, .Missing;
	}
	local_witness = boundary_rotate(q, witness-center);
	for i in 0..<count
	{
		n, h := boundary_local_plane(leaf, i);
		if linalg.dot(n, local_witness) > h+error
		{
			return {}, .Missing;
		}
	}
	return witness, .Present;
}

Boundary_SAT_Axis :: struct
{
	normal: [3]f64,
	lo, hi: f64,
}

Boundary_SAT_Extents :: struct
{
	a, b: Boundary_Interval,
}

Boundary_SAT_Translated_Extents :: struct
{
	local_a, registered_b: Boundary_Interval,
}

Boundary_SAT_Entry :: struct
{
	a, b: ^Boundary_Resolved_Leaf,
	axes: []Boundary_SAT_Axis,
	translated_extents: []Boundary_SAT_Translated_Extents,
	next: ^Boundary_SAT_Entry,
}

Boundary_Active_Pair :: struct
{
	a, b: ^Boundary_Resolved_Leaf,
	sat: ^Boundary_SAT_Entry,
}

Boundary_Active_State :: enum u8
{
	Unprepared,
	Ready,
	Uncached,
}

Boundary_Group_Link :: struct
{
	a, b, finite: ^Boundary_Resolved_Leaf,
	joined: Reference_State,
}

Boundary_Geometry :: struct
{
	active: []Boundary_Active_Pair,
	finite_hulls: []Boundary_Finite_Hull,
	active_state: Boundary_Active_State,
	active_all_positive: Reference_State,
	blocker: int,
	links: [128]Boundary_Group_Link,
	link_count: int,
	sat_buckets: [64]^Boundary_SAT_Entry,
	available: []Boundary_SAT_Axis,
	exposure_leaves: []Boundary_Resolved_Leaf,
	exposure_ranges: []Boundary_Exposure_Range,
	exposure_ordinals: []i32,
	exposure_ordinal_count: int,
}

Boundary_Exposure_Range :: struct
{
	start, count: i32,
}

boundary_sat_clip :: #force_inline proc "contextless" (
	interval: ^Boundary_Interval, direction: [3]f64, axis: Boundary_SAT_Axis,
)
{
	slope := linalg.dot(direction, axis.normal);
	if slope == 0
	{
		// a shared supporting plane is tangency for every translation along
		// this direction. its closed interval has no positive interior
		if axis.lo >= 0 || axis.hi <= 0
		{
			interval^ = {1, 0};
		}
		return;
	}
	// a strict comparison against the rounded product also orders the exact
	// product. equal products and zero endpoints keep the original divisions
	if interval.lo != 0 && interval.hi != 0 &&
		((slope > 0 && axis.lo < interval.lo*slope && axis.hi > interval.hi*slope) ||
		 (slope < 0 && axis.hi > interval.lo*slope && axis.lo < interval.hi*slope))
	{
		return;
	}
	t0, t1 := axis.lo/slope, axis.hi/slope;
	interval.lo = max(interval.lo, min(t0, t1));
	interval.hi = min(interval.hi, max(t0, t1));
}

boundary_sat_extents :: #force_inline proc "contextless" (a, b: Compound_Boundary_Leaf, normal: [3]f64) -> (extents: Boundary_SAT_Extents)
{
	extents.a.lo, extents.a.hi = boundary_projection_extents(a, normal);
	extents.b.lo, extents.b.hi = boundary_projection_extents(b, normal);
	return;
}

boundary_sat_axis_at :: #force_inline proc "contextless" (a, b, normal: [3]f64, extents: Boundary_SAT_Extents) -> Boundary_SAT_Axis
{
	ca, cb := linalg.dot(a, normal), linalg.dot(b, normal);
	return {normal, (cb+extents.b.lo)-(ca+extents.a.hi), (cb+extents.b.hi)-(ca+extents.a.lo)};
}

boundary_sat_axis :: proc "contextless" (
	interval: ^Boundary_Interval, a, b: Compound_Boundary_Leaf, direction, normal: [3]f64,
	available: []Boundary_SAT_Axis, count: ^int, translated: Reference_State,
)
{
	extents := boundary_sat_extents(a, b, normal);
	axis := boundary_sat_axis_at(a.center, b.center, normal, extents);
	if count^ < len(available)
	{
		// active blockers consume the slab at the two registered leaf centers
		available[count^] = boundary_sat_axis_at(a.resolved.leaf.center, b.resolved.leaf.center, normal, extents) if translated == .Present else axis;
	}
	count^ += 1;
	boundary_sat_clip(interval, direction, axis);
}

boundary_sat_translated_interval :: proc "contextless" (
	entry: ^Boundary_SAT_Entry, geometry: ^Boundary_Geometry, a, b: Compound_Boundary_Leaf, direction: [3]f64, first, last: f64,
) -> Boundary_Interval
{
	if len(entry.translated_extents) == 0
	{
		// exposure moves its probe along the normal while the source and
		// sibling retain their registered centers on the other side
		#assert(align_of(Boundary_SAT_Axis) >= align_of(Boundary_SAT_Translated_Extents));
		bytes := len(entry.axes)*size_of(Boundary_SAT_Translated_Extents);
		slots := (bytes+size_of(Boundary_SAT_Axis)-1)/size_of(Boundary_SAT_Axis);
		if slots <= len(geometry.available)
		{
			entry.translated_extents = ([^]Boundary_SAT_Translated_Extents)(raw_data(geometry.available))[:len(entry.axes)];
			geometry.available = geometry.available[slots:];
			for axis, i in entry.axes
			{
				e := &entry.translated_extents[i];
				e.local_a.lo, e.local_a.hi = boundary_projection_extents(a, axis.normal);
				e.registered_b.lo, e.registered_b.hi = boundary_projection(entry.b.leaf, axis.normal);
			}
		}
	}
	interval := boundary_unbounded();
	registered_b := transmute([3]u64)b.center == transmute([3]u64)entry.b.leaf.center;
	for axis, i in entry.axes
	{
		current: Boundary_SAT_Axis;
		if len(entry.translated_extents) != 0
		{
			e := entry.translated_extents[i];
			projected_b := e.registered_b;
			if !registered_b
			{
				projected_b.lo, projected_b.hi = boundary_projection(b, axis.normal);
			}
			ca := linalg.dot(a.center, axis.normal);
			current = {axis.normal, projected_b.lo-(ca+e.local_a.hi), projected_b.hi-(ca+e.local_a.lo)};
		}
		else
		{
			current = boundary_sat_axis_at(a.center, b.center, axis.normal, boundary_sat_extents(a, b, axis.normal));
		}
		boundary_sat_clip(&interval, direction, current);
		if interval.lo >= interval.hi || last < interval.lo || first > interval.hi
		{
			break;
		}
	}
	return interval;
}

boundary_sat_lookup :: proc "contextless" (geometry: ^Boundary_Geometry, a, b: ^Boundary_Resolved_Leaf) -> (entry: ^Boundary_SAT_Entry, bucket: ^^Boundary_SAT_Entry)
{
	index := (a.leaf.ordinal+31*b.leaf.ordinal) & (len(geometry.sat_buckets)-1);
	bucket = &geometry.sat_buckets[index];
	for entry = bucket^; entry != nil; entry = entry.next
	{
		if entry.a == a && entry.b == b
		{
			break;
		}
	}
	return;
}

boundary_poly_interval :: proc "contextless" (
	a, b: Compound_Boundary_Leaf, direction: [3]f64, t: f64, geometry: ^Boundary_Geometry, until: f64 = 0,
) -> Boundary_Interval
{
	interval := boundary_unbounded();
	last := max(t, until);
	available: []Boundary_SAT_Axis;
	bucket: ^^Boundary_SAT_Entry;
	translated: Reference_State;
	if geometry != nil && a.resolved != nil && b.resolved != nil
	{
		translated = .Present if transmute([3]u64)a.center != transmute([3]u64)a.resolved.leaf.center ||
			transmute([3]u64)b.center != transmute([3]u64)b.resolved.leaf.center else .Missing;
		entry: ^Boundary_SAT_Entry;
		entry, bucket = boundary_sat_lookup(geometry, a.resolved, b.resolved);
		if entry != nil
		{
			if translated == .Present
			{
				return boundary_sat_translated_interval(entry, geometry, a, b, direction, t, last);
			}
			for axis in entry.axes
			{
				boundary_sat_clip(&interval, direction, axis);
				if interval.lo >= interval.hi || last < interval.lo || t > interval.hi
				{
					break;
				}
			}
			return interval;
		}
		available = geometry.available;
	}
	count: int;
	for leaf in ([2]Compound_Boundary_Leaf{a, b})
	{
		for i in 0..<boundary_face_count(leaf)
		{
			n, _ := boundary_local_plane(leaf, i);
			boundary_sat_axis(&interval, a, b, direction, boundary_rotate(leaf.view.pose.orientation, n), available, &count, translated);
			if interval.lo >= interval.hi || last < interval.lo || t > interval.hi
			{
				return interval;
			}
		}
	}
	edges_a, edges_b: Boundary_Edges = ---, ---;
	boundary_edges(a, &edges_a);
	boundary_edges(b, &edges_b);
	for i in 0..<edges_a.count+edges_a.total-edges_a.scanned
	{
		ea := boundary_edge_at(a, &edges_a, i);
		for j in 0..<edges_b.count+edges_b.total-edges_b.scanned
		{
			eb := boundary_edge_at(b, &edges_b, j);
			n := linalg.cross(ea, eb);
			if n == {}
			{
				continue;
			}
			boundary_sat_axis(&interval, a, b, direction, n, available, &count, translated);
			if interval.lo >= interval.hi || last < interval.lo || t > interval.hi
			{
				return interval;
			}
		}
	}
	// placing the descriptor after its complete axis run keeps active-pair
	// references stable until the reduction releases this worker's node storage
	#assert(align_of(Boundary_SAT_Axis) >= align_of(Boundary_SAT_Entry));
	entry_slots :: (size_of(Boundary_SAT_Entry)+size_of(Boundary_SAT_Axis)-1)/size_of(Boundary_SAT_Axis);
	if count > 0 && count <= len(available)-entry_slots
	{
		entry := (^Boundary_SAT_Entry)(raw_data(available[count:]));
		entry^ = {a=a.resolved, b=b.resolved, axes=available[:count], next=bucket^};
		bucket^ = entry;
		geometry.available = available[count+entry_slots:];
	}
	return interval;
}

boundary_translated :: #force_inline proc "contextless" (input: Compound_Boundary_Leaf, motion: [3]f64) -> Compound_Boundary_Leaf
{
	a := input;
	a.center += motion;
	a.view.pose.position = boundary_f32(a.center);
	return a;
}

boundary_native :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf, margin: f32,
) -> (Convex_Contact_Manifold, Physics_Status)
{
	// both task and shape callback tables have their original native identity.
	// virtual calls bypass child policy and the persistent pair/cache owners
	pa, pb := a.view.pose, b.view.pose;
	pa.position = {};
	pb.position = boundary_f32(b.center-a.center);
	return collision_task_registry_test_convex(pair.tasks, a.type_id, b.type_id, a.view.shape, b.view.shape,
		pa, pb, margin, pair.shapes);
}

Boundary_Relation :: enum u8
{
	Unresolved,
	Separated,
	Touching,
	Positive,
}

boundary_signed_plane :: proc "contextless" (a, b: Compound_Boundary_Leaf, axis: [3]f64) -> f64
{
	min_a, _ := boundary_projection(a, axis);
	_, max_b := boundary_projection(b, axis);
	return min_a-max_b;
}

boundary_curved_relation :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf, direction: [3]f64,
) -> (Boundary_Relation, Physics_Status)
{
	if boundary_sphere_hull_pair(a, b) == .Present
	{
		return boundary_sphere_hull_relation(a, b, pair.geometry), .Ok;
	}
	gap_forward := boundary_signed_plane(a, b, direction);
	gap_reverse := boundary_signed_plane(a, b, -direction);
	if gap_forward >= 0 || gap_reverse >= 0
	{
		return .Separated if max(gap_forward, gap_reverse) > 0 else .Touching, .Ok;
	}
	manifold, status := boundary_native(pair, a, b, 0);
	if status != .Ok
	{
		return .Unresolved, status;
	}
	center := a.center-b.center;
	// the Float32 contact margin covers rounding of the normal/closest point.
	// contact existence alone never certifies that the two solids are apart
	if manifold.count == 0
	{
		e := boundary_error(a, b.center) + boundary_error(b, a.center);
		manifold, status = boundary_native(pair, a, b, f32(e));
		if status != .Ok
		{
			return .Unresolved, status;
		}
	}
	if manifold.count > 0
	{
		gap := boundary_signed_plane(a, b, boundary_f64(manifold.normal));
		if gap > 0
		{
			return .Separated, .Ok;
		}
		if gap == 0
		{
			return .Touching, .Ok;
		}
		for c in manifold.contacts[:manifold.count]
		{
			if c.depth > 0
			{
				return .Positive, .Ok;
			}
		}
	}
	// a segment strictly inside both solids certifies penetration when a
	// curved rim and a polyhedral corner lose the last native Float32 row.
	// a positive length on a tangent line alone would not suffice
	for origin in ([2][3]f64{a.center, b.center})
	{
		for scale in ([3]f64{0, f64(core_math.F32_EPSILON), -f64(core_math.F32_EPSILON)})
		{
			p := origin + center*scale;
			shrink := f64(core_math.F64_EPSILON)*(linalg.length(center)+linalg.length(p));
			ia := boundary_line(a, p, direction, -shrink);
			ib := boundary_line(b, p, direction, -shrink);
			if max(ia.lo, ib.lo) < min(ia.hi, ib.hi)
			{
				return .Positive, .Ok;
			}
		}
	}
	if center != {} && boundary_signed_plane(a, b, center) > 0
	{
		return .Separated, .Ok;
	}
	settings := distance_query_settings_default();
	result, distance_status := distance_query_convex_admitted(a.view, b.view, a.type_id, b.type_id,
		pair.shapes, settings, .Distance, {});
	if distance_status == .Ok && result.normal != {}
	{
		gap := boundary_signed_plane(a, b, boundary_f64(result.normal));
		if gap > 0
		{
			return .Separated, .Ok;
		}
		if gap == 0
		{
			return .Touching, .Ok;
		}
	}
	return .Unresolved, .Ok;
}

// extend an open component only through a pair strictly overlapping at t.
// exact endpoint tangency must not bridge an interval into the next obstacle
Boundary_Interval_Query :: enum u8
{
	Exit,
	Relation,
}

boundary_bounds_separated :: proc "contextless" (a, b: Compound_Boundary_Leaf, shift: [3]f64, margin: f64) -> Reference_State
{
	if a.resolved != nil && b.resolved != nil
	{
		for axis in 0..<3
		{
			lo_a, hi_a := a.center[axis]+a.resolved.minimum[axis], a.center[axis]+a.resolved.maximum[axis];
			lo_b, hi_b := b.center[axis]+b.resolved.minimum[axis], b.center[axis]+b.resolved.maximum[axis];
			if lo_a+shift[axis] > hi_b+margin || hi_a+shift[axis]+margin < lo_b
			{
				return .Present;
			}
		}
		return .Missing;
	}
	for axis in 0..<3
	{
		n: [3]f64;
		n[axis] = 1;
		lo_a, hi_a := boundary_projection(a, n);
		lo_b, hi_b := boundary_projection(b, n);
		if lo_a+shift[axis] > hi_b+margin || hi_a+shift[axis]+margin < lo_b
		{
			return .Present;
		}
	}
	return .Missing;
}

boundary_extension :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf, direction: [3]f64, t: f64,
	query: Boundary_Interval_Query = .Exit, incumbent: f64 = core_math.F64_MAX,
) -> (f64, Boundary_Relation, Physics_Status)
{
	// a resolved leaf's world-axis support intervals already certify most
	// nonparticipants, especially the siblings outside the original batch
	finite_sphere_hull := boundary_sphere_hull_pair(a, b) == .Present;
	if !finite_sphere_hull && boundary_bounds_separated(a, b, direction*t, 0) == .Present
	{
		return t, .Separated, .Ok;
	}
	interval: Boundary_Interval;
	if a.type_id == SPHERE_TYPE_ID && b.type_id == SPHERE_TYPE_ID
	{
		r := f64((^Sphere)(a.view.shape).radius) + f64((^Sphere)(b.view.shape).radius);
		interval = boundary_ball_line(a.center-b.center, direction, r);
	}
	else if boundary_face_count(a) != 0 && boundary_face_count(b) != 0
	{
		interval = boundary_poly_interval(a, b, direction, t, pair.geometry);
	}
	else
	{
		// a strictly separating projection is cheaper than invoking the
		// detailed curved task or refining an interval
		lo_a, hi_a := boundary_projection(a, direction);
		lo_b, hi_b := boundary_projection(b, direction);
		lo, hi := lo_b-hi_a, hi_b-lo_a;
		if !finite_sphere_hull && (t < lo || t > hi)
		{
			return t, .Separated, .Ok;
		}
		at := boundary_translated(a, direction*t);
		relation, status := boundary_curved_relation(pair, at, b, direction);
		if status != .Ok || relation != .Positive || query == .Relation
		{
			return t, relation, status;
		}
		// strict overlap at both endpoints keeps the entire interval inside
		// the same convex pair's overlap region
		if finite_sphere_hull && t < incumbent && incumbent < core_math.F64_MAX &&
			boundary_sphere_hull_relation(boundary_translated(a, direction*incumbent), b, pair.geometry) == .Positive
		{
			return incumbent, .Positive, .Ok;
		}
		lo = t;
		// the upper projected support may round back onto the shape.
		// advance to a distinct representable pose with a signed certificate
		upper := f32(hi);
		limit := core_math.inf_f32(1);
		for
		{
			above := boundary_translated(a, direction*f64(upper));
			if finite_sphere_hull
			{
				classification := boundary_sphere_hull_relation(above, b, pair.geometry);
				if classification == .Separated || classification == .Touching
				{
					break;
				}
			}
			else if boundary_signed_plane(above, b, direction) >= 0
			{
				break;
			}
			center := above.center;
			rounding: f64;
			for axis in 0..<3
			{
				p := f32(center[axis]);
				neighbor := core_math.nextafter_f32(p, limit if direction[axis] >= 0 else -limit);
				rounding += abs(f64(neighbor)-f64(p))*abs(direction[axis]);
			}
			next := core_math.nextafter_f32(f32(f64(upper)+rounding), limit);
			if !(next < limit)
			{
				return t, .Unresolved, .Ok;
			}
			upper = next;
		}
		hi = f64(upper);
		for
		{
			mid := f32((lo+hi)*0.5);
			if f64(mid) <= lo || f64(mid) >= hi
			{
				break;
			}
			test, s := boundary_curved_relation(pair, boundary_translated(a, direction*f64(mid)), b, direction);
			if s != .Ok
			{
				return t, .Unresolved, s;
			}
			if test == .Positive
			{
				lo = f64(mid);
			}
			else if test == .Unresolved
			{
				// an unresolved midpoint cannot certify air. keep the upper
				// certificate and refine from the penetrating side while
				// the translation changes a Float32 pose
				next := core_math.nextafter_f32(mid, upper);
				if f64(next) >= hi
				{
					break;
				}
				test, s = boundary_curved_relation(pair, boundary_translated(a, direction*f64(next)), b, direction);
				if s != .Ok || test == .Unresolved
				{
					return t, .Unresolved, s;
				}
				if test == .Positive
				{
					lo = f64(next);
				}
				else
				{
					hi = f64(next);
				}
			}
			else
			{
				hi = f64(mid);
			}
		}
		return hi, .Positive, .Ok;
	}
	if interval.lo < t && t < interval.hi
	{
		return interval.hi, .Positive, .Ok;
	}
	if interval.lo <= interval.hi && (t == interval.lo || t == interval.hi)
	{
		return t, .Touching, .Ok;
	}
	return t, .Separated, .Ok;
}

boundary_same_leaf :: #force_inline proc "contextless" (a, b: Compound_Boundary_Leaf) -> Reference_State
{
	return .Present if a.part == b.part && a.feature_part == b.feature_part && a.view.shape == b.view.shape &&
		a.view.pose.orientation == b.view.pose.orientation && a.center == b.center else .Missing;
}

boundary_exposure_error :: proc "contextless" (center, lo, hi: [3]f64) -> f64
{
	scale: f64;
	for k in 0..<3
	{
		scale += max(abs(lo[k]), abs(hi[k])) + max(abs(lo[k]-center[k]), abs(hi[k]-center[k]));
	}
	return 12*f64(core_math.F32_EPSILON)*scale + f64(core_math.F32_MIN);
}

boundary_exposure_candidates :: proc "contextless" (cursor: ^Compound_Boundary_Cursor,
	pair: ^Compound_Boundary_Pair, source: Compound_Boundary_Leaf, point: [3]f64)
{
	resolved := source.resolved;
	if resolved == nil || pair.geometry == nil || len(cursor.resolved) == 0 ||
		resolved.leaf.center != source.center
	{
		return;
	}
	geometry := pair.geometry;
	base := uintptr(raw_data(geometry.exposure_leaves));
	address := uintptr(resolved);
	if address < base || address-base >= uintptr(len(geometry.exposure_ranges)*size_of(Boundary_Resolved_Leaf))
	{
		return;
	}
	index := int((address-base)/size_of(Boundary_Resolved_Leaf));
	range := &geometry.exposure_ranges[index];
	if range.start < 0
	{
		return;
	}
	lo := source.center+resolved.minimum;
	hi := source.center+resolved.maximum;
	padding := 2*boundary_exposure_error(source.center, lo, hi);
	lo -= [3]f64{padding, padding, padding};
	hi += [3]f64{padding, padding, padding};
	for k in 0..<3
	{
		if point[k] < lo[k] || point[k] > hi[k]
		{
			return;
		}
	}
	if range.count < 0
	{
		source_error := boundary_exposure_error(source.center, lo, hi);
		start := geometry.exposure_ordinal_count;
		count: int;
		for &sibling, ordinal in cursor.resolved
		{
			if &sibling == resolved
			{
				continue;
			}
			center := sibling.leaf.center;
			error := source_error+boundary_exposure_error(center, lo, hi);
			disjoint: Reference_State;
			for k in 0..<3
			{
				if hi[k]+error < center[k]+sibling.minimum[k] || center[k]+sibling.maximum[k]+error < lo[k]
				{
					disjoint = .Present;
					break;
				}
			}
			if disjoint == .Present
			{
				continue;
			}
			if start+count == len(geometry.exposure_ordinals)
			{
				range.start = -1;
				return;
			}
			geometry.exposure_ordinals[start+count] = i32(ordinal);
			count += 1;
		}
		geometry.exposure_ordinal_count += count;
		range.start, range.count = i32(start), i32(count);
	}
	start := int(range.start);
	cursor.ordinals = geometry.exposure_ordinals[start:start+int(range.count)];
	cursor.selection = .Present;
}

boundary_exposed :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, root: Compound_Boundary_Root, source, opponent: Compound_Boundary_Leaf,
	point, outward: [3]f64,
) -> (Reference_State, Physics_Status)
{
	if root.type_id < COMPOUND_TYPE_ID
	{
		return .Present, .Ok;
	}
	cursor: Compound_Boundary_Cursor;
	status := collision_boundary_cursor(&cursor, root, pair);
	if status != .Ok
	{
		return .Missing, status;
	}
	boundary_exposure_candidates(&cursor, pair, source, point);
	for
	{
		sibling, found, s := collision_boundary_next(&cursor, pair);
		if s != .Ok || found == .Missing
		{
			return .Present, s;
		}
		if boundary_same_leaf(sibling, source) == .Present
		{
			continue;
		}
		error := boundary_error(sibling, point) + boundary_error(source, point);
		if sibling.resolved != nil
		{
			disjoint: Reference_State;
			for axis in 0..<3
			{
				lo := sibling.center[axis]+sibling.resolved.minimum[axis];
				hi := sibling.center[axis]+sibling.resolved.maximum[axis];
				if point[axis]+error < lo || hi+error < point[axis]
				{
					disjoint = .Present;
					break;
				}
			}
			if disjoint == .Present
			{
				continue;
			}
		}
		q := math.quaternion_conjugate(sibling.view.pose.orientation);
		local := boundary_rotate(q, point-sibling.center);
		largest := core_math.inf_f64(-1);
		if face_count := boundary_face_count(sibling); face_count > 0
		{
			for i in 0..<face_count
			{
				n, h := boundary_local_plane(sibling, i);
				largest = max(largest, linalg.dot(n, local)-h);
				if largest > error
				{
					break;
				}
			}
		}
		else
		{
			switch sibling.type_id
			{
			case SPHERE_TYPE_ID:
				largest = linalg.length(local)-f64((^Sphere)(sibling.view.shape).radius);
			case CAPSULE_TYPE_ID:
				cap := (^Capsule)(sibling.view.shape);
				local.y -= clamp(local.y, -f64(cap.half_length), f64(cap.half_length));
				largest = linalg.length(local)-f64(cap.radius);
			case CYLINDER_TYPE_ID:
				cyl := (^Cylinder)(sibling.view.shape);
				largest = max(core_math.sqrt(local.x*local.x+local.z*local.z)-f64(cyl.radius), abs(local.y)-f64(cyl.half_length));
			}
		}
		if largest > error
		{
			continue;
		}
		// at a shared edge a nearly sideways normal may leave both
		// solids immediately. it must also support the sibling there,
		// otherwise it resolves a feature hidden below the common roof
		_, hi := boundary_projection(sibling, outward);
		if hi-linalg.dot(point, outward) <= error
		{
			continue;
		}
		if largest <= 0
		{
			return .Missing, .Ok;
		}
		// positive opposite-plane residuals within the reconstruction
		// error can describe either a real gap or a shared boundary.
		// keep a representable fit for this particular finite opponent
		probe := opponent;
		lo, _ := boundary_projection(opponent, outward);
		signed := linalg.dot(point, outward)-lo;
		if signed <= error
		{
			// a speculative probe can be outside both solids at the actual
			// pose. check its finite width at incident contact along the
			// original normal before treating a rounded closure as a gap
			probe = boundary_translated(opponent, outward*(signed-2*error));
		}
		exit, relation, s0 := boundary_extension(pair, probe, source, outward, 0);
		if s0 != .Ok
		{
			return .Missing, s0;
		}
		if relation == .Positive
		{
			_, other, s1 := boundary_extension(pair, probe, sibling, outward, exit, .Relation);
			if s1 != .Ok
			{
				return .Missing, s1;
			}
			if other == .Positive
			{
				return .Missing, .Ok;
			}
		}
	}
}

Compound_Boundary_Contacts :: struct
{
	values: []Contact,
	count: int,
	regions: ^[MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact_Region_Row,
	sources: []i32,
}

// zero denotes an unrepresented source. equal projected values may come from
// different producers, including recoveries absent from the regional output
boundary_selected_source :: proc "contextless" (rows: []Contact, sources: []i32, selected: Contact) -> i32
{
	source: i32 = -1;
	for row, i in rows
	{
		if row == selected
		{
			if source >= 0 && source != sources[i]
			{
				return 0;
			}
			source = sources[i];
		}
	}
	return max(source, 0);
}

boundary_add_contact :: proc "contextless" (
	set: ^Compound_Boundary_Contacts, contact: Contact, region: Contact_Region_Row = {}, source: i32 = 0,
)
{
	for &old, i in set.values[:set.count]
	{
		if old.feature_id == contact.feature_id && old.normal == contact.normal && old.offset == contact.offset
		{
			if contact.depth > old.depth
			{
				old = contact;
				if set.regions != nil
				{
					set.regions[i] = region;
				}
				if set.sources != nil
				{
					set.sources[i] = source;
				}
			}
			return;
		}
	}
	if set.count == len(set.values)
	{
		// stream regenerated patch vertices into the existing four-point
		// ranking. five candidates use only local fixed-size references
		group: [MAXIMUM_MANIFOLD_CONTACT_COUNT+1]Contact;
		keys: [len(group)]u16;
		for i in 0..<MAXIMUM_MANIFOLD_CONTACT_COUNT
		{
			group[i] = set.values[set.count-MAXIMUM_MANIFOLD_CONTACT_COUNT+i];
			keys[i] = u16(i);
		}
		group[MAXIMUM_MANIFOLD_CONTACT_COUNT] = contact;
		keys[MAXIMUM_MANIFOLD_CONTACT_COUNT] = MAXIMUM_MANIFOLD_CONTACT_COUNT;
		result: Nonconvex_Contact_Manifold;
		_ = collision_reduction_rank_contacts(group[:], {memory=&keys[0], length=len(keys)},
			len(group), &result);
		if set.sources != nil
		{
			previous: [len(group)]i32;
			first := set.count-MAXIMUM_MANIFOLD_CONTACT_COUNT;
			for i in 0..<MAXIMUM_MANIFOLD_CONTACT_COUNT
			{
				previous[i] = set.sources[first+i];
			}
			previous[MAXIMUM_MANIFOLD_CONTACT_COUNT] = source;
			for c, i in result.contacts[:result.count]
			{
				set.sources[first+i] = boundary_selected_source(group[:], previous[:], c);
			}
		}
		if set.regions != nil
		{
			previous := set.regions^;
			for c, i in result.contacts[:result.count]
			{
				set.regions[i] = region;
				for j in 0..<MAXIMUM_MANIFOLD_CONTACT_COUNT
				{
					if c == group[j]
					{
						set.regions[i] = previous[j];
						break;
					}
				}
			}
		}
		set.count -= MAXIMUM_MANIFOLD_CONTACT_COUNT;
		for c in result.contacts[:result.count]
		{
			set.values[set.count] = c;
			set.count += 1;
		}
		return;
	}
	set.values[set.count] = contact;
	if set.regions != nil
	{
		set.regions[set.count] = region;
	}
	if set.sources != nil
	{
		set.sources[set.count] = source;
	}
	set.count += 1;
}

// recover each feature from a native detailed task at a limiting pose. a
// witness on operand A follows A back, independently of the witness on B
boundary_limit_contacts :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, dir: [3]f64, t: f64, speculative: Reference_State,
	set: ^Compound_Boundary_Contacts,
) -> Physics_Status
{
	motion := dir*t;
	ca: Compound_Boundary_Cursor;
	status := boundary_limit_cursor(&ca, pair.a, pair);
	if status != .Ok
	{
		return status;
	}
	best := core_math.inf_f64(1);
	for
	{
		a, found, sa := collision_boundary_next(&ca, pair);
		if sa != .Ok || found == .Missing
		{
			return sa;
		}
		v := boundary_translated(a, motion);
		actual_motion := v.center-a.center;
		if pair.fixed_a != nil && boundary_same_leaf(a, pair.fixed_a^) == .Missing
		{
			continue;
		}
		cb: Compound_Boundary_Cursor;
		status = boundary_limit_cursor(&cb, pair.b, pair);
		if status != .Ok
		{
			return status;
		}
		for
		{
			b, got, sb := collision_boundary_next(&cb, pair);
			if sb != .Ok
			{
				return sb;
			}
			if got == .Missing
			{
				break;
			}
			if (pair.fixed_b != nil && boundary_same_leaf(b, pair.fixed_b^) == .Missing) || boundary_region_omits(pair, a, b) == .Present
			{
				continue;
			}
			near := boundary_error(v, b.center) +
				boundary_error(b, v.center);
			margin := f64(pair.margin) if speculative == .Present else near + abs(t)*f64(core_math.F32_EPSILON);
			if boundary_bounds_separated(v, b, {}, min(best, margin)+near) == .Present
			{
				continue;
			}
			settings := distance_query_settings_default();
			settings.absolute_tolerance = max(f32(near*0.0625), core_math.F32_MIN);
			geometry, distance_status := distance_query_convex_admitted(v.view, b.view, v.type_id, b.type_id,
				pair.shapes, settings, .Distance, {});
			if distance_status == .Ok && geometry.state == .Separated && geometry.distance > 0
			{
				if f64(geometry.distance) > margin+near || f64(geometry.distance) > best+near
				{
					continue;
				}
				margin = min(margin, f64(geometry.distance)+near);
			}
			outward := core_math.nextafter_f32(f32(margin), core_math.inf_f32(1));
			manifold, s := boundary_native(pair, v, b, outward);
			if s != .Ok
			{
				return s;
			}
			if manifold.count == 0 || (pair.region != nil && pair.region.resolved == .Missing && boundary_region_source(pair, a, b, .Region) == .Missing)
			{
				continue;
			}
			n := boundary_f64(manifold.normal);
			length := linalg.length(n);
			if length == 0
			{
				continue;
			}
			n /= length;
			for row in manifold.contacts[:manifold.count]
			{
				anchor := v.center + boundary_f64(row.offset);
				p_a, valid_a := boundary_witness(v, anchor, -n);
				p_b, valid_b := boundary_witness(b, anchor, n);
				if valid_a == .Missing || valid_b == .Missing
				{
					continue;
				}
				gap := linalg.dot(p_a-p_b, n);
				if gap < -near || gap > margin+near || gap > best+near
				{
					continue;
				}
				p_a -= actual_motion;
				depth := linalg.dot(p_b-p_a, n);
				if (speculative == .Missing && depth <= 0) || (speculative == .Present && (depth > 0 || -depth > f64(pair.margin)))
				{
					continue;
				}
				exposed_a, exposure := boundary_exposed(pair, pair.a, a, b, p_a, -n);
				if exposure != .Ok
				{
					return exposure;
				}
				if exposed_a == .Missing
				{
					continue;
				}
				exposed_b, eb := boundary_exposed(pair, pair.b, b, a, p_b, n);
				if eb != .Ok
				{
					return eb;
				}
				if exposed_b == .Missing
				{
					continue;
				}
				if pair.region != nil
				{
					clear, path := boundary_region_path(pair, n, depth);
					if path != .Ok
					{
						return path;
					}
					if clear == .Missing
					{
						continue;
					}
				}
				if gap < best-near
				{
					set.count = 0;
				}
				best = min(best, gap);
				c := Contact{offset=boundary_f32(p_b), normal=boundary_f32(n), depth=f32(depth),
					feature_id=collision_child_feature_id(int(a.feature_part), int(b.feature_part), row.feature_id)};
				region: Contact_Region_Row;
				if set.regions != nil
				{
					region = {key=boundary_contact_region_key(a, b, n),
						point=boundary_contact_region_native_point(a, b, p_a, p_b, n, .Recovered), contact=c};
				}
				boundary_add_contact(set, c, region);
			}
		}
	}
}

Boundary_Recovery_Window :: struct
{
	a, b: [64]^Boundary_Resolved_Leaf,
	count_a, count_b: int,
	limit: f64,
	ready: Reference_State,
}

boundary_recovery_cursor :: proc "contextless" (
	cursor: ^Compound_Boundary_Cursor, root: Compound_Boundary_Root, pair: ^Compound_Boundary_Pair,
) -> Physics_Status
{
	w := pair.window;
	if w != nil && w.ready == .Present
	{
		cursor.next = 0;
		cursor.selection = .Present;
		cursor.selected = w.a[:w.count_a] if root == pair.a else w.b[:w.count_b];
		return .Ok;
	}
	return collision_boundary_cursor(cursor, root, pair);
}

// all subsequent candidate translations are bounded by the incumbent. include
// the first representable point beyond it and the limiting task's roundoff
// margin under both associations of center, local bound and translation
boundary_recovery_window :: proc "contextless" (pair: ^Compound_Boundary_Pair, limit: f64)
{
	w := pair.window;
	if w == nil || limit >= f64(core_math.F32_MAX) || len(pair.leaves_a) == 0 || len(pair.leaves_b) == 0 ||
	(w.limit > 0 && limit >= w.limit*0.5)
	{
		return;
	}
	w.limit = limit;
	w.ready = .Missing;
	w.count_a, w.count_b = 0, 0;
	reach := f64(core_math.nextafter_f32(f32(limit), core_math.inf_f32(1)));
	for &a in pair.leaves_a
	{
		if pair.fixed_a != nil && boundary_same_leaf(a.leaf, pair.fixed_a^) == .Missing
		{
			continue;
		}
		used: Reference_State;
		for &b in pair.leaves_b
		{
			if pair.fixed_b != nil && boundary_same_leaf(b.leaf, pair.fixed_b^) == .Missing
			{
				continue;
			}
			error := 2*(boundary_error(a.leaf, b.leaf.center)+boundary_error(b.leaf, a.leaf.center)) + 256*f64(core_math.F32_EPSILON)*reach;
			disjoint: Reference_State;
			for k in 0..<3
			{
				ac, bc := a.leaf.center[k], b.leaf.center[k];
				lo := min((ac+a.minimum[k])-reach, (ac-reach)+a.minimum[k]);
				hi := max((ac+a.maximum[k])+reach, (ac+reach)+a.maximum[k]);
				if lo > (bc+b.maximum[k])+error || hi+error < bc+b.minimum[k]
				{
					disjoint = .Present;
					break;
				}
			}
			if disjoint == .Present
			{
				continue;
			}
			if used == .Missing
			{
				if w.count_a == len(w.a)
				{
					return;
				}
				w.a[w.count_a] = &a;
				w.count_a += 1;
				used = .Present;
			}
			found: Reference_State;
			for stored in w.b[:w.count_b]
			{
				if stored == &b
				{
					found = .Present;
					break;
				}
			}
			if found == .Missing
			{
				if w.count_b == len(w.b)
				{
					return;
				}
				index := w.count_b;
				for index > 0 && uintptr(w.b[index-1]) > uintptr(&b)
				{
					w.b[index] = w.b[index-1];
					index -= 1;
				}
				w.b[index] = &b;
				w.count_b += 1;
			}
		}
	}
	w.ready = .Present;
}

Boundary_Recovery :: struct
{
	exit: f64,
	direction: [3]f64,
	manifold: Nonconvex_Contact_Manifold,
	tested: [16][3]f64,
	tested_count: int,
	regions: ^[MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact_Region_Row,
}

boundary_try_direction :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, direction: [3]f64, best: ^Boundary_Recovery,
) -> Physics_Status
{
	length := linalg.length(direction);
	if length == 0
	{
		return .Ok;
	}
	for checked in best.tested[:best.tested_count]
	{
		if linalg.cross(direction, checked) == {}
		{
			return .Ok;
		}
	}
	// exact collinear axes are common to boxes, parallel faces and raw
	// normals. once this small set fills, subsequent directions still run
	if best.tested_count < len(best.tested)
	{
		best.tested[best.tested_count] = direction;
		best.tested_count += 1;
	}
	for sign in ([2]f64{1, -1})
	{
		d := (sign/length)*direction;
		t, state, status := boundary_component_exit(pair, d, best.exit);
		if status != .Ok
		{
			return status;
		}
		if state != .Separated || t <= 0 || t >= best.exit
		{
			continue;
		}
		// check the first representable Float32 translation on the far side.
		// if another solid starts there, this is a joint tangent fit. its
		// zero-depth native features are recovered at the endpoint itself
		upper := f64(core_math.nextafter_f32(f32(t), core_math.inf_f32(1)));
		ca: Compound_Boundary_Cursor;
		status = boundary_recovery_cursor(&ca, pair.a, pair);
		if status != .Ok
		{
			return status;
		}
		use_t := upper;
		for use_t == upper
		{
			a, fa, sa := collision_boundary_next(&ca, pair);
			if sa != .Ok
			{
				return sa;
			}
			if fa == .Missing
			{
				break;
			}
			if pair.fixed_a != nil && boundary_same_leaf(a, pair.fixed_a^) == .Missing
			{
				continue;
			}
			cb: Compound_Boundary_Cursor;
			status = boundary_recovery_cursor(&cb, pair.b, pair);
			if status != .Ok
			{
				return status;
			}
			for
			{
				b, fb, sb := collision_boundary_next(&cb, pair);
				if sb != .Ok
				{
					return sb;
				}
				if fb == .Missing
				{
					break;
				}
				if (pair.fixed_b != nil && boundary_same_leaf(b, pair.fixed_b^) == .Missing) || boundary_region_omits(pair, a, b) == .Present
				{
					continue;
				}
				_, relation, s := boundary_extension(pair, a, b, d, upper, .Relation);
				if s != .Ok
				{
					return s;
				}
				if relation == .Positive || relation == .Unresolved
				{
					use_t = t;
					break;
				}
			}
		}
		out: Nonconvex_Contact_Manifold;
		recovered: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact_Region_Row;
		set := Compound_Boundary_Contacts{values=out.contacts[:], regions=&recovered if best.regions != nil else nil};
		status = boundary_limit_contacts(pair, d, use_t, .Missing, &set);
		if status != .Ok
		{
			return status;
		}
		if set.count > 0
		{
			out.count = i32(set.count);
			best.exit = t;
			boundary_recovery_window(pair, t);
			best.direction = d;
			best.manifold = out;
			if best.regions != nil
			{
				best.regions^ = recovered;
			}
		}
	}
	return .Ok;
}

boundary_recover :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, records: Collision_Batcher_Child_Storage,
	positive: Reference_State, set: ^Compound_Boundary_Contacts,
	limit: f64 = core_math.F64_MAX, exit_distance: ^f64 = nil, exit_direction: ^[3]f64 = nil,
	regions: ^Contact_Region_Output = nil,
) -> Physics_Status
{
	if positive == .Missing
	{
		if pair.margin == 0
		{
			return .Ok;
		}
		buffer: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact;
		fresh := Compound_Boundary_Contacts{values=buffer[:]};
		status := boundary_limit_contacts(pair, {}, 0, .Present, &fresh);
		if status != .Ok
		{
			return status;
		}
		for c in fresh.values[:fresh.count]
		{
			boundary_add_contact(set, c);
		}
		return .Ok;
	}
	prepared := boundary_prepare_active(pair);
	if prepared != .Ok
	{
		return prepared;
	}
	if limit < core_math.F64_MAX && pair.geometry != nil && pair.geometry.active_state == .Ready
	{
		for entry in pair.geometry.active
		{
			if entry.sat == nil || (pair.fixed_a != nil && boundary_same_leaf(entry.a.leaf, pair.fixed_a^) == .Missing) ||
			(pair.fixed_b != nil && boundary_same_leaf(entry.b.leaf, pair.fixed_b^) == .Missing) ||
			boundary_region_omits(pair, entry.a.leaf, entry.b.leaf) == .Present
			{
				continue;
			}
			contains: Reference_State = .Present;
			for axis in entry.sat.axes
			{
				slack := min(-axis.lo, axis.hi);
				if slack <= 0 || slack*slack <= (limit*limit)*linalg.dot(axis.normal, axis.normal)*(1+8*f64(core_math.F64_EPSILON))
				{
					contains = .Missing;
					break;
				}
			}
			if contains == .Present
			{
				// even this one exact current overlap contains the whole
				// translation ball. no direction can improve the patch bound
				return .Ok;
			}
		}
	}
	window: Boundary_Recovery_Window;
	previous := pair.window;
	pair.window = &window;
	defer pair.window = previous;
	reach := limit;
	if pair.region != nil && pair.region.resolved == .Present && pair.region.member_count > 0
	{
		reach = min(reach, pair.region.reach);
	}
	boundary_recovery_window(pair, reach);
	recovered: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact_Region_Row;
	best := Boundary_Recovery{exit=reach, regions=&recovered if regions != nil else nil};
	roots := [2]Compound_Boundary_Root{pair.a, pair.b};
	if pair.a.type_id >= COMPOUND_TYPE_ID && pair.b.type_id < COMPOUND_TYPE_ID
	{
		roots = {pair.b, pair.a};
	}
	// root axes come from the actual shape frames, so they co-rotate even
	// for a rotationally symmetric pair. child face axes and raw constraints
	// also compete. an exact tie keeps the first native ordering
	for root in roots
	{
		for axis in collision_pose_axes(root.pose)
		{
			status := boundary_try_direction(pair, boundary_f64(axis), &best);
			if status != .Ok
			{
				return status;
			}
		}
	}
	for i in 0..<int(records.length)
	{
		record := collision_child_storage_header(records, i);
		if record.contact_count > 0
		{
			status := boundary_try_direction(pair, boundary_f64(record.normal), &best);
			if status != .Ok
			{
				return status;
			}
		}
	}
	for root in roots
	{
		cursor: Compound_Boundary_Cursor;
		status := collision_boundary_cursor(&cursor, root, pair);
		if status != .Ok
		{
			return status;
		}
		for
		{
			leaf, found, s := collision_boundary_next(&cursor, pair);
			if s != .Ok
			{
				return s;
			}
			if found == .Missing
			{
				break;
			}
			if leaf.view.pose.orientation != root.pose.orientation
			{
				for axis in collision_pose_axes(leaf.view.pose)
				{
					status = boundary_try_direction(pair, boundary_f64(axis), &best);
					if status != .Ok
					{
						return status;
					}
				}
			}
			if leaf.type_id == CONVEX_HULL_TYPE_ID
			{
				for i in 0..<boundary_face_count(leaf)
				{
					n, _ := boundary_local_plane(leaf, i);
					status = boundary_try_direction(pair, boundary_rotate(leaf.view.pose.orientation, n), &best);
					if status != .Ok
					{
						return status;
					}
				}
			}
		}
	}
	if best.manifold.count == 0
	{
		return .Ok if limit < core_math.F64_MAX else .No_Convergence;
	}
	if exit_distance != nil
	{
		exit_distance^ = best.exit;
	}
	if exit_direction != nil
	{
		exit_direction^ = best.direction;
	}
	for row, i in best.manifold.contacts[:best.manifold.count]
	{
		source: i32;
		if regions != nil
		{
			region := recovered[i];
			status := collision_region_append(regions, region.key, region.point, row);
			if status != .Ok
			{
				return status;
			}
			source = i32(regions.count);
		}
		boundary_add_contact(set, row, source=source);
	}
	return .Ok;
}

boundary_record_operand :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, root: Compound_Boundary_Root, part: i32, unrestricted: Reference_State,
) -> (Compound_Boundary_Root, i32, Physics_Status)
{
	if root.type_id < COMPOUND_TYPE_ID || unrestricted == .Present
	{
		return root, 0, .Ok;
	}
	_, child, status := shape_hierarchy_child(pair.shapes, root.shape, root.type_id, int(part), root.pose);
	return {child.shape, child.type_id, child.pose}, part, status;
}

boundary_record_leaf :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, root: Compound_Boundary_Root, part: i32, resolved: []Boundary_Resolved_Leaf,
	parent: ^Compound_Boundary_Root = nil,
) -> Compound_Boundary_Leaf
{
	ordinal := int(part);
	if parent != nil && pair.polyhedral == .Present
	{
		ordinal = boundary_descriptor_prefix(pair, parent^, root, part, resolved);
		if len(resolved) > 0
		{
			return resolved[ordinal].leaf;
		}
	}
	pose := root.pose;
	center := boundary_f64(root.pose.position)-boundary_f64(pair.origin);
	pose.position = boundary_f32(center);
	leaf := Compound_Boundary_Leaf{leaf={view={shape=root.shape, batch=&pair.shapes.batches[root.type_id], pose=pose}, type_id=root.type_id,
		part=part, feature_part=part}, center=center, ordinal=ordinal};
	if parent != nil && pair.polyhedral == .Present && parent.type_id < COMPOUND_TYPE_ID
	{
		leaf.part = -1;
	}
	index := int(part) if len(resolved) > 1 else 0;
	if index >= 0 && index < len(resolved)
	{
		item := &resolved[index];
		if item.leaf.view.shape == root.shape && item.leaf.view.pose.orientation == pose.orientation && item.leaf.center == center
		{
			leaf.resolved = item;
			leaf.ordinal = item.leaf.ordinal;
		}
	}
	return leaf;
}

collision_native_contact_regions :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, manifold: ^Convex_Contact_Manifold, regions: ^Contact_Region_Output,
) -> Physics_Status
{
	if regions == nil || manifold.count == 0 || manifold.normal == {}
	{
		return .Ok;
	}
	a := boundary_record_leaf(pair, pair.a, 0, nil);
	b := boundary_record_leaf(pair, pair.b, 0, nil);
	n := linalg.normalize(boundary_f64(manifold.normal));
	key := boundary_contact_region_key(a, b, n);
	for c, i in manifold.contacts[:manifold.count]
	{
		anchor := boundary_f64(c.offset);
		pa, fa := boundary_witness(a, anchor, -n);
		pb, fb := boundary_witness(b, anchor, n);
		if fa == .Missing || fb == .Missing
		{
			continue;
		}
		point := boundary_contact_region_native_point(a, b, pa, pb, n, .Native);
		status := collision_region_append(regions, key, point, {offset=c.offset, normal=manifold.normal, depth=c.depth, feature_id=c.feature_id});
		if status != .Ok
		{
			return status;
		}
		if regions.projected != nil
		{
			regions.projected[i] = i32(regions.count);
		}
	}
	return .Ok;
}

boundary_descriptor_prefix :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, root, subroot: Compound_Boundary_Root, part: i32, resolved: []Boundary_Resolved_Leaf,
) -> int
{
	if subroot == root || part <= 0
	{
		return 0;
	}
	if len(resolved) > int(part) && resolved[part].leaf.part == part
	{
		return int(part);
	}
	for item in resolved
	{
		if item.leaf.part == part
		{
			return item.leaf.ordinal;
		}
	}
	count: int;
	for index in 0..<int(part)
	{
		_, child, status := shape_hierarchy_child(pair.shapes, root.shape, root.type_id, index, root.pose);
		if status == .Ok
		{
			mask: u16;
			_ = collision_boundary_types({child.shape, child.type_id, child.pose}, pair.shapes, 0, &mask, &count);
		}
	}
	return count;
}

boundary_record_witnesses :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, root_a, root_b: Compound_Boundary_Root, part_a, part_b: i32, row: Contact,
	source: ^Contact_Region_Row,
) -> (out_a, out_b: Compound_Boundary_Leaf, p_a, p_b: [3]f64, found: Reference_State, status: Physics_Status)
{
	if source != nil
	{
		out_a, status = boundary_region_leaf_at(pair, pair.a, source.key.leaf_a);
		if status != .Ok
		{
			return;
		}
		out_b, status = boundary_region_leaf_at(pair, pair.b, source.key.leaf_b);
		return out_a, out_b, source.point.pa, source.point.pb, .Present, status;
	}
	n := boundary_f64(row.normal);
	if n == {}
	{
		return;
	}
	n /= linalg.length(n);
	anchor := boundary_f64(row.offset);
	if root_a.type_id < COMPOUND_TYPE_ID && root_b.type_id < COMPOUND_TYPE_ID
	{
		out_a = boundary_record_leaf(pair, root_a, part_a, pair.leaves_a, &pair.a);
		out_b = boundary_record_leaf(pair, root_b, part_b, pair.leaves_b, &pair.b);
		a_found, b_found: Reference_State;
		p_a, a_found = boundary_witness(out_a, anchor, -n);
		p_b, b_found = boundary_witness(out_b, anchor, n);
		found = .Present if a_found == .Present && b_found == .Present else .Missing;
		return;
	}
	base_a, base_b: int;
	if pair.polyhedral == .Present
	{
		base_a = boundary_descriptor_prefix(pair, pair.a, root_a, part_a, pair.leaves_a);
		base_b = boundary_descriptor_prefix(pair, pair.b, root_b, part_b, pair.leaves_b);
	}
	ca: Compound_Boundary_Cursor;
	status = collision_boundary_cursor(&ca, root_a, pair);
	if status != .Ok
	{
		return;
	}
	score := core_math.inf_f64(1);
	for
	{
		a, fa, sa := collision_boundary_next(&ca, pair);
		if sa != .Ok || fa == .Missing
		{
			status = sa;
			return;
		}
		pa, wa := boundary_witness(a, anchor, -n);
		if wa == .Missing
		{
			continue;
		}
		if root_a != pair.a && part_a >= 0
		{
			a.feature_part ~= part_a;
			a.part = part_a;
		}
		a.ordinal += base_a;
		cb: Compound_Boundary_Cursor;
		status = collision_boundary_cursor(&cb, root_b, pair);
		if status != .Ok
		{
			return;
		}
		for
		{
			b, fb, sb := collision_boundary_next(&cb, pair);
			if sb != .Ok
			{
				status = sb;
				return;
			}
			if fb == .Missing
			{
				break;
			}
			pb, wb := boundary_witness(b, anchor, n);
			if wb == .Missing
			{
				continue;
			}
			if root_b != pair.b && part_b >= 0
			{
				b.feature_part ~= part_b;
				b.part = part_b;
			}
			b.ordinal += base_b;
			residual := abs(linalg.dot(pb-pa, n)-f64(row.depth));
			if residual < score
			{
				score = residual;
				out_a, out_b, p_a, p_b, found = a, b, pa, pb, .Present;
			}
		}
	}
}

boundary_region_leaf_at :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, root: Compound_Boundary_Root, ordinal: int,
) -> (Compound_Boundary_Leaf, Physics_Status)
{
	cursor: Compound_Boundary_Cursor;
	status := collision_boundary_cursor(&cursor, root, pair);
	if status != .Ok
	{
		return {}, status;
	}
	cursor.next = ordinal if len(cursor.resolved) > 0 else 0;
	for
	{
		leaf, found, next_status := collision_boundary_next(&cursor, pair);
		if next_status != .Ok || found == .Missing
		{
			return {}, next_status if next_status != .Ok else .Invalid_Description;
		}
		if leaf.ordinal == ordinal
		{
			return leaf, .Ok;
		}
	}
}

boundary_region_children_append :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, children: []Contact_Region_Row, regions: ^Contact_Region_Output,
) -> (Reference_State, Physics_Status)
{
	if regions == nil
	{
		return .Missing, .Ok;
	}
	exterior: Reference_State;
	for &row in children
	{
		row.parent_source = 0;
		a, sa := boundary_region_leaf_at(pair, pair.a, row.key.leaf_a);
		b, sb := boundary_region_leaf_at(pair, pair.b, row.key.leaf_b);
		if sa != .Ok || sb != .Ok
		{
			return .Missing, sa if sa != .Ok else sb;
		}
		n := boundary_f64(row.contact.normal);
		pa, pb := row.point.pa, row.point.pb;
		ea, exposure_a := boundary_exposed(pair, pair.a, a, b, pa, -n);
		eb, exposure_b := boundary_exposed(pair, pair.b, b, a, pb, n);
		if exposure_a != .Ok || exposure_b != .Ok
		{
			return .Missing, exposure_a if exposure_a != .Ok else exposure_b;
		}
		if ea == .Present && eb == .Present
		{
			inherited := row;
			inherited.point = boundary_contact_region_point(a, b, pa, pb, row.point.key);
			status := collision_region_append_row(regions, inherited);
			if status != .Ok
			{
				return .Missing, status;
			}
			row.parent_source = i32(regions.count);
			if row.contact.depth > 0
			{
				exterior = .Present;
			}
		}
	}
	return exterior, .Ok;
}

boundary_interface_axis :: proc "contextless" (a, b: Compound_Boundary_Leaf, normal: [3]f64) -> Reference_State
{
	if normal == {}
	{
		return .Missing;
	}
	lo_a, hi_a := boundary_projection(a, normal);
	lo_b, hi_b := boundary_projection(b, normal);
	depth := min(hi_a-lo_b, hi_b-lo_a);
	// bound the two rotated supports and the relative translation dot in
	// the leaf-pair frame. the absolute world or parent origin is absent
	scale := max(abs(lo_a), abs(hi_a))+max(abs(lo_b), abs(hi_b));
	for k in 0..<3
	{
		scale += abs(b.center[k]*normal[k]);
	}
	error := 8*f64(core_math.F32_EPSILON)*scale + f64(core_math.F32_MIN)*linalg.length(normal);
	return .Present if abs(depth) <= error else .Missing;
}

boundary_interface_overlap :: proc "contextless" (left, right: Compound_Boundary_Leaf, normal: [3]f64) -> Reference_State
{
	a, b := left, right;
	a.center = {};
	b.center = right.center-left.center;
	if boundary_interface_axis(a, b, normal) == .Present || boundary_interface_axis(a, b, b.center) == .Present
	{
		return .Present;
	}
	for leaf in ([2]Compound_Boundary_Leaf{a, b})
	{
		for i in 0..<boundary_face_count(leaf)
		{
			n, _ := boundary_local_plane(leaf, i);
			if boundary_interface_axis(a, b, boundary_rotate(leaf.view.pose.orientation, n)) == .Present
			{
				return .Present;
			}
		}
	}
	if boundary_face_count(a) > 0 && boundary_face_count(b) > 0
	{
		ea, eb: Boundary_Edges = ---, ---;
		boundary_edges(a, &ea);
		boundary_edges(b, &eb);
		for i in 0..<ea.count+ea.total-ea.scanned
		{
			u := boundary_edge_at(a, &ea, i);
			for j in 0..<eb.count+eb.total-eb.scanned
			{
				v := boundary_edge_at(b, &eb, j);
				if boundary_interface_axis(a, b, linalg.cross(u, v)) == .Present
				{
					return .Present;
				}
			}
		}
	}
	return .Missing;
}

Boundary_Group_Flag :: enum u8
{
	Exterior, Pending_A, Pending_B, Checked, Positive, Reached, Expanded, Interface, Raw, Conflicting,
	Region, Independent, Hull_Closure, Resolved_A, Resolved_B, Projected,
}
Boundary_Group_Flags :: bit_set[Boundary_Group_Flag; u16];

Boundary_Group_Records :: struct
{
	children: Collision_Batcher_Child_Storage,
	flags: Collision_Reduction_Candidate_Storage,
	flipped, unrestricted_a, unrestricted_b: Reference_State,
	offset_b: math.Vector3,
	patches: ^Compound_Boundary_Contacts,
	patch_origins: ^[MAXIMUM_MANIFOLD_CONTACT_COUNT]Collision_Reduction_Candidate_Reference,
	region_children: []Contact_Region_Row,
	head_a, head_b: []i32,
	next_a, next_b: []i32,
}

boundary_group_prepare :: proc "contextless" (pair: ^Compound_Boundary_Pair, records: ^Boundary_Group_Records)
{
	if len(pair.leaves_a) == 0 || len(pair.leaves_b) == 0 ||
		(pair.a.type_id >= COMPOUND_TYPE_ID && records.unrestricted_a == .Present) ||
		(pair.b.type_id >= COMPOUND_TYPE_ID && records.unrestricted_b == .Present)
	{
		return;
	}
	for leaves, side in ([2][]Boundary_Resolved_Leaf{pair.leaves_a, pair.leaves_b})
	{
		root := pair.a if side == 0 else pair.b;
		for &entry, ordinal in leaves
		{
			if (root.type_id >= COMPOUND_TYPE_ID && entry.leaf.part != i32(ordinal)) ||
				boundary_direct_resolved_leaf(root, entry.leaf) == .Missing
			{
				return;
			}
		}
	}
	length := int(records.children.length);
	a, b := len(pair.leaves_a), len(pair.leaves_b);
	required := a+b+2*length;
	storage := pair.geometry.exposure_ordinals;
	if required > len(storage)
	{
		return;
	}
	head_a, head_b := storage[:a], storage[a:a+b];
	next_a, next_b := storage[a+b:a+b+length], storage[a+b+length:required];
	for &entry in head_a
	{
		entry = -1;
	}
	for &entry in head_b
	{
		entry = -1;
	}
	for index := length-1; index >= 0; index -= 1
	{
		record := collision_child_storage_header(records.children, index);
		if record.contact_count == 0
		{
			continue;
		}
		ia := 0 if pair.a.type_id < COMPOUND_TYPE_ID else int(record.child_a);
		ib := 0 if pair.b.type_id < COMPOUND_TYPE_ID else int(record.child_b);
		if ia < 0 || ia >= a || ib < 0 || ib >= b
		{
			return;
		}
		next_a[index], next_b[index] = head_a[ia], head_b[ib];
		head_a[ia], head_b[ib] = i32(index), i32(index);
	}
	records.head_a, records.head_b = head_a, head_b;
	records.next_a, records.next_b = next_a, next_b;
	pair.geometry.exposure_ordinals = storage[required:];
}

boundary_group_read :: #force_inline proc "contextless" (records: ^Boundary_Group_Records, i, j: int) -> Boundary_Group_Flags
{
	packed := collision_candidate_storage_read(records.flags, i*MAXIMUM_MANIFOLD_CONTACT_COUNT+j).packed;
	return transmute(Boundary_Group_Flags)u16(packed);
}

boundary_group_write :: #force_inline proc "contextless" (records: ^Boundary_Group_Records, i, j: int, flags: Boundary_Group_Flags)
{
	collision_candidate_storage_write(records.flags, i*MAXIMUM_MANIFOLD_CONTACT_COUNT+j, {packed=u32(transmute(u16)flags)});
}

boundary_group_leaves :: proc "contextless" (pair: ^Compound_Boundary_Pair, records: ^Boundary_Group_Records, i, j: int,
) -> (Compound_Boundary_Leaf, Compound_Boundary_Leaf, Physics_Status)
{
	record := collision_child_storage_header(records.children, i);
	if records.head_a != nil
	{
		ia := 0 if pair.a.type_id < COMPOUND_TYPE_ID else int(record.child_a);
		ib := 0 if pair.b.type_id < COMPOUND_TYPE_ID else int(record.child_b);
		return pair.leaves_a[ia].leaf, pair.leaves_b[ib].leaf, .Ok;
	}
	ra, ia, sa := boundary_record_operand(pair, pair.a, record.child_a, records.unrestricted_a);
	rb, ib, sb := boundary_record_operand(pair, pair.b, record.child_b, records.unrestricted_b);
	if sa != .Ok || sb != .Ok
	{
		return {}, {}, sa if sa != .Ok else sb;
	}
	if ra.type_id < COMPOUND_TYPE_ID && rb.type_id < COMPOUND_TYPE_ID
	{
		return boundary_record_leaf(pair, ra, ia, pair.leaves_a, &pair.a), boundary_record_leaf(pair, rb, ib, pair.leaves_b, &pair.b), .Ok;
	}
	c := collision_reduction_record_contact(records.children, collision_reduction_candidate_reference(i, j));
	if records.flipped == .Present
	{
		c.offset = math.vector3_subtract(c.offset, records.offset_b);
		c.normal = math.vector3_negate(c.normal);
	}
	source := &records.region_children[record.region_index] if record.producer == .Child_Region else nil;
	a, b, _, _, _, status := boundary_record_witnesses(pair, ra, rb, ia, ib, c, source);
	return a, b, status;
}

Boundary_Group_Query :: enum u8
{
	Coverage,
	Response,
}

boundary_group_row :: proc "contextless" (records: ^Boundary_Group_Records, i, j: int) -> Contact
{
	c := collision_reduction_record_contact(records.children, collision_reduction_candidate_reference(i, j));
	if records.flipped == .Present
	{
		c.offset = math.vector3_subtract(c.offset, records.offset_b);
		c.normal = math.vector3_negate(c.normal);
	}
	return c;
}

boundary_group_connected :: proc "contextless" (pair: ^Compound_Boundary_Pair, a, b, finite: Compound_Boundary_Leaf) -> Reference_State
{
	if boundary_same_leaf(a, b) == .Present
	{
		return .Present;
	}
	g := pair.geometry;
	if g == nil || a.resolved == nil || b.resolved == nil || finite.resolved == nil
	{
		return boundary_common_region(a, b, finite);
	}
	for link in g.links[:g.link_count]
	{
		if link.a == a.resolved && link.b == b.resolved && link.finite == finite.resolved
		{
			return link.joined;
		}
	}
	joined := boundary_common_region(a, b, finite);
	if g.link_count < len(g.links)
	{
		g.links[g.link_count] = {a.resolved, b.resolved, finite.resolved, joined};
		g.link_count += 1;
	}
	return joined;
}

boundary_vertex_count :: #force_inline proc "contextless" (leaf: Compound_Boundary_Leaf) -> int
{
	return 8 if leaf.type_id == BOX_TYPE_ID else int((^Convex_Hull)(leaf.view.shape).point_count);
}

boundary_local_vertex :: proc "contextless" (leaf: Compound_Boundary_Leaf, i: int) -> [3]f64
{
	if leaf.type_id == BOX_TYPE_ID
	{
		box := (^Box)(leaf.view.shape);
		return {f64(box.half_width) if i&1 != 0 else -f64(box.half_width),
			f64(box.half_height) if i&2 != 0 else -f64(box.half_height),
			f64(box.half_length) if i&4 != 0 else -f64(box.half_length)};
	}
	return boundary_f64(convex_hull_get_point((^Convex_Hull)(leaf.view.shape), i));
}

boundary_vertex :: proc "contextless" (leaf: Compound_Boundary_Leaf, i: int) -> [3]f64
{
	return leaf.center+boundary_rotate(leaf.view.pose.orientation, boundary_local_vertex(leaf, i));
}

boundary_pivot_error :: #force_inline proc "contextless" (leaf: Compound_Boundary_Leaf, point: [3]f64) -> f64
{
	local := point-leaf.center;
	return 24*f64(core_math.F32_EPSILON)*(abs(local.x)+abs(local.y)+abs(local.z))+f64(core_math.F32_MIN);
}

// subdivision can put the same material junction on the edge of one stored
// hull and at the vertex of a second. both finite pairs must remain in contact
// through the first pair's actual separating interval in its native normal
boundary_rounded_pivot :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, a, b, ca, cb: Compound_Boundary_Leaf, side: Collision_Task_Route_Order,
	normal: [3]f64,
) -> (Reference_State, Physics_Status)
{
	source, neighbor, finite := a, ca, b;
	if side == .Flipped
	{
		source, neighbor, finite = b, cb, a;
	}
	if boundary_face_count(source) == 0 || boundary_face_count(neighbor) == 0 || boundary_face_count(finite) == 0 || normal == {}
	{
		return .Missing, .Ok;
	}
	d := linalg.normalize(normal);
	exit, initial, status := boundary_extension(pair, a, b, d, 0);
	if status != .Ok || initial != .Positive || exit > boundary_pivot_error(a, b.center)+boundary_pivot_error(b, a.center)
	{
		return .Missing, status;
	}
	_, continued, s := boundary_extension(pair, ca, cb, d, exit, .Relation);
	if s != .Ok || continued != .Positive
	{
		return .Missing, s;
	}
	leaves := [3]Compound_Boundary_Leaf{source, neighbor, finite};
	for leaf, k in leaves
	{
		u, v := leaves[(k+1)%3], leaves[(k+2)%3];
		for i in 0..<boundary_vertex_count(leaf)
		{
			p := boundary_vertex(leaf, i);
			e := boundary_pivot_error(leaf, p);
			eu, ev := boundary_pivot_error(u, p), boundary_pivot_error(v, p);
			// use an actual opponent vertex or a witness strictly inside
			// its reconstructed planes. only the two mating source cells
			// receive the junction's outward roundoff allowance
			su := -eu if k == 1 else e+eu;
			sv := -ev if k == 0 else e+ev;
			if boundary_line(u, p, {}, su).lo <= 0 && boundary_line(v, p, {}, sv).lo <= 0
			{
				return .Present, .Ok;
			}
		}
	}
	return .Missing, .Ok;
}

boundary_clearance_error :: proc "contextless" (a, b: Compound_Boundary_Leaf, n: [3]f64) -> f64
{
	x, y := a, b;
	x.center = {};
	y.center = b.center-a.center;
	lo_a, hi_a := boundary_projection(x, n);
	lo_b, hi_b := boundary_projection(y, n);
	scale := max(abs(lo_a), abs(hi_a))+max(abs(lo_b), abs(hi_b));
	for k in 0..<3
	{
		scale += abs(y.center[k]*n[k]);
	}
	return 8*f64(core_math.F32_EPSILON)*scale;
}

boundary_contact_clears :: proc "contextless" (pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf,
	contact: Contact, closure: Reference_State,
) -> (Reference_State, Physics_Status)
{
	if contact.depth <= 0
	{
		return .Missing, .Ok;
	}
	if closure == .Present
	{
		return .Present, .Ok;
	}
	n := linalg.normalize(boundary_f64(contact.normal));
	distance := f64(contact.depth)+boundary_clearance_error(a, b, n);
	_, relation, status := boundary_extension(pair, a, b, n, distance, .Relation);
	return .Present if relation == .Separated || relation == .Touching else .Missing, status;
}

boundary_group_offer :: proc "contextless" (pair: ^Compound_Boundary_Pair, records: ^Boundary_Group_Records,
	a, b: Compound_Boundary_Leaf, seed_i, i, j: int, flags: Boundary_Group_Flags, closure: Reference_State,
) -> (Reference_State, Physics_Status)
{
	if .Raw in flags || .Projected in flags
	{
		row := boundary_group_row(records, i, j);
		if .Raw in flags && .Exterior in flags && row.depth > 0 && collision_child_storage_header(records.children, seed_i).producer != .Projected
		{
			row_a, row_b, status := boundary_group_leaves(pair, records, i, j);
			if status != .Ok
			{
				return .Missing, status;
			}
			if boundary_same_leaf(a, row_a) == .Present && boundary_same_leaf(b, row_b) == .Present &&
				(pair.polyhedral == .Missing || (a.ordinal == row_a.ordinal && b.ordinal == row_b.ordinal))
			{
				return .Present, .Ok;
			}
		}
		clears, status := boundary_contact_clears(pair, a, b, row, closure);
		if clears == .Present || status != .Ok
		{
			return clears, status;
		}
	}
	origin := collision_reduction_candidate_reference(i, j);
	for c, k in records.patches.values[:records.patches.count]
	{
		if records.patch_origins[k] == origin
		{
			clears, status := boundary_contact_clears(pair, a, b, c, closure);
			if clears == .Present || status != .Ok
			{
				return clears, status;
			}
		}
	}
	return .Missing, .Ok;
}

boundary_contact_group :: proc "contextless" (pair: ^Compound_Boundary_Pair, records: ^Boundary_Group_Records,
	seed_i, seed_j: int, side: Collision_Task_Route_Order, query: Boundary_Group_Query, direction: [3]f64 = {},
) -> (Reference_State, Physics_Status)
{
	seed_a, seed_b, seed_status := boundary_group_leaves(pair, records, seed_i, seed_j);
	if seed_status != .Ok
	{
		return .Missing, seed_status;
	}
	closure := Reference_State.Present if .Interface in boundary_group_read(records, seed_i, seed_j) else Reference_State.Missing;
	// every contributing leaf contact already owns a candidate reference.
	// the marks are temporary, including for the streamed hierarchy path
	for i in 0..<int(records.children.length)
	{
		for j in 0..<int(collision_child_storage_header(records.children, i).contact_count)
		{
			f := boundary_group_read(records, i, j)-{.Reached, .Expanded};
			if i == seed_i && j == seed_j
			{
				f += {.Reached};
			}
			boundary_group_write(records, i, j, f);
		}
	}
	for
	{
		changed: Reference_State;
		for i in 0..<int(records.children.length)
		{
			for j in 0..<int(collision_child_storage_header(records.children, i).contact_count)
			{
				flags := boundary_group_read(records, i, j);
				if .Reached not_in flags || .Expanded in flags
				{
					continue;
				}
				if query == .Coverage && .Exterior in flags
				{
					covered, s := boundary_group_offer(pair, records, seed_a, seed_b, seed_i, i, j, flags, closure);
					if covered == .Present || s != .Ok
					{
						return covered, s;
					}
				}
				if query == .Response && (.Raw in flags || .Projected in flags) && linalg.dot(boundary_f64(boundary_group_row(records, i, j).normal), direction) < 0
				{
					flags += {.Conflicting};
				}
				boundary_group_write(records, i, j, flags+{.Expanded});
				a, b, status := boundary_group_leaves(pair, records, i, j);
				if status != .Ok
				{
					return .Missing, status;
				}
				source, opponent := a, b;
				if side == .Flipped
				{
					source, opponent = b, a;
				}
				last := int(records.children.length);
				next := records.next_a if side == .Flipped else records.next_b;
				first := 0;
				if next != nil
				{
					ordinal := max(0, int(opponent.part));
					head := records.head_a if side == .Flipped else records.head_b;
					first = int(head[ordinal]);
				}
				for k := first; k >= 0 && k < last; k = int(next[k]) if next != nil else k+1
				{
					for l in 0..<int(collision_child_storage_header(records.children, k).contact_count)
					{
						current := boundary_group_read(records, k, l);
						if .Reached in current || (.Checked in current && .Positive not_in current)
						{
							continue;
						}
						ca, cb, s := boundary_group_leaves(pair, records, k, l);
						if s != .Ok
						{
							return .Missing, s;
						}
						neighbor, finite := ca, cb;
						if side == .Flipped
						{
							neighbor, finite = cb, ca;
						}
						if neighbor.view.shape == nil || finite.view.shape == nil || boundary_same_leaf(opponent, finite) == .Missing
						{
							continue;
						}
						if .Checked not_in current
						{
							_, relation, test := boundary_extension(pair, ca, cb, {1, 0, 0}, 0, .Relation);
							if test != .Ok
							{
								return .Missing, test;
							}
							current += {.Checked};
							if relation == .Positive
							{
								current += {.Positive};
							}
							boundary_group_write(records, k, l, current);
						}
						if .Positive not_in current
						{
							continue;
						}
						connected := boundary_group_connected(pair, source, neighbor, finite);
						if connected == .Missing && query == .Coverage && closure == .Present
						{
							connected, s = boundary_rounded_pivot(pair, a, b, ca, cb, side, boundary_f64(boundary_group_row(records, i, j).normal));
							if s != .Ok
							{
								return .Missing, s;
							}
						}
						if connected == .Present
						{
							if query == .Coverage && .Exterior in current
							{
								covered, offer_status := boundary_group_offer(pair, records, seed_a, seed_b, seed_i, k, l, current, closure);
								if covered == .Present || offer_status != .Ok
								{
									return covered, offer_status;
								}
							}
							boundary_group_write(records, k, l, current+{.Reached});
							changed = .Present;
						}
					}
				}
			}
		}
		if changed == .Missing
		{
			if query == .Coverage
			{
				return boundary_group_patch_covers(pair, records, seed_i, seed_j, seed_a, seed_b);
			}
			return .Missing, .Ok;
		}
	}
}

boundary_patch_same_face :: proc "contextless" (leaf: Compound_Boundary_Leaf, outward, a, b, point: [3]f64) -> Reference_State
{
	ea, eb, ep := boundary_error(leaf, a), boundary_error(leaf, b), boundary_error(leaf, point);
	for i in 0..<boundary_face_count(leaf)
	{
		n, h := boundary_common_plane(leaf, i);
		if linalg.dot(n, outward) > 0 && abs(linalg.dot(n, a)-h) <= ea &&
			abs(linalg.dot(n, b)-h) <= eb && abs(linalg.dot(n, point)-h) <= ep
		{
			return .Present;
		}
	}
	return .Missing;
}

boundary_group_patch_covers :: proc "contextless" (pair: ^Compound_Boundary_Pair, records: ^Boundary_Group_Records,
	i, j: int, a, b: Compound_Boundary_Leaf,
) -> (Reference_State, Physics_Status)
{
	if boundary_face_count(a) == 0 || boundary_face_count(b) == 0
	{
		return .Missing, .Ok;
	}
	seed := boundary_group_row(records, i, j);
	n := linalg.normalize(boundary_f64(seed.normal));
	count := int(collision_child_storage_header(records.children, i).contact_count);
	target: f64;
	target_state: Reference_State;
	for shallow_i in 0..<count
	{
		flags := boundary_group_read(records, i, shallow_i);
		if .Raw not_in flags || .Exterior not_in flags || .Conflicting in flags
		{
			continue;
		}
		shallow := boundary_group_row(records, i, shallow_i);
		if shallow.normal != seed.normal || shallow.depth <= 0
		{
			continue;
		}
		shallow_a, shallow_b, status := boundary_group_leaves(pair, records, i, shallow_i);
		if status != .Ok
		{
			return .Missing, status;
		}
		if boundary_same_leaf(a, shallow_a) == .Missing || boundary_same_leaf(b, shallow_b) == .Missing
		{
			continue;
		}
		if target_state == .Missing
		{
			exit, relation, exit_status := boundary_extension(pair, a, b, n, 0);
			if exit_status != .Ok || relation != .Positive
			{
				return .Missing, exit_status;
			}
			target = exit-0.5*boundary_clearance_error(a, b, n);
			target_state = .Present;
		}
		if f64(shallow.depth) >= target
		{
			continue;
		}
		from := boundary_f64(shallow.offset);
		from_a, fa := boundary_witness(a, from, -n);
		from_b, fb := boundary_witness(b, from, n);
		if fa == .Missing || fb == .Missing
		{
			continue;
		}
		for deep_i in 0..<count
		{
			if .Raw in boundary_group_read(records, i, deep_i)
			{
				continue;
			}
			deep := boundary_group_row(records, i, deep_i);
			if deep.normal != shallow.normal || f64(deep.depth) <= target
			{
				continue;
			}
			deep_a, deep_b, deep_status := boundary_group_leaves(pair, records, i, deep_i);
			if deep_status != .Ok
			{
				return .Missing, deep_status;
			}
			if boundary_same_leaf(a, deep_a) == .Missing || boundary_same_leaf(b, deep_b) == .Missing
			{
				continue;
			}
			to := boundary_f64(deep.offset);
			to_a, ta := boundary_witness(a, to, -n);
			to_b, tb := boundary_witness(b, to, n);
			if ta == .Missing || tb == .Missing
			{
				continue;
			}
			fraction := (target-f64(shallow.depth))/(f64(deep.depth)-f64(shallow.depth));
			anchor := from+(to-from)*fraction;
			span_a, span_b := boundary_line(a, anchor, -n), boundary_line(b, anchor, n);
			if span_a.lo > span_a.hi || span_b.lo > span_b.hi
			{
				continue;
			}
			pa, pb := anchor-n*span_a.hi, anchor+n*span_b.hi;
			if boundary_patch_same_face(a, -n, from_a, to_a, pa) == .Missing ||
				boundary_patch_same_face(b, n, from_b, to_b, pb) == .Missing
			{
				continue;
			}
			ea, sa := boundary_exposed(pair, pair.a, a, b, pa, -n);
			if ea == .Missing || sa != .Ok
			{
				if sa != .Ok
				{
					return .Missing, sa;
				}
				continue;
			}
			eb, sb := boundary_exposed(pair, pair.b, b, a, pb, n);
			if sb != .Ok
			{
				return .Missing, sb;
			}
			if eb == .Present
			{
				witness := Contact{normal=shallow.normal, depth=f32(linalg.dot(pb-pa, n))};
				clears, clear_status := boundary_contact_clears(pair, a, b, witness, .Missing);
				if clears == .Present || clear_status != .Ok
				{
					return clears, clear_status;
				}
			}
		}
	}
	return .Missing, .Ok;
}

Boundary_Contact_Region :: struct
{
	records: ^Boundary_Group_Records,
	side: Collision_Task_Route_Order,
	independent: [16]Compound_Boundary_Leaf,
	members: [16]^Boundary_Resolved_Leaf,
	finite: [1]^Boundary_Resolved_Leaf,
	member_count: int,
	resolved: Reference_State,
	reach: f64,
	count: int,
	overflow: Reference_State,
}

// a limiting regional manifold can only come from a marked source leaf and
// its fixed finite opponent. keep their original hierarchy order. nested or
// uncached identities still use the marked native records at the candidate
boundary_direct_resolved_leaf :: proc "contextless" (root: Compound_Boundary_Root, leaf: Compound_Boundary_Leaf) -> Reference_State
{
	if leaf.resolved == nil
	{
		return .Missing;
	}
	if root.type_id < COMPOUND_TYPE_ID
	{
		return .Present;
	}
	if leaf.part < 0 || boundary_same_leaf(leaf, leaf.resolved.leaf) == .Missing
	{
		return .Missing;
	}
	children := (^Compound)(root.shape).children if root.type_id == COMPOUND_TYPE_ID else (^Big_Compound)(root.shape).children;
	return .Present if int(leaf.part) < int(children.length) && int(typed_index_type(children.memory[leaf.part].shape_index)) < COMPOUND_TYPE_ID else .Missing;
}

boundary_region_add_member :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, region: ^Boundary_Contact_Region, source: Compound_Boundary_Leaf,
)
{
	root := pair.a if region.side == .Expected else pair.b;
	if boundary_direct_resolved_leaf(root, source) == .Missing
	{
		region.resolved = .Missing;
		return;
	}
	r := source.resolved;
	index := region.member_count;
	for member, rank in region.members[:region.member_count]
	{
		if member == r
		{
			return;
		}
		if uintptr(member) > uintptr(r)
		{
			index = rank;
			break;
		}
	}
	if region.member_count == len(region.members)
	{
		region.resolved = .Missing;
		return;
	}
	for i := region.member_count; i > index; i -= 1
	{
		region.members[i] = region.members[i-1];
	}
	region.members[index] = r;
	region.member_count += 1;
	f := region.finite[0];
	span: [3]f64;
	scale: f64;
	for k in 0..<3
	{
		ac, bc := r.leaf.center[k], f.leaf.center[k];
		span[k] = max(abs((bc+f.maximum[k])-(ac+r.minimum[k])), abs((ac+r.maximum[k])-(bc+f.minimum[k])));
		scale += abs(ac)+abs(bc)+max(abs(r.minimum[k]), abs(r.maximum[k]))+max(abs(f.minimum[k]), abs(f.maximum[k]));
	}
	// at a limiting pose every center displacement component fits its two
	// support bounds plus twice the virtual contact error and one Float32 ulp
	// of travel. the error's three-component sums grow by at most 36 eps
	// times |motion|1. bound its norm and both center/bound associations
	error := boundary_error(r.leaf, f.leaf.center)+boundary_error(f.leaf, r.leaf.center);
	reach := (linalg.length(span)+4*error+128*f64(core_math.F64_EPSILON)*scale)/(1-256*f64(core_math.F32_EPSILON));
	region.reach = max(region.reach, reach);
}

boundary_limit_cursor :: proc "contextless" (
	cursor: ^Compound_Boundary_Cursor, root: Compound_Boundary_Root, pair: ^Compound_Boundary_Pair,
) -> Physics_Status
{
	region := pair.region;
	if region == nil || region.resolved == .Missing
	{
		return boundary_recovery_cursor(cursor, root, pair);
	}
	cursor.next = 0;
	cursor.selection = .Present;
	cursor.selected = region.finite[:];
	if (region.side == .Expected && root == pair.a) || (region.side == .Flipped && root == pair.b)
	{
		cursor.selected = region.members[:region.member_count];
	}
	return .Ok;
}

boundary_region_source :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf, flag: Boundary_Group_Flag,
) -> Reference_State
{
	region := pair.region;
	source := a if region.side == .Expected else b;
	for i in 0..<int(region.records.children.length)
	{
		for j in 0..<int(collision_child_storage_header(region.records.children, i).contact_count)
		{
			if flag not_in boundary_group_read(region.records, i, j)
			{
				continue;
			}
			ca, cb, status := boundary_group_leaves(pair, region.records, i, j);
			leaf := ca if region.side == .Expected else cb;
			if status == .Ok && boundary_same_leaf(leaf, source) == .Present
			{
				return .Present;
			}
		}
	}
	return .Missing;
}

boundary_region_omits :: #force_inline proc "contextless" (
	pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf,
) -> Reference_State
{
	region := pair.region;
	if region == nil
	{
		return .Missing;
	}
	source := a if region.side == .Expected else b;
	for leaf in region.independent[:region.count]
	{
		if boundary_same_leaf(leaf, source) == .Present
		{
			return .Present;
		}
	}
	if region.overflow == .Present
	{
		return boundary_region_source(pair, a, b, .Independent);
	}
	return .Missing;
}

// a projected face response can take a different direction from the virtual
// search. a local contact from a separate region cannot drive its finite
// opponent through a previously clear cell along its actual normal and depth
boundary_region_path :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, normal: [3]f64, depth: f64,
) -> (Reference_State, Physics_Status)
{
	half := normal*(0.5*depth);
	radius := max(abs(half.x), abs(half.y), abs(half.z));
	ca: Compound_Boundary_Cursor;
	status := collision_boundary_cursor(&ca, pair.a, pair);
	if status != .Ok
	{
		return .Missing, status;
	}
	for
	{
		a, found, sa := collision_boundary_next(&ca, pair);
		if sa != .Ok || found == .Missing
		{
			return .Present, sa;
		}
		cb: Compound_Boundary_Cursor;
		status = collision_boundary_cursor(&cb, pair.b, pair);
		if status != .Ok
		{
			return .Missing, status;
		}
		for
		{
			b, got, sb := collision_boundary_next(&cb, pair);
			if sb != .Ok
			{
				return .Missing, sb;
			}
			if got == .Missing
			{
				break;
			}
			if boundary_bounds_separated(a, b, half, radius) == .Present
			{
				continue;
			}
			// regional contacts are an optional polyhedral patch. a curved
			// obstacle in their swept bounds keeps the full recovery owner
			if boundary_face_count(a) == 0 || boundary_face_count(b) == 0
			{
				return .Missing, .Ok;
			}
			span := boundary_poly_interval(a, b, normal, 0, pair.geometry, depth);
			if 0 <= span.lo && span.lo < depth && span.lo < span.hi
			{
				return .Missing, .Ok;
			}
		}
	}
}

// a partly exposed polyhedral contact region can need an adjacent face even
// when its standing contact elsewhere on the same finite opponent is valid.
// a failed coverage traversal has already reached the entire affected region
boundary_region_contacts :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, groups: ^Boundary_Group_Records, seed_i, seed_j: int,
	side: Collision_Task_Route_Order, set: ^Compound_Boundary_Contacts, regions: ^Contact_Region_Output = nil,
) -> (Reference_State, Physics_Status)
{
	seed_a, seed_b, seed_status := boundary_group_leaves(pair, groups, seed_i, seed_j);
	if seed_status != .Ok
	{
		return .Missing, seed_status;
	}
	if boundary_face_count(seed_a) == 0 || boundary_face_count(seed_b) == 0
	{
		return .Missing, .Ok;
	}
	local := pair^;
	finite := seed_b;
	if side == .Expected && pair.b.type_id >= COMPOUND_TYPE_ID
	{
		local.fixed_b = &seed_b;
	}
	if side == .Flipped
	{
		finite = seed_a;
		if pair.a.type_id >= COMPOUND_TYPE_ID
		{
			local.fixed_a = &seed_a;
		}
	}
	region := Boundary_Contact_Region{records=groups, side=side};
	finite_root := pair.b if side == .Expected else pair.a;
	if pair.a != pair.b && boundary_direct_resolved_leaf(finite_root, finite) == .Present
	{
		region.finite[0] = finite.resolved;
		region.resolved = .Present;
	}
	exterior: Reference_State;
	for i in 0..<int(groups.children.length)
	{
		for j in 0..<int(collision_child_storage_header(groups.children, i).contact_count)
		{
			flags := boundary_group_read(groups, i, j)-{.Region, .Independent};
			if .Reached in flags
			{
				flags += {.Region};
				if region.resolved == .Present
				{
					a, b, member_status := boundary_group_leaves(pair, groups, i, j);
					if member_status != .Ok
					{
						return .Missing, member_status;
					}
					boundary_region_add_member(pair, &region, a if side == .Expected else b);
				}
				if .Exterior in flags && .Conflicting not_in flags && exterior == .Missing
				{
					found, status := boundary_group_offer(pair, groups, seed_a, seed_b, seed_i, i, j, flags, .Present);
					if status != .Ok
					{
						return .Missing, status;
					}
					exterior = found;
				}
			}
			boundary_group_write(groups, i, j, flags);
		}
	}
	if exterior == .Missing
	{
		return .Missing, .Ok;
	}
	for i in 0..<int(groups.children.length)
	{
		for j in 0..<int(collision_child_storage_header(groups.children, i).contact_count)
		{
			flags := boundary_group_read(groups, i, j);
			if .Positive not_in flags || .Region in flags || .Conflicting in flags
			{
				continue;
			}
			a, b, status := boundary_group_leaves(pair, groups, i, j);
			if status != .Ok
			{
				return .Missing, status;
			}
			source, opponent := a, b;
			if side == .Flipped
			{
				source, opponent = b, a;
			}
			if boundary_same_leaf(finite, opponent) == .Missing || boundary_face_count(source) == 0
			{
				continue;
			}
			cached: Reference_State;
			for leaf in region.independent[:region.count]
			{
				if boundary_same_leaf(leaf, source) == .Present
				{
					cached = .Present;
					break;
				}
			}
			if cached == .Present
			{
				continue;
			}
			resolved := Boundary_Group_Flag.Resolved_A if side == .Expected else Boundary_Group_Flag.Resolved_B;
			if resolved not_in flags
			{
				covered, search := boundary_contact_group(pair, groups, i, j, side, .Coverage);
				if search != .Ok
				{
					return .Missing, search;
				}
				if covered == .Missing
				{
					continue;
				}
			}
			boundary_group_write(groups, i, j, boundary_group_read(groups, i, j)+{.Independent});
			if region.count < len(region.independent)
			{
				region.independent[region.count] = source;
				region.count += 1;
			}
			else
			{
				region.overflow = .Present;
			}
		}
	}
	if region.count == 0
	{
		return .Missing, .Ok;
	}
	// only already positive pairs with an independent, adequate current
	// response are omitted. every initially clear or unresolved pair still
	// participates along the complete ray. witness exposure uses both roots
	local.region = &region;
	status := boundary_recover(&local, groups.children, .Present, set, regions=regions);
	if status != .Ok
	{
		return .Missing, .Ok if status == .No_Convergence else status;
	}
	for i in 0..<int(groups.children.length)
	{
		for j in 0..<int(collision_child_storage_header(groups.children, i).contact_count)
		{
			flags := boundary_group_read(groups, i, j);
			if .Region in flags
			{
				flags -= {.Pending_A} if side == .Expected else {.Pending_B};
				flags += {.Resolved_A} if side == .Expected else {.Resolved_B};
				boundary_group_write(groups, i, j, flags);
			}
		}
	}
	return .Present, .Ok;
}

collision_boundary_finish :: #force_no_inline proc "contextless" (
	pair: ^Compound_Boundary_Pair, policy: Reference_State,
	records: Collision_Batcher_Child_Storage, refs: Collision_Reduction_Candidate_Storage,
	mesh: ^Mesh, mesh_pose: Rigid_Pose, workspace: ^Collision_Mesh_Reduction_Workspace,
	flipped: Reference_State, result: ^Nonconvex_Contact_Manifold,
	unrestricted_a: Reference_State = .Missing, unrestricted_b: Reference_State = .Missing,
	regions: ^Contact_Region_Output = nil, region_children: []Contact_Region_Row = nil,
) -> Physics_Status
{
	raw_count, contributing_records: int;
	for i in 0..<int(records.length)
	{
		count := int(collision_child_storage_header(records, i).contact_count);
		raw_count += count;
		if count > 0
		{
			contributing_records += 1;
		}
	}
	leaf_counts: [2]int;
	require_siblings := Reference_State.Present if regions == nil else .Missing;
	qualified := Reference_State.Missing;
	if raw_count > 0 && policy == .Present && mesh == nil
	{
		qualified = collision_boundary_qualified(pair, require_siblings, &leaf_counts, &pair.polyhedral);
	}
	projected: Reference_State;
	if qualified == .Present && pair.polyhedral == .Present
	{
		top_a, top_b := 1, 1;
		if pair.a.type_id >= COMPOUND_TYPE_ID && unrestricted_a == .Missing
		{
			top_a, _ = collision_compound_child_count(pair.a.shape, pair.a.type_id);
		}
		if pair.b.type_id >= COMPOUND_TYPE_ID && unrestricted_b == .Missing
		{
			top_b, _ = collision_compound_child_count(pair.b.shape, pair.b.type_id);
		}
		if top_a == 1 && top_b == 1 && max(leaf_counts[0], leaf_counts[1]) > 1
		{
			projected = .Present;
		}
	}
	if qualified == .Missing || projected == .Present
	{
		position := pair.b.pose.position if flipped == .Present else pair.a.pose.position;
		status := collision_reduction_finish_records(records, refs, position, mesh, mesh_pose, workspace, result);
		if status != .Ok
		{
			return status;
		}
		if flipped == .Present
		{
			result^ = nonconvex_manifold_flip(result^);
		}
		// a unary wrapper adds no sibling exposure. its child already
		// certified both complete operands before projecting the result
		if projected == .Present && regions != nil
		{
			first_region := i32(regions.count);
			for row in region_children
			{
				status = collision_region_append_row(regions, row);
				if status != .Ok
				{
					return status;
				}
			}
			if regions.projected != nil
			{
				for selected, k in result.contacts[:result.count]
				{
					source: i32 = -1;
					for i in 0..<int(records.length)
					{
						record := collision_child_storage_header(records, i);
						for j in 0..<int(record.contact_count)
						{
							c := collision_reduction_record_contact(records, collision_reduction_candidate_reference(i, j));
							if flipped == .Present
							{
								c.offset = math.vector3_subtract(c.offset, result.offset_b);
								c.normal = math.vector3_negate(c.normal);
							}
							if c == selected
							{
								next := first_region+record.region_index+1 if record.producer == .Child_Region else i32(0);
								source = next if source < 0 || source == next else 0;
							}
						}
					}
					regions.projected[k] = max(source, 0);
				}
			}
		}
		return .Ok;
	}
	regions := regions if pair.polyhedral == .Present else nil;
	patch_workspace := Boundary_Patch_Workspace{pool=pair.pool};
	defer boundary_patch_reset(&patch_workspace);
	#assert(2*size_of(Collision_Mesh_Reduction_Node) >= MAXIMUM_MANIFOLD_CONTACT_COUNT*size_of(Contact));
	#assert(align_of(Collision_Mesh_Reduction_Node) >= align_of(Contact));
	capacity := min(len(workspace.nodes)*size_of(Collision_Mesh_Reduction_Node)/size_of(Contact), int(refs.length));
	if capacity < raw_count || capacity < MAXIMUM_MANIFOLD_CONTACT_COUNT
	{
		return .Capacity_Missing;
	}
	// a record can add at most one four-contact local recovery in addition
	// to its raw rows. clipped patches and the root recovery add four each.
	// the rest of this worker's node storage is free until reduction returns
	capacity = min(capacity, raw_count+MAXIMUM_MANIFOLD_CONTACT_COUNT*(contributing_records+2));
	storage := ([^]Contact)(raw_data(workspace.nodes))[:capacity];
	tail := uintptr(raw_data(workspace.nodes))+uintptr(capacity*size_of(Contact));
	bytes := len(workspace.nodes)*size_of(Collision_Mesh_Reduction_Node)-capacity*size_of(Contact);
	result_memory := uintptr(raw_data(workspace.results));
	result_bytes := len(workspace.results)*size_of(Collision_Mesh_Reduction_Result);
	sources: []i32;
	if regions != nil && regions.projected != nil
	{
		#assert(size_of(Collision_Mesh_Reduction_Result) >= MAXIMUM_MANIFOLD_CONTACT_COUNT*size_of(i32));
		sources = ([^]i32)(result_memory)[:capacity];
		result_memory += uintptr(capacity*size_of(i32));
		result_bytes -= capacity*size_of(i32);
	}
	geometry := Boundary_Geometry{
		available=boundary_scratch_view(Boundary_SAT_Axis, rawptr(tail), bytes),
		active=boundary_scratch_view(Boundary_Active_Pair, rawptr(result_memory), result_bytes),
	};
	pair.geometry = &geometry;
	defer pair.geometry = nil;
	source_bytes := len(workspace.sources)*size_of(Collision_Mesh_Reduction_Source);
	resolved := boundary_scratch_view(Boundary_Resolved_Leaf, raw_data(workspace.sources), source_bytes);
	leaf_count := leaf_counts[0]+leaf_counts[1];
	if leaf_count <= len(resolved)
	{
		a, b := resolved[:leaf_counts[0]], resolved[leaf_counts[0]:leaf_count];
		sa := boundary_resolve_leaves(pair, pair.a, a);
		sb := boundary_resolve_leaves(pair, pair.b, b);
		if sa != .Ok || sb != .Ok
		{
			return sa if sa != .Ok else sb;
		}
		pair.leaves_a, pair.leaves_b = a, b;
		source_start := uintptr(raw_data(workspace.sources));
		source_tail := uintptr(raw_data(resolved))+uintptr(leaf_count*size_of(Boundary_Resolved_Leaf));
		if source_tail >= source_start
		{
			available := source_bytes-int(source_tail-source_start);
			ranges := boundary_scratch_view(Boundary_Exposure_Range, rawptr(source_tail), available);
			if leaf_count <= len(ranges)
			{
				geometry.exposure_leaves = resolved[:leaf_count];
				geometry.exposure_ranges = ranges[:leaf_count];
				for &range in geometry.exposure_ranges
				{
					range = {count=-1};
				}
				range_tail := uintptr(raw_data(ranges))+uintptr(leaf_count*size_of(Boundary_Exposure_Range));
				geometry.exposure_ordinals = boundary_scratch_view(i32, rawptr(range_tail), available-int(range_tail-source_tail));
			}
		}
	}
	defer pair.leaves_a, pair.leaves_b = nil, nil;
	exterior, child_status := boundary_region_children_append(pair, region_children, regions);
	if child_status != .Ok
	{
		return child_status;
	}
	set := Compound_Boundary_Contacts{values=storage, sources=sources};
	patch_storage: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact;
	patch_sources: [MAXIMUM_MANIFOLD_CONTACT_COUNT]i32;
	patches := Compound_Boundary_Contacts{values=patch_storage[:], sources=patch_sources[:] if sources != nil else nil};
	buried, positive, pending, has_closures: Reference_State;
	patch_origins: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Collision_Reduction_Candidate_Reference;
	groups := Boundary_Group_Records{children=records, flags=refs, flipped=flipped,
		unrestricted_a=unrestricted_a, unrestricted_b=unrestricted_b, offset_b=result.offset_b,
		patches=&patches, patch_origins=&patch_origins, region_children=region_children};
	boundary_group_prepare(pair, &groups);
	for i in 0..<int(records.length)
	{
		record := collision_child_storage_header(records, i);
		if record.contact_count == 0
		{
			continue;
		}
		ra, ia, sa := boundary_record_operand(pair, pair.a, record.child_a, unrestricted_a);
		rb, ib, sb := boundary_record_operand(pair, pair.b, record.child_b, unrestricted_b);
		if sa != .Ok || sb != .Ok
		{
			return sa if sa != .Ok else sb;
		}
		affected_a, affected_b: Compound_Boundary_Leaf;
		first_a, first_b: Compound_Boundary_Leaf;
		affected, local_positive, covered_a, covered_b: Reference_State;
		affected_j: int;
		for j in 0..<int(record.contact_count)
		{
			boundary_group_write(&groups, i, j, {});
			c := collision_reduction_record_contact(records, collision_reduction_candidate_reference(i, j));
			if flipped == .Present
			{
				c.offset = math.vector3_subtract(c.offset, result.offset_b);
				c.normal = math.vector3_negate(c.normal);
			}
			source := &region_children[record.region_index] if record.producer == .Child_Region else nil;
			a, b, pa, pb, found, s := boundary_record_witnesses(pair, ra, rb, ia, ib, c, source);
			if s != .Ok
			{
				return s;
			}
			if j == 0
			{
				first_a, first_b = a, b;
			}
			if found == .Present
			{
				n := boundary_f64(c.normal);
				ea, es := boundary_exposed(pair, pair.a, a, b, pa, -n);
				if es != .Ok
				{
					return es;
				}
				eb, bs := boundary_exposed(pair, pair.b, b, a, pb, n);
				if bs != .Ok
				{
					return bs;
				}
				if ea == .Missing
				{
					covered_a = .Present;
				}
				if eb == .Missing
				{
					covered_b = .Present;
				}
				if ea == .Present && eb == .Present
				{
					selected_source := source.parent_source if source != nil else i32(0);
					if c.depth > 0
					{
						kind := Boundary_Group_Flag.Raw if record.producer == .Convex || (source != nil && source.point.key.kind == .Native) else .Projected;
						boundary_group_write(&groups, i, j, {.Exterior, kind});
						exterior = .Present;
						local_positive = .Present;
					}
					if regions != nil && len(region_children) == 0 && record.producer == .Convex
					{
						key := boundary_contact_region_key(a, b, n);
						point := boundary_contact_region_native_point(a, b, pa, pb, n, .Native);
						status := collision_region_append(regions, key, point, c);
						if status != .Ok
						{
							return status;
						}
						selected_source = i32(regions.count);
					}
					if set.count < len(set.values)
					{
						set.values[set.count] = c;
						if sources != nil
						{
							sources[set.count] = selected_source;
						}
						set.count += 1;
					}
					else
					{
						boundary_add_contact(&set, c, source=selected_source);
					}
					continue;
				}
			}
			affected = .Present;
			if a.view.shape != nil && b.view.shape != nil
			{
				affected_a, affected_b, affected_j = a, b, j;
			}
		}
		closure_a, closure_b := first_a, first_b;
		if affected == .Present
		{
			closure_a, closure_b = affected_a, affected_b;
		}
		origin := collision_reduction_candidate_reference(i, affected_j);
		normal := boundary_f64(boundary_group_row(&groups, i, affected_j).normal);
		closure, joined := boundary_hull_closure(pair, closure_a, closure_b, normal);
		if joined == .Present
		{
			boundary_group_write(&groups, i, affected_j, boundary_group_read(&groups, i, affected_j)+{.Hull_Closure});
			has_closures = .Present;
		}
		if affected == .Missing && pair.polyhedral == .Present
		{
			_, status := boundary_patch_native_axis(pair, closure_a, closure_b, normal, local_positive, joined, &closure,
				&patch_workspace, &patches, &patch_origins, origin, regions, &set,
				require_section=.Present if joined == .Missing else .Missing);
			if status != .Ok
			{
				return status;
			}
		}
		if affected == .Present
		{
			regenerated: Reference_State;
			if affected_a.view.shape != nil
			{
				_, actual, test := boundary_extension(pair, affected_a, affected_b, {1, 0, 0}, 0, .Relation);
				if test != .Ok
				{
					return test;
				}
				if actual == .Unresolved
				{
					// a speculative native row can carry a separating axis that
					// the zero-margin curved task no longer reports at this pose
					lo_a, hi_a := boundary_projection(affected_a, normal);
					lo_b, hi_b := boundary_projection(affected_b, normal);
					error := (boundary_error(affected_a, affected_b.center)+boundary_error(affected_b, affected_a.center))*linalg.length(normal);
					if !(max(lo_a-hi_b, lo_b-hi_a) > error)
					{
						return .No_Convergence;
					}
					actual = .Separated;
				}
				local_positive = .Present if actual == .Positive else .Missing;
				if pair.polyhedral == .Present
				{
					regenerated, test = boundary_patch_native_axis(pair, affected_a, affected_b, normal, local_positive,
						joined, &closure, &patch_workspace, &patches, &patch_origins, origin, regions, &set);
					if test != .Ok
					{
						return test;
					}
				}
				else if joined == .Present
				{
					buffer: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact;
					edges := Compound_Boundary_Contacts{values=buffer[:]};
					for side in ([2]Collision_Task_Route_Order{.Expected, .Flipped})
					{
						if (side == .Expected && pair.a.type_id < COMPOUND_TYPE_ID) || (side == .Flipped && pair.b.type_id < COMPOUND_TYPE_ID)
						{
							continue;
						}
						test = boundary_hull_edge_contacts(pair, &closure, side, local_positive, &edges);
						if test != .Ok
						{
							return test;
						}
					}
					for c in edges.values[:edges.count]
					{
						boundary_add_contact(&set, c);
						boundary_add_patch(&patches, &patch_origins, c, origin);
						if local_positive == .Missing || c.depth > 0
						{
							regenerated = .Present;
						}
					}
				}
				if regenerated == .Missing
				{
					regenerated, test = boundary_local_contacts(pair, affected_a, affected_b, local_positive,
						&patches, &patch_origins, origin, regions);
					if test != .Ok
					{
						return test;
					}
				}
			}
			else
			{
				return .No_Convergence;
			}
			if local_positive == .Present
			{
				flags := boundary_group_read(&groups, i, affected_j)+{.Checked, .Positive};
				if regenerated == .Present
				{
					flags += {.Exterior};
					exterior = .Present;
				}
				else
				{
					pending = .Present;
					if boundary_interface_overlap(affected_a, affected_b, boundary_f64(record.normal)) == .Present
					{
						flags += {.Interface};
					}
					if pair.a.type_id >= COMPOUND_TYPE_ID && (covered_a == .Present || covered_b == .Missing)
					{
						flags += {.Pending_A};
					}
					if pair.b.type_id >= COMPOUND_TYPE_ID && (covered_b == .Present || covered_a == .Missing)
					{
						flags += {.Pending_B};
					}
				}
				boundary_group_write(&groups, i, affected_j, flags);
			}
			else if regenerated == .Missing
			{
				if pair.a.type_id >= COMPOUND_TYPE_ID && pair.b.type_id >= COMPOUND_TYPE_ID && covered_a != covered_b
				{
					local := pair^;
					if covered_a == .Present
					{
						local.fixed_b = &affected_b;
					}
					else
					{
						local.fixed_a = &affected_a;
					}
					status := boundary_recover(&local, records, .Missing, &set);
					if status == .Ok
					{
						continue;
					}
					if status != .No_Convergence
					{
						return status;
					}
				}
				buried = .Present;
			}
		}
	}
	for pending == .Present
	{
		pending, positive = .Missing, .Missing;
		for i in 0..<int(records.length)
		{
			for j in 0..<int(collision_child_storage_header(records, i).contact_count)
			{
				flags := boundary_group_read(&groups, i, j);
				on_a, on_b := .Pending_A in flags, .Pending_B in flags;
				if !on_a && !on_b
				{
					continue;
				}
				covered := exterior;
				if covered == .Present
				{
					for side in ([2]Collision_Task_Route_Order{.Expected, .Flipped})
					{
						if (side == .Expected && !on_a) || (side == .Flipped && !on_b)
						{
							continue;
						}
						state, s := boundary_contact_group(pair, &groups, i, j, side, .Coverage);
						if s != .Ok
						{
							return s;
						}
						if state == .Missing
						{
							covered = .Missing;
							break;
						}
					}
				}
				if covered == .Present
				{
					boundary_group_write(&groups, i, j, boundary_group_read(&groups, i, j)-{.Pending_A, .Pending_B});
					continue;
				}
				if exterior == .Present && on_a != on_b
				{
					recovered, s := boundary_region_contacts(pair, &groups, i, j, .Expected if on_a else .Flipped, &set, regions);
					if s != .Ok
					{
						return s;
					}
					if recovered == .Present
					{
						// another independent region can now use this proved
						// response while recovering its own adjacent face
						pending = .Present;
						continue;
					}
				}
				if pair.a.type_id >= COMPOUND_TYPE_ID && pair.b.type_id >= COMPOUND_TYPE_ID && on_a != on_b
				{
					a, b, s := boundary_group_leaves(pair, &groups, i, j);
					if s != .Ok
					{
						return s;
					}
					local := pair^;
					if on_a
					{
						local.fixed_b = &b;
					}
					else
					{
						local.fixed_a = &a;
					}
					direction: [3]f64;
					s = boundary_recover(&local, records, .Present, &set, exit_direction=&direction,
						regions=regions if exterior == .Present else nil);
					if s == .Ok
					{
						_, test := boundary_contact_group(pair, &groups, i, j, .Expected if on_a else .Flipped, .Response, direction);
						if test != .Ok
						{
							return test;
						}
						boundary_group_write(&groups, i, j, boundary_group_read(&groups, i, j)-{.Pending_A, .Pending_B});
						continue;
					}
					if s != .No_Convergence
					{
						return s;
					}
				}
				positive = .Present;
			}
		}
		if positive == .Missing
		{
			break;
		}
	}
	maximum_patch_depth: f64;
	for c in patches.values[:patches.count]
	{
		maximum_patch_depth = max(maximum_patch_depth, f64(c.depth));
	}
	shorter_exit := maximum_patch_depth;
	global_storage: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact;
	global_sources: [MAXIMUM_MANIFOLD_CONTACT_COUNT]i32;
	global := Compound_Boundary_Contacts{values=global_storage[:], sources=global_sources[:] if sources != nil else nil};
	if maximum_patch_depth > 0 || positive == .Present
	{
		limit := core_math.F64_MAX if positive == .Present else maximum_patch_depth;
		direction: [3]f64;
		status := boundary_recover(pair, records, .Present, &global, limit, &shorter_exit, &direction,
			regions if exterior == .Present && positive == .Present else nil);
		if status != .Ok
		{
			return status;
		}
		if positive == .Present && global.count > 0
		{
			for i in 0..<int(records.length)
			{
				for j in 0..<int(collision_child_storage_header(records, i).contact_count)
				{
					flags := boundary_group_read(&groups, i, j);
					for side in ([2]Collision_Task_Route_Order{.Expected, .Flipped})
					{
						if (side == .Expected && .Pending_A not_in flags) || (side == .Flipped && .Pending_B not_in flags)
						{
							continue;
						}
						_, test := boundary_contact_group(pair, &groups, i, j, side, .Response, direction);
						if test != .Ok
						{
							return test;
						}
					}
				}
			}
		}
	}
	for c, i in patches.values[:patches.count]
	{
		if global.count == 0 || f64(c.depth) <= shorter_exit
		{
			boundary_add_contact(&set, c, source=patch_sources[i]);
		}
	}
	for c, i in global.values[:global.count]
	{
		boundary_add_contact(&set, c, source=global_sources[i]);
	}
	if buried == .Present && positive == .Missing
	{
		status := boundary_recover(pair, records, .Missing, &set);
		if status != .Ok
		{
			return status;
		}
	}
	result.offset_b = math.vector3_subtract(pair.b.pose.position, pair.a.pose.position);
	closure: Boundary_Hull_Closure;
	selected: ^Boundary_Hull_Closure;
	if has_closures == .Present && set.count > MAXIMUM_MANIFOLD_CONTACT_COUNT
	{
		found, status := boundary_rank_closure(pair, &groups, set.values[:set.count], result.offset_b, &closure);
		if status != .Ok
		{
			return status;
		}
		if found == .Present
		{
			selected = &closure;
		}
	}
	for i in 0..<set.count
	{
		collision_candidate_storage_write(refs, i, {packed=u32(i)});
	}
	status := collision_reduction_rank_hull_closure(set.values[:set.count], refs, result, selected, &pair.motion);
	if status == .Ok && sources != nil
	{
		for row, i in result.contacts[:result.count]
		{
			regions.projected[i] = boundary_selected_source(set.values[:set.count], sources, row);
		}
	}
	return status;
}

boundary_local_contacts :: proc "contextless" (pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf,
	positive: Reference_State, output: ^Compound_Boundary_Contacts,
	origins: ^[MAXIMUM_MANIFOLD_CONTACT_COUNT]Collision_Reduction_Candidate_Reference, origin: Collision_Reduction_Candidate_Reference,
	regions: ^Contact_Region_Output = nil,
) -> (Reference_State, Physics_Status)
{
	best := core_math.inf_f64(1);
	selected: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact;
	result := Compound_Boundary_Contacts{values=selected[:]};
	for side in ([2]Collision_Task_Route_Order{.Expected, .Flipped})
	{
		root := pair.b if side == .Expected else pair.a;
		if root.type_id < COMPOUND_TYPE_ID
		{
			continue;
		}
		source := b if side == .Expected else a;
		opponent := a if side == .Expected else b;
		for i in 0..<boundary_face_count(source)
		{
			local, _ := boundary_local_plane(source, i);
			n := linalg.normalize(boundary_rotate(source.view.pose.orientation, local));
			h := linalg.dot(n, boundary_face_vertex(source, i, 0));
			lo, hi := boundary_projection(opponent, n);
			depth := h-lo;
			if h > hi || depth < -f64(pair.margin) || (positive == .Missing && depth > 0) || abs(depth) > best
			{
				continue;
			}
			if depth > 0 && hi-h <= boundary_error(source, opponent.center)+boundary_error(opponent, source.center)
			{
				continue;
			}
			face := Boundary_Face_Contact{pair=pair, a=a, b=b, source=source, opponent=opponent,
				side=side, face=i, outward=n, height=h, depth=depth};
			buffer: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact;
			fresh := Compound_Boundary_Contacts{values=buffer[:]};
			_, status := boundary_face_native(&face, &fresh);
			if status != .Ok
			{
				return .Missing, status;
			}
			if fresh.count > 0
			{
				blocked, sb := boundary_face_entered_obstacle(&face);
				if sb != .Ok
				{
					return .Missing, sb;
				}
				if blocked == .Present
				{
					fresh.count = 0;
				}
			}
			status = boundary_face_patches(&face, &fresh);
			if status != .Ok
			{
				return .Missing, status;
			}
			if fresh.count == 0
			{
				continue;
			}
			if abs(depth) < best
			{
				best = abs(depth);
				result.count = 0;
			}
			for row in fresh.values[:fresh.count]
			{
				boundary_add_contact(&result, row);
			}
		}
	}
	for row in result.values[:result.count]
	{
		source: i32;
		if regions != nil
		{
			n := boundary_f64(row.normal);
			pb := boundary_f64(row.offset);
			pa := pb-n*f64(row.depth);
			if boundary_line(a, pa, {}, boundary_error(a, pa)).lo <= 0 &&
				boundary_line(b, pb, {}, boundary_error(b, pb)).lo <= 0
			{
				key := boundary_contact_region_key(a, b, n);
				point := boundary_contact_region_native_point(a, b, pa, pb, n, .Recovered);
				status := collision_region_append(regions, key, point, row);
				if status != .Ok
				{
					return .Missing, status;
				}
				source = i32(regions.count);
			}
		}
		boundary_add_patch(output, origins, row, origin, source);
	}
	return .Present if result.count > 0 else .Missing, .Ok;
}

boundary_add_patch :: proc "contextless" (
	output: ^Compound_Boundary_Contacts, origins: ^[MAXIMUM_MANIFOLD_CONTACT_COUNT]Collision_Reduction_Candidate_Reference,
	row: Contact, origin: Collision_Reduction_Candidate_Reference, source: i32 = 0,
)
{
	previous: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact;
	used := output.count;
	intrinsics.mem_copy_non_overlapping(&previous[0], raw_data(output.values), used*size_of(Contact));
	sources := origins^;
	boundary_add_contact(output, row, source=source);
	for kept, k in output.values[:output.count]
	{
		origins[k] = origin;
		for old, j in previous[:used]
		{
			if old == kept
			{
				origins[k] = sources[j];
				break;
			}
		}
	}
}

// these support planes follow the actual registered face rings in the pair frame
boundary_common_plane :: proc "contextless" (leaf: Compound_Boundary_Leaf, face: int) -> ([3]f64, f64)
{
	local, _ := boundary_local_plane(leaf, face);
	n := linalg.normalize(boundary_rotate(leaf.view.pose.orientation, local));
	return n, linalg.dot(n, boundary_face_vertex(leaf, face, 0));
}

Boundary_Hull_Closure :: struct
{
	pair: ^Compound_Boundary_Pair,
	a, b: Compound_Boundary_Leaf,
	face_a, face_b: int,
	na, nb, n: [3]f64,
	ha, hb: f64,
}

boundary_hull_facing :: proc "contextless" (leaf: Compound_Boundary_Leaf, normal: [3]f64) -> int
{
	best := -core_math.F64_MAX;
	face: int;
	for i in 0..<boundary_face_count(leaf)
	{
		n, _ := boundary_local_plane(leaf, i);
		score := linalg.dot(boundary_rotate(leaf.view.pose.orientation, n), normal);
		if score > best
		{
			best, face = score, i;
		}
	}
	return face;
}

boundary_hull_coincident :: proc "contextless" (
	leaf, other: Compound_Boundary_Leaf, face: int, n: [3]f64, h: f64,
) -> Reference_State
{
	for i in 0..<boundary_face_vertices(leaf, face)
	{
		p := boundary_face_vertex(leaf, face, i);
		if abs(linalg.dot(n, p)-h) > boundary_error(leaf, p)+boundary_error(other, p)
		{
			return .Missing;
		}
	}
	return .Present;
}

boundary_hull_closure :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf, normal: [3]f64,
) -> (group: Boundary_Hull_Closure, exists: Reference_State)
{
	if a.type_id != CONVEX_HULL_TYPE_ID || b.type_id != CONVEX_HULL_TYPE_ID || normal == {}
	{
		return;
	}
	group.pair, group.a, group.b = pair, a, b;
	group.face_a, group.face_b = boundary_hull_facing(a, -normal), boundary_hull_facing(b, normal);
	group.na, group.ha = boundary_common_plane(a, group.face_a);
	group.nb, group.hb = boundary_common_plane(b, group.face_b);
	if linalg.dot(group.na, group.nb) < 0 && boundary_hull_coincident(a, b, group.face_a, group.nb, group.hb) == .Present &&
	boundary_hull_coincident(b, a, group.face_b, group.na, group.ha) == .Present
	{
		group.n = group.nb if pair.a.type_id < COMPOUND_TYPE_ID else -group.na;
		exists = .Present;
	}
	return;
}

boundary_hull_closure_sibling :: proc "contextless" (
	group: ^Boundary_Hull_Closure, side: Collision_Task_Route_Order, pa, pb: [3]f64,
) -> Reference_State
{
	pair := group.pair;
	root, other_root := pair.a, pair.b;
	source, finite := group.a, group.b;
	point, other_point, outward := pa, pb, -group.n;
	other_face, other_n, other_h := group.face_b, group.nb, group.hb;
	if side == .Flipped
	{
		root, other_root = pair.b, pair.a;
		source, finite = group.b, group.a;
		point, other_point, outward = pb, pa, group.n;
		other_face, other_n, other_h = group.face_a, group.na, group.ha;
	}
	if root.type_id < COMPOUND_TYPE_ID
	{
		return .Missing;
	}
	cursor: Compound_Boundary_Cursor;
	if collision_boundary_cursor(&cursor, root, pair) != .Ok
	{
		return .Missing;
	}
	for
	{
		leaf, found, status := collision_boundary_next(&cursor, pair);
		if status != .Ok || found == .Missing
		{
			return .Missing;
		}
		if boundary_same_leaf(source, leaf) == .Present || boundary_face_count(leaf) == 0
		{
			continue;
		}
		error := boundary_error(leaf, point);
		if leaf.resolved != nil
		{
			local := point-leaf.center;
			if local.x < leaf.resolved.minimum.x-error || local.x > leaf.resolved.maximum.x+error ||
			local.y < leaf.resolved.minimum.y-error || local.y > leaf.resolved.maximum.y+error ||
			local.z < leaf.resolved.minimum.z-error || local.z > leaf.resolved.maximum.z+error
			{
				continue;
			}
		}
		if boundary_line(leaf, point, {}, error).lo > 0
		{
			continue;
		}
		face := boundary_hull_facing(leaf, outward);
		n, h := boundary_common_plane(leaf, face);
		if linalg.dot(n, outward) <= 0 || abs(linalg.dot(n, point)-h) > error ||
		boundary_hull_coincident(leaf, finite, face, other_n, other_h) == .Missing ||
		boundary_hull_coincident(finite, leaf, other_face, n, h) == .Missing
		{
			continue;
		}
		exposed, sa := boundary_exposed(pair, root, leaf, finite, point, outward);
		if sa != .Ok || exposed == .Missing
		{
			continue;
		}
		exterior, sb := boundary_exposed(pair, other_root, finite, leaf, other_point, -outward);
		if sb == .Ok && exterior == .Present
		{
			return .Present;
		}
	}
}

boundary_hull_closure_member :: proc "contextless" (group: ^Boundary_Hull_Closure, row: Contact) -> Reference_State
{
	if abs(linalg.dot(group.n, boundary_f64(row.normal))-1) > 32*f64(core_math.F32_EPSILON)
	{
		return .Missing;
	}
	pb := boundary_f64(row.offset);
	pa := pb-group.n*f64(row.depth);
	ea, eb := boundary_error(group.a, pa), boundary_error(group.b, pb);
	if abs(linalg.dot(group.na, pa)-group.ha) > ea+eb || abs(linalg.dot(group.nb, pb)-group.hb) > ea+eb
	{
		return .Missing;
	}
	on_a := boundary_line(group.a, pa, {}, ea).lo <= 0;
	on_b := boundary_line(group.b, pb, {}, eb).lo <= 0;
	if on_a && on_b
	{
		return .Present;
	}
	// the supporting region can extend across registered coplanar leaves.
	// the same finite opposing face still has to contain its actual witness
	if on_b
	{
		return boundary_hull_closure_sibling(group, .Expected, pa, pb);
	}
	if on_a
	{
		return boundary_hull_closure_sibling(group, .Flipped, pa, pb);
	}
	return .Missing;
}

boundary_rank_closure :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, records: ^Boundary_Group_Records, contacts: []Contact, offset_b: math.Vector3,
	selected: ^Boundary_Hull_Closure,
) -> (Reference_State, Physics_Status)
{
	found: Reference_State;
	best_closing, best_area: f64;
	for i in 0..<int(records.children.length)
	{
		for j in 0..<int(collision_child_storage_header(records.children, i).contact_count)
		{
			if .Hull_Closure not_in boundary_group_read(records, i, j)
			{
				continue;
			}
			a, b, status := boundary_group_leaves(pair, records, i, j);
			if status != .Ok
			{
				return .Missing, status;
			}
			group, joined := boundary_hull_closure(pair, a, b, boundary_f64(boundary_group_row(records, i, j).normal));
			if joined == .Missing
			{
				continue;
			}
			count: int;
			first, axis: [3]f64;
			width, area: f64;
			closing := -core_math.F64_MAX;
			for row in contacts
			{
				if boundary_hull_closure_member(&group, row) == .Missing
				{
					continue;
				}
				p := boundary_f64(row.offset);
				if count == 0
				{
					first = p;
				}
				v := p-first;
				area = max(area, linalg.length(linalg.cross(axis, v)));
				d := linalg.length(v);
				if d > width
				{
					width, axis = d, v;
				}
				closing = max(closing, f64(collision_reduction_contact_depth(row, offset_b, &pair.motion)-row.depth));
				count += 1;
			}
			error := boundary_error(a, first)+boundary_error(b, first);
			if count < 3 || closing < 0 || area <= width*error
			{
				continue;
			}
			if found == .Missing || closing > best_closing+error || (abs(closing-best_closing) <= error && area > best_area)
			{
				selected^ = group;
				best_closing, best_area, found = closing, area, .Present;
			}
		}
	}
	return found, .Ok;
}

// a registered incident edge can run through several separately exposed
// intervals even when both ends of the original clipped polygon are buried
boundary_hull_edge_end :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, root: Compound_Boundary_Root, source: Compound_Boundary_Leaf,
	p, delta: [3]f64, start, end: f64,
) -> (f64, Physics_Status)
{
	if root.type_id < COMPOUND_TYPE_ID
	{
		return end, .Ok;
	}
	c: Compound_Boundary_Cursor;
	status := collision_boundary_cursor(&c, root, pair);
	if status != .Ok
	{
		return end, status;
	}
	next := end;
	for
	{
		cover, found, s := collision_boundary_next(&c, pair);
		if s != .Ok || found == .Missing
		{
			return next, s;
		}
		if boundary_same_leaf(cover, source) == .Present
		{
			continue;
		}
		q, r := p+delta*start, p+delta*next;
		error := max(boundary_error(cover, p)+boundary_error(source, p), boundary_error(cover, p+delta)+boundary_error(source, p+delta));
		if cover.resolved != nil
		{
			disjoint: Reference_State;
			for axis in 0..<3
			{
				if max(q[axis], r[axis])+error < cover.center[axis]+cover.resolved.minimum[axis] ||
				min(q[axis], r[axis]) > cover.center[axis]+cover.resolved.maximum[axis]+error
				{
					disjoint = .Present;
					break;
				}
			}
			if disjoint == .Present
			{
				continue;
			}
		}
		span := boundary_line(cover, p, delta, error);
		if span.lo <= span.hi
		{
			if span.lo > start
			{
				next = min(next, span.lo);
			}
			if span.hi > start
			{
				next = min(next, span.hi);
			}
		}
	}
}

boundary_hull_edge_contacts :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, group: ^Boundary_Hull_Closure, side: Collision_Task_Route_Order,
	positive: Reference_State, set: ^Compound_Boundary_Contacts,
) -> Physics_Status
{
	source, incident := group.a, group.b;
	root_source, root_incident := pair.a, pair.b;
	face, n, h := group.face_b, group.na, group.ha;
	if side == .Flipped
	{
		source, incident = group.b, group.a;
		root_source, root_incident = pair.b, pair.a;
		face, n, h = group.face_a, group.nb, group.hb;
	}
	hull := (^Convex_Hull)(incident.view.shape);
	first, end, status := convex_hull_face_range_validated(hull, face);
	if status != .Ok
	{
		return status;
	}
	previous := int(hull.face_vertex_indices.memory[end-1]);
	q0 := boundary_face_vertex(incident, face, end-first-1);
	p0 := q0+n*(h-linalg.dot(n, q0));
	for ordinal in first..<end
	{
		current := int(hull.face_vertex_indices.memory[ordinal]);
		q1 := boundary_face_vertex(incident, face, ordinal-first);
		p1 := q1+n*(h-linalg.dot(n, q1));
		dp, dq := p1-p0, q1-q0;
		interval := boundary_line(source, p0, dp, max(boundary_error(source, p0), boundary_error(source, p1)));
		lo, hi := max(f64(0), interval.lo), min(f64(1), interval.hi);
		best: Contact;
		best_fraction: f64;
		for lo < hi
		{
			next, sa := boundary_hull_edge_end(pair, root_source, source, p0, dp, lo, hi);
			other, sb := boundary_hull_edge_end(pair, root_incident, incident, q0, dq, lo, next);
			next = other;
			if sa != .Ok || sb != .Ok
			{
				return sa if sa != .Ok else sb;
			}
			if next-lo > best_fraction
			{
				mid := lo+(next-lo)*0.5;
				p, q := p0+dp*mid, q0+dq*mid;
				pa, pb := p, q;
				if side == .Flipped
				{
					pa, pb = q, p;
				}
				depth := linalg.dot(pb-pa, group.n);
				if depth >= -f64(pair.margin) && (depth <= 0 || positive == .Present) &&
				boundary_line(source, p, {}, boundary_error(source, p)).lo <= 0
				{
					ea, ra := boundary_exposed(pair, pair.a, group.a, group.b, pa, -group.n);
					eb, rb := boundary_exposed(pair, pair.b, group.b, group.a, pb, group.n);
					if ra != .Ok || rb != .Ok
					{
						return ra if ra != .Ok else rb;
					}
					if ea == .Present && eb == .Present
					{
						feature := i32(collision_hull_pair_edge_feature_base(previous, current)+current);
						best = {offset=boundary_f32(pb), normal=boundary_f32(group.n), depth=f32(depth),
							feature_id=collision_child_feature_id(int(group.a.feature_part), int(group.b.feature_part), feature)};
						best_fraction = next-lo;
					}
				}
			}
			lo = next;
		}
		if best_fraction > 0
		{
			boundary_add_contact(set, best);
		}
		previous, p0, q0 = current, p1, q1;
	}
	return .Ok;
}

boundary_common_section :: proc "contextless" (
	leaves: [3]Compound_Boundary_Leaf, allowance: [3]f64, n, other: [3]f64, h, other_h: f64,
) -> Reference_State
{
	axis := linalg.cross(n, other);
	length_squared := linalg.dot(axis, axis);
	if length_squared == 0
	{
		return .Missing;
	}
	point := (linalg.cross(other, axis)*h + linalg.cross(axis, n)*other_h)/length_squared;
	direction := axis/core_math.sqrt(length_squared);
	common := boundary_unbounded();
	for leaf, i in leaves
	{
		span := boundary_line(leaf, point, direction, allowance[i]);
		common.lo = max(common.lo, span.lo);
		common.hi = min(common.hi, span.hi);
		if common.lo > common.hi
		{
			return .Missing;
		}
	}
	return .Present;
}

// the actual overlap cells can join inside the same finite opponent even when
// their source contact anchors lie on different sides of the joined faces
boundary_common_region :: proc "contextless" (a, b, opponent: Compound_Boundary_Leaf) -> Reference_State
{
	if boundary_same_leaf(a, b) == .Present
	{
		return .Present;
	}
	leaves := [3]Compound_Boundary_Leaf{a, b, opponent};
	counts := [3]int{boundary_face_count(a), boundary_face_count(b), boundary_face_count(opponent)};
	minimum, maximum: [3][3]f64;
	for leaf, i in leaves
	{
		for k in 0..<3
		{
			if leaf.resolved != nil
			{
				minimum[i][k] = leaf.center[k]+leaf.resolved.minimum[k];
				maximum[i][k] = leaf.center[k]+leaf.resolved.maximum[k];
			}
			else
			{
				axis: [3]f64;
				axis[k] = 1;
				minimum[i][k], maximum[i][k] = boundary_projection(leaf, axis);
			}
		}
	}
	lower, upper: [3]f64;
	for k in 0..<3
	{
		lower[k] = max(minimum[0][k], max(minimum[1][k], minimum[2][k]));
		upper[k] = min(maximum[0][k], min(maximum[1][k], maximum[2][k]));
	}
	error: [3]f64;
	for corner in 0..<8
	{
		point: [3]f64;
		for k in 0..<3
		{
			point[k] = minimum[2][k] if (corner&(1<<uint(k))) == 0 else maximum[2][k];
		}
		for leaf, i in leaves
		{
			error[i] = max(error[i], boundary_error(leaf, point));
		}
	}
	for k in 0..<3
	{
		if lower[k] > upper[k]+error[0]+error[1]+error[2]
		{
			return .Missing;
		}
	}
	// both incidence cells have already been proved strictly positive.
	// their actual closed sections join even at a narrow edge of the
	// finite opponent. Float32 seam uncertainty is considered separately
	if counts[2] > 0
	{
		center := 0.5*(lower+upper);
		interior: [3]f64;
		if boundary_line(a, center, {}).lo <= 0 && boundary_line(b, center, {}).lo <= 0 &&
		boundary_line(opponent, center, {}, interior[2]).lo <= 0
		{
			return .Present;
		}
		for leaf, i in leaves
		{
			for face in 0..<counts[i]
			{
				n, h := boundary_common_plane(leaf, face);
				for j in i..<3
				{
					start := face+1 if i == j else 0;
					for other_face in start..<counts[j]
					{
						other, other_h := boundary_common_plane(leaves[j], other_face);
						if boundary_common_section(leaves, interior, n, other, h, other_h) == .Present
						{
							return .Present;
						}
					}
				}
			}
		}
	}
	if counts[0] == 0 || counts[1] == 0 || counts[2] == 0
	{
		return .Missing;
	}

	// a plane pair with opposite normals and agreeing heights over the
	// opponent's bounds can represent one rounded mating face. clip its
	// section against all three actual solids using their reconstruction bounds
	center := 0.5*(minimum[2]+maximum[2]);
	extent := 0.5*(maximum[2]-minimum[2]);
	for face in 0..<counts[0]
	{
		n, h := boundary_common_plane(a, face);
		for opposite in 0..<counts[1]
		{
			m, mh := boundary_common_plane(b, opposite);
			if linalg.dot(n, m) >= 0
			{
				continue;
			}
			delta := n+m;
			disagreement := abs(linalg.dot(delta, center)-h-mh);
			for k in 0..<3
			{
				disagreement += abs(delta[k])*extent[k];
			}
			if disagreement > error[0]+error[1]
			{
				continue;
			}
			// the finite sections can meet at an actual registered corner.
			// in that case their plane-intersection line can round outside
			// both face rings. certify the two mating vertices directly
			for i in 0..<boundary_face_vertices(a, face)
			{
				p := boundary_face_vertex(a, face, i);
				if boundary_line(opponent, p, {}).lo > 0
				{
					continue;
				}
				for j in 0..<boundary_face_vertices(b, opposite)
				{
					q := boundary_face_vertex(b, opposite, j);
					difference := p-q;
					tolerance := boundary_error(a, p)+boundary_error(b, q);
					if linalg.dot(difference, difference) <= tolerance*tolerance && boundary_line(opponent, q, {}).lo <= 0
					{
						return .Present;
					}
				}
			}
			for leaf, i in leaves
			{
				for candidate in 0..<counts[i]
				{
					other, other_h := boundary_common_plane(leaf, candidate);
					if boundary_common_section(leaves, error, n, other, h, other_h+error[i]) == .Present
					{
						return .Present;
					}
				}
			}
		}
	}
	return .Missing;
}
