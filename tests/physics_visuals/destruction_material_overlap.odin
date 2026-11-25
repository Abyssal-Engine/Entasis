package physics_visuals

import "core:fmt"
import math "core:math"
import "core:slice"
import "core:testing"
import destruction "entasis:destruction"
import sim "entasis:internal/simulation"
import vectors "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"

Visual_Material_Vector :: [3]f64;

Visual_Material_Leaf_Kind :: enum u8
{
	Masonry, Terrain,
}

Visual_Material_Identity :: struct
{
	application: u64,
	shape: destruction.Session_Shape_Identity,
	kind: Visual_Material_Leaf_Kind,
}

Visual_Material_Leaf :: struct
{
	body: physics.Body_Handle,
	identity: Visual_Material_Identity,
	mobility: physics.Body_Mobility,
	child: int,
	pose: physics.Rigid_Pose,
	minimum, maximum: Visual_Material_Vector,
	points, normals, edges: [2]int,
}

Visual_Material_Pair :: struct
{
	leaves: [2]Visual_Material_Identity,
}

Visual_Material_Overlap_Run :: struct
{
	first_tick, last_tick: u64,
	first_input: int,
}

Visual_Material_Overlap :: struct
{
	leaves, terrain: [dynamic]Visual_Material_Leaf,
	points, normals, edges: [dynamic]Visual_Material_Vector,
	persistent: map[Visual_Material_Pair]Visual_Material_Overlap_Run,
	known_leaves: map[Visual_Material_Identity]sim.Reference_State,
	known_islands: map[destruction.Fracture_Token]sim.Reference_State,
	terrain_storage: [3]int,
	initial_mass, current_mass, minimum_new_core: f64,
	maximum_depth, maximum_publication_depth, maximum_terrain_depth: f64,
	first_excess_tick: u64,
	new_islands, new_leaves: int,
}

VISUAL_MATERIAL_ALLOWED_DEPTH :: 0.005;

VISUAL_MATERIAL_MAXIMUM_CONSECUTIVE_TICKS :: 30;

visual_material_overlap_destroy :: proc(overlap: ^Visual_Material_Overlap)
{
	delete(overlap.leaves);
	delete(overlap.terrain);
	delete(overlap.points);
	delete(overlap.normals);
	delete(overlap.edges);
	delete(overlap.persistent);
	delete(overlap.known_leaves);
	delete(overlap.known_islands);
}

visual_material_vector :: proc "contextless" (value: physics.Vector3) -> Visual_Material_Vector
{
	return {f64(value.x), f64(value.y), f64(value.z)};
}

visual_material_dot :: proc "contextless" (a, b: Visual_Material_Vector) -> f64
{
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

visual_material_cross :: proc "contextless" (a, b: Visual_Material_Vector) -> Visual_Material_Vector
{
	return {a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]};
}

visual_material_rotate :: proc "contextless" (p: Visual_Material_Vector, q: physics.Quaternion) -> Visual_Material_Vector
{
	axis: Visual_Material_Vector = {f64(q.x), f64(q.y), f64(q.z)};
	cross: Visual_Material_Vector = 2*visual_material_cross(axis, p);
	return p + f64(q.w)*cross + visual_material_cross(axis, cross);
}

visual_material_finite :: proc "contextless" (value: physics.Vector3) -> sim.Reference_State
{
	return .Present if abs(value.x) <= max(f32) && abs(value.y) <= max(f32) && abs(value.z) <= max(f32) else .Missing;
}

visual_material_collect_leaf :: proc(t: ^testing.T, overlap: ^Visual_Material_Overlap, leaf: Visual_Material_Leaf,
	hull: ^physics.Convex_Hull, material: ^physics.Convex_Hull, material_pose: physics.Rigid_Pose, tick: u64,
) -> physics.Status
{
	if material != nil &&
		!testing.expectf(t, hull.point_count == material.point_count,
			"tick=%d body=%v child=%d registered points=%d material points=%d", tick,
			leaf.body, leaf.child, hull.point_count, material.point_count)
	{
		return .Invalid_Description;
	}
	result: Visual_Material_Leaf = leaf;
	result.points[0] = len(overlap.points);
	result.normals[0] = len(overlap.normals);
	result.edges[0] = len(overlap.edges);
	result.minimum = {max(f64), max(f64), max(f64)};
	result.maximum = -result.minimum;
	for index in 0 ..< int(hull.point_count)
	{
		point: physics.Vector3 = physics.convex_hull_get_point(hull, index);
		relative: Visual_Material_Vector = visual_material_rotate(visual_material_vector(point), leaf.pose.orientation);
		world: Visual_Material_Vector = relative + visual_material_vector(leaf.pose.position);
		if material != nil
		{
			source: physics.Vector3 = physics.convex_hull_get_point(material, index);
			expected: Visual_Material_Vector = visual_material_rotate(
				visual_material_vector(source), material_pose.orientation) + visual_material_vector(material_pose.position);
			delta: Visual_Material_Vector = world - expected;
			if !testing.expectf(t, visual_material_dot(delta, delta) < 0.00001*0.00001,
				"tick=%d body=%v child=%d point=%d registered=%v material=%v", tick, leaf.body,
				leaf.child, index, world, expected)
			{
				return .Invalid_Description;
			}
		}
		append(&overlap.points, world);
		for axis in 0 ..< len(world)
		{
			result.minimum[axis] = min(result.minimum[axis], world[axis]);
			result.maximum[axis] = max(result.maximum[axis], world[axis]);
		}
	}
	faces: int = int(hull.face_start_indices.length);
	for face in 0 ..< faces
	{
		normal, _ := physics.convex_hull_get_face_plane(hull, face);
		append(&overlap.normals, visual_material_rotate(visual_material_vector(normal), leaf.pose.orientation));
		first: int = int(hull.face_start_indices.memory[face]);
		end: int = int(hull.face_start_indices.memory[face+1]) if face+1 < faces else int(hull.face_vertex_indices.length);
		ring: []i32 = hull.face_vertex_indices.memory[first:end];
		for head, edge in ring
		{
			tail: i32 = ring[(edge+1)%len(ring)];
			if head < tail
			{
				append(&overlap.edges, overlap.points[result.points[0]+int(tail)]-overlap.points[result.points[0]+int(head)]);
			}
		}
	}
	result.points[1] = len(overlap.points);
	result.normals[1] = len(overlap.normals);
	result.edges[1] = len(overlap.edges);
	append(&overlap.leaves, result);
	return .Ok;
}

visual_material_collect_native :: proc(t: ^testing.T, world: ^physics.World, session: ^destruction.Session,
	tokens: []destruction.Fracture_Token, overlap: ^Visual_Material_Overlap, tick: u64, phase: Visual_Material_Observation_Phase,
) -> physics.Status
{
	clear(&overlap.leaves);
	_ = resize(&overlap.points, overlap.terrain_storage[0]);
	_ = resize(&overlap.normals, overlap.terrain_storage[1]);
	_ = resize(&overlap.edges, overlap.terrain_storage[2]);
	overlap.current_mass = 0;
	for token in tokens
	{
		view, material_status := destruction.session_component_view(session, token);
		if !testing.expect_value(t, material_status, destruction.Session_Status.Ok)
		{
			return .Invalid_Description;
		}
		body: physics.Body_Handle = view.body;
		geometry: destruction.Session_Geometry = view.geometry;
		state, read := physics.body_get(world, body);
		if !testing.expect_value(t, read, physics.Status.Ok) ||
			!testing.expectf(t, visual_material_finite(state.pose.position) == .Present && visual_material_finite(state.velocity.linear) == .Present &&
				visual_material_finite(state.velocity.angular) == .Present && abs(state.pose.orientation.w) <= 1.00001 &&
				visual_material_finite({state.pose.orientation.x, state.pose.orientation.y, state.pose.orientation.z}) == .Present,
				"nonfinite body at tick=%d body=%v state=%v", tick, body, state)
		{
			return .Invalid_Description;
		}
		overlap.current_mass += f64(geometry.mass);
		if overlap.known_islands[token] == .Missing
		{
			if phase != .Initial && state.local_inertia.inverse_mass > 0
			{
				overlap.new_islands += 1;
			}
			overlap.known_islands[token] = .Present;
		}
		root: physics.Shape_Handle = state.collidable.shape;
		children, resolved := visual_material_native_children(world, root);
		if !testing.expect_value(t, resolved, physics.Status.Ok)
		{
			return .Invalid_Description;
		}
		if !testing.expectf(t, len(geometry.members) == (1 if len(children) == 0 else len(children)),
			"tick=%d body=%v native children=%d material children=%d", tick, body, len(children), len(geometry.members))
		{
			return .Invalid_Description;
		}
		for member, child in geometry.members
		{
			chunk := &geometry.asset.chunks[member];
			shape: physics.Shape_Handle = root;
			world_pose: physics.Rigid_Pose = state.pose;
			if len(children) != 0
			{
				registered := &children[child];
				shape = registered.shape_index;
				world_pose = physics.pose(physics.rigid_pose_transform(registered.local_position, state.pose),
					vectors.quaternion_concatenate(registered.local_orientation, state.pose.orientation));
			}
			hull, borrowed := physics.shape_borrow_typed(world, shape, physics.Convex_Hull);
			if !testing.expect_value(t, borrowed, physics.Status.Ok)
			{
				return .Invalid_Description;
			}
			material: ^physics.Convex_Hull;
			material_pose: physics.Rigid_Pose;
			if phase != .After_Step
			{
				material = &geometry.asset.shape_slots[chunk.shape_slot].hull;
				position: physics.Vector3 = vectors.vector3_subtract(chunk.local_pose.position, geometry.local_center);
				material_pose = physics.pose(physics.rigid_pose_transform(position, state.pose),
					vectors.quaternion_concatenate(chunk.local_pose.orientation, state.pose.orientation));
			}
			identity: Visual_Material_Identity = {application=geometry.application, shape=geometry.slot_identities[chunk.shape_slot]};
			mobility: physics.Body_Mobility = .Dynamic if state.local_inertia.inverse_mass > 0 else .Kinematic;
			leaf: Visual_Material_Leaf = {body=body, identity=identity, mobility=mobility, child=child, pose=world_pose};
			if overlap.known_leaves[identity] == .Missing
			{
				if phase != .Initial && visual_material_check_grain(t, overlap, hull, identity, tick) != .Ok
				{
					return .Invalid_Description;
				}
				overlap.known_leaves[identity] = .Present;
			}
			if visual_material_collect_leaf(t, overlap, leaf, hull, material, material_pose, tick) != .Ok
			{
				return .Invalid_Description;
			}
		}
	}
	return .Ok;
}

visual_material_native_children :: proc(world: ^physics.World, shape: physics.Shape_Handle) -> ([]physics.Compound_Child, physics.Status)
{
	info, inspected := physics.shape_inspect(world, shape);
	if inspected != .Ok
	{
		return nil, inspected;
	}
	switch info.type_id
	{
	case physics.SHAPE_TYPE_COMPOUND:
		compound, status := physics.shape_borrow_typed(world, shape, physics.Compound);
		if status != .Ok
		{
			return nil, status;
		}
		return compound.children.memory[:compound.children.length], .Ok;
	case physics.SHAPE_TYPE_BIG_COMPOUND:
		compound, status := physics.shape_borrow_typed(world, shape, physics.Big_Compound);
		if status != .Ok
		{
			return nil, status;
		}
		return compound.children.memory[:compound.children.length], .Ok;
	}
	return nil, .Ok;
}

visual_material_check_grain :: proc(t: ^testing.T, overlap: ^Visual_Material_Overlap,
	hull: ^physics.Convex_Hull, identity: Visual_Material_Identity, tick: u64,
) -> physics.Status
{
	diameter, scale: f64 = max(f64), 0;
	faces: int = int(hull.face_start_indices.length);
	for face in 0 ..< faces
	{
		first: int = int(hull.face_start_indices.memory[face]);
		end: int = int(hull.face_start_indices.memory[face+1]) if face+1 < faces else int(hull.face_vertex_indices.length);
		ring: []i32 = hull.face_vertex_indices.memory[first:end];
		origin: Visual_Material_Vector = visual_material_vector(physics.convex_hull_get_point(hull, int(ring[0])));
		area: Visual_Material_Vector;
		for corner in 1 ..< len(ring)-1
		{
			a: Visual_Material_Vector = visual_material_vector(physics.convex_hull_get_point(hull, int(ring[corner])));
			b: Visual_Material_Vector = visual_material_vector(physics.convex_hull_get_point(hull, int(ring[corner+1])));
			area += visual_material_cross(a-origin, b-origin);
			scale = max(scale, math.sqrt(visual_material_dot(a, a)), math.sqrt(visual_material_dot(b, b)));
		}
		length: f64 = math.sqrt(visual_material_dot(area, area));
		if !testing.expectf(t, length > 0, "tick=%d leaf=%v degenerate registered face=%d", tick, identity, face)
		{
			return .Invalid_Description;
		}
		outward, _ := physics.convex_hull_get_face_plane(hull, face);
		directed_area: Visual_Material_Vector = area if visual_material_dot(area, visual_material_vector(outward)) > 0 else -area;
		diameter = min(diameter, 2*visual_material_dot(directed_area, origin)/length);
		scale = max(scale, math.sqrt(visual_material_dot(origin, origin)));
	}
	overlap.new_leaves += 1;
	overlap.minimum_new_core = min(overlap.minimum_new_core, diameter);
	// polygon reconstruction uses the stored Float32 vertices
	error: f64 = 16*math.F32_EPSILON*scale;
	return .Ok if testing.expectf(t, diameter+error >= f64(assets.FRACTURE_MINIMUM_FRAGMENT_DIAMETER),
		"tick=%d leaf=%v registered grain core=%g m reconstruction error=%g m", tick, identity, diameter, error) else .Invalid_Description;
}

visual_material_collect_terrain :: proc(t: ^testing.T, world: ^physics.World, overlap: ^Visual_Material_Overlap) -> physics.Status
{
	native, status := physics.world_borrow_simulation(world);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	for handle in native.statics.index_to_handle.memory[:native.statics.count]
	{
		state, read := physics.static_get(world, handle);
		children, resolved := visual_material_native_children(world, state.shape);
		if !testing.expect_value(t, read, physics.Status.Ok) || !testing.expect_value(t, resolved, physics.Status.Ok)
		{
			return .Invalid_Description;
		}
		leaf: Visual_Material_Leaf = {
			body=physics.body_handle_invalid(), identity={application=u64(handle.value), kind=.Terrain},
			mobility=.Static, pose=state.pose,
		};
		if len(children) == 0
		{
			status = visual_material_collect_terrain_leaf(t, world, overlap, leaf, state.shape);
			if status != .Ok
			{
				return status;
			}
		}
		for child, index in children
		{
			leaf.child, leaf.identity.shape.ordinal = index, i32(index);
			leaf.pose = physics.pose(physics.rigid_pose_transform(child.local_position, state.pose),
				vectors.quaternion_concatenate(child.local_orientation, state.pose.orientation));
			status = visual_material_collect_terrain_leaf(t, world, overlap, leaf, child.shape_index);
			if status != .Ok
			{
				return status;
			}
		}
	}
	overlap.terrain_storage = {len(overlap.points), len(overlap.normals), len(overlap.edges)};
	return .Ok;
}

visual_material_collect_terrain_leaf :: proc(t: ^testing.T, world: ^physics.World, overlap: ^Visual_Material_Overlap,
	leaf: Visual_Material_Leaf, shape: physics.Shape_Handle,
) -> physics.Status
{
	info, inspected := physics.shape_inspect(world, shape);
	if !testing.expect_value(t, inspected, physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	if info.type_id == physics.SHAPE_TYPE_CONVEX_HULL
	{
		hull, borrowed := physics.shape_borrow_typed(world, shape, physics.Convex_Hull);
		if !testing.expect_value(t, borrowed, physics.Status.Ok) ||
			visual_material_collect_leaf(t, overlap, leaf, hull, nil, {}, 0) != .Ok
		{
			return .Invalid_Description;
		}
		append(&overlap.terrain, overlap.leaves[len(overlap.leaves)-1]);
		pop(&overlap.leaves);
		return .Ok;
	}
	box, borrowed := physics.shape_borrow_typed(world, shape, sim.Box);
	if !testing.expect_value(t, borrowed, physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	result: Visual_Material_Leaf = leaf;
	result.points[0], result.normals[0], result.edges[0] = len(overlap.points), len(overlap.normals), len(overlap.edges);
	result.minimum, result.maximum = max(f64), -max(f64);
	half: Visual_Material_Vector = {f64(box.half_width), f64(box.half_height), f64(box.half_length)};
	for corner in 0 ..< 8
	{
		local: Visual_Material_Vector;
		for axis in 0 ..< 3
		{
			local[axis] = half[axis] if (corner & (1 << u32(axis))) != 0 else -half[axis];
		}
		point: Visual_Material_Vector = visual_material_rotate(local, leaf.pose.orientation) + visual_material_vector(leaf.pose.position);
		append(&overlap.points, point);
		for axis in 0 ..< 3
		{
			result.minimum[axis], result.maximum[axis] = min(result.minimum[axis], point[axis]), max(result.maximum[axis], point[axis]);
		}
	}
	for axis in 0 ..< 3
	{
		direction: Visual_Material_Vector;
		direction[axis] = 1;
		normal: Visual_Material_Vector = visual_material_rotate(direction, leaf.pose.orientation);
		append(&overlap.normals, normal);
		append(&overlap.edges, normal);
	}
	result.points[1], result.normals[1], result.edges[1] = len(overlap.points), len(overlap.normals), len(overlap.edges);
	append(&overlap.terrain, result);
	return .Ok;
}

visual_material_project :: proc "contextless" (points: []Visual_Material_Vector, axis: Visual_Material_Vector) -> (lo, hi: f64)
{
	lo = visual_material_dot(points[0], axis);
	hi = lo;
	for point in points[1:]
	{
		projected: f64 = visual_material_dot(point, axis);
		lo, hi = min(lo, projected), max(hi, projected);
	}
	return;
}

visual_material_axis_depth :: proc "contextless" (a, b: []Visual_Material_Vector, axis: Visual_Material_Vector) -> f64
{
	length_squared: f64 = visual_material_dot(axis, axis);
	if length_squared == 0
	{
		return max(f64);
	}
	a_min, a_max := visual_material_project(a, axis);
	b_min, b_max := visual_material_project(b, axis);
	return min(a_max-b_min, b_max-a_min)/math.sqrt(length_squared);
}

visual_material_pair_depth :: proc "contextless" (overlap: ^Visual_Material_Overlap, a, b: ^Visual_Material_Leaf) -> f64
{
	a_points: []Visual_Material_Vector = overlap.points[a.points[0]:a.points[1]];
	b_points: []Visual_Material_Vector = overlap.points[b.points[0]:b.points[1]];
	depth: f64 = max(f64);
	for source in ([2]^Visual_Material_Leaf{a, b})
	{
		for axis in overlap.normals[source.normals[0]:source.normals[1]]
		{
			depth = min(depth, visual_material_axis_depth(a_points, b_points, axis));
			if depth <= 0
			{
				return depth;
			}
		}
	}
	for edge_a in overlap.edges[a.edges[0]:a.edges[1]]
	{
		for edge_b in overlap.edges[b.edges[0]:b.edges[1]]
		{
			depth = min(depth, visual_material_axis_depth(a_points, b_points, visual_material_cross(edge_a, edge_b)));
			if depth <= 0
			{
				return depth;
			}
		}
	}
	return depth;
}

visual_material_leaf_order :: proc(a, b: Visual_Material_Leaf) -> slice.Ordering
{
	return slice.cmp(a.minimum[0], b.minimum[0]);
}

visual_material_pair_identity :: proc "contextless" (a, b: Visual_Material_Identity) -> Visual_Material_Pair
{
	if a.kind < b.kind || (a.kind == b.kind && (a.application < b.application ||
		(a.application == b.application && (a.shape.sequence < b.shape.sequence ||
			(a.shape.sequence == b.shape.sequence && a.shape.ordinal <= b.shape.ordinal)))))
	{
		return {leaves={a, b}};
	}
	return {leaves={b, a}};
}

Visual_Material_Observation_Phase :: enum u8
{
	Initial,
	After_Step,
	After_Step_With_Material,
	After_Publication,
}

visual_material_observe :: proc(t: ^testing.T, world: ^physics.World, session: ^destruction.Session,
	tokens: []destruction.Fracture_Token, overlap: ^Visual_Material_Overlap, tick: u64, input: int,
	phase: Visual_Material_Observation_Phase,
) -> physics.Status
{
	if phase == .Initial
	{
		if visual_material_collect_terrain(t, world, overlap) != .Ok
		{
			return .Invalid_Description;
		}
		overlap.minimum_new_core = max(f64);
	}
	if visual_material_collect_native(t, world, session, tokens, overlap, tick, phase) != .Ok
	{
		return .Invalid_Description;
	}
	if phase == .Initial
	{
		overlap.initial_mass = overlap.current_mass;
		return .Ok;
	}
	if !testing.expectf(t, abs(overlap.current_mass-overlap.initial_mass) <= max(0.001, overlap.initial_mass*0.0001),
		"tick=%d initial mass=%g current mass=%g", tick, overlap.initial_mass, overlap.current_mass)
	{
		return .Invalid_Description;
	}
	slice.sort_by_cmp(overlap.leaves[:], visual_material_leaf_order);
	for &a, index in overlap.leaves
	{
		for &b in overlap.leaves[index+1:]
		{
			if a.maximum[0] <= b.minimum[0]
			{
				break;
			}
			if a.body != b.body &&
				visual_material_check_pair(t, world, overlap, &a, &b, tick, input, phase) != .Ok
			{
				return .Invalid_Description;
			}
		}
		if a.mobility == .Dynamic
		{
			for &terrain in overlap.terrain
			{
				if a.maximum[0] > terrain.minimum[0] && terrain.maximum[0] > a.minimum[0] &&
					visual_material_check_pair(t, world, overlap, &a, &terrain, tick, input, phase) != .Ok
				{
					return .Invalid_Description;
				}
			}
		}
	}
	return .Ok;
}

visual_material_check_pair :: proc(t: ^testing.T, world: ^physics.World, overlap: ^Visual_Material_Overlap,
	a, b: ^Visual_Material_Leaf, tick: u64, input: int, phase: Visual_Material_Observation_Phase,
) -> physics.Status
{
	if a.maximum[1] <= b.minimum[1] || b.maximum[1] <= a.minimum[1] ||
		a.maximum[2] <= b.minimum[2] || b.maximum[2] <= a.minimum[2]
	{
		return .Ok;
	}
	depth: f64 = visual_material_pair_depth(overlap, a, b);
	if phase == .After_Publication
	{
		overlap.maximum_publication_depth = max(overlap.maximum_publication_depth, depth);
		return .Ok;
	}
	if b.identity.kind == .Terrain
	{
		overlap.maximum_terrain_depth = max(overlap.maximum_terrain_depth, depth);
	}
	else
	{
		overlap.maximum_depth = max(overlap.maximum_depth, depth);
	}
	if depth <= VISUAL_MATERIAL_ALLOWED_DEPTH
	{
		return .Ok;
	}
	if overlap.first_excess_tick == 0
	{
		overlap.first_excess_tick = tick;
	}
	pair: Visual_Material_Pair = visual_material_pair_identity(a.identity, b.identity);
	history, tracked := overlap.persistent[pair];
	if !tracked || history.last_tick+1 != tick
	{
		history.first_tick, history.first_input = tick, input;
	}
	history.last_tick = tick;
	overlap.persistent[pair] = history;
	duration: u64 = tick-history.first_tick+1;
	if duration < VISUAL_MATERIAL_MAXIMUM_CONSECUTIVE_TICKS
	{
		return .Ok;
	}
	fmt.eprintfln("Registered penetration inputs=%d..%d ticks=%d..%d depth=%g m identities=%v body/child=%v/%d,%v/%d poses=%v,%v",
		history.first_input, input, history.first_tick, tick, depth, pair, a.body, a.child, b.body, b.child, a.pose, b.pose);
	fmt.eprintfln("Registered vertices A=%v B=%v", overlap.points[a.points[0]:a.points[1]], overlap.points[b.points[0]:b.points[1]]);
	if b.identity.kind == .Masonry
	{
		visual_material_print_solver_pair(world, a.body, b.body);
	}
	testing.expect(t, duration < VISUAL_MATERIAL_MAXIMUM_CONSECUTIVE_TICKS,
		"registered leaves exceeded 5 mm penetration for 30 successive steps");
	return .Invalid_Description;
}

visual_material_print_solver_pair :: proc(world: ^physics.World, body_a, body_b: physics.Body_Handle)
{
	count, capacity := physics.constraint_count(world);
	if capacity != .Ok
	{
		fmt.eprintfln("Registered solver constraint count status=%v", capacity);
		return;
	}
	constraints := make([]physics.Constraint_Info, count);
	defer delete(constraints);
	written, _, status := physics.constraint_enumerate(world, constraints);
	if status != .Ok
	{
		fmt.eprintfln("Registered solver constraint enumeration status=%v", status);
		return;
	}
	for constraint in constraints[:written]
	{
		data, observed := physics.solver_contact_data(world, constraint.handle);
		if observed != .Ok
		{
			continue;
		}
		a, route_a := physics.collidable_body_handle(data.pair_a);
		b, route_b := physics.collidable_body_handle(data.pair_b);
		if route_a == .Ok && route_b == .Ok && ((a == body_a && b == body_b) || (a == body_b && b == body_a))
		{
			fmt.eprintfln("Registered solver handle=%v body_a=%v body_b=%v contacts=%v", data.constraint, a, b,
				data.contacts[:data.contact_count]);
		}
	}
}

visual_material_solver_rows :: proc(t: ^testing.T, world: ^physics.World, expected: physics.Contact_Material, tick: u64) -> int
{
	count, capacity := physics.constraint_count(world);
	if !testing.expect_value(t, capacity, physics.Status.Ok)
	{
		return -1;
	}
	constraints := make([]physics.Constraint_Info, count);
	defer delete(constraints);
	written, _, status := physics.constraint_enumerate(world, constraints);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return -1;
	}
	rows: int;
	for constraint in constraints[:written]
	{
		data, observed := physics.solver_contact_data(world, constraint.handle);
		if !testing.expect_value(t, observed, physics.Status.Ok) ||
			!testing.expectf(t, data.material == expected, "tick=%d contact=%v material=%v expected=%v",
				tick, data.constraint, data.material, expected)
		{
			return -1;
		}
		rows += int(data.contact_count);
	}
	return rows;
}

visual_material_history_result :: proc(t: ^testing.T, overlap: ^Visual_Material_Overlap, scene: string, tick: u64)
{
	testing.expectf(t, overlap.new_leaves > 0 && overlap.new_islands > 0,
		"%s native ticks=%d registered no new leaves or islands, leaves=%d islands=%d", scene, tick, overlap.new_leaves, overlap.new_islands);
	fmt.printfln("%s registered ticks=%d mass=%g/%g new_leaves=%d new_islands=%d current_leaves=%d min_core_m=%g peak_masonry_m=%g peak_terrain_m=%g first_excess_tick=%d",
		scene, tick, overlap.initial_mass, overlap.current_mass, overlap.new_leaves, overlap.new_islands, len(overlap.leaves),
		overlap.minimum_new_core, overlap.maximum_depth, overlap.maximum_terrain_depth, overlap.first_excess_tick);
}
