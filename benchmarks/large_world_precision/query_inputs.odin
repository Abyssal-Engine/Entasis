package large_world_precision




import physics "entasis:physics"
import cooking "entasis:cooking"

query_local_add_static :: proc(
	owner: ^Benchmark_Owner,
	shape: physics.Shape_Handle,
	logical_position: physics.Vector3,
	target_index: int,
) -> physics.Status
{
	global := global_from_local_fixture(owner, logical_position);
	handle: physics.Static_Handle;
	status: physics.Status;
	handle, status = candidate_static_add(owner, shape, global, .None);
	if status != .Ok
	{
		return status;
	}
	owner.query.target_collidables[target_index], status = physics.static_collidable_reference(
		&owner.world,
		handle,
	);
	if status != .Ok
	{
		return status;
	}
	owner.query.target_origins[target_index] = global;
	return .Ok;
}

query_local_import_mesh :: proc(owner: ^Benchmark_Owner) -> (physics.Shape_Handle, physics.Status)
{
	ctx: cooking.Cooking_Context;
	status := cooking.cooking_context_init(&ctx, 65_536);
	if status != .Ok
	{
		return {}, status;
	}
	triangles := [2]physics.Triangle{
		physics.triangle({-2, 0, -2}, {2, 0, -2}, {2, 0, 2}),
		physics.triangle({-2, 0, -2}, {2, 0, 2}, {-2, 0, 2}),
	};
	cooked: cooking.Cooked_Mesh;
	cooked, status = cooking.cook_mesh(&ctx, triangles[:]);
	if status != .Ok
	{
		_ = cooking.cooking_context_destroy(&ctx);
		return {}, status;
	}
	shape: physics.Shape_Handle;
	shape, status = cooking.cooked_mesh_import(&owner.world, &cooked);
	destroy_status := cooking.cooked_mesh_destroy(&cooked);
	context_status := cooking.cooking_context_destroy(&ctx);
	if status == .Ok
	{
		status = destroy_status;
	}
	if status == .Ok
	{
		status = context_status;
	}
	return shape, status;
}

query_local_build_fixture :: proc(owner: ^Benchmark_Owner) -> physics.Status
{
	status: physics.Status;
	owner.query.query_shape, status = physics.shape_add(
		&owner.world,
		physics.sphere(QUERY_SPHERE_RADIUS),
	);
	if status != .Ok
	{
		return status;
	}
	owner.query.target_shapes[0], status = physics.shape_add(
		&owner.world,
		physics.box(2, 2, 2),
	);
	if status != .Ok
	{
		return status;
	}
	compound_child_shape: physics.Shape_Handle;
	compound_child_shape, status = physics.shape_add(
		&owner.world,
		physics.box(1, 1, 1),
	);
	if status != .Ok
	{
		return status;
	}
	children := [2]physics.Compound_Child{
		physics.compound_child(compound_child_shape, physics.pose({0, 0, -1.5})),
		physics.compound_child(compound_child_shape, physics.pose({0, 0, 1.5})),
	};
	owner.query.target_shapes[1], status = physics.shape_import_compound(
		&owner.world,
		children[:],
	);
	if status != .Ok
	{
		return status;
	}
	owner.query.target_shapes[2], status = query_local_import_mesh(owner);
	if status != .Ok
	{
		return status;
	}
	positions := [QUERY_TARGET_COUNT]physics.Vector3{
		{-12, 0, 0},
		{0, 0, 0},
		{12, 0, 0},
	};
	for position, target_index in positions
	{
		status = query_local_add_static(
			owner,
			owner.query.target_shapes[target_index],
			position,
			target_index,
		);
		if status != .Ok
		{
			return status;
		}
	}
	status = physics.query_context_init(
		&owner.query.ctx,
		&owner.world,
		{pair_capacity=16, child_capacity=64, traversal_maximum_power=12, traversal_slots_per_power=4},
	);
	if status != .Ok
	{
		return status;
	}
	owner.query.state = .Ready;
	when PRECISION_NATIVE_GLOBAL
	{
		required: int;
		required, status = physics.global_bounds_stack_requirement(&owner.world);
		if status != .Ok
		{
			return status;
		}
		if required > len(owner.query.traversal_stack)
		{
			return .Capacity_Missing;
		}
	}
	return .Ok;
}

query_local_probe :: #force_inline proc "contextless" (
	target_index: int,
	jitter: f32,
) -> (physics.Vector3, f32, i32)
{
	switch target_index
	{
		case 0: return {-12, 0, jitter}, 1, 0;
		case 1: return {0, 0, -1.5+jitter}, 0.5, 0;
		case 2: return {12.75+jitter*0.25, 0, -0.5+jitter}, 0, 0;
	}
	unreachable();
}

query_local_generate_inputs :: proc(owner: ^Benchmark_Owner)
{
	for index in 0 ..< QUERY_COUNT
	{
		target_index := index % QUERY_TARGET_COUNT;
		jitter := f32((index/6)%17-8)*0.0075;
		probe, surface_y, child_index := query_local_probe(target_index, jitter);
		expectation := Query_Expectation.Hit;
		query_x := probe.x;
		if index%2 != 0
		{
			expectation = .Miss;
			query_x += 4;
		}
		ray_origin := physics.Vector3{query_x, 4, probe.z};
		owner.query.rays[index] = {
			origin=global_from_local_fixture(owner, ray_origin),
			direction={0, -1, 0},
			maximum_t=8,
			expectation=expectation,
			target_index=i32(target_index),
			child_index=child_index,
			expected_t=4-surface_y,
			expected_location=global_from_local_fixture(owner, {probe.x, surface_y, probe.z}),
			expected_normal={0, 1, 0},
		};
		sweep_child := child_index;
		if target_index == 0
		{
			sweep_child = -1;
		}
		owner.query.sweeps[index] = {
			origin=global_from_local_fixture(owner, ray_origin),
			velocity={0, -4, 0},
			maximum_t=2,
			expectation=expectation,
			target_index=i32(target_index),
			child_index=sweep_child,
			expected_t=(4-(surface_y+QUERY_SPHERE_RADIUS))/4,
			expected_location=global_from_local_fixture(owner, {probe.x, surface_y, probe.z}),
			expected_normal={0, 1, 0},
		};
		overlap_x := probe.x;
		if expectation == .Miss
		{
			overlap_x += 4;
		}
		owner.query.overlaps[index] = {
			origin=global_from_local_fixture(owner, {overlap_x, surface_y+0.15, probe.z}),
			expectation=expectation,
			target_index=i32(target_index),
		};
		gap := f32(0.5)+f32(index%8)*0.0625;
		query_origin := physics.Vector3{probe.x, surface_y+QUERY_SPHERE_RADIUS+gap, probe.z};
		distance_child := i32(-1);
		if target_index != 0
		{
			distance_child = child_index;
		}
		owner.query.distances[index] = {
			query_origin=global_from_local_fixture(owner, query_origin),
			target_origin=owner.query.target_origins[target_index],
			target_index=i32(target_index),
			child_index=distance_child,
			expected_distance=gap,
			expected_point_a=global_from_local_fixture(owner, {probe.x, surface_y+gap, probe.z}),
			expected_point_b=global_from_local_fixture(owner, {probe.x, surface_y, probe.z}),
			expected_normal={0, 1, 0},
		};
	}
}
