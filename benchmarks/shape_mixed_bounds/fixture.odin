package shape_mixed_bounds

import physics "entasis:physics"
import cooking "entasis:cooking"

benchmark_world_description :: proc(worker_count: int, body_count: int = BODY_COUNT) -> physics.World_Description
{
	description := physics.world_description_default();
	description.gravity = {};
	description.damping = {};
	description.capacity = {
		bodies=i32(body_count),
		statics=1,
		inactive_body_sets=1,
		shapes_per_type=16,
		constraints=1024,
		initial_constraints_per_type_batch=16,
		minimum_constraints_per_body=8,
		broad_phase_candidates=i32(body_count * 2),
		pairs=i32(body_count * 2),
		collision_child_pairs=i32(body_count * 2),
		inactive_pairs=1,
		pending_pairs_per_worker=64,
	};
	description.solve = {
		velocity_iterations=1,
		substeps=4,
		fallback_batch_threshold=PINNED_FALLBACK_BATCH_INDEX,
	};
	description.threading = {
		worker_count=i32(worker_count),
		worker_pool_block_size=WORKER_POOL_BLOCK_SIZE,
	};
	return description;
}

benchmark_create_shapes :: proc(
	owner: ^Benchmark_Simulation_Owner,
) -> ([SHAPE_TYPE_COUNT]physics.Shape_Handle, Case_Status)
{
	if owner == nil || owner.state != .Ready
	{
		return {}, .Invalid_Argument;
	}
	shapes: [SHAPE_TYPE_COUNT]physics.Shape_Handle;
	status: physics.Status;

	shapes[SPHERE_SLOT], status = physics.shape_add(&owner.world, physics.sphere(0.55));
	if status != .Ok
	{
		return {}, .Fixture_Failed;
	}
	shapes[CAPSULE_SLOT], status = physics.shape_add(
		&owner.world,
		physics.capsule_half_length(0.35, 0.65),
	);
	if status != .Ok
	{
		return {}, .Fixture_Failed;
	}
	shapes[BOX_SLOT], status = physics.shape_add(
		&owner.world,
		physics.box_half_extents(0.55, 0.4, 0.7),
	);
	if status != .Ok
	{
		return {}, .Fixture_Failed;
	}
	shapes[TRIANGLE_SLOT], status = physics.shape_add(
		&owner.world,
		physics.triangle({-0.65, -0.35, 0}, {0.7, -0.3, 0.15}, {0.05, 0.75, -0.1}),
	);
	if status != .Ok
	{
		return {}, .Fixture_Failed;
	}
	shapes[CYLINDER_SLOT], status = physics.shape_add(
		&owner.world,
		physics.cylinder_half_length(0.45, 0.6),
	);
	if status != .Ok
	{
		return {}, .Fixture_Failed;
	}

	cooking_context: cooking.Cooking_Context;
	if cooking.cooking_context_init(&cooking_context, POOL_MINIMUM_BLOCK_SIZE) != .Ok
	{
		return {}, .Allocation_Failed;
	}
	defer
	{
		_ = cooking.cooking_context_destroy(&cooking_context);
	}

	hull_points := [8]physics.Vector3{
		{-0.55, -0.45, -0.65}, {0.55, -0.45, -0.65},
		{-0.55, 0.45, -0.65}, {0.55, 0.45, -0.65},
		{-0.55, -0.45, 0.65}, {0.55, -0.45, 0.65},
		{-0.55, 0.45, 0.65}, {0.55, 0.45, 0.65},
	};
	cooked_hull, hull_status := cooking.cook_hull(&cooking_context, hull_points[:]);
	if hull_status != .Ok
	{
		return {}, .Fixture_Failed;
	}
	shapes[CONVEX_HULL_SLOT], status = cooking.cooked_hull_import(&owner.world, &cooked_hull);
	hull_release_status := cooking.cooked_hull_destroy(&cooked_hull);
	if status != .Ok || hull_release_status != .Ok
	{
		return {}, .Fixture_Failed;
	}

	children := [3]physics.Compound_Child{
		physics.compound_child(shapes[SPHERE_SLOT], physics.pose({-0.55, 0, 0})),
		physics.compound_child(
			shapes[BOX_SLOT],
			physics.pose({0.5, 0.1, 0}, benchmark_quaternion_axis_angle({0, 1, 0}, 0.4)),
		),
		physics.compound_child(
			shapes[CAPSULE_SLOT],
			physics.pose({0, 0.45, 0.25}, benchmark_quaternion_axis_angle({1, 0, 0}, -0.3)),
		),
	};
	shapes[COMPOUND_SLOT], status = physics.shape_import_compound(&owner.world, children[:]);
	if status != .Ok
	{
		return {}, .Fixture_Failed;
	}

	big_children := [5]physics.Compound_Child{
		physics.compound_child(shapes[SPHERE_SLOT], physics.pose({-0.7, 0, 0})),
		physics.compound_child(shapes[CYLINDER_SLOT], physics.pose({0.7, 0, 0})),
		physics.compound_child(
			shapes[BOX_SLOT],
			physics.pose({0, -0.55, 0}, benchmark_quaternion_axis_angle({0, 0, 1}, 0.25)),
		),
		physics.compound_child(
			shapes[CAPSULE_SLOT],
			physics.pose({0, 0.55, 0}, benchmark_quaternion_axis_angle({1, 0, 0}, 0.35)),
		),
		physics.compound_child(shapes[TRIANGLE_SLOT], physics.pose({0, 0, 0.65})),
	};
	shapes[BIG_COMPOUND_SLOT], status = physics.shape_import_big_compound(
		&owner.world,
		big_children[:],
	);
	if status != .Ok
	{
		return {}, .Fixture_Failed;
	}

	mesh_triangles := [12]physics.Triangle{
		physics.triangle({-0.6, -0.5, -0.7}, {0.6, -0.5, -0.7}, {0.6, 0.5, -0.7}),
		physics.triangle({-0.6, -0.5, -0.7}, {0.6, 0.5, -0.7}, {-0.6, 0.5, -0.7}),
		physics.triangle({-0.6, -0.5, 0.7}, {0.6, 0.5, 0.7}, {0.6, -0.5, 0.7}),
		physics.triangle({-0.6, -0.5, 0.7}, {-0.6, 0.5, 0.7}, {0.6, 0.5, 0.7}),
		physics.triangle({-0.6, -0.5, -0.7}, {0.6, -0.5, 0.7}, {0.6, -0.5, -0.7}),
		physics.triangle({-0.6, -0.5, -0.7}, {-0.6, -0.5, 0.7}, {0.6, -0.5, 0.7}),
		physics.triangle({-0.6, 0.5, -0.7}, {0.6, 0.5, -0.7}, {0.6, 0.5, 0.7}),
		physics.triangle({-0.6, 0.5, -0.7}, {0.6, 0.5, 0.7}, {-0.6, 0.5, 0.7}),
		physics.triangle({-0.6, -0.5, -0.7}, {-0.6, 0.5, -0.7}, {-0.6, 0.5, 0.7}),
		physics.triangle({-0.6, -0.5, -0.7}, {-0.6, 0.5, 0.7}, {-0.6, -0.5, 0.7}),
		physics.triangle({0.6, -0.5, -0.7}, {0.6, -0.5, 0.7}, {0.6, 0.5, 0.7}),
		physics.triangle({0.6, -0.5, -0.7}, {0.6, 0.5, 0.7}, {0.6, 0.5, -0.7}),
	};
	cooked_mesh, mesh_status := cooking.cook_mesh(
		&cooking_context,
		mesh_triangles[:],
		{1, 1, 1},
	);
	if mesh_status != .Ok
	{
		return {}, .Fixture_Failed;
	}
	shapes[MESH_SLOT], status = cooking.cooked_mesh_import(&owner.world, &cooked_mesh);
	mesh_release_status := cooking.cooked_mesh_destroy(&cooked_mesh);
	if status != .Ok || mesh_release_status != .Ok
	{
		return {}, .Fixture_Failed;
	}

	return shapes, .Ok;
}

// map grouped insertion order back to the unchanged logical input sequence
benchmark_body_index :: proc "contextless" (layout: Bounds_Layout, body_count, insertion_index: int) -> int
{
	if layout == .Round_Robin
	{
		return insertion_index;
	}
	remaining: int = insertion_index;
	for type_id in 0 ..< SHAPE_TYPE_COUNT
	{
		count: int = body_count / SHAPE_TYPE_COUNT;
		if type_id < body_count % SHAPE_TYPE_COUNT
		{
			count += 1;
		}
		if remaining < count
		{
			return remaining * SHAPE_TYPE_COUNT + type_id;
		}
		remaining -= count;
	}
	return body_count;
}

benchmark_build_fixture :: proc(owner: ^Benchmark_Simulation_Owner) -> Case_Status
{
	if owner == nil || owner.state != .Ready
	{
		return .Invalid_Argument;
	}
	shapes, status := benchmark_create_shapes(owner);
	if status != .Ok
	{
		return status;
	}
	owner.shapes = shapes;

	inertia, inertia_status := physics.shape_inertia(
		physics.box_half_extents(0.55, 0.45, 0.65),
		1,
	);
	if inertia_status != .Ok
	{
		return .Fixture_Failed;
	}
	body := physics.body_dynamic(
		shapes[SPHERE_SLOT],
		inertia,
		physics.pose(),
		{},
		physics.body_activity(-1, 255),
	);
	body.collidable.maximum_speculative_margin = 4;
	for insertion_index in 0 ..< owner.body_count
	{
		body_index: int = benchmark_body_index(owner.layout, owner.body_count, insertion_index);
		type_id := body_index % SHAPE_TYPE_COUNT;
		grid_x := body_index % 128;
		grid_z := (body_index / 128) % 72;
		axis := benchmark_vector_normalize({
				0.3 + f32((body_index * 3) % 11) * 0.07,
				0.5 + f32((body_index * 5) % 13) * 0.05,
				0.7 + f32((body_index * 7) % 17) * 0.03,
			});
		body.collidable.shape = shapes[type_id];
		body.pose = physics.pose(
			{f32(grid_x) * 3.5, f32(type_id) * 2.25, f32(grid_z) * 3.5},
			benchmark_quaternion_axis_angle(axis, f32(body_index % 127) * 0.013),
		);
		body.velocity = physics.velocity(
			{
				f32((body_index % 9) - 4) * 0.35,
				f32(((body_index / 9) % 7) - 3) * 0.2,
				f32(((body_index / 63) % 11) - 5) * 0.25,
			},
			{
				0.1 + f32(body_index % 5) * 0.08,
				0.2 + f32(body_index % 7) * 0.06,
				0.15 + f32(body_index % 3) * 0.11,
			},
		);
		_, body_status := physics.body_add(&owner.world, body);
		if body_status != .Ok
		{
			return .Fixture_Failed;
		}
	}
	stats, stats_status := physics.world_stats(&owner.world);
	if stats_status != .Ok || stats.active_bodies != owner.body_count ||
		stats.sleeping_bodies != 0 || stats.registered_shapes != SHAPE_TYPE_COUNT ||
		stats.registered_shape_types != SHAPE_TYPE_COUNT
	{
		return .Fixture_Failed;
	}
	return .Ok;
}

benchmark_owner_create :: proc(
	owner: ^Benchmark_Simulation_Owner,
	pool: ^physics.Buffer_Pool,
	worker_count: int,
	layout: Bounds_Layout,
	body_count: int = BODY_COUNT,
) -> Case_Status
{
	if owner == nil || pool == nil || owner.state != .Empty ||
		worker_count <= 0 || worker_count > MAXIMUM_WORKER_COUNT || body_count < 8 || body_count > 1_000_000
	{
		return .Invalid_Argument;
	}
	status := physics.world_init_with_pool(
		&owner.world,
		benchmark_world_description(worker_count, body_count),
		pool,
	);
	if status != .Ok
	{
		return .Creation_Failed;
	}
	owner.state = .Ready;
	owner.layout = layout;
	owner.body_count = body_count;
	fixture_status := benchmark_build_fixture(owner);
	if fixture_status != .Ok
	{
		_ = benchmark_owner_destroy(owner);
		return fixture_status;
	}
	return .Ok;
}

benchmark_owner_destroy :: proc(owner: ^Benchmark_Simulation_Owner) -> Case_Status
{
	if owner == nil || owner.state != .Ready
	{
		return .Invalid_Argument;
	}
	status := physics.world_destroy(&owner.world);
	owner^ = {state=.Released};
	if status != .Ok
	{
		return .Release_Failed;
	}
	return .Ok;
}
