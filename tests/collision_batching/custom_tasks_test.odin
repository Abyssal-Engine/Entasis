package collision_batching_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"
import "core:testing"
import simulation "entasis:internal/simulation"

@(test)
caller_registered_wide_task_uses_the_same_full_and_tail_batch_boundary :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 4, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	custom_type, shape_registration_status := simulation.shape_registry_register_custom(&shapes, {
			size=size_of(Custom_Wide_Shape),
			alignment=align_of(Custom_Wide_Shape),
			batch_type=.Convex,
			bounds=custom_wide_shape_bounds,
			inertia=custom_wide_shape_inertia,
			ray=custom_wide_shape_ray,
			support=custom_wide_shape_support,
			sweep_support=custom_wide_shape_support,
			dispose=simulation.shape_no_dispose,
		});
	testing.expect_value(t, shape_registration_status, simulation.Physics_Status.Ok);
	a := Custom_Wide_Shape{0.75};
	b := Custom_Wide_Shape{1.25};
	index_a, add_a_status := simulation.shape_registry_add(&shapes, int(custom_type), &a);
	index_b, add_b_status := simulation.shape_registry_add(&shapes, int(custom_type), &b);
	testing.expect_value(t, add_a_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, add_b_status, simulation.Physics_Status.Ok);

	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_task_registry_register_convex(
		&tasks, int(custom_type), int(custom_type), 8, .Flipless,
		custom_scalar_collision_test, custom_wide_collision_test,
	), simulation.Physics_Status.Ok);
	pair_storage_data: [11]simulation.Collision_Batcher_Pair;
	callback := Callback_Context{allowed_child=-1};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(
		&batcher, {memory=&pair_storage_data[0], length=i32(len(pair_storage_data)), id=-1},
		&shapes, &tasks, {
			pair_completed=pair_completed,
			child_pair_completed=child_completed,
			allow_child_pair=allow_child
		},
		&callback, &pool,
	), simulation.Physics_Status.Ok);
	identity := simulation.rigid_pose_identity();
	for pair_index in 0 ..< len(pair_storage_data)
	{
		pose_b := identity;
		pose_b.position = {1+f32(pair_index)*0.01, 0, 0};
		testing.expect_value(t, simulation.collision_batcher_add(
			&batcher, index_a, index_b, identity, pose_b, 0, i32(2000+pair_index),
		), simulation.Physics_Status.Ok);
	}
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.result_count, len(pair_storage_data));
	for pair_index in 0 ..< len(pair_storage_data)
	{
		expected_feature := i32(800+pair_index);
		if pair_index >= wide.PRODUCTION_LANE_COUNT
		{
			expected_feature = i32(300+pair_index-wide.PRODUCTION_LANE_COUNT);
		}
		testing.expect_value(t, callback.pair_ids[pair_index], i32(2000+pair_index));
		testing.expect_value(t, callback.results[pair_index].kind, simulation.Manifold_Kind.Convex);
		testing.expect_value(t, callback.results[pair_index].convex.count, i32(1));
		testing.expect_value(t, callback.results[pair_index].convex.contacts[0].feature_id, expected_feature);
	}
	for tail_count in 1 ..= wide.PRODUCTION_LANE_COUNT
	{
		callback.result_count = 0;
		for pair_index in 0 ..< tail_count
		{
			pose_b := identity;
			pose_b.position = {1+f32(pair_index)*0.01, 0, 0};
			testing.expect_value(t, simulation.collision_batcher_add(
				&batcher, index_a, index_b, identity, pose_b, 0,
				i32(3000+tail_count*100+pair_index),
			), simulation.Physics_Status.Ok);
		}
		testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
		testing.expect_value(t, callback.result_count, tail_count);
		for pair_index in 0 ..< tail_count
		{
			testing.expect_value(t, callback.pair_ids[pair_index], i32(3000+tail_count*100+pair_index));
			testing.expect_value(t, callback.results[pair_index].kind, simulation.Manifold_Kind.Convex);
			testing.expect_value(t, callback.results[pair_index].convex.count, i32(1));
			testing.expect_value(
				t, callback.results[pair_index].convex.contacts[0].feature_id,
				i32(tail_count*100+pair_index),
			);
		}
	}

	task, _, lookup_status := simulation.collision_task_registry_lookup(
		&tasks, int(custom_type), int(custom_type),
	);
	testing.expect_value(t, lookup_status, simulation.Physics_Status.Ok);
	successful_wide_test := task.convex_wide_test;
	task.convex_wide_test = custom_wide_collision_failure_test;
	callback.result_count = 0;
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, index_a, index_b, identity, identity, 0, 4000,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Invalid_Description);
	testing.expect_value(t, pair_storage_data[0].result_state, simulation.Collision_Batcher_Result_State.Pending);
	testing.expect_value(t, callback.result_count, 0);
	testing.expect_value(t, simulation.collision_batcher_reset_fault(&batcher), simulation.Physics_Status.Ok);
	task.convex_wide_test = successful_wide_test;
}

@(test)
compound_routes_reach_registered_custom_convex_child_tasks :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 8, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	custom_type, registration_status := simulation.shape_registry_register_custom(&shapes, {
			size=size_of(Custom_Wide_Shape),
			alignment=align_of(Custom_Wide_Shape),
			batch_type=.Convex,
			bounds=custom_wide_shape_bounds,
			inertia=custom_wide_shape_inertia,
			ray=custom_wide_shape_ray,
			support=custom_wide_shape_support,
			sweep_support=custom_wide_shape_support,
			dispose=simulation.shape_no_dispose,
		});
	testing.expect_value(t, registration_status, simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{1};
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	custom := Custom_Wide_Shape{1};
	custom_index, custom_status := simulation.shape_registry_add(&shapes, int(custom_type), &custom);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, custom_status, simulation.Physics_Status.Ok);
	child := simulation.Compound_Child{
		local_orientation=math.quaternion_identity(), shape_index=custom_index,
	};
	compound: simulation.Compound;
	testing.expect_value(t, simulation.compound_create(&compound, &child, 1, &pool), simulation.Physics_Status.Ok);
	compound_index, compound_status := simulation.shape_registry_add(
		&shapes, simulation.COMPOUND_TYPE_ID, &compound,
	);
	testing.expect_value(t, compound_status, simulation.Physics_Status.Ok);
	big_compound: simulation.Big_Compound;
	testing.expect_value(t, simulation.big_compound_create(
		&big_compound, &child, 1, &shapes, &pool,
	), simulation.Physics_Status.Ok);
	big_compound_index, big_compound_status := simulation.shape_registry_add(
		&shapes, simulation.BIG_COMPOUND_TYPE_ID, &big_compound,
	);
	testing.expect_value(t, big_compound_status, simulation.Physics_Status.Ok);
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_task_registry_register_convex(
		&tasks, simulation.SPHERE_TYPE_ID, int(custom_type), 8, .Standard,
		sphere_custom_scalar_collision_test, sphere_custom_wide_collision_test,
	), simulation.Physics_Status.Ok);
	storage_data: [2]simulation.Collision_Batcher_Pair;
	callback := Callback_Context{allowed_child=-1};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(
		&batcher, {memory=&storage_data[0], length=2, id=-1}, &shapes, &tasks, {
			pair_completed=pair_completed, child_pair_completed=child_completed,
		}, &callback, &pool,
	), simulation.Physics_Status.Ok);
	pose := simulation.rigid_pose_identity();
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, sphere_index, compound_index, pose, pose, 0, 31,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, sphere_index, big_compound_index, pose, pose, 0, 32,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.result_count, 2);
	testing.expect_value(t, callback.child_count, 2);
	for result_index in 0 ..< callback.result_count
	{
		testing.expect_value(t, callback.results[result_index].kind, simulation.Manifold_Kind.Nonconvex);
		testing.expect(t, callback.results[result_index].nonconvex.count > 0);
	}
}

@(test)
registered_custom_convex_compound_routes_dispatch_by_task_kind :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 16, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	custom_registration := simulation.Shape_Type_Registration{
		size=size_of(Custom_Wide_Shape),
		alignment=align_of(Custom_Wide_Shape),
		batch_type=.Convex,
		bounds=custom_wide_shape_bounds,
		inertia=custom_wide_shape_inertia,
		ray=custom_wide_shape_ray,
		support=custom_wide_shape_support,
		sweep_support=custom_wide_shape_support,
		dispose=simulation.shape_no_dispose,
	};
	custom_type, registration_status := simulation.shape_registry_register_custom(
		&shapes, custom_registration,
	);
	testing.expect_value(t, registration_status, simulation.Physics_Status.Ok);
	nonconvex_registration := custom_registration;
	nonconvex_registration.batch_type = .Compound;
	nonconvex_type, nonconvex_registration_status := simulation.shape_registry_register_custom(
		&shapes, nonconvex_registration,
	);
	testing.expect_value(t, nonconvex_registration_status, simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{1};
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	custom_parent := Custom_Wide_Shape{1};
	custom_parent_index, custom_parent_status := simulation.shape_registry_add(
		&shapes, int(custom_type), &custom_parent,
	);
	nonconvex_parent_index, nonconvex_parent_status := simulation.shape_registry_add(
		&shapes, int(nonconvex_type), &custom_parent,
	);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, custom_parent_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, nonconvex_parent_status, simulation.Physics_Status.Ok);
	children := [2]simulation.Compound_Child{
		{local_position={0, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=sphere_index},
		{local_position={1, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=sphere_index},
	};
	compound: simulation.Compound;
	testing.expect_value(t, simulation.compound_create(
		&compound, &children[0], len(children), &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.compound_dispose(&compound, &pool);
	compound_index, compound_status := simulation.shape_registry_add(
		&shapes, simulation.COMPOUND_TYPE_ID, &compound,
	);
	testing.expect_value(t, compound_status, simulation.Physics_Status.Ok);
	big_compound: simulation.Big_Compound;
	testing.expect_value(t, simulation.big_compound_create(
		&big_compound, &children[0], len(children), &shapes, &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.big_compound_dispose(&big_compound, &pool);
	big_compound_index, big_compound_status := simulation.shape_registry_add(
		&shapes, simulation.BIG_COMPOUND_TYPE_ID, &big_compound,
	);
	testing.expect_value(t, big_compound_status, simulation.Physics_Status.Ok);
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_task_registry_register_convex(
		&tasks, simulation.SPHERE_TYPE_ID, int(custom_type), 8, .Standard,
		sphere_custom_scalar_collision_test, sphere_custom_wide_collision_test,
	), simulation.Physics_Status.Ok);
	generator_capabilities := simulation.Collision_Task_Capabilities{
		.Subtask_Generator,
		.Child_Order,
	};
	testing.expect_value(t, simulation.collision_task_registry_register_compound(
		&tasks, int(custom_type), simulation.COMPOUND_TYPE_ID, 16,
		.Convex_Compound, generator_capabilities,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_task_registry_register_compound(
		&tasks, int(custom_type), simulation.BIG_COMPOUND_TYPE_ID, 16,
		.Convex_Compound, generator_capabilities,
	), simulation.Physics_Status.Ok);
	storage_data: [4]simulation.Collision_Batcher_Pair;
	callback := Callback_Context{allowed_child=-1};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(
		&batcher, {memory=&storage_data[0], length=len(storage_data), id=-1},
		&shapes, &tasks, {
			pair_completed=pair_completed,
			child_pair_completed=child_completed,
		}, &callback, &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.collision_batcher_dispose(&batcher);
	pose := simulation.rigid_pose_identity();
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, custom_parent_index, compound_index, pose, pose, 0, 51,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, compound_index, custom_parent_index, pose, pose, 0, 52,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, custom_parent_index, big_compound_index, pose, pose, 0, 53,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, big_compound_index, custom_parent_index, pose, pose, 0, 54,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.result_count, 4);
	testing.expect_value(t, callback.child_count, 8);
	child_counts_by_pair: [4]int;
	for child_index in 0 ..< callback.child_count
	{
		pair_offset := int(callback.child_pair_ids[child_index] - 51);
		testing.expect(t, pair_offset >= 0 && pair_offset < len(child_counts_by_pair));
		if pair_offset < 0 || pair_offset >= len(child_counts_by_pair)
		{
			continue;
		}
		child_counts_by_pair[pair_offset] += 1;
		if pair_offset == 0 || pair_offset == 2
		{
			testing.expect_value(t, callback.child_as[child_index], i32(0));
			testing.expect(t, callback.child_bs[child_index] >= 0 && callback.child_bs[child_index] < 2);
		}
		else
		{
			testing.expect(t, callback.child_as[child_index] >= 0 && callback.child_as[child_index] < 2);
			testing.expect_value(t, callback.child_bs[child_index], i32(0));
		}
	}
	for count in child_counts_by_pair
	{
		testing.expect_value(t, count, 2);
	}
	for result_index in 0 ..< callback.result_count
	{
		testing.expect_value(t, callback.results[result_index].kind, simulation.Manifold_Kind.Nonconvex);
		testing.expect(t, callback.results[result_index].nonconvex.count > 0);
	}

	wrong_tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&wrong_tasks), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_task_registry_register_compound(
		&wrong_tasks, int(custom_type), simulation.COMPOUND_TYPE_ID, 16,
		.Compound_Pair, generator_capabilities,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_task_registry_register_compound(
		&wrong_tasks, int(nonconvex_type), simulation.COMPOUND_TYPE_ID, 16,
		.Convex_Compound, generator_capabilities,
	), simulation.Physics_Status.Ok);
	wrong_kind_storage: [1]simulation.Collision_Batcher_Pair;
	wrong_kind_callback := Callback_Context{allowed_child=-1};
	wrong_kind_batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(
		&wrong_kind_batcher, {memory=&wrong_kind_storage[0], length=1, id=-1},
		&shapes, &wrong_tasks, {pair_completed=pair_completed},
		&wrong_kind_callback, &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.collision_batcher_dispose(&wrong_kind_batcher);
	testing.expect_value(t, simulation.collision_batcher_add(
		&wrong_kind_batcher, custom_parent_index, compound_index, pose, pose, 0, 55,
	), simulation.Physics_Status.Ok);
	testing.expect_value(
		t, simulation.collision_batcher_flush(&wrong_kind_batcher),
		simulation.Physics_Status.Invalid_Description,
	);
	testing.expect_value(t, wrong_kind_batcher.continuation_count, 0);

	wrong_metadata_storage: [1]simulation.Collision_Batcher_Pair;
	wrong_metadata_callback := Callback_Context{allowed_child=-1};
	wrong_metadata_batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(
		&wrong_metadata_batcher, {memory=&wrong_metadata_storage[0], length=1, id=-1},
		&shapes, &wrong_tasks, {pair_completed=pair_completed},
		&wrong_metadata_callback, &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.collision_batcher_dispose(&wrong_metadata_batcher);
	testing.expect_value(t, simulation.collision_batcher_add(
		&wrong_metadata_batcher, nonconvex_parent_index, compound_index, pose, pose, 0, 56,
	), simulation.Physics_Status.Ok);
	testing.expect_value(
		t, simulation.collision_batcher_flush(&wrong_metadata_batcher),
		simulation.Physics_Status.Invalid_Description,
	);
	testing.expect_value(t, wrong_metadata_batcher.continuation_count, 0);
}
