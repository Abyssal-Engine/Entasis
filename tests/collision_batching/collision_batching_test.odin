package collision_batching_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"
import "core:mem"
import "core:simd"
import "core:testing"
import simulation "entasis:internal/simulation"

@(test)
batcher_preserves_continuation_identity_order_capacity_and_tail_reuse :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 8, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{1};
	box := simulation.Box{1, 1, 1};
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	box_index, box_status := simulation.shape_registry_add(&shapes, simulation.BOX_TYPE_ID, &box);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, box_status, simulation.Physics_Status.Ok);

	storage_data: [3]simulation.Collision_Batcher_Pair;
	storage := memory.Buffer(simulation.Collision_Batcher_Pair){
		memory=&storage_data[0],
		length=i32(len(storage_data)),
		id=-1,
	};
	callback := Callback_Context{allowed_child=-1};
	procedures := simulation.Collision_Result_Procedures{
		pair_completed=pair_completed,
		child_pair_completed=child_completed,
		allow_child_pair=allow_child,
	};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(
		&batcher, storage, &shapes, &tasks, procedures, &callback, &pool,
	), simulation.Physics_Status.Ok);
	pose_a := simulation.rigid_pose_identity();
	pose_b := simulation.rigid_pose_identity();
	pose_b.position = {1.5, 0, 0};
	testing.expect_value(
		t,
		simulation.collision_batcher_add(&batcher, sphere_index, sphere_index, pose_a, pose_b, 0, 7),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(
		t,
		simulation.collision_batcher_add(&batcher, box_index, sphere_index, pose_a, pose_b, 0, 3),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(
		t,
		simulation.collision_batcher_add(&batcher, sphere_index, box_index, pose_b, pose_a, 0, 11),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(
		t,
		simulation.collision_batcher_add(&batcher, sphere_index, box_index, pose_a, pose_b, 0, 99),
		simulation.Physics_Status.Capacity_Missing
	);
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.result_count, 3);
	testing.expect_value(t, callback.pair_ids[0], i32(7));
	testing.expect_value(t, callback.pair_ids[1], i32(3));
	testing.expect_value(t, callback.pair_ids[2], i32(11));
	testing.expect_value(t, batcher.pair_count, 0);

	// the caller-owned batch storage is reusable without any allocator path
	testing.expect_value(
		t,
		simulation.collision_batcher_add(&batcher, sphere_index, sphere_index, pose_a, pose_b, 0, 13),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.pair_ids[3], i32(13));

	// remapping submission order cannot change the manifold selected by continuation identity
	testing.expect_value(
		t,
		simulation.collision_batcher_add(&batcher, sphere_index, box_index, pose_b, pose_a, 0, 11),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(
		t,
		simulation.collision_batcher_add(&batcher, sphere_index, sphere_index, pose_a, pose_b, 0, 7),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(
		t,
		simulation.collision_batcher_add(&batcher, box_index, sphere_index, pose_a, pose_b, 0, 3),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.pair_ids[4], i32(11));
	testing.expect_value(t, callback.pair_ids[5], i32(7));
	testing.expect_value(t, callback.pair_ids[6], i32(3));
	testing.expect_value(t, callback.results[4], callback.results[2]);
	testing.expect_value(t, callback.results[5], callback.results[0]);
	testing.expect_value(t, callback.results[6], callback.results[1]);
}

@(test)
compound_mesh_continuations_filter_children_and_reduce_to_bounded_nonconvex_results :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 8, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{1};
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	children := [2]simulation.Compound_Child{
		{local_position={0, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=sphere_index},
		{local_position={0.5, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=sphere_index},
	};
	compound: simulation.Compound;
	testing.expect_value(
		t,
		simulation.compound_create(&compound, &children[0], len(children), &pool),
		simulation.Physics_Status.Ok
	);
	compound_index, compound_status := simulation.shape_registry_add(&shapes, simulation.COMPOUND_TYPE_ID, &compound);
	testing.expect_value(t, compound_status, simulation.Physics_Status.Ok);
	triangles := [2]simulation.Triangle{
		{{-2, 0, -2}, {0, 0, 2}, {2, 0, -2}},
		{{-2, -0.25, -2}, {0, -0.25, 2}, {2, -0.25, -2}},
	};
	mesh: simulation.Mesh;
	testing.expect_value(
		t,
		simulation.mesh_create(&mesh, &triangles[0], len(triangles), {1, 1, 1}, &pool),
		simulation.Physics_Status.Ok
	);
	mesh_index, mesh_status := simulation.shape_registry_add(&shapes, simulation.MESH_TYPE_ID, &mesh);
	testing.expect_value(t, mesh_status, simulation.Physics_Status.Ok);

	DEEP_CHILD_COUNT :: 300;
	deep_children: [DEEP_CHILD_COUNT]simulation.Compound_Child;
	x := f32(1);
	for child_index in 0 ..< DEEP_CHILD_COUNT
	{
		deep_children[child_index] = {
			local_position={x, 0, 0},
			local_orientation=math.quaternion_identity(),
			shape_index=sphere_index,
		};
		x *= 0.99;
	}
	deep_compound: simulation.Big_Compound;
	testing.expect_value(t, simulation.big_compound_create(
		&deep_compound, &deep_children[0], len(deep_children), &shapes, &pool,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.tree_dispose(&deep_compound.tree), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.tree_initialize(
		&deep_compound.tree, DEEP_CHILD_COUNT, &pool,
	), simulation.Physics_Status.Ok);
	for child_index in 0 ..< DEEP_CHILD_COUNT
	{
		added_child, add_status := simulation.tree_add_without_refinement(
			&deep_compound.tree, simulation.tree_bounds_from_local(deep_compound.child_bounds.memory[child_index]),
		);
		testing.expect_value(t, add_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, added_child, child_index);
	}
	deep_depth := 0;
	deep_node_index := simulation.tree_leaf_node_index(
		deep_compound.tree.leaves.memory[DEEP_CHILD_COUNT - 1],
	);
	for deep_node_index >= 0
	{
		deep_depth += 1;
		deep_node_index = int(deep_compound.tree.metanodes.memory[deep_node_index].parent);
	}
	testing.expect(t, deep_depth > simulation.TREE_TRAVERSAL_STACK_CAPACITY);
	deep_compound_index, deep_compound_status := simulation.shape_registry_add(
		&shapes, simulation.BIG_COMPOUND_TYPE_ID, &deep_compound,
	);
	testing.expect_value(t, deep_compound_status, simulation.Physics_Status.Ok);

	traversal_pool: memory.Buffer_Pool;
	testing.expect_value(
		t, memory.buffer_pool_initialize(&traversal_pool, 128),
		memory.Memory_Status.Ok,
	);
	defer memory.buffer_pool_dispose(&traversal_pool);
	storage_data: [4]simulation.Collision_Batcher_Pair;
	storage := memory.Buffer(simulation.Collision_Batcher_Pair){
		memory=&storage_data[0],
		length=i32(len(storage_data)),
		id=-1,
	};
	callback := Callback_Context{allowed_child=1};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(&batcher, storage, &shapes, &tasks, {
			pair_completed=pair_completed, child_pair_completed=child_completed, allow_child_pair=allow_child,
		}, &callback, &traversal_pool), simulation.Physics_Status.Ok);
	pose := simulation.rigid_pose_identity();
	testing.expect_value(
		t,
		simulation.collision_batcher_add(&batcher, sphere_index, compound_index, pose, pose, 0, 1),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(
		t,
		simulation.collision_batcher_add(&batcher, compound_index, mesh_index, pose, pose, 0, 2),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, sphere_index, deep_compound_index, pose, pose, 0, 3,
	), simulation.Physics_Status.Ok);
	construction_pool_bytes := memory.buffer_pool_total_allocated_byte_count(&pool);
	traversal_pool_bytes := memory.buffer_pool_total_allocated_byte_count(&traversal_pool);
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.result_count, 3);
	testing.expect_value(t, callback.pair_ids[2], i32(3));
	testing.expect(t, callback.child_count > 0);
	testing.expect_value(
		t, memory.buffer_pool_total_allocated_byte_count(&pool),
		construction_pool_bytes,
	);
	testing.expect(
		t, memory.buffer_pool_total_allocated_byte_count(&traversal_pool) >
		traversal_pool_bytes,
	);
	stack_power, stack_power_status := memory.buffer_pool_power_for_count(
		i32, simulation.TREE_TRAVERSAL_STACK_CAPACITY * 2,
	);
	testing.expect_value(t, stack_power_status, memory.Memory_Status.Ok);
	available_stack_count, available_stack_status :=
		memory.buffer_pool_available_slot_count(&traversal_pool, stack_power);
	testing.expect_value(t, available_stack_status, memory.Memory_Status.Ok);
	testing.expect(t, available_stack_count > 0);
	for result_index in 0 ..< callback.result_count
	{
		testing.expect_value(t, callback.results[result_index].kind, simulation.Manifold_Kind.Nonconvex);
		testing.expect(t, callback.results[result_index].nonconvex.count <= simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT);
		for contact_index in 0 ..< int(callback.results[result_index].nonconvex.count)
		{
			child_b := i32((u32(callback.results[result_index].nonconvex.contacts[contact_index].feature_id) >> 16) & 0xff);
			testing.expect_value(t, child_b, i32(1));
		}
	}
}

@(test)
every_builtin_compound_and_mesh_route_executes_through_the_batcher :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 8, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);

	sphere := simulation.Sphere{1};
	capsule := simulation.Capsule{0.75, 1};
	box := simulation.Box{1, 1, 1};
	triangle := simulation.Triangle{{-1, 0, -1}, {0, 0, 1}, {1, 0, -1}};
	cylinder := simulation.Cylinder{1, 1};
	indices: [simulation.BUILT_IN_SHAPE_TYPE_COUNT]simulation.Typed_Index;
	indices[0], _ = simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	indices[1], _ = simulation.shape_registry_add(&shapes, simulation.CAPSULE_TYPE_ID, &capsule);
	indices[2], _ = simulation.shape_registry_add(&shapes, simulation.BOX_TYPE_ID, &box);
	indices[3], _ = simulation.shape_registry_add(&shapes, simulation.TRIANGLE_TYPE_ID, &triangle);
	indices[4], _ = simulation.shape_registry_add(&shapes, simulation.CYLINDER_TYPE_ID, &cylinder);
	points, face_starts, face_indices := cube_hull_data();
	hull: simulation.Convex_Hull;
	testing.expect_value(t, simulation.convex_hull_create(
		&hull, &points[0], len(points), &face_starts[0], len(face_starts), &face_indices[0], len(face_indices), &pool,
	), simulation.Physics_Status.Ok);
	indices[5], _ = simulation.shape_registry_add(&shapes, simulation.CONVEX_HULL_TYPE_ID, &hull);
	children := [2]simulation.Compound_Child{
		{local_position={0, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=indices[0]},
		{local_position={0.25, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=indices[2]},
	};
	compound: simulation.Compound;
	testing.expect_value(
		t,
		simulation.compound_create(&compound, &children[0], len(children), &pool),
		simulation.Physics_Status.Ok
	);
	indices[6], _ = simulation.shape_registry_add(&shapes, simulation.COMPOUND_TYPE_ID, &compound);
	big_compound: simulation.Big_Compound;
	testing.expect_value(
		t,
		simulation.big_compound_create(&big_compound, &children[0], len(children), &shapes, &pool),
		simulation.Physics_Status.Ok
	);
	indices[7], _ = simulation.shape_registry_add(&shapes, simulation.BIG_COMPOUND_TYPE_ID, &big_compound);
	mesh_triangles := [1]simulation.Triangle{{{-2, 0, -2}, {0, 0, 2}, {2, 0, -2}}};
	mesh: simulation.Mesh;
	testing.expect_value(
		t,
		simulation.mesh_create(&mesh, &mesh_triangles[0], 1, {1, 1, 1}, &pool),
		simulation.Physics_Status.Ok
	);
	indices[8], _ = simulation.shape_registry_add(&shapes, simulation.MESH_TYPE_ID, &mesh);
	for index in indices
	{
		testing.expect_value(t, simulation.typed_index_state(index), simulation.Reference_State.Present);
	}

	pair_storage_data: [24]simulation.Collision_Batcher_Pair;
	pair_storage := memory.Buffer(simulation.Collision_Batcher_Pair){
		memory=&pair_storage_data[0], length=i32(len(pair_storage_data)), id=-1,
	};
	callback := Callback_Context{allowed_child=-1};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(&batcher, pair_storage, &shapes, &tasks, {
			pair_completed=pair_completed, child_pair_completed=child_completed, allow_child_pair=allow_child,
		}, &callback, &pool), simulation.Physics_Status.Ok);
	pair_id := i32(0);
	pose_a := simulation.rigid_pose_identity();
	pose_b := simulation.rigid_pose_identity();
	pose_b.position = {0.2, 0.1, 0.15};
	for type_a in 0 ..< simulation.BUILT_IN_SHAPE_TYPE_COUNT
	{
		for type_b in type_a ..< simulation.BUILT_IN_SHAPE_TYPE_COUNT
		{
			if type_b < simulation.COMPOUND_TYPE_ID
			{
				continue;
			}
			testing.expect_value(t, simulation.collision_batcher_add(
				&batcher, indices[type_a], indices[type_b], pose_a, pose_b, 0.1, pair_id,
			), simulation.Physics_Status.Ok);
			pair_id += 1;
		}
	}
	testing.expect_value(t, pair_id, i32(24));
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.result_count, 24);
	for result_index in 0 ..< callback.result_count
	{
		testing.expect_value(t, callback.pair_ids[result_index], i32(result_index));
		testing.expect_value(t, callback.results[result_index].kind, simulation.Manifold_Kind.Nonconvex);
	}
}

@(test)
batcher_hot_add_flush_and_callback_delivery_make_no_general_allocator_calls :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 4, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{1};
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	storage_data: [1]simulation.Collision_Batcher_Pair;
	storage := memory.Buffer(simulation.Collision_Batcher_Pair){
		memory=&storage_data[0], length=i32(len(storage_data)), id=-1,
	};
	callback := Callback_Context{allowed_child=-1};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(&batcher, storage, &shapes, &tasks, {
			pair_completed=pair_completed, child_pair_completed=child_completed, allow_child_pair=allow_child,
		}, &callback, &pool), simulation.Physics_Status.Ok);
	pose_a := simulation.rigid_pose_identity();
	pose_b := simulation.rigid_pose_identity();
	pose_b.position = {1.5, 0, 0};

	tracker := (^mem.Tracking_Allocator)(context.allocator.data);
	allocation_count_before := tracker.total_allocation_count;
	hot_status := simulation.Physics_Status.Ok;
	for pair_id in 0 ..< 1024
	{
		callback.result_count = 0;
		hot_status = simulation.collision_batcher_add(
			&batcher, sphere_index, sphere_index, pose_a, pose_b, 0, i32(pair_id),
		);
		if hot_status != .Ok
		{
			break;
		}
		hot_status = simulation.collision_batcher_flush(&batcher);
		if hot_status != .Ok
		{
			break;
		}
	}
	allocation_count_after := tracker.total_allocation_count;

	testing.expect_value(t, hot_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, allocation_count_after, allocation_count_before);
	testing.expect_value(t, batcher.pair_count, 0);
}

@(test)
typed_wide_batch_executes_a_full_batch_and_masked_tail_in_submission_order :: proc(t: ^testing.T)
{
	offset_b: wide.Vector3_Wide;
	one: simulation.Convex_1_Contact_Manifold_Wide;
	two: simulation.Convex_2_Contact_Manifold_Wide;
	four: simulation.Convex_4_Contact_Manifold_Wide;
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		lane_offset_b := math.Vector3{10+f32(lane), 20+f32(lane), 30+f32(lane)};
		wide.vector3_wide_write_slot(&offset_b, lane, lane_offset_b);
		one_source := simulation.Convex_Contact_Manifold{
			offset_b=lane_offset_b,
			count=i32(lane % 2),
			normal={1, f32(lane), -1},
		};
		two_source := simulation.Convex_Contact_Manifold{
			offset_b=lane_offset_b,
			count=i32(lane % 3),
			normal={2, f32(lane), -2},
		};
		four_source := simulation.Convex_Contact_Manifold{
			offset_b=lane_offset_b,
			count=i32(lane % 5),
			normal={4, f32(lane), -4},
		};
		for contact_index in 0 ..< int(one_source.count)
		{
			one_source.contacts[contact_index] = {
				offset={f32(lane), f32(contact_index), 1},
				depth=f32(100+lane*10+contact_index),
				feature_id=i32(1000+lane*10+contact_index),
			};
		}
		for contact_index in 0 ..< int(two_source.count)
		{
			two_source.contacts[contact_index] = {
				offset={f32(lane), f32(contact_index), 2},
				depth=f32(200+lane*10+contact_index),
				feature_id=i32(2000+lane*10+contact_index),
			};
		}
		for contact_index in 0 ..< int(four_source.count)
		{
			four_source.contacts[contact_index] = {
				offset={f32(lane), f32(contact_index), 4},
				depth=f32(400+lane*10+contact_index),
				feature_id=i32(4000+lane*10+contact_index),
			};
		}
		testing.expect_value(
			t,
			simulation.convex_1_manifold_wide_write_lane(&one, lane, one_source),
			simulation.Physics_Status.Ok
		);
		testing.expect_value(
			t,
			simulation.convex_2_manifold_wide_write_lane(&two, lane, two_source),
			simulation.Physics_Status.Ok
		);
		testing.expect_value(
			t,
			simulation.convex_4_manifold_wide_write_lane(&four, lane, four_source),
			simulation.Physics_Status.Ok
		);
	}
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		one_returned, one_returned_status := simulation.convex_1_manifold_wide_read_lane(&one, offset_b, lane);
		two_returned, two_returned_status := simulation.convex_2_manifold_wide_read_lane(&two, offset_b, lane);
		four_returned, four_returned_status := simulation.convex_4_manifold_wide_read_lane(&four, offset_b, lane);
		one_into := simulation.Convex_Contact_Manifold{count=4, normal={-1, -1, -1}};
		two_into := simulation.Convex_Contact_Manifold{count=4, normal={-2, -2, -2}};
		four_into := simulation.Convex_Contact_Manifold{count=4, normal={-4, -4, -4}};
		four_trusted: simulation.Convex_Contact_Manifold = ---;
			testing.expect_value(t, one_returned_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, two_returned_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, four_returned_status, simulation.Physics_Status.Ok);
		testing.expect_value(
			t,
			simulation.convex_1_manifold_wide_read_lane_into(&one, offset_b, lane, &one_into),
			simulation.Physics_Status.Ok
		);
		testing.expect_value(
			t,
			simulation.convex_2_manifold_wide_read_lane_into(&two, offset_b, lane, &two_into),
			simulation.Physics_Status.Ok
		);
		testing.expect_value(
			t,
			simulation.convex_4_manifold_wide_read_lane_into(&four, offset_b, lane, &four_into),
			simulation.Physics_Status.Ok
		);
		simulation.convex_4_manifold_wide_read_lane_core(&four, offset_b, lane, &four_trusted);
		testing.expect_value(t, one_into, one_returned);
		testing.expect_value(t, two_into, two_returned);
		testing.expect_value(t, four_into, four_returned);
		testing.expect_value(t, four_trusted.count, four_returned.count);
		if four_returned.count > 0
		{
			testing.expect_value(t, four_trusted.offset_b, four_returned.offset_b);
			testing.expect_value(t, four_trusted.normal, four_returned.normal);
			for contact_index in 0 ..< int(four_returned.count)
			{
				testing.expect_value(
					t, four_trusted.contacts[contact_index],
					four_returned.contacts[contact_index],
				);
			}
		}
	}
	box_a_wide: simulation.Box_Wide;
	box_b_wide: simulation.Box_Wide;
	box_offset_wide: wide.Vector3_Wide;
	box_orientation_a_wide: wide.Quaternion_Wide;
	box_orientation_b_wide: wide.Quaternion_Wide;
	box_margin_wide: wide.F32x8;
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		simulation.box_wide_write_slot_trusted(wide=&box_a_wide, lane=lane, shape={1, 1, 1});
		simulation.box_wide_write_slot_trusted(wide=&box_b_wide, lane=lane, shape={0.75, 0.8, 0.9});
		wide.vector3_wide_write_slot(&box_offset_wide, lane, {1.25+f32(lane)*0.05, 0.1, -0.2});
		wide.quaternion_wide_write_slot(&box_orientation_a_wide, lane, math.quaternion_identity());
		wide.quaternion_wide_write_slot(&box_orientation_b_wide, lane, math.quaternion_identity());
		box_margin_wide = simd.replace(box_margin_wide, lane, f32(0.1));
	}
	for group_count in 1 ..= wide.PRODUCTION_LANE_COUNT
	{
		checked: simulation.Convex_4_Contact_Manifold_Wide;
		trusted: simulation.Convex_4_Contact_Manifold_Wide;
		testing.expect_value(t, simulation.box_pair_test_wide_into(
			box_a_wide, box_b_wide, box_margin_wide, box_offset_wide,
			box_orientation_a_wide, box_orientation_b_wide, group_count, &checked,
		), simulation.Physics_Status.Ok);
		active, active_status := wide.bundle_count_mask(group_count);
		testing.expect_value(t, active_status, memory.Memory_Status.Ok);
		simulation.box_pair_test_wide_core(
			box_a_wide, box_b_wide, box_margin_wide, box_offset_wide,
			box_orientation_a_wide, box_orientation_b_wide,
			active, group_count, &trusted,
		);
		testing.expect_value(t, trusted, checked);
	}
	direct_box_a := simulation.Box{1, 1, 1};
	direct_box_b := simulation.Box{0.75, 0.8, 0.9};
	direct_records: [wide.PRODUCTION_LANE_COUNT]simulation.Narrow_Phase_Convex_Direct_Record;
	identity := simulation.rigid_pose_identity();
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		direct_records[lane] = {
			pair_id=i32(lane),
			speculative_margin=0.1,
			shape_data_a=&direct_box_a,
			shape_data_b=&direct_box_b,
			pose_a=identity,
			pose_b=identity,
		};
		direct_records[lane].pose_b.position = {
			1.25+f32(lane)*0.05, 0.1, -0.2,
		};
	}
	for group_count in 1 ..= wide.PRODUCTION_LANE_COUNT
	{
		direct_offset: wide.Vector3_Wide = ---;
			direct_wide: simulation.Convex_4_Contact_Manifold_Wide = ---;
			simulation.narrow_phase_box_direct_test_group(
			direct_records=&direct_records[0], group_start=0, group_count=group_count, offset_b=&direct_offset, wide=&direct_wide,
		);
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			source_lane := min(lane, group_count - 1);
			expected, expected_status := simulation.box_pair_test_source(
				direct_box_a, direct_box_b,
				direct_records[source_lane].pose_a,
				direct_records[source_lane].pose_b,
				direct_records[source_lane].speculative_margin,
			);
			actual: simulation.Convex_Contact_Manifold;
			actual_status := simulation.convex_4_manifold_wide_read_lane_into(
				&direct_wide, direct_offset, lane, &actual,
			);
			testing.expect_value(t, actual_status, expected_status);
			if lane < group_count
			{
				testing.expect_value(t, actual, expected);
			}
			else
			{
				testing.expect_value(t, actual.count, i32(0));
			}
		}
	}

	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 4, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);
	sphere_a := simulation.Sphere{0.75};
	sphere_b := simulation.Sphere{1.25};
	index_a, status_a := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere_a);
	index_b, status_b := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere_b);
	testing.expect_value(t, status_a, simulation.Physics_Status.Ok);
	testing.expect_value(t, status_b, simulation.Physics_Status.Ok);
	pair_storage_data: [33]simulation.Collision_Batcher_Pair;
	pair_storage := memory.Buffer(simulation.Collision_Batcher_Pair){
		memory=&pair_storage_data[0], length=i32(len(pair_storage_data)), id=-1,
	};
	callback := Callback_Context{allowed_child=-1};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(&batcher, pair_storage, &shapes, &tasks, {
			pair_completed=pair_completed, child_pair_completed=child_completed, allow_child_pair=allow_child,
		}, &callback, &pool), simulation.Physics_Status.Ok);
	identity = simulation.rigid_pose_identity();
	for pair_index in 0 ..< len(pair_storage_data)
	{
		pose_b := identity;
		pose_b.position = {1.25 + f32(pair_index) * 0.01, 0.05, -0.1};
		shape_a := index_a;
		shape_b := index_b;
		pose_a := identity;
		if pair_index & 1 != 0
		{
			shape_a, shape_b = shape_b, shape_a;
			pose_a, pose_b = pose_b, pose_a;
		}
		testing.expect_value(t, simulation.collision_batcher_add(
			&batcher, shape_a, shape_b, pose_a, pose_b, 0.05, i32(1000+pair_index),
		), simulation.Physics_Status.Ok);
	}
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.result_count, len(pair_storage_data));
	for pair_index in 0 ..< len(pair_storage_data)
	{
		testing.expect_value(t, callback.pair_ids[pair_index], i32(1000+pair_index));
		testing.expect_value(t, callback.results[pair_index].kind, simulation.Manifold_Kind.Convex);
		testing.expect_value(t, callback.results[pair_index].convex.count, i32(1));
		testing.expect_value(t, callback.results[pair_index].convex.contacts[0].feature_id, i32(0));
	}
}

@(test)
all_repaired_builtin_wide_routes_execute_full_bundles_and_masked_tails :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 16, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);

	sphere := simulation.Sphere{0.9};
	capsule := simulation.Capsule{0.65, 0.9};
	box := simulation.Box{0.9, 0.8, 1.0};
	triangle := simulation.Triangle{{-1, 0, -1}, {0, 0, 1}, {1, 0, -1}};
	cylinder := simulation.Cylinder{0.9, 0.8};
	indices: [simulation.BUILT_IN_SHAPE_TYPE_COUNT]simulation.Typed_Index;
	indices[0], _ = simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	indices[1], _ = simulation.shape_registry_add(&shapes, simulation.CAPSULE_TYPE_ID, &capsule);
	indices[2], _ = simulation.shape_registry_add(&shapes, simulation.BOX_TYPE_ID, &box);
	indices[3], _ = simulation.shape_registry_add(&shapes, simulation.TRIANGLE_TYPE_ID, &triangle);
	indices[4], _ = simulation.shape_registry_add(&shapes, simulation.CYLINDER_TYPE_ID, &cylinder);
	points, face_starts, face_indices := cube_hull_data();
	hull: simulation.Convex_Hull;
	testing.expect_value(t, simulation.convex_hull_create(
		&hull, &points[0], len(points), &face_starts[0], len(face_starts), &face_indices[0], len(face_indices), &pool,
	), simulation.Physics_Status.Ok);
	indices[5], _ = simulation.shape_registry_add(&shapes, simulation.CONVEX_HULL_TYPE_ID, &hull);
	for index in indices[:6]
	{
		testing.expect_value(t, simulation.typed_index_state(index), simulation.Reference_State.Present);
	}

	repaired_routes := [13][2]int{
		{1, 2}, {1, 3}, {1, 4}, {2, 2}, {2, 3}, {2, 4}, {2, 5},
		{3, 3}, {3, 4}, {3, 5}, {4, 4}, {4, 5}, {5, 5},
	};
	pair_storage_data: [33]simulation.Collision_Batcher_Pair;
	pair_storage := memory.Buffer(simulation.Collision_Batcher_Pair){
		memory=&pair_storage_data[0], length=i32(len(pair_storage_data)), id=-1,
	};
	callback := Callback_Context{allowed_child=-1};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(&batcher, pair_storage, &shapes, &tasks, {
			pair_completed=pair_completed, child_pair_completed=child_completed, allow_child_pair=allow_child,
		}, &callback, &pool), simulation.Physics_Status.Ok);
	identity := simulation.rigid_pose_identity();

	for route_index in 0 ..< len(repaired_routes)
	{
		counts: [13]int = {1, 2, 3, 4, 5, 6, 7, 8, 9, 16, 31, 32, 33};
		for count in counts
		{
			baseline: [len(pair_storage_data)]simulation.Manifold_Result;
			for repetition in 0 ..< 2
			{
				expected_offsets: [len(pair_storage_data)]math.Vector3;
				callback.result_count = 0;
				for pair_index in 0 ..< count
				{
					type_a := repaired_routes[route_index][0];
					type_b := repaired_routes[route_index][1];
					shape_a := indices[type_a];
					shape_b := indices[type_b];
					pose_a := identity;
					pose_b := identity;
					pose_b.position = {0.18 + f32(pair_index) * 0.015, 0.08, 0.12};
					pose_b.orientation = math.quaternion_from_axis_angle({0, 1, 0}, f32(pair_index) * 0.01);
					if type_a == simulation.TRIANGLE_TYPE_ID && type_b == simulation.TRIANGLE_TYPE_ID
					{
						pose_b.position.y = -0.04;
						pose_b.orientation = math.quaternion_from_axis_angle({1, 0, 0}, 3.14159265);
					}
					else if type_a == simulation.TRIANGLE_TYPE_ID && type_b == simulation.CONVEX_HULL_TYPE_ID
					{
						pose_b.position.y = -0.08;
					}
					if type_a != type_b && pair_index & 1 != 0
					{
						shape_a, shape_b = shape_b, shape_a;
						pose_a, pose_b = pose_b, pose_a;
					}
					expected_offsets[pair_index] = math.vector3_subtract(pose_b.position, pose_a.position);
					testing.expect_value(t, simulation.collision_batcher_add(
						&batcher, shape_a, shape_b, pose_a, pose_b, 0.1, i32(route_index*100+pair_index),
					), simulation.Physics_Status.Ok);
				}
				testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
				testing.expect_value(t, callback.result_count, count);
				for pair_index in 0 ..< count
				{
					actual := callback.results[pair_index];
					testing.expect_value(t, callback.pair_ids[pair_index], i32(route_index*100+pair_index));
					testing.expect_value(t, actual.kind, simulation.Manifold_Kind.Convex);
					testing.expectf(t, actual.convex.count >= 0 && actual.convex.count <= simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT,
						"route %d-%d pair %d: expected a bounded manifold result, got %d contacts",
						repaired_routes[route_index][0], repaired_routes[route_index][1], pair_index, actual.convex.count,
					);
					if actual.convex.count > 0
					{
						testing.expectf(t, math.vector3_distance(
							actual.convex.offset_b,
							expected_offsets[pair_index]
						) < 2e-5,
							"route %d-%d pair %d: offset_b expected %v, got %v",
							repaired_routes[route_index][0], repaired_routes[route_index][1], pair_index,
							expected_offsets[pair_index], actual.convex.offset_b,
						);
						normal_length_squared := math.vector3_length_squared(actual.convex.normal);
						testing.expectf(t, normal_length_squared > 0.99 && normal_length_squared < 1.01,
							"route %d-%d pair %d: expected a unit normal, got length squared %.7f",
							repaired_routes[route_index][0], repaired_routes[route_index][1], pair_index, normal_length_squared,
						);
					}
					for contact_index in 0 ..< int(actual.convex.count)
					{
						contact := actual.convex.contacts[contact_index];
						testing.expectf(t, contact.depth >= -0.1001 && contact.depth == contact.depth,
							"route %d-%d pair %d contact %d: invalid depth %.7f",
							repaired_routes[route_index][0], repaired_routes[route_index][1], pair_index, contact_index, contact.depth,
						);
						testing.expectf(t,
							contact.offset.x == contact.offset.x &&
							contact.offset.y == contact.offset.y &&
							contact.offset.z == contact.offset.z,
							"route %d-%d pair %d contact %d: non-finite offset %v",
							repaired_routes[route_index][0], repaired_routes[route_index][1], pair_index, contact_index, contact.offset,
						);
					}
					if repetition == 0
					{
						baseline[pair_index] = actual;
					}
					else
					{
						testing.expect_value(t, actual, baseline[pair_index]);
					}
				}
			}
		}
	}
}

@(test)
missing_collision_task_completes_one_empty_result_before_batch_admission :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 4, &pool), simulation.Physics_Status.Ok);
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
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);
	storage_data: [1]simulation.Collision_Batcher_Pair;
	callback := Callback_Context{allowed_child=-1};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(
		&batcher, {memory=&storage_data[0], length=1, id=-1}, &shapes, &tasks, {
			pair_completed=pair_completed,
		}, &callback, &pool,
	), simulation.Physics_Status.Ok);
	pose := simulation.rigid_pose_identity();
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, sphere_index, sphere_index, pose, pose, 0, 21,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, batcher.pair_count, 1);
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, custom_index, sphere_index, pose, pose, 0, 22,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, batcher.pair_count, 1);
	testing.expect_value(t, callback.result_count, 1);
	testing.expect_value(t, callback.pair_ids[0], i32(22));
	testing.expect_value(t, callback.results[0].kind, simulation.Manifold_Kind.Convex);
	testing.expect_value(t, callback.results[0].convex.count, i32(0));
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.result_count, 2);
	testing.expect_value(t, callback.pair_ids[0], i32(22));
	testing.expect_value(t, callback.pair_ids[1], i32(21));
}

@(test)
missing_compound_child_task_completes_the_shared_empty_contribution :: proc(t: ^testing.T)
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
		local_orientation=math.quaternion_identity(),
		shape_index=custom_index,
	};
	compound: simulation.Compound;
	testing.expect_value(t, simulation.compound_create(&compound, &child, 1, &pool), simulation.Physics_Status.Ok);
	defer simulation.compound_dispose(&compound, &pool);
	compound_index, compound_status := simulation.shape_registry_add(
		&shapes, simulation.COMPOUND_TYPE_ID, &compound,
	);
	testing.expect_value(t, compound_status, simulation.Physics_Status.Ok);
	big_compound: simulation.Big_Compound;
	testing.expect_value(t, simulation.big_compound_create(
		&big_compound, &child, 1, &shapes, &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.big_compound_dispose(&big_compound, &pool);
	big_compound_index, big_compound_status := simulation.shape_registry_add(
		&shapes, simulation.BIG_COMPOUND_TYPE_ID, &big_compound,
	);
	testing.expect_value(t, big_compound_status, simulation.Physics_Status.Ok);
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);
	pose := simulation.rigid_pose_identity();

	storage_data: [2]simulation.Collision_Batcher_Pair;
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
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, sphere_index, compound_index, pose, pose, 0, 41,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, sphere_index, big_compound_index, pose, pose, 0, 42,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, batcher.subpair_count, 0);
	testing.expect_value(t, callback.child_count, 2);
	testing.expect_value(t, callback.result_count, 2);
	for child_index in 0 ..< callback.child_count
	{
		testing.expect_value(t, callback.child_contact_counts[child_index], i32(0));
	}
	for result_index in 0 ..< callback.result_count
	{
		testing.expect_value(t, callback.results[result_index].kind, simulation.Manifold_Kind.Nonconvex);
		testing.expect_value(t, callback.results[result_index].nonconvex.count, i32(0));
	}

	mutating_storage: [1]simulation.Collision_Batcher_Pair;
	mutating_callback := Callback_Context{allowed_child=-1, child_mode=.Mutate};
	mutating_batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(
		&mutating_batcher, {memory=&mutating_storage[0], length=1, id=-1},
		&shapes, &tasks, {
			pair_completed=pair_completed,
			child_pair_completed=child_completed,
		}, &mutating_callback, &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.collision_batcher_dispose(&mutating_batcher);
	testing.expect_value(t, simulation.collision_batcher_add(
		&mutating_batcher, sphere_index, compound_index, pose, pose, 0, 43,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_flush(&mutating_batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, mutating_callback.child_count, 1);
	testing.expect_value(t, mutating_callback.child_contact_counts[0], i32(0));
	testing.expect_value(t, mutating_callback.result_count, 1);
	testing.expect_value(t, mutating_callback.results[0].kind, simulation.Manifold_Kind.Nonconvex);
	testing.expect_value(t, mutating_callback.results[0].nonconvex.count, i32(1));

	failing_storage: [1]simulation.Collision_Batcher_Pair;
	failing_callback := Callback_Context{allowed_child=-1, child_mode=.Fail};
	failing_batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(
		&failing_batcher, {memory=&failing_storage[0], length=1, id=-1},
		&shapes, &tasks, {
			pair_completed=pair_completed,
			child_pair_completed=child_completed,
		}, &failing_callback, &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.collision_batcher_dispose(&failing_batcher);
	testing.expect_value(t, simulation.collision_batcher_add(
		&failing_batcher, sphere_index, compound_index, pose, pose, 0, 44,
	), simulation.Physics_Status.Ok);
	testing.expect_value(
		t, simulation.collision_batcher_flush(&failing_batcher),
		simulation.Physics_Status.Invalid_Description,
	);
	testing.expect_value(t, failing_batcher.subpair_count, 0);
	testing.expect_value(t, failing_callback.child_count, 1);
	testing.expect_value(t, failing_callback.child_contact_counts[0], i32(0));
	testing.expect_value(t, failing_callback.result_count, 0);
}

@(test)
child_feature_composition_preserves_indices_beyond_eight_bits :: proc(t: ^testing.T)
{
	feature_id := i32(0x1234567);
	child_a := 513;
	child_b := 257;
	expected := feature_id ~ (i32(child_a) << 8) ~ (i32(child_b) << 16);
	testing.expect_value(t, simulation.collision_child_feature_id(child_a, child_b, feature_id), expected);
}

@(test)
u32_candidate_scratch_binds_smaller_worker_partition :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);

	allocated_before: u64 = memory.buffer_pool_total_allocated_byte_count(&pool);
	invalid_scratch, invalid_status := simulation.collision_batcher_take_scratch(
		&pool, 1, simulation.COLLISION_MESH_REDUCTION_CHILD_CAPACITY_MAX+1,
	);
	testing.expect_value(t, invalid_status, simulation.Physics_Status.Invalid_Argument);
	testing.expect_value(t, invalid_scratch.mesh_reduction_sources.memory, nil);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), allocated_before);

	TOTAL_PARENT_CAPACITY :: 10_240;
	TOTAL_CHILD_CAPACITY :: 65_536;
	WORKER_PARENT_CAPACITY :: 2_048;
	WORKER_CHILD_CAPACITY :: 13_108;

	scratch, scratch_status := simulation.collision_batcher_take_scratch(
		&pool, TOTAL_PARENT_CAPACITY, TOTAL_CHILD_CAPACITY,
	);
	if !testing.expect_value(t, scratch_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.collision_batcher_return_scratch(&pool, &scratch);
	testing.expect_value(
		t, scratch.candidate_refs.format,
		simulation.Collision_Reduction_Candidate_Format.Packed_U32,
	);

	candidate_count := WORKER_CHILD_CAPACITY * simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT;
	candidate_refs, candidate_status := simulation.collision_candidate_storage_slice(
		scratch.candidate_refs, 0, candidate_count,
	);
	if !testing.expect_value(t, candidate_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	children, children_status := simulation.collision_child_storage_partition_slice(
		scratch.children, 0, WORKER_CHILD_CAPACITY,
	);
	if !testing.expect_value(t, children_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	worker_scratch := simulation.Collision_Batcher_Scratch{
		children=children,
		continuations={
			memory=scratch.continuations.memory,
			length=WORKER_PARENT_CAPACITY,
			id=-1,
		},
		candidate_refs=candidate_refs,
		mesh_reduction_sources={memory=scratch.mesh_reduction_sources.memory, length=WORKER_CHILD_CAPACITY, id=-1},
		mesh_reduction_results={memory=scratch.mesh_reduction_results.memory, length=WORKER_CHILD_CAPACITY, id=-1},
		mesh_reduction_nodes={memory=scratch.mesh_reduction_nodes.memory, length=WORKER_CHILD_CAPACITY * 2, id=-1},
	};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(
		t,
		simulation.collision_batcher_bind_scratch(
		&batcher, worker_scratch,
		WORKER_PARENT_CAPACITY, WORKER_CHILD_CAPACITY,
	),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, batcher.candidate_refs.format,
		simulation.Collision_Reduction_Candidate_Format.Packed_U32,
	);
	for short_buffer in 0 ..< 3
	{
		short_scratch := worker_scratch;
		switch short_buffer
		{
			case 0:
				short_scratch.mesh_reduction_sources.length -= 1;
			case 1:
				short_scratch.mesh_reduction_results.length -= 1;
			case 2:
				short_scratch.mesh_reduction_nodes.length -= 1;
		}
		testing.expect_value(t, simulation.collision_batcher_bind_scratch(
			&batcher, short_scratch, WORKER_PARENT_CAPACITY, WORKER_CHILD_CAPACITY,
		), simulation.Physics_Status.Capacity_Missing);
		testing.expect_value(t, batcher.mesh_reduction_sources.memory, worker_scratch.mesh_reduction_sources.memory);
		testing.expect_value(t, batcher.mesh_reduction_results.memory, worker_scratch.mesh_reduction_results.memory);
		testing.expect_value(t, batcher.mesh_reduction_nodes.memory, worker_scratch.mesh_reduction_nodes.memory);
		testing.expect_value(t, batcher.mesh_reduction_sources.length, i32(WORKER_CHILD_CAPACITY));
		testing.expect_value(t, batcher.mesh_reduction_results.length, i32(WORKER_CHILD_CAPACITY));
		testing.expect_value(t, batcher.mesh_reduction_nodes.length, i32(WORKER_CHILD_CAPACITY * 2));
	}
	// disposing the borrowed worker must not return any root-owned pool slot
	available_before: [memory.BUFFER_POOL_POWER_COUNT]int;
	for power in 0 ..< len(available_before)
	{
		available, status := memory.buffer_pool_available_slot_count(&pool, power);
		testing.expect_value(t, status, memory.Memory_Status.Ok);
		available_before[power] = available;
	}
	shapes := simulation.Shape_Registry{pool=&pool};
	batcher.shapes = &shapes;
	batcher.state = .Ready;
	testing.expect_value(t, simulation.collision_batcher_dispose(&batcher), simulation.Physics_Status.Ok);
	for power in 0 ..< len(available_before)
	{
		available, status := memory.buffer_pool_available_slot_count(&pool, power);
		testing.expect_value(t, status, memory.Memory_Status.Ok);
		testing.expect_value(t, available, available_before[power]);
	}
}
