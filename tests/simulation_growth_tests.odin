package tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"
import core_math "core:math"
import "core:mem"
import "core:testing"
import simulation "entasis:internal/simulation"

create_small_simulation :: proc(
	t: ^testing.T, pool: ^memory.Buffer_Pool,
) -> ^simulation.Simulation
{
	description := simulation.simulation_create_description_default(pool);
	description.allocation_sizes = {
		bodies=2,
		statics=1,
		inactive_body_sets=1,
		shapes_per_type=1,
		constraints=2,
		constraint_batches=2,
		initial_constraints_per_type_batch=1,
		minimum_constraints_per_body=1,
		broad_phase_candidates=2,
		pairs=2,
		collision_child_pairs=2,
		inactive_pairs=1,
		pending_pairs_per_worker=2,
		workers=1,
	};
	simulation_memory, allocation_error := mem.alloc(
		size_of(simulation.Simulation), align_of(simulation.Simulation),
	);
	if !testing.expect(t, allocation_error == nil && simulation_memory != nil)
	{
		return nil;
	}
	simulation_value := (^simulation.Simulation)(simulation_memory);
	simulation_value^ = {};
	create_result := simulation.simulation_create(simulation_value, &description);
	if !testing.expect_value(t, create_result.status, simulation.Physics_Status.Ok)
	{
		_ = mem.free(simulation_memory);
		return nil;
	}
	return simulation_value;
}

release_small_simulation :: proc(simulation_value: ^simulation.Simulation)
{
	if simulation_value == nil
	{
		return;
	}
	if simulation_value.state == .Ready
	{
		_ = simulation.simulation_destroy(simulation_value);
	}
	_ = mem.free(simulation_value);
}

@(test)
simulation_contact_storage_grows_from_small_capacities :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(
		t, memory.buffer_pool_initialize(&pool, 4096, 2), memory.Memory_Status.Ok,
	)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	simulation_value := create_small_simulation(t, &pool);
	if simulation_value == nil
	{
		return;
	}
	defer release_small_simulation(simulation_value);

	body_shape_value := simulation.Box{0.45, 0.45, 0.45};
	floor_shape_value := simulation.Box{64, 0.5, 2};
	body_shape, body_shape_status := simulation.shape_registry_add(
		&simulation_value.shapes, simulation.BOX_TYPE_ID, &body_shape_value,
	);
	if !testing.expect_value(t, body_shape_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	floor_shape, floor_shape_status := simulation.shape_registry_add(
		&simulation_value.shapes, simulation.BOX_TYPE_ID, &floor_shape_value,
	);
	if !testing.expect_value(t, floor_shape_status, simulation.Physics_Status.Ok)
	{
		return;
	}

	floor_description := simulation.Static_Description{
		pose={orientation=math.quaternion_identity(), position={0, -0.5, 0}},
		shape=floor_shape,
	};
	_, static_status := simulation.simulation_add_static(simulation_value, &floor_description);
	if !testing.expect_value(t, static_status, simulation.Physics_Status.Ok)
	{
		return;
	}

	inertia, inertia_status := simulation.box_inertia(body_shape_value, 1);
	if !testing.expect_value(t, inertia_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	body_description := simulation.Body_Description{
		pose={orientation=math.quaternion_identity()},
		local_inertia=inertia,
		collidable={
			shape=body_shape,
			continuity=simulation.continuous_detection_passive(),
			maximum_speculative_margin=f32(core_math.F32_MAX),
		},
		activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=32},
	};
	for index in 0 ..< 32
	{
		body_description.pose.position = {f32(index) * 1.25 - 19.375, 0.44, 0};
		_, body_status := simulation.simulation_add_body(simulation_value, &body_description);
		if !testing.expectf(t, body_status == .Ok, "body %d failed with %v", index, body_status)
		{
			return;
		}
	}

	dt := f32(1.0 / 60.0);
	stage_status := simulation.simulation_sleep(simulation_value);
	if !testing.expectf(t, stage_status == .Ok, "sleep failed with %v", stage_status)
	{
		return;
	}
	stage_status = simulation.simulation_predict_bounding_boxes(simulation_value, dt);
	if !testing.expectf(t, stage_status == .Ok, "predict failed with %v", stage_status)
	{
		return;
	}
	stage_status = simulation.broad_phase_update(&simulation_value.broad_phase, nil);
	if !testing.expectf(t, stage_status == .Ok, "broad phase update failed with %v", stage_status)
	{
		return;
	}
	stage_status = simulation.narrow_phase_execute(
		&simulation_value.narrow_phase, nil, dt,
	);
	transaction_count := 0;
	for worker_index in 0 ..< simulation_value.narrow_phase.active_worker_count
	{
		transaction_count += int(
			simulation_value.narrow_phase.transaction_streams[worker_index].total_count,
		);
	}
	if !testing.expectf(
		t, stage_status == .Ok,
		"narrow phase failed with %v stage=%v transactions=%d candidates=%d",
		stage_status, simulation_value.narrow_phase.last_stage,
		transaction_count, simulation_value.narrow_phase.candidate_counts[0],
	)
	{
		return;
	}
	stage_status = simulation.simulation_solve(simulation_value, dt);
	if !testing.expectf(t, stage_status == .Ok, "solve failed with %v", stage_status)
	{
		return;
	}
	stage_status = simulation.simulation_incrementally_optimize_data_structures(simulation_value);
	if !testing.expectf(t, stage_status == .Ok, "optimize failed with %v", stage_status)
	{
		return;
	}
	testing.expect_value(
		t,
		simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].count,
		32,
	);
	testing.expect(t, simulation_value.solver.active_set.constraint_count >= 24);
	testing.expect(t, simulation_value.narrow_phase.pair_cache.mapping.count >= 24);
}

@(test)
simulation_sleeping_storage_grows_from_small_capacities :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(
		t, memory.buffer_pool_initialize(&pool, 4096, 2), memory.Memory_Status.Ok,
	)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	description := simulation.simulation_create_description_default(&pool);
	description.default_pose_context.gravity = {};
	description.default_pose_context.linear_damping = 0;
	description.default_pose_context.angular_damping = 0;
	description.allocation_sizes = {
		bodies=2,
		statics=1,
		inactive_body_sets=1,
		shapes_per_type=1,
		constraints=2,
		constraint_batches=2,
		initial_constraints_per_type_batch=1,
		minimum_constraints_per_body=1,
		broad_phase_candidates=2,
		pairs=2,
		collision_child_pairs=2,
		inactive_pairs=1,
		pending_pairs_per_worker=2,
		workers=1,
	};
	simulation_memory, allocation_error := mem.alloc(
		size_of(simulation.Simulation), align_of(simulation.Simulation),
	);
	if !testing.expect(t, allocation_error == nil && simulation_memory != nil)
	{
		return;
	}
	simulation_value := (^simulation.Simulation)(simulation_memory);
	simulation_value^ = {};
	create_result := simulation.simulation_create(simulation_value, &description);
	if !testing.expect_value(t, create_result.status, simulation.Physics_Status.Ok)
	{
		_ = mem.free(simulation_memory);
		return;
	}
	defer release_small_simulation(simulation_value);

	box := simulation.Box{0.5, 0.5, 0.5};
	shape, shape_status := simulation.shape_registry_add(
		&simulation_value.shapes, simulation.BOX_TYPE_ID, &box,
	);
	if !testing.expect_value(t, shape_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	inertia, inertia_status := simulation.box_inertia(box, 1);
	if !testing.expect_value(t, inertia_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	body_description := simulation.Body_Description{
		pose={orientation=math.quaternion_identity()},
		local_inertia=inertia,
		collidable={
			shape=shape,
			continuity=simulation.continuous_detection_passive(),
			maximum_speculative_margin=f32(core_math.F32_MAX),
		},
		activity={sleep_threshold=1, minimum_timestep_count_under_threshold=1},
	};
	body_count :: 32;
	for body_index in 0 ..< body_count
	{
		body_description.pose.position = {f32(body_index) * 4, 0, 0};
		_, body_status := simulation.simulation_add_body(simulation_value, &body_description);
		if !testing.expectf(
			t, body_status == .Ok, "sleeping body %d failed with %v",
			body_index, body_status,
		)
		{
			return;
		}
	}

	active_for_candidacy := &simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	for body_index in 0 ..< active_for_candidacy.count
	{
		simulation.island_sleeper_update_candidacy(
			&active_for_candidacy.activity.memory[body_index],
			active_for_candidacy.dynamics_state.memory[body_index].motion.velocity,
		);
	}

	initial_set_capacity := int(simulation_value.bodies.sets.length);
	initial_inactive_capacity := simulation_value.bodies.inactive_arena.capacity;
	for frame_index in 0 ..< body_count * 8
	{
		if simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].count == 0
		{
			break;
		}
		status := simulation.island_sleeper_update(
			&simulation_value.sleeper, nil,
		);
		if !testing.expectf(
			t, status == .Ok,
			"sleep update %d failed with %v active=%d sets=%d arena=%d static_leaves=%d",
			frame_index, status,
			simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].count,
			simulation_value.bodies.sets.length, simulation_value.bodies.inactive_arena.capacity,
			simulation_value.broad_phase.static_tree.leaf_count,
		)
		{
			return;
		}
	}

	active_count :=
		simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].count;
	testing.expect_value(t, active_count, 0);
	inactive_body_count := 0;
	inactive_set_count := 0;
	for set_index in 1 ..< int(simulation_value.bodies.sets.length)
	{
		set := &simulation_value.bodies.sets.memory[set_index];
		inactive_body_count += set.count;
		if set.count > 0
		{
			inactive_set_count += 1;
		}
	}
	testing.expect_value(t, inactive_body_count, body_count);
	testing.expect_value(t, inactive_set_count, body_count);
	testing.expect(t, int(simulation_value.bodies.sets.length) > initial_set_capacity);
	testing.expect(t, simulation_value.bodies.inactive_arena.capacity > initial_inactive_capacity);
	testing.expect(t, simulation_value.bodies.inactive_arena.capacity >= body_count);
	testing.expect_value(t, simulation_value.broad_phase.active_tree.leaf_count, 0);
	testing.expect_value(t, simulation_value.broad_phase.static_tree.leaf_count, body_count);

	active := &simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	resize_status := simulation.body_set_resize_capacity(active, 1, 1, &pool);
	if !testing.expect_value(t, resize_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	testing.expect(t, simulation.body_set_capacity(active) < body_count);
	for set_index in 1 ..< int(simulation_value.bodies.sets.length)
	{
		if simulation_value.bodies.sets.memory[set_index].count == 0
		{
			continue;
		}
		awaken_status := simulation.island_awakener_awaken_set(
			&simulation_value.awakener, set_index, nil, .Present,
		);
		if !testing.expectf(
			t, awaken_status == .Ok,
			"awaken set %d failed with %v active=%d capacity=%d",
			set_index, awaken_status, active.count, simulation.body_set_capacity(active),
		)
		{
			return;
		}
	}
	testing.expect_value(t, active.count, body_count);
	testing.expect(t, simulation.body_set_capacity(active) >= body_count);
	testing.expect_value(t, simulation_value.broad_phase.active_tree.leaf_count, body_count);
	testing.expect_value(t, simulation_value.broad_phase.static_tree.leaf_count, 0);
}

@(test)
simulation_direct_constraints_grow_from_small_capacities :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(
		t, memory.buffer_pool_initialize(&pool, 4096, 2), memory.Memory_Status.Ok,
	)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	simulation_value := create_small_simulation(t, &pool);
	if simulation_value == nil
	{
		return;
	}
	defer release_small_simulation(simulation_value);

	body_description := simulation.Body_Description{
		pose={orientation=math.quaternion_identity()},
		local_inertia={
			inverse_inertia_tensor={xx=1, yy=1, zz=1},
			inverse_mass=1,
		},
		activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=32},
	};
	constraint_count :: 64;
	constraints: [constraint_count]simulation.Constraint_Handle;
	spring := simulation.spring_settings_create(30, 1);
	constraint_description := simulation.Ball_Socket{
		local_offset_a={0.5, 0, 0},
		local_offset_b={-0.5, 0, 0},
		spring_settings=spring,
	};
	for constraint_index in 0 ..< constraint_count
	{
		handles: [4]simulation.Body_Handle;
		for body_index in 0 ..< 2
		{
			body_description.pose.position = {
				f32(constraint_index) * 4 + f32(body_index),
				0,
				0,
			};
			handle, body_status := simulation.simulation_add_body(
				simulation_value, &body_description,
			);
			if !testing.expectf(
				t, body_status == .Ok,
				"constraint body %d:%d failed with %v",
				constraint_index, body_index, body_status,
			)
			{
				return;
			}
			handles[body_index] = handle;
		}
		constraint, constraint_status := simulation.simulation_add_constraint(
			simulation_value, &handles, &constraint_description,
		);
		if !testing.expectf(
			t, constraint_status == .Ok,
			"constraint %d failed with %v",
			constraint_index, constraint_status,
		)
		{
			return;
		}
		constraints[constraint_index] = constraint;
	}
	testing.expect_value(
		t, simulation_value.solver.active_set.constraint_count, constraint_count,
	);
	for constraint in constraints
	{
		remove_status := simulation.simulation_remove_constraint(simulation_value, constraint);
		if !testing.expect_value(t, remove_status, simulation.Physics_Status.Ok)
		{
			return;
		}
	}
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, 0);
	testing.expect(
		t, simulation_value.solver.handle_pool.available_id_count >= constraint_count,
	);
}

run_contact_sleep_awaken_growth :: proc(t: ^testing.T, worker_count: int)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(
		t, memory.buffer_pool_initialize(&pool, 4096, 2), memory.Memory_Status.Ok,
	)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	description := simulation.simulation_create_description_default(&pool);
	description.default_pose_context.gravity = {};
	description.default_pose_context.linear_damping = 0;
	description.default_pose_context.angular_damping = 0;
	description.allocation_sizes = {
		bodies=2,
		statics=1,
		inactive_body_sets=1,
		shapes_per_type=1,
		constraints=2,
		constraint_batches=2,
		initial_constraints_per_type_batch=1,
		minimum_constraints_per_body=1,
		broad_phase_candidates=2,
		pairs=2,
		collision_child_pairs=16,
		inactive_pairs=1,
		pending_pairs_per_worker=2,
		workers=i32(worker_count),
	};
	simulation_memory, allocation_error := mem.alloc(
		size_of(simulation.Simulation), align_of(simulation.Simulation),
	);
	if !testing.expect(t, allocation_error == nil && simulation_memory != nil)
	{
		return;
	}
	simulation_value := (^simulation.Simulation)(simulation_memory);
	simulation_value^ = {};
	create_result := simulation.simulation_create(simulation_value, &description);
	if !testing.expect_value(t, create_result.status, simulation.Physics_Status.Ok)
	{
		_ = mem.free(simulation_memory);
		return;
	}

	dispatcher: threading.Thread_Dispatcher;
	dispatcher_ready := false;
	if worker_count > 1
	{
		dispatch_status := threading.thread_dispatcher_initialize(&dispatcher, worker_count, 65536);
		if !testing.expect_value(t, dispatch_status, threading.Threading_Status.Ok)
		{
			_ = simulation.simulation_destroy(simulation_value);
			_ = mem.free(simulation_memory);
			return;
		}
		dispatcher_ready = true;
	}
	defer
	{
		if dispatcher_ready
		{
			_ = threading.thread_dispatcher_shutdown(&dispatcher);
		}
		if simulation_value.state == .Ready
		{
			_ = simulation.simulation_destroy(simulation_value);
		}
		_ = mem.free(simulation_memory);
	}
	boundary: ^threading.Thread_Dispatcher_Boundary;
	if dispatcher_ready
	{
		boundary = threading.thread_dispatcher_boundary(&dispatcher);
	}

	box := simulation.Box{0.5, 0.5, 0.5};
	shape, shape_status := simulation.shape_registry_add(
		&simulation_value.shapes, simulation.BOX_TYPE_ID, &box,
	);
	if !testing.expect_value(t, shape_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	inertia, inertia_status := simulation.box_inertia(box, 1);
	if !testing.expect_value(t, inertia_status, simulation.Physics_Status.Ok)
	{
		return;
	}

	pair_count :: 16;
	body_count :: pair_count * 2;
	body_handles: [body_count]simulation.Body_Handle;
	body_description := simulation.Body_Description{
		pose={orientation=math.quaternion_identity()},
		local_inertia=inertia,
		collidable={
			shape=shape,
			continuity=simulation.continuous_detection_passive(),
			maximum_speculative_margin=f32(core_math.F32_MAX),
		},
		activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=32},
	};
	for pair_index in 0 ..< pair_count
	{
		base_x := f32(pair_index) * 4;
		for local_index in 0 ..< 2
		{
			body_index := pair_index * 2 + local_index;
			body_description.pose.position = {
				base_x + f32(local_index) * 0.9, 0, 0,
			};
			handle, body_status := simulation.simulation_add_body(
				simulation_value, &body_description,
			);
			if !testing.expectf(
				t, body_status == .Ok,
				"contact body %d failed with %v", body_index, body_status,
			)
			{
				return;
			}
			body_handles[body_index] = handle;
		}
	}

	dt := f32(1.0 / 60.0);
	status := simulation.simulation_predict_bounding_boxes(simulation_value, dt, boundary);
	if !testing.expect_value(t, status, simulation.Physics_Status.Ok)
	{
		return;
	}
	status = simulation.simulation_collision_detection(simulation_value, dt, boundary);
	if !testing.expectf(t, status == .Ok, "collision detection failed with %v", status)
	{
		return;
	}
	status = simulation.simulation_solve(simulation_value, dt, boundary);
	if !testing.expectf(t, status == .Ok, "initial solve failed with %v", status)
	{
		return;
	}
	status = simulation.simulation_incrementally_optimize_data_structures(simulation_value, boundary);
	if !testing.expect_value(t, status, simulation.Physics_Status.Ok)
	{
		return;
	}

	if !testing.expectf(
		t, simulation_value.narrow_phase.pair_cache.mapping.count >= pair_count,
		"expected at least %d active contact pairs, got %d",
		pair_count, simulation_value.narrow_phase.pair_cache.mapping.count,
	)
	{
		return;
	}
	if !testing.expectf(
		t, simulation_value.solver.active_set.constraint_count >= pair_count,
		"expected at least %d contact constraints, got %d",
		pair_count, simulation_value.solver.active_set.constraint_count,
	)
	{
		return;
	}

	active := &simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	for body_index in 0 ..< active.count
	{
		active.dynamics_state.memory[body_index].motion.velocity = {};
		active.activity.memory[body_index] = {
			sleep_threshold=1,
			minimum_timesteps_under_threshold=1,
		};
	}

	active_for_candidacy := &simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	for body_index in 0 ..< active_for_candidacy.count
	{
		simulation.island_sleeper_update_candidacy(
			&active_for_candidacy.activity.memory[body_index],
			active_for_candidacy.dynamics_state.memory[body_index].motion.velocity,
		);
	}

	initial_set_capacity := int(simulation_value.bodies.sets.length);
	initial_inactive_pair_capacity :=
		int(simulation_value.narrow_phase.pair_cache.inactive_entries.length);
	for iteration in 0 ..< body_count * 8
	{
		active_count := simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].count;
		if active_count == 0
		{
			break;
		}
		status = simulation.island_sleeper_update(
			&simulation_value.sleeper, boundary,
		);
		if !testing.expectf(
			t, status == .Ok,
			"contact sleep %d failed with %v active=%d inactive_constraints=%d inactive_pairs=%d",
			iteration, status,
			simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].count,
			simulation_value.sleeper.inactive_constraint_count,
			simulation_value.narrow_phase.pair_cache.inactive_count,
		)
		{
			return;
		}
	}

	active = &simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	if !testing.expect_value(t, active.count, 0)
	{
		return;
	}
	if !testing.expectf(
		t, simulation_value.sleeper.inactive_constraint_count >= pair_count,
		"expected at least %d inactive constraints, got %d",
		pair_count, simulation_value.sleeper.inactive_constraint_count,
	)
	{
		return;
	}
	if !testing.expectf(
		t, simulation_value.narrow_phase.pair_cache.inactive_count >= pair_count,
		"expected at least %d inactive pairs, got %d",
		pair_count, simulation_value.narrow_phase.pair_cache.inactive_count,
	)
	{
		return;
	}
	if !testing.expect(t, int(simulation_value.bodies.sets.length) > initial_set_capacity)
	{
		return;
	}
	if !testing.expect(
		t, int(simulation_value.narrow_phase.pair_cache.inactive_entries.length) >
		initial_inactive_pair_capacity,
	)
	{
		return;
	}

	resize_status := simulation.body_set_resize_capacity(active, 1, 1, &pool);
	if !testing.expect_value(t, resize_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	if !testing.expect(t, simulation.body_set_capacity(active) < body_count)
	{
		return;
	}

	for set_index in 1 ..< int(simulation_value.bodies.sets.length)
	{
		if simulation_value.bodies.sets.memory[set_index].count == 0
		{
			continue;
		}
		status = simulation.island_awakener_awaken_set(
			&simulation_value.awakener, set_index, boundary, .Present,
		);
		if !testing.expectf(
			t, status == .Ok,
			"contact awaken set %d failed with %v active=%d capacity=%d inactive_constraints=%d inactive_pairs=%d",
			set_index, status, active.count, simulation.body_set_capacity(active),
			simulation_value.sleeper.inactive_constraint_count,
			simulation_value.narrow_phase.pair_cache.inactive_count,
		)
		{
			return;
		}
	}

	if !testing.expect_value(t, active.count, body_count)
	{
		return;
	}
	if !testing.expect(t, simulation.body_set_capacity(active) >= body_count)
	{
		return;
	}
	if !testing.expectf(
		t, simulation_value.solver.active_set.constraint_count >= pair_count,
		"expected restored constraints, got %d",
		simulation_value.solver.active_set.constraint_count,
	)
	{
		return;
	}
	if !testing.expectf(
		t, simulation_value.narrow_phase.pair_cache.mapping.count >= pair_count,
		"expected restored pairs, got %d",
		simulation_value.narrow_phase.pair_cache.mapping.count,
	)
	{
		return;
	}
	if !testing.expect_value(t, simulation_value.sleeper.inactive_constraint_count, 0)
	{
		return;
	}
	if !testing.expect_value(t, simulation_value.narrow_phase.pair_cache.inactive_count, 0)
	{
		return;
	}

	status = simulation.simulation_timestep(simulation_value, dt, boundary);
	testing.expectf(t, status == .Ok, "post-awaken timestep failed with %v", status);
}

@(test)
simulation_contact_sleep_awaken_growth_single_threaded :: proc(t: ^testing.T)
{
	run_contact_sleep_awaken_growth(t, 1);
}

@(test)
simulation_contact_sleep_awaken_growth_four_workers :: proc(t: ^testing.T)
{
	run_contact_sleep_awaken_growth(t, 4);
}

@(test)
simulation_constrained_sleep_and_awaken_grows_all_destinations :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(
		t, memory.buffer_pool_initialize(&pool, 4096, 2), memory.Memory_Status.Ok,
	)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	description := simulation.simulation_create_description_default(&pool);
	description.default_pose_context.gravity = {};
	description.default_pose_context.linear_damping = 0;
	description.default_pose_context.angular_damping = 0;
	description.allocation_sizes = {
		bodies=2,
		statics=1,
		inactive_body_sets=1,
		shapes_per_type=1,
		constraints=2,
		constraint_batches=2,
		initial_constraints_per_type_batch=1,
		minimum_constraints_per_body=1,
		broad_phase_candidates=2,
		pairs=2,
		collision_child_pairs=2,
		inactive_pairs=1,
		pending_pairs_per_worker=2,
		workers=1,
	};
	simulation_memory, allocation_error := mem.alloc(
		size_of(simulation.Simulation), align_of(simulation.Simulation),
	);
	if !testing.expect(t, allocation_error == nil && simulation_memory != nil)
	{
		return;
	}
	simulation_value := (^simulation.Simulation)(simulation_memory);
	simulation_value^ = {};
	create_result := simulation.simulation_create(simulation_value, &description);
	if !testing.expect_value(t, create_result.status, simulation.Physics_Status.Ok)
	{
		_ = mem.free(simulation_memory);
		return;
	}
	defer release_small_simulation(simulation_value);

	box := simulation.Box{0.5, 0.5, 0.5};
	shape, shape_status := simulation.shape_registry_add(
		&simulation_value.shapes, simulation.BOX_TYPE_ID, &box,
	);
	if !testing.expect_value(t, shape_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	inertia, inertia_status := simulation.box_inertia(box, 1);
	if !testing.expect_value(t, inertia_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	body_description := simulation.Body_Description{
		pose={orientation=math.quaternion_identity()},
		local_inertia=inertia,
		collidable={
			shape=shape,
			continuity=simulation.continuous_detection_passive(),
			maximum_speculative_margin=f32(core_math.F32_MAX),
		},
		activity={
			sleep_threshold=f32(core_math.F32_MAX),
			minimum_timestep_count_under_threshold=1,
		},
	};

	island_count :: 8;
	body_count :: island_count * 2;
	body_handles: [body_count]simulation.Body_Handle;
	spring := simulation.spring_settings_create(30, 1);
	constraint_description := simulation.Ball_Socket{
		local_offset_a={},
		local_offset_b={},
		spring_settings=spring,
	};
	for island_index in 0 ..< island_count
	{
		pair_handles: [4]simulation.Body_Handle;
		base_x := f32(island_index) * 4;
		for body_index in 0 ..< 2
		{
			body_description.pose.position = {
				base_x + f32(body_index) * 0.45,
				0,
				0,
			};
			handle, body_status := simulation.simulation_add_body(
				simulation_value, &body_description,
			);
			if !testing.expectf(
				t, body_status == .Ok,
				"island %d body %d failed with %v",
				island_index, body_index, body_status,
			)
			{
				return;
			}
			pair_handles[body_index] = handle;
			body_handles[island_index * 2 + body_index] = handle;
		}
		_, constraint_status := simulation.simulation_add_constraint(
			simulation_value, &pair_handles, &constraint_description,
		);
		if !testing.expectf(
			t, constraint_status == .Ok,
			"island %d constraint failed with %v",
			island_index, constraint_status,
		)
		{
			return;
		}
	}

	dt := f32(1.0 / 60.0);
	stage_status := simulation.simulation_predict_bounding_boxes(simulation_value, dt);
	if !testing.expectf(t, stage_status == .Ok, "predict failed with %v", stage_status)
	{
		return;
	}
	stage_status = simulation.broad_phase_update(&simulation_value.broad_phase, nil);
	if !testing.expectf(t, stage_status == .Ok, "broad phase update failed with %v", stage_status)
	{
		return;
	}
	stage_status = simulation.narrow_phase_execute(
		&simulation_value.narrow_phase, nil, dt,
	);
	if !testing.expectf(t, stage_status == .Ok, "narrow phase failed with %v", stage_status)
	{
		return;
	}

	active_constraint_count := simulation_value.solver.active_set.constraint_count;
	active_pair_count := simulation_value.narrow_phase.pair_cache.mapping.count;
	if !testing.expect(t, active_constraint_count >= island_count * 2)
	{
		return;
	}
	if !testing.expect(t, active_pair_count >= island_count)
	{
		return;
	}

	for frame_index in 0 ..< body_count * 8
	{
		if simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].count == 0
		{
			break;
		}
		sleep_status := simulation.island_sleeper_update(
			&simulation_value.sleeper, nil,
		);
		if !testing.expectf(
			t, sleep_status == .Ok,
			"constrained sleep update %d failed with %v",
			frame_index, sleep_status,
		)
		{
			return;
		}
	}

	active := &simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	testing.expect_value(t, active.count, 0);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, 0);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 0);
	testing.expect_value(
		t, simulation_value.narrow_phase.pair_cache.inactive_count, active_pair_count,
	);
	testing.expect_value(
		t, simulation_value.sleeper.inactive_constraint_count, int(active_constraint_count),
	);
	testing.expect(
		t, int(simulation_value.narrow_phase.pair_cache.inactive_entries.length) >
		int(description.allocation_sizes.inactive_pairs),
	);

	resize_status := simulation.body_set_resize_capacity(active, 1, 1, &pool);
	if !testing.expect_value(t, resize_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	for set_index in 1 ..< int(simulation_value.bodies.sets.length)
	{
		set := &simulation_value.bodies.sets.memory[set_index];
		if set.count == 0
		{
			continue;
		}
		for body_index in 0 ..< set.count
		{
			list := &set.constraints.memory[body_index];
			list_resize_status := simulation.physics_resize_buffer_capacity(
				&pool, &list.span, 1, list.count,
			);
			if !testing.expect_value(
				t, list_resize_status, simulation.Physics_Status.Ok,
			)
			{
				return;
			}
		}
	}
	for batch_index in 0 ..< int(simulation_value.solver.active_set.batches.length)
	{
		batch := &simulation_value.solver.active_set.batches.memory[batch_index];
		for type_batch_index in 0 ..< int(batch.type_batch_count)
		{
			type_batch := &batch.type_batches.memory[type_batch_index];
			if type_batch.state != .Allocated
			{
				continue;
			}
			type_resize_status := simulation.type_batch_resize(type_batch, 1, &pool);
			if !testing.expect_value(
				t, type_resize_status, simulation.Physics_Status.Ok,
			)
			{
				return;
			}
		}
	}

	for set_index in 1 ..< int(simulation_value.bodies.sets.length)
	{
		if simulation_value.bodies.sets.memory[set_index].count == 0
		{
			continue;
		}
		awaken_status := simulation.island_awakener_awaken_set(
			&simulation_value.awakener, set_index, nil, .Present,
		);
		if !testing.expectf(
			t, awaken_status == .Ok,
			"constrained awaken set %d failed with %v",
			set_index, awaken_status,
		)
		{
			return;
		}
	}

	testing.expect_value(t, active.count, body_count);
	testing.expect_value(
		t, simulation_value.solver.active_set.constraint_count, active_constraint_count,
	);
	testing.expect_value(
		t, simulation_value.narrow_phase.pair_cache.mapping.count, active_pair_count,
	);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.inactive_count, 0);
	testing.expect_value(t, simulation_value.sleeper.inactive_constraint_count, 0);
	for handle in body_handles
	{
		location, resolve_status := simulation.bodies_resolve(&simulation_value.bodies, handle);
		if !testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, location.set_index, i32(simulation.BODIES_ACTIVE_SET_INDEX));
		list := &active.constraints.memory[location.index];
		testing.expect(t, list.count >= 2);
	}

	stage_status = simulation.simulation_timestep(simulation_value, dt);
	testing.expect_value(t, stage_status, simulation.Physics_Status.Ok);
}

run_reused_pool_contact_awakening_iteration :: proc(
	t: ^testing.T, pool: ^memory.Buffer_Pool, worker_count, iteration: int,
)
{
	description := simulation.simulation_create_description_default(pool);
	description.default_pose_context.gravity = {};
	description.default_pose_context.linear_damping = 0;
	description.default_pose_context.angular_damping = 0;
	description.solve_description = {
		velocity_iteration_count=2,
		substep_count=1,
		fallback_batch_threshold=1,
	};
	description.allocation_sizes = {
		bodies=2,
		statics=1,
		inactive_body_sets=1,
		shapes_per_type=1,
		constraints=2,
		constraint_batches=2,
		initial_constraints_per_type_batch=1,
		minimum_constraints_per_body=1,
		broad_phase_candidates=2,
		pairs=2,
		collision_child_pairs=i32(max(worker_count, 2)),
		inactive_pairs=1,
		pending_pairs_per_worker=2,
		workers=i32(worker_count),
	};
	simulation_memory, allocation_error := mem.alloc(
		size_of(simulation.Simulation), align_of(simulation.Simulation),
	);
	if !testing.expectf(
		t, allocation_error == nil && simulation_memory != nil,
		"reuse iteration %d failed to allocate simulation", iteration,
	)
	{
		return;
	}
	simulation_value := (^simulation.Simulation)(simulation_memory);
	simulation_value^ = {};
	create_result := simulation.simulation_create(simulation_value, &description);
	if !testing.expectf(
		t, create_result.status == .Ok,
		"reuse iteration %d create failed with %v", iteration, create_result.status,
	)
	{
		_ = mem.free(simulation_memory);
		return;
	}

	dispatcher: threading.Thread_Dispatcher;
	dispatcher_ready := false;
	if worker_count > 1
	{
		dispatch_status := threading.thread_dispatcher_initialize(
			&dispatcher, worker_count, 65536,
		);
		if !testing.expectf(
			t, dispatch_status == .Ok,
			"reuse iteration %d dispatcher failed with %v",
			iteration, dispatch_status,
		)
		{
			_ = simulation.simulation_destroy(simulation_value);
			_ = mem.free(simulation_memory);
			return;
		}
		dispatcher_ready = true;
	}
	defer
	{
		if dispatcher_ready
		{
			_ = threading.thread_dispatcher_shutdown(&dispatcher);
		}
		if simulation_value.state == .Ready
		{
			_ = simulation.simulation_destroy(simulation_value);
		}
		_ = mem.free(simulation_memory);
	}
	boundary: ^threading.Thread_Dispatcher_Boundary;
	if dispatcher_ready
	{
		boundary = threading.thread_dispatcher_boundary(&dispatcher);
	}

	box := simulation.Box{0.45, 0.45, 0.45};
	shape, shape_status := simulation.shape_registry_add(
		&simulation_value.shapes, simulation.BOX_TYPE_ID, &box,
	);
	if !testing.expectf(
		t, shape_status == .Ok,
		"reuse iteration %d shape failed with %v", iteration, shape_status,
	)
	{
		return;
	}
	inertia, inertia_status := simulation.box_inertia(box, 1);
	if !testing.expectf(
		t, inertia_status == .Ok,
		"reuse iteration %d inertia failed with %v", iteration, inertia_status,
	)
	{
		return;
	}

	SET_COUNT :: 2;
	BODIES_PER_SET :: 4;
	SLEEPING_BODY_COUNT :: SET_COUNT * BODIES_PER_SET;
	TOTAL_BODY_COUNT :: SLEEPING_BODY_COUNT * 2;
	sleeping_handles: [SLEEPING_BODY_COUNT]simulation.Body_Handle;
	body_description := simulation.Body_Description{
		pose={orientation=math.quaternion_identity()},
		local_inertia=inertia,
		collidable={
			shape=shape,
			continuity=simulation.continuous_detection_passive(),
			maximum_speculative_margin=f32(core_math.F32_MAX),
		},
		activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=32},
	};
	for body_index in 0 ..< SLEEPING_BODY_COUNT
	{
		body_description.pose.position = {f32(body_index) * 4, 0, 0};
		handle, body_status := simulation.simulation_add_body(
			simulation_value, &body_description,
		);
		if !testing.expectf(
			t, body_status == .Ok,
			"reuse iteration %d sleeping body %d failed with %v",
			iteration, body_index, body_status,
		)
		{
			return;
		}
		sleeping_handles[body_index] = handle;
	}
	for body_index in 0 ..< SLEEPING_BODY_COUNT
	{
		body_description.pose.position = {f32(body_index) * 4, 0, 0};
		_, body_status := simulation.simulation_add_body(
			simulation_value, &body_description,
		);
		if !testing.expectf(
			t, body_status == .Ok,
			"reuse iteration %d active body %d failed with %v",
			iteration, body_index, body_status,
		)
		{
			return;
		}
	}

	capacity_status := simulation.island_sleeper_ensure_capacity(
		&simulation_value.sleeper,
		max(int(simulation_value.bodies.handle_to_location.length), SLEEPING_BODY_COUNT),
		max(int(simulation_value.solver.handle_to_constraint.length), 1),
	);
	if !testing.expectf(
		t, capacity_status == .Ok,
		"reuse iteration %d sleeper growth failed with %v",
		iteration, capacity_status,
	)
	{
		return;
	}
	scaffold := &simulation_value.sleeper.scaffold;
	for set_index in 0 ..< SET_COUNT
	{
		for body_index in 0 ..< BODIES_PER_SET
		{
			scaffold.island_bodies.memory[body_index] =
				sleeping_handles[set_index * BODIES_PER_SET + body_index];
		}
		sleep_status := simulation.island_sleeper_sleep_island(
			&simulation_value.sleeper, scaffold, BODIES_PER_SET, 0, boundary,
		);
		if !testing.expectf(
			t, sleep_status == .Ok,
			"reuse iteration %d sleep set %d failed with %v",
			iteration, set_index, sleep_status,
		)
		{
			return;
		}
	}
	active := &simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	if !testing.expectf(
		t, active.count == SLEEPING_BODY_COUNT,
		"reuse iteration %d expected %d active bodies before contact, got %d",
		iteration, SLEEPING_BODY_COUNT, active.count,
	)
	{
		return;
	}

	step_status := simulation.simulation_timestep(
		simulation_value, f32(1.0 / 60.0), boundary,
	);
	if !testing.expectf(
		t, step_status == .Ok,
		"reuse iteration %d timestep failed with %v stage=%v",
		iteration, step_status, simulation_value.narrow_phase.last_stage,
	)
	{
		return;
	}
	if !testing.expectf(
		t, active.count == TOTAL_BODY_COUNT,
		"reuse iteration %d expected %d awakened bodies, got %d",
		iteration, TOTAL_BODY_COUNT, active.count,
	)
	{
		return;
	}
	inactive_set_count := 0;
	for set_index in 1 ..< int(simulation_value.bodies.sets.length)
	{
		set := &simulation_value.bodies.sets.memory[set_index];
		if set.state == .Allocated && set.count > 0
		{
			inactive_set_count += 1;
		}
	}
	if !testing.expectf(
		t, inactive_set_count == 0,
		"reuse iteration %d left %d inactive sets",
		iteration, inactive_set_count,
	)
	{
		return;
	}
	if !testing.expectf(
		t, simulation_value.narrow_phase.pair_cache.mapping.count >= SLEEPING_BODY_COUNT,
		"reuse iteration %d expected at least %d pairs, got %d",
		iteration, SLEEPING_BODY_COUNT,
		simulation_value.narrow_phase.pair_cache.mapping.count,
	)
	{
		return;
	}
}

@(test)
simulation_pool_reuse_preserves_contact_awakening_growth :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(
		t, memory.buffer_pool_initialize(&pool, 4096, 2), memory.Memory_Status.Ok,
	)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	worker_counts := [2]int{1, 4};
	for worker_count in worker_counts
	{
		for iteration in 0 ..< 3
		{
			run_reused_pool_contact_awakening_iteration(
				t, &pool, worker_count, iteration,
			);
			if testing.failed(t)
			{
				return;
			}
		}
	}
}

@(test)
simulation_grows_from_small_initial_capacities :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(
		t, memory.buffer_pool_initialize(&pool, 4096, 2), memory.Memory_Status.Ok,
	)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	description := simulation.simulation_create_description_default(&pool);
	description.allocation_sizes = {
		bodies=2,
		statics=2,
		inactive_body_sets=1,
		shapes_per_type=1,
		constraints=8,
		constraint_batches=2,
		initial_constraints_per_type_batch=1,
		minimum_constraints_per_body=1,
		broad_phase_candidates=8,
		pairs=8,
		collision_child_pairs=16,
		inactive_pairs=1,
		pending_pairs_per_worker=8,
		workers=1,
	};

	simulation_memory, allocation_error := mem.alloc(
		size_of(simulation.Simulation), align_of(simulation.Simulation),
	);
	if !testing.expect(t, allocation_error == nil && simulation_memory != nil)
	{
		return;
	}
	defer mem.free(simulation_memory);
	simulation_value := (^simulation.Simulation)(simulation_memory);
	simulation_value^ = {};
	create_result := simulation.simulation_create(simulation_value, &description);
	if !testing.expect_value(t, create_result.status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(simulation_value);

	shapes: [64]simulation.Typed_Index;
	for index in 0 ..< len(shapes)
	{
		box := simulation.Box{
			0.4 + f32(index % 3) * 0.01,
			0.4 + f32(index % 5) * 0.01,
			0.4 + f32(index % 7) * 0.01,
		};
		shape, shape_status := simulation.shape_registry_add(
			&simulation_value.shapes, simulation.BOX_TYPE_ID, &box,
		);
		if !testing.expect_value(t, shape_status, simulation.Physics_Status.Ok)
		{
			return;
		}
		shapes[index] = shape;
	}
	for index in 0 ..< len(shapes)
	{
		shape, _, resolve_status := simulation.shape_registry_resolve(
			&simulation_value.shapes, shapes[index],
		);
		if !testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok)
		{
			return;
		}
		box := (^simulation.Box)(shape)^;
		testing.expect_value(t, box.half_width, 0.4 + f32(index % 3) * 0.01);
		testing.expect_value(t, box.half_height, 0.4 + f32(index % 5) * 0.01);
		testing.expect_value(t, box.half_length, 0.4 + f32(index % 7) * 0.01);
	}

	inertia, inertia_status := simulation.box_inertia(simulation.Box{0.4, 0.4, 0.4}, 1);
	if !testing.expect_value(t, inertia_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	body_description := simulation.Body_Description{
		pose={orientation=math.quaternion_identity()},
		local_inertia=inertia,
		collidable={
			continuity=simulation.continuous_detection_passive(),
			maximum_speculative_margin=f32(core_math.F32_MAX),
		},
		activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=32},
	};
	body_handles: [128]simulation.Body_Handle;
	for index in 0 ..< len(body_handles)
	{
		body_description.pose.position = {f32(index) * 4, 100, 0};
		body_description.collidable.shape = shapes[index % len(shapes)];
		handle, body_status := simulation.simulation_add_body(simulation_value, &body_description);
		if !testing.expectf(t, body_status == .Ok, "body %d failed with %v", index, body_status)
		{
			return;
		}
		body_handles[index] = handle;
	}
	for index in 0 ..< len(body_handles)
	{
		description, body_status := simulation.bodies_get_description(
			&simulation_value.bodies, body_handles[index],
		);
		if !testing.expect_value(t, body_status, simulation.Physics_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, description.pose.position.x, f32(index) * 4);
		testing.expect_value(t, description.pose.position.y, f32(100));
		testing.expect_value(t, description.collidable.shape.packed, shapes[index % len(shapes)].packed);
	}

	static_handles: [64]simulation.Static_Handle;
	for index in 0 ..< len(static_handles)
	{
		static_description := simulation.Static_Description{
			pose={
				orientation=math.quaternion_identity(),
				position={f32(index) * 4, -100, 0},
			},
			shape=shapes[index],
		};
		handle, static_status := simulation.simulation_add_static(simulation_value, &static_description);
		if !testing.expect_value(t, static_status, simulation.Physics_Status.Ok)
		{
			return;
		}
		static_handles[index] = handle;
	}
	for index in 0 ..< len(static_handles)
	{
		description, static_status := simulation.statics_get_description(
			&simulation_value.statics, static_handles[index],
		);
		if !testing.expect_value(t, static_status, simulation.Physics_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, description.pose.position.x, f32(index) * 4);
		testing.expect_value(t, description.pose.position.y, f32(-100));
		testing.expect_value(t, description.shape.packed, shapes[index].packed);
	}

	testing.expect_value(
		t,
		simulation.simulation_timestep(simulation_value, f32(1.0 / 60.0)),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t,
		simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].count,
		len(body_handles),
	);
	testing.expect_value(t, simulation_value.statics.count, len(static_handles));
	testing.expect(t, int(simulation_value.bodies.handle_to_location.length) >= len(body_handles));
	testing.expect(t, int(simulation_value.statics.handle_to_index.length) >= len(static_handles));

	for handle in body_handles
	{
		if !testing.expect_value(
			t, simulation.simulation_remove_body(simulation_value, handle), simulation.Physics_Status.Ok,
		)
		{
			return;
		}
	}
	for handle in static_handles
	{
		if !testing.expect_value(
			t, simulation.simulation_remove_static(simulation_value, handle), simulation.Physics_Status.Ok,
		)
		{
			return;
		}
	}
	testing.expect_value(
		t,
		simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].count,
		0,
	);
	testing.expect_value(t, simulation_value.statics.count, 0);
	testing.expect(t, simulation_value.bodies.handle_pool.available_id_count >= len(body_handles));
	testing.expect(t, simulation_value.statics.handle_pool.available_id_count >= len(static_handles));

	box_batch := &simulation_value.shapes.batches[simulation.BOX_TYPE_ID];
	for shape in shapes
	{
		if !testing.expect_value(
			t, simulation.shape_registry_remove(&simulation_value.shapes, shape), simulation.Physics_Status.Ok,
		)
		{
			return;
		}
	}
	testing.expect_value(t, box_batch.active_count, 0);
	testing.expect(t, box_batch.ids.available_id_count >= len(shapes));
	for index in 0 ..< len(shapes)
	{
		box := simulation.Box{
			0.5 + f32(index % 3) * 0.01,
			0.5 + f32(index % 5) * 0.01,
			0.5 + f32(index % 7) * 0.01,
		};
		shape, shape_status := simulation.shape_registry_add(
			&simulation_value.shapes, simulation.BOX_TYPE_ID, &box,
		);
		if !testing.expect_value(t, shape_status, simulation.Physics_Status.Ok)
		{
			return;
		}
		shapes[index] = shape;
	}
	testing.expect_value(t, box_batch.active_count, len(shapes));
}
