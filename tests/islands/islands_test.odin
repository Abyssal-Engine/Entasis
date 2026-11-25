package island_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"

import "core:mem"
import "core:testing"
import simulation "entasis:internal/simulation"

prepare_pool :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool)
{
	testing.expect_value(t, memory.buffer_pool_initialize(pool, 256), memory.Memory_Status.Ok);
	for power in 0 ..= 22
	{
		testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(pool, 524288, power), memory.Memory_Status.Ok);
	}
}

allocate_simulation :: proc(t: ^testing.T) -> ^simulation.Simulation
{
	memory_value, allocation_error := mem.alloc(size_of(simulation.Simulation), align_of(simulation.Simulation));
	if !testing.expect(t, allocation_error == nil && memory_value != nil)
	{
		return nil;
	}
	simulation_value := (^simulation.Simulation)(memory_value);
	simulation_value^ = {};
	return simulation_value;
}

small_description :: proc(pool: ^memory.Buffer_Pool) -> simulation.Simulation_Create_Description
{
	description := simulation.simulation_create_description_default(pool);
	description.allocation_sizes = {
		bodies=32, statics=16, inactive_body_sets=8, shapes_per_type=8,
		constraints=64, constraint_batches=8, initial_constraints_per_type_batch=8,
		minimum_constraints_per_body=8, broad_phase_candidates=128, pairs=128,
		inactive_pairs=64, pending_pairs_per_worker=64, workers=1,
	};
	description.default_pose_context.gravity = {};
	return description;
}

sleeping_body :: proc(shape: simulation.Typed_Index, position: math.Vector3) -> simulation.Body_Description
{
	return {
		pose={orientation=math.quaternion_identity(), position=position},
		local_inertia={inverse_inertia_tensor={1, 0, 1, 0, 0, 1}, inverse_mass=1},
		collidable={shape=shape, maximum_speculative_margin=0.1},
		activity={sleep_threshold=1, minimum_timestep_count_under_threshold=1},
	};
}

Island_Dispatch_State :: struct
{
	inner:                   ^threading.Thread_Dispatcher_Boundary,
	traversal_maximum:       int,
	constraint_gather_maximum: int,
	body_gather_maximum:      int,
	awakener_phase_one_maximum: int,
	awakener_phase_two_maximum: int,
}

island_recording_dispatch :: proc "contextless" (
	dispatcher: ^threading.Thread_Dispatcher_Boundary, worker: threading.Dispatcher_Worker_Proc,
	maximum_worker_count: int, unmanaged_context: rawptr,
) -> threading.Threading_Status
{
	if dispatcher == nil || dispatcher.dispatcher == nil
	{
		return .Invalid_Argument;
	}
	state := (^Island_Dispatch_State)(dispatcher.dispatcher);
	if worker == simulation.island_sleeper_traversal_worker
	{
		state.traversal_maximum = max(state.traversal_maximum, maximum_worker_count);
	}
	else if worker == simulation.island_sleeper_constraint_gather_worker
	{
		state.constraint_gather_maximum = max(state.constraint_gather_maximum, maximum_worker_count);
	}
	else if worker == simulation.island_sleeper_body_gather_worker
	{
		state.body_gather_maximum = max(state.body_gather_maximum, maximum_worker_count);
	}
	else if worker == simulation.island_awakener_phase_one_worker
	{
		state.awakener_phase_one_maximum = max(state.awakener_phase_one_maximum, maximum_worker_count);
	}
	else if worker == simulation.island_awakener_phase_two_worker
	{
		state.awakener_phase_two_maximum = max(state.awakener_phase_two_maximum, maximum_worker_count);
	}
	return state.inner.dispatch(state.inner, worker, maximum_worker_count, unmanaged_context);
}

island_recording_worker_pool :: proc (
	dispatcher: ^threading.Thread_Dispatcher_Boundary, worker_index: int,
) -> (^memory.Buffer_Pool, threading.Threading_Status)
{
	if dispatcher == nil || dispatcher.dispatcher == nil
	{
		return nil, .Invalid_Argument;
	}
	state := (^Island_Dispatch_State)(dispatcher.dispatcher);
	return state.inner.worker_pool(state.inner, worker_index);
}

@(test)
filtered_sleep_candidate_selection_preserves_order_and_schedule :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(
		t, threading.thread_dispatcher_initialize(&dispatcher, 2, 65536), threading.Threading_Status.Ok,
	);
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
	simulation_value: ^simulation.Simulation = allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer testing.expect_value(t, mem.free(simulation_value), mem.Allocator_Error.None);
	description: simulation.Simulation_Create_Description = small_description(&pool);
	description.allocation_sizes.workers = 2;
	testing.expect_value(
		t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok,
	);
	defer simulation.simulation_destroy(simulation_value);
	simulation_value.sleeper.schedule_offset = 9;
	empty_count, empty_status := simulation.island_sleeper_update_filtered_candidates(
		&simulation_value.sleeper,
	);
	testing.expect_value(t, empty_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, empty_count, 0);
	testing.expect_value(t, simulation_value.sleeper.schedule_offset, 9);

	sphere: simulation.Sphere = {radius=0.25};
	shape, shape_status := simulation.shape_registry_add(
		&simulation_value.shapes, simulation.SPHERE_TYPE_ID, &sphere,
	);
	testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	handles: [8]simulation.Body_Handle;
	for body_index in 0 ..< len(handles)
	{
		body_description: simulation.Body_Description = sleeping_body(
			shape, {f32(body_index) * 2, 0, 0},
		);
		handle, status := simulation.simulation_add_body(simulation_value, &body_description);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		handles[body_index] = handle;
	}
	active: ^simulation.Body_Set = &simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	Selection_Case :: struct
	{
		fraction:         f32,
		offset:           int,
		candidate_mask:   u8,
		expected_indices: [8]int,
		expected_count:   int,
		expected_offset:  int,
	}
	cases: [9]Selection_Case = {
		{fraction=0.5, offset=2, candidate_mask=0, expected_count=0, expected_offset=3},
		{
			fraction=0.5, offset=1, candidate_mask=0x28,
			expected_indices={3, 5, 0, 0, 0, 0, 0, 0}, expected_count=2, expected_offset=2,
		},
		{
			fraction=0.5, offset=0, candidate_mask=0xff,
			expected_indices={0, 2, 4, 6, 0, 0, 0, 0}, expected_count=4, expected_offset=1,
		},
		{
			fraction=0.5, offset=8, candidate_mask=0xff,
			expected_indices={0, 2, 4, 6, 0, 0, 0, 0}, expected_count=4, expected_offset=9,
		},
		{
			fraction=0.5, offset=9, candidate_mask=0xff,
			expected_indices={0, 2, 4, 6, 0, 0, 0, 0}, expected_count=4, expected_offset=1,
		},
		{
			fraction=0.5, offset=7, candidate_mask=0xff,
			expected_indices={7, 1, 3, 5, 0, 0, 0, 0}, expected_count=4, expected_offset=8,
		},
		{
			fraction=0.01, offset=3, candidate_mask=0xff,
			expected_indices={3, 0, 0, 0, 0, 0, 0, 0}, expected_count=1, expected_offset=4,
		},
		{
			fraction=1, offset=7, candidate_mask=0xff,
			expected_indices={7, 0, 1, 2, 3, 4, 5, 6}, expected_count=8, expected_offset=8,
		},
		{
			fraction=0.4, offset=7, candidate_mask=0xff,
			expected_indices={7, 1, 3, 0, 0, 0, 0, 0}, expected_count=3, expected_offset=8,
		},
	};
	for selection in cases
	{
		for body_index in 0 ..< len(handles)
		{
			active.activity.memory[body_index].sleep_candidate = .Not_Candidate;
			if selection.candidate_mask & (u8(1) << uint(body_index)) != 0
			{
				active.activity.memory[body_index].sleep_candidate = .Candidate;
			}
		}
		simulation_value.sleeper.tested_fraction_per_frame = selection.fraction;
		simulation_value.sleeper.schedule_offset = selection.offset;
		count, status := simulation.island_sleeper_update_filtered_candidates(&simulation_value.sleeper);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, count, selection.expected_count);
		testing.expect_value(t, simulation_value.sleeper.schedule_offset, selection.expected_offset);
		for candidate_index in 0 ..< selection.expected_count
		{
			testing.expect_value(
				t, simulation_value.sleeper.scaffold.stack.memory[candidate_index],
				handles[selection.expected_indices[candidate_index]],
			);
		}
	}

	// zero fraction keeps the outer unfiltered route, including its one sampled handle
	for body_index in 0 ..< len(handles)
	{
		active.activity.memory[body_index].sleep_candidate = .Not_Candidate;
	}
	simulation_value.sleeper.tested_fraction_per_frame = 0;
	simulation_value.sleeper.target_slept_fraction = 0;
	simulation_value.sleeper.target_traversed_fraction = 0;
	simulation_value.sleeper.schedule_offset = 2;
	testing.expect_value(
		t, simulation.island_sleeper_update(&simulation_value.sleeper, boundary), simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, simulation_value.sleeper.schedule_offset, 3);
	testing.expect_value(t, simulation_value.sleeper.scaffold.stack.memory[0], handles[2]);
	testing.expect_value(t, active.count, len(handles));
}

@(test)
connected_island_sleeps_and_restores_handles :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	connected_joint_island_sleeps_and_restores_handles(t, &pool);
	for workers in ([2]int{1, 8})
	{
		connected_region_island_sleeps_and_restores_handles(t, &pool, workers);
	}
}

connected_joint_island_sleeps_and_restores_handles :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool)
{
	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, 4, 65536), threading.Threading_Status.Ok);
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	inner_boundary := threading.thread_dispatcher_boundary(&dispatcher);
	dispatch_state := Island_Dispatch_State{inner=inner_boundary};
	boundary := &threading.Thread_Dispatcher_Boundary{
		dispatcher=&dispatch_state,
		dispatch=island_recording_dispatch,
		worker_pool=island_recording_worker_pool,
		worker_count=inner_boundary.worker_count,
	};
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer testing.expect_value(t, mem.free(simulation_value), mem.Allocator_Error.None);
	description := small_description(pool);
	description.allocation_sizes.workers = 4;
	testing.expect_value(t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok);
	defer simulation.simulation_destroy(simulation_value);
	testing.expect_value(
		t, simulation_value.sleeper.tested_fraction_per_frame, f32(0.01),
	);
	testing.expect_value(
		t, simulation_value.sleeper.target_slept_fraction, f32(0.005),
	);
	testing.expect_value(
		t, simulation_value.sleeper.target_traversed_fraction, f32(0.01),
	);
	simulation_value.sleeper.tested_fraction_per_frame = 0.4;
	simulation_value.sleeper.target_slept_fraction = 0.4;
	simulation_value.sleeper.target_traversed_fraction = 0.8;
	sphere := simulation.Sphere{radius=0.25};
	shape, shape_status := simulation.shape_registry_add(&simulation_value.shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	body_a_description := sleeping_body(shape, {-1, 0, 0});
	body_b_description := sleeping_body(shape, {1, 0, 0});
	body_b_description.local_inertia = {};
	body_a, status_a := simulation.simulation_add_body(simulation_value, &body_a_description);
	body_b, status_b := simulation.simulation_add_body(simulation_value, &body_b_description);
	testing.expect_value(t, status_a, simulation.Physics_Status.Ok);
	testing.expect_value(t, status_b, simulation.Physics_Status.Ok);
	handles := [4]simulation.Body_Handle{body_a, body_b, {}, {}};
	constraint_description := simulation.Ball_Socket{
		local_offset_a={1, 0, 0}, local_offset_b={-1, 0, 0},
		spring_settings={angular_frequency=10, twice_damping_ratio=2},
	};
	constraint, constraint_status := simulation.simulation_add_constraint(simulation_value, &handles, &constraint_description);
	testing.expect_value(t, constraint_status, simulation.Physics_Status.Ok);
	second_constraint, second_constraint_status := simulation.simulation_add_constraint(
		simulation_value, &handles, &constraint_description,
	);
	testing.expect_value(t, second_constraint_status, simulation.Physics_Status.Ok);
	constraint_total :: 40;
	constraints: [constraint_total]simulation.Constraint_Handle;
	constraints[0] = constraint;
	constraints[1] = second_constraint;
	for constraint_index in 2 ..< constraint_total
	{
		additional, additional_constraint_status := simulation.simulation_add_constraint(
			simulation_value, &handles, &constraint_description,
		);
		testing.expect_value(t, additional_constraint_status, simulation.Physics_Status.Ok);
		constraints[constraint_index] = additional;
	}
	secondary_a_description := sleeping_body(shape, {100, 0, 0});
	secondary_b_description := sleeping_body(shape, {102, 0, 0});
	secondary_a, secondary_a_status := simulation.simulation_add_body(
		simulation_value, &secondary_a_description,
	);
	secondary_b, secondary_b_status := simulation.simulation_add_body(
		simulation_value, &secondary_b_description,
	);
	testing.expect_value(t, secondary_a_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, secondary_b_status, simulation.Physics_Status.Ok);
	secondary_handles := [4]simulation.Body_Handle{
		secondary_a, secondary_b, {}, {},
	};
	secondary_constraint, secondary_constraint_status :=
		simulation.simulation_add_constraint(
		simulation_value, &secondary_handles, &constraint_description,
	);
	testing.expect_value(
		t, secondary_constraint_status, simulation.Physics_Status.Ok,
	);
	kinematic_description := sleeping_body(shape, {200, 0, 0});
	kinematic_description.local_inertia = {};
	kinematic, kinematic_status := simulation.simulation_add_body(
		simulation_value, &kinematic_description,
	);
	testing.expect_value(t, kinematic_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0, boundary), simulation.Physics_Status.Ok);
	active_after_prediction := [5]simulation.Body_Handle{
		body_a, body_b, secondary_a, secondary_b, kinematic,
	};
	for active_handle in active_after_prediction
	{
		location, resolve_status := simulation.bodies_resolve(
			&simulation_value.bodies, active_handle,
		);
		testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
		testing.expect_value(
			t, location.set_index,
			i32(simulation.BODIES_ACTIVE_SET_INDEX),
		);
		activity := simulation_value.bodies.sets.memory[
			location.set_index
		].activity.memory[location.index];
		testing.expect_value(
			t, activity.timesteps_under_threshold_count, u8(1),
		);
		testing.expect_value(
			t, activity.sleep_candidate,
			simulation.Sleep_Candidate_State.Candidate,
		);
	}
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0, boundary), simulation.Physics_Status.Ok);
	primary_after_target, primary_after_target_status :=
		simulation.bodies_resolve(&simulation_value.bodies, body_a);
	secondary_after_target, secondary_after_target_status :=
		simulation.bodies_resolve(&simulation_value.bodies, secondary_a);
	kinematic_after_target, kinematic_after_target_status :=
		simulation.bodies_resolve(&simulation_value.bodies, kinematic);
	testing.expect_value(
		t, primary_after_target_status, simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, secondary_after_target_status, simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, kinematic_after_target_status, simulation.Physics_Status.Ok,
	);
	testing.expect(t, primary_after_target.set_index > 0);
	testing.expect_value(
		t, secondary_after_target.set_index,
		i32(simulation.BODIES_ACTIVE_SET_INDEX),
	);
	testing.expect_value(
		t, kinematic_after_target.set_index,
		i32(simulation.BODIES_ACTIVE_SET_INDEX),
	);
	testing.expect_value(
		t, simulation_value.sleeper.scaffold.body_marks.memory[body_a.value],
		u8(1),
	);
	testing.expect_value(
		t, simulation_value.sleeper.scaffold.body_marks.memory[body_b.value],
		u8(1),
	);
	testing.expect_value(
		t, simulation_value.sleeper.scaffold.body_marks.memory[secondary_a.value],
		u8(1),
	);
	testing.expect_value(
		t, simulation_value.sleeper.scaffold.body_marks.memory[secondary_b.value],
		u8(1),
	);
	testing.expect_value(
		t, simulation_value.sleeper.scaffold.body_marks.memory[kinematic.value],
		u8(0),
	);
	simulation_value.sleeper.tested_fraction_per_frame = 1;
	simulation_value.sleeper.target_slept_fraction = 1;
	simulation_value.sleeper.target_traversed_fraction = 1;
	testing.expect_value(
		t, simulation.simulation_timestep(
		simulation_value, 1.0 / 60.0, boundary,
	), simulation.Physics_Status.Ok,
	);
	location_a, resolve_a := simulation.bodies_resolve(&simulation_value.bodies, body_a);
	location_b, resolve_b := simulation.bodies_resolve(&simulation_value.bodies, body_b);
	testing.expect_value(t, resolve_a, simulation.Physics_Status.Ok);
	testing.expect_value(t, resolve_b, simulation.Physics_Status.Ok);
	testing.expect(t, location_a.set_index > 0);
	testing.expect_value(t, location_b.set_index, location_a.set_index);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(0));
	testing.expect_value(
		t,
		simulation.solver_reference_state(&simulation_value.solver, constraint),
		simulation.Reference_State.Present
	);
	testing.expect_value(
		t,
		simulation.solver_reference_state(&simulation_value.solver, second_constraint),
		simulation.Reference_State.Present
	);
	testing.expect_value(t, simulation_value.sleeper.inactive_constraint_count, constraint_total + 1);
	for sleeping_constraint in constraints
	{
		location := simulation_value.solver.handle_to_constraint.memory[
			sleeping_constraint.value
		];
		testing.expect(t, location.set_index > 0);
		testing.expect(
			t, int(location.index_in_type_batch) <
			simulation_value.sleeper.inactive_constraint_count,
		);
		record := &simulation_value.sleeper.inactive_constraints.memory[
			location.index_in_type_batch
		];
		testing.expect_value(t, record.handle, sleeping_constraint);
	}
	sleeping_readback: simulation.Ball_Socket;
	testing.expect_value(
		t,
		simulation.simulation_get_constraint_description(
		simulation_value, constraint, &sleeping_readback,
	),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, sleeping_readback.local_offset_a,
		constraint_description.local_offset_a,
	);
	invalid_constraint_description := constraint_description;
	invalid_constraint_description.spring_settings.angular_frequency = 0;
	sleeping_set_index := location_a.set_index;
	testing.expect_value(
		t,
		simulation.simulation_apply_constraint_description(
		simulation_value, constraint, &invalid_constraint_description,
	),
		simulation.Physics_Status.Invalid_Argument,
	);
	location_a, resolve_a = simulation.bodies_resolve(&simulation_value.bodies, body_a);
	testing.expect_value(t, location_a.set_index, sleeping_set_index);
	testing.expect_value(
		t, simulation_value.sleeper.inactive_constraint_count,
		constraint_total + 1,
	);
	updated_constraint_description := constraint_description;
	updated_constraint_description.local_offset_a.x = 1.25;
	testing.expect_value(
		t,
		simulation.simulation_apply_constraint_description(
		simulation_value, constraint, &updated_constraint_description,
	),
		simulation.Physics_Status.Ok,
	);
	location_a, resolve_a = simulation.bodies_resolve(&simulation_value.bodies, body_a);
	testing.expect_value(t, resolve_a, simulation.Physics_Status.Ok);
	testing.expect_value(
		t, location_a.set_index, i32(simulation.BODIES_ACTIVE_SET_INDEX),
	);
	testing.expect_value(t, simulation_value.sleeper.inactive_constraint_count, 1);
	sleeping_readback = {};
	testing.expect_value(
		t,
		simulation.simulation_get_constraint_description(
		simulation_value, constraint, &sleeping_readback,
	),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, sleeping_readback.local_offset_a,
		updated_constraint_description.local_offset_a,
	);
	secondary_readback: simulation.Ball_Socket;
	testing.expect_value(
		t,
		simulation.simulation_get_constraint_description(
		simulation_value, secondary_constraint, &secondary_readback,
	),
		simulation.Physics_Status.Ok,
	);
	secondary_location :=
		simulation_value.solver.handle_to_constraint.memory[
		secondary_constraint.value
	];
	testing.expect_value(
		t,
		simulation_value.sleeper.inactive_constraints.memory[
		secondary_location.index_in_type_batch
	].handle,
		secondary_constraint,
	);
	testing.expect_value(
		t, simulation.simulation_timestep(
		simulation_value, 1.0 / 60.0, boundary,
	), simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, simulation.simulation_timestep(
		simulation_value, 1.0 / 60.0, boundary,
	), simulation.Physics_Status.Ok,
	);
	location_a, resolve_a = simulation.bodies_resolve(&simulation_value.bodies, body_a);
	testing.expect(t, location_a.set_index > 0);
	testing.expect_value(
		t, simulation_value.sleeper.inactive_constraint_count,
		constraint_total + 1,
	);
	primary_sleeping_set_index := location_a.set_index;
	secondary_a_location, secondary_a_resolve := simulation.bodies_resolve(
		&simulation_value.bodies, secondary_a,
	);
	secondary_b_location, secondary_b_resolve := simulation.bodies_resolve(
		&simulation_value.bodies, secondary_b,
	);
	testing.expect_value(t, secondary_a_resolve, simulation.Physics_Status.Ok);
	testing.expect_value(t, secondary_b_resolve, simulation.Physics_Status.Ok);
	testing.expect(t, secondary_a_location.set_index > 0);
	testing.expect_value(
		t, secondary_b_location.set_index, secondary_a_location.set_index,
	);
	testing.expect(
		t, secondary_a_location.set_index != primary_sleeping_set_index,
	);
	testing.expect_value(
		t,
		simulation.simulation_remove_constraint(
		simulation_value, secondary_constraint,
	),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t,
		simulation.solver_reference_state(
		&simulation_value.solver, secondary_constraint,
	),
		simulation.Reference_State.Missing,
	);
	location_a, resolve_a = simulation.bodies_resolve(
		&simulation_value.bodies, body_a,
	);
	secondary_a_location, secondary_a_resolve = simulation.bodies_resolve(
		&simulation_value.bodies, secondary_a,
	);
	secondary_b_location, secondary_b_resolve = simulation.bodies_resolve(
		&simulation_value.bodies, secondary_b,
	);
	testing.expect_value(t, resolve_a, simulation.Physics_Status.Ok);
	testing.expect_value(
		t, location_a.set_index, primary_sleeping_set_index,
	);
	testing.expect_value(t, secondary_a_resolve, simulation.Physics_Status.Ok);
	testing.expect_value(t, secondary_b_resolve, simulation.Physics_Status.Ok);
	testing.expect_value(
		t, secondary_a_location.set_index,
		i32(simulation.BODIES_ACTIVE_SET_INDEX),
	);
	testing.expect_value(
		t, secondary_b_location.set_index,
		i32(simulation.BODIES_ACTIVE_SET_INDEX),
	);
	testing.expect_value(
		t, simulation_value.sleeper.inactive_constraint_count,
		constraint_total,
	);
	for sleeping_constraint in constraints
	{
		location := simulation_value.solver.handle_to_constraint.memory[
			sleeping_constraint.value
		];
		testing.expect_value(
			t, location.set_index, primary_sleeping_set_index,
		);
		testing.expect(
			t, int(location.index_in_type_batch) <
			simulation_value.sleeper.inactive_constraint_count,
		);
		record := &simulation_value.sleeper.inactive_constraints.memory[
			location.index_in_type_batch
		];
		testing.expect_value(t, record.handle, sleeping_constraint);
	}
	testing.expect(t, dispatch_state.traversal_maximum > 1);
	testing.expect(t, dispatch_state.constraint_gather_maximum > 1);
	testing.expect(t, dispatch_state.body_gather_maximum > 1);
	intruder_description := sleeping_body(shape, {-1, 0, 0});
	intruder_description.activity.sleep_threshold = -1;
	intruder, intruder_status := simulation.simulation_add_body(simulation_value, &intruder_description);
	testing.expect_value(t, intruder_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0, boundary), simulation.Physics_Status.Ok);
	location_a, resolve_a = simulation.bodies_resolve(&simulation_value.bodies, body_a);
	location_b, resolve_b = simulation.bodies_resolve(&simulation_value.bodies, body_b);
	testing.expect_value(t, resolve_a, simulation.Physics_Status.Ok);
	testing.expect_value(t, resolve_b, simulation.Physics_Status.Ok);
	testing.expect_value(t, location_a.set_index, i32(simulation.BODIES_ACTIVE_SET_INDEX));
	testing.expect_value(t, location_b.set_index, i32(simulation.BODIES_ACTIVE_SET_INDEX));
	testing.expect(t, simulation_value.solver.active_set.constraint_count >= i32(constraint_total + 1));
	testing.expect(t, simulation_value.narrow_phase.pair_cache.mapping.count > 0);
	testing.expect(t, dispatch_state.awakener_phase_one_maximum > 1);
	testing.expect(t, dispatch_state.awakener_phase_two_maximum > 1);
	testing.expect_value(t, simulation.simulation_remove_body(simulation_value, intruder), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(constraint_total));
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 0);
	body_description, body_description_status := simulation.bodies_get_description(&simulation_value.bodies, body_a);
	testing.expect_value(t, body_description_status, simulation.Physics_Status.Ok);
	body_description.velocity = {};
	testing.expect_value(
		t, simulation.simulation_apply_body_description(simulation_value, body_a, &body_description), simulation.Physics_Status.Ok,
	);
	body_b_reset, body_b_reset_status := simulation.bodies_get_description(&simulation_value.bodies, body_b);
	testing.expect_value(t, body_b_reset_status, simulation.Physics_Status.Ok);
	body_b_reset.velocity = {};
	testing.expect_value(
		t, simulation.simulation_apply_body_description(simulation_value, body_b, &body_b_reset), simulation.Physics_Status.Ok,
	);
	location_a, resolve_a = simulation.bodies_resolve(&simulation_value.bodies, body_a);
	location_b, resolve_b = simulation.bodies_resolve(&simulation_value.bodies, body_b);
	testing.expect_value(t, resolve_a, simulation.Physics_Status.Ok);
	testing.expect_value(t, resolve_b, simulation.Physics_Status.Ok);
	testing.expect_value(t, location_a.set_index, i32(simulation.BODIES_ACTIVE_SET_INDEX));
	testing.expect_value(t, location_b.set_index, i32(simulation.BODIES_ACTIVE_SET_INDEX));
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(constraint_total));
	constraint_location, constraint_resolve := simulation.solver_resolve(&simulation_value.solver, constraint);
	testing.expect_value(t, constraint_resolve, simulation.Physics_Status.Ok);
	testing.expect_value(t, constraint_location.set_index, i32(0));
	readback: simulation.Ball_Socket;
	testing.expect_value(
		t, simulation.solver_get_description(&simulation_value.solver, constraint, &readback), simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, readback.local_offset_a, updated_constraint_description.local_offset_a);
	testing.expect_value(t, readback.local_offset_b, constraint_description.local_offset_b);
	testing.expect_value(t, simulation_value.sleeper.inactive_constraint_count, 0);
	for cycle in 0 ..< 12
	{
		_ = cycle;
		testing.expect_value(
			t,
			simulation.simulation_timestep(simulation_value, 1.0 / 60.0, boundary),
			simulation.Physics_Status.Ok
		);
		testing.expect_value(
			t,
			simulation.simulation_timestep(simulation_value, 1.0 / 60.0, boundary),
			simulation.Physics_Status.Ok
		);
		location_a, resolve_a = simulation.bodies_resolve(&simulation_value.bodies, body_a);
		testing.expect_value(t, resolve_a, simulation.Physics_Status.Ok);
		testing.expect(t, location_a.set_index > 0);
		body_description, body_description_status = simulation.bodies_get_description(&simulation_value.bodies, body_a);
		testing.expect_value(t, body_description_status, simulation.Physics_Status.Ok);
		testing.expect_value(
			t, simulation.simulation_apply_body_description(
			simulation_value,
			body_a,
			&body_description
		), simulation.Physics_Status.Ok,
		);
		testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(constraint_total));
	}
}

Island_Region_Contact :: struct
{
	cache: simulation.Constraint_Cache,
	view:  simulation.Contact_Constraint_Data_View,
}

island_capture_region_contact :: proc "contextless" (user: rawptr, view: ^simulation.Contact_Constraint_Data_View)
{
	(^simulation.Contact_Constraint_Data_View)(user)^ = view^;
}

island_region_contacts :: proc (
	t: ^testing.T, native: ^simulation.Simulation, pair: simulation.Collidable_Pair, primary: simulation.Constraint_Cache,
) -> [2]Island_Region_Contact
{
	contacts: [2]Island_Region_Contact;
	for &contact, ordinal in contacts
	{
		stored, found := simulation.pair_cache_constraint_at(&native.narrow_phase.pair_cache, pair, primary, ordinal);
		if !testing.expect_value(t, found, simulation.Reference_State.Present)
		{
			return contacts;
		}
		contact.cache = stored;
		testing.expect_value(t, simulation.narrow_phase_try_extract_solver_contact_data(
			&native.narrow_phase, stored.constraint_handle, island_capture_region_contact, &contact.view), simulation.Physics_Status.Ok);
		testing.expect_value(t, contact.view.contact_count, i32(4));
	}
	return contacts;
}

connected_region_island_sleeps_and_restores_handles :: proc (t: ^testing.T, pool: ^memory.Buffer_Pool, workers: int)
{
	dispatcher: threading.Thread_Dispatcher;
	if !testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, workers, 65536), threading.Threading_Status.Ok)
	{
		return;
	}
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	boundary := threading.thread_dispatcher_boundary(&dispatcher);
	native := allocate_simulation(t);
	if native == nil
	{
		return;
	}
	defer mem.free(native);
	description := small_description(pool);
	description.allocation_sizes.workers = i32(workers);
	if !testing.expect_value(t, simulation.simulation_create(native, &description).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(native);
	block := simulation.Box{1, 0.5, 1};
	block_shape, block_status := simulation.shape_registry_add(&native.shapes, simulation.BOX_TYPE_ID, &block);
	if !testing.expect_value(t, block_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	children: [2]simulation.Compound_Child;
	for &child, index in children
	{
		child = {local_position={-1.5 + 3 * f32(index), 0, 0}, local_orientation=math.quaternion_identity(), shape_index=block_shape};
	}
	compound: simulation.Compound;
	if !testing.expect_value(t, simulation.compound_create(&compound, raw_data(children[:]), len(children), pool), simulation.Physics_Status.Ok)
	{
		return;
	}
	floor_shape, floor_status := simulation.shape_registry_add(&native.shapes, simulation.COMPOUND_TYPE_ID, &compound);
	if !testing.expect_value(t, floor_status, simulation.Physics_Status.Ok)
	{
		_ = simulation.compound_dispose(&compound, pool);
		return;
	}
	floor := simulation.Static_Description{shape=floor_shape, pose={orientation=math.quaternion_identity()}};
	_, static_status := simulation.simulation_add_static(native, &floor);
	plank := simulation.Box{2.6, 0.5, 0.9};
	plank_shape, plank_status := simulation.shape_registry_add(&native.shapes, simulation.BOX_TYPE_ID, &plank);
	plank_body := sleeping_body(plank_shape, {0, 0.97, 0});
	body, body_status := simulation.simulation_add_body(native, &plank_body);
	if !testing.expect_value(t, static_status, simulation.Physics_Status.Ok) ||
		!testing.expect_value(t, plank_status, simulation.Physics_Status.Ok) ||
		!testing.expect_value(t, body_status, simulation.Physics_Status.Ok) ||
		!testing.expect_value(t, simulation.simulation_timestep(native, 1.0 / 60.0, boundary), simulation.Physics_Status.Ok)
	{
		return;
	}
	cache := &native.narrow_phase.pair_cache;
	if !testing.expect_value(t, cache.mapping.count, 1)
	{
		return;
	}
	pair := cache.mapping.keys.memory[0];
	if !testing.expect_value(t, simulation.pair_cache_constraint_count(cache, pair), 2)
	{
		return;
	}
	expected := island_region_contacts(t, native, pair, cache.mapping.values.memory[0]);
	testing.expect(t, expected[0].cache.constraint_handle != expected[1].cache.constraint_handle);
	sleeper := &native.sleeper;
	location, location_status := simulation.bodies_resolve(&native.bodies, body);
	if !testing.expect_value(t, location_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	native.bodies.sets.memory[location.set_index].activity.memory[location.index].sleep_candidate = .Candidate;
	testing.expect_value(t, simulation.island_scaffold_clear(&sleeper.scaffold), simulation.Physics_Status.Ok);
	bodies, constraints, can_sleep, build_status := simulation.island_sleeper_build_island(sleeper, &sleeper.scaffold, body);
	if !testing.expect_value(t, build_status, simulation.Physics_Status.Ok) ||
		!testing.expect_value(t, can_sleep, simulation.Reference_State.Present) ||
		!testing.expect_value(t, bodies, 1) || !testing.expect_value(t, constraints, 2) ||
		!testing.expect_value(t, simulation.island_sleeper_sleep_island(sleeper, &sleeper.scaffold, bodies, constraints, boundary), simulation.Physics_Status.Ok) ||
		!testing.expect_value(t, cache.inactive_count, 1)
	{
		return;
	}
	testing.expect_value(t, cache.mapping.count, 0);
	entry := cache.inactive_entries.memory[0];
	testing.expect_value(t, entry.pair, pair);
	testing.expect_value(t, island_region_contacts(t, native, pair, entry.cache), expected);
	for contact in expected
	{
		link := cache.constraint_handle_to_pair.memory[contact.cache.constraint_handle.value];
		testing.expect_value(t, link.inactive_set_index, entry.set_index);
		testing.expect_value(t, link.inactive_pair_index, i32(0));
	}
	if !testing.expect_value(t, simulation.island_awakener_awaken_set(&native.awakener, int(entry.set_index), boundary), simulation.Physics_Status.Ok) ||
		!testing.expect_value(t, cache.mapping.count, 1)
	{
		return;
	}
	testing.expect_value(t, cache.inactive_count, 0);
	testing.expect_value(t, cache.mapping.keys.memory[0], pair);
	testing.expect_value(t, island_region_contacts(t, native, pair, cache.mapping.values.memory[0]), expected);
}

@(test)
static_changes_awaken_overlapping_sleeping_body :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer testing.expect_value(t, mem.free(simulation_value), mem.Allocator_Error.None);
	description := small_description(&pool);
	testing.expect_value(t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok);
	defer simulation.simulation_destroy(simulation_value);
	sphere := simulation.Sphere{radius=0.5};
	shape, shape_status := simulation.shape_registry_add(&simulation_value.shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	body_description := sleeping_body(shape, {});
	body, body_status := simulation.simulation_add_body(simulation_value, &body_description);
	testing.expect_value(t, body_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0), simulation.Physics_Status.Ok);
	location, resolve_status := simulation.bodies_resolve(&simulation_value.bodies, body);
	testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
	testing.expect(t, location.set_index > 0);
	kinematic_description := sleeping_body(shape, {1.25, 0, 0});
	kinematic, kinematic_status := simulation.simulation_add_body(simulation_value, &kinematic_description);
	testing.expect_value(t, kinematic_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0), simulation.Physics_Status.Ok);
	kinematic_location, kinematic_resolve_status := simulation.bodies_resolve(&simulation_value.bodies, kinematic);
	testing.expect_value(t, kinematic_resolve_status, simulation.Physics_Status.Ok);
	testing.expect(t, kinematic_location.set_index > 0);
	kinematic_set := &simulation_value.bodies.sets.memory[kinematic_location.set_index];
	kinematic_set.dynamics_state.memory[kinematic_location.index].inertia.local = {};
	kinematic_set.dynamics_state.memory[kinematic_location.index].inertia.world = {};
	testing.expect_value(
		t, simulation.broad_phase_refresh_body_membership(&simulation_value.broad_phase, kinematic), simulation.Physics_Status.Ok,
	);
	static_description := simulation.Static_Description{
		pose={orientation=math.quaternion_identity(), position={0.625, 0, 0}},
		shape=shape,
	};
	static_handle, static_status := simulation.simulation_add_static(simulation_value, &static_description);
	testing.expect_value(t, static_status, simulation.Physics_Status.Ok);
	location, resolve_status = simulation.bodies_resolve(&simulation_value.bodies, body);
	testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, location.set_index, i32(simulation.BODIES_ACTIVE_SET_INDEX));
	kinematic_location, kinematic_resolve_status = simulation.bodies_resolve(&simulation_value.bodies, kinematic);
	testing.expect_value(t, kinematic_resolve_status, simulation.Physics_Status.Ok);
	testing.expect(t, kinematic_location.set_index > 0);
	static_description.pose.position.x = 0.75;
	testing.expect_value(
		t,
		simulation.simulation_apply_static_description(simulation_value, static_handle, &static_description),
		simulation.Physics_Status.Ok,
	);
	kinematic_location, kinematic_resolve_status = simulation.bodies_resolve(&simulation_value.bodies, kinematic);
	testing.expect_value(t, kinematic_resolve_status, simulation.Physics_Status.Ok);
	testing.expect(t, kinematic_location.set_index > 0);
	testing.expect_value(t, simulation.simulation_remove_static(simulation_value, static_handle), simulation.Physics_Status.Ok);
	kinematic_location, kinematic_resolve_status = simulation.bodies_resolve(&simulation_value.bodies, kinematic);
	testing.expect_value(t, kinematic_resolve_status, simulation.Physics_Status.Ok);
	testing.expect(t, kinematic_location.set_index > 0);
}

@(test)
static_changes_can_skip_awakening_overlapping_sleeping_body :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer testing.expect_value(t, mem.free(simulation_value), mem.Allocator_Error.None);
	description := small_description(&pool);
	if !testing.expect_value(
		t, simulation.simulation_create(simulation_value, &description).status,
		simulation.Physics_Status.Ok,
	)
	{
		return;
	}
	defer simulation.simulation_destroy(simulation_value);

	sphere := simulation.Sphere{radius=0.5};
	sphere_shape, sphere_status := simulation.shape_registry_add(
		&simulation_value.shapes, simulation.SPHERE_TYPE_ID, &sphere,
	);
	if !testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	box := simulation.Box{1, 1, 1};
	box_shape, box_status := simulation.shape_registry_add(
		&simulation_value.shapes, simulation.BOX_TYPE_ID, &box,
	);
	if !testing.expect_value(t, box_status, simulation.Physics_Status.Ok)
	{
		return;
	}

	body_description := sleeping_body(sphere_shape, {});
	body, body_status := simulation.simulation_add_body(simulation_value, &body_description);
	if !testing.expect_value(t, body_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	for _ in 0 ..< 2
	{
		if !testing.expect_value(
			t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0),
			simulation.Physics_Status.Ok,
		)
		{
			return;
		}
	}
	location, resolve_status := simulation.bodies_resolve(&simulation_value.bodies, body);
	if !testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	if !testing.expect(t, location.set_index > simulation.BODIES_ACTIVE_SET_INDEX)
	{
		return;
	}
	sleeping_set_index := location.set_index;

	static_description := simulation.Static_Description{
		pose={orientation=math.quaternion_identity()},
		shape=sphere_shape,
	};
	static_handle, static_status :=
		simulation.simulation_add_static_without_awakening_bodies(
		simulation_value, &static_description,
	);
	if !testing.expect_value(t, static_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	location, resolve_status = simulation.bodies_resolve(&simulation_value.bodies, body);
	testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, location.set_index, sleeping_set_index);

	static_description.pose.position = {0.25, 0, 0};
	if !testing.expect_value(
		t,
		simulation.simulation_apply_static_description_without_awakening_bodies(
		simulation_value, static_handle, &static_description,
	),
		simulation.Physics_Status.Ok,
	)
	{
		return;
	}
	location, resolve_status = simulation.bodies_resolve(&simulation_value.bodies, body);
	testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, location.set_index, sleeping_set_index);

	if !testing.expect_value(
		t,
		simulation.simulation_set_static_shape_without_awakening_bodies(
		simulation_value, static_handle, box_shape,
	),
		simulation.Physics_Status.Ok,
	)
	{
		return;
	}
	location, resolve_status = simulation.bodies_resolve(&simulation_value.bodies, body);
	testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, location.set_index, sleeping_set_index);

	if !testing.expect_value(
		t,
		simulation.simulation_remove_static_without_awakening_bodies(
		simulation_value, static_handle,
	),
		simulation.Physics_Status.Ok,
	)
	{
		return;
	}
	location, resolve_status = simulation.bodies_resolve(&simulation_value.bodies, body);
	testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, location.set_index, sleeping_set_index);
}
