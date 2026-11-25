package narrowphase_integration_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"
import "base:runtime"
import "core:testing"
import "core:mem"
import "core:sync"
import "core:thread"
import sim "entasis:internal/simulation"

Phase3_Direct_Error_State :: struct
{
	simulation:       ^sim.Simulation,
	dispatcher:       ^threading.Thread_Dispatcher_Boundary,
	entered:          sync.Futex,
	release:          sync.Futex,
	allow_calls:      [2]i32,
	published_observed: sim.Reference_State,
	failure_enabled:  sim.Reference_State,
	status:           sim.Physics_Status,
}

Phase3_Test_Dispatch_State :: struct
{
	pools: [2]^memory.Buffer_Pool,
}

Phase3_Test_Worker_Entry :: struct
{
	worker:       threading.Dispatcher_Worker_Proc,
	dispatcher:   ^threading.Thread_Dispatcher_Boundary,
	worker_index: int,
}

Phase3_World_Outcome :: struct
{
	status:           sim.Physics_Status,
	route:            sim.Narrow_Phase_Collision_Route,
	pair_count:       int,
	constraint_count: i32,
	handle_state:     sim.Reference_State,
}

phase3_wait_for_futex :: proc "contextless" (value: ^sync.Futex, expected: sync.Futex)
{
	for
	{
		observed := sync.atomic_load_explicit(value, .Acquire);
		if observed == expected
		{
			return;
		}
		sync.futex_wait(value, u32(observed));
	}
}

phase3_direct_error_allow :: proc "contextless" (
	user_context: rawptr, worker_index: int,
	a, b: sim.Collidable_Reference, speculative_margin: ^f32,
) -> sim.Collision_Testing_State
{
	_, _ = a, b;
	state := (^Phase3_Direct_Error_State)(user_context);
	if state.failure_enabled != .Present
	{
		return .Allow;
	}
	call_index := sync.atomic_add_explicit(
		&state.allow_calls[worker_index], i32(1), .Acq_Rel,
	);
	if call_index != 1
	{
		return .Allow;
	}
	if state.simulation.narrow_phase.batchers[worker_index].pair_count == 1
	{
		state.published_observed = .Present;
	}
	sync.atomic_store_explicit(&state.entered, sync.Futex(1), .Release);
	sync.futex_broadcast(&state.entered);
	phase3_wait_for_futex(&state.release, sync.Futex(1));
	speculative_margin^ = -1;
	return .Allow;
}

phase3_test_worker_entry :: proc(host_thread: ^thread.Thread)
{
	context = runtime.default_context();
	entry := (^Phase3_Test_Worker_Entry)(host_thread.data);
	entry.worker(entry.worker_index, entry.dispatcher);
}

phase3_test_dispatch :: proc "contextless" (
	dispatcher: ^threading.Thread_Dispatcher_Boundary,
	worker: threading.Dispatcher_Worker_Proc,
	maximum_worker_count: int, unmanaged_context: rawptr,
) -> threading.Threading_Status
{
	context = runtime.default_context();
	if dispatcher == nil || worker == nil || maximum_worker_count <= 0 ||
		maximum_worker_count > 2
	{
		return .Invalid_Argument;
	}
	dispatcher.unmanaged_context = unmanaged_context;
	if maximum_worker_count == 1
	{
		worker(0, dispatcher);
		return .Ok;
	}
	entry := Phase3_Test_Worker_Entry{
		worker=worker, dispatcher=dispatcher, worker_index=1,
	};
	worker_thread := thread.create(phase3_test_worker_entry);
	if worker_thread == nil
	{
		return .Capacity_Missing;
	}
	worker_thread.data = &entry;
	thread.start(worker_thread);
	worker(0, dispatcher);
	thread.join(worker_thread);
	thread.destroy(worker_thread);
	return .Ok;
}

phase3_execute_controlled :: proc(host_thread: ^thread.Thread)
{
	context = runtime.default_context();
	state := (^Phase3_Direct_Error_State)(host_thread.data);
	state.status = sim.simulation_timestep(
		state.simulation, 1.0 / 60.0, state.dispatcher,
	);
}

@(private)
test_phase3_direct_simulation: sim.Simulation;

test_phase3_world_pools:       [2]memory.Buffer_Pool;

test_phase3_world_simulations: [2]sim.Simulation;

verify_phase3_direct_route_completion :: proc(t: ^testing.T)
{
	direct_pool: memory.Buffer_Pool;
	test_pool_prepare(t, &direct_pool);
	defer memory.buffer_pool_dispose(&direct_pool);
	test_phase3_direct_simulation = {};
	direct_simulation := &test_phase3_direct_simulation;
	direct_description := test_simulation_description(
		&direct_pool, sim.narrow_phase_default_callbacks(),
	);
	direct_description.use_default_narrow = .Present;
	testing.expect_value(
		t, sim.simulation_create(direct_simulation, &direct_description).status,
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, sim.narrow_phase_bind_default_stored_completion(
		&direct_simulation.narrow_phase,
		{
			friction_coefficient=1,
			spring_settings=sim.spring_settings_create(30, 1),
			maximum_recovery_velocity=2,
		},
	),
		sim.Physics_Status.Ok,
	);
	direct_box := sim.Box{0.5, 0.5, 0.5};
	direct_box_shape, direct_box_status := sim.shape_registry_add(
		&direct_simulation.shapes, sim.BOX_TYPE_ID, &direct_box,
	);
	testing.expect_value(t, direct_box_status, sim.Physics_Status.Ok);
	direct_body_description := test_body_description(direct_box_shape, {0, 0.9, 0});
	direct_body_description.activity.sleep_threshold = -1;
	direct_body, direct_body_status := sim.simulation_add_body(
		direct_simulation, &direct_body_description,
	);
	testing.expect_value(t, direct_body_status, sim.Physics_Status.Ok);
	direct_static, direct_static_status := sim.simulation_add_static(
		direct_simulation,
		&sim.Static_Description{
			pose={orientation=math.quaternion_identity()}, shape=direct_box_shape,
		},
	);
	testing.expect_value(t, direct_static_status, sim.Physics_Status.Ok);
	direct_simulation.narrow_phase.results.memory[0].state = .Skipped;
	testing.expect_value(
		t, sim.simulation_timestep(direct_simulation, 1.0 / 60.0),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		&direct_simulation.narrow_phase, 1,
	),
		sim.Narrow_Phase_Collision_Route.Box_Direct,
	);
	testing.expect_value(
		t, direct_simulation.narrow_phase.results.memory[0].state,
		sim.Narrow_Phase_Result_State.Skipped,
	);
	testing.expect_value(t, direct_simulation.narrow_phase.pair_cache.mapping.count, 1);
	testing.expect_value(t, direct_simulation.solver.active_set.constraint_count, i32(1));
	// prepare traversal again after registration changes eligibility for the homogeneous route
	transition_sphere: sim.Sphere = {radius=0.125};
	transition_shape, transition_status := sim.shape_registry_add(
		&direct_simulation.shapes, sim.SPHERE_TYPE_ID, &transition_sphere,
	);
	testing.expect_value(t, transition_status, sim.Physics_Status.Ok);
	transition_routes: [2]sim.Narrow_Phase_Collision_Route = {.Box_Sphere_Direct, .Box_Direct};
	for expected_route, transition_index in transition_routes
	{
		if transition_index == 1
		{
			testing.expect_value(t, sim.shape_registry_remove(&direct_simulation.shapes, transition_shape), sim.Physics_Status.Ok);
		}
		actual_route: sim.Narrow_Phase_Collision_Route = sim.narrow_phase_collision_route_state(&direct_simulation.narrow_phase, 1);
		if actual_route == .Predecessor
		{
			actual_route = sim.narrow_phase_box_sphere_route_state(&direct_simulation.narrow_phase, 1);
		}
		testing.expect_value(t, actual_route, expected_route);
		testing.expect_value(t, sim.simulation_apply_body_description(direct_simulation, direct_body, &direct_body_description), sim.Physics_Status.Ok);
		testing.expect_value(t, sim.simulation_timestep(direct_simulation, 1.0 / 60.0), sim.Physics_Status.Ok);
		testing.expect_value(t, direct_simulation.narrow_phase.pair_cache.mapping.count, 1);
		testing.expect_value(t, direct_simulation.solver.active_set.constraint_count, i32(1));
	}
	direct_capsule := sim.Capsule{radius=0.25, half_length=0.25};
	direct_capsule_shape, direct_capsule_status := sim.shape_registry_add(
		&direct_simulation.shapes, sim.CAPSULE_TYPE_ID, &direct_capsule,
	);
	testing.expect_value(t, direct_capsule_status, sim.Physics_Status.Ok);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		&direct_simulation.narrow_phase, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	testing.expect_value(
		t, sim.simulation_apply_body_description(
		direct_simulation, direct_body, &direct_body_description,
	),
		sim.Physics_Status.Ok,
	);
	direct_simulation.narrow_phase.results.memory[0].state = .Rejected;
	testing.expect_value(
		t, sim.simulation_timestep(direct_simulation, 1.0 / 60.0),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, direct_simulation.narrow_phase.results.memory[0].state,
		sim.Narrow_Phase_Result_State.Skipped,
	);
	testing.expect_value(
		t, sim.shape_registry_remove(
		&direct_simulation.shapes, direct_capsule_shape,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		&direct_simulation.narrow_phase, 1,
	),
		sim.Narrow_Phase_Collision_Route.Box_Direct,
	);
	testing.expect_value(
		t, sim.simulation_apply_body_description(
		direct_simulation, direct_body, &direct_body_description,
	),
		sim.Physics_Status.Ok,
	);
	direct_simulation.narrow_phase.results.memory[0].state = .Rejected;
	testing.expect_value(
		t, sim.simulation_timestep(direct_simulation, 1.0 / 60.0),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, direct_simulation.narrow_phase.results.memory[0].state,
		sim.Narrow_Phase_Result_State.Rejected,
	);
	testing.expect_value(t, direct_simulation.narrow_phase.pair_cache.mapping.count, 1);
	testing.expect_value(t, direct_simulation.solver.active_set.constraint_count, i32(1));
	direct_narrow := &direct_simulation.narrow_phase;
	direct_records_storage := ([^]sim.Narrow_Phase_Convex_Direct_Record)(
		rawptr(direct_narrow.batchers[0].pairs.memory),
	);
	direct_static_reference, direct_static_reference_status :=
		sim.collidable_reference_static(direct_static);
	testing.expect_value(
		t, direct_static_reference_status, sim.Physics_Status.Ok,
	);
	leaf_pose_a := sim.rigid_pose_identity();
	leaf_pose_b := sim.rigid_pose_identity();
	leaf_pose_b.position = {0, 0.9, 0};
	leaf_manifold, leaf_manifold_status := sim.box_pair_test_source(
		direct_box, direct_box, leaf_pose_a, leaf_pose_b, 0.25,
	);
	testing.expect_value(t, leaf_manifold_status, sim.Physics_Status.Ok);
	testing.expect(t, leaf_manifold.count > 0);
	leaf_counts := [4]int{8, 9, 32, 33};
	for leaf_count in leaf_counts
	{
		testing.expect_value(
			t, sim.narrow_phase_reset_transaction_streams(direct_narrow, 1),
			sim.Physics_Status.Ok,
		);
		for leaf_index in 0 ..< leaf_count
		{
			dynamic_reference, dynamic_reference_status :=
				sim.collidable_reference_create(.Dynamic, 100 + leaf_index);
			testing.expect_value(
				t, dynamic_reference_status, sim.Physics_Status.Ok,
			);
			direct_narrow.candidates.memory[leaf_index] = {
				dynamic_reference, direct_static_reference,
			};
			direct_narrow.continuations.memory[leaf_index] = {};
			direct_narrow.results.memory[leaf_index] = {
				manifold={kind=.Nonconvex, nonconvex={count=4}},
				material={friction_coefficient=123},
				state=.Accepted,
			};
			direct_records_storage[leaf_index] = {
				pair_id=i32(leaf_index),
				speculative_margin=0.25,
				shape_data_a=&direct_box,
				shape_data_b=&direct_box,
				pose_a=leaf_pose_a,
				pose_b=leaf_pose_b,
			};
		}
		direct_narrow.batchers[0].pair_count = leaf_count;
		direct_narrow.transaction_streams[0].traversal_candidate_count = i32(leaf_count);
		testing.expect_value(
			t, sim.narrow_phase_flush_worker_chunk_convex_direct(
			direct_narrow, 0, leaf_count, 0, leaf_count, false,
		),
			sim.Physics_Status.Ok,
		);
		testing.expect_value(t, direct_narrow.batchers[0].pair_count, 0);
		testing.expect_value(
			t, direct_narrow.transaction_streams[0].total_count, i32(leaf_count),
		);
		deferred_records := ([^]sim.Narrow_Phase_Convex_Deferred_Record)(
			rawptr(direct_narrow.results.memory),
		);
		for deferred_index in 0 ..< leaf_count
		{
			expected_record := sim.Narrow_Phase_Convex_Deferred_Record{
				pair=sim.collidable_pair_create(
					direct_narrow.candidates.memory[deferred_index].a,
					direct_narrow.candidates.memory[deferred_index].b,
				),
				mapping_index=-1,
				manifold={kind=.Convex, convex=leaf_manifold},
			};
			actual_bytes := transmute([size_of(sim.Narrow_Phase_Convex_Deferred_Record)]u8)deferred_records[deferred_index];
			expected_bytes := transmute([size_of(sim.Narrow_Phase_Convex_Deferred_Record)]u8)expected_record;
			testing.expect_value(t, actual_bytes, expected_bytes);
		}
	}
	compaction_expected_counts := [3]int{0, 4, 8};
	leaf_pose_separated := leaf_pose_b;
	leaf_pose_separated.position.y = 4;
	for compaction_case in 0 ..< len(compaction_expected_counts)
	{
		testing.expect_value(
			t, sim.narrow_phase_reset_transaction_streams(direct_narrow, 1),
			sim.Physics_Status.Ok,
		);
		for leaf_index in 0 ..< 8
		{
			dynamic_reference, dynamic_reference_status :=
				sim.collidable_reference_create(.Dynamic, 300 + leaf_index);
			testing.expect_value(
				t, dynamic_reference_status, sim.Physics_Status.Ok,
			);
			direct_narrow.candidates.memory[leaf_index] = {
				dynamic_reference, direct_static_reference,
			};
			direct_narrow.continuations.memory[leaf_index] = {};
			direct_narrow.results.memory[leaf_index] = {
				manifold={kind=.Nonconvex, nonconvex={count=4}},
				material={friction_coefficient=123},
				state=.Accepted,
			};
			deferred_lane := compaction_case == 2 ||
				(compaction_case == 1 && leaf_index % 2 == 0);
			pose_b := leaf_pose_separated;
			if deferred_lane
			{
				pose_b = leaf_pose_b;
			}
			direct_records_storage[leaf_index] = {
				pair_id=i32(leaf_index),
				speculative_margin=0.25,
				shape_data_a=&direct_box,
				shape_data_b=&direct_box,
				pose_a=leaf_pose_a,
				pose_b=pose_b,
			};
		}
		direct_narrow.batchers[0].pair_count = 8;
		direct_narrow.transaction_streams[0].traversal_candidate_count = 8;
		testing.expect_value(
			t, sim.narrow_phase_flush_worker_chunk_convex_direct(
			direct_narrow, 0, 8, 0, 8, false,
		),
			sim.Physics_Status.Ok,
		);
		expected_count := compaction_expected_counts[compaction_case];
		testing.expect_value(t, direct_narrow.batchers[0].pair_count, 0);
		testing.expect_value(
			t, direct_narrow.transaction_streams[0].total_count,
			i32(expected_count),
		);
		deferred_records := ([^]sim.Narrow_Phase_Convex_Deferred_Record)(
			rawptr(direct_narrow.results.memory),
		);
		for deferred_index in 0 ..< expected_count
		{
			candidate_index := deferred_index;
			if compaction_case == 1
			{
				candidate_index *= 2;
			}
			expected_record := sim.Narrow_Phase_Convex_Deferred_Record{
				pair=sim.collidable_pair_create(
					direct_narrow.candidates.memory[candidate_index].a,
					direct_narrow.candidates.memory[candidate_index].b,
				),
				mapping_index=-1,
				manifold={kind=.Convex, convex=leaf_manifold},
			};
			actual_bytes := transmute([size_of(sim.Narrow_Phase_Convex_Deferred_Record)]u8)deferred_records[deferred_index];
			expected_bytes := transmute([size_of(sim.Narrow_Phase_Convex_Deferred_Record)]u8)expected_record;
			testing.expect_value(t, actual_bytes, expected_bytes);
		}
	}
	invalid_effect_mapping_count := direct_narrow.pair_cache.mapping.count;
	invalid_effect_constraint_count := direct_simulation.solver.active_set.constraint_count;
	invalid_statuses := [5]sim.Physics_Status{
		.Invalid_Argument, .Invalid_Argument, .Invalid_Description,
		.Invalid_Description, .Invalid_Description,
	};
	for invalid_case in 0 ..< len(invalid_statuses)
	{
		testing.expect_value(
			t, sim.narrow_phase_reset_transaction_streams(direct_narrow, 1),
			sim.Physics_Status.Ok,
		);
		dynamic_reference, dynamic_reference_status :=
			sim.collidable_reference_create(.Dynamic, 200 + invalid_case);
		testing.expect_value(t, dynamic_reference_status, sim.Physics_Status.Ok);
		direct_narrow.candidates.memory[0] = {
			dynamic_reference, direct_static_reference,
		};
		direct_records_storage[0] = {
			pair_id=0,
			speculative_margin=0.25,
			shape_data_a=&direct_box,
			shape_data_b=&direct_box,
			pose_a=leaf_pose_a,
			pose_b=leaf_pose_b,
		};
		candidate_count := 1;
		candidate_start := 0;
		direct_count := 1;
		switch invalid_case
		{
			case 0:
				direct_count = 2;
			case 1:
				candidate_start = int(direct_narrow.candidates.length);
			case 2:
				direct_records_storage[0].pair_id = 1;
			case 3:
				direct_records_storage[0].shape_data_a = nil;
			case 4:
				direct_records_storage[0].speculative_margin = -1;
		}
		direct_narrow.batchers[0].pair_count = direct_count;
		direct_narrow.transaction_streams[0].traversal_candidate_count = i32(candidate_count);
		testing.expect_value(
			t, sim.narrow_phase_flush_worker_chunk_convex_direct(
			direct_narrow, 0, candidate_count, candidate_start, direct_count, false,
		),
			invalid_statuses[invalid_case],
		);
		testing.expect_value(t, direct_narrow.batchers[0].pair_count, 0);
		testing.expect_value(
			t, direct_narrow.transaction_streams[0].total_count, i32(0),
		);
		testing.expect_value(
			t, direct_narrow.pair_cache.mapping.count, invalid_effect_mapping_count,
		);
		testing.expect_value(
			t, direct_simulation.solver.active_set.constraint_count,
			invalid_effect_constraint_count,
		);
	}
	reserve_body_description := test_body_description(
		direct_box_shape, {8, 8, 8},
	);
	reserve_body_description.activity.sleep_threshold = -1;
	reserve_body, reserve_body_status := sim.simulation_add_body(
		direct_simulation, &reserve_body_description,
	);
	testing.expect_value(t, reserve_body_status, sim.Physics_Status.Ok);
	direct_body_reference, direct_body_reference_status :=
		sim.collidable_reference_create(.Dynamic, int(direct_body.value));
	reserve_body_reference, reserve_body_reference_status :=
		sim.collidable_reference_create(.Dynamic, int(reserve_body.value));
	testing.expect_value(
		t, direct_body_reference_status, sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, reserve_body_reference_status, sim.Physics_Status.Ok,
	);
	existing_pair := sim.collidable_pair_create(
		direct_body_reference, direct_static_reference,
	);
	existing_mapping_index := sim.pair_cache_index_of(
		&direct_narrow.pair_cache, existing_pair,
	);
	testing.expect(t, existing_mapping_index >= 0);
	testing.expect_value(
		t, sim.narrow_phase_reset_transaction_streams(direct_narrow, 1),
		sim.Physics_Status.Ok,
	);
	direct_narrow.candidates.memory[0] = {
		direct_body_reference, direct_static_reference,
	};
	direct_narrow.candidates.memory[1] = {
		reserve_body_reference, direct_static_reference,
	};
	direct_narrow.continuations.memory[0] = {};
	direct_narrow.continuations.memory[1] = {};
	reserve_direct_pose := direct_body_description.pose;
	reserve_static_pose := sim.rigid_pose_identity();
	for record_index in 0 ..< 2
	{
		direct_records_storage[record_index] = {
			pair_id=i32(record_index),
			speculative_margin=0.25,
			shape_data_a=&direct_box,
			shape_data_b=&direct_box,
			pose_a=reserve_direct_pose,
			pose_b=reserve_static_pose,
		};
	}
	direct_narrow.batchers[0].pair_count = 2;
	direct_narrow.transaction_streams[0].traversal_candidate_count = 2;
	expected_freshness := direct_narrow.pair_cache.freshness_generation;
	direct_narrow.pair_cache.pair_freshness.memory[existing_mapping_index] =
		expected_freshness ~ u8(0xff);
	reserve_mapping_count := direct_narrow.pair_cache.mapping.count;
	reserve_constraint_count := direct_simulation.solver.active_set.constraint_count;
	saved_transaction_capacity := direct_narrow.current_transaction_capacity;
	direct_narrow.current_transaction_capacity = 0;
	testing.expect_value(
		t, sim.narrow_phase_flush_worker_chunk_convex_direct(
		direct_narrow, 0, 2, 0, 2, false,
	),
		sim.Physics_Status.Capacity_Missing,
	);
	testing.expect_value(t, direct_narrow.batchers[0].pair_count, 0);
	testing.expect_value(
		t, direct_narrow.pair_cache.pair_freshness.memory[existing_mapping_index],
		expected_freshness,
	);
	testing.expect_value(
		t, direct_narrow.pair_cache.mapping.count, reserve_mapping_count,
	);
	testing.expect_value(
		t, direct_simulation.solver.active_set.constraint_count,
		reserve_constraint_count,
	);
	testing.expect_value(
		t, direct_narrow.transaction_streams[0].total_count, i32(0),
	);
	direct_narrow.current_transaction_capacity = saved_transaction_capacity;
	direct_narrow.batchers[0].pair_count = 2;
	testing.expect_value(
		t, sim.narrow_phase_flush_worker_chunk_convex_direct(
		direct_narrow, 0, 2, 0, 2, false,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, direct_narrow.transaction_streams[0].total_count, i32(1),
	);
	testing.expect_value(
		t, sim.narrow_phase_reset_transaction_streams(direct_narrow, 1),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, sim.simulation_destroy(direct_simulation), sim.Physics_Status.Ok,
	);
}

verify_stored_and_materialized_completion_basics :: proc(t: ^testing.T)
{
	callback_state := Narrow_Callback_State{
		allow_result=.Allow,
		configure_result=.Allow,
	};
	callbacks := sim.Narrow_Phase_Callbacks{
		initialize=test_narrow_initialize,
		allow=test_narrow_allow,
		allow_child=test_narrow_allow_child,
		configure=test_narrow_configure,
		configure_child=test_narrow_configure_child,
		dispose=test_narrow_dispose,
		user_context=&callback_state,
	};
	material := sim.Contact_Material_Properties{
		friction_coefficient=0.7,
		spring_settings={angular_frequency=30, twice_damping_ratio=2},
		maximum_recovery_velocity=2,
	};
	materialized_manifolds: [4]sim.Manifold_Result;
	materialized_manifolds[0] = {
		kind=.Convex,
		convex={
			offset_b={0.5, 0.25, -0.75},
			count=2,
			normal={0, 1, 0},
			contacts={
				{offset={1, 2, 3}, depth=0.25, feature_id=11},
				{offset={-2, 1, 0.5}, depth=-0.125, feature_id=12},
				{},
				{},
			},
		},
	};
	materialized_manifolds[1] = {
		kind=.Nonconvex,
		nonconvex={
			offset_b={-0.25, 0.75, 1.25},
			count=2,
			contacts={
				{offset={0.5, 1, 2}, depth=0.5, normal={0, 1, 0}, feature_id=21},
				{offset={1.5, -1, 0}, depth=0.125, normal={1, 0, 0}, feature_id=22},
				{},
				{},
			},
		},
	};
	materialized_manifolds[2] = {kind=.Convex};
	materialized_manifolds[3] = {
		kind=.Convex,
		convex={
			offset_b={0.5, 0, 0},
			count=1,
			normal={0, 1, 0},
			contacts={
				{offset={1, 0, 0}, depth=0.75, feature_id=31}, {}, {}, {},
			},
		},
	};
	continuations := [4]sim.Narrow_Phase_CCD_Continuation{
		{}, {}, {},
		{
			relative_linear_velocity={0.5, -2, 1},
			angular_a={0, 0, 1},
			angular_b={0, 0, -0.5},
			t=0.25,
			kind=.Continuous,
		},
	};
	candidate_a, candidate_a_status := sim.collidable_reference_create(.Dynamic, 0);
	candidate_b, candidate_b_status := sim.collidable_reference_create(.Static, 0);
	testing.expect_value(t, candidate_a_status, sim.Physics_Status.Ok);
	testing.expect_value(t, candidate_b_status, sim.Physics_Status.Ok);
	accessors: sim.Contact_Constraint_Accessors;
	testing.expect_value(
		t, sim.contact_constraint_accessors_initialize(&accessors),
		sim.Physics_Status.Ok,
	);
	defer sim.contact_constraint_accessors_dispose(&accessors);
	for case_index in 0 ..< len(materialized_manifolds)
	{
		materialized_input := materialized_manifolds[case_index];
		stored_input := sim.Collision_Stored_Manifold{kind=materialized_input.kind};
		if materialized_input.kind == .Convex
		{
			stored_input.convex = materialized_input.convex;
		}
		else
		{
			stored_input.nonconvex = materialized_input.nonconvex;
		}
		materialized_results := [1]sim.Narrow_Phase_Pair_Result{
			{manifold={kind=.Convex, convex={count=4}}, material={friction_coefficient=123}},
		};
		stored_results := materialized_results;
		materialized_continuations := [1]sim.Narrow_Phase_CCD_Continuation{
			continuations[case_index],
		};
		stored_continuations := materialized_continuations;
		candidate := sim.Broad_Phase_Pair{candidate_a, candidate_b};
		candidates := [1]sim.Broad_Phase_Pair{candidate};
		materialized_narrow := sim.Narrow_Phase{
			callbacks=callbacks,
			candidates={memory=&candidates[0], length=1, id=memory.BUFFER_CALLER_OWNED_ID},
			continuations={
				memory=&materialized_continuations[0], length=1,
				id=memory.BUFFER_CALLER_OWNED_ID,
			},
			results={
				memory=&materialized_results[0], length=1,
				id=memory.BUFFER_CALLER_OWNED_ID,
			},
			state=.Stepping,
		};
		stored_narrow := sim.Narrow_Phase{
			callbacks=callbacks,
			stored_completion_material=material,
			stored_completion_state=.Present,
			candidates={memory=&candidates[0], length=1, id=memory.BUFFER_CALLER_OWNED_ID},
			continuations={
				memory=&stored_continuations[0], length=1,
				id=memory.BUFFER_CALLER_OWNED_ID,
			},
			results={memory=&stored_results[0], length=1, id=memory.BUFFER_CALLER_OWNED_ID},
			state=.Stepping,
		};
		materialized_worker := sim.Narrow_Phase_Worker_Context{
			narrow=&materialized_narrow,
		};
		stored_worker := sim.Narrow_Phase_Worker_Context{narrow=&stored_narrow};
		testing.expect_value(
			t,
			sim.narrow_phase_pair_completed(&materialized_worker, 0, &materialized_input),
			sim.Physics_Status.Ok,
		);
		testing.expect_value(
			t,
			sim.narrow_phase_pair_completed_stored(&stored_worker, 0, &stored_input),
			sim.Physics_Status.Ok,
		);
		expect_narrow_pair_results_equal(t, &stored_results[0], &materialized_results[0]);
		testing.expect_value(
			t, sim.collision_stored_manifold_materialize(stored_input), materialized_input,
		);
		if stored_results[0].state == .Accepted
		{
			materialized_description: [sim.CONSTRAINT_DESCRIPTION_STORAGE_BYTES]u8;
			stored_description: [sim.CONSTRAINT_DESCRIPTION_STORAGE_BYTES]u8;
			materialized_type, materialized_features, materialized_build_status :=
				sim.contact_constraint_build_description(
				&accessors, &materialized_input, 1, material,
				&materialized_description[0],
			);
			stored_narrow.accessors = accessors;
			stored_type, stored_features, stored_build_status :=
				sim.narrow_phase_build_stored_description(
				&stored_narrow, &stored_results[0], 1,
				&stored_description[0],
			);
			testing.expect_value(
				t, stored_build_status, materialized_build_status,
			);
			testing.expect_value(t, stored_type, materialized_type);
			testing.expect_value(t, stored_features, materialized_features);
			testing.expect_value(t, stored_description, materialized_description);
			if stored_input.kind == .Convex
			{
				fused_header: sim.Narrow_Phase_Transaction_Header;
				fused_transaction: sim.Narrow_Phase_Contact_Transaction;
				fused_pair := sim.collidable_pair_create(candidate_a, candidate_b);
				sim.narrow_phase_write_fused_stored_description_trusted(
					&stored_narrow, fused_pair, &stored_input,
					&fused_header, &fused_transaction,
				);
				testing.expect_value(t, fused_header.type_id, i16(stored_type));
				testing.expect_value(t, fused_header.body_count, u8(1));
				testing.expect_value(
					t, fused_transaction.feature_ids, stored_features,
				);
				testing.expect_value(
					t, fused_transaction.description, stored_description,
				);
			}
		}
	}
	testing.expect_value(t, callback_state.configure_count, i32(3));
	fused_candidates: [4]sim.Broad_Phase_Pair;
	fused_continuations: [4]sim.Narrow_Phase_CCD_Continuation;
	fused_results: [4]sim.Narrow_Phase_Pair_Result;
	fused_results[0] = {
		manifold={kind=.Convex, convex={count=4}},
		material={friction_coefficient=123},
		state=.Accepted,
	};
	fused_continuations[0] = {t=0.75, kind=.Continuous};
	fused_narrow := sim.Narrow_Phase{
		stored_completion_state=.Present,
		pending_capacity_per_worker=4,
		active_worker_count=1,
		candidates={memory=&fused_candidates[0], length=4, id=memory.BUFFER_CALLER_OWNED_ID},
		continuations={memory=&fused_continuations[0], length=4, id=memory.BUFFER_CALLER_OWNED_ID},
		results={memory=&fused_results[0], length=4, id=memory.BUFFER_CALLER_OWNED_ID},
		state=.Stepping,
	};
	fused_narrow.batchers[0].state = .Ready;
	fused_narrow.transaction_streams[0].traversal_candidate_count = 2;
	fused_context := sim.Narrow_Phase_Worker_Context{
		narrow=&fused_narrow, worker_index=0,
	};
	valid_fused := sim.Collision_Stored_Manifold{
		kind=.Convex,
		convex={count=1, normal={0, 1, 0}},
	};
	testing.expect_value(
		t, sim.narrow_phase_pair_completed_stored_fused(
		&fused_context, 0, &valid_fused,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, fused_narrow.transaction_statuses[0], sim.Physics_Status.Ok,
	);
	immediate_empty := sim.Collision_Stored_Manifold{kind=.Convex};
	testing.expect_value(
		t, sim.narrow_phase_pair_completed_stored_fused(
		&fused_context, 2, &immediate_empty,
	),
		sim.Physics_Status.Ok,
	);
	invalid_fused := sim.Collision_Stored_Manifold{kind=.Nonconvex};
	testing.expect_value(
		t, sim.narrow_phase_pair_completed_stored_fused(
		&fused_context, 0, &invalid_fused,
	),
		sim.Physics_Status.Invalid_Description,
	);
	testing.expect_value(
		t, fused_narrow.transaction_statuses[0], sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, sim.narrow_phase_pair_completed_stored_fused(
		&fused_context, 0, nil,
	),
		sim.Physics_Status.Invalid_Argument,
	);
	testing.expect_value(
		t, fused_narrow.transaction_statuses[0], sim.Physics_Status.Ok,
	);
	fused_narrow.batchers[0].state = .Flushing;
	testing.expect_value(
		t, sim.narrow_phase_pair_completed_stored_fused(
		&fused_context, 2, &immediate_empty,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, fused_narrow.transaction_statuses[0],
		sim.Physics_Status.Invalid_Description,
	);
	fused_narrow.transaction_statuses[0] = .Ok;
	testing.expect_value(
		t, sim.narrow_phase_pair_completed_stored_fused(
		&fused_context, 1, &valid_fused,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, fused_narrow.transaction_statuses[0], sim.Physics_Status.Ok,
	);
	testing.expect_value(t, fused_results[0].state, sim.Narrow_Phase_Result_State.Accepted);
	testing.expect_value(t, fused_results[0].material.friction_coefficient, f32(123));
	testing.expect_value(t, fused_continuations[0].t, f32(0.75));
	flush_pairs: [2]sim.Collision_Batcher_Pair;
	flush_pairs[0] = {
		pair_id=0,
		result_state=.Complete,
		result={kind=.Nonconvex},
	};
	flush_pairs[1] = {
		pair_id=2,
		result_state=.Pending,
		result={kind=.Convex},
	};
	fused_narrow.batchers[0] = {
		pairs={memory=&flush_pairs[0], length=2, id=memory.BUFFER_CALLER_OWNED_ID},
		pair_count=2,
		state=.Ready,
	};
	testing.expect_value(
		t, sim.narrow_phase_flush_worker_chunk_fused(&fused_narrow, 0, 2, 0, 2),
		sim.Physics_Status.Invalid_Description,
	);
	testing.expect_value(
		t, fused_narrow.transaction_streams[0].total_count, i32(0),
	);
	fused_narrow.batchers[0].state = .Ready;
	fused_narrow.batchers[0].pair_count = 1;
	fused_narrow.transaction_streams[0].traversal_candidate_count = 1;
	direct_records := ([^]sim.Narrow_Phase_Convex_Direct_Record)(
		rawptr(&flush_pairs[0])
	);
	direct_records[0] = {pair_id=0, speculative_margin=0};
	flush_context := sim.Narrow_Phase_Overlap_Context{
		narrow=&fused_narrow,
		worker_count=1,
		fused_route=.Box_Direct,
	};
	testing.expect_value(
		t, sim.narrow_phase_flush_worker_chunk(&flush_context, 0, .Predecessor),
		sim.Physics_Status.Invalid_Description,
	);
	testing.expect_value(t, fused_narrow.batchers[0].pair_count, 0);
	testing.expect_value(t, fused_narrow.transaction_streams[0].total_count, i32(0));
}

verify_phase3_dispatch_failure_recovery :: proc(t: ^testing.T)
{
	material := sim.Contact_Material_Properties{
		friction_coefficient=0.7,
		spring_settings={angular_frequency=30, twice_damping_ratio=2},
		maximum_recovery_velocity=2,
	};
	phase3_worker_pool: threading.Dispatcher_Worker_Pool_Proc = proc (
		dispatcher: ^threading.Thread_Dispatcher_Boundary, worker_index: int,
	) -> (^memory.Buffer_Pool, threading.Threading_Status)
	{
		if dispatcher == nil || dispatcher.dispatcher == nil ||
			worker_index < 0 || worker_index >= 2
		{
			return nil, .Invalid_Argument;
		}
		state := (^Phase3_Test_Dispatch_State)(dispatcher.dispatcher);
		return state.pools[worker_index], .Ok;
	};
	for dispatch_case in 0 ..< 3
	{
		case_pools: [2]memory.Buffer_Pool;
		for pool_index in 0 ..< len(case_pools)
		{
			test_pool_prepare(t, &case_pools[pool_index]);
		}
		dispatch_state := Phase3_Test_Dispatch_State{
			pools={&case_pools[0], &case_pools[1]},
		};
		custom_dispatcher := threading.Thread_Dispatcher_Boundary{
			dispatcher=&dispatch_state,
			dispatch=phase3_test_dispatch,
			worker_pool=phase3_worker_pool,
			worker_count=2,
		};
		error_state := Phase3_Direct_Error_State{failure_enabled=.Present};
		error_callbacks := sim.narrow_phase_default_callbacks();
		error_callbacks.allow = phase3_direct_error_allow;
		error_callbacks.user_context = &error_state;
		error_description := test_simulation_description(
			&case_pools[0], error_callbacks,
		);
		error_description.allocation_sizes.workers = 2;
		error_memory, error_allocation := mem.alloc( // retain the fixture allocation for the simulation's lifetime
			size_of(sim.Simulation), align_of(sim.Simulation),
		);
		if !testing.expect(t, error_allocation == nil && error_memory != nil)
		{
			return;
		}
		error_simulation := (^sim.Simulation)(error_memory);
		error_simulation^ = {};
		error_create_status := sim.simulation_create(
			error_simulation, &error_description,
		).status;
		if !testing.expect_value(
			t, error_create_status, sim.Physics_Status.Ok,
		)
		{
			_ = mem.free(error_simulation);
			for pool_index in 0 ..< len(case_pools)
			{
				_ = memory.buffer_pool_dispose(&case_pools[pool_index]);
			}
			return;
		}
		error_state.simulation = error_simulation;
		testing.expect_value(
			t, sim.narrow_phase_bind_default_stored_completion(
			&error_simulation.narrow_phase, material,
		),
			sim.Physics_Status.Ok,
		);
		error_box := sim.Box{0.5, 0.5, 0.5};
		error_shape, error_shape_status := sim.shape_registry_add(
			&error_simulation.shapes, sim.BOX_TYPE_ID, &error_box,
		);
		testing.expect_value(t, error_shape_status, sim.Physics_Status.Ok);
		error_body_shape: sim.Typed_Index = error_shape;
		if dispatch_case == 2
		{
			sphere: sim.Sphere = {radius=0.5};
			sphere_status: sim.Physics_Status;
			error_body_shape, sphere_status = sim.shape_registry_add(&error_simulation.shapes, sim.SPHERE_TYPE_ID, &sphere);
			testing.expect_value(t, sphere_status, sim.Physics_Status.Ok);
		}
		error_body_description := test_body_description(error_body_shape, {0, 0, 0});
		error_body_description.activity.sleep_threshold = -1;
		error_body, error_body_status := sim.simulation_add_body(
			error_simulation, &error_body_description,
		);
		testing.expect_value(t, error_body_status, sim.Physics_Status.Ok);
		for static_index in 0 ..< 4
		{
			_, error_static_status := sim.simulation_add_static(
				error_simulation,
				&sim.Static_Description{
					pose={
						orientation=math.quaternion_identity(),
						position={f32(static_index) * 0.05, 0, 0},
					},
					shape=error_shape,
				},
			);
			testing.expect_value(t, error_static_status, sim.Physics_Status.Ok);
		}
		if dispatch_case >= 1
		{
			error_state.dispatcher = &custom_dispatcher;
		}
		execute_thread := thread.create(phase3_execute_controlled);
		if !testing.expect(t, execute_thread != nil)
		{
			_ = sim.simulation_destroy(error_simulation);
			return;
		}
		execute_thread.data = &error_state;
		thread.start(execute_thread);
		phase3_wait_for_futex(&error_state.entered, sync.Futex(1));
		testing.expect_value(
			t, error_state.published_observed, sim.Reference_State.Present,
		);
		sync.atomic_store_explicit(&error_state.release, sync.Futex(1), .Release);
		sync.futex_broadcast(&error_state.release);
		thread.join(execute_thread);
		thread.destroy(execute_thread);
		testing.expect_value(
			t, error_state.status, sim.Physics_Status.Invalid_Argument,
		);
		for worker_index in 0 ..< 2
		{
			testing.expect_value(
				t, error_simulation.narrow_phase.batchers[worker_index].pair_count,
				0,
			);
		}
		error_state.failure_enabled = .Missing;
		testing.expect_value(
			t, sim.simulation_apply_body_description(
			error_simulation, error_body, &error_body_description,
		),
			sim.Physics_Status.Ok,
		);
		testing.expect_value(
			t, sim.simulation_timestep(
				error_simulation, 1.0 / 60.0, error_state.dispatcher,
			),
			sim.Physics_Status.Ok,
		);
		unused_capsule := sim.Capsule{radius=0.125, half_length=0.125};
		_, unused_capsule_status := sim.shape_registry_add(
			&error_simulation.shapes, sim.CAPSULE_TYPE_ID, &unused_capsule,
		);
		testing.expect_value(t, unused_capsule_status, sim.Physics_Status.Ok);
		testing.expect_value(
			t, sim.simulation_apply_body_description(
			error_simulation, error_body, &error_body_description,
		),
			sim.Physics_Status.Ok,
		);
		testing.expect_value(
			t, sim.simulation_timestep(
				error_simulation, 1.0 / 60.0, error_state.dispatcher,
			),
			sim.Physics_Status.Ok,
		);
		testing.expect_value(
			t, sim.simulation_destroy(error_simulation),
			sim.Physics_Status.Ok,
		);
		testing.expect_value(t, mem.free(error_simulation), mem.Allocator_Error.None);
		for pool_index in 0 ..< len(case_pools)
		{
			testing.expect_value(
				t, memory.buffer_pool_dispose(&case_pools[pool_index]),
				memory.Memory_Status.Ok,
			);
		}
	}
}

verify_phase3_nonfinite_margin_routes :: proc(t: ^testing.T)
{
	material := sim.Contact_Material_Properties{
		friction_coefficient=0.7,
		spring_settings={angular_frequency=30, twice_damping_ratio=2},
		maximum_recovery_velocity=2,
	};
	maximum_finite_margin := transmute(f32)u32(0x7f7f_ffff);
	nonfinite_margins := [3]f32{
		maximum_finite_margin + maximum_finite_margin,
		transmute(f32)u32(0x7fc0_0000),
		transmute(f32)u32(0x7f80_0000),
	};
	for margin_case in 0 ..< len(nonfinite_margins)
	{
		outcomes: [2]Phase3_World_Outcome;
		for route_case in 0 ..< 2
		{
			world_pool := &test_phase3_world_pools[route_case];
			world_pool^ = {};
			test_pool_prepare(t, world_pool);
			world := &test_phase3_world_simulations[route_case];
			world^ = {};
			margin_state := Narrow_Callback_State{
				margin_override=0.25,
				allow_result=.Allow,
				configure_result=.Allow,
			};
			margin_callbacks := sim.Narrow_Phase_Callbacks{
				initialize=test_narrow_initialize,
				allow=test_narrow_allow,
				allow_child=test_narrow_allow_child,
				configure=test_narrow_configure,
				configure_child=test_narrow_configure_child,
				dispose=test_narrow_dispose,
				user_context=&margin_state,
			};
			world_description := test_simulation_description(
				world_pool, margin_callbacks,
			);
			world_create_status := sim.simulation_create(
				world, &world_description,
			).status;
			if !testing.expect_value(
				t, world_create_status, sim.Physics_Status.Ok,
			)
			{
				_ = memory.buffer_pool_dispose(world_pool);
				return;
			}
			testing.expect_value(
				t, sim.narrow_phase_bind_default_stored_completion(
				&world.narrow_phase, material,
			),
				sim.Physics_Status.Ok,
			);
			world_box := sim.Box{0.5, 0.5, 0.5};
			world_shape, world_shape_status := sim.shape_registry_add(
				&world.shapes, sim.BOX_TYPE_ID, &world_box,
			);
			testing.expect_value(t, world_shape_status, sim.Physics_Status.Ok);
			if route_case == 1
			{
				unused_capsule := sim.Capsule{radius=0.125, half_length=0.125};
				_, capsule_status := sim.shape_registry_add(
					&world.shapes, sim.CAPSULE_TYPE_ID, &unused_capsule,
				);
				testing.expect_value(t, capsule_status, sim.Physics_Status.Ok);
			}
			body_a_description := test_body_description(world_shape, {0, 0, 0});
			body_b_description := test_body_description(world_shape, {8, 0, 0});
			body_a_description.collidable.continuity.mode = .Passive;
			body_b_description.collidable.continuity.mode = .Passive;
			body_a_description.activity.sleep_threshold = -1;
			body_b_description.activity.sleep_threshold = -1;
			body_a, body_a_status := sim.simulation_add_body(
				world, &body_a_description,
			);
			body_b, body_b_status := sim.simulation_add_body(
				world, &body_b_description,
			);
			testing.expect_value(t, body_a_status, sim.Physics_Status.Ok);
			testing.expect_value(t, body_b_status, sim.Physics_Status.Ok);
			outcome := &outcomes[route_case];
			warm_status := sim.simulation_timestep(world, 1.0 / 60.0);
			testing.expect_value(t, warm_status, sim.Physics_Status.Ok);
			outcome.route = sim.narrow_phase_collision_route_state(
				&world.narrow_phase, 1,
			);
			if margin_case == 0
			{
				tracker := (^mem.Tracking_Allocator)(context.allocator.data);
				allocation_count_before := tracker.total_allocation_count;
				hot_status := sim.Physics_Status.Ok;
				for _ in 0 ..< 32
				{
					hot_status = sim.simulation_timestep(world, 1.0 / 60.0);
					if hot_status != .Ok
					{
						break;
					}
				}
				testing.expect_value(t, hot_status, sim.Physics_Status.Ok);
				testing.expect_value(
					t, tracker.total_allocation_count, allocation_count_before,
				);
			}
			body_b_description.pose.position = {0, 0.9, 0};
			testing.expect_value(
				t, sim.simulation_apply_body_description(
				world, body_a, &body_a_description,
			),
				sim.Physics_Status.Ok,
			);
			testing.expect_value(
				t, sim.simulation_apply_body_description(
				world, body_b, &body_b_description,
			),
				sim.Physics_Status.Ok,
			);
			continuation_sentinel := sim.Narrow_Phase_CCD_Continuation{
				t=0.375, worker_index=-77, kind=.Continuous,
			};
			world.narrow_phase.continuations.memory[0] = continuation_sentinel;
			margin_state.margin_override = nonfinite_margins[margin_case];
			outcome.status = sim.simulation_timestep(world, 1.0 / 60.0);
			outcome.pair_count = world.narrow_phase.pair_cache.mapping.count;
			outcome.constraint_count = world.solver.active_set.constraint_count;
			testing.expect(
				t, world.narrow_phase.continuations.memory[0].worker_index != -77,
			);
			testing.expect(t, margin_state.allow_count > 0);
			if outcome.pair_count > 0
			{
				outcome.handle_state = .Present;
				testing.expect_value(t, outcome.pair_count, 1);
				testing.expect_value(t, outcome.constraint_count, i32(1));
				testing.expect_value(
					t, world.narrow_phase.continuations.memory[0].pair,
					world.narrow_phase.pair_cache.mapping.keys.memory[0],
				);
			}
			else
			{
				testing.expect_value(t, outcome.constraint_count, i32(0));
			}
		}
		direct_world := &test_phase3_world_simulations[0];
		predecessor_world := &test_phase3_world_simulations[1];
		testing.expect_value(
			t, outcomes[0].route, sim.Narrow_Phase_Collision_Route.Box_Direct,
		);
		testing.expect_value(
			t, outcomes[1].route, sim.Narrow_Phase_Collision_Route.Predecessor,
		);
		testing.expect_value(t, outcomes[0].status, outcomes[1].status);
		testing.expect_value(t, outcomes[0].pair_count, outcomes[1].pair_count);
		testing.expect_value(
			t, outcomes[0].constraint_count, outcomes[1].constraint_count,
		);
		testing.expect_value(t, outcomes[0].handle_state, outcomes[1].handle_state);
		testing.expect_value(
			t, direct_world.narrow_phase.continuations.memory[0],
			predecessor_world.narrow_phase.continuations.memory[0],
		);
		testing.expect_value(
			t, direct_world.narrow_phase.last_stage,
			predecessor_world.narrow_phase.last_stage,
		);
		if outcomes[0].handle_state == .Present
		{
			testing.expect_value(
				t, direct_world.narrow_phase.pair_cache.mapping.keys.memory[0],
				predecessor_world.narrow_phase.pair_cache.mapping.keys.memory[0],
			);
			direct_cache := &direct_world.narrow_phase.pair_cache.mapping.values.memory[0];
			predecessor_cache :=
				&predecessor_world.narrow_phase.pair_cache.mapping.values.memory[0];
			testing.expect_value(
				t, direct_cache.constraint_handle, predecessor_cache.constraint_handle,
			);
			testing.expect_value(t, direct_cache.feature_ids, predecessor_cache.feature_ids);
			testing.expect_value(
				t, direct_world.narrow_phase.pair_cache.pair_freshness.memory[0],
				predecessor_world.narrow_phase.pair_cache.pair_freshness.memory[0],
			);
			direct_capture := (^Contact_View_Capture)(
				rawptr(direct_world.narrow_phase.results.memory),
			);
			predecessor_capture := (^Contact_View_Capture)(
				rawptr(predecessor_world.narrow_phase.results.memory),
			);
			direct_capture^ = {};
			predecessor_capture^ = {};
			testing.expect_value(
				t, sim.narrow_phase_try_extract_solver_contact_data(
				&direct_world.narrow_phase, direct_cache.constraint_handle,
				capture_contact_view, direct_capture,
			),
				sim.Physics_Status.Ok,
			);
			testing.expect_value(
				t, sim.narrow_phase_try_extract_solver_contact_data(
				&predecessor_world.narrow_phase, predecessor_cache.constraint_handle,
				capture_contact_view, predecessor_capture,
			),
				sim.Physics_Status.Ok,
			);
			testing.expect_value(t, direct_capture.call_count, i32(1));
			testing.expect_value(t, predecessor_capture.call_count, i32(1));
			testing.expect_value(
				t, direct_capture.view, predecessor_capture.view,
			);
		}
		for route_case in 0 ..< 2
		{
			testing.expect_value(
				t, sim.simulation_destroy(&test_phase3_world_simulations[route_case]),
				sim.Physics_Status.Ok,
			);
			testing.expect_value(
				t, memory.buffer_pool_dispose(&test_phase3_world_pools[route_case]),
				memory.Memory_Status.Ok,
			);
		}
	}
}

verify_queue_continuations_match_sweep_reference :: proc(t: ^testing.T)
{
	modes: [3]sim.Continuous_Detection_Mode = {.Discrete, .Passive, .Continuous};
	worker_index: int = 1;
	dt: f32 = 1.0 / 60.0;
	margin: f32 = 0.25;
	seed: sim.Narrow_Phase_CCD_Continuation = {
		pair={{0x4000_0011}, {0x8000_0013}},
		relative_linear_velocity={11, 12, 13}, angular_a={14, 15, 16},
		angular_b={17, 18, 19}, t=0.375, worker_index=-77, kind=.Continuous,
	};
	for route_case in 0 ..< 3
	{
		pool: ^memory.Buffer_Pool = &test_phase3_world_pools[0];
		pool^ = {};
		test_pool_prepare(t, pool);
		world: ^sim.Simulation = &test_phase3_world_simulations[0];
		world^ = {};
		callback_state: Narrow_Callback_State = {
			margin_override=margin, rejected_child=-1, allow_result=.Allow, configure_result=.Allow,
		};
		callbacks: sim.Narrow_Phase_Callbacks = {
			initialize=test_narrow_initialize, allow=test_narrow_allow,
			allow_child=test_narrow_allow_child, configure=test_narrow_configure,
			configure_child=test_narrow_configure_child, dispose=test_narrow_dispose,
			user_context=&callback_state,
		};
		description: sim.Simulation_Create_Description = test_simulation_description(pool, callbacks);
		description.allocation_sizes.workers = 2;
		if !testing.expect_value(t, sim.simulation_create(world, &description).status, sim.Physics_Status.Ok)
		{
			_ = memory.buffer_pool_dispose(pool);
			return;
		}
		testing.expect_value(t, sim.narrow_phase_bind_default_stored_completion(&world.narrow_phase, {
			friction_coefficient=0.7, spring_settings={angular_frequency=30, twice_damping_ratio=2},
			maximum_recovery_velocity=2,
		}), sim.Physics_Status.Ok);
		box: sim.Box = {0.5, 0.5, 0.5};
		shape: sim.Typed_Index;
		status: sim.Physics_Status;
		shape, status = sim.shape_registry_add(&world.shapes, sim.BOX_TYPE_ID, &box);
		testing.expect_value(t, status, sim.Physics_Status.Ok);
		shapes: [3]sim.Typed_Index = {shape, shape, shape};
		if route_case == 1
		{
			unused_capsule: sim.Capsule = {radius=0.125, half_length=0.125};
			_, status = sim.shape_registry_add(&world.shapes, sim.CAPSULE_TYPE_ID, &unused_capsule);
			testing.expect_value(t, status, sim.Physics_Status.Ok);
		}
		else if route_case == 2
		{
			sphere: sim.Sphere = {radius=0.5};
			shapes[1], status = sim.shape_registry_add(&world.shapes, sim.SPHERE_TYPE_ID, &sphere);
			testing.expect_value(t, status, sim.Physics_Status.Ok);
			shapes[2] = shapes[1];
		}
		body_descriptions: [2]sim.Body_Description = {
			test_body_description(shapes[0], {0, 0, 0}),
			test_body_description(shapes[1], {3, 0.125, 0}),
		};
		body_descriptions[0].velocity = {linear={240, 0, 0}, angular={0.1, 0.2, -0.15}};
		body_descriptions[1].velocity = {linear={-30, 0, 0}, angular={-0.2, 0.1, 0.05}};
		body_descriptions[1].pose.orientation = math.quaternion_from_axis_angle({0, 1, 0}, 0.2);
		body_handles: [2]sim.Body_Handle;
		body_locations: [2]sim.Body_Memory_Location;
		references: [3]sim.Collidable_Reference;
		for body_index in 0 ..< 2
		{
			body_handles[body_index], status = sim.simulation_add_body(world, &body_descriptions[body_index]);
			testing.expect_value(t, status, sim.Physics_Status.Ok);
			body_locations[body_index], status = sim.bodies_resolve(&world.bodies, body_handles[body_index]);
			testing.expect_value(t, status, sim.Physics_Status.Ok);
			references[body_index], status = sim.collidable_reference_body(.Dynamic, body_handles[body_index]);
			testing.expect_value(t, status, sim.Physics_Status.Ok);
		}
		static_description: sim.Static_Description = {
			pose={position={3, -0.125, 0}, orientation=math.quaternion_identity()}, shape=shapes[2],
		};
		static_handle: sim.Static_Handle;
		static_handle, status = sim.simulation_add_static(world, &static_description);
		testing.expect_value(t, status, sim.Physics_Status.Ok);
		references[2], status = sim.collidable_reference_static(static_handle);
		testing.expect_value(t, status, sim.Physics_Status.Ok);
		static_index: int = int(world.statics.handle_to_index.memory[static_handle.value]);
		narrow: ^sim.Narrow_Phase = &world.narrow_phase;
		testing.expect_value(t, sim.narrow_phase_prepare_batchers(narrow, 2), sim.Physics_Status.Ok);
		route: sim.Narrow_Phase_Collision_Route = sim.narrow_phase_collision_route_state(narrow, 2);
		if route == .Predecessor
		{
			route = sim.narrow_phase_box_sphere_route_state(narrow, 2);
		}
		expected_route: sim.Narrow_Phase_Collision_Route = .Box_Direct;
		if route_case == 1
		{
			expected_route = .Predecessor;
		}
		else if route_case == 2
		{
			expected_route = .Box_Sphere_Direct;
		}
		testing.expect_value(t, route, expected_route);
		narrow.state = .Stepping;
		batcher: ^sim.Collision_Batcher = &narrow.batchers[worker_index];
		shape_data: [3]rawptr;
		for source in 0 ..< len(shapes)
		{
			shape_data[source], _, status = sim.shape_registry_resolve(&world.shapes, shapes[source]);
			testing.expect_value(t, status, sim.Physics_Status.Ok);
		}
		pair_sources: [4][2]int = {{0, 1}, {1, 0}, {0, 2}, {2, 0}};
		continuous_hits: int = 0;
		for pair_source in pair_sources
		{
			pair: sim.Broad_Phase_Pair = {references[pair_source[0]], references[pair_source[1]]};
			for mode_a in modes
			{
				for mode_b in modes
				{
					continuities: [2]sim.Continuous_Detection = {
						{mode=mode_a, minimum_sweep_timestep=0.001, sweep_convergence_threshold=0.001},
						{mode=mode_b, minimum_sweep_timestep=0.001, sweep_convergence_threshold=0.001},
					};
					poses: [2]sim.Rigid_Pose;
					velocities: [2]sim.Body_Velocity;
					for side in 0 ..< 2
					{
						source: int = pair_source[side];
						if source == 2
						{
							world.statics.statics.memory[static_index].continuity = continuities[side];
							poses[side] = static_description.pose;
						}
						else
						{
							location: sim.Body_Memory_Location = body_locations[source];
							world.bodies.sets.memory[location.set_index].collidables.memory[location.index].continuity = continuities[side];
							poses[side] = body_descriptions[source].pose;
							velocities[side] = body_descriptions[source].velocity;
						}
					}
					batcher.pair_count = 0;
					sim.collision_batcher_reset_task_lists(batcher);
					narrow.continuations.memory[1] = seed;
					status = sim.narrow_phase_prepare_continuation(
						narrow, 1, worker_index, pair, shapes[pair_source[0]], shapes[pair_source[1]], &poses[0], &poses[1],
						velocities[0], velocities[1], continuities[0], continuities[1], margin, dt,
					);
					if !testing.expect_value(t, status, sim.Physics_Status.Ok)
					{
						continue;
					}
					expected_continuation: sim.Narrow_Phase_CCD_Continuation = narrow.continuations.memory[1];
					if expected_continuation.kind == .Continuous
					{
						continuous_hits += 1;
					}
					if mode_a != .Continuous && mode_b != .Continuous
					{
						testing.expect_value(t, expected_continuation, sim.Narrow_Phase_CCD_Continuation{
							pair=sim.collidable_pair_create(pair.a, pair.b), worker_index=i32(worker_index), kind=.Discrete,
						});
					}
					narrow.candidates.memory[0] = pair;
					narrow.continuations.memory[0] = seed;
					if route == .Box_Sphere_Direct
					{
						status = sim.narrow_phase_queue_candidate(narrow, 0, worker_index, dt, route, .Box_Sphere_Direct);
					}
					else
					{
						status = sim.narrow_phase_queue_candidate(narrow, 0, worker_index, dt, route, .Predecessor);
					}
					testing.expect_value(t, status, sim.Physics_Status.Ok);
					testing.expect_value(t, narrow.continuations.memory[0], expected_continuation);
					testing.expect_value(t, narrow.continuations.memory[0].pair, sim.collidable_pair_create(pair.a, pair.b));
					testing.expect_value(t, narrow.continuations.memory[0].worker_index, i32(worker_index));
					testing.expect_value(t, batcher.pair_count, 1);
					if route == .Predecessor
					{
						maximum_expansion: f32 = margin;
						if mode_a != .Discrete || mode_b != .Discrete
						{
							maximum_expansion = transmute(f32)u32(0x7f7f_ffff);
						}
						testing.expect_value(t, batcher.pairs.memory[0].pair_id, i32(0));
						testing.expect_value(t, batcher.pairs.memory[0].result_state, sim.Collision_Batcher_Result_State.Pending);
						input: ^sim.Collision_Batcher_Input = &batcher.pairs.memory[0].input;
						testing.expect_value(t, input.shape_a, shapes[pair_source[0]]);
						testing.expect_value(t, input.shape_b, shapes[pair_source[1]]);
						testing.expect_value(t, input.shape_data_a, shape_data[pair_source[0]]);
						testing.expect_value(t, input.shape_data_b, shape_data[pair_source[1]]);
						testing.expect_value(t, input.speculative_margin, margin);
						testing.expect_value(t, input.dt, dt);
						testing.expect_value(t, input.maximum_expansion, maximum_expansion);
						testing.expect_value(t, input.next_in_task, i32(-1));
						testing.expect_value(t, input.order, sim.Collision_Task_Route_Order.Expected);
						testing.expect_value(t, input.pose_a.position, poses[0].position);
						testing.expect_value(t, input.pose_a.orientation, poses[0].orientation);
						testing.expect_value(t, input.pose_b.position, poses[1].position);
						testing.expect_value(t, input.pose_b.orientation, poses[1].orientation);
						testing.expect_value(t, input.velocity_a.linear, velocities[0].linear);
						testing.expect_value(t, input.velocity_a.angular, velocities[0].angular);
						testing.expect_value(t, input.velocity_b.linear, velocities[1].linear);
						testing.expect_value(t, input.velocity_b.angular, velocities[1].angular);
					}
					else if route == .Box_Sphere_Direct
					{
						records: [^]sim.Narrow_Phase_Box_Sphere_Record = ([^]sim.Narrow_Phase_Box_Sphere_Record)(rawptr(batcher.pairs.memory));
						reference: sim.Collision_Task_Reference;
						_, reference, status = sim.collision_task_registry_lookup(
							narrow.tasks, int(sim.typed_index_type(shapes[pair_source[0]])),
							int(sim.typed_index_type(shapes[pair_source[1]])),
						);
						testing.expect_value(t, status, sim.Physics_Status.Ok);
						testing.expect_value(t, records[0].pair_id, i32(0));
						testing.expect_value(t, records[0].speculative_margin, margin);
						testing.expect_value(t, records[0].shape_data_a, shape_data[pair_source[0]]);
						testing.expect_value(t, records[0].shape_data_b, shape_data[pair_source[1]]);
						testing.expect_value(t, records[0].pose_a, poses[0]);
						testing.expect_value(t, records[0].pose_b, poses[1]);
						testing.expect_value(t, records[0].next_in_task, i32(-1));
						testing.expect_value(t, records[0].order, reference.order);
						testing.expect_value(t, batcher.task_heads[reference.task_id], i32(0));
						testing.expect_value(t, batcher.task_tails[reference.task_id], i32(0));
					}
					else
					{
						direct_records: [^]sim.Narrow_Phase_Convex_Direct_Record = ([^]sim.Narrow_Phase_Convex_Direct_Record)(rawptr(batcher.pairs.memory));
						testing.expect_value(t, direct_records[0].pair_id, i32(0));
						testing.expect_value(t, direct_records[0].speculative_margin, margin);
						testing.expect_value(t, direct_records[0].shape_data_a, shape_data[pair_source[0]]);
						testing.expect_value(t, direct_records[0].shape_data_b, shape_data[pair_source[1]]);
						testing.expect_value(t, direct_records[0].pose_a.position, poses[0].position);
						testing.expect_value(t, direct_records[0].pose_a.orientation, poses[0].orientation);
						testing.expect_value(t, direct_records[0].pose_b.position, poses[1].position);
						testing.expect_value(t, direct_records[0].pose_b.orientation, poses[1].orientation);
					}
				}
			}
		}
		testing.expect(t, continuous_hits > 0);
		batcher.pair_count = int(batcher.pairs.length);
		narrow.continuations.memory[0] = seed;
		expected_capacity_status: sim.Physics_Status = .Capacity_Missing;
		if route == .Predecessor
		{
			batcher.state = .Faulted;
			expected_capacity_status = .Invalid_Argument;
		}
		if route == .Box_Sphere_Direct
		{
			status = sim.narrow_phase_queue_candidate(narrow, 0, worker_index, dt, route, .Box_Sphere_Direct);
		}
		else
		{
			status = sim.narrow_phase_queue_candidate(narrow, 0, worker_index, dt, route, .Predecessor);
		}
		testing.expect_value(t, status, expected_capacity_status);
		testing.expect_value(t, narrow.continuations.memory[0], seed);
		batcher.pair_count = 0;
		batcher.state = .Ready;
		sim.collision_batcher_reset_task_lists(batcher);
		if route == .Box_Sphere_Direct
		{
			status = sim.narrow_phase_queue_candidate(narrow, 0, worker_index, dt, route, .Box_Sphere_Direct);
		}
		else
		{
			status = sim.narrow_phase_queue_candidate(narrow, 0, worker_index, dt, route, .Predecessor);
		}
		testing.expect_value(t, status, sim.Physics_Status.Ok);
		testing.expect_value(t, batcher.pair_count, 1);
		batcher.pair_count = 0;
		sim.collision_batcher_reset_task_lists(batcher);
		narrow.state = .Ready;
		testing.expect_value(t, sim.simulation_destroy(world), sim.Physics_Status.Ok);
		testing.expect_value(t, memory.buffer_pool_dispose(pool), memory.Memory_Status.Ok);
	}
}

@(test)
stored_and_materialized_completion_match_for_convex_nonconvex_empty_and_ccd :: proc(
	t: ^testing.T,
)
{
	verify_stored_and_materialized_completion_basics(t);
	verify_phase3_direct_route_completion(t);
	verify_phase3_dispatch_failure_recovery(t);
	verify_phase3_nonfinite_margin_routes(t);
	verify_queue_continuations_match_sweep_reference(t);
}
