package simulation_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"
import wide "entasis:internal/wide"

import "core:mem"
import core_math "core:math"
import "core:simd"
import "core:sync"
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

small_description :: proc(pool: ^memory.Buffer_Pool) -> simulation.Simulation_Create_Description
{
	description := simulation.simulation_create_description_default(pool);
	description.allocation_sizes = {
		bodies=32, statics=32, inactive_body_sets=8, shapes_per_type=8,
		constraints=64, constraint_batches=8, initial_constraints_per_type_batch=8,
		minimum_constraints_per_body=8, broad_phase_candidates=128, pairs=128,
		inactive_pairs=64, pending_pairs_per_worker=64, workers=1,
	};
	description.solve_description = {velocity_iteration_count=2, substep_count=4, fallback_batch_threshold=4};
	description.default_pose_context = {gravity={0, -10, 0}};
	description.profiling = .Enabled;
	return description;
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

free_simulation :: proc(t: ^testing.T, simulation_value: ^simulation.Simulation)
{
	if simulation_value != nil
	{
		testing.expect_value(t, mem.free(simulation_value), mem.Allocator_Error.None);
	}
}

dynamic_body :: proc(shape: simulation.Typed_Index = {}) -> simulation.Body_Description
{
	return {
		pose={orientation=math.quaternion_identity()},
		velocity={linear={1, 0, 0}},
		local_inertia={inverse_inertia_tensor={1, 0, 1, 0, 0, 1}, inverse_mass=1},
		collidable={shape=shape, maximum_speculative_margin=0.5},
		activity={sleep_threshold=0.001, minimum_timestep_count_under_threshold=255},
	};
}

invalid_body_description_bounds :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	_ = shape;
	_ = orientation;
	_ = registry;
	return {}, .Invalid_Description;
}

Integration_Schedule_State :: struct
{
	payload_valid:       simulation.Reference_State,
	saw_dynamic:         simulation.Reference_State,
	saw_kinematic:       simulation.Reference_State,
	saw_masked_lane:     simulation.Reference_State,
	saw_nonzero_position: simulation.Reference_State,
	activation_simulation: ^simulation.Simulation,
	owner_bindings_ready:  simulation.Reference_State,
	custom_step_envelope:  simulation.Reference_State,
	narrow_initialize_status: simulation.Physics_Status,
	activation_sequence:   i32,
	pose_activation_order: i32,
	narrow_activation_order: i32,
	pose_dispose_count:    i32,
	narrow_dispose_count:  i32,
	custom_step_count:     i32,
	prepare_count:       i32,
	integrate_count:     i32,
	prepare_dts:         [3]f32,
	integrations_per_prepare: [3]i32,
	scheduler_count:     i32,
	scheduler_indices:   [4]i32,
	worker_mask:         u64,
	completion_status:   simulation.Physics_Status,
	completion_calls:    i32,
	completion_stage:    simulation.Timestep_Completion_Stage,
}

test_timestep_completion :: proc "contextless" (
	user_context: rawptr, stage: simulation.Timestep_Completion_Stage, dt: f32,
	dispatcher: ^threading.Thread_Dispatcher_Boundary,
) -> simulation.Physics_Status
{
	_ = dt;
	_ = dispatcher;
	state := (^Integration_Schedule_State)(user_context);
	state.completion_calls += 1;
	state.completion_stage = stage;
	return state.completion_status;
}

test_simulation_owner_bindings :: proc "contextless" (
	simulation_value: ^simulation.Simulation,
) -> simulation.Reference_State
{
	if simulation_value == nil || simulation_value.state != .Ready
	{
		return .Missing;
	}
	shapes := simulation.simulation_shape_registry(simulation_value);
	if shapes == nil || shapes.state != .Allocated ||
		simulation_value.bodies.state != .Allocated ||
		simulation_value.statics.state != .Allocated ||
		simulation_value.broad_phase.state != .Ready ||
		simulation_value.solver.state != .Ready ||
		simulation_value.narrow_phase.state != .Ready ||
		simulation_value.integrator.state != .Ready ||
		simulation_value.sleeper.state != .Ready ||
		simulation_value.bodies.shapes != shapes ||
		simulation_value.statics.shapes != shapes ||
		simulation_value.broad_phase.shapes != shapes ||
		simulation_value.broad_phase.bodies != &simulation_value.bodies ||
		simulation_value.broad_phase.statics != &simulation_value.statics ||
		simulation_value.narrow_phase.shapes != shapes ||
		simulation_value.narrow_phase.bodies != &simulation_value.bodies ||
		simulation_value.narrow_phase.statics != &simulation_value.statics ||
		simulation_value.narrow_phase.broad_phase != &simulation_value.broad_phase ||
		simulation_value.narrow_phase.solver != &simulation_value.solver ||
		simulation_value.narrow_phase.awakener != &simulation_value.awakener ||
		simulation_value.integrator.bodies != &simulation_value.bodies ||
		simulation_value.sleeper.bodies != &simulation_value.bodies ||
		simulation_value.sleeper.broad_phase != &simulation_value.broad_phase ||
		simulation_value.sleeper.solver != &simulation_value.solver ||
		simulation_value.sleeper.pair_cache != &simulation_value.narrow_phase.pair_cache ||
		simulation_value.awakener.sleeper != &simulation_value.sleeper
	{
		return .Missing;
	}
	return .Present;
}

test_pose_initialize :: proc "contextless" (
	user_context: rawptr, simulation_value: ^simulation.Simulation,
) -> simulation.Physics_Status
{
	if user_context == nil
	{
		return .Invalid_Argument;
	}
	state := (^Integration_Schedule_State)(user_context);
	state.activation_sequence += 1;
	state.pose_activation_order = state.activation_sequence;
	state.activation_simulation = simulation_value;
	state.owner_bindings_ready = test_simulation_owner_bindings(simulation_value);
	return .Ok;
}

test_narrow_initialize :: proc "contextless" (
	user_context: rawptr, simulation_value: ^simulation.Simulation,
) -> simulation.Physics_Status
{
	if user_context == nil
	{
		return .Invalid_Argument;
	}
	state := (^Integration_Schedule_State)(user_context);
	state.activation_sequence += 1;
	state.narrow_activation_order = state.activation_sequence;
	if state.activation_simulation != simulation_value
	{
		state.owner_bindings_ready = .Missing;
	}
	if test_simulation_owner_bindings(simulation_value) != .Present
	{
		state.owner_bindings_ready = .Missing;
	}
	return state.narrow_initialize_status;
}

test_narrow_allow :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: simulation.Collidable_Reference,
	speculative_margin: ^f32,
) -> simulation.Collision_Testing_State
{
	_, _, _, _, _ = user_context, worker_index, a, b, speculative_margin;
	return .Allow;
}

test_narrow_allow_child :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: simulation.Collidable_Reference,
	child_a, child_b: int,
) -> simulation.Collision_Testing_State
{
	_, _, _, _, _, _ = user_context, worker_index, a, b, child_a, child_b;
	return .Allow;
}

test_narrow_configure :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: simulation.Collidable_Reference,
	manifold: ^simulation.Manifold_Result,
	material: ^simulation.Contact_Material_Properties,
) -> simulation.Collision_Testing_State
{
	_, _, _, _, _ = user_context, worker_index, a, b, manifold;
	material^ = {
		friction_coefficient=1,
		spring_settings=simulation.spring_settings_create(30, 1),
		maximum_recovery_velocity=2,
	};
	return .Allow;
}

test_narrow_configure_child :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: simulation.Collidable_Reference,
	child_a, child_b: int, manifold: ^simulation.Convex_Contact_Manifold,
) -> simulation.Collision_Testing_State
{
	_, _, _, _, _, _, _ =
		user_context, worker_index, a, b, child_a, child_b, manifold;
	return .Allow;
}

test_pose_prepare :: proc "contextless" (user_context: rawptr, dt: f32) -> simulation.Physics_Status
{
	if user_context == nil || dt <= 0
	{
		return .Invalid_Argument;
	}
	state := (^Integration_Schedule_State)(user_context);
	if state.prepare_count < len(state.prepare_dts)
	{
		state.prepare_dts[state.prepare_count] = dt;
	}
	state.prepare_count += 1;
	return .Ok;
}

test_pose_integrate_velocity :: proc "contextless" (
	user_context: rawptr, body_indices: wide.I32x8,
	position: wide.Vector3_Wide, orientation: wide.Quaternion_Wide, inertia: simulation.Body_Inertia_Wide,
	integration_mask: wide.I32x8, worker_index: int, dt: wide.F32x8, velocity: ^simulation.Body_Velocity_Wide,
)
{
	state := (^Integration_Schedule_State)(user_context);
	state.integrate_count += 1;
	if state.prepare_count > 0 && state.prepare_count <= len(state.integrations_per_prepare)
	{
		state.integrations_per_prepare[state.prepare_count - 1] += 1;
	}
	state.worker_mask |= u64(1) << u64(worker_index);
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		body_index := simd.extract(body_indices, lane);
		lane_mask := simd.extract(integration_mask, lane);
		if lane_mask == 0
		{
			state.saw_masked_lane = .Present;
			if body_index != -1
			{
				state.payload_valid = .Missing;
			}
			continue;
		}
		lane_dt := simd.extract(dt, lane);
		if body_index < 0 || lane_dt <= 0
		{
			state.payload_valid = .Missing;
			continue;
		}
		lane_position := wide.vector3_wide_read_slot(position, lane);
		if math.vector3_length_squared(lane_position) > 0
		{
			state.saw_nonzero_position = .Present;
		}
		orientation_length_squared :=
			simd.extract(orientation.x, lane) * simd.extract(orientation.x, lane) +
			simd.extract(orientation.y, lane) * simd.extract(orientation.y, lane) +
			simd.extract(orientation.z, lane) * simd.extract(orientation.z, lane) +
			simd.extract(orientation.w, lane) * simd.extract(orientation.w, lane);
		if orientation_length_squared < 0.99 || orientation_length_squared > 1.01
		{
			state.payload_valid = .Missing;
		}
		inverse_mass := simd.extract(inertia.inverse_mass, lane);
		if inverse_mass == 0
		{
			state.saw_kinematic = .Present;
			continue;
		}
		state.saw_dynamic = .Present;
		linear := wide.vector3_wide_read_slot(velocity.linear, lane);
		linear.y -= 10 * lane_dt;
		linear.z += lane_position.x * lane_dt;
		wide.vector3_wide_write_slot(&velocity.linear, lane, linear);
	}
}

test_pose_dispose :: proc "contextless" (user_context: rawptr)
{
	if user_context != nil
	{
		(^Integration_Schedule_State)(user_context).pose_dispose_count += 1;
	}
}

test_narrow_dispose :: proc "contextless" (user_context: rawptr)
{
	if user_context != nil
	{
		(^Integration_Schedule_State)(user_context).narrow_dispose_count += 1;
	}
}

test_custom_timestep :: proc "contextless" (
	user_context: rawptr, simulation_value: ^simulation.Simulation, dt: f32,
	dispatcher: ^threading.Thread_Dispatcher_Boundary,
) -> simulation.Physics_Status
{
	_ = dispatcher;
	if user_context == nil || simulation_value == nil || !(dt > 0)
	{
		return .Invalid_Argument;
	}
	state := (^Integration_Schedule_State)(user_context);
	state.custom_step_count += 1;
	if simulation_value.state == .Stepping &&
		simulation_value.profiler.trace_count == 0 &&
		simulation_value.profiler.stage_activity[simulation.Simulation_Stage.Timestep] ==
		.Present
	{
		state.custom_step_envelope = .Present;
	}
	else
	{
		state.custom_step_envelope = .Missing;
	}
	return .Ok;
}

test_velocity_iteration_schedule :: proc "contextless" (user_context: rawptr, substep_index: int) -> i32
{
	state := (^Integration_Schedule_State)(user_context);
	if substep_index >= 0 && substep_index < len(state.scheduler_indices)
	{
		state.scheduler_indices[substep_index] = i32(substep_index);
	}
	state.scheduler_count += 1;
	schedule := [4]i32{1, 3, 2, 4};
	if substep_index < 0 || substep_index >= len(schedule)
	{
		return 0;
	}
	return schedule[substep_index];
}

integrate_angular_mode :: proc(
	t: ^testing.T, pool: ^memory.Buffer_Pool, mode: simulation.Angular_Integration_Mode,
) -> simulation.Body_Description
{
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return {};
	}
	defer free_simulation(t, simulation_value);
	description := small_description(pool);
	description.default_pose_context.gravity = {};
	description.solve_description.substep_count = 1;
	if !testing.expect_value(t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok)
	{
		return {};
	}
	defer simulation.simulation_destroy(simulation_value);
	simulation_value.integrator.callbacks.angular_mode = mode;
	body_description := dynamic_body();
	body_description.velocity.linear = {};
	body_description.velocity.angular = {1, 2, 3};
	body_description.local_inertia.inverse_inertia_tensor = {1, 0, 0.5, 0, 0, 0.25};
	body_description.activity.sleep_threshold = -1;
	body, body_status := simulation.simulation_add_body(simulation_value, &body_description);
	if !testing.expect_value(t, body_status, simulation.Physics_Status.Ok)
	{
		return {};
	}
	if !testing.expect_value(t, simulation.simulation_timestep(simulation_value, 0.1), simulation.Physics_Status.Ok)
	{
		return {};
	}
	result, result_status := simulation.bodies_get_description(&simulation_value.bodies, body);
	testing.expect_value(t, result_status, simulation.Physics_Status.Ok);
	return result;
}

@(test)
default_stage_order_substeps_and_kinematics :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer free_simulation(t, simulation_value);
	description := small_description(&pool);
	description.allocation_sizes.workers = 10;
	callback_state := Integration_Schedule_State{payload_valid=.Present};
	failed_simulation := allocate_simulation(t);
	if failed_simulation == nil
	{
		return;
	}
	defer free_simulation(t, failed_simulation);
	failed_state := Integration_Schedule_State{
		payload_valid=.Present,
		narrow_initialize_status=.Invalid_Description,
	};
	failed_description := small_description(&pool);
	failed_description.pose_callbacks = {
		initialize=test_pose_initialize,
		prepare_for_integration=test_pose_prepare,
		integrate_velocity=test_pose_integrate_velocity,
		dispose=test_pose_dispose,
		user_context=&failed_state,
	};
	failed_description.use_default_pose = .Missing;
	failed_description.narrow_callbacks = {
		initialize=test_narrow_initialize,
		allow=test_narrow_allow,
		allow_child=test_narrow_allow_child,
		configure=test_narrow_configure,
		configure_child=test_narrow_configure_child,
		dispose=test_narrow_dispose,
		user_context=&failed_state,
	};
	failed_description.use_default_narrow = .Missing;
	testing.expect_value(
		t, simulation.simulation_create(
		failed_simulation, &failed_description,
	).status,
		simulation.Physics_Status.Invalid_Description,
	);
	testing.expect_value(t, failed_state.activation_simulation, failed_simulation);
	testing.expect_value(
		t, failed_state.owner_bindings_ready,
		simulation.Reference_State.Present,
	);
	testing.expect_value(t, failed_state.pose_activation_order, i32(1));
	testing.expect_value(t, failed_state.narrow_activation_order, i32(2));
	testing.expect_value(t, failed_state.pose_dispose_count, i32(1));
	testing.expect_value(t, failed_state.narrow_dispose_count, i32(0));
	testing.expect_value(
		t, failed_simulation.state,
		simulation.Simulation_State.Uninitialized,
	);
	description.pose_callbacks = {
		initialize=test_pose_initialize,
		prepare_for_integration=test_pose_prepare,
		integrate_velocity=test_pose_integrate_velocity,
		dispose=test_pose_dispose,
		angular_mode=.Nonconserving,
		allow_substeps_for_unconstrained=.Enabled,
		integrate_kinematic_velocity=.Enabled,
		user_context=&callback_state,
	};
	description.use_default_pose = .Missing;
	description.narrow_callbacks = {
		initialize=test_narrow_initialize,
		allow=test_narrow_allow,
		allow_child=test_narrow_allow_child,
		configure=test_narrow_configure,
		configure_child=test_narrow_configure_child,
		dispose=test_narrow_dispose,
		user_context=&callback_state,
	};
	description.use_default_narrow = .Missing;
	description.solve_description.velocity_iteration_scheduler = test_velocity_iteration_schedule;
	description.solve_description.scheduler_context = &callback_state;
	description.solve_description.fallback_batch_threshold = 2;
	testing.expect_value(t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok);
	defer simulation.simulation_destroy(simulation_value);
	testing.expect_value(t, callback_state.activation_simulation, simulation_value);
	testing.expect_value(
		t, callback_state.owner_bindings_ready,
		simulation.Reference_State.Present,
	);
	testing.expect_value(t, callback_state.pose_activation_order, i32(1));
	testing.expect_value(t, callback_state.narrow_activation_order, i32(2));
	body_description := dynamic_body();
	body, status := simulation.simulation_add_body(simulation_value, &body_description);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	kinematic_description := dynamic_body();
	kinematic_description.pose.position = {0, 2, 0};
	kinematic_description.local_inertia = {};
	kinematic, kinematic_status := simulation.simulation_add_body(simulation_value, &kinematic_description);
	testing.expect_value(t, kinematic_status, simulation.Physics_Status.Ok);
	extra_handles: [3]simulation.Body_Handle;
	for index in 0 ..< len(extra_handles)
	{
		extra_description := dynamic_body();
		extra_description.pose.position = {f32(index + 1) * 2, f32(index & 1), 0};
		extra_description.velocity = {};
		extra_handles[index], status = simulation.simulation_add_body(simulation_value, &extra_description);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
	}
	connected := [4]simulation.Body_Handle{body, kinematic, {}, {}};
	ball_socket := simulation.Ball_Socket{
		spring_settings={angular_frequency=10, twice_damping_ratio=2},
	};
	_, constraint_status := simulation.simulation_add_constraint(simulation_value, &connected, &ball_socket);
	testing.expect_value(t, constraint_status, simulation.Physics_Status.Ok);
	connected[1] = extra_handles[0];
	_, constraint_status = simulation.simulation_add_constraint(simulation_value, &connected, &ball_socket);
	testing.expect_value(t, constraint_status, simulation.Physics_Status.Ok);
	connected[1] = extra_handles[1];
	_, constraint_status = simulation.simulation_add_constraint(simulation_value, &connected, &ball_socket);
	testing.expect_value(t, constraint_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation_value.solver.active_set.batch_count, i32(3));
	dispatcher: threading.Thread_Dispatcher;
	if !testing.expect_value(
		t, threading.thread_dispatcher_initialize(&dispatcher, 10), threading.Threading_Status.Ok,
	)
	{
		return;
	}
	defer testing.expect_value(
		t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok,
	);
	dispatcher_boundary := threading.thread_dispatcher_boundary(&dispatcher);
	testing.expect_value(
		t, simulation.simulation_timestep(simulation_value, 0.1, dispatcher_boundary),
		simulation.Physics_Status.Ok,
	);
	expected_stages := [12]simulation.Simulation_Stage{
		.Sleep, .Slept_Callback, .Predict_Bounding_Boxes, .Before_Collision_Callback,
		.Broad_Phase, .Collision_Detection, .Collisions_Detected_Callback, .Solve,
		.Constraints_Solved_Callback, .Incrementally_Optimize, .Cleanup, .Timestep,
	};
	testing.expect_value(t, simulation_value.profiler.trace_count, len(expected_stages));
	for index in 0 ..< len(expected_stages)
	{
		testing.expect_value(t, simulation_value.profiler.trace[index], expected_stages[index]);
	}
	body_result, body_result_status := simulation.bodies_get_description(&simulation_value.bodies, body);
	testing.expect_value(t, body_result_status, simulation.Physics_Status.Ok);
	testing.expect(t, core_math.abs(body_result.velocity.linear.x - 3.5255663) < 2e-5);
	testing.expect(t, core_math.abs(body_result.velocity.linear.y - 4.563339) < 2e-5);
	testing.expect(t, core_math.abs(body_result.velocity.linear.z - 0.08822714) < 2e-5);
	testing.expect(t, core_math.abs(body_result.pose.position.x - 0.4523896) < 2e-5);
	testing.expect(t, core_math.abs(body_result.pose.position.y - 0.39503932) < 2e-5);
	testing.expect(t, core_math.abs(body_result.pose.position.z - 0.0056162775) < 2e-5);
	testing.expect_value(t, callback_state.payload_valid, simulation.Reference_State.Present);
	testing.expect_value(t, callback_state.saw_dynamic, simulation.Reference_State.Present);
	testing.expect_value(t, callback_state.saw_kinematic, simulation.Reference_State.Present);
	testing.expect_value(t, callback_state.saw_masked_lane, simulation.Reference_State.Present);
	testing.expect_value(t, callback_state.saw_nonzero_position, simulation.Reference_State.Present);
	testing.expect_value(t, callback_state.prepare_count, i32(3));
	expected_prepare_dts := [3]f32{0.1, 0.025, 0.025};
	expected_integration_counts := [3]i32{1, 16, 4};
	for index in 0 ..< len(expected_prepare_dts)
	{
		testing.expect(t, core_math.abs(callback_state.prepare_dts[index] - expected_prepare_dts[index]) < 1e-7);
		testing.expect_value(t, callback_state.integrations_per_prepare[index], expected_integration_counts[index]);
	}
	testing.expect_value(t, callback_state.scheduler_count, i32(4));
	for index in 0 ..< len(callback_state.scheduler_indices)
	{
		testing.expect_value(t, callback_state.scheduler_indices[index], i32(index));
	}
	testing.expect_value(t, callback_state.worker_mask, u64(1));
	kinematic_result, kinematic_result_status := simulation.bodies_get_description(&simulation_value.bodies, kinematic);
	testing.expect_value(t, kinematic_result_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, kinematic_result.pose.position.x, f32(0.1));
	testing.expect_value(t, kinematic_result.pose.position.y, f32(2));
	simulation_value.integrator.callbacks.allow_substeps_for_unconstrained = .Disabled;
	callback_state.prepare_count = 0;
	callback_state.integrate_count = 0;
	callback_state.prepare_dts = {};
	callback_state.integrations_per_prepare = {};
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 0.1), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback_state.prepare_count, i32(3));
	expected_prepare_dts = {0.1, 0.025, 0.1};
	expected_integration_counts = {1, 16, 1};
	for index in 0 ..< len(expected_prepare_dts)
	{
		testing.expect(t, core_math.abs(callback_state.prepare_dts[index] - expected_prepare_dts[index]) < 1e-7);
		testing.expect_value(t, callback_state.integrations_per_prepare[index], expected_integration_counts[index]);
	}
	default_timestepper := simulation_value.timestepper;
	callback_state.completion_status = .Capacity_Missing;
	callback_state.completion_calls = 0;
	simulation_value.timestep_callbacks = {
		stage_completed=test_timestep_completion,
		user_context=&callback_state,
	};
	step_index_before_stage_error := simulation_value.step_index;
	testing.expect_value(
		t, simulation.simulation_timestep(simulation_value, 0.1, dispatcher_boundary),
		simulation.Physics_Status.Capacity_Missing,
	);
	testing.expect_value(t, callback_state.completion_calls, i32(1));
	testing.expect_value(
		t, callback_state.completion_stage,
		simulation.Timestep_Completion_Stage.Slept,
	);
	testing.expect_value(t, simulation_value.step_index, step_index_before_stage_error);
	testing.expect_value(t, dispatcher_boundary.unmanaged_context, rawptr(nil));
	session := threading.thread_dispatcher_session_pointer(&dispatcher);
	testing.expect_value(
		t,
		threading.Thread_Dispatcher_Session_Lifecycle(sync.atomic_load_explicit(
		&session.lifecycle, .Acquire,
	)),
		threading.Thread_Dispatcher_Session_Lifecycle.Inactive,
	);
	simulation_value.timestep_callbacks = {};
	testing.expect_value(
		t, simulation.simulation_timestep(simulation_value, 0.1, dispatcher_boundary),
		simulation.Physics_Status.Ok,
	);
	step_index_before_busy_entry := simulation_value.step_index;
	callback_state.completion_status = .Ok;
	callback_state.completion_calls = 0;
	simulation_value.timestep_callbacks = {
		stage_completed=test_timestep_completion,
		user_context=&callback_state,
	};
	sync.atomic_store_explicit(
		&dispatcher.dispatch_state, u32(threading.Dispatch_State.Running), .Release,
	);
	testing.expect_value(
		t, simulation.simulation_timestep(simulation_value, 0.1, dispatcher_boundary),
		simulation.Physics_Status.Invalid_Argument,
	);
	sync.atomic_store_explicit(
		&dispatcher.dispatch_state, u32(threading.Dispatch_State.Idle), .Release,
	);
	testing.expect_value(t, simulation_value.step_index, step_index_before_busy_entry);
	testing.expect_value(t, callback_state.completion_calls, i32(0));
	testing.expect_value(t, simulation_value.state, simulation.Simulation_State.Ready);
	sync.atomic_store_explicit(
		&dispatcher.lifecycle, u32(threading.Dispatcher_Lifecycle.Shutting_Down), .Release,
	);
	testing.expect_value(
		t, simulation.simulation_timestep(simulation_value, 0.1, dispatcher_boundary),
		simulation.Physics_Status.Invalid_Argument,
	);
	sync.atomic_store_explicit(
		&dispatcher.lifecycle, u32(threading.Dispatcher_Lifecycle.Ready), .Release,
	);
	testing.expect_value(t, simulation_value.step_index, step_index_before_busy_entry);
	testing.expect_value(t, callback_state.completion_calls, i32(0));
	testing.expect_value(t, simulation_value.state, simulation.Simulation_State.Ready);
	testing.expect_value(
		t, simulation.simulation_timestep(simulation_value, 0.1, dispatcher_boundary),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, simulation_value.step_index, step_index_before_busy_entry + 1);
	testing.expect(t, callback_state.completion_calls > 0);
	simulation_value.timestep_callbacks = {};
	simulation_value.timestepper = {
		step=test_custom_timestep,
		user_context=&callback_state,
	};
	invalid_dispatcher := threading.Thread_Dispatcher_Boundary{worker_count=1};
	testing.expect_value(
		t, simulation.simulation_timestep(simulation_value, 0),
		simulation.Physics_Status.Invalid_Argument,
	);
	testing.expect_value(
		t, simulation.simulation_timestep(
		simulation_value, 0.1, &invalid_dispatcher,
	),
		simulation.Physics_Status.Invalid_Argument,
	);
	testing.expect_value(t, callback_state.custom_step_count, i32(0));
	testing.expect_value(
		t, simulation.simulation_timestep(simulation_value, 0.1, dispatcher_boundary),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, callback_state.custom_step_count, i32(1));
	testing.expect_value(
		t, callback_state.custom_step_envelope,
		simulation.Reference_State.Present,
	);
	testing.expect_value(t, simulation_value.profiler.trace_count, 1);
	testing.expect_value(
		t, simulation_value.profiler.trace[0],
		simulation.Simulation_Stage.Timestep,
	);
	trace_count_before_clear := simulation_value.profiler.trace_count;
	trace_before_clear := simulation_value.profiler.trace[0];
	timestep_count_before_clear :=
		simulation_value.profiler.stage_counts[simulation.Simulation_Stage.Timestep];
	timestep_duration_before_clear :=
		simulation_value.profiler.stage_durations_nanoseconds[
		simulation.Simulation_Stage.Timestep
	];
	testing.expect_value(
		t, simulation.simulation_clear(simulation_value),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, simulation_value.profiler.trace_count, trace_count_before_clear,
	);
	testing.expect_value(t, simulation_value.profiler.trace[0], trace_before_clear);
	testing.expect_value(
		t,
		simulation_value.profiler.stage_counts[
		simulation.Simulation_Stage.Timestep
	],
		timestep_count_before_clear,
	);
	testing.expect_value(
		t,
		simulation_value.profiler.stage_durations_nanoseconds[
		simulation.Simulation_Stage.Timestep
	],
		timestep_duration_before_clear,
	);
	simulation_value.timestepper = default_timestepper;
	callback_state.completion_calls = 0;
	simulation_value.timestep_callbacks = {
		stage_completed=test_timestep_completion,
		user_context=&callback_state,
	};
	empty_step_index: u64 = simulation_value.step_index;
	sync.atomic_store_explicit(&dispatcher.dispatch_state, u32(threading.Dispatch_State.Running), .Release);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 0.1, dispatcher_boundary), simulation.Physics_Status.Invalid_Argument);
	testing.expect_value(t, callback_state.completion_calls, i32(0));
	testing.expect_value(t, simulation_value.step_index, empty_step_index);
	testing.expect_value(t, simulation_value.state, simulation.Simulation_State.Ready);
	sync.atomic_store_explicit(&dispatcher.dispatch_state, u32(threading.Dispatch_State.Idle), .Release);
	sync.atomic_store_explicit(&dispatcher.lifecycle, u32(threading.Dispatcher_Lifecycle.Shutting_Down), .Release);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 0.1, dispatcher_boundary), simulation.Physics_Status.Invalid_Argument);
	testing.expect_value(t, callback_state.completion_calls, i32(0));
	testing.expect_value(t, simulation_value.step_index, empty_step_index);
	testing.expect_value(t, simulation_value.state, simulation.Simulation_State.Ready);
	sync.atomic_store_explicit(&dispatcher.lifecycle, u32(threading.Dispatcher_Lifecycle.Ready), .Release);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 0.1, dispatcher_boundary), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation_value.step_index, empty_step_index + 1);
	testing.expect(t, callback_state.completion_calls > 0);
	testing.expect_value(t, simulation_value.state, simulation.Simulation_State.Ready);
	testing.expect_value(t, sync.atomic_load_explicit(&dispatcher.dispatch_state, .Acquire), u32(threading.Dispatch_State.Idle));
}

@(test)
simulation_queries_forward_to_phase_four_collectors :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer free_simulation(t, simulation_value);
	description := small_description(&pool);
	description.default_pose_context.gravity = {};
	testing.expect_value(t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok);
	defer simulation.simulation_destroy(simulation_value);
	sphere := simulation.Sphere{radius=1};
	shape, shape_status := simulation.shape_registry_add(&simulation_value.shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	body_description := dynamic_body(shape);
	body_description.velocity = {};
	body, body_status := simulation.simulation_add_body(simulation_value, &body_description);
	testing.expect_value(t, body_status, simulation.Physics_Status.Ok);
	static_description := simulation.Static_Description{
		pose={orientation=math.quaternion_identity(), position={4, 0, 0}}, shape=shape,
	};
	static_handle, static_status := simulation.simulation_add_static(simulation_value, &static_description);
	testing.expect_value(t, static_status, simulation.Physics_Status.Ok);
	ray_hits: [8]simulation.Ray_Query_Hit;
	ray_collector: simulation.Ray_Query_Collector;
	testing.expect_value(
		t, simulation.ray_query_collector_initialize(
		&ray_collector,
		{memory=&ray_hits[0], length=i32(len(ray_hits)), id=-1},
		.All
	),
		simulation.Physics_Status.Ok,
	);
	ray := simulation.Tree_Ray{origin={-5, 0, 0}, direction={1, 0, 0}, maximum_t=20};
	testing.expect_value(
		t,
		simulation.simulation_ray_query(simulation_value, ray, &ray_collector, &pool),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(t, ray_collector.count, 2);
	volume_hits: [8]simulation.Volume_Query_Hit;
	volume_collector := simulation.Volume_Query_Collector{hits={
			memory=&volume_hits[0],
			length=i32(len(volume_hits)),
			id=-1,
	}};
	volume := math.Bounding_Box{min={-2, -2, -2}, max={6, 2, 2}};
	testing.expect_value(
		t,
		simulation.simulation_volume_query(simulation_value, volume, &volume_collector, &pool),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(t, volume_collector.count, 2);
	overlap_hits: [8]simulation.Overlap_Query_Hit;
	overlap_collector := simulation.Overlap_Query_Collector{hits={
			memory=&overlap_hits[0],
			length=i32(len(overlap_hits)),
			id=-1,
	}};
	testing.expect_value(
		t, simulation.simulation_overlap_query(
		simulation_value, shape, {orientation=math.quaternion_identity()}, &overlap_collector, &pool,
	),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, overlap_collector.count, 1);
	sweep_hits: [8]simulation.Sweep_Query_Hit;
	sweep_callback_count: i32;
	sweep_collector := simulation.Sweep_Query_Collector{
		hits={memory=&sweep_hits[0], length=i32(len(sweep_hits)), id=-1},
		mode=.All,
		callbacks={
			hit=proc "contextless" (
				user_context: rawptr, hit: ^simulation.Sweep_Query_Hit, maximum_t: ^f32,
			) -> simulation.Physics_Status
			{
				callback_count := (^i32)(user_context);
				if callback_count == nil || hit == nil || maximum_t == nil
				{
					return .Invalid_Argument;
				}
				callback_count^ += 1;
				maximum_t^ = min(maximum_t^, hit.sweep.t1);
				return .Ok;
			},
			user_context=&sweep_callback_count,
		},
	};
	testing.expect_value(
		t, simulation.simulation_sweep_query(
		simulation_value, shape, {orientation=math.quaternion_identity(), position={-4, 0, 0}},
		{linear={1, 0, 0}}, 10, 1e-4, 1e-4, 32, &sweep_collector,
		&pool,
	), simulation.Physics_Status.Ok,
	);
	active_reference, active_reference_status := simulation.collidable_reference_body(.Dynamic, body);
	static_reference, static_reference_status := simulation.collidable_reference_static(static_handle);
	testing.expect_value(t, active_reference_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, static_reference_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, sweep_callback_count, i32(1));
	testing.expect_value(t, sweep_collector.count, 1);
	testing.expect_value(t, sweep_collector.hits.memory[0].target_id, i32(active_reference.packed));
	testing.expect(t, sweep_collector.hits.memory[0].target_id != i32(static_reference.packed));

	triangles := [2]simulation.Triangle{
		{{0, -2, -2}, {0, 2, -2}, {0, 2, 2}},
		{{0, -2, -2}, {0, 2, 2}, {0, -2, 2}},
	};
	mesh: simulation.Mesh;
	testing.expect_value(t, simulation.mesh_create(
		&mesh, &triangles[0], len(triangles), {1, 1, 1}, &pool,
	), simulation.Physics_Status.Ok);
	mesh_shape, mesh_shape_status := simulation.shape_registry_add(
		&simulation_value.shapes, simulation.MESH_TYPE_ID, &mesh,
	);
	testing.expect_value(t, mesh_shape_status, simulation.Physics_Status.Ok);
	unsupported_static, unsupported_static_status := simulation.simulation_add_static(
		simulation_value, &simulation.Static_Description{
			pose={orientation=math.quaternion_identity(), position={1, 0, 0}},
			shape=mesh_shape,
		},
	);
	testing.expect_value(t, unsupported_static_status, simulation.Physics_Status.Ok);
	all_sweep_hits: [8]simulation.Sweep_Query_Hit;
	all_sweep_collector := simulation.Sweep_Query_Collector{
		hits={memory=&all_sweep_hits[0], length=i32(len(all_sweep_hits)), id=-1},
		mode=.All,
	};
	testing.expect_value(t, simulation.simulation_sweep_query(
		simulation_value, mesh_shape,
		{orientation=math.quaternion_identity(), position={-4, 0, 0}},
		{linear={1, 0, 0}}, 10, 1e-4, 1e-4, 32, &all_sweep_collector, &pool,
	), simulation.Physics_Status.Ok);
	unsupported_reference, unsupported_reference_status := simulation.collidable_reference_static(
		unsupported_static,
	);
	testing.expect_value(t, unsupported_reference_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, all_sweep_collector.count, 2);
	supported_mask: u8;
	for hit_index in 0 ..< all_sweep_collector.count
	{
		target_id := all_sweep_collector.hits.memory[hit_index].target_id;
		testing.expect(t, target_id != i32(unsupported_reference.packed));
		if target_id == i32(active_reference.packed)
		{
			supported_mask |= 1;
		}
		if target_id == i32(static_reference.packed)
		{
			supported_mask |= 2;
		}
	}
	testing.expect_value(t, supported_mask, u8(3));
}

@(test)
continuous_body_uses_sweep_continuation_before_solve :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer free_simulation(t, simulation_value);
	description := small_description(&pool);
	description.default_pose_context.gravity = {};
	description.solve_description.substep_count = 1;
	testing.expect_value(t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok);
	defer simulation.simulation_destroy(simulation_value);
	stored_material := simulation.Contact_Material_Properties{
		friction_coefficient=1,
		spring_settings=simulation.spring_settings_create(30, 1),
		maximum_recovery_velocity=2,
	};
	testing.expect_value(
		t, simulation.narrow_phase_bind_default_stored_completion(
		&simulation_value.narrow_phase, stored_material,
	),
		simulation.Physics_Status.Ok,
	);
	box := simulation.Box{0.75, 1, 0.35};
	shape, shape_status := simulation.shape_registry_add(&simulation_value.shapes, simulation.BOX_TYPE_ID, &box);
	testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	body_description := dynamic_body(shape);
	body_description.pose.position = {-5, 0, 0};
	body_description.velocity.linear = {20, 0, 0};
	body_description.velocity.angular = {0, 3, 0};
	body_description.collidable.continuity = simulation.continuous_detection_continuous(1e-4, 1e-4);
	body_description.collidable.maximum_speculative_margin = 0.1;
	body, body_status := simulation.simulation_add_body(simulation_value, &body_description);
	testing.expect_value(t, body_status, simulation.Physics_Status.Ok);
	static_description := simulation.Static_Description{pose={orientation=math.quaternion_identity()}, shape=shape};
	_, static_status := simulation.simulation_add_static(simulation_value, &static_description);
	testing.expect_value(t, static_status, simulation.Physics_Status.Ok);
	predecessor_simulation := allocate_simulation(t);
	if predecessor_simulation == nil
	{
		return;
	}
	defer free_simulation(t, predecessor_simulation);
	predecessor_description := small_description(&pool);
	predecessor_description.default_pose_context.gravity = {};
	predecessor_description.solve_description.substep_count = 1;
	testing.expect_value(
		t, simulation.simulation_create(
		predecessor_simulation, &predecessor_description,
	).status,
		simulation.Physics_Status.Ok,
	);
	defer simulation.simulation_destroy(predecessor_simulation);
	testing.expect_value(
		t, simulation.narrow_phase_bind_default_stored_completion(
		&predecessor_simulation.narrow_phase, stored_material,
	),
		simulation.Physics_Status.Ok,
	);
	predecessor_shape, predecessor_shape_status := simulation.shape_registry_add(
		&predecessor_simulation.shapes, simulation.BOX_TYPE_ID, &box,
	);
	testing.expect_value(t, predecessor_shape_status, simulation.Physics_Status.Ok);
	unused_capsule := simulation.Capsule{radius=0.125, half_length=0.125};
	_, unused_capsule_status := simulation.shape_registry_add(
		&predecessor_simulation.shapes, simulation.CAPSULE_TYPE_ID, &unused_capsule,
	);
	testing.expect_value(t, unused_capsule_status, simulation.Physics_Status.Ok);
	predecessor_body_description := body_description;
	predecessor_body_description.collidable.shape = predecessor_shape;
	_, predecessor_body_status := simulation.simulation_add_body(
		predecessor_simulation, &predecessor_body_description,
	);
	testing.expect_value(t, predecessor_body_status, simulation.Physics_Status.Ok);
	predecessor_static_description := static_description;
	predecessor_static_description.shape = predecessor_shape;
	_, predecessor_static_status := simulation.simulation_add_static(
		predecessor_simulation, &predecessor_static_description,
	);
	testing.expect_value(t, predecessor_static_status, simulation.Physics_Status.Ok);
	direct_status := simulation.simulation_timestep(simulation_value, 0.5);
	predecessor_status := simulation.simulation_timestep(predecessor_simulation, 0.5);
	testing.expect_value(t, direct_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, predecessor_status, direct_status);
	testing.expect_value(
		t, simulation.narrow_phase_collision_route_state(
		&simulation_value.narrow_phase, 1,
	),
		simulation.Narrow_Phase_Collision_Route.Box_Direct,
	);
	testing.expect_value(
		t, simulation.narrow_phase_collision_route_state(
		&predecessor_simulation.narrow_phase, 1,
	),
		simulation.Narrow_Phase_Collision_Route.Predecessor,
	);
	continuation := simulation_value.narrow_phase.continuations.memory[0];
	testing.expect_value(
		t, simulation.narrow_phase_box_sphere_route_state(
		&predecessor_simulation.narrow_phase, 1,
	),
		simulation.Narrow_Phase_Collision_Route.Predecessor,
	);
	predecessor_continuation := predecessor_simulation.narrow_phase.continuations.memory[0];
	testing.expect_value(t, continuation, predecessor_continuation);
	testing.expect_value(t, continuation.kind, simulation.Narrow_Phase_Continuation_Type.Continuous);
	testing.expect(t, continuation.t > 0 && continuation.t < 0.5);
	testing.expect_value(t, continuation.relative_linear_velocity.x, f32(-20));
	testing.expect_value(t, continuation.angular_a.y, f32(3));
	testing.expect_value(
		t, predecessor_simulation.narrow_phase.results.memory[0].state,
		simulation.Narrow_Phase_Result_State.Accepted,
	);
	sampled_pose := simulation.sweep_pose_at(body_description.pose, body_description.velocity, continuation.t);
	testing.expect(t, core_math.abs(sampled_pose.orientation.y) > 1e-4);
	raw_shape, _, raw_shape_status := simulation.shape_registry_resolve(&simulation_value.shapes, shape);
	testing.expect_value(t, raw_shape_status, simulation.Physics_Status.Ok);
	raw_manifold, raw_manifold_status := simulation.collision_task_registry_test_convex(
		&simulation_value.collision_tasks, simulation.BOX_TYPE_ID, simulation.BOX_TYPE_ID,
		raw_shape, raw_shape, sampled_pose, static_description.pose, 0.1, &simulation_value.shapes,
	);
	testing.expect_value(t, raw_manifold_status, simulation.Physics_Status.Ok);
	completed := predecessor_simulation.narrow_phase.results.memory[0].manifold.convex;
	if !testing.expect_value(t, completed.count, raw_manifold.count)
	{
		return;
	}
	for contact_index in 0 ..< int(completed.count)
	{
		contact := raw_manifold.contacts[contact_index];
		angular_a := math.vector3_cross(continuation.angular_a, contact.offset);
		contact_velocity := math.vector3_subtract(continuation.relative_linear_velocity, angular_a);
		expected_depth := contact.depth - math.vector3_dot(contact_velocity, raw_manifold.normal) * continuation.t;
		testing.expect(t, core_math.abs(completed.contacts[contact_index].depth - expected_depth) < 2e-4);
	}
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 1);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(1));
	testing.expect_value(
		t, predecessor_simulation.narrow_phase.pair_cache.mapping.count,
		simulation_value.narrow_phase.pair_cache.mapping.count,
	);
	testing.expect_value(
		t, predecessor_simulation.solver.active_set.constraint_count,
		simulation_value.solver.active_set.constraint_count,
	);
	direct_handle := simulation_value.narrow_phase.pair_cache.mapping.values.memory[0].constraint_handle;
	predecessor_handle := predecessor_simulation.narrow_phase.pair_cache.mapping.values.memory[0].constraint_handle;
	direct_view: simulation.Contact_Constraint_Data_View;
	predecessor_view: simulation.Contact_Constraint_Data_View;
	capture_view := proc "contextless" (
		user_context: rawptr, view: ^simulation.Contact_Constraint_Data_View,
	)
	{
		(^simulation.Contact_Constraint_Data_View)(user_context)^ = view^;
	};
	testing.expect_value(
		t, simulation.narrow_phase_try_extract_solver_contact_data(
		&simulation_value.narrow_phase, direct_handle, capture_view, &direct_view,
	),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, simulation.narrow_phase_try_extract_solver_contact_data(
		&predecessor_simulation.narrow_phase, predecessor_handle,
		capture_view, &predecessor_view,
	),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, direct_view, predecessor_view);
	body_result, body_result_status := simulation.bodies_get_description(&simulation_value.bodies, body);
	testing.expect_value(t, body_result_status, simulation.Physics_Status.Ok);
	testing.expect(t, body_result.pose.position.x < 0);
	rotating_simulation := allocate_simulation(t);
	if rotating_simulation == nil
	{
		return;
	}
	defer free_simulation(t, rotating_simulation);
	rotating_description := small_description(&pool);
	rotating_description.default_pose_context.gravity = {};
	rotating_description.solve_description.substep_count = 1;
	testing.expect_value(
		t, simulation.simulation_create(rotating_simulation, &rotating_description).status, simulation.Physics_Status.Ok,
	);
	defer simulation.simulation_destroy(rotating_simulation);
	rotating_box := simulation.Box{half_width=2, half_height=0.1, half_length=0.1};
	rotating_shape, rotating_shape_status := simulation.shape_registry_add(
		&rotating_simulation.shapes, simulation.BOX_TYPE_ID, &rotating_box,
	);
	testing.expect_value(t, rotating_shape_status, simulation.Physics_Status.Ok);
	target_sphere := simulation.Sphere{radius=0.2};
	target_shape, target_shape_status := simulation.shape_registry_add(
		&rotating_simulation.shapes, simulation.SPHERE_TYPE_ID, &target_sphere,
	);
	testing.expect_value(t, target_shape_status, simulation.Physics_Status.Ok);
	rotating_body_description := dynamic_body(rotating_shape);
	rotating_body_description.velocity.linear = {};
	rotating_body_description.velocity.angular = {0, 0, f32(core_math.PI)};
	rotating_body_description.collidable.continuity = simulation.continuous_detection_continuous(1e-4, 1e-4);
	rotating_body_description.collidable.maximum_speculative_margin = 0.05;
	_, rotating_body_status := simulation.simulation_add_body(rotating_simulation, &rotating_body_description);
	testing.expect_value(t, rotating_body_status, simulation.Physics_Status.Ok);
	rotating_static := simulation.Static_Description{
		pose={orientation=math.quaternion_identity(), position={0, 1.5, 0}}, shape=target_shape,
	};
	_, rotating_static_status := simulation.simulation_add_static(rotating_simulation, &rotating_static);
	testing.expect_value(t, rotating_static_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.simulation_timestep(rotating_simulation, 0.5), simulation.Physics_Status.Ok);
	testing.expect_value(
		t, rotating_simulation.narrow_phase.continuations.memory[0].kind,
		simulation.Narrow_Phase_Continuation_Type.Continuous,
	);
	testing.expect_value(
		t, rotating_simulation.narrow_phase.results.memory[0].state, simulation.Narrow_Phase_Result_State.Accepted,
	);
}

@(test)
angular_integration_modes_preserve_their_distinct_contracts :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	nonconserving := integrate_angular_mode(t, &pool, .Nonconserving);
	momentum := integrate_angular_mode(t, &pool, .Conserve_Momentum);
	gyroscopic := integrate_angular_mode(t, &pool, .Conserve_Momentum_With_Gyroscopic_Torque);
	testing.expect(t, core_math.abs(nonconserving.velocity.angular.x - 1) < 1e-6);
	testing.expect(t, core_math.abs(nonconserving.velocity.angular.y - 2) < 1e-6);
	testing.expect(t, core_math.abs(nonconserving.velocity.angular.z - 3) < 1e-6);
	momentum_delta := math.vector3_length(math.vector3_subtract(
		momentum.velocity.angular,
		nonconserving.velocity.angular
	));
	gyroscopic_delta := math.vector3_length(math.vector3_subtract(
		gyroscopic.velocity.angular,
		momentum.velocity.angular
	));
	testing.expect(t, momentum_delta > 1e-4);
	testing.expect(t, gyroscopic_delta > 1e-4);
	testing.expect_value(
		t,
		simulation.pose_integrator_finite_vector3(momentum.velocity.angular),
		simulation.Reference_State.Present
	);
	testing.expect_value(
		t,
		simulation.pose_integrator_finite_vector3(gyroscopic.velocity.angular),
		simulation.Reference_State.Present
	);
	initial_inverse := math.Symmetric3x3{1, 0, 0.5, 0, 0, 0.25};
	initial_momentum := math.symmetric3x3_transform({1, 2, 3}, math.symmetric3x3_invert(initial_inverse));
	final_rotation := math.matrix3x3_from_quaternion(momentum.pose.orientation);
	final_inverse := math.symmetric3x3_rotation_sandwich(final_rotation, initial_inverse);
	final_momentum := math.symmetric3x3_transform(momentum.velocity.angular, math.symmetric3x3_invert(final_inverse));
	testing.expect(t, math.vector3_length(math.vector3_subtract(final_momentum, initial_momentum)) < 2e-4);
}

@(test)
body_shape_transitions_keep_broad_phase_membership_consistent :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	prepared_shapes: simulation.Shape_Registry;
	testing.expect_value(
		t, simulation.shape_registry_initialize(&prepared_shapes, 8, &pool),
		simulation.Physics_Status.Ok,
	);
	sphere := simulation.Sphere{radius=0.5};
	shape, shape_status := simulation.shape_registry_add(
		&prepared_shapes, simulation.SPHERE_TYPE_ID, &sphere,
	);
	testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	other_pool: memory.Buffer_Pool;
	testing.expect_value(
		t, memory.buffer_pool_initialize(&other_pool, 256),
		memory.Memory_Status.Ok,
	);
	defer memory.buffer_pool_dispose(&other_pool);
	failed_simulation := allocate_simulation(t);
	if failed_simulation == nil
	{
		return;
	}
	defer free_simulation(t, failed_simulation);
	create_failure_description := small_description(&other_pool);
	create_failure_description.shape_registry = &prepared_shapes;
	testing.expect_value(
		t, simulation.simulation_create(
		failed_simulation, &create_failure_description,
	).status,
		simulation.Physics_Status.Invalid_Description,
	);
	testing.expect_value(
		t, prepared_shapes.state, simulation.Body_Set_State.Allocated,
	);
	_, _, resolve_status := simulation.shape_registry_resolve(
		&prepared_shapes, shape,
	);
	testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer free_simulation(t, simulation_value);
	description := small_description(&pool);
	description.default_pose_context.gravity = {};
	description.allocation_sizes.bodies = 1;
	description.shape_registry = &prepared_shapes;
	testing.expect_value(t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok);
	shapes := simulation.simulation_shape_registry(simulation_value);
	testing.expect_value(t, shapes, &prepared_shapes);
	resident_description := dynamic_body(shape);
	resident_description.pose.position = {-4, 0, 0};
	resident_description.velocity = {};
	resident, resident_status := simulation.simulation_add_body(
		simulation_value, &resident_description,
	);
	testing.expect_value(t, resident_status, simulation.Physics_Status.Ok);
	query_hits: [4]simulation.Ray_Query_Hit;
	query_collector: simulation.Ray_Query_Collector;
	testing.expect_value(
		t, simulation.ray_query_collector_initialize(
		&query_collector,
		{memory=&query_hits[0], length=i32(len(query_hits)), id=-1},
		.All,
	),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, simulation.simulation_ray_query(
		simulation_value,
		{origin={-6, 0, 0}, direction={1, 0, 0}, maximum_t=4},
		&query_collector, &pool,
	),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, query_collector.count, 1);
	resident_reference, resident_reference_status :=
		simulation.collidable_reference_body(.Dynamic, resident);
	testing.expect_value(
		t, resident_reference_status, simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, query_collector.hits.memory[0].target_id,
		i32(resident_reference.packed),
	);
	body_description := dynamic_body();
	body_description.velocity = {};
	body, body_status := simulation.simulation_add_body(simulation_value, &body_description);
	testing.expect_value(t, body_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation_value.broad_phase.active_tree.leaf_count, 1);
	old_description, old_description_status := simulation.bodies_get_description(
		&simulation_value.bodies, body,
	);
	testing.expect_value(t, old_description_status, simulation.Physics_Status.Ok);
	body_location, body_location_status := simulation.bodies_resolve(
		&simulation_value.bodies, body,
	);
	testing.expect_value(t, body_location_status, simulation.Physics_Status.Ok);
	testing.expect_value(
		t,
		simulation_value.bodies.sets.memory[body_location.set_index].collidables.memory[
		body_location.index
	].broad_phase_index,
		i32(-1),
	);
	old_shape_references := shapes.batches[
		simulation.SPHERE_TYPE_ID
	].references.memory[simulation.typed_index_index(shape)];
	old_resident_reference := simulation_value.broad_phase.active_leaves.memory[0];
	old_resident_bounds, old_resident_bounds_status := simulation.tree_get_leaf_bounds(
		&simulation_value.broad_phase.active_tree, 0,
	);
	testing.expect_value(
		t, old_resident_bounds_status, simulation.Physics_Status.Ok,
	);
	body_description.collidable.shape = shape;
	rejecting_pool: memory.Buffer_Pool;
	testing.expect_value(
		t, memory.buffer_pool_initialize(&rejecting_pool, 256),
		memory.Memory_Status.Ok,
	);
	for power in 0 ..< memory.BUFFER_POOL_POWER_COUNT
	{
		rejecting_pool.pools[power].next_slot = memory.BUFFER_POOL_ID_SLOT_COUNT;
		rejecting_pool.pools[power].free_count = 0;
	}
	original_broad_phase_pool := simulation_value.broad_phase.pool;
	original_active_tree_pool := simulation_value.broad_phase.active_tree.pool;
	original_static_tree_pool := simulation_value.broad_phase.static_tree.pool;
	simulation_value.broad_phase.pool = &rejecting_pool;
	simulation_value.broad_phase.active_tree.pool = &rejecting_pool;
	simulation_value.broad_phase.static_tree.pool = &rejecting_pool;
	admission_status := simulation.simulation_apply_body_description(
		simulation_value, body, &body_description,
	);
	simulation_value.broad_phase.pool = original_broad_phase_pool;
	simulation_value.broad_phase.active_tree.pool = original_active_tree_pool;
	simulation_value.broad_phase.static_tree.pool = original_static_tree_pool;
	testing.expect_value(
		t, admission_status, simulation.Physics_Status.Capacity_Missing,
	);
	testing.expect_value(
		t, memory.buffer_pool_dispose(&rejecting_pool), memory.Memory_Status.Ok,
	);
	failed_description, failed_description_status := simulation.bodies_get_description(
		&simulation_value.bodies, body,
	);
	testing.expect_value(t, failed_description_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, failed_description, old_description);
	testing.expect_value(
		t,
		shapes.batches[simulation.SPHERE_TYPE_ID].references.memory[
		simulation.typed_index_index(shape)
	],
		old_shape_references,
	);
	testing.expect_value(t, simulation_value.broad_phase.active_tree.leaf_count, 1);
	testing.expect_value(
		t, simulation_value.broad_phase.active_leaves.memory[0],
		old_resident_reference,
	);
	resident_bounds_after_failure, resident_bounds_after_failure_status :=
		simulation.tree_get_leaf_bounds(&simulation_value.broad_phase.active_tree, 0);
	testing.expect_value(
		t, resident_bounds_after_failure_status, simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, resident_bounds_after_failure, old_resident_bounds);
	body_location, body_location_status = simulation.bodies_resolve(
		&simulation_value.bodies, body,
	);
	testing.expect_value(t, body_location_status, simulation.Physics_Status.Ok);
	testing.expect_value(
		t,
		simulation_value.bodies.sets.memory[body_location.set_index].collidables.memory[
		body_location.index
	].broad_phase_index,
		i32(-1),
	);
	testing.expect_value(
		t, simulation.simulation_apply_body_description(simulation_value, body, &body_description), simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, simulation_value.broad_phase.active_tree.leaf_count, 2);
	body_location, body_location_status = simulation.bodies_resolve(
		&simulation_value.bodies, body,
	);
	testing.expect_value(t, body_location_status, simulation.Physics_Status.Ok);
	leaf_index := int(
		simulation_value.bodies.sets.memory[body_location.set_index].collidables.memory[
		body_location.index
	].broad_phase_index,
	);
	old_reference := simulation_value.broad_phase.active_leaves.memory[leaf_index];
	old_bounds, old_bounds_status := simulation.tree_get_leaf_bounds(
		&simulation_value.broad_phase.active_tree, leaf_index,
	);
	testing.expect_value(t, old_bounds_status, simulation.Physics_Status.Ok);
	invalid_registration := shapes.batches[
		simulation.SPHERE_TYPE_ID
	].metadata;
	invalid_registration.bounds = invalid_body_description_bounds;
	invalid_type, invalid_type_status := simulation.shape_registry_register_custom(
		shapes, invalid_registration,
	);
	testing.expect_value(t, invalid_type_status, simulation.Physics_Status.Ok);
	invalid_shape, invalid_shape_status := simulation.shape_registry_add(
		shapes, int(invalid_type), &sphere,
	);
	testing.expect_value(t, invalid_shape_status, simulation.Physics_Status.Ok);
	shape_references_before_invalid := shapes.batches[
		simulation.SPHERE_TYPE_ID
	].references.memory[simulation.typed_index_index(shape)];
	invalid_references_before := shapes.batches[invalid_type].references.memory[
		simulation.typed_index_index(invalid_shape)
	];
	valid_description, valid_description_status := simulation.bodies_get_description(
		&simulation_value.bodies, body,
	);
	testing.expect_value(t, valid_description_status, simulation.Physics_Status.Ok);
	invalid_description := valid_description;
	invalid_description.collidable.shape = invalid_shape;
	testing.expect_value(
		t,
		simulation.simulation_apply_body_description(
		simulation_value, body, &invalid_description,
	),
		simulation.Physics_Status.Invalid_Description,
	);
	failed_description, failed_description_status = simulation.bodies_get_description(
		&simulation_value.bodies, body,
	);
	testing.expect_value(t, failed_description_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, failed_description, valid_description);
	testing.expect_value(
		t,
		shapes.batches[simulation.SPHERE_TYPE_ID].references.memory[
		simulation.typed_index_index(shape)
	],
		shape_references_before_invalid,
	);
	testing.expect_value(
		t,
		shapes.batches[invalid_type].references.memory[
		simulation.typed_index_index(invalid_shape)
	],
		invalid_references_before,
	);
	testing.expect_value(t, simulation_value.broad_phase.active_tree.leaf_count, 2);
	body_location, body_location_status = simulation.bodies_resolve(
		&simulation_value.bodies, body,
	);
	testing.expect_value(t, body_location_status, simulation.Physics_Status.Ok);
	testing.expect_value(
		t,
		simulation_value.bodies.sets.memory[body_location.set_index].collidables.memory[
		body_location.index
	].broad_phase_index,
		i32(leaf_index),
	);
	testing.expect_value(
		t, simulation_value.broad_phase.active_leaves.memory[leaf_index],
		old_reference,
	);
	bounds_after_invalid, bounds_after_invalid_status := simulation.tree_get_leaf_bounds(
		&simulation_value.broad_phase.active_tree, leaf_index,
	);
	testing.expect_value(
		t, bounds_after_invalid_status, simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, bounds_after_invalid, old_bounds);
	valid_description.pose.position.x = 2;
	testing.expect_value(
		t,
		simulation.simulation_apply_body_description(
		simulation_value, body, &valid_description,
	),
		simulation.Physics_Status.Ok,
	);
	body_location, body_location_status = simulation.bodies_resolve(
		&simulation_value.bodies, body,
	);
	testing.expect_value(t, body_location_status, simulation.Physics_Status.Ok);
	testing.expect_value(
		t,
		simulation_value.bodies.sets.memory[body_location.set_index].collidables.memory[
		body_location.index
	].broad_phase_index,
		i32(leaf_index),
	);
	updated_bounds, updated_bounds_status := simulation.tree_get_leaf_bounds(
		&simulation_value.broad_phase.active_tree, leaf_index,
	);
	testing.expect_value(t, updated_bounds_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, updated_bounds.min.x, old_bounds.min.x + 2);
	body_description.collidable.shape = {};
	testing.expect_value(
		t, simulation.simulation_apply_body_description(simulation_value, body, &body_description), simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, simulation_value.broad_phase.active_tree.leaf_count, 1);
	testing.expect_value(t, simulation.simulation_remove_body(simulation_value, body), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.bodies_reference_state(&simulation_value.bodies, body), simulation.Reference_State.Missing);
	testing.expect_value(
		t, simulation.simulation_remove_body(simulation_value, resident),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, simulation.simulation_destroy(simulation_value),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, prepared_shapes.state, simulation.Body_Set_State.Unallocated,
	);
}
