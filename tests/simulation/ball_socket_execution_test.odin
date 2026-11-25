package simulation_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:testing"
import simulation "entasis:internal/simulation"

Ball_Socket_Callback_Event :: struct
{
	indices: [8]i32,
	mask: [8]i32,
	worker: int,
}
Ball_Socket_Callback_State :: struct
{
	events: [16]Ball_Socket_Callback_Event,
	count: int,
	status: simulation.Physics_Status,
}
ball_socket_test_velocity :: proc "contextless" (
	user_context: rawptr, body_indices: wide.I32x8,
	position: wide.Vector3_Wide, orientation: wide.Quaternion_Wide,
	inertia: simulation.Body_Inertia_Wide, integration_mask: wide.I32x8,
	worker_index: int, dt: wide.F32x8, velocity: ^simulation.Body_Velocity_Wide,
)
{
	state: ^Ball_Socket_Callback_State = (^Ball_Socket_Callback_State)(user_context);
	if state.count >= len(state.events)
	{
		state.status = .Capacity_Missing;
		return;
	}
	state.events[state.count] = {
		indices=transmute([8]i32)body_indices,
		mask=transmute([8]i32)integration_mask,
		worker=worker_index,
	};
	state.count += 1;
	// deliberately write masked lanes too. integration must preserve them
	velocity.linear.x += dt * wide.F32x8(0.3 + f32(worker_index) * 0.01) +
		position.x * wide.F32x8(0.001);
	velocity.linear.y += orientation.y * wide.F32x8(0.002);
	velocity.angular.z += inertia.inverse_mass * dt * wide.F32x8(0.05);
}
ball_socket_body_components :: proc(body: simulation.Body_Dynamics) -> [27]f32
{
	return {
		body.motion.pose.position.x, body.motion.pose.position.y, body.motion.pose.position.z,
		body.motion.pose.orientation.x, body.motion.pose.orientation.y,
		body.motion.pose.orientation.z, body.motion.pose.orientation.w,
		body.motion.velocity.linear.x, body.motion.velocity.linear.y, body.motion.velocity.linear.z,
		body.motion.velocity.angular.x, body.motion.velocity.angular.y, body.motion.velocity.angular.z,
		body.inertia.local.inverse_mass,
		body.inertia.local.inverse_inertia_tensor.xx, body.inertia.local.inverse_inertia_tensor.yx,
		body.inertia.local.inverse_inertia_tensor.yy, body.inertia.local.inverse_inertia_tensor.zx,
		body.inertia.local.inverse_inertia_tensor.zy, body.inertia.local.inverse_inertia_tensor.zz,
		body.inertia.world.inverse_mass,
		body.inertia.world.inverse_inertia_tensor.xx, body.inertia.world.inverse_inertia_tensor.yx,
		body.inertia.world.inverse_inertia_tensor.yy, body.inertia.world.inverse_inertia_tensor.zx,
		body.inertia.world.inverse_inertia_tensor.zy, body.inertia.world.inverse_inertia_tensor.zz,
	};
}
ball_socket_expect_state :: proc(
	t: ^testing.T, actual, expected: ^simulation.Simulation,
	actual_callbacks, expected_callbacks: ^Ball_Socket_Callback_State,
)
{
	actual_set: ^simulation.Body_Set = &actual.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	expected_set: ^simulation.Body_Set = &expected.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	testing.expect_value(t, actual_set.count, expected_set.count);
	for index in 0 ..< int(actual_set.count)
	{
		a: [27]f32 = ball_socket_body_components(actual_set.dynamics_state.memory[index]);
		b: [27]f32 = ball_socket_body_components(expected_set.dynamics_state.memory[index]);
		for component in 0 ..< len(a)
		{
			testing.expect(t, core_math.abs(a[component] - b[component]) <= 0.0002);
		}
	}
	testing.expect_value(t, actual_callbacks.status, simulation.Physics_Status.Ok);
	testing.expect_value(t, expected_callbacks.status, simulation.Physics_Status.Ok);
	testing.expect_value(t, actual_callbacks.count, expected_callbacks.count);
	for event_index in 0 ..< actual_callbacks.count
	{
		testing.expect_value(t, actual_callbacks.events[event_index], expected_callbacks.events[event_index]);
		testing.expect_value(t, actual_callbacks.events[event_index].worker, 3);
	}
}
ball_socket_populate_case :: proc(
	t: ^testing.T, simulation_value: ^simulation.Simulation, count: int,
	mode: simulation.Solver_Integration_Mode,
) -> (simulation.Solver_Work_Block, simulation.Physics_Status)
{
	handles: [33]simulation.Body_Handle;
	for index in 0 ..< count * 3
	{
		role: int = index % 3;
		lane: int = index / 3;
		body: simulation.Body_Description = dynamic_body();
		body.pose.position = {f32(lane) * 3 + f32(role) * 0.4, f32(role) * 0.5, f32(lane) * 0.1};
		body.pose.orientation = {0.6, 0, 0, 0.8};
		if role == 1
		{
			body.pose.orientation = {0, 0.6, 0, 0.8};
		}
		body.velocity = {linear={0.2, -0.1, f32(role) * 0.05}, angular={0.1, 0.2, -0.15}};
		body.local_inertia = {inverse_mass=0.5 + f32(role) * 0.2, inverse_inertia_tensor={0.7, 0, 1.3, 0, 0, 1.9}};
		if role == 1 && lane % 4 == 3
		{
			body.local_inertia = {};
		}
		body.activity.sleep_threshold = -1;
		status: simulation.Physics_Status;
		handles[index], status = simulation.simulation_add_body(simulation_value, &body);
		if status != .Ok
		{
			return {}, status;
		}
	}
	joint: simulation.Ball_Socket = {
		local_offset_a={0.3, -0.2, 0.1}, local_offset_b={-0.4, 0.1, 0.25},
		spring_settings={angular_frequency=10, twice_damping_ratio=2},
	};
	if mode != .Always
	{
		for lane in 0 ..< count
		{
			other_index: int = lane * 3 + 1;
			if mode == .Conditional && lane % 3 != 0
			{
				other_index = lane * 3 + 2;
			}
			connected: [4]simulation.Body_Handle = {handles[lane * 3], handles[other_index], {}, {}};
			status: simulation.Physics_Status;
			_, status = simulation.simulation_add_constraint(simulation_value, &connected, &joint);
			if status != .Ok
			{
				return {}, status;
			}
		}
	}
	for lane in 0 ..< count
	{
		connected: [4]simulation.Body_Handle = {handles[lane * 3], handles[lane * 3 + 1], {}, {}};
		status: simulation.Physics_Status;
		_, status = simulation.simulation_add_constraint(simulation_value, &connected, &joint);
		if status != .Ok
		{
			return {}, status;
		}
	}
	status: simulation.Physics_Status = simulation.solver_prepare_integration_responsibilities_serial(&simulation_value.solver);
	if status != .Ok
	{
		return {}, status;
	}
	batch_index: int = 0;
	if mode != .Always
	{
		batch_index = 1;
	}
	batch: ^simulation.Constraint_Batch = &simulation_value.solver.active_set.batches.memory[batch_index];
	type_index: i16 = batch.type_id_to_batch_index[simulation.BALL_SOCKET_TYPE_ID];
	type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[type_index];
	testing.expect_value(t, type_batch.count, i32(count));
	if mode == .Never
	{
		testing.expect_value(t, type_batch.has_integration_responsibilities, simulation.Reference_State.Missing);
	}
	else
	{
		testing.expect_value(t, type_batch.has_integration_responsibilities, simulation.Reference_State.Present);
	}
	bundle_count: int = (count + 7) / 8;
	for bundle_index in 0 ..< bundle_count
	{
		impulses: ^wide.Vector3_Wide = (^wide.Vector3_Wide)(simulation.type_batch_impulse_bundle(type_batch, bundle_index * 8));
		impulses^ = {wide.F32x8(0.01), wide.F32x8(-0.02), wide.F32x8(0.03)};
	}
	return {
		batch_index=i16(batch_index), type_batch_index=type_index,
		start_bundle=0, end_bundle=i32(bundle_count),
	}, .Ok;
}
ball_socket_compare_execution_case :: proc(
	t: ^testing.T, pool: ^memory.Buffer_Pool, count: int,
	mode: simulation.Solver_Integration_Mode, phase: simulation.Solver_Substep_Phase,
	angular_mode: simulation.Angular_Integration_Mode,
)
{
	actual: ^simulation.Simulation = allocate_simulation(t);
	if actual == nil
	{
		return;
	}
	defer free_simulation(t, actual);
	expected: ^simulation.Simulation = allocate_simulation(t);
	if expected == nil
	{
		return;
	}
	defer free_simulation(t, expected);
	description: simulation.Simulation_Create_Description = small_description(pool);
	description.allocation_sizes.bodies = 64;
	description.allocation_sizes.workers = 8;
	description.solve_description.substep_count = 1;
	if !testing.expect_value(t, simulation.simulation_create(actual, &description).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(actual);
	if !testing.expect_value(t, simulation.simulation_create(expected, &description).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(expected);
	actual_callbacks: Ball_Socket_Callback_State;
	expected_callbacks: Ball_Socket_Callback_State;
	actual.integrator.callbacks.integrate_velocity = ball_socket_test_velocity;
	expected.integrator.callbacks.integrate_velocity = ball_socket_test_velocity;
	actual.integrator.callbacks.user_context = &actual_callbacks;
	expected.integrator.callbacks.user_context = &expected_callbacks;
	actual.integrator.callbacks.angular_mode = angular_mode;
	expected.integrator.callbacks.angular_mode = angular_mode;
	actual.integrator.callbacks.integrate_kinematic_velocity = .Enabled;
	expected.integrator.callbacks.integrate_kinematic_velocity = .Enabled;
	actual_block: simulation.Solver_Work_Block;
	expected_block: simulation.Solver_Work_Block;
	status: simulation.Physics_Status;
	actual_block, status = ball_socket_populate_case(t, actual, count, mode);
	if !testing.expect_value(t, status, simulation.Physics_Status.Ok)
	{
		return;
	}
	expected_block, status = ball_socket_populate_case(t, expected, count, mode);
	if !testing.expect_value(t, status, simulation.Physics_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, actual_block, expected_block);
	actual_batch: ^simulation.Type_Batch = &actual.solver.active_set.batches.memory[actual_block.batch_index].type_batches.memory[actual_block.type_batch_index];
	expected_batch: ^simulation.Type_Batch = &expected.solver.active_set.batches.memory[expected_block.batch_index].type_batches.memory[expected_block.type_batch_index];
	record: ^simulation.Constraint_Type_Record = &expected.solver.registry.records[simulation.BALL_SOCKET_TYPE_ID];
	job: simulation.Solver_Substep_Job = {solver=&actual.solver, dt=1.0 / 60.0, inverse_dt=60, phase=phase};
	// later batches rely on world inertia and velocity already integrated by batch zero
	if mode != .Always
	{
		simulations: [2]^simulation.Simulation = {actual, expected};
		for simulation_value in simulations
		{
			prior_batch: ^simulation.Constraint_Batch = &simulation_value.solver.active_set.batches.memory[0];
			prior_type: ^simulation.Type_Batch = &prior_batch.type_batches.memory[prior_batch.type_id_to_batch_index[simulation.BALL_SOCKET_TYPE_ID]];
			prior_stages: [2]simulation.Solver_Execution_Stage = {.Integrate_Constrained_Kinematics, .Warmstart};
			for prior_stage in prior_stages
			{
				for bundle_index in 0 ..< (count + 7) / 8
				{
					status = simulation.solver_execute_type_bundle(
						&simulation_value.solver, prior_type, record, 0, bundle_index,
						job.dt, job.inverse_dt, phase, prior_stage, 3,
					);
					testing.expect_value(t, status, simulation.Physics_Status.Ok);
				}
			}
		}
		ball_socket_expect_state(t, actual, expected, &actual_callbacks, &expected_callbacks);
		actual_callbacks = {};
		expected_callbacks = {};
	}
	stages: [7]simulation.Solver_Execution_Stage = {
		.Incremental_Update, .Integrate_Constrained_Kinematics, .Warmstart,
		.Solve, .Solve, .Solve, .Solve,
	};
	ball_socket_expect_state(t, actual, expected, &actual_callbacks, &expected_callbacks);
	for stage in stages
	{
		status = simulation.solver_execute_work_block(&job, &actual_block, stage, 3);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		for bundle_index in int(expected_block.start_bundle) ..< int(expected_block.end_bundle)
		{
			status = simulation.solver_execute_type_bundle(
				&expected.solver, expected_batch, record, int(expected_block.batch_index), bundle_index,
				job.dt, job.inverse_dt, phase, stage, 3,
			);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			actual_impulses: ^wide.Vector3_Wide = (^wide.Vector3_Wide)(simulation.type_batch_impulse_bundle(actual_batch, bundle_index * 8));
			expected_impulses: ^wide.Vector3_Wide = (^wide.Vector3_Wide)(simulation.type_batch_impulse_bundle(expected_batch, bundle_index * 8));
			for lane in 0 ..< 8
			{
				a: math.Vector3 = wide.vector3_wide_read_slot(actual_impulses^, lane);
				b: math.Vector3 = wide.vector3_wide_read_slot(expected_impulses^, lane);
				if !testing.expectf(t, core_math.abs(a.x - b.x) <= 0.0002 && core_math.abs(a.y - b.y) <= 0.0002 && core_math.abs(a.z - b.z) <= 0.0002,
					"count %d mode %v phase %v angular %v stage %v bundle %d lane %d impulses %v versus %v",
					count, mode, phase, angular_mode, stage, bundle_index, lane, a, b)
				{
					return;
				}
				if bundle_index * 8 + lane >= count && (stage == .Warmstart || stage == .Solve)
				{
					testing.expect_value(t, a, math.Vector3{});
				}
			}
		}
		ball_socket_expect_state(t, actual, expected, &actual_callbacks, &expected_callbacks);
		if stage == .Incremental_Update || mode == .Never
		{
			testing.expect_value(t, actual_callbacks.count, 0);
		}
	}
	if mode != .Never
	{
		testing.expect(t, actual_callbacks.count > 0);
	}
}

@(test)
ball_socket_staged_execution_matches_registry_and_preserves_integration :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	counts: [2]int = {8, 11};
	modes: [3]simulation.Solver_Integration_Mode = {.Always, .Conditional, .Never};
	phases: [2]simulation.Solver_Substep_Phase = {.First, .Continuation};
	angular_modes: [3]simulation.Angular_Integration_Mode = {
		.Nonconserving, .Conserve_Momentum, .Conserve_Momentum_With_Gyroscopic_Torque,
	};
	for count in counts
	{
		for mode in modes
		{
			for phase in phases
			{
				for angular_mode in angular_modes
				{
					ball_socket_compare_execution_case(t, &pool, count, mode, phase, angular_mode);
				}
			}
		}
	}
}

ball_socket_compare_cached_substep :: proc(
	t: ^testing.T, actual, expected: ^simulation.Simulation,
	actual_callbacks, expected_callbacks: ^Ball_Socket_Callback_State,
	dt: f32, phase: simulation.Solver_Substep_Phase,
)
{
	actual_callbacks^ = {};
	expected_callbacks^ = {};
	worlds: [2]^simulation.Simulation = {actual, expected};
	blocks: [2]simulation.Solver_Work_Block;
	batches: [2]^simulation.Type_Batch;
	for world, index in worlds
	{
		testing.expect_value(t, simulation.solver_prepare_integration_responsibilities_serial(&world.solver), simulation.Physics_Status.Ok);
		batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[0];
		type_index: i16 = batch.type_id_to_batch_index[simulation.BALL_SOCKET_TYPE_ID];
		batches[index] = &batch.type_batches.memory[type_index];
		blocks[index] = {
			batch_index=0, type_batch_index=type_index,
			start_bundle=0, end_bundle=(batches[index].count + 7) / 8,
		};
	}
	testing.expect_value(t, blocks[0], blocks[1]);
	record: ^simulation.Constraint_Type_Record = &expected.solver.registry.records[simulation.BALL_SOCKET_TYPE_ID];
	job: simulation.Solver_Substep_Job = {solver=&actual.solver, dt=dt, inverse_dt=1 / dt, phase=phase};
	stages: [7]simulation.Solver_Execution_Stage = {
		.Incremental_Update, .Integrate_Constrained_Kinematics, .Warmstart,
		.Solve, .Solve, .Solve, .Solve,
	};
	for stage, stage_index in stages
	{
		testing.expect_value(t, simulation.solver_execute_work_block(&job, &blocks[0], stage, 3), simulation.Physics_Status.Ok);
		for bundle_index in 0 ..< int(blocks[1].end_bundle)
		{
			testing.expect_value(t, simulation.solver_execute_type_bundle(
				&expected.solver, batches[1], record, 0, bundle_index, dt, job.inverse_dt, phase, stage, 3,
			), simulation.Physics_Status.Ok);
			impulse_a: ^wide.Vector3_Wide = (^wide.Vector3_Wide)(simulation.type_batch_impulse_bundle(batches[0], bundle_index * 8));
			impulse_b: ^wide.Vector3_Wide = (^wide.Vector3_Wide)(simulation.type_batch_impulse_bundle(batches[1], bundle_index * 8));
			for lane in 0 ..< 8
			{
				a: math.Vector3 = wide.vector3_wide_read_slot(impulse_a^, lane);
				b: math.Vector3 = wide.vector3_wide_read_slot(impulse_b^, lane);
				testing.expectf(t, core_math.abs(a.x - b.x) <= 0.0002 && core_math.abs(a.y - b.y) <= 0.0002 && core_math.abs(a.z - b.z) <= 0.0002,
					"dt %g phase %v stage %d bundle %d lane %d impulses %v versus %v", dt, phase, stage_index, bundle_index, lane, a, b);
			}
		}
		ball_socket_expect_state(t, actual, expected, actual_callbacks, expected_callbacks);
	}
	for index in 0 ..< int(batches[0].count)
	{
		handle_a: simulation.Constraint_Handle = {value=batches[0].index_to_handle.memory[index]};
		handle_b: simulation.Constraint_Handle = {value=batches[1].index_to_handle.memory[index]};
		a, b: simulation.Ball_Socket;
		testing.expect_value(t, handle_a, handle_b);
		testing.expect_value(t, simulation.simulation_get_constraint_description(actual, handle_a, &a), simulation.Physics_Status.Ok);
		testing.expect_value(t, simulation.simulation_get_constraint_description(expected, handle_b, &b), simulation.Physics_Status.Ok);
		testing.expect_value(t, a, b);
	}
}

ball_socket_cached_lifetime_case :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool, count: int)
{
	actual: ^simulation.Simulation = allocate_simulation(t);
	if actual == nil
	{
		return;
	}
	defer free_simulation(t, actual);
	expected: ^simulation.Simulation = allocate_simulation(t);
	if expected == nil
	{
		return;
	}
	defer free_simulation(t, expected);
	description: simulation.Simulation_Create_Description = small_description(pool);
	description.allocation_sizes.bodies = 64;
	description.allocation_sizes.workers = 8;
	if !testing.expect_value(t, simulation.simulation_create(actual, &description).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(actual);
	if !testing.expect_value(t, simulation.simulation_create(expected, &description).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(expected);
	actual_callbacks, expected_callbacks: Ball_Socket_Callback_State;
	worlds: [2]^simulation.Simulation = {actual, expected};
	callbacks: [2]^Ball_Socket_Callback_State = {&actual_callbacks, &expected_callbacks};
	for world, index in worlds
	{
		world.integrator.callbacks.integrate_velocity = ball_socket_test_velocity;
		world.integrator.callbacks.user_context = callbacks[index];
		world.integrator.callbacks.integrate_kinematic_velocity = .Enabled;
		status: simulation.Physics_Status;
		_, status = ball_socket_populate_case(t, world, count, .Always);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
	}
	ball_socket_compare_cached_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, 1.0 / 60.0, .First);
	ball_socket_compare_cached_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, 1.0 / 90.0, .Continuation);

	// change authored data and both pose and inertia inputs before the next Warmstart
	joint: simulation.Ball_Socket = {
		local_offset_a={-0.2, 0.3, 0.15}, local_offset_b={0.1, -0.4, 0.2},
		spring_settings={angular_frequency=14, twice_damping_ratio=1.5},
	};
	for world in worlds
	{
		batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[0];
		type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[batch.type_id_to_batch_index[simulation.BALL_SOCKET_TYPE_ID]];
		for index in 0 ..< count
		{
			handle: simulation.Constraint_Handle = {value=type_batch.index_to_handle.memory[index]};
			testing.expect_value(t, simulation.simulation_apply_constraint_description(world, handle, &joint), simulation.Physics_Status.Ok);
			readback: simulation.Ball_Socket;
			testing.expect_value(t, simulation.simulation_get_constraint_description(world, handle, &readback), simulation.Physics_Status.Ok);
			testing.expect_value(t, readback, joint);
		}
		for index in 0 ..< count
		{
			handle: simulation.Body_Handle = world.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].index_to_handle.memory[index * 3];
			body: simulation.Body_Description;
			status: simulation.Physics_Status;
			body, status = simulation.bodies_get_description(&world.bodies, handle);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			body.pose.position.y += 0.12;
			body.pose.orientation = {0, 0, 0.6, 0.8};
			body.local_inertia.inverse_inertia_tensor = {1.2, 0, 0.8, 0, 0, 1.6};
			body.local_inertia.inverse_mass = 0.9;
			testing.expect_value(t, simulation.simulation_apply_body_description(world, handle, &body), simulation.Physics_Status.Ok);
		}
	}
	ball_socket_compare_cached_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, 1.0 / 75.0, .First);

	// removing a first-bundle lane moves the tail lane, including its active storage.
	// eleven constraints shrink through eight to seven, covering the bundle boundary
	remaining: int = count;
	for remaining > 7
	{
		for world in worlds
		{
			batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[0];
			type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[batch.type_id_to_batch_index[simulation.BALL_SOCKET_TYPE_ID]];
			moved_handle: i32 = type_batch.index_to_handle.memory[remaining - 1];
			handle: simulation.Constraint_Handle = {value=type_batch.index_to_handle.memory[1]};
			testing.expect_value(t, simulation.simulation_remove_constraint(world, handle), simulation.Physics_Status.Ok);
			testing.expect_value(t, type_batch.count, i32(remaining - 1));
			testing.expect_value(t, type_batch.index_to_handle.memory[1], moved_handle);
		}
		remaining -= 1;
		ball_socket_compare_cached_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, 1.0 / 120.0, .Continuation);
	}
}

@(test)
ball_socket_cached_sweeps_preserve_substep_and_description_lifetimes :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	// expanding storage must not change the authored-description layout requirements
	prestep: simulation.Ball_Socket_Prestep;
	readback: simulation.Ball_Socket;
	invalid_layouts: [3][2]int = {
		{size_of(simulation.Ball_Socket) - size_of(f32), size_of(simulation.Ball_Socket_Prestep)},
		{size_of(simulation.Ball_Socket), size_of(simulation.Ball_Socket) * 8},
		{size_of(simulation.Ball_Socket), size_of(simulation.Ball_Socket_Prestep) + size_of(wide.F32x8)},
	};
	for layout in invalid_layouts
	{
		testing.expect_value(t, simulation.constraint_description_build(
			&prestep, &readback, int(simulation.BALL_SOCKET_TYPE_ID), layout[0], layout[1], 0,
		), simulation.Physics_Status.Invalid_Argument);
	}
	motor: simulation.Ball_Socket_Motor;
	testing.expect_value(t, simulation.constraint_description_build(
		&prestep, &motor, int(simulation.BALL_SOCKET_MOTOR_TYPE_ID), size_of(simulation.Ball_Socket_Motor),
		size_of(simulation.Ball_Socket_Prestep), 0,
	), simulation.Physics_Status.Invalid_Argument);
	counts: [2]int = {8, 11};
	for count in counts
	{
		ball_socket_cached_lifetime_case(t, &pool, count);
	}
}
