package simulation_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:simd"
import "core:testing"
import simulation "entasis:internal/simulation"

contact_execution_description :: proc($T: typeid, changed: simulation.Reference_State = .Missing) -> T
{
	c0: simulation.Constraint_Contact_Data = {{0.25, -0.3, 0.1}, 0.03};
	c1: simulation.Constraint_Contact_Data = {{-0.2, -0.25, 0.35}, -0.01};
	c2: simulation.Constraint_Contact_Data = {{0.4, -0.2, -0.15}, 0.05};
	c3: simulation.Constraint_Contact_Data = {{-0.35, -0.15, -0.25}, 0.015};
	normal: math.Vector3 = {0, 1, 0};
	offset_b: math.Vector3 = {0.4, -0.1, 0.2};
	material: simulation.Contact_Material_Properties = {
		friction_coefficient=0.65,
		spring_settings={angular_frequency=10, twice_damping_ratio=2},
		maximum_recovery_velocity=2,
	};
	if changed == .Present
	{
		c0 = {{-0.15, 0.25, 0.3}, -0.02};
		c1 = {{0.35, -0.15, -0.2}, 0.04};
		c2 = {{-0.25, -0.3, 0.1}, -0.03};
		c3 = {{0.2, 0.15, -0.4}, 0.025};
		normal = {0.6, 0.8, 0};
		offset_b = {-0.25, 0.15, -0.1};
		material = {
			friction_coefficient=0.4,
			spring_settings={angular_frequency=14, twice_damping_ratio=1.5},
			maximum_recovery_velocity=1.25,
		};
	}
	when T == simulation.Contact_1_One_Body
	{
		return {c0, normal, material};
	}
	else when T == simulation.Contact_2_One_Body
	{
		return {c0, c1, normal, material};
	}
	else when T == simulation.Contact_3_One_Body
	{
		return {c0, c1, c2, normal, material};
	}
	else when T == simulation.Contact_4_One_Body
	{
		return {c0, c1, c2, c3, normal, material};
	}
	else when T == simulation.Contact_1
	{
		return {c0, offset_b, normal, material};
	}
	else when T == simulation.Contact_2
	{
		return {c0, c1, offset_b, normal, material};
	}
	else when T == simulation.Contact_3
	{
		return {c0, c1, c2, offset_b, normal, material};
	}
	else
	{
		#assert(T == simulation.Contact_4);
		return {c0, c1, c2, c3, offset_b, normal, material};
	}
}

contact_execution_populate :: proc(
	t: ^testing.T, world: ^simulation.Simulation, description: ^$T,
	count: int, mode: simulation.Solver_Integration_Mode,
) -> simulation.Physics_Status
{
	type_id: int = int(simulation.constraint_description_type_id(T));
	record: ^simulation.Constraint_Type_Record = &world.solver.registry.records[type_id];
	body_count: int = int(record.body_count);
	handles: [34]simulation.Body_Handle;
	targets: [17]simulation.Constraint_Handle;
	for lane in 0 ..< count
	{
		for role in 0 ..< body_count
		{
			body: simulation.Body_Description = dynamic_body();
			body.pose.position = {f32(lane) * 3 + f32(role) * 0.4, f32(role) * 0.5, f32(lane) * 0.1};
			body.pose.orientation = {0.6, 0, 0, 0.8};
			if role == 1
			{
				body.pose.orientation = {0, 0.6, 0, 0.8};
			}
			body.velocity = {
				linear={0.2 + f32(role) * 0.1, -0.15 + f32(role) * 0.2, 0.12},
				angular={0.1, 0.2, -0.15},
			};
			body.local_inertia = {
				inverse_mass=0.5 + f32(role) * 0.2,
				inverse_inertia_tensor={0.7, 0, 1.3, 0, 0, 1.9},
			};
			if role == 1 && lane % 4 == 3
			{
				body.local_inertia = {};
			}
			body.activity.sleep_threshold = -1;
			status: simulation.Physics_Status;
			handles[lane * body_count + role], status = simulation.simulation_add_body(world, &body);
			if status != .Ok
			{
				return status;
			}
		}
	}
	// previous contacts assign first-touch ownership to batch zero. moving the
	// untouched target lanes into batch one also exercises one-body partial masks
	if mode != .Always
	{
		for lane in 0 ..< count
		{
			if mode == .Conditional && lane % 3 != 0
			{
				continue;
			}
			connected: [4]simulation.Body_Handle;
			for role in 0 ..< body_count
			{
				connected[role] = handles[lane * body_count + role];
			}
			_, status := simulation.simulation_add_constraint(world, &connected, description);
			if status != .Ok
			{
				return status;
			}
		}
	}
	for lane in 0 ..< count
	{
		connected: [4]simulation.Body_Handle;
		for role in 0 ..< body_count
		{
			connected[role] = handles[lane * body_count + role];
		}
		status: simulation.Physics_Status;
		targets[lane], status = simulation.simulation_add_constraint(world, &connected, description);
		if status != .Ok
		{
			return status;
		}
	}
	batch_index: int = 0;
	if mode != .Always
	{
		batch_index = 1;
		for lane in 0 ..< count
		{
			location, status := simulation.solver_resolve(&world.solver, targets[lane]);
			if status != .Ok
			{
				return status;
			}
			if location.batch_index != 1
			{
				status = simulation.solver_move_constraint(&world.solver, targets[lane], 1);
				if status != .Ok
				{
					return status;
				}
			}
		}
	}
	status: simulation.Physics_Status = simulation.solver_prepare_integration_responsibilities_serial(&world.solver);
	if status != .Ok
	{
		return status;
	}
	batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[batch_index];
	type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[batch.type_id_to_batch_index[type_id]];
	testing.expect_value(t, type_batch.count, i32(count));
	if mode == .Never
	{
		testing.expect_value(t, type_batch.has_integration_responsibilities, simulation.Reference_State.Missing);
	}
	else
	{
		testing.expect_value(t, type_batch.has_integration_responsibilities, simulation.Reference_State.Present);
	}
	if mode == .Conditional
	{
		bundle_mode, mask := simulation.solver_integration_mask(&world.solver, type_batch, 0, 0, wide.I32x8(-1));
		testing.expect_value(t, bundle_mode, simulation.Solver_Bundle_Integration_Mode.Partial);
		lanes: [8]i32 = transmute([8]i32)mask;
		integrated: int;
		for lane in lanes
		{
			if lane != 0
			{
				integrated += 1;
			}
		}
		testing.expect(t, integrated > 0 && integrated < 8);
	}
	// include nonzero tangent, penetration and twist values, including unused lanes.
	// the existing Prestep must mask the tail before Warmstart and every Solve
	for bundle_index in 0 ..< (count + 7) / 8
	{
		impulses: [^]wide.F32x8 = ([^]wide.F32x8)(simulation.type_batch_impulse_bundle(type_batch, bundle_index * 8));
		for field in 0 ..< int(record.impulse_bundle_size) / size_of(wide.F32x8)
		{
			impulses[field] = wide.F32x8(0.025 + f32(field) * 0.01);
		}
		impulses[1] = wide.F32x8(-0.018);
	}
	return .Ok;
}

contact_execution_expect_data :: proc(
	t: ^testing.T, actual, expected: ^simulation.Simulation,
	block: ^simulation.Solver_Work_Block, description: ^$T,
	stage: simulation.Solver_Execution_Stage, velocity_iterations: int = 4,
)
{
	actual_batch: ^simulation.Type_Batch = &actual.solver.active_set.batches.memory[block.batch_index].type_batches.memory[block.type_batch_index];
	expected_batch: ^simulation.Type_Batch = &expected.solver.active_set.batches.memory[block.batch_index].type_batches.memory[block.type_batch_index];
	type_id: int = int(actual_batch.type_id);
	testing.expect_value(t, actual_batch.count, expected_batch.count);
	record: ^simulation.Constraint_Type_Record = &expected.solver.registry.records[type_id];
	for bundle_index in int(block.start_bundle) ..< int(block.end_bundle)
	{
		a: [^]wide.F32x8 = ([^]wide.F32x8)(simulation.type_batch_impulse_bundle(actual_batch, bundle_index * 8));
		b: [^]wide.F32x8 = ([^]wide.F32x8)(simulation.type_batch_impulse_bundle(expected_batch, bundle_index * 8));
		for field in 0 ..< int(record.impulse_bundle_size) / size_of(wide.F32x8)
		{
			av: [8]f32 = transmute([8]f32)a[field];
			bv: [8]f32 = transmute([8]f32)b[field];
			for lane in 0 ..< 8
			{
				if velocity_iterations == 1
				{
					testing.expect_value(t, transmute(u32)av[lane], transmute(u32)bv[lane]);
				}
				else if !testing.expectf(t, core_math.abs(av[lane] - bv[lane]) <= 0.0002,
					"type %d stage %v bundle %d field %d lane %d impulse %g versus %g",
					type_id, stage, bundle_index, field, lane, av[lane], bv[lane])
				{
					return;
				}
				if bundle_index * 8 + lane >= int(actual_batch.count) && (stage == .Warmstart || stage == .Solve)
				{
					testing.expect_value(t, av[lane], f32(0));
				}
			}
		}
	}
	for index in 0 ..< int(actual_batch.count)
	{
		a_handle: simulation.Constraint_Handle = {value=actual_batch.index_to_handle.memory[index]};
		b_handle: simulation.Constraint_Handle = {value=expected_batch.index_to_handle.memory[index]};
		testing.expect_value(t, a_handle, b_handle);
		a_location, a_status := simulation.solver_resolve(&actual.solver, a_handle);
		b_location, b_status := simulation.solver_resolve(&expected.solver, b_handle);
		testing.expect_value(t, a_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, b_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, a_location, b_location);
		a_description, b_description: T;
		testing.expect_value(t, simulation.solver_get_description_raw(
			&actual.solver, a_handle, i32(type_id), &a_description, size_of(T),
		), simulation.Physics_Status.Ok);
		testing.expect_value(t, simulation.solver_get_description_raw(
			&expected.solver, b_handle, i32(type_id), &b_description, size_of(T),
		), simulation.Physics_Status.Ok);
		// these eight authored descriptions consist solely of defined f32 fields.
		// do not read or compare any derived tail or storage padding
		a_fields: [^]f32 = ([^]f32)(&a_description);
		b_fields: [^]f32 = ([^]f32)(&b_description);
		for field in 0 ..< size_of(T) / size_of(f32)
		{
			testing.expectf(t, core_math.abs(a_fields[field] - b_fields[field]) <= 0.0002,
				"type %d stage %v handle %d description field %d", type_id, stage, a_handle.value, field);
		}
	}
}

contact_execution_substep :: proc(
	t: ^testing.T, actual, expected: ^simulation.Simulation,
	actual_callbacks, expected_callbacks: ^Ball_Socket_Callback_State,
	description: ^$T, mode: simulation.Solver_Integration_Mode,
	dt: f32, phase: simulation.Solver_Substep_Phase,
	velocity_iterations: int = 4,
)
{
	actual_callbacks^ = {};
	expected_callbacks^ = {};
	worlds: [2]^simulation.Simulation = {actual, expected};
	type_id: int = int(simulation.constraint_description_type_id(T));
	batch_index: int = 0;
	if mode != .Always
	{
		batch_index = 1;
	}
	blocks: [2]simulation.Solver_Work_Block;
	batches: [2]^simulation.Type_Batch;
	for world, index in worlds
	{
		testing.expect_value(t, simulation.solver_prepare_integration_responsibilities_serial(&world.solver), simulation.Physics_Status.Ok);
		batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[batch_index];
		type_index: i16 = batch.type_id_to_batch_index[type_id];
		batches[index] = &batch.type_batches.memory[type_index];
		blocks[index] = {
			batch_index=i16(batch_index), type_batch_index=type_index,
			start_bundle=0, end_bundle=(batches[index].count + 7) / 8,
		};
	}
	testing.expect_value(t, blocks[0], blocks[1]);
	reference_record: simulation.Constraint_Type_Record = expected.solver.registry.records[type_id];
    if velocity_iterations > 1
    {
        reference_record = contact_cache_original_record(reference_record);
    }
    record: ^simulation.Constraint_Type_Record = &reference_record;
	prepare_status, _ := simulation.solver_prepare_work_blocks(&actual.solver, 4);
	if !testing.expect_value(t, prepare_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	job: simulation.Solver_Substep_Job = {
		solver=&actual.solver, dt=dt, inverse_dt=1 / dt, phase=phase,
		velocity_iteration_count=velocity_iterations,
	};
	if !testing.expect_value(t, simulation.solver_prepare_contact_coefficient_cache(&job), simulation.Physics_Status.Ok)
	{
		return;
	}
	// both paths run the earlier batch stages before testing a later batch
	if mode != .Always
	{
		for world in worlds
		{
			prior_batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[0];
			prior_type: ^simulation.Type_Batch = &prior_batch.type_batches.memory[prior_batch.type_id_to_batch_index[type_id]];
			prior_stages: [3]simulation.Solver_Execution_Stage = {.Incremental_Update, .Integrate_Constrained_Kinematics, .Warmstart};
			for stage in prior_stages
			{
				for bundle_index in 0 ..< (int(prior_type.count) + 7) / 8
				{
					testing.expect_value(t, simulation.solver_execute_type_bundle(
						&world.solver, prior_type, record, 0, bundle_index,
						dt, job.inverse_dt, phase, stage, 3,
					), simulation.Physics_Status.Ok);
				}
			}
		}
		ball_socket_expect_state(t, actual, expected, actual_callbacks, expected_callbacks);
		actual_callbacks^ = {};
		expected_callbacks^ = {};
	}
	observed_reference, reference_status := simulation.type_batch_read_reference(batches[0], &actual.bodies, 0);
	testing.expect_value(t, reference_status, simulation.Physics_Status.Ok);
	observed_handle: simulation.Body_Handle = observed_reference.body_handles[0];
	initial_body, initial_body_status := simulation.bodies_get_description(&actual.bodies, observed_handle);
	testing.expect_value(t, initial_body_status, simulation.Physics_Status.Ok);
	initial_velocity: simulation.Body_Velocity = initial_body.velocity;
	initial_stages: [3]simulation.Solver_Execution_Stage = {
		.Incremental_Update, .Integrate_Constrained_Kinematics, .Warmstart,
	};
	for stage_index in 0 ..< len(initial_stages) + velocity_iterations
	{
		stage: simulation.Solver_Execution_Stage = .Solve;
		if stage_index < len(initial_stages)
		{
			stage = initial_stages[stage_index];
		}
		actual_batch: ^simulation.Constraint_Batch = &actual.solver.active_set.batches.memory[batch_index];
		for block_index in int(actual_batch.work_block_start) ..<
			int(actual_batch.work_block_start + actual_batch.work_block_count)
		{
			// the cached route resolves its offset from this normal block
			owned_block: ^simulation.Solver_Work_Block = &actual.solver.work_blocks.memory[block_index];
			testing.expect_value(t, simulation.solver_execute_work_block(&job, owned_block, stage, 3), simulation.Physics_Status.Ok);
		}
		for bundle_index in 0 ..< int(blocks[1].end_bundle)
		{
			testing.expect_value(t, simulation.solver_execute_type_bundle(
				&expected.solver, batches[1], record, batch_index, bundle_index,
				dt, job.inverse_dt, phase, stage, 3,
			), simulation.Physics_Status.Ok);
		}
		contact_execution_expect_data(t, actual, expected, &blocks[0], description, stage, velocity_iterations);
		ball_socket_expect_state(t, actual, expected, actual_callbacks, expected_callbacks);
		if velocity_iterations == 1
		{
			actual_set: ^simulation.Body_Set = &actual.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
			expected_set: ^simulation.Body_Set = &expected.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
			for index in 0 ..< int(actual_set.count)
			{
				a: [27]f32 = ball_socket_body_components(actual_set.dynamics_state.memory[index]);
				b: [27]f32 = ball_socket_body_components(expected_set.dynamics_state.memory[index]);
				for component in 7 ..< 13
				{
					testing.expect_value(t, transmute(u32)a[component], transmute(u32)b[component]);
				}
			}
		}
		if stage == .Incremental_Update || mode == .Never
		{
			testing.expect_value(t, actual_callbacks.count, 0);
		}
	}
	if mode != .Never
	{
		testing.expect(t, actual_callbacks.count > 0);
	}
	final_body, final_body_status := simulation.bodies_get_description(&actual.bodies, observed_handle);
	testing.expect_value(t, final_body_status, simulation.Physics_Status.Ok);
	final_velocity: simulation.Body_Velocity = final_body.velocity;
	testing.expect(t, initial_velocity.linear != final_velocity.linear || initial_velocity.angular != final_velocity.angular);
}

contact_execution_compare_case :: proc(
	t: ^testing.T, pool: ^memory.Buffer_Pool, description: ^$T, count: int,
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
	creation: simulation.Simulation_Create_Description = small_description(pool);
	creation.allocation_sizes.bodies = 64;
	creation.allocation_sizes.workers = 8;
	creation.solve_description.substep_count = 1;
	if !testing.expect_value(t, simulation.simulation_create(actual, &creation).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(actual);
	if !testing.expect_value(t, simulation.simulation_create(expected, &creation).status, simulation.Physics_Status.Ok)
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
		world.integrator.callbacks.angular_mode = angular_mode;
		world.integrator.callbacks.integrate_kinematic_velocity = .Enabled;
		if !testing.expect_value(t, contact_execution_populate(t, world, description, count, mode), simulation.Physics_Status.Ok)
		{
			return;
		}
	}
	contact_execution_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, description, mode, 1.0 / 60.0, phase, 1);
}

contact_execution_type_cases :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool, $T: typeid)
{
	description: T = contact_execution_description(T);
	modes: [3]simulation.Solver_Integration_Mode = {.Always, .Conditional, .Never};
	phases: [2]simulation.Solver_Substep_Phase = {.First, .Continuation};
	angular_modes: [3]simulation.Angular_Integration_Mode = {
		.Nonconserving, .Conserve_Momentum, .Conserve_Momentum_With_Gyroscopic_Torque,
	};
	for count in 1 ..= 17
	{
		for mode in modes
		{
			if count == 1 && mode == .Conditional
			{
				continue;
			}
			for phase in phases
			{
				for angular_mode in angular_modes
				{
					contact_execution_compare_case(t, pool, &description, count, mode, phase, angular_mode);
				}
			}
		}
	}
}

@(test)
convex_contact_staged_execution_matches_registry_and_preserves_integration :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	contact_execution_type_cases(t, &pool, simulation.Contact_1_One_Body);
	contact_execution_type_cases(t, &pool, simulation.Contact_2_One_Body);
	contact_execution_type_cases(t, &pool, simulation.Contact_3_One_Body);
	contact_execution_type_cases(t, &pool, simulation.Contact_4_One_Body);
	contact_execution_type_cases(t, &pool, simulation.Contact_1);
	contact_execution_type_cases(t, &pool, simulation.Contact_2);
	contact_execution_type_cases(t, &pool, simulation.Contact_3);
	contact_execution_type_cases(t, &pool, simulation.Contact_4);
}

contact_execution_sleep_and_awaken :: proc(t: ^testing.T, world: ^simulation.Simulation, description: ^$T)
{
	type_id: int = int(simulation.constraint_description_type_id(T));
	batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[0];
	type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[batch.type_id_to_batch_index[type_id]];
	handle: simulation.Constraint_Handle = {value=type_batch.index_to_handle.memory[0]};
	reference, reference_status := simulation.type_batch_read_reference(type_batch, &world.bodies, 0);
	if !testing.expect_value(t, reference_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	saved_description: T;
	testing.expect_value(t, simulation.simulation_get_constraint_description(world, handle, &saved_description), simulation.Physics_Status.Ok);
	saved_impulses: [7]f32;
	impulse_count: int = int(type_batch.impulse_bundle_size) / size_of(wide.F32x8);
	if !testing.expect_value(t, impulse_count, len(saved_impulses))
	{
		return;
	}
	impulses: [^]wide.F32x8 = ([^]wide.F32x8)(simulation.type_batch_impulse_bundle(type_batch, 0));
	for field in 0 ..< impulse_count
	{
		lanes: [8]f32 = transmute([8]f32)impulses[field];
		saved_impulses[field] = lanes[0];
	}
	// only this connected component becomes eligible for sleep. other bodies have
	// sleeping disabled. the ordinary sleeper handles traversal and both migrations
	for body_index in 0 ..< int(reference.body_count)
	{
		body, status := simulation.bodies_get_description(&world.bodies, reference.body_handles[body_index]);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		body.activity = {sleep_threshold=1000000, minimum_timestep_count_under_threshold=1};
		testing.expect_value(t, simulation.simulation_apply_body_description(world, reference.body_handles[body_index], &body), simulation.Physics_Status.Ok);
		location, resolve_status := simulation.bodies_resolve(&world.bodies, reference.body_handles[body_index]);
		testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
		active: ^simulation.Body_Set = &world.bodies.sets.memory[location.set_index];
		// broad-phase prediction normally updates sleep candidacy here.
		// invoke it directly so the expected world never runs a cached Solve
		simulation.island_sleeper_update_candidacy(
			&active.activity.memory[location.index], active.dynamics_state.memory[location.index].motion.velocity,
		);
	}
	world.sleeper.tested_fraction_per_frame = 1;
	world.sleeper.target_slept_fraction = 1;
	world.sleeper.target_traversed_fraction = 1;
	if !testing.expect_value(t, simulation.island_sleeper_update(&world.sleeper), simulation.Physics_Status.Ok)
	{
		return;
	}
	for body_index in 0 ..< int(reference.body_count)
	{
		location, status := simulation.bodies_resolve(&world.bodies, reference.body_handles[body_index]);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect(t, location.set_index > 0);
	}
	inactive_index, inactive_status := simulation.island_sleeper_resolve_inactive_constraint_index(&world.sleeper, handle);
	if !testing.expect_value(t, inactive_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	inactive: ^simulation.Inactive_Constraint_Record = &world.sleeper.inactive_constraints.memory[inactive_index];
	testing.expect_value(t, inactive.type_id, i32(type_id));
	testing.expect_value(t, inactive.impulse_count, i32(impulse_count));
	for field in 0 ..< impulse_count
	{
		testing.expect_value(t, inactive.impulses[field], saved_impulses[field]);
	}
	sleeping_description: T;
	testing.expect_value(t, simulation.simulation_get_constraint_description(world, handle, &sleeping_description), simulation.Physics_Status.Ok);
	testing.expect_value(t, sleeping_description, saved_description);
	awake_body, awake_status := simulation.bodies_get_description(&world.bodies, reference.body_handles[0]);
	testing.expect_value(t, awake_status, simulation.Physics_Status.Ok);
	awake_body.activity = {sleep_threshold=-1, minimum_timestep_count_under_threshold=32};
	if !testing.expect_value(t, simulation.simulation_apply_body_description(world, reference.body_handles[0], &awake_body), simulation.Physics_Status.Ok)
	{
		return;
	}
	for body_index in 0 ..< int(reference.body_count)
	{
		location, status := simulation.bodies_resolve(&world.bodies, reference.body_handles[body_index]);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, location.set_index, i32(simulation.BODIES_ACTIVE_SET_INDEX));
	}
	awake_description: T;
	testing.expect_value(t, simulation.simulation_get_constraint_description(world, handle, &awake_description), simulation.Physics_Status.Ok);
	testing.expect_value(t, awake_description, saved_description);
	location, status := simulation.solver_resolve(&world.solver, handle);
	if !testing.expect_value(t, status, simulation.Physics_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, location.type_id, i32(type_id));
	testing.expect_value(t, location.batch_index, i32(0));
	// resolve storage again: sleep removal and restoration may change lane order
	batch = &world.solver.active_set.batches.memory[location.batch_index];
	type_batch = &batch.type_batches.memory[batch.type_id_to_batch_index[type_id]];
	impulses = ([^]wide.F32x8)(simulation.type_batch_impulse_bundle(type_batch, int(location.index_in_type_batch)));
	for field in 0 ..< impulse_count
	{
		lanes: [8]f32 = transmute([8]f32)impulses[field];
		testing.expect_value(t, lanes[int(location.index_in_type_batch) % 8], saved_impulses[field]);
	}
	restored, restored_status := simulation.type_batch_read_reference(type_batch, &world.bodies, int(location.index_in_type_batch));
	testing.expect_value(t, restored_status, simulation.Physics_Status.Ok);
	for body_index in 0 ..< int(reference.body_count)
	{
		testing.expect_value(t, restored.body_handles[body_index], reference.body_handles[body_index]);
	}
}

contact_execution_lifetime_case :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool, $T: typeid)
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
	creation: simulation.Simulation_Create_Description = small_description(pool);
	creation.allocation_sizes.bodies = 64;
	creation.allocation_sizes.workers = 8;
	if !testing.expect_value(t, simulation.simulation_create(actual, &creation).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(actual);
	if !testing.expect_value(t, simulation.simulation_create(expected, &creation).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(expected);
	description: T = contact_execution_description(T);
	type_id: int = int(simulation.constraint_description_type_id(T));
	actual_callbacks, expected_callbacks: Ball_Socket_Callback_State;
	worlds: [2]^simulation.Simulation = {actual, expected};
	callbacks: [2]^Ball_Socket_Callback_State = {&actual_callbacks, &expected_callbacks};
	for world, index in worlds
	{
		world.integrator.callbacks.integrate_velocity = ball_socket_test_velocity;
		world.integrator.callbacks.user_context = callbacks[index];
		world.integrator.callbacks.angular_mode = .Conserve_Momentum_With_Gyroscopic_Torque;
		world.integrator.callbacks.integrate_kinematic_velocity = .Enabled;
		if !testing.expect_value(t, contact_execution_populate(t, world, &description, 11, .Always), simulation.Physics_Status.Ok)
		{
			return;
		}
	}
	contact_execution_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, &description, .Always, 1.0 / 60.0, .First, 1);
	testing.expect_value(t, actual.solver.contact_coefficient_offsets.memory, nil);
	testing.expect_value(t, actual.solver.contact_coefficients.memory, nil);
	contact_execution_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, &description, .Always, 1.0 / 90.0, .Continuation);
	testing.expect(t, actual.solver.contact_coefficient_offsets.length > 0);
	testing.expect(t, actual.solver.contact_coefficients.length > 0);
	coefficient_storage: [^]wide.F32x8 = actual.solver.contact_coefficients.memory;
	offset_storage: [^]i32 = actual.solver.contact_coefficient_offsets.memory;
	contact_execution_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, &description, .Always, 1.0 / 100.0, .Continuation, 1);
	testing.expect_value(t, actual.solver.contact_coefficients.memory, coefficient_storage);
	testing.expect_value(t, actual.solver.contact_coefficient_offsets.memory, offset_storage);

	// change every coefficient input before the next Warmstart. sign-crossing
	// depths also alter friction-center weights. body application refreshes World
	description = contact_execution_description(T, .Present);
	for world in worlds
	{
		batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[0];
		type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[batch.type_id_to_batch_index[type_id]];
		for index in 0 ..< int(type_batch.count)
		{
			handle: simulation.Constraint_Handle = {value=type_batch.index_to_handle.memory[index]};
			testing.expect_value(t, simulation.simulation_apply_constraint_description(world, handle, &description), simulation.Physics_Status.Ok);
			readback: T;
			testing.expect_value(t, simulation.simulation_get_constraint_description(world, handle, &readback), simulation.Physics_Status.Ok);
			testing.expect_value(t, readback, description);
		}
		active: ^simulation.Body_Set = &world.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
		for index in 0 ..< int(active.count)
		{
			handle: simulation.Body_Handle = active.index_to_handle.memory[index];
			body, status := simulation.bodies_get_description(&world.bodies, handle);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			body.pose.position.y += 0.12;
			body.pose.orientation = {0, 0, 0.6, 0.8};
			if body.local_inertia.inverse_mass > 0
			{
				body.local_inertia.inverse_mass = 0.9;
				body.local_inertia.inverse_inertia_tensor = {1.2, 0, 0.8, 0, 0, 1.6};
			}
			testing.expect_value(t, simulation.simulation_apply_body_description(world, handle, &body), simulation.Physics_Status.Ok);
		}
	}
	contact_execution_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, &description, .Always, 1.0 / 75.0, .First);

	// all strictly negative depths select the uniform friction-center fallback.
	// an exactly zero depth has weight one and must select contact_0 instead.
	// later phases cross the basis sign and bias-clipping boundaries while the
	// existing impulses remain live across each geometry/material replacement
	for phase_index in 0 ..< 4
	{
		phase_dt: f32 = 1.0 / 75.0;
		description.contact_0.penetration_depth = -0.01;
		description.contact_1.penetration_depth = -0.02;
		description.contact_2.penetration_depth = -0.03;
		description.contact_3.penetration_depth = -0.04;
		if phase_index == 1
		{
			description.contact_0.penetration_depth = 0;
		}
		else if phase_index == 2
		{
			description.normal = {0.36, 0.48, -0.8};
			description.contact_0.penetration_depth = 1.5;
			description.contact_1.penetration_depth = 0.02;
			description.contact_3.penetration_depth = 0;
			description.material.maximum_recovery_velocity = 0.125;
			phase_dt = 1.0 / 30.0;
		}
		else if phase_index == 3
		{
			// negative zero must use the same basis branch as positive zero
			description.normal = {0.6, 0.8, transmute(f32)u32(0x80000000)};
			description.contact_0.penetration_depth = 0.015;
			description.contact_2.penetration_depth = 0;
			description.contact_3.penetration_depth = 0.03;
			description.material.maximum_recovery_velocity = 4;
			phase_dt = 1.0 / 120.0;
		}
		for world in worlds
		{
			batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[0];
			type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[batch.type_id_to_batch_index[type_id]];
			for index in 0 ..< int(type_batch.count)
			{
				handle: simulation.Constraint_Handle = {value=type_batch.index_to_handle.memory[index]};
				testing.expect_value(t, simulation.simulation_apply_constraint_description(world, handle, &description), simulation.Physics_Status.Ok);
				readback: T;
				testing.expect_value(t, simulation.simulation_get_constraint_description(world, handle, &readback), simulation.Physics_Status.Ok);
				testing.expect_value(t, readback, description);
				reference, reference_status := simulation.type_batch_read_reference(type_batch, &world.bodies, index);
				if !testing.expect_value(t, reference_status, simulation.Physics_Status.Ok)
				{
					return;
				}
				for body_index in 0 ..< int(reference.body_count)
				{
					body_handle: simulation.Body_Handle = reference.body_handles[body_index];
					body, body_status := simulation.bodies_get_description(&world.bodies, body_handle);
					if !testing.expect_value(t, body_status, simulation.Physics_Status.Ok)
					{
						return;
					}
					if simulation.body_inertia_mobility(body.local_inertia) == .Kinematic
					{
						continue;
					}
					// closing speed exceeds the speculative separation bias. tangential
					// and angular motion make friction observable in every depth phase
					body.velocity.linear = math.vector3_add(
						math.vector3_scale(description.normal, -8), math.Vector3{0, 0, 2},
					);
					body.velocity.angular = {0.4, -0.3, 1.2};
					if body_index == 1
					{
						body.velocity.linear = math.vector3_add(
							math.vector3_scale(description.normal, 8), math.Vector3{0, 0, -1},
						);
						body.velocity.angular = {-0.2, 0.5, -0.8};
					}
					testing.expect_value(t, simulation.simulation_apply_body_description(world, body_handle, &body), simulation.Physics_Status.Ok);
				}
			}
		}
		contact_execution_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, &description, .Always, phase_dt, .First);
		for world in worlds
		{
			batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[0];
			type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[batch.type_id_to_batch_index[type_id]];
			impulses: ^simulation.Contact_4_Accumulated_Impulses = (^simulation.Contact_4_Accumulated_Impulses)(simulation.type_batch_impulse_bundle(type_batch, 0));
			total_penetration: f32 = 0;
			for contact_index in 0 ..< 4
			{
				lanes: [8]f32 = transmute([8]f32)impulses.penetration[contact_index];
				total_penetration += lanes[0];
			}
			tangent_x: [8]f32 = transmute([8]f32)impulses.tangent.x;
			tangent_y: [8]f32 = transmute([8]f32)impulses.tangent.y;
			testing.expectf(t, total_penetration > 0.0002,
				"type %d depth phase %d must produce contact impulse", type_id, phase_index);
			testing.expectf(t, core_math.abs(tangent_x[0]) + core_math.abs(tangent_y[0]) > 0.0002,
				"type %d depth phase %d must produce friction impulse", type_id, phase_index);
		}
	}

	remaining: int = 11;
	target_counts: [2]int = {8, 7};
	for target_count in target_counts
	{
		for remaining > target_count
		{
			for world in worlds
			{
				batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[0];
				type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[batch.type_id_to_batch_index[type_id]];
				moved_handle: i32 = type_batch.index_to_handle.memory[remaining - 1];
				handle: simulation.Constraint_Handle = {value=type_batch.index_to_handle.memory[1]};
				testing.expect_value(t, simulation.simulation_remove_constraint(world, handle), simulation.Physics_Status.Ok);
				testing.expect_value(t, type_batch.count, i32(remaining - 1));
				testing.expect_value(t, type_batch.index_to_handle.memory[1], moved_handle);
			}
			remaining -= 1;
		}
		contact_execution_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, &description, .Always, 1.0 / 120.0, .Continuation);
	}
	for world in worlds
	{
		contact_execution_sleep_and_awaken(t, world, &description);
	}
	// restored builtin contacts must refresh coefficients before their next sweeps.
	// the expected world still executes only the registered, recomputing route
	contact_execution_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, &description, .Always, 1.0 / 80.0, .First);
	contact_execution_substep(t, actual, expected, &actual_callbacks, &expected_callbacks, &description, .Always, 1.0 / 100.0, .Continuation);
}

Contact_Cache_Iteration_Schedule :: struct
{
	iterations: [3]i32,
	observed: [3]i32,
	count: int,
}

contact_cache_iteration_schedule :: proc "contextless" (user_context: rawptr, substep_index: int) -> i32
{
	schedule: ^Contact_Cache_Iteration_Schedule = (^Contact_Cache_Iteration_Schedule)(user_context);
	schedule.observed[substep_index] = i32(substep_index);
	schedule.count += 1;
	return schedule.iterations[substep_index];
}

contact_cache_reference_substeps :: proc(
	t: ^testing.T, world: ^simulation.Simulation, dt: f32, iterations: []i32,
)
{
	testing.expect_value(t, simulation.solver_prepare_integration_responsibilities_serial(&world.solver), simulation.Physics_Status.Ok);
	initial_stages: [3]simulation.Solver_Execution_Stage = {
		.Incremental_Update, .Integrate_Constrained_Kinematics, .Warmstart,
	};
	for iteration_count, substep_index in iterations
	{
		phase: simulation.Solver_Substep_Phase = .First;
		if substep_index > 0
		{
			phase = .Continuation;
		}
		for stage_index in 0 ..< len(initial_stages) + int(iteration_count)
		{
			stage: simulation.Solver_Execution_Stage = .Solve;
			if stage_index < len(initial_stages)
			{
				stage = initial_stages[stage_index];
			}
			for batch_index in 0 ..< int(world.solver.active_set.batch_count)
			{
				batch: ^simulation.Constraint_Batch = &world.solver.active_set.batches.memory[batch_index];
				for type_index in 0 ..< int(batch.type_batch_count)
				{
					type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[type_index];
					reference_record: simulation.Constraint_Type_Record = world.solver.registry.records[type_batch.type_id];
                    if iteration_count > 1
                    {
                        reference_record = contact_cache_original_record(reference_record);
                    }
                    record: ^simulation.Constraint_Type_Record = &reference_record;
					for bundle_index in 0 ..< (int(type_batch.count) + 7) / 8
					{
						// this registered kernel recomputes coefficients on every Solve
						testing.expect_value(t, simulation.solver_execute_type_bundle(
							&world.solver, type_batch, record, batch_index, bundle_index,
							dt, 1 / dt, phase, stage, 0,
						), simulation.Physics_Status.Ok);
					}
				}
			}
		}
	}
}

contact_cache_validate_caller :: proc "contextless" (
	type_id: i32, description: rawptr,
) -> simulation.Physics_Status
{
	_ = type_id;
	return simulation.constraint_description_validate((^simulation.Contact_4_One_Body)(description));
}

contact_cache_populate_dispatch :: proc(t: ^testing.T, world: ^simulation.Simulation, start, end: int)
{
	description: simulation.Contact_4_One_Body = contact_execution_description(simulation.Contact_4_One_Body);
	for index in start ..< end
	{
		body: simulation.Body_Description = dynamic_body();
		body.pose.position = {f32(index) * 3, 0.2, 0};
		body.pose.orientation = {0.6, 0, 0, 0.8};
		body.velocity = {linear={0.2, -0.1, 0.05}, angular={0.1, 0.2, -0.15}};
		body.local_inertia = {inverse_mass=0.5, inverse_inertia_tensor={0.7, 0, 1.3, 0, 0, 1.9}};
		body.activity.sleep_threshold = -1;
		handle, body_status := simulation.simulation_add_body(world, &body);
		testing.expect_value(t, body_status, simulation.Physics_Status.Ok);
		handles: [4]simulation.Body_Handle = {handle, {}, {}, {}};
		_, contact_status := simulation.simulation_add_constraint(world, &handles, &description);
		testing.expect_value(t, contact_status, simulation.Physics_Status.Ok);
		if index % 3 == 0
		{
			_, prior_status := simulation.simulation_add_constraint(world, &handles, &description);
			testing.expect_value(t, prior_status, simulation.Physics_Status.Ok);
		}
		if index == 0
		{
			_, custom_status := simulation.solver_add_raw(
				&world.solver, simulation.FIRST_CALLER_CONSTRAINT_TYPE_ID, &handles, &description,
			);
			testing.expect_value(t, custom_status, simulation.Physics_Status.Ok);
		}
	}
}

contact_cache_expect_dispatch :: proc(t: ^testing.T, actual, expected: ^simulation.Simulation)
{
	description: simulation.Contact_4_One_Body;
	testing.expect_value(t, actual.solver.active_set.batch_count, expected.solver.active_set.batch_count);
	for batch_index in 0 ..< int(actual.solver.active_set.batch_count)
	{
		batch: ^simulation.Constraint_Batch = &actual.solver.active_set.batches.memory[batch_index];
		testing.expect_value(t, batch.type_batch_count, expected.solver.active_set.batches.memory[batch_index].type_batch_count);
		for type_index in 0 ..< int(batch.type_batch_count)
		{
			type_batch: ^simulation.Type_Batch = &batch.type_batches.memory[type_index];
			block: simulation.Solver_Work_Block = {
				batch_index=i16(batch_index), type_batch_index=i16(type_index),
				start_bundle=0, end_bundle=(type_batch.count + 7) / 8,
			};
			contact_execution_expect_data(t, actual, expected, &block, &description, .Solve);
		}
	}
	actual_callbacks, expected_callbacks: Ball_Socket_Callback_State;
	ball_socket_expect_state(t, actual, expected, &actual_callbacks, &expected_callbacks);
}

contact_cache_dispatch_lifetime_case :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool, worker_count: int)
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
	creation: simulation.Simulation_Create_Description = small_description(pool);
	creation.allocation_sizes.bodies = 512;
	creation.allocation_sizes.constraints = 1024;
	creation.allocation_sizes.workers = i32(worker_count);
	if !testing.expect_value(t, simulation.simulation_create(actual, &creation).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer
	{
		testing.expect_value(t, simulation.simulation_destroy(actual), simulation.Physics_Status.Ok);
		testing.expect_value(t, actual.solver.contact_coefficient_offsets.memory, nil);
		testing.expect_value(t, actual.solver.contact_coefficients.memory, nil);
	}
	if !testing.expect_value(t, simulation.simulation_create(expected, &creation).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(expected);
	worlds: [2]^simulation.Simulation = {actual, expected};
	for world in worlds
	{
		world.integrator.callbacks.angular_mode = .Conserve_Momentum_With_Gyroscopic_Torque;
		world.integrator.callbacks.integrate_kinematic_velocity = .Enabled;
		cloned_record: simulation.Constraint_Type_Record = world.solver.registry.records[simulation.CONTACT_4_ONE_BODY_TYPE_ID];
		cloned_record.type_id = simulation.FIRST_CALLER_CONSTRAINT_TYPE_ID;
		cloned_record.validate_description = contact_cache_validate_caller;
		cloned_record.registration = .Missing;
		testing.expect_value(t, simulation.solver_register_constraint_type(&world.solver, cloned_record), simulation.Physics_Status.Ok);
		contact_cache_populate_dispatch(t, world, 0, 9);
	}
	dt: f32 = 1.0 / 180.0;
	one_iteration: [1]i32 = {1};
	four_iterations: [1]i32 = {4};
	testing.expect_value(t, simulation.solver_solve_substep(&actual.solver, dt, 1, .First), simulation.Physics_Status.Ok);
	contact_cache_reference_substeps(t, expected, dt, one_iteration[:]);
	contact_cache_expect_dispatch(t, actual, expected);
	testing.expect_value(t, actual.solver.contact_coefficients.memory, nil);
	testing.expect_value(t, actual.solver.contact_coefficient_offsets.memory, nil);
	testing.expect_value(t, simulation.solver_solve_substep(&actual.solver, dt, 4, .First), simulation.Physics_Status.Ok);
	contact_cache_reference_substeps(t, expected, dt, four_iterations[:]);
	contact_cache_expect_dispatch(t, actual, expected);
	small_capacity: int = int(actual.solver.contact_coefficients.length);
	testing.expect(t, small_capacity > 0);
	for world in worlds
	{
		contact_cache_populate_dispatch(t, world, 9, 257);
	}
	dispatcher: threading.Thread_Dispatcher;
	if !testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, worker_count), threading.Threading_Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
	boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
	schedule: Contact_Cache_Iteration_Schedule = {iterations={1, 4, 1}, observed={-1, -1, -1}};
	solve_description: simulation.Solve_Description = {
		velocity_iteration_count=4, substep_count=3, fallback_batch_threshold=4,
		velocity_iteration_scheduler=contact_cache_iteration_schedule, scheduler_context=&schedule,
	};
	job: simulation.Solver_Substep_Job = {
		solver=&actual.solver, solve_description=&solve_description,
		dt=dt, inverse_dt=1 / dt, substep_count=3, velocity_iteration_count=4,
	};
	testing.expect_value(t, simulation.solver_dispatch_staged(&job, boundary), simulation.Physics_Status.Ok);
	testing.expect_value(t, job.dispatched_worker_count, worker_count);
	testing.expect_value(t, schedule.count, 3);
	testing.expect_value(t, schedule.observed, [3]i32{0, 1, 2});
	contact_cache_reference_substeps(t, expected, dt, schedule.iterations[:]);
	contact_cache_expect_dispatch(t, actual, expected);
	testing.expect(t, int(actual.solver.contact_coefficients.length) > small_capacity);
	coefficient_storage: [^]wide.F32x8 = actual.solver.contact_coefficients.memory;
	offset_storage: [^]i32 = actual.solver.contact_coefficient_offsets.memory;
	for batch_index in 0 ..< int(actual.solver.active_set.batch_count)
	{
		batch: ^simulation.Constraint_Batch = &actual.solver.active_set.batches.memory[batch_index];
		for block_index in int(batch.work_block_start) ..< int(batch.work_block_start + batch.work_block_count)
		{
			block: ^simulation.Solver_Work_Block = &actual.solver.work_blocks.memory[block_index];
			type_id: i32 = batch.type_batches.memory[block.type_batch_index].type_id;
			offset: i32 = actual.solver.contact_coefficient_offsets.memory[block_index];
			if type_id == simulation.FIRST_CALLER_CONSTRAINT_TYPE_ID
			{
				testing.expect_value(t, offset, i32(-1));
			}
			else
			{
				testing.expect(t, offset >= 0 && offset % 2 == 0);
			}
		}
	}
	schedule.count = 0;
	job = {
		solver=&actual.solver, solve_description=&solve_description,
		dt=dt, inverse_dt=1 / dt, substep_count=3, velocity_iteration_count=4,
	};
	testing.expect_value(t, simulation.solver_dispatch_staged(&job, boundary), simulation.Physics_Status.Ok);
	contact_cache_reference_substeps(t, expected, dt, schedule.iterations[:]);
	contact_cache_expect_dispatch(t, actual, expected);
	testing.expect_value(t, actual.solver.contact_coefficients.memory, coefficient_storage);
	testing.expect_value(t, actual.solver.contact_coefficient_offsets.memory, offset_storage);

	// exercise normal-block reconstruction after preparing integration regions,
	// without the large fixture needed to reach the automatic-admission threshold
	layout_status, _ := simulation.solver_prepare_integration_parallel_layout_and_owners(&actual.solver);
	testing.expect_value(t, layout_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.solver_prepare_exact_integration_responsibilities(&actual.solver), simulation.Physics_Status.Ok);
	region_status, region_count := simulation.solver_prepare_integration_region_blocks(&actual.solver);
	testing.expect_value(t, region_status, simulation.Physics_Status.Ok);
	testing.expect(t, region_count > 0);
	job = {
		solver=&actual.solver, dt=dt, inverse_dt=1 / dt, substep_count=1,
		velocity_iteration_count=4, worker_count=worker_count, dispatched_worker_count=worker_count,
		integration_work_count=region_count, integration_responsibility_stage=.Present,
	};
	testing.expect_value(t, boundary.dispatch(boundary, simulation.solver_solve_worker, worker_count, &job), threading.Threading_Status.Ok);
	testing.expect_value(t, simulation.Physics_Status(job.status), simulation.Physics_Status.Ok);
	contact_cache_reference_substeps(t, expected, dt, four_iterations[:]);
	contact_cache_expect_dispatch(t, actual, expected);

	// synthetic metadata exceeds the pool byte limit and overflows u32 sizing
	// without allocating a large buffer or dispatching work that uses coefficients
	first_block: ^simulation.Solver_Work_Block = &actual.solver.work_blocks.memory[0];
	saved_end: i32 = first_block.end_bundle;
	pool_byte_limit: i64 = i64(1) << uint(memory.MAXIMUM_SPAN_SIZE_POWER);
	bundle_byte_count: i64 = size_of(simulation.Contact_4_Solve_Data);
	rejected_bundle_counts: [3]i32 = {
		i32(pool_byte_limit / bundle_byte_count + 1),
		i32((i64(1) << 32) / bundle_byte_count + 1),
		max(i32),
	};
	retained_coefficients: memory.Buffer(wide.F32x8) = actual.solver.contact_coefficients;
	retained_offsets: memory.Buffer(i32) = actual.solver.contact_coefficient_offsets;
	retained_first_offset: i32 = retained_offsets.memory[0];
	for bundle_count in rejected_bundle_counts
	{
		first_block.end_bundle = bundle_count;
		prepare_status: simulation.Physics_Status = simulation.solver_prepare_contact_coefficient_cache(&job);
		first_block.end_bundle = saved_end;
		testing.expect_value(t, prepare_status, simulation.Physics_Status.Capacity_Missing);
		testing.expect_value(t, actual.solver.contact_coefficients, retained_coefficients);
		testing.expect_value(t, actual.solver.contact_coefficient_offsets, retained_offsets);
		testing.expect_value(t, retained_offsets.memory[0], retained_first_offset);
	}
	// the map's byte limit must reject the request before traversing the synthetic block range
	first_batch: ^simulation.Constraint_Batch = &actual.solver.active_set.batches.memory[0];
	saved_work_block_count: i32 = first_batch.work_block_count;
	first_batch.work_block_count = i32(pool_byte_limit / size_of(i32) + 1);
	map_status: simulation.Physics_Status = simulation.solver_prepare_contact_coefficient_cache(&job);
	first_batch.work_block_count = saved_work_block_count;
	testing.expect_value(t, map_status, simulation.Physics_Status.Capacity_Missing);
	testing.expect_value(t, actual.solver.contact_coefficients, retained_coefficients);
	testing.expect_value(t, actual.solver.contact_coefficient_offsets, retained_offsets);
	testing.expect_value(t, retained_offsets.memory[0], retained_first_offset);
	// a failed solver job must stop every dispatched worker without executing later substeps
	job = {
		solver=&actual.solver, solve_description=&solve_description,
		dt=dt, inverse_dt=1 / dt, substep_count=3, velocity_iteration_count=4,
		worker_count=worker_count, dispatched_worker_count=worker_count,
		status=u32(simulation.Physics_Status.Capacity_Missing),
	};
	testing.expect_value(t, boundary.dispatch(boundary, simulation.solver_solve_worker, worker_count, &job), threading.Threading_Status.Ok);
	testing.expect_value(t, simulation.Physics_Status(job.status), simulation.Physics_Status.Capacity_Missing);
	contact_cache_expect_dispatch(t, actual, expected);
	testing.expect_value(t, simulation.solver_solve_substep(&actual.solver, dt, 4, .First, boundary), simulation.Physics_Status.Ok);
	contact_cache_reference_substeps(t, expected, dt, four_iterations[:]);
	contact_cache_expect_dispatch(t, actual, expected);
	for world in worlds
	{
		testing.expect_value(t, simulation.simulation_clear(world), simulation.Physics_Status.Ok);
	}
	for index in 0 ..< int(actual.solver.contact_coefficient_offsets.length)
	{
		testing.expect_value(t, actual.solver.contact_coefficient_offsets.memory[index], i32(-1));
	}
	for world in worlds
	{
		contact_cache_populate_dispatch(t, world, 0, 7);
	}
	testing.expect_value(t, simulation.solver_solve_substep(&actual.solver, dt, 1, .First, boundary), simulation.Physics_Status.Ok);
	contact_cache_reference_substeps(t, expected, dt, one_iteration[:]);
	contact_cache_expect_dispatch(t, actual, expected);
	testing.expect_value(t, simulation.solver_solve_substep(&actual.solver, dt, 4, .First, boundary), simulation.Physics_Status.Ok);
	contact_cache_reference_substeps(t, expected, dt, four_iterations[:]);
	contact_cache_expect_dispatch(t, actual, expected);
	testing.expect_value(t, actual.solver.contact_coefficients.memory, coefficient_storage);
	testing.expect_value(t, actual.solver.contact_coefficient_offsets.memory, offset_storage);
}

@(test)
convex_contact_cached_sweeps_preserve_substep_and_description_lifetimes :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	contact_execution_lifetime_case(t, &pool, simulation.Contact_4_One_Body);
	contact_execution_lifetime_case(t, &pool, simulation.Contact_4);
	contact_cache_dispatch_lifetime_case(t, &pool, 4);
	contact_cache_dispatch_lifetime_case(t, &pool, 10);
}

// frozen accepted-parent scalar contact equations for cached multi-sweep tests
contact_cache_original_normal :: #force_inline proc "contextless" (
bodies: [^]$Body, normal, offset_a, offset_b: wide.Vector3_Wide,
depth, position_error_to_velocity, effective_mass_scale, maximum_recovery_velocity, softness: wide.F32x8,
dt, inverse_dt: f32, accumulated: ^wide.F32x8, active_mask: wide.I32x8, $body_count: int,
)
{
	_ = dt;
	angular_a: wide.Vector3_Wide = wide.vector3_wide_cross(offset_a, normal);
	inverse_effective_mass: wide.F32x8 = simd.add(
	bodies[0].inverse_mass,
	wide.symmetric3x3_wide_vector_sandwich(angular_a, bodies[0].inverse_inertia)
	);
	csv: wide.F32x8 = simd.add(
	wide.vector3_wide_dot(bodies[0].linear_velocity, normal),
	wide.vector3_wide_dot(bodies[0].angular_velocity, angular_a)
	);
	when body_count == 2
	{
		angular_b: wide.Vector3_Wide = wide.vector3_wide_cross(normal, offset_b);
		inverse_effective_mass = simd.add(
		inverse_effective_mass,
		simd.add(
		bodies[1].inverse_mass,
		wide.symmetric3x3_wide_vector_sandwich(angular_b, bodies[1].inverse_inertia)
		)
		);
		csv = simd.add(
		simd.sub(csv, wide.vector3_wide_dot(bodies[1].linear_velocity, normal)),
		wide.vector3_wide_dot(bodies[1].angular_velocity, angular_b)
		);
	}
	effective_mass: wide.F32x8 = simd.div(effective_mass_scale, inverse_effective_mass);
	bias: wide.F32x8 = simd.min(
	simd.mul(depth, wide.F32x8(inverse_dt)),
	simd.min(simd.mul(depth, position_error_to_velocity), maximum_recovery_velocity)
	);
	negated_csi: wide.F32x8 = simd.add(simd.mul(accumulated^, softness), simd.mul(simd.sub(csv, bias), effective_mass));
	previous: wide.F32x8 = accumulated^;
	accumulated^ = simd.max(wide.F32x8(0), simd.sub(accumulated^, negated_csi));
	accumulated^ = simulation.constraint_kernel_mask_scalar(accumulated^, active_mask);
	csi: wide.F32x8 = simulation.constraint_kernel_mask_scalar(simd.sub(accumulated^, previous), active_mask);
	simulation.constraint_contact_penetration_apply(bodies, normal, offset_a, offset_b, csi, active_mask, body_count);
}

contact_cache_original_tangent :: #force_inline proc "contextless" (
bodies: [^]$Body, tangent_x, tangent_y, offset_a, offset_b: wide.Vector3_Wide,
maximum_impulse: wide.F32x8, accumulated: ^wide.Vector2_Wide, active_mask: wide.I32x8, $body_count: int,
)
{
	linear_jacobian: wide.Matrix2x3_Wide = wide.Matrix2x3_Wide{tangent_x, tangent_y};
	angular_a: wide.Matrix2x3_Wide = wide.Matrix2x3_Wide{
		wide.vector3_wide_cross(offset_a, tangent_x),
		wide.vector3_wide_cross(offset_a, tangent_y),
	};
	inverse_effective_mass: wide.Symmetric2x2_Wide = wide.symmetric2x2_wide_add(
	wide.symmetric2x2_wide_sandwich_scale(linear_jacobian, bodies[0].inverse_mass),
	wide.symmetric3x3_wide_matrix_sandwich(angular_a, bodies[0].inverse_inertia),
	);
	csv_linear: wide.Vector2_Wide = wide.vector2_wide_scale(
	wide.matrix2x3_wide_transform_by_transpose(bodies[0].linear_velocity, linear_jacobian),
	-1
	);
	csv_angular: wide.Vector2_Wide = wide.vector2_wide_scale(
	wide.matrix2x3_wide_transform_by_transpose(bodies[0].angular_velocity, angular_a),
	-1
	);
	when body_count == 2
	{
		angular_b: wide.Matrix2x3_Wide = wide.Matrix2x3_Wide{
			wide.vector3_wide_cross(tangent_x, offset_b),
			wide.vector3_wide_cross(tangent_y, offset_b),
		};
		inverse_effective_mass = wide.symmetric2x2_wide_add(inverse_effective_mass, wide.symmetric2x2_wide_add(
		wide.symmetric2x2_wide_sandwich_scale(linear_jacobian, bodies[1].inverse_mass),
		wide.symmetric3x3_wide_matrix_sandwich(angular_b, bodies[1].inverse_inertia),
		));
		csv_linear = wide.vector2_wide_add(
		csv_linear,
		wide.matrix2x3_wide_transform_by_transpose(bodies[1].linear_velocity, linear_jacobian)
		);
		csv_angular = wide.vector2_wide_subtract(
		csv_angular,
		wide.matrix2x3_wide_transform_by_transpose(bodies[1].angular_velocity, angular_b)
		);
	}
	csi: wide.Vector2_Wide = wide.symmetric2x2_wide_transform(
	wide.vector2_wide_add(csv_linear, csv_angular),
	wide.symmetric2x2_wide_invert(inverse_effective_mass)
	);
	previous: wide.Vector2_Wide = accumulated^;
	accumulated^ = wide.vector2_wide_add(accumulated^, csi);
	magnitude: wide.F32x8 = wide.vector2_wide_length(accumulated^);
	scale: wide.F32x8 = simd.min(wide.F32x8(1), simd.div(maximum_impulse, simd.max(wide.F32x8(1e-16), magnitude)));
	accumulated^ = simulation.constraint_kernel_mask_vector2(wide.vector2_wide_scale(accumulated^, scale), active_mask);
	csi = simulation.constraint_kernel_mask_vector2(wide.vector2_wide_subtract(accumulated^, previous), active_mask);
	simulation.constraint_contact_tangent_apply(bodies, tangent_x, tangent_y, offset_a, offset_b, csi, active_mask, body_count);
}

contact_cache_original_twist :: #force_inline proc "contextless" (
bodies: [^]$Body, normal: wide.Vector3_Wide, maximum_impulse: wide.F32x8,
accumulated: ^wide.F32x8, active_mask: wide.I32x8, $body_count: int,
)
{
	inverse_effective_mass: wide.F32x8 = wide.symmetric3x3_wide_vector_sandwich(normal, bodies[0].inverse_inertia);
	csv: wide.F32x8 = wide.vector3_wide_dot(bodies[0].angular_velocity, normal);
	when body_count == 2
	{
		inverse_effective_mass = simd.add(
		inverse_effective_mass,
		wide.symmetric3x3_wide_vector_sandwich(normal, bodies[1].inverse_inertia)
		);
		csv = simd.sub(csv, wide.vector3_wide_dot(bodies[1].angular_velocity, normal));
	}
	effective_mass: wide.F32x8 = wide.wide_select_f32(
	transmute(wide.I32x8)simd.lanes_eq(inverse_effective_mass, wide.F32x8(0)),
	wide.F32x8(0),
	simd.div(wide.F32x8(1), inverse_effective_mass)
	);
	previous: wide.F32x8 = accumulated^;
	accumulated^ = simd.max(
	simd.neg(maximum_impulse),
	simd.min(maximum_impulse, simd.sub(accumulated^, simd.mul(csv, effective_mass)))
	);
	accumulated^ = simulation.constraint_kernel_mask_scalar(accumulated^, active_mask);
	csi: wide.F32x8 = simulation.constraint_kernel_mask_scalar(simd.sub(accumulated^, previous), active_mask);
	simulation.constraint_contact_twist_apply(bodies, normal, csi, active_mask, body_count);
}

contact_cache_original_solve :: proc "contextless" (
prestep_raw: rawptr, bodies: [^]$Body, dt, inverse_dt: f32,
impulses_raw: rawptr, active_mask: wide.I32x8, $body_count, $contact_count: int,
)
{

	contacts: [^]simulation.Convex_Contact_Wide = ([^]simulation.Convex_Contact_Wide)(prestep_raw);
	cursor: uintptr = uintptr(prestep_raw) + uintptr(contact_count * size_of(simulation.Convex_Contact_Wide));
	offset_b: wide.Vector3_Wide = wide.Vector3_Wide{};
	when body_count == 2
	{
		offset_b = (^wide.Vector3_Wide)(rawptr(cursor))^;
		cursor += uintptr(size_of(wide.Vector3_Wide));
	}
	normal: wide.Vector3_Wide = (^wide.Vector3_Wide)(rawptr(cursor))^;
	cursor += uintptr(size_of(wide.Vector3_Wide));
	material: ^simulation.Contact_Material_Wide = (^simulation.Contact_Material_Wide)(rawptr(cursor));
	tangent: ^wide.Vector2_Wide = (^wide.Vector2_Wide)(impulses_raw);
	penetrations: [^]wide.F32x8 = ([^]wide.F32x8)(rawptr(uintptr(impulses_raw) + uintptr(2 * size_of(wide.F32x8))));
	twist: ^wide.F32x8 = (^wide.F32x8)(rawptr(uintptr(impulses_raw) + uintptr((2 + contact_count) * size_of(wide.F32x8))));
	tangent_x, tangent_y: wide.Vector3_Wide;
	tangent_x, tangent_y = simulation.constraint_kernel_build_orthonormal_basis(normal);
	friction_center_a: wide.Vector3_Wide = simulation.constraint_contact_friction_center(contacts, contact_count);
	friction_center_b: wide.Vector3_Wide = wide.vector3_wide_subtract(friction_center_a, offset_b);

	position_error_to_velocity, effective_mass_scale, softness: wide.F32x8 = simulation.spring_settings_wide_compute(
	material.spring_settings,
	dt
	);
	for contact_index: int = 0; contact_index < contact_count; contact_index += 1
	{
		contact_offset_b: wide.Vector3_Wide = wide.vector3_wide_subtract(contacts[contact_index].offset_a, offset_b);
		contact_cache_original_normal(
		bodies, normal, contacts[contact_index].offset_a, contact_offset_b, contacts[contact_index].depth,
		position_error_to_velocity, effective_mass_scale, material.maximum_recovery_velocity, softness,
		dt, inverse_dt, &penetrations[contact_index], active_mask, body_count,
		);

	}
	total_penetration: wide.F32x8 = wide.F32x8(0);
	maximum_twist_radius_impulse: wide.F32x8 = wide.F32x8(0);
	for contact_index: int = 0; contact_index < contact_count; contact_index += 1
	{
		total_penetration = simd.add(total_penetration, penetrations[contact_index]);
		when contact_count == 1
		{
			maximum_twist_radius_impulse = simd.mul(
			penetrations[contact_index],
			simd.max(wide.F32x8(0), contacts[contact_index].depth)
			);
		}
		else
		{
			radius: wide.F32x8 = wide.vector3_wide_length(wide.vector3_wide_subtract(
			friction_center_a,
			contacts[contact_index].offset_a
			));
			maximum_twist_radius_impulse = simd.add(
			maximum_twist_radius_impulse,
			simd.mul(penetrations[contact_index], radius)
			);
		}
	}
	contact_cache_original_tangent(
	bodies,
	tangent_x,
	tangent_y,
	friction_center_a,
	friction_center_b,
	simd.mul(material.friction_coefficient, total_penetration),
	tangent,
	active_mask,
	body_count
	);
	contact_cache_original_twist(
	bodies,
	normal,
	simd.mul(material.friction_coefficient, maximum_twist_radius_impulse),
	twist,
	active_mask,
	body_count
	);
}


contact_cache_original_kernel :: proc($body_count, $contact_count: int) -> simulation.Constraint_Kernel_Proc
{
	return proc "contextless" (
	prestep_raw: rawptr, bodies: ^[4]simulation.Constraint_Kernel_Body_Wide, dt, inverse_dt: f32,
	impulses_raw: rawptr, active_mask: wide.I32x8, phase: simulation.Constraint_Kernel_Phase,
	)
	{
		if phase == .Warmstart && contact_count == 4
		{
			contact_cache_original_warmstart(prestep_raw, &bodies[0], impulses_raw, active_mask, body_count, contact_count);
		}
		else if phase == .Solve
		{
			contact_cache_original_solve(prestep_raw, &bodies[0], dt, inverse_dt, impulses_raw, active_mask, body_count, contact_count);
		}
		else
		{
			simulation.constraint_contact_convex_kernel(prestep_raw, &bodies[0], dt, inverse_dt, impulses_raw, active_mask, phase, body_count, contact_count);
		}
	};
}

contact_cache_original_record :: proc(record: simulation.Constraint_Type_Record) -> simulation.Constraint_Type_Record
{
	result: simulation.Constraint_Type_Record = record;
	switch record.type_id
	{
		case simulation.CONTACT_1_ONE_BODY_TYPE_ID:
		result.prestep_warmstart_solve = contact_cache_original_kernel(1, 1);
		case simulation.CONTACT_2_ONE_BODY_TYPE_ID:
		result.prestep_warmstart_solve = contact_cache_original_kernel(1, 2);
		case simulation.CONTACT_3_ONE_BODY_TYPE_ID:
		result.prestep_warmstart_solve = contact_cache_original_kernel(1, 3);
		case simulation.CONTACT_4_ONE_BODY_TYPE_ID:
		result.prestep_warmstart_solve = contact_cache_original_kernel(1, 4);
		case simulation.CONTACT_1_TYPE_ID:
		result.prestep_warmstart_solve = contact_cache_original_kernel(2, 1);
		case simulation.CONTACT_2_TYPE_ID:
		result.prestep_warmstart_solve = contact_cache_original_kernel(2, 2);
		case simulation.CONTACT_3_TYPE_ID:
		result.prestep_warmstart_solve = contact_cache_original_kernel(2, 3);
		case simulation.CONTACT_4_TYPE_ID:
		result.prestep_warmstart_solve = contact_cache_original_kernel(2, 4);
	}
	return result;
}

contact_cache_original_warmstart :: proc "contextless" (
prestep_raw: rawptr, bodies: [^]$Body, impulses_raw: rawptr, active_mask: wide.I32x8,
$body_count, $contact_count: int,
)
{

	contacts: [^]simulation.Convex_Contact_Wide = ([^]simulation.Convex_Contact_Wide)(prestep_raw);
	cursor: uintptr = uintptr(prestep_raw) + uintptr(contact_count * size_of(simulation.Convex_Contact_Wide));
	offset_b: wide.Vector3_Wide = wide.Vector3_Wide{};
	when body_count == 2
	{
		offset_b = (^wide.Vector3_Wide)(rawptr(cursor))^;
		cursor += uintptr(size_of(wide.Vector3_Wide));
	}
	normal: wide.Vector3_Wide = (^wide.Vector3_Wide)(rawptr(cursor))^;
	cursor += uintptr(size_of(wide.Vector3_Wide));

	tangent: ^wide.Vector2_Wide = (^wide.Vector2_Wide)(impulses_raw);
	penetrations: [^]wide.F32x8 = ([^]wide.F32x8)(rawptr(uintptr(impulses_raw) + uintptr(2 * size_of(wide.F32x8))));
	twist: ^wide.F32x8 = (^wide.F32x8)(rawptr(uintptr(impulses_raw) + uintptr((2 + contact_count) * size_of(wide.F32x8))));
	tangent_x, tangent_y: wide.Vector3_Wide;
	tangent_x, tangent_y=simulation.constraint_kernel_build_orthonormal_basis(normal);
	friction_center_a: wide.Vector3_Wide=simulation.constraint_contact_friction_center(contacts, contact_count);
	friction_center_b: wide.Vector3_Wide=wide.vector3_wide_subtract(friction_center_a, offset_b);

	simulation.constraint_contact_tangent_apply(
	bodies,
	tangent_x,
	tangent_y,
	friction_center_a,
	friction_center_b,
	tangent^,
	active_mask,
	body_count
	);
	for contact_index: int = 0; contact_index < contact_count; contact_index += 1
	{
		contact_offset_b: wide.Vector3_Wide = wide.vector3_wide_subtract(contacts[contact_index].offset_a, offset_b);
		simulation.constraint_contact_penetration_apply(
		bodies,
		normal,
		contacts[contact_index].offset_a,
		contact_offset_b,
		penetrations[contact_index],
		active_mask,
		body_count
		);
	}
	simulation.constraint_contact_twist_apply(bodies, normal, twist^, active_mask, body_count);
	return;

}
