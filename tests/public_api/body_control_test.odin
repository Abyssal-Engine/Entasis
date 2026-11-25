package public_api_tests

import extension_fixtures "entasis_tools:physics/extension_fixtures"
import math "entasis:math"
import threading "entasis:threading"
import "base:runtime"
import core_math "core:math"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Body_Control_Target_Cancellation :: enum
{
	Clear,
	Disable,
	Clear_After_Velocity_Edit,
	Disable_After_Velocity_Edit,
	Sleeping_Clear,
	Sleeping_Disable,
}

@(test)
body_control_replaced_expired_target_cancellation :: proc (t: ^testing.T)
{
	for cancellation in Body_Control_Target_Cancellation
	{
		description: physics.World_Description = small_world_description();
		description.gravity = {};
		description.damping = {};
		world: physics.World;
		if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
		{
			return;
		}
		defer physics.world_destroy(&world);
		shape: physics.Shape_Handle;
		status: physics.Status;
		shape, status = physics.shape_add(&world, physics.sphere(1));
		testing.expect_value(t, status, physics.Status.Ok);
		body: physics.Body_Handle;
		body, status = physics.body_add(&world, physics.body_kinematic(shape, physics.pose(), {}, physics.body_activity(-1, 255)));
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_kinematic_target(&world, body, physics.pose({2, 0, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
		if cancellation == .Sleeping_Clear || cancellation == .Sleeping_Disable
		{
			handles: [1]physics.Body_Handle = {body};
			testing.expect_value(t, physics.bodies_sleep_group(&world, handles[:]), physics.Status.Ok);
		}
		expected_velocity: physics.Body_Velocity;
		if cancellation == .Clear_After_Velocity_Edit || cancellation == .Disable_After_Velocity_Edit
		{
			expected_velocity = physics.velocity({7, 0, 0});
			testing.expect_value(t, physics.body_set_velocity(&world, body, expected_velocity), physics.Status.Ok);
		}
		testing.expect_value(t, physics.body_set_kinematic_target(&world, body, physics.pose({4, 0, 0})), physics.Status.Ok);
		if cancellation == .Clear || cancellation == .Clear_After_Velocity_Edit || cancellation == .Sleeping_Clear
		{
			testing.expect_value(t, physics.body_clear_kinematic_target(&world, body), physics.Status.Ok);
		}
		else
		{
			testing.expect_value(t, physics.world_disable_body_control(&world), physics.Status.Ok);
		}
		value: physics.Body_Description;
		value, status = physics.body_get(&world, body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, value.velocity, expected_velocity);
		testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
		value, status = physics.body_get(&world, body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, value.velocity, expected_velocity);
		testing.expect(t, abs(value.pose.position.x - (2 + expected_velocity.linear.x * 0.5)) < 1e-5);
	}
}

@(test)
body_control_standalone_solve_commits_restitution :: proc (t: ^testing.T)
{
	scene: Restitution_Test_Scene;
	if !testing.expect_value(t, restitution_test_scene(&scene), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&scene.world);
	configuration: physics.Restitution_Configuration = physics.restitution_configuration_default();
	configuration.fallback = {0.5, 1};
	testing.expect_value(t, physics.world_enable_restitution(&scene.world, configuration), physics.Status.Ok);
	testing.expect_value(t, physics.world_enable_body_control(&scene.world), physics.Status.Ok);
	// the existing iterative box solver is the numerical reference. body-control
	// participation must preserve its bounce, including the second rearmed impact
	control: Restitution_Test_Scene;
	if !testing.expect_value(t, restitution_test_scene(&control), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&control.world);
	testing.expect_value(t, physics.world_enable_restitution(&control.world, configuration), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_pose(&control.world, control.body, physics.pose({0, 2, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_velocity(&control.world, control.body, physics.velocity({0, -10, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.world_stage_predict_bounds(&control.world, 1.0/60), physics.Status.Ok);
	testing.expect_value(t, physics.world_stage_collision_detection(&control.world, 1.0/60), physics.Status.Ok);
	testing.expect_value(t, physics.world_stage_solve(&control.world, 1.0/60), physics.Status.Ok);
	control_value: physics.Body_Description;
	control_status: physics.Status;
	control_value, control_status = physics.body_get(&control.world, control.body);
	testing.expect_value(t, control_status, physics.Status.Ok);
	testing.expect(t, control_value.velocity.linear.y > 0);
	for _ in 0 ..< 2
	{
		// separate the pair before rearming the next physical impact
		testing.expect_value(t, physics.body_set_pose(&scene.world, scene.body, physics.pose({0, 5, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_velocity(&scene.world, scene.body, {}), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&scene.world, 1.0/60), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_pose(&scene.world, scene.body, physics.pose({0, 2, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_velocity(&scene.world, scene.body, physics.velocity({0, -10, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.world_stage_predict_bounds(&scene.world, 1.0/60), physics.Status.Ok);
		testing.expect_value(t, physics.world_stage_collision_detection(&scene.world, 1.0/60), physics.Status.Ok);
		stats: physics.World_Stats;
		status: physics.Status;
		stats, status = physics.world_stats(&scene.world);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, stats.active_constraints > 0);
		testing.expect_value(t, physics.world_stage_solve(&scene.world, 1.0/60), physics.Status.Ok);
		testing.expect_value(t, physics.restitution_set(&scene.world, scene.body_reference, {0.5, 1}), physics.Status.Ok);
		testing.expect_value(t, physics.restitution_reserve(&scene.world, 32, 128), physics.Status.Ok);
		testing.expect_value(t, physics.restitution_remove(&scene.world, scene.body_reference), physics.Status.Ok);
		value: physics.Body_Description;
		value, status = physics.body_get(&scene.world, scene.body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, value.velocity.linear.y, control_value.velocity.linear.y);
	}
}

body_control_test_body :: proc (world: ^physics.World, position: physics.Vector3 = {}) -> (physics.Body_Handle, physics.Status)
{
	shape: physics.Shape_Handle;
	status: physics.Status;
	shape, status = physics.shape_add(world, physics.sphere(1));
	if status != .Ok
	{
		return {}, status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_inertia(physics.sphere(1), 2);
	if status != .Ok
	{
		return {}, status;
	}
	return physics.body_add(world, physics.body_dynamic(shape, inertia, physics.pose(position), {}, physics.body_activity(-1, 255)));
}

@(test)
body_control_force_duration_modes_and_legacy_impulses :: proc (t: ^testing.T)
{
	for substeps in ([3]i32{1, 4, 8})
	{
		for workers in ([2]i32{1, 2})
		{
			description: physics.World_Description = small_world_description();
			description.gravity = {};
			description.damping = {};
			description.solve.substeps = substeps;
			description.threading.worker_count = workers;
			world: physics.World;
			if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
			{
				return;
			}
			defer physics.world_destroy(&world);
			simulation_value: ^simulation.Simulation;
			simulation_value, _ = physics.world_borrow_simulation(&world);
			original: simulation.Pose_Integrator_Callbacks = simulation_value.integrator.callbacks;
			testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
			testing.expect_value(t, simulation_value.integrator.callbacks.integrate_velocity, original.integrate_velocity);
			bodies: [13]physics.Body_Handle;
			for index in 0 ..< len(bodies)
			{
				bodies[index], _ = body_control_test_body(&world, {f32(index)*10, 0, 0});
				testing.expect_value(t, physics.body_add_force(&world, bodies[index], {4, 0, 0}), physics.Status.Ok);
				testing.expect_value(t, physics.body_add_force(&world, bodies[index], {2, 0, 0}, .Acceleration), physics.Status.Ok);
				testing.expect_value(t, physics.body_add_torque(&world, bodies[index], {0, 0, 2}), physics.Status.Ok);
			}
			testing.expect_value(t, physics.world_step(&world, 0.25), physics.Status.Ok);
			for body in bodies
			{
				value: physics.Body_Description;
				value, _ = physics.body_get(&world, body);
				testing.expect(t, abs(value.velocity.linear.x-1) < 2e-5);
				testing.expect(t, abs(value.velocity.angular.z-0.625) < 2e-5);
			}
			testing.expect_value(t, simulation_value.body_control.inputs.count, 0);
			testing.expect_value(t, simulation_value.integrator.callbacks.integrate_velocity, original.integrate_velocity);
			testing.expect_value(t, physics.world_step(&world, 0.25), physics.Status.Ok);
			value: physics.Body_Description;
			value, _ = physics.body_get(&world, bodies[0]);
			testing.expect(t, abs(value.velocity.linear.x-1) < 2e-5);
			testing.expect_value(t, physics.body_apply_linear_impulse(&world, bodies[0], {2, 0, 0}), physics.Status.Ok);
			value, _ = physics.body_get(&world, bodies[0]);
			testing.expect(t, abs(value.velocity.linear.x-2) < 2e-5);
		}
	}
}

@(test)
body_control_world_point_wrench_and_input_validation :: proc (t: ^testing.T)
{
	description: physics.World_Description = small_world_description();
	description.gravity = {};
	description.damping = {};
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	body: physics.Body_Handle;
	body, _ = body_control_test_body(&world, {10, 20, 30});
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	testing.expect_value(t, physics.body_add_force_at_position(&world, body, {4, 0, 0}, {10, 21, 30}), physics.Status.Ok);
	testing.expect_value(t, physics.body_add_force(&world, body, {core_math.nan_f32(), 0, 0}), physics.Status.Invalid_Argument);
	testing.expect_value(t, physics.body_add_torque(&world, body, {0, 0, 0}, physics.Body_Input_Mode(255)), physics.Status.Invalid_Argument);
	testing.expect_value(t, physics.world_step(&world, 0.25), physics.Status.Ok);
	value: physics.Body_Description;
	value, _ = physics.body_get(&world, body);
	testing.expect(t, abs(value.velocity.linear.x-0.5)<1e-5);
	testing.expect(t, abs(value.velocity.angular.z+1.25)<1e-5);
}

@(test)
body_control_sleep_pending_zero_inputs_and_handle_reuse :: proc (t: ^testing.T)
{
	description: physics.World_Description = small_world_description();
	description.gravity = {};
	description.damping = {};
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	body: physics.Body_Handle;
	body, _ = body_control_test_body(&world);
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	group: [1]physics.Body_Handle = {body};
	sleep_status: physics.Status = physics.bodies_sleep_group(&world, group[:]);
	testing.expect_value(t, sleep_status, physics.Status.Ok);
	testing.expect_value(t, physics.body_add_force(&world, body, {}), physics.Status.Ok);
	state: bool;
	state, _ = physics.body_is_sleeping(&world, body);
	testing.expect(t, state);
	testing.expect_value(t, physics.body_add_force(&world, body, {8, 0, 0}, .Force, .Preserve_Sleep), physics.Status.Ok);
	sleep_simulation: ^simulation.Simulation;
	sleep_simulation, _ = physics.world_borrow_simulation(&world);
	testing.expect_value(t, sleep_simulation.body_control.activation, simulation.Reference_State.Missing);
	testing.expect_value(t, sleep_simulation.integrator.callbacks.integrate_velocity, sleep_simulation.body_control.callbacks.integrate_velocity);
	for step in 0 ..< 3
	{
		_ = step;
		testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
	}
	testing.expect_value(t, physics.body_awaken(&world, body), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
	value: physics.Body_Description;
	value, _ = physics.body_get(&world, body);
	testing.expect(t, abs(value.velocity.linear.x-2)<1e-5);
	testing.expect_value(t, physics.body_add_force(&world, body, {100, 0, 0}), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_damping(&world, body, {linear=2}), physics.Status.Ok);
	testing.expect_value(t, physics.body_remove(&world, body), physics.Status.Ok);
	replacement: physics.Body_Handle;
	replacement, _ = body_control_test_body(&world);
	testing.expect_value(t, replacement, body);
	testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
	value, _ = physics.body_get(&world, replacement);
	testing.expect_value(t, value.velocity.linear, physics.Vector3{});
	damping: physics.Body_Damping;
	result: physics.Status;
	damping, result = physics.body_get_damping(&world, replacement);
	testing.expect_value(t, result, physics.Status.Ok);
	testing.expect_value(t, damping, physics.Body_Damping{});
}

@(test)
body_control_damping_additional_override_and_masks :: proc (t: ^testing.T)
{
	for mode in ([2]physics.Body_Damping_Mode{.Additional, .Override})
	{
		for substeps in ([2]i32{1, 4})
		{
			description: physics.World_Description = small_world_description();
			description.gravity = {};
			description.damping = {linear=0.5, angular=0.5};
			description.solve.substeps = substeps;
			world: physics.World;
			if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
			{
				return;
			}
			defer physics.world_destroy(&world);
			body: physics.Body_Handle;
			body, _ = body_control_test_body(&world);
			other: physics.Body_Handle;
			other, _ = body_control_test_body(&world, {10, 0, 0});
			testing.expect_value(t, physics.body_set_velocity(&world, body, physics.velocity({10, 0, 0}, {0, 0, 10})), physics.Status.Ok);
			testing.expect_value(t, physics.body_set_velocity(&world, other, physics.velocity({10, 0, 0})), physics.Status.Ok);
			testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
			testing.expect_value(t, physics.body_set_damping(&world, body, {linear=2, angular=3, mode=mode}), physics.Status.Ok);
			testing.expect_value(t, physics.world_step(&world, 1), physics.Status.Ok);
			value: physics.Body_Description;
			value, _ = physics.body_get(&world, body);
			factor: f32 = 1;
			if mode == .Additional
			{
				factor = 0.5;
			}
			testing.expect(t, abs(value.velocity.linear.x-10*factor*f32(core_math.exp(-2.0)))<2e-5);
			testing.expect(t, abs(value.velocity.angular.z-10*factor*f32(core_math.exp(-3.0)))<2e-5);
			unchanged: physics.Body_Description;
			unchanged, _ = physics.body_get(&world, other);
			testing.expect(t, abs(unchanged.velocity.linear.x-5)<1e-5);
		}
	}
}

@(test)
body_control_kinematic_target_rotation_expiration_and_explicit_velocity :: proc (t: ^testing.T)
{
	for substeps in ([3]i32{1, 4, 8})
	{
		description: physics.World_Description = small_world_description();
		description.gravity = {};
		description.damping = {};
		description.solve.substeps = substeps;
		world: physics.World;
		if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
		{
			return;
		}
		defer physics.world_destroy(&world);
		shape: physics.Shape_Handle;
		shape, _ = physics.shape_add(&world, physics.box(2, 2, 2));
		body: physics.Body_Handle;
		body, _ = physics.body_add(&world, physics.body_kinematic(shape, physics.pose(), {}, physics.body_activity(-1, 255)));
		testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
		target: physics.Rigid_Pose = physics.pose({2, 3, 4}, {0, f32(core_math.sin(0.5)), 0, f32(core_math.cos(0.5))});
		testing.expect_value(t, physics.body_add_force(&world, body, {1, 0, 0}), physics.Status.Invalid_Argument);
		testing.expect_value(t, physics.body_set_kinematic_target(&world, body, target), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
		value: physics.Body_Description;
		value, _ = physics.body_get(&world, body);
		testing.expect(t, math.vector3_length(math.vector3_subtract(value.pose.position, target.position))<2e-4);
		testing.expect(t, abs(value.pose.orientation.y-target.orientation.y)<2e-4);
		testing.expect(t, abs(value.velocity.angular.y-2)<2e-4);
		result: physics.Status;
		_, result = physics.body_get_kinematic_target(&world, body);
		testing.expect_value(t, result, physics.Status.Not_Found);
		testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
		value, _ = physics.body_get(&world, body);
		testing.expect_value(t, value.velocity.linear, physics.Vector3{});
		testing.expect_value(t, value.velocity.angular, physics.Vector3{});
		testing.expect(t, math.vector3_length(math.vector3_subtract(value.pose.position, target.position))<2e-4);
		target.position.x += 1;
		testing.expect_value(t, physics.body_set_kinematic_target(&world, body, target), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_velocity(&world, body, physics.velocity({7, 0, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
		value, _ = physics.body_get(&world, body);
		testing.expect(t, abs(value.velocity.linear.x-7)<1e-5);
	}
}

Body_Control_Test_Step :: enum u8
{
	Before, After, Success, Two_Solves,
}

Body_Control_Test_Context :: struct
{
	mode: Body_Control_Test_Step,
}

body_control_test_step :: proc "contextless" (
	user_context: rawptr, simulation_value: ^simulation.Simulation, dt: f32, dispatcher: ^threading.Thread_Dispatcher_Boundary,
) -> simulation.Physics_Status
{
	context = runtime.default_context();
	state: ^Body_Control_Test_Context = (^Body_Control_Test_Context)(user_context);
	if state.mode == .Before
	{
		return .Capacity_Missing;
	}
	h: f32 = dt;
	if state.mode == .Two_Solves
	{
		h = dt*0.5;
	}
	status: simulation.Physics_Status = simulation.simulation_solve(simulation_value, h, dispatcher);
	if status != .Ok
	{
		return status;
	}
	if state.mode == .After
	{
		return .Capacity_Missing;
	}
	if state.mode == .Two_Solves
	{
		status = simulation.simulation_solve(simulation_value, h, dispatcher);
		if status != .Ok
		{
			return status;
		}
	}
	simulation_value.step_index += 1;
	return .Ok;
}

@(test)
body_control_custom_failure_no_replay_and_manual_stages :: proc (t: ^testing.T)
{
	state: Body_Control_Test_Context;
	description: physics.World_Description = small_world_description();
	description.gravity = {};
	description.damping = {};
	description.timestepper = physics.timestepper(body_control_test_step, &state);
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	body: physics.Body_Handle;
	body, _ = body_control_test_body(&world);
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	testing.expect_value(t, physics.body_add_force(&world, body, {8, 0, 0}), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Capacity_Missing);
	value: physics.Body_Description;
	value, _ = physics.body_get(&world, body);
	testing.expect_value(t, value.velocity.linear, physics.Vector3{});
	state.mode = .After;
	testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Capacity_Missing);
	value, _ = physics.body_get(&world, body);
	testing.expect(t, abs(value.velocity.linear.x-2)<1e-5);
	state.mode = .Success;
	testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
	value, _ = physics.body_get(&world, body);
	testing.expect(t, abs(value.velocity.linear.x-2)<1e-5);
	state.mode = .Two_Solves;
	testing.expect_value(t, physics.body_add_force(&world, body, {8, 0, 0}), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
	value, _ = physics.body_get(&world, body);
	testing.expect(t, abs(value.velocity.linear.x-4)<1e-5);
	testing.expect_value(t, physics.body_add_force(&world, body, {8, 0, 0}), physics.Status.Ok);
	testing.expect_value(t, physics.world_stage_solve(&world, 0.5), physics.Status.Ok);
	value, _ = physics.body_get(&world, body);
	testing.expect(t, abs(value.velocity.linear.x-6)<1e-5);
	testing.expect_value(t, physics.world_stage_solve(&world, 0.5), physics.Status.Ok);
	value, _ = physics.body_get(&world, body);
	testing.expect(t, abs(value.velocity.linear.x-6)<1e-5);
}

@(test)
body_control_owned_reservation_failure_and_warm_steps :: proc (t: ^testing.T)
{
	tracker: allocation_test_tracker;
	description: physics.World_Description = small_world_description();
	description.gravity = {};
	description.damping = {};
	description.allocator = allocation_test_allocator(&tracker);
	world: physics.World;
	if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
	{
		return;
	}
	body: physics.Body_Handle;
	body, _ = body_control_test_body(&world);
	before: int = tracker.requests;
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	requests: int = tracker.requests-before;
	testing.expect_value(t, physics.body_add_force(&world, body, {1, 0, 0}), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
	tracker.fail_from = tracker.requests+1;
	before = tracker.requests;
	for step in 0 ..< 100
	{
		_ = step;
		testing.expect_value(t, physics.body_control_reserve(&world, 1, 1), physics.Status.Ok);
		testing.expect_value(t, physics.body_add_force(&world, body, {1, 0, 0}), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
	}
	testing.expect_value(t, tracker.requests, before);
	testing.expect_value(t, physics.body_set_damping(&world, body, {linear=2}), physics.Status.Ok);
	testing.expect_value(t, physics.body_control_reserve(&world, 4096, 4096), physics.Status.Capacity_Missing);
	damping: physics.Body_Damping;
	status: physics.Status;
	damping, status = physics.body_get_damping(&world, body);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, damping.linear, f32(2));
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	allocation_test_empty(t, &tracker);
	for fail in 1 ..= requests
	{
		tracker = {};
		world = nil;
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		tracker.fail_from = tracker.requests+fail;
		result: physics.Status = physics.world_enable_body_control(&world);
		testing.expect(t, result == .Ok || result == .Capacity_Missing);
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		allocation_test_empty(t, &tracker);
	}
}

@(test)
body_control_constrained_fallback_restitution_responsibilities :: proc (t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		for substeps in ([2]i32{1, 4})
		{
			for bounce in 0 ..< 2
			{
				description: physics.World_Description = small_world_description();
				description.gravity = {};
				description.damping = {};
				description.threading.worker_count = workers;
				description.solve = {velocity_iterations=4, substeps=substeps, fallback_batch_threshold=1};
				world: physics.World;
				if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
				{
					return;
				}
				defer physics.world_destroy(&world);
				type_id: physics.Constraint_Type_ID;
				registration_status: physics.Status;
				type_id, registration_status = register_velocity_target_constraint(t, &world);
				if registration_status != .Ok
				{
					return;
				}
				target: Velocity_Target_Constraint;
				bodies: [17]physics.Body_Handle;
				for &body, index in bodies
				{
					body, _ = body_control_test_body(&world, {f32(index)*5, 0, 0});
					for _ in 0 ..< 3
					{
						status: physics.Status;
						_, status = physics.custom_constraint_add_typed(&world, bodies[index:index+1], type_id, &target);
						testing.expect_value(t, status, physics.Status.Ok);
					}
				}
				testing.expect_value(t, physics.world_enable_body_control(&world, {32, 32}), physics.Status.Ok);
				if bounce != 0
				{
					config: physics.Restitution_Configuration = physics.restitution_configuration_default();
					config.fallback = {0.5, 1};
					testing.expect_value(t, physics.world_enable_restitution(&world, config), physics.Status.Ok);
				}
				for body in bodies
				{
					testing.expect_value(t, physics.body_add_force(&world, body, {0, 8, 0}), physics.Status.Ok);
					testing.expect_value(t, physics.body_add_torque(&world, body, {0, 0, 2}), physics.Status.Ok);
				}
				testing.expect_value(t, physics.world_step(&world, 0.25), physics.Status.Ok);
				for body in bodies
				{
					value: physics.Body_Description;
					status: physics.Status;
					value, status = physics.body_get(&world, body);
					testing.expect_value(t, status, physics.Status.Ok);
					testing.expectf(t, abs(value.velocity.linear.y-1)<2e-5, "substeps=%d bounce=%d vy=%v", substeps, bounce, value.velocity.linear.y);
					testing.expect(t, abs(value.velocity.angular.z-0.625)<2e-5);
				}
				simulation_value: ^simulation.Simulation;
				simulation_value, _ = physics.world_borrow_simulation(&world);
				testing.expect_value(t, simulation_value.body_control.inputs.count, 0);
				testing.expect(t, simulation_value.solver.active_set.batch_count>simulation_value.solver.fallback_batch_index);
				for body in bodies
				{
					testing.expect_value(t, physics.body_set_damping(&world, body, {linear=2, angular=3}), physics.Status.Ok);
				}
				testing.expect_value(t, physics.world_step(&world, 0.25), physics.Status.Ok);
				for body in bodies
				{
					value: physics.Body_Description;
					value, _ = physics.body_get(&world, body);
					testing.expect(t, abs(value.velocity.linear.y-f32(core_math.exp(-0.5)))<2e-5);
					testing.expect(t, abs(value.velocity.angular.z-0.625*f32(core_math.exp(-0.75)))<2e-5);
				}
			}
		}
	}
}

@(test)
body_control_manual_preview_target_contact_and_disable :: proc (t: ^testing.T)
{
	for substeps in ([2]i32{1, 4})
	{
		description: physics.World_Description = small_world_description();
		description.gravity = {};
		description.damping = {};
		description.solve.substeps = substeps;
		world: physics.World;
		if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
		{
			return;
		}
		defer physics.world_destroy(&world);
		shape: physics.Shape_Handle;
		shape, _ = physics.shape_add(&world, physics.sphere(1));
		kinematic: physics.Body_Handle;
		kinematic, _ = physics.body_add(&world, physics.body_kinematic(shape, physics.pose(), {}, physics.body_activity(-1, 255)));
		body: physics.Body_Handle;
		body, _ = body_control_test_body(&world, {2, 0, 0});
		testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
		target: physics.Rigid_Pose = physics.pose({1, 0, 0});
		testing.expect_value(t, physics.body_set_kinematic_target(&world, kinematic, target), physics.Status.Ok);
		testing.expect_value(t, physics.world_stage_predict_bounds(&world, 0.5), physics.Status.Ok);
		pending: physics.Rigid_Pose;
		result: physics.Status;
		pending, result = physics.body_get_kinematic_target(&world, kinematic);
		testing.expect_value(t, result, physics.Status.Ok);
		testing.expect_value(t, pending, target);
		before: physics.Body_Description;
		before, _ = physics.body_get(&world, kinematic);
		testing.expect_value(t, before.velocity.linear, physics.Vector3{});
		testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
		pushed: physics.Body_Description;
		pushed, _ = physics.body_get(&world, body);
		testing.expect(t, pushed.velocity.linear.x>1.5);
		moved: physics.Body_Description;
		moved, _ = physics.body_get(&world, kinematic);
		testing.expect(t, abs(moved.pose.position.x-1)<1e-5);
		testing.expect_value(t, physics.world_disable_body_control(&world), physics.Status.Ok);
		moved, _ = physics.body_get(&world, kinematic);
		testing.expect_value(t, moved.velocity.linear, physics.Vector3{});
		testing.expect_value(t, physics.world_step(&world, 0.5), physics.Status.Ok);
		moved, _ = physics.body_get(&world, kinematic);
		testing.expect(t, abs(moved.pose.position.x-1)<1e-5);
	}
}

Body_Control_Callback_State :: struct
{
	world: ^physics.World, body: physics.Body_Handle, disposed, attempted: i32,
}

body_control_test_initialize :: proc "contextless" (raw: rawptr, simulation_value: ^simulation.Simulation) -> simulation.Physics_Status
{
	_, _ = raw, simulation_value;
	return .Ok;
}

body_control_test_prepare :: proc "contextless" (raw: rawptr, dt: f32) -> simulation.Physics_Status
{
	context = runtime.default_context();
	state: ^Body_Control_Callback_State = (^Body_Control_Callback_State)(raw);
	state.attempted += 1;
	if physics.body_add_force(state.world, state.body, {1, 0, 0}) != .Invalid_Argument
	{
		return .Capacity_Missing;
	}
	return .Ok if dt>0 else .Invalid_Argument;
}

body_control_test_velocity :: extension_fixtures.linear_velocity_half;

body_control_test_dispose :: proc "contextless" (raw: rawptr)
{
	(^Body_Control_Callback_State)(raw).disposed += 1;
}

@(test)
body_control_custom_callback_composition_and_manual_reentry :: proc (t: ^testing.T)
{
	world: physics.World;
	state: Body_Control_Callback_State = {world=&world};
	description: physics.World_Description = small_world_description();
	description.gravity = {};
	description.damping = {};
	description.pose_callbacks = {initialize=body_control_test_initialize, prepare_for_integration=body_control_test_prepare,
		integrate_velocity=body_control_test_velocity, dispose=body_control_test_dispose, user_context=&state};
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	state.body, _ = body_control_test_body(&world);
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_velocity(&world, state.body, physics.velocity({10, 0, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_damping(&world, state.body, {linear=2, mode=.Override}), physics.Status.Invalid_Argument);
	testing.expect_value(t, physics.body_set_damping(&world, state.body, {linear=2}), physics.Status.Ok);
	testing.expect_value(t, physics.world_stage_predict_bounds(&world, 1), physics.Status.Ok);
	testing.expect_value(t, physics.world_stage_solve(&world, 1), physics.Status.Ok);
	value: physics.Body_Description;
	value, _ = physics.body_get(&world, state.body);
	testing.expect(t, abs(value.velocity.linear.x-5*f32(core_math.exp(-2.0)))<2e-5);
	testing.expect(t, state.attempted>=2);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	testing.expect_value(t, state.disposed, i32(1));
}

@(test)
body_control_target_preflight_and_prepared_cancellation :: proc (t: ^testing.T)
{
	description: physics.World_Description = small_world_description();
	description.gravity={};
	description.damping={};
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	shape: physics.Shape_Handle;
	shape, _ = physics.shape_add(&world, physics.sphere(1));
	bodies: [2]physics.Body_Handle;
	for &body, index in bodies
	{
		body, _=physics.body_add(&world, physics.body_kinematic(shape, physics.pose({0, f32(index)*10, 0}), {}, physics.body_activity(-1, 255)));
	}
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_kinematic_target(&world, bodies[0], physics.pose({1, 0, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_kinematic_target(&world, bodies[1], physics.pose({2e38, 10, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 1e-20), physics.Status.Invalid_Argument);
	for body in bodies
	{
		value: physics.Body_Description;
		value, _ = physics.body_get(&world, body);
		testing.expect_value(t, value.velocity.linear, physics.Vector3{});
		status: physics.Status;
		_, status = physics.body_get_kinematic_target(&world, body);
		testing.expect_value(t, status, physics.Status.Ok);
	}
	testing.expect_value(t, physics.body_clear_kinematic_target(&world, bodies[1]), physics.Status.Ok);
	testing.expect_value(t, physics.world_stage_predict_bounds(&world, 0.5), physics.Status.Ok);
	testing.expect_value(t, physics.world_stage_collision_detection(&world, 0.5), physics.Status.Ok);
	prepared: physics.Body_Description;
	prepared, _ = physics.body_get(&world, bodies[0]);
	testing.expect(t, abs(prepared.velocity.linear.x-2)<1e-5);
	testing.expect_value(t, physics.body_clear_kinematic_target(&world, bodies[0]), physics.Status.Ok);
	prepared, _=physics.body_get(&world, bodies[0]);
	testing.expect_value(t, prepared.velocity.linear, physics.Vector3{});
	testing.expect_value(t, physics.world_stage_solve(&world, 0.5), physics.Status.Ok);
	prepared, _=physics.body_get(&world, bodies[0]);
	testing.expect_value(t, prepared.pose.position, physics.Vector3{});
}

@(test)
body_control_rotated_anisotropic_torque_matches_world_impulse :: proc (t: ^testing.T)
{
	description: physics.World_Description=small_world_description();
	description.gravity={};
	description.damping={};
	world:physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	shape: physics.Shape_Handle;
	shape, _ = physics.shape_add(&world, physics.box(2, 4, 6));
	inertia: physics.Body_Inertia;
	inertia, _ = physics.shape_inertia(physics.box(2, 4, 6), 3);
	orientation:physics.Quaternion={0, 0, f32(core_math.sin(0.4)), f32(core_math.cos(0.4))};
	first: physics.Body_Handle;
	first, _ = physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({0, 0, 0}, orientation), {}, physics.body_activity(-1, 255)));
	second: physics.Body_Handle;
	second, _ = physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({20, 0, 0}, orientation), {}, physics.body_activity(-1, 255)));
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	testing.expect_value(t, physics.body_add_torque(&world, first, {2, 3, 4}), physics.Status.Ok);
	testing.expect_value(t, physics.body_apply_angular_impulse(&world, second, {0.02, 0.03, 0.04}), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
	a: physics.Body_Description;
	a, _ = physics.body_get(&world, first);
	b: physics.Body_Description;
	b, _ = physics.body_get(&world, second);
	testing.expect(t, math.vector3_length(math.vector3_subtract(a.velocity.angular, b.velocity.angular))<2e-6);
}
