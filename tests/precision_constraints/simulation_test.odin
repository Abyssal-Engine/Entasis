package precision_constraints_tests

import threading "entasis:threading"

import "core:testing"
import simulation "entasis:internal/simulation"

exercise_integrated_joint :: proc(t: ^testing.T, description: ^$T, $body_count: int)
{
	for workers in ([2]int{1, 4})
	{
		for substeps in ([2]i32{1, 4})
		{
			dispatcher: threading.Thread_Dispatcher;
			testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, workers, 65536), threading.Threading_Status.Ok);
			boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
			scenes: [2]Scene;
			fixtures: [2]Joint_Fixture;
			for variant in 0 ..< 2
			{
				scene_initialize(t, &scenes[variant], 128, substeps);
				base: f64 = f64(variant) * 1e9;
				populate_joints(t, &scenes[variant], &fixtures[variant], {base, -base, base}, description, body_count);
			}
			for frame in 0 ..< 128
			{
				for variant in 0 ..< 2
				{
					testing.expect_value(t, simulation.simulation_timestep(scenes[variant].simulation, 1.0 / 64, boundary), simulation.Physics_Status.Ok);
				}
				for group in 0 ..< 17
				{
					for body in 0 ..< body_count
					{
						a: simulation.Global_Position = body_position(t, &scenes[0], fixtures[0].bodies[group][body]);
						b: simulation.Global_Position = body_position(t, &scenes[1], fixtures[1].bodies[group][body]);
						// fixed 0.1 mm position and 1 mm/s velocity budgets, below the 2 mm fixture
						testing.expectf(t, abs(b.x - 1e9 - a.x) < 1e-4 && abs(b.y + 1e9 - a.y) < 1e-4 && abs(b.z - 1e9 - a.z) < 1e-4,
							"%v workers %v substeps %v frame %v group %v body %v near %v far %v", typeid_of(T), workers, substeps, frame, group, body, a, b);
						va: simulation.Body_Velocity = body_motion(t, &scenes[0], fixtures[0].bodies[group][body]).velocity;
						vb: simulation.Body_Velocity = body_motion(t, &scenes[1], fixtures[1].bodies[group][body]).velocity;
						expect_vector(t, vb.linear, va.linear, 1e-3);
						expect_vector(t, vb.angular, va.angular, 1e-3);
					}
				}
			}
			for variant in 0 ..< 2
			{
				scene_dispose(t, &scenes[variant]);
			}
			testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
		}
	}
}

@(test)
precision_noncontact_full_simulation_substeps_and_workers :: proc(t: ^testing.T)
{
	spring: simulation.Spring_Settings = {angular_frequency=12.5, twice_damping_ratio=1.5};
	ball: simulation.Ball_Socket = {{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, spring};
	distance: simulation.Center_Distance_Constraint = {2, spring};
	area: simulation.Area_Constraint = {2, spring};
	volume: simulation.Volume_Constraint = {2, spring};
	exercise_integrated_joint(t, &ball, 2);
	exercise_integrated_joint(t, &distance, 2);
	exercise_integrated_joint(t, &area, 3);
	exercise_integrated_joint(t, &volume, 4);
}

@(test)
precision_prepared_joint_solving_and_reactions_do_not_allocate :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	fixture: Joint_Fixture;
	description: simulation.Ball_Socket = {{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, {angular_frequency=12.5, twice_damping_ratio=1.5}};
	populate_joints(t, &scene, &fixture, {1e9, -1e9, 1e9}, &description, 2);
	for _ in 0 ..< 16
	{
		testing.expect_value(t, simulation.simulation_timestep(scene.simulation, 1.0 / 64), simulation.Physics_Status.Ok);
	}
	calls: i64 = scene.tracker.total_allocation_count;
	bytes: i64 = scene.tracker.current_memory_allocated;
	for _ in 0 ..< 1024
	{
		execute_stage(t, &scene, fixture.joints[0], .Cached_Ball_Socket, .Warmstart, simulation.BALL_SOCKET_TYPE_ID, 2);
		execute_stage(t, &scene, fixture.joints[0], .Cached_Ball_Socket, .Solve, simulation.BALL_SOCKET_TYPE_ID, 2);
		samples: [8]simulation.Constraint_Reaction_Sample;
		testing.expect_value(t, simulation.constraint_capture_reaction_bundle(&scene.simulation.solver, fixture.joints[0], 0xff, 1.0 / 64, {}, &samples), simulation.Physics_Status.Ok);
	}
	testing.expect_value(t, scene.tracker.total_allocation_count, calls);
	testing.expect_value(t, scene.tracker.current_memory_allocated, bytes);
}
