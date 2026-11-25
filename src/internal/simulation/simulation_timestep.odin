// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import threading "entasis:threading"


Simulation_Timestep_Session_Request :: struct
{
	simulation: ^Simulation,
	dt:         f32,
	status:     Physics_Status,
}

simulation_timestep_session_worker :: proc "contextless" (
	worker_index: int, dispatcher: ^threading.Thread_Dispatcher_Boundary,
)
{
	_ = worker_index;
	request := (^Simulation_Timestep_Session_Request)(dispatcher.unmanaged_context);
	dispatcher.unmanaged_context = nil;
	request.status = default_timestepper_step(
		nil, request.simulation, request.dt, dispatcher,
	);
}

simulation_timestep :: proc (
	simulation: ^Simulation, dt: f32, dispatcher: ^threading.Thread_Dispatcher_Boundary = nil,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready || simulation.timestepper.step == nil
	{
		return .Disposed;
	}
	if !(dt > 0)
	{
		return .Invalid_Argument;
	}
	status := simulation_stage_validate(simulation, dispatcher);
	if status != .Ok
	{
		return status;
	}
	if simulation.solver.joint_breaks != nil && simulation.solver.joint_breaks.phase != .Idle
	{
		return .Invalid_Argument;
	}
	when PRECISION_MODE == .Double_Coordinates
	{
		if simulation.state == .Ready
		{
			status = world_precision_import_active_positions(&simulation.bodies);
			if status != .Ok
			{
				return status;
			}
		}
	}
	if simulation.triggers != nil
	{
		status = trigger_step_prepare(simulation.triggers);
		if status != .Ok
		{
			return status;
		}
	}
	if simulation.body_control != nil
	{
		status = body_control_step_prepare(simulation.body_control, dt);
		if status != .Ok
		{
			if simulation.triggers != nil
			{
				trigger_step_complete(simulation.triggers, status);
			}
			return status;
		}
	}
	if simulation.solver.joint_breaks != nil
	{
		status = joint_break_step_prepare(simulation.solver.joint_breaks);
		if status != .Ok
		{
			if simulation.body_control != nil
			{
				body_control_step_complete(simulation.body_control, status);
			}
			if simulation.triggers != nil
			{
				trigger_step_complete(simulation.triggers, status);
			}
			return status;
		}
	}
	simulation_profiler_begin_step(&simulation.profiler);
	simulation_profiler_start(&simulation.profiler, .Timestep);
	simulation.state = .Stepping;
	if simulation.timestepper.step == default_timestepper_step &&
	simulation.timestepper.user_context == nil && dispatcher != nil &&
	dispatcher.worker_count >= threading.THREAD_DISPATCHER_SESSION_MINIMUM_WORKERS &&
	dispatcher.worker_count <= threading.THREAD_DISPATCHER_SESSION_MAXIMUM_WORKERS &&
	dispatcher.dispatcher != nil &&
	dispatcher.dispatch == threading.thread_dispatcher_dispatch_boundary &&
	dispatcher.worker_pool == threading.thread_dispatcher_worker_pool_boundary
	{
		included := (^threading.Thread_Dispatcher)(dispatcher.dispatcher);
		if dispatcher == &included.boundary &&
		included.background_count + 1 == dispatcher.worker_count
		{
			request := Simulation_Timestep_Session_Request{
				simulation=simulation,
				dt=dt,
				status=.Ok,
			};
			session_status := threading.thread_dispatcher_session_entry(
				dispatcher, simulation_timestep_session_worker,
				dispatcher.worker_count, &request,
			);
			if session_status == .Ok
			{
				status = request.status;
			}
			else
			{
				status = .Invalid_Argument;
			}
		}
		else
		{
			status = simulation.timestepper.step(
				simulation.timestepper.user_context, simulation, dt, dispatcher,
			);
		}
	}
	else
	{
		status = simulation.timestepper.step(
			simulation.timestepper.user_context, simulation, dt, dispatcher,
		);
	}
	// reject malformed custom completion before any optional feature commits history
	if status == .Ok && simulation.solver.joint_breaks != nil &&
	simulation.step_index != simulation.solver.joint_breaks.prepared_step + 1
	{
		status = .Invalid_Argument;
	}
	if simulation.body_control != nil
	{
		body_control_step_complete(simulation.body_control, status);
	}
	if simulation.restitution != nil
	{
		restitution_step_complete(simulation.restitution, status);
	}
	if simulation.triggers != nil
	{
		trigger_step_complete(simulation.triggers, status);
	}
	simulation_profiler_end(&simulation.profiler, .Timestep);
	simulation.state = .Ready;
	if simulation.solver.joint_breaks != nil
	{
		joint_break_step_complete(simulation.solver.joint_breaks, status);
	}
	return status;
}

simulation_stage_validate :: proc (
	simulation: ^Simulation, dispatcher: ^threading.Thread_Dispatcher_Boundary,
) -> Physics_Status
{
	if simulation == nil ||
	(simulation.state != .Ready && simulation.state != .Stepping)
	{
		return .Disposed;
	}
	if dispatcher != nil &&
	(dispatcher.dispatch == nil || dispatcher.worker_count <= 0 ||
		dispatcher.worker_count > int(simulation.allocation_sizes.workers))
	{
			return simulation_stage_validate_worker_capacity_cold(
				simulation, dispatcher,
			);
	}
	return .Ok;
}

simulation_sleep :: proc (
	simulation: ^Simulation, dispatcher: ^threading.Thread_Dispatcher_Boundary = nil,
) -> Physics_Status
{
	status := simulation_stage_validate(simulation, dispatcher);
	if status != .Ok
	{
		return status;
	}
	when PRECISION_MODE == .Double_Coordinates
	{
		if simulation.state == .Ready
		{
			status = world_precision_import_active_positions(&simulation.bodies);
			if status != .Ok
			{
				return status;
			}
		}
	}
	simulation_profiler_start(&simulation.profiler, .Sleep);
	status = island_sleeper_update(&simulation.sleeper, dispatcher);
	simulation_profiler_end(&simulation.profiler, .Sleep);
	return status;
}

simulation_predict_bounding_boxes :: proc (
	simulation: ^Simulation, dt: f32,
	dispatcher: ^threading.Thread_Dispatcher_Boundary = nil,
) -> Physics_Status
{
	status := simulation_stage_validate(simulation, dispatcher);
	if status != .Ok
	{
		return status;
	}
	if dt <= 0
	{
		return .Invalid_Argument;
	}
	when PRECISION_MODE == .Double_Coordinates
	{
		if simulation.state == .Ready
		{
			status = world_precision_import_active_positions(&simulation.bodies);
			if status != .Ok
			{
				return status;
			}
		}
	}
	standalone_controls: ^Body_Control_Storage;
	if simulation.state == .Ready && simulation.body_control != nil
	{
		standalone_controls = simulation.body_control;
		status = body_control_step_prepare(standalone_controls, dt);
		if status != .Ok
		{
			return status;
		}
		simulation.state = .Stepping;
	}
	simulation_profiler_start(&simulation.profiler, .Predict_Bounding_Boxes);
	status = pose_integrator_prepare(&simulation.integrator, dt);
	if status == .Ok
	{
		status = broad_phase_predict_bounds(
			&simulation.broad_phase, dt, &simulation.integrator, dispatcher,
		);
	}
	simulation_profiler_end(&simulation.profiler, .Predict_Bounding_Boxes);
	if standalone_controls != nil
	{
		body_control_step_complete(standalone_controls, status);
		simulation.state = .Ready;
	}
	return status;
}

simulation_collision_detection :: proc (
	simulation: ^Simulation, dt: f32,
	dispatcher: ^threading.Thread_Dispatcher_Boundary = nil,
) -> Physics_Status
{
	status := simulation_stage_validate(simulation, dispatcher);
	if status != .Ok
	{
		return status;
	}
	if dt <= 0
	{
		return .Invalid_Argument;
	}
	when PRECISION_MODE == .Double_Coordinates
	{
		if simulation.state == .Ready
		{
			status = world_precision_import_active_positions(&simulation.bodies);
			if status != .Ok
			{
				return status;
			}
		}
	}
	standalone_controls: ^Body_Control_Storage;
	if simulation.state == .Ready && simulation.body_control != nil
	{
		standalone_controls = simulation.body_control;
		status = body_control_step_prepare(standalone_controls, dt);
		if status != .Ok
		{
			return status;
		}
		simulation.state = .Stepping;
	}
	defer
	{
		if standalone_controls != nil
		{
			if status != .Ok
			{
				body_control_step_complete(standalone_controls, status);
			}
			simulation.state = .Ready;
		}
	}
	simulation_profiler_start(&simulation.profiler, .Broad_Phase);
	status = broad_phase_update(&simulation.broad_phase, dispatcher);
	simulation_profiler_end(&simulation.profiler, .Broad_Phase);
	if status != .Ok
	{
		return status;
	}
	simulation_profiler_start(&simulation.profiler, .Collision_Detection);
	if simulation.triggers == nil
	{
		status = narrow_phase_execute(
			&simulation.narrow_phase, dispatcher, dt,
		);
	}
	else
	{
		status = trigger_collision_stage(simulation.triggers, dispatcher, dt);
	}
	simulation_profiler_end(&simulation.profiler, .Collision_Detection);
	return status;
}

simulation_solve :: proc (
	simulation: ^Simulation, dt: f32,
	dispatcher: ^threading.Thread_Dispatcher_Boundary = nil,
) -> Physics_Status
{
	status := simulation_stage_validate(simulation, dispatcher);
	if status != .Ok
	{
		return status;
	}
	if dt <= 0
	{
		return .Invalid_Argument;
	}
	when PRECISION_MODE == .Double_Coordinates
	{
		if simulation.state == .Ready
		{
			status = world_precision_import_active_positions(&simulation.bodies);
			if status != .Ok
			{
				return status;
			}
		}
	}
	standalone_controls: Reference_State = .Missing;
	if simulation.body_control != nil
	{
		status = body_control_solve_begin(simulation.body_control, dt);
		if status != .Ok
		{
			return status;
		}
		if simulation.state == .Ready
		{
			standalone_controls = .Present;
			simulation.state = .Stepping;
		}
	}
	simulation_profiler_start(&simulation.profiler, .Solve);
	substep_dt := dt / f32(simulation.solve_description.substep_count);
	status = pose_integrator_prepare(&simulation.integrator, substep_dt);
	if status == .Ok
	{
		if simulation.restitution == nil
		{
			status = solver_solve_and_integrate(
				&simulation.solver, dt, &simulation.solve_description, dispatcher,
			);
		}
		else
		{
			status = restitution_solve(simulation.restitution, dt, dispatcher);
		}
	}
	if simulation.body_control != nil
	{
		if standalone_controls == .Present || status != .Ok
		{
			body_control_step_complete(simulation.body_control, status);
		}
		else
		{
			simulation.body_control.phase = .Preview;
		}
	}
	if standalone_controls == .Present
	{
		// restitution deferred successful history publication while body controls
		// temporarily owned the Stepping state for this standalone solve
		if status == .Ok && simulation.restitution != nil
		{
			restitution_step_complete(simulation.restitution, status);
		}
		simulation.state = .Ready;
	}
	simulation_profiler_end(&simulation.profiler, .Solve);
	return status;
}

simulation_incrementally_optimize_data_structures :: proc (
	simulation: ^Simulation, dispatcher: ^threading.Thread_Dispatcher_Boundary = nil,
) -> Physics_Status
{
	status := simulation_stage_validate(simulation, dispatcher);
	if status != .Ok
	{
		return status;
	}
	when PRECISION_MODE == .Double_Coordinates
	{
		if simulation.state == .Ready
		{
			status = world_precision_import_active_positions(&simulation.bodies);
			if status != .Ok
			{
				return status;
			}
		}
	}
	simulation_profiler_start(&simulation.profiler, .Incrementally_Optimize);
	status = solver_compress(&simulation.solver, dispatcher);
	simulation_profiler_end(&simulation.profiler, .Incrementally_Optimize);
	return status;
}
