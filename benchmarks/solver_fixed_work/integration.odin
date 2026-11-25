package solver_fixed_work

import threading "entasis:threading"
import wide "entasis:internal/wide"

import "base:runtime"
import "core:simd"
import simulation "entasis:internal/simulation"

fixed_integration_worker :: proc "contextless" (worker_index: int, dispatcher: ^threading.Thread_Dispatcher_Boundary)
{
	context = runtime.default_context();
	s: ^Fixed_State = (^Fixed_State)(dispatcher.unmanaged_context);
	count: int = len(s.initial);
	bundle_count: int = (count+7)/8;
	first: int = bundle_count*worker_index/dispatcher.worker_count;
	end: int = bundle_count*(worker_index+1)/dispatcher.worker_count;
	status: simulation.Physics_Status = .Ok;
	for bundle in first ..< end
	{
		if s.options.case_name == .Constrained_Final
		{
			job: simulation.Solver_Substep_Job = {solver=&s.solver, dt=1.0/240.0, inverse_dt=240,
				post_solve_callback_dt=1.0/60.0, post_solve_callback_substep_count=1};
			status = simulation.solver_execute_post_solve_bundle(&job, bundle, .Integrate_Constrained_Poses, worker_index);
			if status != .Ok
			{
				break;
			}
			continue;
		}
		references: wide.I32x8 = wide.I32x8(-1);
		mask: wide.I32x8 = fixed_lane_mask(s.options.layout, bundle, count);
		for lane in 0 ..< 8
		{
			index: int = bundle*8+lane;
			if index >= count
			{
				break;
			}
			encoded: i32 = i32(index);
			if s.options.case_name == .Kinematic
			{
				encoded = i32(u32(index)|simulation.BODY_REFERENCE_KINEMATIC_MASK);
			}
			references = simd.replace(references, lane, encoded);
			if s.options.case_name == .Nonconserving
			{
				s.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].dynamics_state.memory[index] = s.initial[index];
			}
		}
		for substep in 0 ..< 4
		{
			phase: simulation.Solver_Substep_Phase = .First if substep == 0 else .Continuation;
			if s.options.case_name == .Kinematic
			{
				simulation.solver_integrate_kinematic_lanes(&s.solver, references, mask, 1.0/240.0, phase, worker_index);
			}
			else
			{
				position: wide.Vector3_Wide;
				orientation: wide.Quaternion_Wide;
				velocity: simulation.Body_Velocity_Wide;
				inertia: simulation.Body_Inertia_Wide;
				position, orientation, velocity, inertia = simulation.bodies_gather_active_trusted(
					&s.bodies, references, .Local, simulation.BODY_ACCESS_ALL);
				_ = simulation.solver_integrate_constraint_body(&s.solver, references, mask,
					1.0/240.0, phase, worker_index, &position, &orientation, &velocity, inertia);
			}
		}
	}
	s.worker_statuses[worker_index] = status;
}

fixed_execute :: proc(s: ^Fixed_State, dispatcher: ^threading.Thread_Dispatcher_Boundary = nil) -> simulation.Physics_Status
{
	switch s.options.case_name
	{
	case .Convex, .Cached_Convex, .Nonconvex, .Joints:
		status: simulation.Physics_Status = simulation.pose_integrator_prepare(&s.integrator, 1.0/(60*f32(s.options.substeps)));
		if status != .Ok
		{
			return status;
		}
		solve: simulation.Solve_Description = {velocity_iteration_count=i32(s.options.velocity_iterations), substep_count=i32(s.options.substeps), fallback_batch_threshold=64};
		return simulation.solver_solve(&s.solver, 1.0/60.0, &solve, dispatcher);
	case .Pose:
		status: simulation.Physics_Status = simulation.pose_integrator_prepare(&s.integrator, 1.0/60.0);
		if status != .Ok
		{
			return status;
		}
		return simulation.pose_integrator_integrate_poses(&s.integrator, 1.0/60.0, .Missing, dispatcher);
	case .Free_Final:
		return simulation.pose_integrator_integrate_after_substepping(&s.integrator, 1.0/60.0, 4, dispatcher);
	case .Nonconserving, .Constrained_Final, .Kinematic:
		status: simulation.Physics_Status = simulation.pose_integrator_prepare(&s.integrator, 1.0/240.0);
		if status != .Ok
		{
			return status;
		}
		if dispatcher == nil
		{
			serial: threading.Thread_Dispatcher_Boundary = {worker_count=1, unmanaged_context=s};
			fixed_integration_worker(0, &serial);
			return s.worker_statuses[0];
		}
		if dispatcher.dispatch(dispatcher, fixed_integration_worker, dispatcher.worker_count, s) != .Ok
		{
			return .Capacity_Missing;
		}
		for worker in 0 ..< dispatcher.worker_count
		{
			if s.worker_statuses[worker] != .Ok
			{
				return s.worker_statuses[worker];
			}
		}
		return .Ok;
	case .Conserving:
		return .Invalid_Argument;
	}
	unreachable();
}
