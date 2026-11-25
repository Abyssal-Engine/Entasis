package precision_targets_tests

import math "entasis:math"

import "core:testing"
import simulation "entasis:internal/simulation"

Target_Kind :: enum u8
{
	Servo,
	Axis_Lock,
}

Target_Route :: enum u8
{
	Direct_Bundle,
	Registered_Bundle,
	Direct_Lane,
	Registered_Lane,
}

add_float_target :: proc(t: ^testing.T, scene: ^Scene, body: simulation.Body_Handle,
	target: math.Vector3, kind: Target_Kind, axes: u8 = 7, offset: math.Vector3 = {},
	angular_axes: u8 = 0, orientation: math.Quaternion = {0, 0, 0, 1}) -> simulation.Constraint_Handle
{
	handles: [4]simulation.Body_Handle = {body, {}, {}, {}};
	handle: simulation.Constraint_Handle;
	status: simulation.Physics_Status;
	if kind == .Servo
	{
		description: simulation.One_Body_Linear_Servo = {offset, target,
			{angular_frequency=12.5, twice_damping_ratio=1.5},
			{maximum_speed=100, maximum_force=1e6}};
		handle, status = simulation.solver_add(&scene.simulation.solver, &handles, &description);
	}
	else
	{
		testing.expect_value(t, simulation.body_axis_lock_register(&scene.simulation.solver.registry), simulation.Physics_Status.Ok);
		description: simulation.Body_Axis_Lock_Description = {position=target,
			orientation=orientation, spring_settings={angular_frequency=12.5, twice_damping_ratio=1.5}};
		for axis in 0 ..< 3
		{
			if axes & (u8(1) << u32(axis)) != 0
			{
				description.linear[axis] = 1;
			}
			if angular_axes & (u8(1) << u32(axis)) != 0
			{
				description.angular[axis] = 1;
			}
		}
		handle, status = simulation.solver_add_raw(&scene.simulation.solver, simulation.BODY_AXIS_LOCK_TYPE_ID, &handles, &description);
	}
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	return handle;
}

execute_target_stage :: proc(t: ^testing.T, scene: ^Scene, handle: simulation.Constraint_Handle,
	route: Target_Route, stage: simulation.Solver_Execution_Stage) -> simulation.Physics_Status
{
	solver: ^simulation.Solver = &scene.simulation.solver;
	batch: ^simulation.Type_Batch = constraint_batch(t, scene, handle);
	record: ^simulation.Constraint_Type_Record = &solver.registry.records[batch.type_id];
	batch_index: int = int(solver.handle_to_constraint.memory[handle.value].batch_index);
	status: simulation.Physics_Status;
	if route == .Direct_Bundle || route == .Registered_Bundle
	{
		for bundle in 0 ..< (int(batch.count) + 7) / 8
		{
			if route == .Direct_Bundle
			{
				status = simulation.solver_execute_direct_noncontact_bundle_integration(solver, batch, batch_index, bundle,
					1.0 / 64, 64, .First, stage, 0, simulation.ONE_BODY_LINEAR_SERVO_TYPE_ID, 1, .Never);
			}
			else
			{
				status = simulation.solver_execute_type_bundle_dispatch_integration(solver, batch, record, batch_index, bundle,
					1.0 / 64, 64, .First, stage, 0, .Native, .Never);
			}
			if status != .Ok
			{
				return status;
			}
		}
	}
	else
	{
		for index in 0 ..< int(batch.count)
		{
			if route == .Direct_Lane
			{
				status = simulation.solver_execute_direct_noncontact_lane_integration(solver, batch, batch_index, index,
					1.0 / 64, 64, .First, stage, 0, simulation.ONE_BODY_LINEAR_SERVO_TYPE_ID, 1, .Never);
			}
			else
			{
				status = simulation.solver_execute_type_lane_dispatch_integration(solver, batch, record, batch_index, index,
					1.0 / 64, 64, .First, stage, 0, .Native, .Never);
			}
			if status != .Ok
			{
				return status;
			}
		}
	}
	return .Ok;
}
