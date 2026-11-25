package large_world_precision

import physics "entasis:physics"

// select once at compile time. mixed64 authors and reads authoritative f64
// positions, while baseline/origin use float inputs
candidate_body_add :: proc(
	owner: ^Benchmark_Owner, description: physics.Body_Description,
	position: physics.Global_Position,
) -> (physics.Body_Handle, physics.Status)
{
	when PRECISION_NATIVE_GLOBAL
	{
		return physics.body_add_global(&owner.world, description, position);
	}
	else
	{
		local: physics.Vector3;
		status: physics.Status;
		local, status = candidate_local_position(owner, position);
		if status != .Ok
		{
			return {}, status;
		}
		stored: physics.Body_Description = description;
		stored.pose.position = local;
		return physics.body_add(&owner.world, stored);
	}
}

candidate_static_add :: proc(
	owner: ^Benchmark_Owner, shape: physics.Shape_Handle,
	position: physics.Global_Position, awakening: physics.Awakening_Policy,
) -> (physics.Static_Handle, physics.Status)
{
	when PRECISION_NATIVE_GLOBAL
	{
		return physics.static_add_global(&owner.world, physics.static_body(shape, physics.pose()), position, awakening);
	}
	else
	{
		local: physics.Vector3;
		status: physics.Status;
		local, status = candidate_local_position(owner, position);
		if status != .Ok
		{
			return {}, status;
		}
		return physics.static_add(&owner.world, physics.static_body(shape, physics.pose(local)), awakening);
	}
}

candidate_body_global_position :: #force_inline proc(
	owner: ^Benchmark_Owner, handle: physics.Body_Handle,
) -> (physics.Global_Position, physics.Status)
{
	when PRECISION_NATIVE_GLOBAL
	{
		pose: physics.Global_Pose;
		status: physics.Status;
		pose, status = physics.body_get_global_pose(&owner.world, handle);
		return pose.position, status;
	}
	else
	{
		body: physics.Body_Description;
		status: physics.Status;
		body, status = physics.body_get(&owner.world, handle);
		if status != .Ok
		{
			return {}, status;
		}
		return candidate_global_position(owner, body.pose.position);
	}
}

when !PRECISION_NATIVE_GLOBAL
{
	candidate_local_position :: #force_inline proc(
		owner: ^Benchmark_Owner,
		global: physics.Global_Position,
	) -> (physics.Vector3, physics.Status)
	{
		when PRECISION_CANDIDATE == "baseline"
		{
			return physics.origin_frame_to_local({}, global);
		}
		else
		{
			return physics.origin_frame_to_local(owner.frame, global);
		}
	}

	candidate_global_position :: #force_inline proc(
		owner: ^Benchmark_Owner,
		local: physics.Vector3,
	) -> (physics.Global_Position, physics.Status)
	{
		when PRECISION_CANDIDATE == "baseline"
		{
			return physics.global_position(f64(local.x), f64(local.y), f64(local.z)), .Ok;
		}
		else
		{
			return physics.origin_frame_to_global(owner.frame, local);
		}
	}

}
