package profiling_and_state_export

import physics "entasis:physics"

STEPS :: 10;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	bodies: [64]physics.Body_Handle,
	profile: physics.Profile_Snapshot,
	tick: int,
	checksum: f64,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	description.profiling = true;
	c.description = description;
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia = {inverse_inertia_tensor={xx=1, yy=1, zz=1}, inverse_mass=1};
	for &body, index in c.bodies
	{
		body, status = physics.body_add(&c.world, physics.body_shapeless(inertia,
			physics.pose({f32(index), 0, 0}), physics.velocity({0.01*f32(index+1), 0, 0}), physics.body_activity(-1, 255)));
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status = physics.world_step(&c.world, TIMESTEP);
	if status == .Ok
	{
		c.tick += 1;
	}
	return status;
}

case_check :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status;
	c.profile, status = physics.world_profile_snapshot(&c.world);
	if status != .Ok || c.profile.step_index != 10 || c.profile.trace_count == 0 ||
		c.profile.stage_counts[physics.Profile_Stage.Timestep] == 0 ||
		c.profile.stage_durations_nanoseconds[physics.Profile_Stage.Timestep] <= 0
	{
		return .Invalid_Argument;
	}
	c.checksum = 0;
	for body in c.bodies
	{
		state: physics.Body_State;
		state, status = physics.body_get(&c.world, body);
		if status != .Ok
		{
			return status;
		}
		c.checksum += f64(state.pose.position.x)*f64(body.value+1);
	}
	return .Ok if c.tick == STEPS else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
