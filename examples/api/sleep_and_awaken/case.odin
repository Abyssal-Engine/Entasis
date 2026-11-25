package sleep_and_awaken

import physics "entasis:physics"

STEPS :: 9;
TIMESTEP :: f32(1.0/60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	body: physics.Body_Handle,
	tick: int,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	c.description = description;
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia = {inverse_inertia_tensor={xx=1, yy=1, zz=1}, inverse_mass=1};
	c.body, status = physics.body_add(&c.world, physics.body_shapeless(inertia, physics.pose(), {}, physics.body_activity(1, 1)));
	return status;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status;
	if c.tick<8
	{
		status = physics.world_step(&c.world, TIMESTEP);
	}
	else
	{
		status = physics.body_awaken(&c.world, c.body);
	}
	if status != .Ok
	{
		return status;
	}
	c.tick += 1;
	if c.tick==8 || c.tick==9
	{
		state: physics.Body_Activation_State;
		state, status = physics.body_activation_state(&c.world, c.body);
		if status != .Ok
		{
			return status;
		}
		expected: physics.Body_Activation_State = .Sleeping if c.tick==8 else .Active;
		if state!=expected
		{
			return .Invalid_Argument;
		}
	}
	return .Ok;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
