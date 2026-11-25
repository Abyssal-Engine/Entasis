package planetary_gravity

import physics "entasis:physics"

STEPS :: 1;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	narrow_policy: physics.Default_Narrow_Policy,
	gravity_policy: physics.Planetary_Gravity_Policy,
	body: physics.Body_Handle,
	tick: int,
	final_velocity: physics.Vector3,
	initial_velocity: physics.Vector3,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	c.narrow_policy = physics.default_narrow_policy();
	c.gravity_policy = physics.planetary_gravity_policy({}, 1200);
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	status: physics.Status = physics.world_description_set_callbacks(&description,
		physics.narrow_policy_default(&c.narrow_policy), physics.pose_policy_planetary(&c.gravity_policy));
	if status != .Ok
	{
		return status;
	}
	c.description = description;
	status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia = {inverse_inertia_tensor = {xx = 1, yy = 1, zz = 1}, inverse_mass = 1};
	c.initial_velocity = {0, 7, 0};
	c.body, status = physics.body_add(&c.world, physics.body_shapeless(inertia,
		physics.pose({20, 0, 0}), physics.velocity(c.initial_velocity), physics.body_activity(-1, 255)));
	return status;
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
	state: physics.Body_State;
	status: physics.Status;
	state, status = physics.body_get(&c.world, c.body);
	if status != .Ok || c.tick != STEPS || state.velocity.linear.x >= 0 || state.velocity.linear.y <= 0
	{
		return .Invalid_Argument;
	}
	c.final_velocity = state.velocity.linear;
	return .Ok;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
