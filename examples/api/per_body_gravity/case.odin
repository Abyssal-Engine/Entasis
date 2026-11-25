package per_body_gravity

import physics "entasis:physics"

STEPS :: 60;
TIMESTEP :: f32(1.0 / 60.0);
GRAVITIES :: [2]physics.Vector3{{0, -2, 0}, {0, -10, 0}};
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	gravities: physics.Body_Property_Table(physics.Vector3),
	narrow_policy: physics.Default_Narrow_Policy,
	gravity_policy: physics.Per_Body_Gravity_Policy,
	bodies: [2]physics.Body_Handle,
	tick: int,
	slow_y, fast_y: f32,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status = physics.body_property_init(&c.gravities, 2);
	if status != .Ok
	{
		return status;
	}
	c.narrow_policy = physics.default_narrow_policy();
	c.gravity_policy = physics.per_body_gravity_policy(&c.gravities);
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	status = physics.world_description_set_callbacks(&description,
		physics.narrow_policy_default(&c.narrow_policy), physics.pose_policy_per_body(&c.gravity_policy));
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
	inertia: physics.Body_Inertia = {inverse_inertia_tensor={xx=1, yy=1, zz=1}, inverse_mass=1};
	gravities: [2]physics.Vector3 = GRAVITIES;
	for &body, index in c.bodies
	{
		body, status = physics.body_add(&c.world, physics.body_shapeless(inertia,
			physics.pose({f32(index), 10, 0}), {}, physics.body_activity(-1, 255)));
		if status != .Ok
		{
			return status;
		}
		status = physics.body_property_set(&c.gravities, body, gravities[index]);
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
	slow, fast: physics.Body_State;
	status: physics.Status;
	slow, status = physics.body_get(&c.world, c.bodies[0]);
	if status != .Ok
	{
		return status;
	}
	fast, status = physics.body_get(&c.world, c.bodies[1]);
	if status != .Ok
	{
		return status;
	}
	c.slow_y, c.fast_y = slow.pose.position.y, fast.pose.position.y;
	return .Ok if c.tick == STEPS && c.fast_y < c.slow_y - 2 else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	physics.body_property_destroy(&c.gravities);
	c^ = {};
}
