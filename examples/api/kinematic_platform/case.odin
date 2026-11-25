package kinematic_platform

import physics "entasis:physics"

STEPS :: 60;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	bodies: [2]physics.Body_Handle,
	tick: int,
	platform_y, passenger_y: f32,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	c.description = physics.world_description_default();
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	platform_shape, passenger_shape: physics.Shape_Handle;
	platform_shape, status = physics.shape_add(&c.world, physics.box(4, 0.5, 4));
	if status != .Ok
	{
		return status;
	}
	passenger_shape, status = physics.shape_add(&c.world, physics.box(0.75, 0.75, 0.75));
	if status != .Ok
	{
		return status;
	}
	c.bodies[0], status = physics.body_add(&c.world, physics.body_kinematic(platform_shape,
		physics.pose({0, 0, 0}), physics.velocity({0, 1, 0}), physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_registered_inertia(&c.world, passenger_shape, 1);
	if status != .Ok
	{
		return status;
	}
	c.bodies[1], status = physics.body_add(&c.world, physics.body_dynamic(passenger_shape, inertia,
		physics.pose({0, 0.65, 0}), {}, physics.body_activity(-1, 255)));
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
	platform, passenger: physics.Body_State;
	status: physics.Status;
	platform, status = physics.body_get(&c.world, c.bodies[0]);
	if status != .Ok
	{
		return status;
	}
	passenger, status = physics.body_get(&c.world, c.bodies[1]);
	if status != .Ok
	{
		return status;
	}
	c.platform_y, c.passenger_y = platform.pose.position.y, passenger.pose.position.y;
	return .Ok if c.tick == STEPS && c.platform_y >= 0.9 && c.passenger_y >= 1.1 else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
