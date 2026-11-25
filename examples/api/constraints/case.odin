package constraints

import "core:math"
import physics "entasis:physics"

STEPS :: 120;
TIMESTEP :: f32(1.0 / 60.0);
TARGET_DISTANCE :: f32(2);

Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	bodies: [2]physics.Body_Handle,
	tick: int,
	error: f32,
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
	c.bodies[0], status = physics.body_add(&c.world, physics.body_shapeless(inertia,
		physics.pose({0, 0, 0}), physics.velocity({-2, 0, 0}), physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	c.bodies[1], status = physics.body_add(&c.world, physics.body_shapeless(inertia,
		physics.pose({4, 0, 0}), physics.velocity({2, 0, 0}), physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	_, status = physics.constraint_add_2(&c.world, c.bodies[0], c.bodies[1],
		physics.Center_Distance_Constraint{target_distance=TARGET_DISTANCE, spring_settings=physics.spring_settings(30, 1)});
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
	a, b: physics.Body_State;
	status: physics.Status;
	a, status = physics.body_get(&c.world, c.bodies[0]);
	if status != .Ok
	{
		return status;
	}
	b, status = physics.body_get(&c.world, c.bodies[1]);
	if status != .Ok
	{
		return status;
	}
	c.error = math.abs(math.abs(b.pose.position.x - a.pose.position.x) - TARGET_DISTANCE);
	return .Ok if c.tick == STEPS && c.error <= 0.05 else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
