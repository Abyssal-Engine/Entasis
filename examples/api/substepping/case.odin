package substepping

import "core:math"
import physics "entasis:physics"

STEPS_PER_CASE :: 30;
STEPS :: 2*STEPS_PER_CASE+1;
TIMESTEP :: f32(1.0 / 30.0);
TARGET_DISTANCE :: f32(1);
SUBSTEPS :: [2]int{1, 4};

Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	bodies: [2]physics.Body_Handle,
	cycle, tick: int,
	errors: [2]f32,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	substeps: [2]int = SUBSTEPS;
	description.solve = physics.solve_description_substeps(substeps[c.cycle], 1, 64);
	c.description = description;
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia = {inverse_inertia_tensor={xx=1, yy=1, zz=1}, inverse_mass=1};
	c.bodies[0], status = physics.body_add(&c.world, physics.body_shapeless(inertia,
		physics.pose({0, 0, 0}), physics.velocity({-15, 0, 0}), physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	c.bodies[1], status = physics.body_add(&c.world, physics.body_shapeless(inertia,
		physics.pose({3, 0, 0}), physics.velocity({15, 0, 0}), physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	_, status = physics.constraint_add_2(&c.world, c.bodies[0], c.bodies[1],
		physics.Center_Distance_Constraint{target_distance=TARGET_DISTANCE, spring_settings=physics.spring_settings(8, 0.7)});
	return status;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	if c.tick == STEPS_PER_CASE
	{
		if c.cycle != 0
		{
			return .Invalid_Argument;
		}
		physics.world_destroy(&c.world);
		c.cycle, c.tick = 1, 0;
		return case_create(c);
	}
	status: physics.Status = physics.world_step(&c.world, TIMESTEP);
	if status != .Ok
	{
		return status;
	}
	c.tick += 1;
	if c.tick == STEPS_PER_CASE
	{
		a, b: physics.Body_State;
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
		c.errors[c.cycle] = math.abs(math.abs(b.pose.position.x - a.pose.position.x) - TARGET_DISTANCE);
	}
	return .Ok;
}

case_check :: proc(c: ^Case) -> physics.Status
{
	return .Ok if c.cycle == 1 && c.tick == STEPS_PER_CASE && c.errors[1] <= c.errors[0]+0.01 else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
