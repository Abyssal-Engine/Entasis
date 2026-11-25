package continuous_collision

import physics "entasis:physics"

STEPS_PER_CASE :: 1;
STEPS :: 2*STEPS_PER_CASE+1;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	body: physics.Body_Handle,
	cycle, tick: int,
	positions: [2]f32,
}

case_continuity :: proc "contextless" (cycle: int) -> physics.Continuous_Detection
{
	return physics.ccd_discrete() if cycle == 0 else physics.ccd_continuous();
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
	projectile_shape, wall_shape: physics.Shape_Handle;
	projectile_shape, status = physics.shape_add(&c.world, physics.sphere(0.25));
	if status != .Ok
	{
		return status;
	}
	wall_shape, status = physics.shape_add(&c.world, physics.box(0.1, 4, 4));
	if status != .Ok
	{
		return status;
	}
	_, status = physics.static_add(&c.world, physics.static_body(wall_shape, physics.pose()), .None);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_registered_inertia(&c.world, projectile_shape, 1);
	if status != .Ok
	{
		return status;
	}
	body_description: physics.Body_Description = physics.body_dynamic(projectile_shape, inertia,
		physics.pose({-5, 0, 0}), physics.velocity({600, 0, 0}), physics.body_activity(-1, 255));
	continuity: physics.Continuous_Detection = case_continuity(c.cycle);
	// both cases retain contacts at the sweep pose with the same positive margin
	body_description.collidable = physics.collidable(projectile_shape, continuity, 0, 0.1);
	c.body, status = physics.body_add(&c.world, body_description);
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
	state: physics.Body_State;
	state, status = physics.body_get(&c.world, c.body);
	c.positions[c.cycle] = state.pose.position.x;
	return status;
}

case_check :: proc(c: ^Case) -> physics.Status
{
	return .Ok if c.cycle == 1 && c.tick == STEPS_PER_CASE && c.positions[0] > 1 && c.positions[1] < 1 else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
