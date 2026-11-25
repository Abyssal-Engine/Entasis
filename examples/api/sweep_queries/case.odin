package sweep_queries

import physics "entasis:physics"

STEPS :: 1;
SWEEP_POSE :: physics.Rigid_Pose{orientation={w=1}};
SWEEP_VELOCITY :: physics.Body_Velocity{linear={10, 0, 0}};
SWEEP_DURATION :: f32(1);

Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	moving_shape: physics.Shape_Handle,
	hit: physics.Sweep_Hit,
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
	c.moving_shape, status = physics.shape_add(&c.world, physics.sphere(0.5));
	if status != .Ok
	{
		return status;
	}
	target_shape: physics.Shape_Handle;
	target_shape, status = physics.shape_add(&c.world, physics.box(1, 4, 4));
	if status != .Ok
	{
		return status;
	}
	_, status = physics.static_add(&c.world, physics.static_body(target_shape, physics.pose({5, 0, 0})), .None);
	return status;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	if c.tick != 0
	{
		return .Invalid_Argument;
	}
	status: physics.Status;
	c.hit, status = physics.sweep_closest(&c.world, c.moving_shape, SWEEP_POSE, SWEEP_VELOCITY, SWEEP_DURATION);
	if status != .Ok || c.hit.sweep.state != .Hit ||
		c.hit.sweep.t0 <= 0 || c.hit.sweep.t0 >= SWEEP_DURATION || c.hit.sweep.normal.x >= 0
	{
		return .Invalid_Argument;
	}
	c.tick = 1;
	return .Ok;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
