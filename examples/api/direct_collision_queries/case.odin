package direct_collision_queries

import physics "entasis:physics"

STEPS :: 3;
SWEEP_POSE :: physics.Rigid_Pose{orientation={w=1}, position={0, 3, 0}};
SWEEP_VELOCITY :: physics.Body_Velocity{linear={0, -5, 0}};
SWEEP_DURATION :: f32(1);

Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	sphere, box: physics.Shape_Handle,
	static: physics.Static_Handle,
	pose: physics.Rigid_Pose,
	manifold: physics.Manifold_Result,
	hits: [8]physics.Sweep_Hit,
	count, tick: int,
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
	c.sphere, status = physics.shape_add(&c.world, physics.sphere(0.5));
	if status != .Ok
	{
		return status;
	}
	c.box, status = physics.shape_add(&c.world, physics.box(2, 1, 2));
	c.pose = physics.pose({0, 0.6, 0});
	return status;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status;
	switch c.tick
	{
	case 0:
		c.manifold, status = physics.collision_query(&c.world, c.sphere, c.pose, c.box, physics.pose());
		if status != .Ok || c.manifold.kind != .Convex || c.manifold.convex.count == 0
		{
			return .Invalid_Argument;
		}
	case 1:
		c.pose = physics.pose({0, 5, 0});
		_, status = physics.collision_query(&c.world, c.sphere, c.pose, c.box, physics.pose());
		if status != .Not_Found
		{
			return .Invalid_Argument;
		}
	case 2:
		c.static, status = physics.static_add(&c.world, physics.static_body(c.box, physics.pose()), .None);
		if status != .Ok
		{
			return status;
		}
		c.pose = SWEEP_POSE;
		found: bool;
		found, status = physics.sweep_any(&c.world, c.sphere, c.pose, SWEEP_VELOCITY, SWEEP_DURATION);
		if status != .Ok || !found
		{
			return .Invalid_Argument;
		}
		c.count, status = physics.sweep_all(&c.world, c.sphere, c.pose, SWEEP_VELOCITY, SWEEP_DURATION, c.hits[:]);
		if status != .Ok || c.count == 0
		{
			return .Invalid_Argument;
		}
	case:
		return .Invalid_Argument;
	}
	c.tick += 1;
	return .Ok;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
