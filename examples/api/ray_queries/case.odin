package ray_queries

import physics "entasis:physics"

STEPS :: 3;
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	handles: [3]physics.Static_Handle,
	ray: physics.Ray,
	hits: [8]physics.Ray_Hit,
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
	shape: physics.Shape_Handle;
	shape, status = physics.shape_add(&c.world, physics.box(1, 1, 1));
	if status != .Ok
	{
		return status;
	}
	for &handle, index in c.handles
	{
		handle, status = physics.static_add(&c.world,
			physics.static_body(shape, physics.pose({f32(index*3), 0, 0})), .None);
		if status != .Ok
		{
			return status;
		}
	}
	c.ray = physics.ray({-5, 0, 0}, {1, 0, 0}, 20);
	return .Ok;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	switch c.tick
	{
	case 0:
		any: bool;
		status: physics.Status;
		any, status = physics.ray_cast_any(&c.world, c.ray);
		if status != .Ok || !any
		{
			return .Invalid_Argument;
		}
	case 1:
		status: physics.Status;
		c.hits[0], status = physics.ray_cast_closest(&c.world, c.ray);
		if status != .Ok
		{
			return status;
		}
		closest: physics.Static_Handle;
		closest, status = physics.collidable_static_handle(c.hits[0].collidable);
		if status != .Ok || closest != c.handles[0]
		{
			return .Invalid_Argument;
		}
		c.count = 1;
	case 2:
		status: physics.Status;
		c.count, status = physics.ray_cast_all(&c.world, c.ray, c.hits[:]);
		if status != .Ok || c.count != 3 || c.hits[0].t > c.hits[1].t || c.hits[1].t > c.hits[2].t
		{
			return .Invalid_Argument;
		}
	case: return .Invalid_Argument;
	}
	c.tick += 1;
	return .Ok;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
