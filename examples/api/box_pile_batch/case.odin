package box_pile_batch

import "core:math"
import physics "entasis:physics"

STEPS :: 180;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	bodies: [64]physics.Body_Handle,
	tick: int,
	minimum_y: f32,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	description: physics.World_Description = physics.world_description_default();
	description.capacity.bodies = 64;
	c.description = description;
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	box_shape, floor_shape: physics.Shape_Handle;
	box_shape, status = physics.shape_add(&c.world, physics.box(1, 1, 1));
	if status != .Ok
	{
		return status;
	}
	floor_shape, status = physics.shape_add(&c.world, physics.box(16, 1, 16));
	if status != .Ok
	{
		return status;
	}
	_, status = physics.static_add(&c.world, physics.static_body(floor_shape, physics.pose({0, -0.5, 0})), .None);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_registered_inertia(&c.world, box_shape, 1);
	if status != .Ok
	{
		return status;
	}
	descriptions: [64]physics.Body_Description;
	index: int = 0;
	for y in 0 ..< 4
	{
		for z in 0 ..< 4
		{
			for x in 0 ..< 4
			{
				descriptions[index] = physics.body_dynamic(box_shape, inertia,
					physics.pose({f32(x) - 1.5, f32(y) * 1.05 + 0.55, f32(z) - 1.5}),
					{}, physics.body_activity(-1, 255));
				index += 1;
			}
		}
	}
	written: int;
	written, status = physics.body_add_batch(&c.world, descriptions[:], c.bodies[:]);
	if status != .Ok
	{
		return status;
	}
	return .Ok if written == len(c.bodies) else .Invalid_Argument;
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
	c.minimum_y = math.F32_MAX;
	for body in c.bodies
	{
		state: physics.Body_State;
		status: physics.Status;
		state, status = physics.body_get(&c.world, body);
		if status != .Ok || math.is_nan(state.pose.position.y)
		{
			return .Invalid_Argument;
		}
		c.minimum_y = min(c.minimum_y, state.pose.position.y);
	}
	return .Ok if c.tick == STEPS && c.minimum_y >= 0.2 else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
