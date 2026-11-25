package falling_box

import "core:math"
import physics "entasis:physics"

STEPS :: 180;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	body: physics.Body_Handle,
	tick: int,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	c.description = physics.world_description_default();
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	box_shape: physics.Shape_Handle;
	box_shape, status = physics.shape_add(&c.world, physics.box(1, 1, 1));
	if status != .Ok
	{
		return status;
	}
	floor_shape: physics.Shape_Handle;
	floor_shape, status = physics.shape_add(&c.world, physics.box(20, 1, 20));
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
	c.body, status = physics.body_add(&c.world,
		physics.body_dynamic(box_shape, inertia, physics.pose({0, 5, 0}), {}, physics.body_activity(-1, 255)));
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
	if status != .Ok
	{
		return status;
	}
	if c.tick != STEPS || math.is_nan(state.pose.position.y) || state.pose.position.y < 0.25 || state.pose.position.y > 1.25
	{
		return .Invalid_Argument;
	}
	return .Ok;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
