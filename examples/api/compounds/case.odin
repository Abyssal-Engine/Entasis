package compounds

import physics "entasis:physics"

STEPS :: 10;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	bodies: [2]physics.Body_Handle,
	compound, big: physics.Compound_Build_Result,
	tick: int,
}

make_children :: proc(sphere_shape, box_shape: physics.Shape_Handle) -> ([3]physics.Compound_Child, [3]f32)
{
	return [3]physics.Compound_Child{
		physics.compound_child(sphere_shape, physics.pose({-1, 0, 0})),
		physics.compound_child(box_shape, physics.pose()),
		physics.compound_child(sphere_shape, physics.pose({2, 0, 0})),
	}, [3]f32{1, 2, 3};
}

case_create :: proc(c: ^Case) -> physics.Status
{
	c.description = physics.world_description_default();
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	sphere_shape, box_shape: physics.Shape_Handle;
	sphere_shape, status = physics.shape_add(&c.world, physics.sphere(0.5));
	if status != .Ok
	{
		return status;
	}
	box_shape, status = physics.shape_add(&c.world, physics.box(1, 1, 1));
	if status != .Ok
	{
		return status;
	}
	children: [3]physics.Compound_Child;
	masses: [3]f32;
	children, masses = make_children(sphere_shape, box_shape);
	c.compound, status = physics.compound_build_dynamic(&c.world, physics.compound_builder(children[:], masses[:]), true);
	if status != .Ok || c.compound.inertia.inverse_mass <= 0 || c.compound.center.x <= 0
	{
		return .Invalid_Argument;
	}
	children, masses = make_children(sphere_shape, box_shape);
	c.big, status = physics.big_compound_build_dynamic(&c.world, physics.compound_builder(children[:], masses[:]), true);
	if status != .Ok || c.big.inertia.inverse_mass <= 0 || c.big.center.x <= 0
	{
		return .Invalid_Argument;
	}
	c.bodies[0], status = physics.body_add(&c.world, physics.body_dynamic(c.compound.shape, c.compound.inertia,
		physics.pose({-3, 5, 0}), {}, physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	c.bodies[1], status = physics.body_add(&c.world, physics.body_dynamic(c.big.shape, c.big.inertia,
		physics.pose({3, 5, 0}), {}, physics.body_activity(-1, 255)));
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
	for body in c.bodies
	{
		state: physics.Body_State;
		status: physics.Status;
		state, status = physics.body_get(&c.world, body);
		if status != .Ok || state.pose.position.y >= 5
		{
			return .Invalid_Argument;
		}
	}
	return .Ok if c.tick == STEPS else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
