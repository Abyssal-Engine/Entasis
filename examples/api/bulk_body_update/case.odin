package bulk_body_update

import physics "entasis:physics"

STEPS :: 1;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	bodies: [128]physics.Body_Handle,
	tick: int,
	checksum: f32,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	description.capacity.bodies = 128;
	c.description = description;
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia = {inverse_inertia_tensor = {xx = 1, yy = 1, zz = 1}, inverse_mass = 1};
	for index in 0 ..< len(c.bodies)
	{
		c.bodies[index], status = physics.body_add(&c.world,
			physics.body_shapeless(inertia, physics.pose({0, f32(index), 0}), {}, physics.body_activity(-1, 255)));
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	view, fresh: physics.Active_Body_View;
	status: physics.Status;
	view, status = physics.active_body_view(&c.world);
	if status != .Ok || view.count != 128 || !physics.body_view_valid(&c.world, view)
	{
		return .Invalid_Argument;
	}
	for index in 0 ..< view.count
	{
		view.dynamics[index].motion.velocity.linear.x = f32(index + 1) * 0.01;
	}
	status = physics.world_step(&c.world, TIMESTEP);
	if status != .Ok
	{
		return status;
	}
	if physics.body_view_valid(&c.world, view)
	{
		return .Invalid_Argument;
	}
	fresh, status = physics.active_body_view(&c.world);
	if status != .Ok
	{
		return status;
	}
	c.checksum = 0;
	for index in 0 ..< fresh.count
	{
		c.checksum += fresh.dynamics[index].motion.pose.position.x;
	}
	if c.checksum <= 1
	{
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
