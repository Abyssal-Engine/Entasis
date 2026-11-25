package meshes

import physics "entasis:physics"
import cooking "entasis:cooking"

STEPS :: 60;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	ctx: cooking.Cooking_Context,
	closed, open: cooking.Cooked_Mesh,
	closed_mass, open_mass: physics.Mesh_Mass_Properties,
	world: physics.World,
	description: physics.World_Description,
	body: physics.Body_Handle,
	ray: physics.Ray,
	hit: physics.Ray_Hit,
	tick: int,
	final_y: f32,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status = cooking.cooking_context_init(&c.ctx);
	if status != .Ok
	{
		return status;
	}
	// closed tetrahedron with deliberately offset source geometry
	closed_triangles: [4]physics.Triangle = {
		physics.triangle({1, 1, 1}, {3, 1, 1}, {1, 3, 1}),
		physics.triangle({1, 1, 1}, {1, 1, 3}, {3, 1, 1}),
		physics.triangle({1, 1, 1}, {1, 3, 1}, {1, 1, 3}),
		physics.triangle({3, 1, 1}, {1, 1, 3}, {1, 3, 1}),
	};
	c.closed, status = cooking.cook_mesh(&c.ctx, closed_triangles[:]);
	if status != .Ok
	{
		return status;
	}
	c.closed_mass, status = cooking.cooked_mesh_closed_mass_properties(&c.closed, 2, true);
	if status != .Ok || c.closed_mass.inertia.inverse_mass <= 0 ||
		abs(c.closed_mass.volume) <= 0.1 || c.closed_mass.center.x <= 1
	{
		return .Invalid_Argument;
	}
	open_triangles: [2]physics.Triangle = {
		physics.triangle({-2, 0, -2}, {2, 0, -2}, {2, 0, 2}),
		physics.triangle({-2, 0, -2}, {2, 0, 2}, {-2, 0, 2}),
	};
	c.open, status = cooking.cook_mesh(&c.ctx, open_triangles[:]);
	if status != .Ok
	{
		return status;
	}
	c.open_mass, status = cooking.cooked_mesh_open_mass_properties(&c.open, 1, false);
	if status != .Ok || c.open_mass.inertia.inverse_mass <= 0 || abs(c.open_mass.center.y) > 1e-4
	{
		return .Invalid_Argument;
	}
	c.description = physics.world_description_default();
	status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	floor_mesh, closed_mesh: physics.Shape_Handle;
	floor_mesh, status = cooking.cooked_mesh_import(&c.world, &c.open);
	if status != .Ok
	{
		return status;
	}
	_, status = physics.static_add(&c.world, physics.static_body(floor_mesh, physics.pose()), .None);
	if status != .Ok
	{
		return status;
	}
	closed_mesh, status = cooking.cooked_mesh_import(&c.world, &c.closed);
	if status != .Ok
	{
		return status;
	}
	c.body, status = physics.body_add(&c.world, physics.body_dynamic(closed_mesh, c.closed_mass.inertia,
		physics.pose({0, 4, 0}), {}, physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	c.ray = physics.ray({0, 2, 0}, {0, -1, 0}, 5);
	c.hit, status = physics.ray_cast_closest(&c.world, c.ray);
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
	c.final_y = state.pose.position.y;
	return .Ok if c.tick == STEPS && c.final_y < 3.9 && c.final_y > -1 else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	cooking.cooked_mesh_destroy(&c.open);
	cooking.cooked_mesh_destroy(&c.closed);
	cooking.cooking_context_destroy(&c.ctx);
	c^ = {};
}
