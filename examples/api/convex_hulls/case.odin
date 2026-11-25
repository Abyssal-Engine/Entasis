package convex_hulls

import physics "entasis:physics"
import cooking "entasis:cooking"

STEPS :: 1;
Case :: struct
{
	ctx: cooking.Cooking_Context,
	cooked: cooking.Cooked_Hull,
	world: physics.World,
	description: physics.World_Description,
	shape: physics.Shape_Handle,
	tick: int,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status = cooking.cooking_context_init(&c.ctx);
	if status != .Ok
	{
		return status;
	}
	points: [8]physics.Vector3 = {
		{-1, -1, -1}, {1, -1, -1}, {-1, 1, -1}, {1, 1, -1},
		{-1, -1, 1}, {1, -1, 1}, {-1, 1, 1}, {1, 1, 1},
	};
	c.cooked, status = cooking.cook_hull(&c.ctx, points[:]);
	if status != .Ok
	{
		return status;
	}
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	c.description = description;
	return physics.world_init(&c.world, c.description);
}

case_step :: proc(c: ^Case) -> physics.Status
{
	if c.tick != 0
	{
		return .Invalid_Argument;
	}
	status: physics.Status;
	c.shape, status = cooking.cooked_hull_import(&c.world, &c.cooked);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_registered_inertia(&c.world, c.shape, 1);
	if status != .Ok || inertia.inverse_mass != 1
	{
		return .Invalid_Argument;
	}
	c.tick = 1;
	return .Ok;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	cooking.cooked_hull_destroy(&c.cooked);
	cooking.cooking_context_destroy(&c.ctx);
	c^ = {};
}
