package minimal_world

import physics "entasis:physics"

STEPS :: 1;
TIMESTEP :: f32(1.0/60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	c.description = physics.world_description_default();
	return physics.world_init(&c.world, c.description);
}

case_step :: proc(c: ^Case) -> physics.Status
{
	return physics.world_step(&c.world, TIMESTEP);
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
