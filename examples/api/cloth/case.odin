package cloth

import "core:math"
import physics "entasis:physics"

WIDTH :: 6;
HEIGHT :: 6;
SPACING :: f32(0.5);
STEPS :: 240;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	bodies: [WIDTH*HEIGHT]physics.Body_Handle,
	links: [WIDTH*(HEIGHT-1)+(WIDTH-1)*HEIGHT][2]int,
	tick: int,
	maximum_error, bottom_y: f32,
}

index_of :: #force_inline proc "contextless" (x, y: int) -> int
{
	return y*WIDTH+x;
}

distance :: #force_inline proc "contextless" (a, b: physics.Vector3) -> f32
{
	dx: f32 = b.x-a.x;
	dy: f32 = b.y-a.y;
	dz: f32 = b.z-a.z;
	return math.sqrt(dx*dx+dy*dy+dz*dz);
}

case_create :: proc(c: ^Case) -> physics.Status
{
	description: physics.World_Description = physics.world_description_default();
	description.solve = physics.solve_description_substeps(4, 2, 64);
	c.description = description;
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia = {inverse_inertia_tensor={xx=10, yy=10, zz=10}, inverse_mass=4};
	for y in 0 ..< HEIGHT
	{
		for x in 0 ..< WIDTH
		{
			position: physics.Vector3 = {f32(x)*SPACING-f32(WIDTH-1)*SPACING*0.5, 5-f32(y)*SPACING, 0};
			body_description: physics.Body_Description;
			if y == 0
			{
				body_description = {pose=physics.pose(position), local_inertia={}, activity=physics.body_activity(-1, 255)};
			}
			else
			{
				body_description = physics.body_shapeless(inertia, physics.pose(position), {}, physics.body_activity(-1, 255));
			}
			c.bodies[index_of(x, y)], status = physics.body_add(&c.world, body_description);
			if status != .Ok
			{
				return status;
			}
		}
	}
	settings: physics.Spring_Settings = physics.spring_settings(70, 1);
	link: int;
	for y in 0 ..< HEIGHT
	{
		for x in 0 ..< WIDTH
		{
			if x+1 < WIDTH
			{
				c.links[link] = {index_of(x, y), index_of(x+1, y)};
				_, status = physics.constraint_add_2(&c.world, c.bodies[c.links[link][0]], c.bodies[c.links[link][1]],
					physics.Center_Distance_Constraint{target_distance=SPACING, spring_settings=settings});
				if status != .Ok
				{
					return status;
				}
				link += 1;
			}
			if y+1 < HEIGHT
			{
				c.links[link] = {index_of(x, y), index_of(x, y+1)};
				_, status = physics.constraint_add_2(&c.world, c.bodies[c.links[link][0]], c.bodies[c.links[link][1]],
					physics.Center_Distance_Constraint{target_distance=SPACING, spring_settings=settings});
				if status != .Ok
				{
					return status;
				}
				link += 1;
			}
		}
	}
	return .Ok;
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
	c.maximum_error = 0;
	for y in 0 ..< HEIGHT
	{
		for x in 0 ..< WIDTH
		{
			state: physics.Body_State;
			status: physics.Status;
			state, status = physics.body_get(&c.world, c.bodies[index_of(x, y)]);
			if status != .Ok || (y == 0 && math.abs(state.pose.position.y-5) > 1e-5)
			{
				return .Invalid_Argument;
			}
			if x+1 < WIDTH
			{
				right: physics.Body_State;
				right, _ = physics.body_get(&c.world, c.bodies[index_of(x+1, y)]);
				c.maximum_error = max(c.maximum_error, math.abs(distance(state.pose.position, right.pose.position)-SPACING));
			}
			if y+1 < HEIGHT
			{
				below: physics.Body_State;
				below, _ = physics.body_get(&c.world, c.bodies[index_of(x, y+1)]);
				c.maximum_error = max(c.maximum_error, math.abs(distance(state.pose.position, below.pose.position)-SPACING));
			}
		}
	}
	bottom: physics.Body_State;
	bottom, _ = physics.body_get(&c.world, c.bodies[index_of(WIDTH/2, HEIGHT-1)]);
	c.bottom_y = bottom.pose.position.y;
	return .Ok if c.tick == STEPS && c.bottom_y < 3.5 && c.maximum_error <= 0.08 else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
