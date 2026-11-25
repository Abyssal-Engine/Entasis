package rope

import "core:math"
import physics "entasis:physics"

SEGMENT_COUNT :: 16;
SEGMENT_LENGTH :: f32(0.45);
STEPS :: 300;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	bodies: [SEGMENT_COUNT]physics.Body_Handle,
	tick, constraint_count: int,
	maximum_error, end_y: f32,
}

body_distance :: #force_inline proc "contextless" (a, b: physics.Body_State) -> f32
{
	dx: f32 = b.pose.position.x-a.pose.position.x;
	dy: f32 = b.pose.position.y-a.pose.position.y;
	dz: f32 = b.pose.position.z-a.pose.position.z;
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
	inertia: physics.Body_Inertia = {inverse_inertia_tensor={xx=8, yy=8, zz=8}, inverse_mass=3};
	for index in 0 ..< SEGMENT_COUNT
	{
		position: physics.Vector3 = {0, 8-f32(index)*SEGMENT_LENGTH, 0};
		body_description: physics.Body_Description;
		if index == 0
		{
			body_description = {pose=physics.pose(position), local_inertia={}, activity=physics.body_activity(-1, 255)};
		}
		else
		{
			body_description = physics.body_shapeless(inertia, physics.pose(position), {}, physics.body_activity(-1, 255));
		}
		c.bodies[index], status = physics.body_add(&c.world, body_description);
		if status != .Ok
		{
			return status;
		}
		if index > 0
		{
			_, status = physics.constraint_add_2(&c.world, c.bodies[index-1], c.bodies[index],
				physics.Center_Distance_Constraint{target_distance=SEGMENT_LENGTH, spring_settings=physics.spring_settings(55, 1)});
			if status != .Ok
			{
				return status;
			}
			_, status = physics.constraint_add_2(&c.world, c.bodies[index-1], c.bodies[index],
				physics.Twist_Limit{local_basis_a={w=1}, local_basis_b={w=1}, minimum_angle=-0.25, maximum_angle=0.25,
					spring_settings=physics.spring_settings(35, 1)});
			if status != .Ok
			{
				return status;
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
	for index in 1 ..< SEGMENT_COUNT
	{
		previous, current: physics.Body_State;
		previous_status, current_status: physics.Status;
		previous, previous_status = physics.body_get(&c.world, c.bodies[index-1]);
		current, current_status = physics.body_get(&c.world, c.bodies[index]);
		if previous_status != .Ok || current_status != .Ok
		{
			return .Invalid_Argument;
		}
		c.maximum_error = max(c.maximum_error, math.abs(body_distance(previous, current)-SEGMENT_LENGTH));
	}
	anchor, end: physics.Body_State;
	anchor, _ = physics.body_get(&c.world, c.bodies[0]);
	end, _ = physics.body_get(&c.world, c.bodies[SEGMENT_COUNT-1]);
	c.end_y = end.pose.position.y;
	infos: [64]physics.Constraint_Info;
	required: int;
	status: physics.Status;
	c.constraint_count, required, status = physics.constraint_enumerate(&c.world, infos[:]);
	if math.abs(anchor.pose.position.y-8) > 1e-5 || c.end_y >= anchor.pose.position.y-5 || c.maximum_error > 0.05 ||
		status != .Ok || c.constraint_count < (SEGMENT_COUNT-1)*2 || required < (SEGMENT_COUNT-1)*2
	{
		return .Invalid_Argument;
	}
	return .Ok if c.tick == STEPS else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
