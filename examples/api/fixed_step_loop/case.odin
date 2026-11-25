package fixed_step_loop

import "core:math"
import physics "entasis:physics"

STEPS :: 4;
TIMESTEP :: f32(1.0/60.0);
FRAME_TIMES :: [4]f32{1.0/120.0, 1.0/120.0, 1.0/30.0, 1.0/60.0};
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	body: physics.Body_Handle,
	stepper: physics.Fixed_Stepper,
	tick, total_steps, last_steps: int,
	alpha: f32,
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
	c.body, status = physics.body_add(&c.world, physics.body_shapeless(
		{inverse_inertia_tensor={xx=1, yy=1, zz=1}, inverse_mass=1}, physics.pose(),
		physics.velocity({3, 0, 0}), physics.body_activity(-1, 255)));
	c.stepper = physics.fixed_stepper(TIMESTEP, 4);
	return status;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	frame_times: [4]f32 = FRAME_TIMES;
	status: physics.Status;
	c.last_steps, c.alpha, status = physics.fixed_stepper_update(&c.stepper, &c.world, frame_times[c.tick]);
	if status != .Ok
	{
		return status;
	}
	c.total_steps += c.last_steps;
	c.tick += 1;
	return .Ok;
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
	if c.total_steps!=4 || math.abs(c.alpha)>1e-4 || math.abs(state.pose.position.x-0.2)>0.01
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
