package gyroscope

import "core:math"
import physics "entasis:physics"

STEPS_PER_CASE :: 120;
STEPS :: 2*STEPS_PER_CASE+1;
TIMESTEP :: f32(1.0 / 240.0);
INTEGRATION_MODES :: [2]physics.Angular_Integration_Mode{.Nonconserving, .Conserve_Momentum_With_Gyroscopic_Torque};
INITIAL_ANGULAR_VELOCITY :: physics.Vector3{0.7, 1.1, 2.3};

Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	narrow_policy: physics.Default_Narrow_Policy,
	pose_policy: physics.Uniform_Gravity_Policy,
	body: physics.Body_Handle,
	cycle, tick: int,
	velocities: [2]physics.Body_Velocity,
	delta: f32,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	c.narrow_policy = physics.default_narrow_policy();
	c.pose_policy = physics.uniform_gravity_policy({}, 0, 0);
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	modes: [2]physics.Angular_Integration_Mode = INTEGRATION_MODES;
	status: physics.Status = physics.world_description_set_callbacks(&description,
		physics.narrow_policy_default(&c.narrow_policy), physics.pose_policy_uniform_mode(&c.pose_policy, modes[c.cycle]));
	if status != .Ok
	{
		return status;
	}
	c.description = description;
	status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_inertia(physics.box(1, 2, 4), 1);
	if status != .Ok
	{
		return status;
	}
	c.body, status = physics.body_add(&c.world, physics.body_shapeless(inertia,
		physics.pose(), physics.velocity({}, INITIAL_ANGULAR_VELOCITY), physics.body_activity(-1, 255)));
	return status;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	if c.tick == STEPS_PER_CASE
	{
		if c.cycle != 0
		{
			return .Invalid_Argument;
		}
		physics.world_destroy(&c.world);
		c.cycle, c.tick = 1, 0;
		return case_create(c);
	}
	status: physics.Status = physics.world_step(&c.world, TIMESTEP);
	if status != .Ok
	{
		return status;
	}
	c.tick += 1;
	if c.tick == STEPS_PER_CASE
	{
		state: physics.Body_State;
		state, status = physics.body_get(&c.world, c.body);
		c.velocities[c.cycle] = state.velocity;
	}
	return status;
}

case_check :: proc(c: ^Case) -> physics.Status
{
	c.delta = abs(c.velocities[1].angular.x-c.velocities[0].angular.x) +
		abs(c.velocities[1].angular.y-c.velocities[0].angular.y) +
		abs(c.velocities[1].angular.z-c.velocities[0].angular.z);
	return .Ok if c.cycle == 1 && c.tick == STEPS_PER_CASE && c.delta >= 0.01 && !math.is_nan(f64(c.delta)) else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
