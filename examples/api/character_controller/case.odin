package character_controller

import "core:math"
import physics "entasis:physics"

STEPS :: 40;
TIMESTEP :: f32(1.0 / 60.0);
SCRIPTED_MOVEMENT :: physics.Vector2{1, 0};
GROUND_DIRECTION :: physics.Vector3{0, -1, 0};
GROUND_DISTANCE :: f32(0.08);

Control :: enum
{
	Authored, Controlled,
}
Obstruction :: enum
{
	Clear, Blocked,
}
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	body: physics.Body_Handle,
	capsule: physics.Shape_Handle,
	query_pose: physics.Rigid_Pose,
	ground_hit, horizontal_hit: physics.Sweep_Hit,
	ground_status, horizontal_status: physics.Status,
	query_direction: physics.Vector3,
	query_distance: f32,
	tick, grounded_frames: int,
	control: Control,
	obstruction: Obstruction,
	final_x: f32,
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
	c.capsule, status = physics.shape_add(&c.world, physics.capsule(0.4, 1.2));
	if status != .Ok
	{
		return status;
	}
	floor_shape, wall_shape: physics.Shape_Handle;
	floor_shape, status = physics.shape_add(&c.world, physics.box(12, 1, 8));
	if status != .Ok
	{
		return status;
	}
	wall_shape, status = physics.shape_add(&c.world, physics.box(1, 4, 8));
	if status != .Ok
	{
		return status;
	}
	_, status = physics.static_add(&c.world, physics.static_body(floor_shape, physics.pose({0, -0.5, 0})), .None);
	if status != .Ok
	{
		return status;
	}
	_, status = physics.static_add(&c.world, physics.static_body(wall_shape, physics.pose({3, 1.5, 0})), .None);
	if status != .Ok
	{
		return status;
	}
	c.body, status = physics.body_add(&c.world, physics.body_kinematic(c.capsule,
		physics.pose({0, 1.01, 0}), {}, physics.body_activity(-1, 255)));
	return status;
}

movement_from_input :: proc "contextless" (yaw, forward, turn: f32) -> physics.Vector2
{
	length: f32 = max(1, math.sqrt(forward*forward+turn*turn));
	return {
		(-math.cos(yaw)*forward+math.sin(yaw)*turn)/length,
		(-math.sin(yaw)*forward-math.cos(yaw)*turn)/length,
	};
}

case_step :: proc(c: ^Case, movement: physics.Vector2 = SCRIPTED_MOVEMENT) -> physics.Status
{
	if movement != SCRIPTED_MOVEMENT
	{
		c.control = .Controlled;
	}
	state: physics.Body_State;
	status: physics.Status;
	state, status = physics.body_get(&c.world, c.body);
	if status != .Ok
	{
		return status;
	}
	c.query_pose = state.pose;
	filter: physics.Query_Filter = physics.query_filter_mobility(physics.COLLIDABLE_STATIC);
	c.ground_hit, c.ground_status = physics.sweep_closest(&c.world, c.capsule, state.pose,
		physics.velocity(GROUND_DIRECTION), GROUND_DISTANCE, filter);
	if c.ground_status == .Ok
	{
		c.grounded_frames += 1;
	}
	magnitude: f32 = math.sqrt(movement.x*movement.x+movement.y*movement.y);
	direction: physics.Vector3 = {1, 0, 0};
	if magnitude > 0
	{
		direction = {movement.x/magnitude, 0, movement.y/magnitude};
	}
	travel: f32 = 0.1*min(magnitude, 1);
	c.query_direction, c.query_distance = direction, travel;
	c.horizontal_status = .Not_Found;
	c.horizontal_hit = {};
	if travel > 0
	{
		c.horizontal_hit, c.horizontal_status = physics.sweep_closest(&c.world, c.capsule, state.pose,
			physics.velocity(direction), travel, filter);
		if c.horizontal_status == .Ok
		{
			travel = max(c.horizontal_hit.sweep.t0-0.002, 0);
			c.obstruction = .Blocked;
		}
		else if c.horizontal_status != .Not_Found
		{
			return c.horizontal_status;
		}
	}
	state.pose.position.x += direction.x*travel;
	state.pose.position.z += direction.z*travel;
	status = physics.body_set_pose(&c.world, c.body, state.pose);
	if status != .Ok
	{
		return status;
	}
	status = physics.world_step(&c.world, TIMESTEP);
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
	c.final_x = state.pose.position.x;
	if c.control == .Authored && (c.grounded_frames < 30 || c.obstruction != .Blocked || c.final_x < 1.8 || c.final_x > 2.2)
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
