package tank_controller

import physics "entasis:physics"

STEPS :: 420;
TIMESTEP :: f32(1.0 / 120.0);
SUSPENSION_TARGET :: f32(0.5);
SCRIPTED_TRACKS :: physics.Vector2{1, 0.4};

Control :: enum
{
	Authored, Controlled,
}
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	properties: physics.Collision_Property_Table,
	layer_rules: physics.Layer_Matrix,
	materials: [1]physics.Material,
	collision_policy: physics.Layer_Material_Policy,
	pose_policy: physics.Uniform_Gravity_Policy,
	bodies: [7]physics.Body_Handle,
	motors: [6]physics.Constraint_Handle,
	mounts: [6]physics.Vector3,
	tick, constraint_count: int,
	position: physics.Vector3,
	tracks: physics.Vector2,
	control: Control,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status = physics.collision_property_init(&c.properties, 24, 4);
	if status != .Ok
	{
		return status;
	}
	ground_layer, vehicle_layer: physics.Collision_Layer;
	ground_layer, _ = physics.collision_layer(0);
	vehicle_layer, _ = physics.collision_layer(1);
	c.layer_rules = physics.layer_matrix_all();
	status = physics.layer_matrix_deny(&c.layer_rules, vehicle_layer, vehicle_layer);
	if status != .Ok
	{
		return status;
	}
	c.materials[0] = physics.material(1.6, 2, physics.spring_settings(30, 1));
	material_id: physics.Material_ID;
	material_id, _ = physics.material_id(0);
	c.collision_policy = physics.layer_material_policy(&c.properties, &c.layer_rules, physics.material_table(c.materials[:]));
	c.pose_policy = physics.uniform_gravity_policy({0, -9.81, 0}, 0.01, 0.01);
	description: physics.World_Description = physics.world_description_default();
	description.solve = physics.solve_description_substeps(2, 6);
	status = physics.world_description_set_callbacks(&description,
		physics.narrow_policy_layers_materials(&c.collision_policy), physics.pose_policy_uniform(&c.pose_policy));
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
	floor_shape, chassis_shape, wheel_shape: physics.Shape_Handle;
	floor_shape, status = physics.shape_add(&c.world, physics.box(80, 1, 40));
	if status != .Ok
	{
		return status;
	}
	floor: physics.Static_Handle;
	floor, status = physics.static_add(&c.world, physics.static_body(floor_shape, physics.pose({20, -0.5, 0})), .None);
	if status != .Ok
	{
		return status;
	}
	status = physics.collision_property_set_static(&c.properties, floor,
		physics.collision_properties(physics.collision_filter(ground_layer, physics.layer_mask_all()), material_id));
	if status != .Ok
	{
		return status;
	}
	chassis_shape, status = physics.shape_add(&c.world, physics.box(3.8, 0.9, 2.2));
	if status != .Ok
	{
		return status;
	}
	chassis_inertia, wheel_inertia: physics.Body_Inertia;
	chassis_inertia, _ = physics.shape_inertia(physics.box(3.8, 0.9, 2.2), 12);
	c.bodies[0], status = physics.body_add(&c.world, physics.body_dynamic(chassis_shape, chassis_inertia,
		physics.pose({0, 1.4, 0}), {}, physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	vehicle_properties: physics.Collision_Properties = physics.collision_properties(
		physics.collision_filter(vehicle_layer, physics.layer_mask_all()), material_id);
	status = physics.collision_property_set_body(&c.properties, c.bodies[0], vehicle_properties);
	if status != .Ok
	{
		return status;
	}
	wheel_shape, status = physics.shape_add(&c.world, physics.sphere(0.48));
	if status != .Ok
	{
		return status;
	}
	wheel_inertia, _ = physics.shape_inertia(physics.sphere(0.48), 1);
	c.tracks = SCRIPTED_TRACKS;
	x_positions: [3]f32 = {-1.3, 0, 1.3};
	index: int;
	for side in -1 ..= 1
	{
		if side == 0
		{
			continue;
		}
		z: f32 = f32(side)*0.85;
		for x in x_positions
		{
			mount: physics.Vector3 = {x, -0.35, z};
			c.mounts[index] = mount;
			wheel: physics.Body_Handle;
			wheel, status = physics.body_add(&c.world, physics.body_dynamic(wheel_shape, wheel_inertia,
				physics.pose({x, 0.55, z}), {}, physics.body_activity(-1, 255)));
			if status != .Ok
			{
				return status;
			}
			c.bodies[index+1] = wheel;
			status = physics.collision_property_set_body(&c.properties, wheel, vehicle_properties);
			if status != .Ok
			{
				return status;
			}
			_, status = physics.constraint_add_2(&c.world, c.bodies[0], wheel,
				physics.Linear_Axis_Servo{local_offset_a=mount, local_offset_b={}, local_plane_normal={0, -1, 0},
					target_offset=SUSPENSION_TARGET, servo_settings=physics.servo_settings(10, 0, 1600), spring_settings=physics.spring_settings(8, 0.8)});
			if status != .Ok
			{
				return status;
			}
			_, status = physics.constraint_add_2(&c.world, c.bodies[0], wheel,
				physics.Point_On_Line_Servo{local_offset_a=mount, local_offset_b={}, local_direction={0, -1, 0},
					servo_settings=physics.servo_settings(10, 0, 1600), spring_settings=physics.spring_settings(30, 1)});
			if status != .Ok
			{
				return status;
			}
			_, status = physics.constraint_add_2(&c.world, c.bodies[0], wheel,
				physics.Angular_Hinge{local_hinge_axis_a={0, 0, 1}, local_hinge_axis_b={0, 0, 1}, spring_settings=physics.spring_settings(30, 1)});
			if status != .Ok
			{
				return status;
			}
			target: f32 = -30*(SCRIPTED_TRACKS.x if side < 0 else SCRIPTED_TRACKS.y);
			c.motors[index], status = physics.constraint_add_2(&c.world, wheel, c.bodies[0],
				physics.Angular_Axis_Motor{local_axis_a={0, 0, 1}, target_velocity=target, settings=physics.motor_settings(6000, 1e-4)});
			if status != .Ok
			{
				return status;
			}
			index += 1;
		}
	}
	return .Ok;
}

tracks_from_input :: proc "contextless" (forward, turn: f32) -> physics.Vector2
{
	return {clamp(forward+turn, -1, 1), clamp(forward-turn, -1, 1)};
}

case_control :: proc(c: ^Case, tracks: physics.Vector2) -> physics.Status
{
	if tracks == c.tracks
	{
		return .Ok;
	}
	for motor, index in c.motors
	{
		target: f32 = -30*(tracks.x if index < 3 else tracks.y);
		status: physics.Status = physics.constraint_apply(&c.world, motor,
			physics.Angular_Axis_Motor{local_axis_a={0, 0, 1}, target_velocity=target, settings=physics.motor_settings(6000, 1e-4)});
		if status != .Ok
		{
			return status;
		}
	}
	c.tracks, c.control = tracks, .Controlled;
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
	state: physics.Body_State;
	status: physics.Status;
	state, status = physics.body_get(&c.world, c.bodies[0]);
	if status != .Ok
	{
		return status;
	}
	c.position = state.pose.position;
	if c.control == .Authored && (c.position.x < 3 || abs(c.position.z) < 1 || c.position.y < 0.2)
	{
		return .Invalid_Argument;
	}
	c.constraint_count, status = physics.body_constraint_count(&c.world, c.bodies[0]);
	return .Ok if status == .Ok && c.constraint_count >= 24 && c.tick == STEPS else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	physics.collision_property_destroy(&c.properties);
	c^ = {};
}
