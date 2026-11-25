package vehicle

import "core:math"
import physics "entasis:physics"

STEPS :: 360;
TIMESTEP :: f32(1.0 / 120.0);
MOUNTS :: [4]physics.Vector3{{-1.1, -0.3, -0.7}, {-1.1, -0.3, 0.7}, {1.1, -0.3, -0.7}, {1.1, -0.3, 0.7}};
SUSPENSION_TARGET :: f32(0.5);
SCRIPTED_INPUT :: physics.Vector2{1, 0.3};
SCRIPTED_STEERING :: f32(0.18);
MATERIAL_FRICTION :: f32(1.4);
MATERIAL_RECOVERY :: f32(2);
MATERIAL_SPRING_FREQUENCY :: f32(30);
MATERIAL_SPRING_DAMPING :: f32(1);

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
	bodies: [5]physics.Body_Handle,
	hinges, motors: [4]physics.Constraint_Handle,
	tick, constraint_count: int,
	position: physics.Vector3,
	throttle, steering: f32,
	control: Control,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status = physics.collision_property_init(&c.properties, 16, 4);
	if status != .Ok
	{
		return status;
	}
	world_layer, vehicle_layer: physics.Collision_Layer;
	world_layer, _ = physics.collision_layer(0);
	vehicle_layer, _ = physics.collision_layer(1);
	c.layer_rules = physics.layer_matrix_all();
	status = physics.layer_matrix_deny(&c.layer_rules, vehicle_layer, vehicle_layer);
	if status != .Ok
	{
		return status;
	}
	c.materials[0] = physics.material(MATERIAL_FRICTION, MATERIAL_RECOVERY,
		physics.spring_settings(MATERIAL_SPRING_FREQUENCY, MATERIAL_SPRING_DAMPING));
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
	floor_shape, status = physics.shape_add(&c.world, physics.box(80, 1, 30));
	if status != .Ok
	{
		return status;
	}
	floor: physics.Static_Handle;
	floor, status = physics.static_add(&c.world, physics.static_body(floor_shape, physics.pose({15, -0.5, 0})), .None);
	if status != .Ok
	{
		return status;
	}
	status = physics.collision_property_set_static(&c.properties, floor,
		physics.collision_properties(physics.collision_filter(world_layer, physics.layer_mask_all()), material_id));
	if status != .Ok
	{
		return status;
	}
	chassis_shape, status = physics.shape_add(&c.world, physics.box(3, 0.8, 1.8));
	if status != .Ok
	{
		return status;
	}
	chassis_inertia, wheel_inertia: physics.Body_Inertia;
	chassis_inertia, _ = physics.shape_inertia(physics.box(3, 0.8, 1.8), 8);
	c.bodies[0], status = physics.body_add(&c.world, physics.body_dynamic(chassis_shape, chassis_inertia,
		physics.pose({0, 1.3, 0}), {}, physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	wheel_shape, status = physics.shape_add(&c.world, physics.sphere(0.45));
	if status != .Ok
	{
		return status;
	}
	wheel_inertia, _ = physics.shape_inertia(physics.sphere(0.45), 1);
	c.throttle, c.steering = SCRIPTED_INPUT.x, SCRIPTED_STEERING;
	for mount, index in MOUNTS
	{
		wheel_position: physics.Vector3 = {mount.x, 1.3+mount.y-SUSPENSION_TARGET, mount.z};
		wheel: physics.Body_Handle;
		wheel, status = physics.body_add(&c.world, physics.body_dynamic(wheel_shape, wheel_inertia,
			physics.pose(wheel_position), {}, physics.body_activity(-1, 255)));
		if status != .Ok
		{
			return status;
		}
		c.bodies[index+1] = wheel;
		_, status = physics.constraint_add_2(&c.world, c.bodies[0], wheel,
			physics.Linear_Axis_Servo{local_offset_a=mount, local_offset_b={}, local_plane_normal={0, -1, 0},
				target_offset=SUSPENSION_TARGET, servo_settings=physics.servo_settings(10, 0, 1200), spring_settings=physics.spring_settings(8, 0.8)});
		if status != .Ok
		{
			return status;
		}
		_, status = physics.constraint_add_2(&c.world, c.bodies[0], wheel,
			physics.Point_On_Line_Servo{local_offset_a=mount, local_offset_b={}, local_direction={0, -1, 0},
				servo_settings=physics.servo_settings(10, 0, 1200), spring_settings=physics.spring_settings(30, 1)});
		if status != .Ok
		{
			return status;
		}
		steer: f32 = c.steering if index < 2 else 0;
		c.hinges[index], status = physics.constraint_add_2(&c.world, c.bodies[0], wheel,
			physics.Angular_Hinge{local_hinge_axis_a={math.sin(steer), 0, math.cos(steer)}, local_hinge_axis_b={0, 0, 1}, spring_settings=physics.spring_settings(30, 1)});
		if status != .Ok
		{
			return status;
		}
		c.motors[index], status = physics.constraint_add_2(&c.world, wheel, c.bodies[0],
			physics.Angular_Axis_Motor{local_axis_a={0, 0, 1}, target_velocity=-30*SCRIPTED_INPUT.x, settings=physics.motor_settings(5000, 1e-4)});
		if status != .Ok
		{
			return status;
		}
	}
	vehicle_properties: physics.Collision_Properties = physics.collision_properties(
		physics.collision_filter(vehicle_layer, physics.layer_mask_all()), material_id);
	for body in c.bodies
	{
		status = physics.collision_property_set_body(&c.properties, body, vehicle_properties);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

// the front axle is authored on -X. positive steering turns the +X chassis front right
steering_from_input :: proc "contextless" (normalized_steering: f32) -> f32
{
	return normalized_steering*0.6;
}

case_control :: proc(c: ^Case, throttle, steering: f32) -> physics.Status
{
	if throttle == c.throttle && steering == c.steering
	{
		return .Ok;
	}
	for motor, index in c.motors
	{
		status: physics.Status = physics.constraint_apply(&c.world, motor,
			physics.Angular_Axis_Motor{local_axis_a={0, 0, 1}, target_velocity=-30*throttle, settings=physics.motor_settings(5000, 1e-4)});
		if status != .Ok
		{
			return status;
		}
		steer: f32 = steering if index < 2 else 0;
		status = physics.constraint_apply(&c.world, c.hinges[index],
			physics.Angular_Hinge{local_hinge_axis_a={math.sin(steer), 0, math.cos(steer)}, local_hinge_axis_b={0, 0, 1}, spring_settings=physics.spring_settings(30, 1)});
		if status != .Ok
		{
			return status;
		}
	}
	c.throttle, c.steering, c.control = throttle, steering, .Controlled;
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
	if c.control == .Authored && (c.position.x < 1 || c.position.y < 0.2 || c.position.y > 4)
	{
		return .Invalid_Argument;
	}
	c.constraint_count, status = physics.body_constraint_count(&c.world, c.bodies[0]);
	return .Ok if status == .Ok && c.constraint_count >= 12 && c.tick == STEPS else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	physics.collision_property_destroy(&c.properties);
	c^ = {};
}
