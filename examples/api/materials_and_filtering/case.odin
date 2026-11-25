package materials_and_filtering

import physics "entasis:physics"

FRICTION_STEPS :: 180;
RECOVERY_STEPS :: 1;
STEPS :: 2*FRICTION_STEPS+2*RECOVERY_STEPS+3;
TIMESTEP :: f32(1.0 / 60.0);
CYCLE_FRICTION :: [4]f32{0.05, 1, 0, 0};
CYCLE_RECOVERY :: [4]f32{2, 2, 0.1, 4};
FRICTION_GRAVITY :: physics.Vector3{0, -9.81, 0};
RECOVERY_GRAVITY :: physics.Vector3{};

Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	properties: physics.Collision_Property_Table,
	layer_rules: physics.Layer_Matrix,
	materials: [1]physics.Material,
	policy: physics.Layer_Material_Policy,
	pose_policy: physics.Uniform_Gravity_Policy,
	body: physics.Body_Handle,
	cycle, tick: int,
	results: [4]f32,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status = physics.collision_property_init(&c.properties, 4, 4);
	if status != .Ok
	{
		return status;
	}
	layer: physics.Collision_Layer;
	layer, _ = physics.collision_layer(0);
	material_id: physics.Material_ID;
	material_id, _ = physics.material_id(0);
	friction: [4]f32 = CYCLE_FRICTION;
	recovery: [4]f32 = CYCLE_RECOVERY;
	c.materials[0] = physics.material(friction[c.cycle], recovery[c.cycle], physics.spring_settings(30, 1));
	c.layer_rules = physics.layer_matrix_all();
	c.policy = physics.layer_material_policy(&c.properties, &c.layer_rules, physics.material_table(c.materials[:]));
	c.pose_policy = physics.uniform_gravity_policy(FRICTION_GRAVITY, 0.01, 0.01);
	description: physics.World_Description = physics.world_description_default();
	if c.cycle >= 2
	{
		description.gravity = RECOVERY_GRAVITY;
		c.pose_policy = physics.uniform_gravity_policy(RECOVERY_GRAVITY);
	}
	status = physics.world_description_set_callbacks(&description,
		physics.narrow_policy_layers_materials(&c.policy), physics.pose_policy_uniform(&c.pose_policy));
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
	floor_shape, shape: physics.Shape_Handle;
	floor_shape, status = physics.shape_add(&c.world, physics.box(30, 1, 8) if c.cycle < 2 else physics.box(8, 1, 8));
	if status != .Ok
	{
		return status;
	}
	floor: physics.Static_Handle;
	floor, status = physics.static_add(&c.world, physics.static_body(floor_shape, physics.pose({0, -0.5, 0})), .None);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	pose: physics.Rigid_Pose = physics.pose({-5, 0.51, 0});
	velocity: physics.Body_Velocity = physics.velocity({6, 0, 0});
	if c.cycle < 2
	{
		shape, status = physics.shape_add(&c.world, physics.box(1, 1, 1));
		inertia, _ = physics.shape_inertia(physics.box(1, 1, 1), 1);
	}
	else
	{
		shape, status = physics.shape_add(&c.world, physics.sphere(1));
		inertia, _ = physics.shape_inertia(physics.sphere(1), 1);
		pose, velocity = physics.pose({0, 0.2, 0}), {};
	}
	if status != .Ok
	{
		return status;
	}
	c.body, status = physics.body_add(&c.world, physics.body_dynamic(shape, inertia, pose, velocity, physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	value: physics.Collision_Properties = physics.collision_properties(physics.collision_filter(layer, physics.layer_mask_all()), material_id);
	status = physics.collision_property_set_static(&c.properties, floor, value);
	if status != .Ok
	{
		return status;
	}
	return physics.collision_property_set_body(&c.properties, c.body, value);
}

case_step :: proc(c: ^Case) -> physics.Status
{
	limit: int = FRICTION_STEPS if c.cycle < 2 else RECOVERY_STEPS;
	if c.tick == limit
	{
		if c.cycle == 3
		{
			return .Invalid_Argument;
		}
		physics.world_destroy(&c.world);
		physics.collision_property_destroy(&c.properties);
		c.cycle += 1;
		c.tick = 0;
		return case_create(c);
	}
	status: physics.Status = physics.world_step(&c.world, TIMESTEP);
	if status != .Ok
	{
		return status;
	}
	c.tick += 1;
	if c.tick == limit
	{
		state: physics.Body_State;
		state, status = physics.body_get(&c.world, c.body);
		if status != .Ok
		{
			return status;
		}
		c.results[c.cycle] = state.pose.position.x if c.cycle < 2 else state.velocity.linear.y;
	}
	return .Ok;
}

case_check :: proc(c: ^Case) -> physics.Status
{
	return .Ok if c.cycle == 3 && c.tick == RECOVERY_STEPS && c.results[0] > c.results[1]+1 && c.results[3] > c.results[2]+0.5 else .Invalid_Argument;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	physics.collision_property_destroy(&c.properties);
	c^ = {};
}
