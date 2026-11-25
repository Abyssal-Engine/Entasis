package triggers

import physics "entasis:physics"

WHOLE_SENSOR_STEPS :: 180;
MIXED_PART_STEPS :: 1;
STEPPER_MAX_STEPS :: u8(4);
STEPS :: WHOLE_SENSOR_STEPS+MIXED_PART_STEPS+1;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	body: physics.Body_Handle,
	sensor: physics.Static_Handle,
	tracker: physics.Contact_Tracker,
	stepper: physics.Fixed_Stepper,
	events: [16]physics.Trigger_Event,
	parts: [4]physics.Collider_Part_Event,
	contacts: [4]physics.Contact_Event,
	result: physics.Collider_Part_Contact_Update_Result,
	written, enters, exits, cycle, tick: int,
	solid_velocity: f32,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	description: physics.World_Description = physics.world_description_default();
	description.gravity, description.damping = {}, {};
	c.description = description;
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	status = physics.world_enable_triggers(&c.world);
	if status != .Ok
	{
		return status;
	}
	if c.cycle == 1
	{
		return case_mixed_create(c);
	}
	volume, visitor: physics.Shape_Handle;
	volume, status = physics.shape_add(&c.world, physics.box(2, 2, 2));
	if status != .Ok
	{
		return status;
	}
	c.sensor, status = physics.static_add(&c.world, physics.static_body(volume, physics.pose()), .None);
	if status != .Ok
	{
		return status;
	}
	reference: physics.Collidable_Reference;
	reference, status = physics.static_collidable_reference(&c.world, c.sensor);
	if status != .Ok
	{
		return status;
	}
	status = physics.trigger_set(&c.world, reference, {user_id=1001});
	if status != .Ok
	{
		return status;
	}
	visitor, status = physics.shape_add(&c.world, physics.sphere(0.25));
	if status != .Ok
	{
		return status;
	}
	c.body, status = physics.body_add(&c.world, physics.body_kinematic(visitor, physics.pose({-2, 0, 0}), physics.velocity({2, 0, 0}), physics.body_activity(-1, 255)));
	return status;
}

case_mixed_create :: proc(c: ^Case) -> physics.Status
{
	configuration: physics.Collider_Part_Configuration = physics.collider_part_configuration_default();
	configuration.event_subscription = .Enabled;
	status: physics.Status = physics.collider_parts_reserve(&c.world, configuration);
	if status != .Ok
	{
		return status;
	}
	sphere, subtree, compound: physics.Shape_Handle;
	sphere, status = physics.shape_add(&c.world, physics.sphere(1));
	if status != .Ok
	{
		return status;
	}
	subtree, status = physics.shape_import_big_compound(&c.world, []physics.Compound_Child{
		physics.compound_child(sphere, physics.pose()), physics.compound_child(sphere, physics.pose({0, 0.2, 0})),
	});
	if status != .Ok
	{
		return status;
	}
	children: [2]physics.Compound_Child = {physics.compound_child(sphere, physics.pose()), physics.compound_child(subtree, physics.pose({3, 0, 0}))};
	compound, status = physics.shape_import_compound(&c.world, children[:]);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_inertia(physics.sphere(1), 1);
	if status != .Ok
	{
		return status;
	}
	c.body, status = physics.body_add(&c.world, physics.body_dynamic(compound, inertia, physics.pose(), {}, physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	reference: physics.Collidable_Reference;
	reference, status = physics.body_collidable_reference(&c.world, c.body);
	if status != .Ok
	{
		return status;
	}
	_, status = physics.collider_part_set(&c.world, reference, 1, {role=.Trigger, user_id=2001});
	if status != .Ok
	{
		return status;
	}
	for position in ([2]f32{0.5, 3.5})
	{
		_, status = physics.static_add(&c.world, physics.static_body(sphere, physics.pose({position, 0, 0})), .None);
		if status != .Ok
		{
			return status;
		}
	}
	status = physics.contact_tracker_init(&c.tracker, 8);
	if status != .Ok
	{
		return status;
	}
	status = physics.contact_tracker_bind(&c.tracker, &c.world);
	c.stepper = physics.fixed_stepper(TIMESTEP, STEPPER_MAX_STEPS);
	return status;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	c.written = 0;
	if c.cycle == 0 && c.tick == WHOLE_SENSOR_STEPS
	{
		if c.enters != 1 || c.exits != 1
		{
			return .Invalid_Argument;
		}
		physics.world_destroy(&c.world);
		c.cycle, c.tick = 1, 0;
		return case_create(c);
	}
	if c.cycle == 0
	{
		status: physics.Status = physics.world_step(&c.world, TIMESTEP);
		if status != .Ok
		{
			return status;
		}
		c.written, _, status = physics.trigger_events_drain(&c.world, c.events[:]);
		if status != .Ok
		{
			return status;
		}
		for event in c.events[:c.written]
		{
			if event.kind == .Enter
			{
				c.enters += 1;
			}
			if event.kind == .Exit
			{
				c.exits += 1;
			}
		}
	}
	else if c.tick < MIXED_PART_STEPS
	{
		status: physics.Status;
		c.result, status = physics.collider_part_stepper_update_with_contacts(&c.stepper, &c.world, TIMESTEP,
			c.events[:4], c.parts[:], &c.tracker, c.contacts[:]);
		if status != .Ok || c.result.completed_steps != 1 || c.result.events_written != 1 ||
			c.result.part_events_written != 1 || c.result.contact_events_written != 1
		{
			return .Invalid_Argument;
		}
		c.written = int(c.result.events_written);
		state: physics.Body_State;
		state, status = physics.body_get(&c.world, c.body);
		if status != .Ok || state.velocity.linear.x == 0
		{
			return .Invalid_Argument;
		}
		c.solid_velocity = state.velocity.linear.x;
	}
	else
	{
		return .Invalid_Argument;
	}
	c.tick += 1;
	return .Ok;
}

case_destroy :: proc(c: ^Case)
{
	physics.contact_tracker_destroy(&c.tracker);
	physics.world_destroy(&c.world);
	c^ = {};
}
