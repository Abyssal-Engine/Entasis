package impulses_solver_contacts

import physics "entasis:physics"

STEPS :: 2;
TIMESTEP :: f32(1.0 / 60.0);
APPLIED_IMPULSE :: physics.Vector3{0, 2, 0};
APPLICATION_OFFSET :: physics.Vector3{1, 0, 0};

Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	body: physics.Body_Handle,
	tracker: physics.Contact_Tracker,
	events: [4]physics.Contact_Event,
	written, tick: int,
	impulse: f32,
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
	shape: physics.Shape_Handle;
	shape, status = physics.shape_add(&c.world, physics.sphere(1));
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
	c.body, status = physics.body_add(&c.world, physics.body_dynamic(shape, inertia, physics.pose(), {}, physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	_, status = physics.static_add(&c.world, physics.static_body(shape, physics.pose({1.5, 0, 0})), .None);
	if status != .Ok
	{
		return status;
	}
	status = physics.contact_tracker_init(&c.tracker, 8);
	if status != .Ok
	{
		return status;
	}
	return physics.contact_tracker_bind(&c.tracker, &c.world);
}

case_step :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status;
	switch c.tick
	{
	case 0:
		status = physics.world_step(&c.world, TIMESTEP);
		if status != .Ok
		{
			return status;
		}
		c.written, _, status = physics.contact_events_drain(&c.tracker, c.events[:]);
		if status != .Ok || c.written != 1 || c.events[0].kind != .Begin || .Solver_Data_Available not_in c.events[0].flags
		{
			return .Invalid_Argument;
		}
		contact: ^physics.Solver_Contact_Data = &c.events[0].contact_data;
		if contact.contact_count == 0 || contact.contacts[0].feature_id < 0 || contact.contacts[0].depth <= 0
		{
			return .Invalid_Argument;
		}
		constraint_count: int;
		constraint_count, status = physics.body_constraint_count(&c.world, c.body);
		if status != .Ok || constraint_count == 0
		{
			return .Invalid_Argument;
		}
		c.impulse, status = physics.constraint_accumulated_impulse_magnitude(&c.world, c.events[0].constraint);
		if status != .Ok || c.impulse <= 0
		{
			return .Invalid_Argument;
		}
	case 1:
		status = physics.body_apply_impulse(&c.world, c.body, APPLIED_IMPULSE, APPLICATION_OFFSET);
		if status != .Ok
		{
			return status;
		}
		state: physics.Body_State;
		state, status = physics.body_get(&c.world, c.body);
		if status != .Ok || state.velocity.linear.y <= 0 || state.velocity.angular.z <= 0
		{
			return .Invalid_Argument;
		}
	case:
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
