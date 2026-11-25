package overlap_and_events

import physics "entasis:physics"

STEPS :: 3;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	body: physics.Body_Handle,
	query_shape: physics.Shape_Handle,
	tracker: physics.Contact_Tracker,
	overlaps: [8]physics.Overlap_Hit,
	events: [4]physics.Contact_Event,
	overlap_count, written, tick: int,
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
	c.query_shape = shape;
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_registered_inertia(&c.world, shape, 1);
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
	c.overlap_count, status = physics.overlap_all(&c.world, shape, physics.pose(), c.overlaps[:]);
	if status != .Ok || c.overlap_count < 1
	{
		return .Invalid_Argument;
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
	if c.tick >= STEPS
	{
		return .Invalid_Argument;
	}
	if c.tick == 2
	{
		status: physics.Status = physics.body_set_pose(&c.world, c.body, physics.pose({10, 0, 0}));
		if status != .Ok
		{
			return status;
		}
	}
	status: physics.Status = physics.world_step(&c.world, TIMESTEP);
	if status != .Ok
	{
		return status;
	}
	c.written, _, status = physics.contact_events_drain(&c.tracker, c.events[:]);
	kinds: [3]physics.Contact_Event_Kind = {.Begin, .Persist, .End};
	if status != .Ok || c.written != 1 || c.events[0].kind != kinds[c.tick]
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
