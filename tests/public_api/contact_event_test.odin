package public_api_tests

import "core:testing"
import physics "entasis:physics"

Contact_Event_Test_Scene :: struct
{
	world:       physics.World,
	user_ids:    physics.Contact_User_Table,
	tracker:     physics.Contact_Tracker,
	shape:       physics.Shape_Handle,
	body:        physics.Body_Handle,
	static_body: physics.Static_Handle,
	inertia:     physics.Body_Inertia,
}

Contact_Event_Test_Geometry :: enum u8
{
	Sphere,
	Regions,
	Region_Drop_Add,
}

contact_event_test_scene_init :: proc(
	t: ^testing.T,
	scene: ^Contact_Event_Test_Scene,
	worker_count: int = 1,
	tracker_capacity: int = 4,
	geometry: Contact_Event_Test_Geometry = .Sphere,
) -> physics.Status
{
	description := small_world_description();
	description.gravity = {};
	description.damping = {};
	description.threading.worker_count = i32(worker_count);
	status: physics.Status = physics.world_init(&scene.world, description);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	status = physics.contact_user_table_init(&scene.user_ids, 4, 4);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	status = physics.contact_tracker_init(&scene.tracker, tracker_capacity);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	status = physics.contact_tracker_bind(&scene.tracker, &scene.world, &scene.user_ids);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}

	if geometry != .Sphere
	{
		outer_support_x: f32 = 4.5 if geometry == .Region_Drop_Add else 0;
		scene.body, scene.static_body, status = contact_region_fixture_add(&scene.world, outer_support_x);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return status;
		}
	}
	else
	{
		status = contact_event_test_add_sphere_pair(t, scene);
		if status != .Ok
		{
			return status;
		}
	}
	status = physics.contact_user_set_body(&scene.user_ids, scene.body, 111);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	status = physics.contact_user_set_static(&scene.user_ids, scene.static_body, 222);
	testing.expect_value(t, status, physics.Status.Ok);
	return status;
}

contact_event_test_add_sphere_pair :: proc (t: ^testing.T, scene: ^Contact_Event_Test_Scene) -> physics.Status
{
	shape_value := physics.sphere(1);
	shape_status: physics.Status;
	scene.shape, shape_status = physics.shape_add(&scene.world, shape_value);
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return shape_status;
	}
	inertia_status: physics.Status;
	scene.inertia, inertia_status = physics.shape_inertia(shape_value, 1);
	if !testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return inertia_status;
	}

	body_status: physics.Status;
	scene.body, body_status = physics.body_add(
		&scene.world,
		physics.body_dynamic(
		scene.shape,
		scene.inertia,
		physics.pose({0, 0, 0}),
		{},
		physics.body_activity(-1, 255),
	),
	);
	if !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return body_status;
	}
	static_status: physics.Status;
	scene.static_body, static_status = physics.static_add(
		&scene.world,
		physics.static_body(scene.shape, physics.pose({1.5, 0, 0})),
		.None,
	);
	testing.expect_value(t, static_status, physics.Status.Ok);
	return static_status;
}

contact_event_test_scene_destroy :: proc(scene: ^Contact_Event_Test_Scene)
{
	_ = physics.contact_tracker_destroy(&scene.tracker);
	_ = physics.contact_user_table_destroy(&scene.user_ids);
	_ = physics.world_destroy(&scene.world);
}

contact_event_reset_body :: proc(
	scene: ^Contact_Event_Test_Scene,
	position: physics.Vector3,
) -> physics.Status
{
	status := physics.body_set_pose(&scene.world, scene.body, physics.pose(position));
	if status != .Ok
	{
		return status;
	}
	return physics.body_set_velocity(&scene.world, scene.body, {});
}

contact_event_step_and_drain_one :: proc(
	t: ^testing.T,
	scene: ^Contact_Event_Test_Scene,
) -> physics.Contact_Event
{
	if !testing.expect_value(
		t, physics.world_step(&scene.world, 1.0 / 60.0), physics.Status.Ok,
	)
	{
		return {};
	}
	events: [1]physics.Contact_Event;
	written, required, status := physics.contact_events_drain(&scene.tracker, events[:]);
	if !testing.expect_value(t, status, physics.Status.Ok) ||
		!testing.expect_value(t, written, 1) ||
		!testing.expect_value(t, required, 1)
	{
		return {};
	}
	return events[0];
}

contact_event_test_regional_lifetime :: proc (t: ^testing.T, workers: int, geometry: Contact_Event_Test_Geometry)
{
	scene: Contact_Event_Test_Scene;
	defer contact_event_test_scene_destroy(&scene);
	if contact_event_test_scene_init(t, &scene, workers, 1, geometry) != .Ok
	{
		return;
	}
	begin: physics.Contact_Event = contact_event_step_and_drain_one(t, &scene);
	if testing.failed(t)
	{
		return;
	}
	regions: [2]physics.Solver_Contact_Data = contact_region_fixture_read(t, &scene.world, scene.body);
	if testing.failed(t)
	{
		return;
	}
	testing.expect_value(t, begin.kind, physics.Contact_Event_Kind.Begin);
	testing.expect_value(t, begin.user_a, u64(111));
	testing.expect_value(t, begin.user_b, u64(222));
	testing.expect_value(t, begin.contact_count, u8(4));
	testing.expect(t, .Solver_Data_Available in begin.flags);
	testing.expect(t, .Normal_Available in begin.flags);
	primary, secondary := regions[0], regions[1];
	if primary.constraint != begin.constraint
	{
		primary, secondary = secondary, primary;
	}
	testing.expect_value(t, begin.contact_data, primary);
	testing.expect_value(t, begin.a, primary.pair_a);
	testing.expect_value(t, begin.b, primary.pair_b);
	if geometry == .Regions && !testing.expect_value(t, physics.constraint_remove(&scene.world, primary.constraint), physics.Status.Ok)
	{
		return;
	}
	// the outer support has a lower leaf ordinal than either initial support
	side: f32 = 3 if secondary.contacts[0].offset_a.x > 0 else -3;
	if !testing.expect_value(t, contact_event_reset_body(&scene, {side, 0.97, 0}), physics.Status.Ok)
	{
		return;
	}
	persist: physics.Contact_Event = contact_event_step_and_drain_one(t, &scene);
	if testing.failed(t)
	{
		return;
	}
	count, count_status := physics.body_constraint_count(&scene.world, scene.body);
	testing.expect_value(t, count_status, physics.Status.Ok);
	testing.expect_value(t, count, 2 if geometry == .Region_Drop_Add else 1);
	_, retired_status := physics.solver_contact_data(&scene.world, primary.constraint);
	testing.expect_value(t, retired_status, physics.Status.Not_Found);
	current, read_status := physics.solver_contact_data(&scene.world, secondary.constraint);
	if !testing.expect_value(t, read_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, persist.kind, physics.Contact_Event_Kind.Persist);
	testing.expect_value(t, persist.a, begin.a);
	testing.expect_value(t, persist.b, begin.b);
	testing.expect_value(t, persist.user_a, begin.user_a);
	testing.expect_value(t, persist.user_b, begin.user_b);
	testing.expect_value(t, persist.flags, begin.flags);
	testing.expect_value(t, persist.constraint, secondary.constraint);
	testing.expect_value(t, persist.contact_count, current.contact_count);
	testing.expect_value(t, persist.contact_data, current);
	if geometry == .Region_Drop_Add
	{
		updated: [2]physics.Solver_Contact_Data = contact_region_fixture_read(t, &scene.world, scene.body);
		if testing.failed(t)
		{
			return;
		}
		// the outer contact is on the far side of the translated plank
		for &region in updated
		{
			if region.constraint != secondary.constraint
			{
				testing.expect(t, region.constraint != primary.constraint);
				for point in region.contacts[:region.contact_count]
				{
					testing.expect(t, point.offset_a.x * side > 0);
				}
			}
		}
	}
	else if !testing.expect_value(t, physics.constraint_remove(&scene.world, secondary.constraint), physics.Status.Ok)
	{
		return;
	}
	if !testing.expect_value(t, contact_event_reset_body(&scene, {side, 4, 0}), physics.Status.Ok)
	{
		return;
	}
	ended: physics.Contact_Event = contact_event_step_and_drain_one(t, &scene);
	if !testing.failed(t)
	{
		expected := persist;
		expected.kind = .End;
		expected.contact_count = 0;
		testing.expect_value(t, ended, expected);
	}
}

@(test)
contact_tracker_reports_begin_persist_and_end_with_user_ids :: proc(t: ^testing.T)
{
	scene: Contact_Event_Test_Scene;
	if contact_event_test_scene_init(t, &scene) != .Ok
	{
		return;
	}
	defer contact_event_test_scene_destroy(&scene);

	begin: physics.Contact_Event = contact_event_step_and_drain_one(t, &scene);
	if testing.failed(t)
	{
		return;
	}
	testing.expect_value(t, begin.kind, physics.Contact_Event_Kind.Begin);
	testing.expect_value(t, begin.user_a, u64(111));
	testing.expect_value(t, begin.user_b, u64(222));
	testing.expect(t, .User_A_Available in begin.flags);
	testing.expect(t, .User_B_Available in begin.flags);
	testing.expect(t, .Normal_Available in begin.flags);
	testing.expect(t, .Solver_Data_Available in begin.flags);
	testing.expect(t, begin.contact_count >= 1);
	testing.expect(t, begin.contact_data.contact_count >= 1);
	testing.expect_value(t, begin.contact_data.constraint, begin.constraint);
	testing.expect(t, begin.contact_data.contacts[0].feature_id != -1);

	if !testing.expect_value(
		t, contact_event_reset_body(&scene, {0, 0, 0}), physics.Status.Ok,
	)
	{
		return;
	}
	persist: physics.Contact_Event = contact_event_step_and_drain_one(t, &scene);
	if testing.failed(t)
	{
		return;
	}
	testing.expect_value(t, persist.kind, physics.Contact_Event_Kind.Persist);
	testing.expect_value(t, persist.a, begin.a);
	testing.expect_value(t, persist.b, begin.b);
	testing.expect(t, persist.contact_count >= 1);

	if !testing.expect_value(
		t, contact_event_reset_body(&scene, {10, 0, 0}), physics.Status.Ok,
	)
	{
		return;
	}
	ended: physics.Contact_Event = contact_event_step_and_drain_one(t, &scene);
	if testing.failed(t)
	{
		return;
	}
	testing.expect_value(t, ended.kind, physics.Contact_Event_Kind.End);
	testing.expect_value(t, ended.a, begin.a);
	testing.expect_value(t, ended.b, begin.b);
	testing.expect_value(t, ended.contact_count, u8(0));
	testing.expect_value(t, ended.user_a, u64(111));
	testing.expect_value(t, ended.user_b, u64(222));
	for workers in ([2]int{1, 8})
	{
		contact_event_test_regional_lifetime(t, workers, .Regions);
		contact_event_test_regional_lifetime(t, workers, .Region_Drop_Add);
	}
}

@(test)
contact_event_capacity_failures_are_retryable_without_committing_history :: proc(t: ^testing.T)
{
	scene: Contact_Event_Test_Scene;
	if contact_event_test_scene_init(t, &scene, 1, 0) != .Ok
	{
		return;
	}
	defer contact_event_test_scene_destroy(&scene);
	if !testing.expect_value(
		t, physics.world_step(&scene.world, 1.0 / 60.0), physics.Status.Ok,
	)
	{
		return;
	}

	empty: [0]physics.Contact_Event;
	written, required, status := physics.contact_events_drain(&scene.tracker, empty[:]);
	testing.expect_value(t, written, 0);
	testing.expect_value(t, required, 1);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	if !testing.expect_value(
		t, physics.contact_tracker_ensure_capacity(&scene.tracker, required), physics.Status.Ok,
	)
	{
		return;
	}

	written, required, status = physics.contact_events_drain(&scene.tracker, empty[:]);
	testing.expect_value(t, written, 0);
	testing.expect_value(t, required, 1);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);

	events: [1]physics.Contact_Event;
	written, required, status = physics.contact_events_drain(&scene.tracker, events[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, 1);
	testing.expect_value(t, required, 1);
	testing.expect_value(t, events[0].kind, physics.Contact_Event_Kind.Begin);
}

contact_event_trace :: proc(
	t: ^testing.T,
	worker_count: int,
	output: []physics.Contact_Event,
) -> int
{
	scene: Contact_Event_Test_Scene;
	if contact_event_test_scene_init(t, &scene, worker_count) != .Ok
	{
		return 0;
	}
	defer contact_event_test_scene_destroy(&scene);
	if len(output) < 3
	{
		return 0;
	}
	for step in 0 ..< 3
	{
		if step == 1 && contact_event_reset_body(&scene, {0, 0, 0}) != .Ok
		{
			return step;
		}
		if step == 2 && contact_event_reset_body(&scene, {10, 0, 0}) != .Ok
		{
			return step;
		}
		if physics.world_step(&scene.world, 1.0 / 60.0) != .Ok
		{
			return step;
		}
		written, required, status := physics.contact_events_drain(
			&scene.tracker, output[step:step + 1],
		);
		if status != .Ok || written != 1 || required != 1
		{
			return step;
		}
	}
	return 3;
}

@(test)
contact_event_trace_preserves_semantics_across_worker_counts :: proc(t: ^testing.T)
{
	one: [3]physics.Contact_Event;
	two: [3]physics.Contact_Event;
	if !testing.expect_value(t, contact_event_trace(t, 1, one[:]), len(one))
	{
		return;
	}
	if !testing.expect_value(t, contact_event_trace(t, 2, two[:]), len(two))
	{
		return;
	}
	for index in 0 ..< len(one)
	{
		testing.expect_value(t, one[index].kind, two[index].kind);
		testing.expect_value(t, one[index].contact_count, two[index].contact_count);
		testing.expect_value(t, one[index].user_a, two[index].user_a);
		testing.expect_value(t, one[index].user_b, two[index].user_b);
	}
}

@(test)
user_id_generation_distinguishes_reused_physics_handles :: proc(t: ^testing.T)
{
	scene: Contact_Event_Test_Scene;
	if contact_event_test_scene_init(t, &scene) != .Ok
	{
		return;
	}
	defer contact_event_test_scene_destroy(&scene);
	_ = contact_event_step_and_drain_one(t, &scene);
	if testing.failed(t)
	{
		return;
	}

	old_static := scene.static_body;
	if !testing.expect_value(
		t, physics.static_remove(&scene.world, old_static, .None), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_user_remove_static(&scene.user_ids, old_static), physics.Status.Ok,
	)
	{
		return;
	}
	new_static, add_status := physics.static_add(
		&scene.world,
		physics.static_body(scene.shape, physics.pose({1.5, 0, 0})),
		.None,
	);
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, new_static, old_static);
	scene.static_body = new_static;
	if !testing.expect_value(
		t, physics.contact_user_set_static(&scene.user_ids, new_static, 222), physics.Status.Ok,
	)
	{
		return;
	}
	if contact_event_reset_body(&scene, {0, 0, 0}) != .Ok
	{
		return;
	}
	if !testing.expect_value(
		t, physics.world_step(&scene.world, 1.0 / 60.0), physics.Status.Ok,
	)
	{
		return;
	}

	events: [2]physics.Contact_Event;
	written, required, status := physics.contact_events_drain(&scene.tracker, events[:]);
	if !testing.expect_value(t, status, physics.Status.Ok) ||
		!testing.expect_value(t, written, 2) ||
		!testing.expect_value(t, required, 2)
	{
		return;
	}
	begin_count := 0;
	end_count := 0;
	for event in events[:written]
	{
		testing.expect_value(t, event.user_b, u64(222));
		switch event.kind
		{
			case .Begin:
				begin_count += 1;
			case .End:
				end_count += 1;
			case .Persist:
				testing.expect(t, false);
		}
	}
	testing.expect_value(t, begin_count, 1);
	testing.expect_value(t, end_count, 1);
}

@(test)
contact_events_can_be_discarded_without_breaking_pair_history :: proc(t: ^testing.T)
{
	scene: Contact_Event_Test_Scene;
	if contact_event_test_scene_init(t, &scene) != .Ok
	{
		return;
	}
	defer contact_event_test_scene_destroy(&scene);
	if !testing.expect_value(
		t, physics.world_step(&scene.world, 1.0 / 60.0), physics.Status.Ok,
	)
	{
		return;
	}
	required, status := physics.contact_events_discard(&scene.tracker);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, required, 1);
	if contact_event_reset_body(&scene, {0, 0, 0}) != .Ok
	{
		return;
	}
	persist: physics.Contact_Event = contact_event_step_and_drain_one(t, &scene);
	if testing.failed(t)
	{
		return;
	}
	testing.expect_value(t, persist.kind, physics.Contact_Event_Kind.Persist);
}

@(test)
contact_event_resource_helpers_cover_explicit_lifecycle :: proc(t: ^testing.T)
{
	users: physics.Contact_User_Table;
	if !testing.expect_value(
		t, physics.contact_user_table_init(&users, 0, 0), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_user_table_ensure_capacity(&users, 2, 2), physics.Status.Ok,
	)
	{
		return;
	}
	body := physics.Body_Handle{value=0};
	static_body := physics.Static_Handle{value=0};
	if !testing.expect_value(
		t, physics.contact_user_set_body(&users, body, 11), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_user_set_static(&users, static_body, 22), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_user_remove_body(&users, body), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_user_remove_static(&users, static_body), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_user_table_clear(&users), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_user_table_destroy(&users), physics.Status.Ok,
	)
	{
		return;
	}

	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, small_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);
	tracker: physics.Contact_Tracker;
	if !testing.expect_value(
		t, physics.contact_tracker_init(&tracker, 0), physics.Status.Ok,
	)
	{
		return;
	}
	testing.expect_value(t, physics.contact_tracker_capacity(&tracker), 0);
	if !testing.expect_value(
		t, physics.contact_tracker_ensure_capacity(&tracker, 4), physics.Status.Ok,
	)
	{
		return;
	}
	testing.expect(t, physics.contact_tracker_capacity(&tracker) >= 4);
	if !testing.expect_value(
		t, physics.contact_tracker_bind(&tracker, &world), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_tracker_clear(&tracker), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_tracker_unbind(&tracker), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_tracker_bind(&tracker, &world), physics.Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t, physics.contact_tracker_unbind(&tracker), physics.Status.Ok,
	)
	{
		return;
	}
	testing.expect_value(t, physics.contact_tracker_destroy(&tracker), physics.Status.Ok);
}

contact_event_set_sample :: proc(
	t: ^testing.T,
	worker_count: int,
	output: []physics.Contact_Event,
) -> int
{
	scene: Contact_Event_Test_Scene;
	if contact_event_test_scene_init(t, &scene, worker_count, 8) != .Ok
	{
		return 0;
	}
	defer contact_event_test_scene_destroy(&scene);

	for index in 1 ..= 2
	{
		x := f32(index * 10);
		body, body_status := physics.body_add(
			&scene.world,
			physics.body_dynamic(
			scene.shape,
			scene.inertia,
			physics.pose({x, 0, 0}),
			{},
			physics.body_activity(-1, 255),
		),
		);
		if !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return 0;
		}
		static_body, static_status := physics.static_add(
			&scene.world,
			physics.static_body(scene.shape, physics.pose({x + 1.5, 0, 0})),
			.None,
		);
		if !testing.expect_value(t, static_status, physics.Status.Ok)
		{
			return 0;
		}
		if !testing.expect_value(
			t, physics.contact_user_set_body(&scene.user_ids, body, u64(100 + index)),
			physics.Status.Ok,
		)
		{
			return 0;
		}
		if !testing.expect_value(
			t, physics.contact_user_set_static(
			&scene.user_ids, static_body, u64(200 + index),
		),
			physics.Status.Ok,
		)
		{
			return 0;
		}
	}
	if !testing.expect_value(
		t, physics.world_step(&scene.world, 1.0 / 60.0), physics.Status.Ok,
	)
	{
		return 0;
	}
	written, required, status := physics.contact_events_drain(&scene.tracker, output);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return 0;
	}
	if !testing.expect_value(t, required, 3)
	{
		return 0;
	}
	return written;
}

contact_event_user_pair_mask :: proc(
	t: ^testing.T,
	events: []physics.Contact_Event,
) -> u8
{
	mask: u8;
	for event in events
	{
		testing.expect_value(t, event.kind, physics.Contact_Event_Kind.Begin);
		testing.expect_value(t, event.contact_count, u8(1));
		switch
		{
			case event.user_a == 111 && event.user_b == 222:
				mask |= 1 << 0;
			case event.user_a == 101 && event.user_b == 201:
				mask |= 1 << 1;
			case event.user_a == 102 && event.user_b == 202:
				mask |= 1 << 2;
			case:
				testing.expect(t, false);
		}
	}
	return mask;
}

@(test)
contact_event_contents_match_across_worker_counts_without_order_contract :: proc(t: ^testing.T)
{
	one_worker: [3]physics.Contact_Event;
	two_workers: [3]physics.Contact_Event;
	one_count := contact_event_set_sample(t, 1, one_worker[:]);
	two_count := contact_event_set_sample(t, 2, two_workers[:]);
	if !testing.expect_value(t, one_count, 3) ||
		!testing.expect_value(t, two_count, one_count)
	{
		return;
	}
	expected_mask := u8(0b111);
	testing.expect_value(
		t, contact_event_user_pair_mask(t, one_worker[:one_count]), expected_mask,
	);
	testing.expect_value(
		t, contact_event_user_pair_mask(t, two_workers[:two_count]), expected_mask,
	);
}
