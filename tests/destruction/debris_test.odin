package destruction_tests

import "core:mem"
import "core:testing"
import destruction "entasis:destruction"
import physics "entasis:physics"

// publication captures real map ownership. all defaults are retain/natural sleep
@(test)
debris_requires_explicit_mass_loss_and_preserves_natural_sleep :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	defer commit_test_release(t, &state, &publication);
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	component: destruction.Component_ID = publication.fragments[0].component;
	body: physics.Body_Handle = publication.fragments[0].body;
	token: destruction.Fracture_Token = {100, 1, 1};
	record: destruction.Debris_Record;
	status: destruction.Debris_Status;
	record, status = destruction.debris_capture(&state.world, &publication.mapping, component, token, 5);
	testing.expect_value(t, status, destruction.Debris_Status.Ok);
	before: physics.Body_State;
	before, _ = physics.body_get(&state.world, body);
	testing.expect_value(t, destruction.debris_retire(&state.world, &record, token, max(u64), nil).status, destruction.Debris_Status.Retained);
	// padding is not an instance identity. poison only bytes after its final
	// logical field, leaving generation/slot unchanged. this intentionally
	// checks the October compiler's whole-struct comparison lowering
	id_bytes: ^[size_of(destruction.Instance_ID)]u8 = cast(^[size_of(destruction.Instance_ID)]u8)(&record.instance);
	original_id: destruction.Instance_ID = record.instance;
	for index: int = int(offset_of(destruction.Instance_ID, slot)) + size_of(i32); index < size_of(destruction.Instance_ID); index += 1
	{
		id_bytes[index] ~= 0xff;
	}
	testing.expect_value(t, destruction.debris_retire(&state.world, &record, token, max(u64), nil).status, destruction.Debris_Status.Retained);
	record.instance = original_id;
	after: physics.Body_State;
	after, _ = physics.body_get(&state.world, body);
	testing.expect_value(t, after, before);
	_, status = destruction.debris_capture(&state.world, &publication.mapping, component, token, 5, {mode=.Expired});
	testing.expect_value(t, status, destruction.Debris_Status.Invalid_Argument);
	record, status = destruction.debris_capture(&state.world, &publication.mapping, component, token, 5,
		{mode=.Expired_And_Sleeping, mass_loss=.Explicitly_Allowed, minimum_age=10});
	testing.expect_value(t, status, destruction.Debris_Status.Ok);
	testing.expect_value(t, destruction.debris_retire(&state.world, &record, token, 4, nil).status, destruction.Debris_Status.Invalid_Argument);
	testing.expect_value(t, destruction.debris_retire(&state.world, &record, token, 14, nil).status, destruction.Debris_Status.Not_Due);
	testing.expect_value(t, destruction.debris_retire(&state.world, &record, token, 15, nil).status, destruction.Debris_Status.Not_Sleeping);
	// let the ordinary simulator sleep an isolated fragment. no forced-sleep API
	testing.expect_value(t, physics.body_set_pose(&state.world, body, physics.pose({100, 100, 100})), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_velocity(&state.world, body, {}), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_activity(&state.world, body, physics.body_activity(0.01, 2)), physics.Status.Ok);
	for step: int = 0; step < 40; step += 1
	{
		testing.expect_value(t, physics.world_step(&state.world, 1.0 / 60), physics.Status.Ok);
	}
	activation: physics.Body_Activation_State;
	activation, _ = physics.body_activation_state(&state.world, body);
	testing.expect_value(t, activation, physics.Body_Activation_State.Sleeping);
	testing.expect_value(t, destruction.debris_retire(&state.world, &record, token, 45, nil).status, destruction.Debris_Status.Output_Full);
	activation, _ = physics.body_activation_state(&state.world, body);
	testing.expect_value(t, activation, physics.Body_Activation_State.Sleeping);
	events: [1]destruction.Debris_Event;
	result: destruction.Debris_Result = destruction.debris_retire(&state.world, &record, token, 45, events[:]);
	testing.expect_value(t, result.status, destruction.Debris_Status.Ok);
	testing.expect_value(t, result.emitted, 1);
	testing.expect_value(t, events[0].body, body);
	testing.expect_value(t, events[0].material_mass, 1 / f64(before.local_inertia.inverse_mass));
	testing.expect_value(t, events[0].reason, destruction.Debris_Mode.Expired_And_Sleeping);
	testing.expect_value(t, destruction.debris_retire(&state.world, &record, token, 46, nil).status, destruction.Debris_Status.Already_Retired);
}

@(test)
debris_cleanup_publishes_loss_once_and_cannot_remove_reused_body :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	defer commit_test_release(t, &state, &publication);
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	component: destruction.Component_ID = publication.fragments[0].component;
	entry: destruction.Component_Body = publication.entries[int(component)];
	testing.expect(t, entry.owned_shape != physics.shape_handle_invalid());
	token: destruction.Fracture_Token = {90, 4, 2};
	record: destruction.Debris_Record;
	status: destruction.Debris_Status;
	record, status = destruction.debris_capture(&state.world, &publication.mapping, component, token, 10,
		{mode=.Expired, mass_loss=.Explicitly_Allowed, minimum_age=1});
	testing.expect_value(t, status, destruction.Debris_Status.Ok);
	pin_description: physics.Body_State = state.plan.parent;
	pin_description.pose.position = {1000, 1000, 1000};
	pin_description.collidable.shape = entry.owned_shape;
	pin: physics.Body_Handle;
	pin, _ = physics.body_add(&state.world, pin_description);
	events: [2]destruction.Debris_Event;
	result: destruction.Debris_Result = destruction.debris_retire(&state.world, &record, token, 11, events[:1]);
	testing.expect_value(t, result.status, destruction.Debris_Status.Cleanup_Pending);
	testing.expect_value(t, result.emitted, 1);
	testing.expect_value(t, publication.entries[int(component)].body, physics.body_handle_invalid());
	published: destruction.Debris_Event = events[0];
	pin_description.collidable.shape = state.parent_hull;
	reused: physics.Body_Handle;
	reused, _ = physics.body_add(&state.world, pin_description);
	testing.expect_value(t, reused, entry.body);
	changed: destruction.Fracture_Token = token;
	changed.revision += 1;
	testing.expect_value(t, destruction.debris_retire(&state.world, &record, changed, 12, events[1:]).status, destruction.Debris_Status.Stale);
	result = destruction.debris_retire(&state.world, &record, token, 12, events[1:]);
	testing.expect_value(t, result.status, destruction.Debris_Status.Cleanup_Pending);
	testing.expect_value(t, result.emitted, 0);
	testing.expect_value(t, physics.body_remove(&state.world, pin), physics.Status.Ok);
	result = destruction.debris_retire(&state.world, &record, token, 13, nil);
	testing.expect_value(t, result.status, destruction.Debris_Status.Ok);
	testing.expect_value(t, result.emitted, 0);
	testing.expect_value(t, events[0], published);
	testing.expect_value(t, events[1], destruction.Debris_Event{});
	live: physics.Body_State;
	native_status: physics.Status;
	live, native_status = physics.body_get(&state.world, reused);
	testing.expect_value(t, native_status, physics.Status.Ok);
	testing.expect_value(t, live, pin_description);
	testing.expect_value(t, physics.body_remove(&state.world, reused), physics.Status.Ok);
}

@(test)
debris_stale_tokens_and_changed_mass_cannot_delete_material :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	defer commit_test_release(t, &state, &publication);
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	component: destruction.Component_ID = publication.fragments[2].component;
	body: physics.Body_Handle = publication.fragments[2].body;
	token: destruction.Fracture_Token = {65539, 65540, 5};
	record: destruction.Debris_Record;
	status: destruction.Debris_Status;
	record, status = destruction.debris_capture(&state.world, &publication.mapping, component, token, 0,
		{mode=.Expired, mass_loss=.Explicitly_Allowed});
	testing.expect_value(t, status, destruction.Debris_Status.Ok);
	for dimension: int = 0; dimension < 3; dimension += 1
	{
		current: destruction.Fracture_Token = token;
		switch dimension
		{
			case 0: current.object += 1;
			case 1: current.generation += 1;
			case 2: current.revision += 1;
		}
		testing.expect_value(t, destruction.debris_retire(&state.world, &record, current, 1, nil).status, destruction.Debris_Status.Stale);
	}
	saved: physics.Body_State;
	saved, _ = physics.body_get(&state.world, body);
	altered: physics.Body_Inertia = saved.local_inertia;
	altered.inverse_mass *= 2;
	testing.expect_value(t, physics.body_set_inertia(&state.world, body, altered), physics.Status.Ok);
	events: [1]destruction.Debris_Event;
	testing.expect_value(t, destruction.debris_retire(&state.world, &record, token, 1, events[:]).status, destruction.Debris_Status.Protected);
	testing.expect_value(t, physics.body_set_inertia(&state.world, body, {}), physics.Status.Ok);
	_, status = destruction.debris_capture(&state.world, &publication.mapping, component, token, 0);
	testing.expect_value(t, status, destruction.Debris_Status.Protected);
	testing.expect_value(t, physics.body_set_inertia(&state.world, body, saved.local_inertia), physics.Status.Ok);
	testing.expect_value(t, destruction.debris_retire(&state.world, &record, token, 1, events[:]).status, destruction.Debris_Status.Ok);
}

@(test)
debris_joint_rejection_retains_intent_and_reserved_polling_never_allocates :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer
	{
		testing.expect_value(t, len(tracker.allocation_map), 0);
		testing.expect_value(t, len(tracker.bad_free_array), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
	probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
	state: Staging_Test_Fixture;
	defer
	{
		probe.fail_at = 0;
		staging_test_destroy(&state);
	}
	if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	defer
	{
		probe.fail_at = 0;
		commit_test_release(t, &state, &publication);
	}
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	component: destruction.Component_ID = publication.fragments[2].component;
	body: physics.Body_Handle = publication.fragments[2].body;
	token: destruction.Fracture_Token = {100, 1, 1};
	record: destruction.Debris_Record;
	status: destruction.Debris_Status;
	record, status = destruction.debris_capture(&state.world, &publication.mapping, component, token, 0,
		{mode=.Expired, mass_loss=.Explicitly_Allowed});
	testing.expect_value(t, status, destruction.Debris_Status.Ok);
	joint: physics.Constraint_Handle;
	native_status: physics.Status;
	joint, native_status = physics.constraint_add_1(&state.world, body,
		physics.One_Body_Linear_Motor{settings=physics.motor_settings(10, 1)});
	testing.expect_value(t, native_status, physics.Status.Ok);
	events: [1]destruction.Debris_Event;
	result: destruction.Debris_Result = destruction.debris_retire(&state.world, &record, token, 1, events[:]);
	testing.expect_value(t, result.status, destruction.Debris_Status.Blocked);
	testing.expect_value(t, result.commit, destruction.Commit_Status.External_Constraint);
	testing.expect_value(t, result.emitted, 0);
	testing.expect_value(t, record.state, destruction.Debris_State.Retiring);
	testing.expect_value(t, publication.entries[int(component)].body, body);
	testing.expect_value(t, events[0], destruction.Debris_Event{});
	testing.expect_value(t, physics.constraint_remove(&state.world, joint), physics.Status.Ok);
	probe.requests = 0;
	probe.fail_at = 1;
	for iteration: int = 0; iteration < 1024; iteration += 1
	{
		// output backpressure must not reserve native removal or change physics
		result = destruction.debris_retire(&state.world, &record, token, u64(iteration + 2), nil);
		testing.expect_value(t, result.status, destruction.Debris_Status.Output_Full);
	}
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
	result = destruction.debris_retire(&state.world, &record, token, 1026, events[:]);
	testing.expect_value(t, result.status, destruction.Debris_Status.Ok);
	testing.expect_value(t, result.emitted, 1);
	testing.expect_value(t, events[0].tick, u64(1026));
}
