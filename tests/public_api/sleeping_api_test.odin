package public_api_tests

import "core:testing"
import physics "entasis:physics"

sleeping_world_description :: proc(worker_count: i32 = 1) -> physics.World_Description
{
	description := small_world_description();
	description.gravity = {};
	description.threading.worker_count = worker_count;
	return description;
}

sleeping_body_description :: proc(shape: physics.Shape_Handle = {}) -> physics.Body_Description
{
	inertia := physics.Body_Inertia{
		inverse_inertia_tensor={xx=1, yy=1, zz=1},
		inverse_mass=1,
	};
	if physics.shape_handle_is_valid(shape)
	{
		return physics.body_dynamic(
			shape,
			inertia,
			physics.pose({}),
			{},
			physics.body_activity(100, 1),
		);
	}
	return physics.body_shapeless(
		inertia,
		physics.pose({}),
		{},
		physics.body_activity(100, 1),
	);
}

sleep_body_automatically :: proc(t: ^testing.T, world: ^physics.World, handle: physics.Body_Handle) -> physics.Body_Activation_State
{
	state: physics.Body_Activation_State;
	for _ in 0 ..< 8
	{
		if !testing.expect_value(t, physics.world_step(world, 1.0 / 60.0), physics.Status.Ok)
		{
			return .Missing;
		}
		status: physics.Status;
		state, status = physics.body_activation_state(world, handle);
		if status == .Ok && state == .Sleeping
		{
			return .Sleeping;
		}
	}
	testing.expect(t, false, "body did not enter a sleeping island");
	return state;
}

@(test)
body_activation_queries_and_explicit_awaken_use_existing_island_storage :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, sleeping_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	handle, add_status := physics.body_add(&world, sleeping_body_description());
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}

	state, state_status := physics.body_activation_state(&world, handle);
	testing.expect_value(t, state_status, physics.Status.Ok);
	testing.expect_value(t, state, physics.Body_Activation_State.Active);
	active, active_status := physics.body_is_active(&world, handle);
	testing.expect_value(t, active_status, physics.Status.Ok);
	testing.expect(t, active);

	if sleep_body_automatically(t, &world, handle) != .Sleeping
	{
		return;
	}
	state, state_status = physics.body_activation_state(&world, handle);
	testing.expect_value(t, state_status, physics.Status.Ok);
	testing.expect_value(t, state, physics.Body_Activation_State.Sleeping);
	active, active_status = physics.body_is_active(&world, handle);
	testing.expect_value(t, active_status, physics.Status.Ok);
	testing.expect(t, !active);

	testing.expect_value(t, physics.body_awaken(&world, handle), physics.Status.Ok);
	active, active_status = physics.body_is_active(&world, handle);
	testing.expect_value(t, active_status, physics.Status.Ok);
	testing.expect(t, active);
	// already-active awakening is a successful no-op
	testing.expect_value(t, physics.body_awaken(&world, handle), physics.Status.Ok);

	_, missing_status := physics.body_activation_state(&world, physics.body_handle_invalid());
	testing.expect_value(t, missing_status, physics.Status.Not_Found);
}

@(test)
static_mutation_awakening_policy_is_explicit_for_sleeping_bodies :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, sleeping_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	sphere_shape, sphere_status := physics.shape_add(&world, physics.sphere(0.5));
	if !testing.expect_value(t, sphere_status, physics.Status.Ok)
	{
		return;
	}
	box_shape, box_status := physics.shape_add(&world, physics.box(2, 2, 2));
	if !testing.expect_value(t, box_status, physics.Status.Ok)
	{
		return;
	}

	body, body_status := physics.body_add(&world, sleeping_body_description(sphere_shape));
	if !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return;
	}
	if sleep_body_automatically(t, &world, body) != .Sleeping
	{
		return;
	}

	static_handle, static_status := physics.static_add(
		&world,
		physics.static_body(box_shape, physics.pose({10, 0, 0})),
		.None,
	);
	if !testing.expect_value(t, static_status, physics.Status.Ok)
	{
		return;
	}
	still_sleeping, query_status := physics.body_is_sleeping(&world, body);
	testing.expect_value(t, query_status, physics.Status.Ok);
	testing.expect(t, still_sleeping);

	// moving an overlapping static without awakening keeps the island asleep
	testing.expect_value(
		t,
		physics.static_set_pose(&world, static_handle, physics.pose({}), .None),
		physics.Status.Ok,
	);
	still_sleeping, query_status = physics.body_is_sleeping(&world, body);
	testing.expect_value(t, query_status, physics.Status.Ok);
	testing.expect(t, still_sleeping);

	// reapplying the same bounds with Overlaps awakens the sleeping island
	testing.expect_value(
		t,
		physics.static_set_pose(&world, static_handle, physics.pose({}), .Overlaps),
		physics.Status.Ok,
	);
	active, active_status := physics.body_is_active(&world, body);
	testing.expect_value(t, active_status, physics.Status.Ok);
	testing.expect(t, active);
}

@(test)
sleep_and_awaken_state_matches_between_available_worker_counts :: proc(t: ^testing.T)
{
	one_worker: physics.World;
	two_workers: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&one_worker, sleeping_world_description(1)), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&one_worker);
	if !testing.expect_value(
		t, physics.world_init(&two_workers, sleeping_world_description(2)), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&two_workers);

	one_body, one_status := physics.body_add(&one_worker, sleeping_body_description());
	two_body, two_status := physics.body_add(&two_workers, sleeping_body_description());
	if !testing.expect_value(t, one_status, physics.Status.Ok) ||
		!testing.expect_value(t, two_status, physics.Status.Ok)
	{
		return;
	}

	for _ in 0 ..< 8
	{
		if !testing.expect_value(t, physics.world_step(&one_worker, 1.0 / 60.0), physics.Status.Ok) ||
			!testing.expect_value(t, physics.world_step(&two_workers, 1.0 / 60.0), physics.Status.Ok)
		{
			return;
		}
	}
	one_state, one_state_status := physics.body_activation_state(&one_worker, one_body);
	two_state, two_state_status := physics.body_activation_state(&two_workers, two_body);
	testing.expect_value(t, one_state_status, physics.Status.Ok);
	testing.expect_value(t, two_state_status, physics.Status.Ok);
	testing.expect_value(t, one_state, two_state);

	testing.expect_value(t, physics.body_awaken(&one_worker, one_body), physics.Status.Ok);
	testing.expect_value(t, physics.body_awaken(&two_workers, two_body), physics.Status.Ok);
	one_snapshot, one_get_status := physics.body_get(&one_worker, one_body);
	two_snapshot, two_get_status := physics.body_get(&two_workers, two_body);
	testing.expect_value(t, one_get_status, physics.Status.Ok);
	testing.expect_value(t, two_get_status, physics.Status.Ok);
	testing.expect_value(t, one_snapshot, two_snapshot);
}
