package destruction_tests

import memory "entasis:memory"

import "base:intrinsics"
import "core:mem"
import "core:testing"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// D17 publication/lifecycle fixtures share D16's real asset and World producer

Commit_Test_Publication :: struct
{
	mapping: destruction.Body_Map,
	transaction: destruction.Replacement_Transaction,
	output: destruction.Replacement_Output,
	entries: [4]destruction.Component_Body,
	handles: [4]physics.Body_Handle,
	events: [4]destruction.Replacement_Event,
	fragments: [12]destruction.Published_Fragment,
}

commit_test_bind :: proc (t: ^testing.T, state: ^Staging_Test_Fixture, publication: ^Commit_Test_Publication)
{
	status: destruction.Commit_Status;
	publication.mapping, status = destruction.body_map_bind(&state.world, state.split.instances[:], state.split.id, publication.entries[:]);
	testing.expect_value(t, status, destruction.Commit_Status.Ok);
	testing.expect_value(t, destruction.body_map_attach(&state.world, &publication.mapping, state.split.instances[:], state.plan.source, state.parent), destruction.Commit_Status.Ok);
	publication.transaction = {handles=publication.handles[:]};
	publication.output = {events=publication.events[:], fragments=publication.fragments[:]};
}

commit_test_apply :: proc (state: ^Staging_Test_Fixture, publication: ^Commit_Test_Publication,
	policy: destruction.External_Constraint_Policy = .Reject_Connected) -> destruction.Commit_Result
{
	return destruction.replacement_commit(&state.world, &publication.mapping, state.split.instances[:], state.plan,
		state.split.workspace, &state.stage, &publication.transaction, &publication.output, policy);
}

commit_test_release :: proc (t: ^testing.T, state: ^Staging_Test_Fixture, publication: ^Commit_Test_Publication)
{
	for index: int = 0; index < len(publication.mapping.entries); index += 1
	{
		if publication.entries[index].body != physics.body_handle_invalid()
		{
			testing.expect_value(t, physics.body_awaken(&state.world, publication.entries[index].body), physics.Status.Ok);
		}
		testing.expect_value(t, destruction.body_map_remove(&state.world, &publication.mapping, destruction.Component_ID(index)), destruction.Commit_Status.Ok);
	}
	if publication.output.world != nil
	{
		testing.expect_value(t, destruction.replacement_output_release(&state.world, &publication.output), destruction.Commit_Status.Ok);
	}
}

@(test)
replacement_publishes_complete_bodies_and_transfers_compound_ownership :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	expected: [4]physics.Body_State = state.body_backing;
	new_compounds: i32 = state.stage.shape_count;
	result: destruction.Commit_Result = commit_test_apply(&state, &publication);
	if !testing.expect_value(t, result.status, destruction.Commit_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, result.added, state.plan.piece_count);
	testing.expect_value(t, publication.output.event_count, 1);
	testing.expect_value(t, publication.output.fragment_count, state.plan.piece_count);
	testing.expect_value(t, publication.events[0].parent, state.parent);
	testing.expect_value(t, publication.events[0].instance, state.split.id);
	testing.expect_value(t, publication.events[0].fragments, destruction.Component_Range{count=state.plan.piece_count});
	testing.expect_value(t, publication.events[0].retired_shape, physics.shape_handle_invalid());
	testing.expect_value(t, state.stage.state, destruction.Shape_Stage_State.Empty);
	testing.expect_value(t, state.cache.state, destruction.Shape_Cache_State.Ready);
	testing.expect_value(t, publication.transaction.state, destruction.Commit_State.Empty);
	parent: physics.Body_State;
	status: physics.Status;
	parent, status = physics.body_get(&state.world, state.parent);
	testing.expect_value(t, status, physics.Status.Not_Found);
	owned: i32 = 0;
	for fragment, index in publication.fragments[:int(publication.output.fragment_count)]
	{
		entry: destruction.Component_Body = publication.entries[int(fragment.component)];
		testing.expect_value(t, entry.body, fragment.body);
		body: physics.Body_State;
		body, status = physics.body_get(&state.world, fragment.body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, body, expected[index]);
		if entry.owned_shape != physics.shape_handle_invalid()
		{
			owned += 1;
			testing.expect_value(t, entry.owned_shape, body.collidable.shape);
		}
	}
	testing.expect_value(t, owned, new_compounds);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.In_Use);
	testing.expect_value(t, destruction.shape_cache_destroy(&state.world, &state.cache), destruction.Staging_Status.Cleanup_Blocked);
	for step: int = 0; step < 8; step += 1
	{
		testing.expect_value(t, physics.world_step(&state.world, 1.0 / 120.0), physics.Status.Ok);
	}
	view: physics.Active_Body_View;
	view, status = physics.active_body_view(&state.world);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, view.count, int(state.plan.piece_count));
	commit_test_release(t, &state, &publication);
	testing.expect_value(t, destruction.shape_cache_destroy(&state.world, &state.cache), destruction.Staging_Status.Ok);
	info: physics.Shape_Info;
	info, status = physics.shape_inspect(&state.world, state.parent_shape);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, info.reference_count, 0); // initial application geometry was borrowed
}

@(test)
replacement_capacity_and_mapping_rejections_preserve_ready_stage :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	before: [4]destruction.Component_Body = publication.entries;
	for variant: int = 0; variant < 3; variant += 1
	{
		publication.output.events = publication.events[:] if variant != 0 else publication.events[:0];
		publication.output.fragments = publication.fragments[:] if variant != 1 else publication.fragments[:2];
		publication.transaction.handles = publication.handles[:] if variant != 2 else publication.handles[:2];
		testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Capacity_Missing);
		testing.expect_value(t, publication.entries, before);
		testing.expect_value(t, publication.output.event_count, 0);
		testing.expect_value(t, publication.output.fragment_count, 0);
		testing.expect_value(t, state.stage.state, destruction.Shape_Stage_State.Ready);
		staging_test_parent_intact(t, &state);
	}
	publication.output.events = publication.events[:];
	publication.output.fragments = publication.fragments[:];
	publication.transaction.handles = publication.handles[:];
	publication.entries[1].body = state.parent;
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Changed_Partition);
	publication.entries = before;
	publication.entries[0].body = physics.body_handle_invalid();
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Stale_Target);
	publication.entries = before;
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	commit_test_release(t, &state, &publication);
}

@(test)
replacement_body_prefix_failure_is_not_published :: proc (t: ^testing.T)
{
	request_limit: int = 0;
	prefix_failures: int = 0;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		state: Staging_Test_Fixture;
		if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
		{
			staging_test_destroy(&state);
			mem.tracking_allocator_destroy(&tracker);
			return;
		}
		// real per-body constraint-list reservation is not provided by body_set
		// capacity. force distinct cold storage using the existing native owner
		simulation_value: ^physics.Simulation;
		world_status: physics.Status;
		simulation_value, world_status = physics.world_borrow_simulation(&state.world);
		testing.expect_value(t, world_status, physics.Status.Ok);
		simulation_value.bodies.minimum_constraint_capacity_per_body = 4097;
		staging_test_refresh(t, &state);
		publication: Commit_Test_Publication;
		commit_test_bind(t, &state, &publication);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		before: [4]destruction.Component_Body = publication.entries;
		probe.requests = 0;
		probe.fail_at = failure;
		result: destruction.Commit_Result = commit_test_apply(&state, &publication);
		if failure == 0
		{
			request_limit = probe.requests;
			testing.expect_value(t, result.status, destruction.Commit_Status.Ok);
			testing.expect(t, request_limit > 0);
		}
		else
		{
			testing.expect_value(t, result.status, destruction.Commit_Status.Structural_Failure);
			if result.added > 0
			{
				prefix_failures += 1;
			}
			testing.expect_value(t, publication.entries, before);
			testing.expect_value(t, publication.output.event_count, 0);
			testing.expect_value(t, publication.output.fragment_count, 0);
			testing.expect_value(t, publication.transaction.state, destruction.Commit_State.Empty);
			testing.expect_value(t, publication.transaction.remaining, 0);
			staging_test_parent_intact(t, &state);
			view: physics.Active_Body_View;
			view, world_status = physics.active_body_view(&state.world);
			testing.expect_value(t, world_status, physics.Status.Ok);
			testing.expect_value(t, view.count, 1);
			// allocator remains failing throughout prefix/shape cleanup
			probe.fail_at = 0;
			if state.stage.state == .Empty
			{
				staging_test_refresh(t, &state);
				testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
			}
			testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
		}
		probe.fail_at = 0;
		commit_test_release(t, &state, &publication);
		staging_test_destroy(&state);
		testing.expect_value(t, len(tracker.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
	testing.expect(t, prefix_failures >= 2);
}

@(test)
replacement_revalidates_world_epoch_instance_and_partition :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 3; variant += 1
	{
		state: Staging_Test_Fixture;
		if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
		{
			staging_test_destroy(&state);
			return;
		}
		publication: Commit_Test_Publication;
		commit_test_bind(t, &state, &publication);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		before: [4]destruction.Component_Body = publication.entries;
		expected: destruction.Commit_Status;
		switch variant
		{
			case 0:
				testing.expect_value(t, physics.body_remove(&state.world, state.parent), physics.Status.Ok);
				reused: physics.Body_Handle;
				status: physics.Status;
				reused, status = physics.body_add(&state.world, state.plan.parent);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, reused, state.parent);
				expected = .Stale_Target;
			case 1:
				testing.expect_value(t, destruction.instance_release(state.split.instances[:], state.split.id), destruction.Instance_Status.Ok);
				reused_id: destruction.Instance_ID;
				instance_status: destruction.Instance_Status;
				reused_id, instance_status = destruction.instance_reserve(state.split.instances[:], 0, &state.cooked.ctx, &state.split.asset);
				testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
				testing.expect(t, reused_id.generation > state.split.id.generation);
				expected = .Stale_Instance;
			case 2:
				// a new valid direct-bond command invalidates the frozen partition
				ring: [1]destruction.Damage_Command;
				commands: [1]destruction.Damage_Command = {{instance=state.split.id, bond=0, amount=100}};
				queue: destruction.Damage_Queue;
				damage_status: destruction.Damage_Status;
				queue, damage_status = destruction.damage_queue_bind(state.split.instances[:], ring[:]);
				testing.expect_value(t, damage_status, destruction.Damage_Status.Ok);
				testing.expect_value(t, destruction.damage_enqueue(&queue, commands[:]), destruction.Damage_Status.Ok);
				testing.expect_value(t, destruction.damage_apply(&queue, 1).status, destruction.Damage_Status.Ok);
				expected = .Changed_Partition;
		}
		testing.expect_value(t, commit_test_apply(&state, &publication).status, expected);
		testing.expect_value(t, publication.entries, before);
		testing.expect_value(t, publication.output.event_count, 0);
		testing.expect_value(t, publication.output.fragment_count, 0);
		staging_test_destroy(&state);
	}
}

@(test)
replacement_rejects_joints_sleeping_and_anchored_parents_before_add :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 3; variant += 1
	{
		state: Staging_Test_Fixture;
		if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
		{
			staging_test_destroy(&state);
			return;
		}
		publication: Commit_Test_Publication;
		commit_test_bind(t, &state, &publication);
		joint: physics.Constraint_Handle;
		status: physics.Status;
		expected: destruction.Commit_Status;
		if variant == 0
		{
			joint, status = physics.constraint_add_1(&state.world, state.parent,
				physics.One_Body_Linear_Motor{target_velocity={1, 0, 0}, settings={maximum_force=10, damping=1}});
			testing.expect_value(t, status, physics.Status.Ok);
			expected = .External_Constraint;
		}
		else if variant == 1
		{
			sleeping: [1]physics.Body_Handle = {state.parent};
			testing.expect_value(t, physics.bodies_sleep_group(&state.world, sleeping[:]), physics.Status.Ok);
			expected = .Sleeping_Parent;
		}
		else
		{
			state.split.workspace.pieces[0].anchor = .World;
			expected = .Anchored_Component;
		}
		staging_test_refresh(t, &state);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		before: [4]destruction.Component_Body = publication.entries;
		testing.expect_value(t, commit_test_apply(&state, &publication).status, expected);
		testing.expect_value(t, publication.entries, before);
		testing.expect_value(t, publication.output.event_count, 0);
		staging_test_parent_intact(t, &state);
		if variant == 0
		{
			testing.expect_value(t, physics.constraint_remove(&state.world, joint), physics.Status.Ok);
		}
		else if variant == 1
		{
			testing.expect_value(t, physics.body_awaken(&state.world, state.parent), physics.Status.Ok);
		}
		else
		{
			state.split.workspace.pieces[0].anchor = .Free;
		}
		testing.expect_value(t, destruction.shape_stage_discard(&state.world, &state.stage), destruction.Staging_Status.Ok);
		staging_test_refresh(t, &state);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
		commit_test_release(t, &state, &publication);
		staging_test_destroy(&state);
	}
}

@(test)
replacement_repeated_split_retires_owned_source_and_copies_event_snapshots :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	first: destruction.Component_Body = publication.entries[0];
	unrelated: [2]destruction.Component_Body = {publication.entries[1], publication.entries[2]};
	event: destruction.Replacement_Event = publication.events[0];
	fragments: [3]destruction.Published_Fragment = {publication.fragments[0], publication.fragments[1], publication.fragments[2]};
	testing.expect(t, first.owned_shape != physics.shape_handle_invalid());
	// a real second fracture of the remaining two-chunk source component
	state.parent = first.body;
	parent: physics.Body_State;
	stage_status: destruction.Staging_Status;
	state.target, parent, stage_status = destruction.staging_target_capture(&state.world, state.parent);
	testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
	breaks: [1]destruction.Bond_ID = {0};
	changes: []destruction.Component_Change = split_test_break(t, &state.split, breaks[:]);
	split_status: destruction.Split_Status;
	state.plan, split_status = destruction.split_plan_prepare(state.split.instances[:], state.split.id,
		state.split.mass_data, parent, changes, state.split.workspace);
	testing.expect_value(t, split_status, destruction.Split_Status.Ok);
	testing.expect_value(t, state.plan.piece_count, 2);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	testing.expect_value(t, publication.output.event_count, 2);
	testing.expect_value(t, publication.output.fragment_count, 5);
	testing.expect_value(t, publication.events[0], event);
	for fragment, index in fragments
	{
		testing.expect_value(t, publication.fragments[index], fragment);
	}
	testing.expect_value(t, publication.entries[1], unrelated[0]);
	testing.expect_value(t, publication.entries[2], unrelated[1]);
	testing.expect_value(t, publication.events[1].retired_shape, first.owned_shape);
	testing.expect_value(t, publication.events[1].parent, first.body);
	info: physics.Shape_Info;
	status: physics.Status;
	info, status = physics.shape_inspect(&state.world, first.owned_shape);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, info.reference_count, 0);
	testing.expect_value(t, destruction.replacement_output_release(&state.world, &publication.output), destruction.Commit_Status.Ok);
	info, status = physics.shape_inspect(&state.world, first.owned_shape);
	testing.expect_value(t, status, physics.Status.Not_Found);
	commit_test_release(t, &state, &publication);
}

@(test)
replacement_teardown_retains_blocked_shape_without_replaying_body_removal :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	owned: destruction.Component_Body = publication.entries[0];
	extra: physics.Body_Handle;
	status: physics.Status;
	description: physics.Body_State;
	description, status = physics.body_get(&state.world, owned.body);
	testing.expect_value(t, status, physics.Status.Ok);
	extra, status = physics.body_add(&state.world, description);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, destruction.body_map_remove(&state.world, &publication.mapping, 0), destruction.Commit_Status.Cleanup_Blocked);
	testing.expect_value(t, publication.entries[0].body, physics.body_handle_invalid());
	testing.expect_value(t, publication.entries[0].owned_shape, owned.owned_shape);
	// reuse the removed body's numeric ID while its shape has a blocking reader
	reused: physics.Body_Handle;
	reused, status = physics.body_add(&state.world, description);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, reused, owned.body);
	testing.expect_value(t, destruction.body_map_remove(&state.world, &publication.mapping, 0), destruction.Commit_Status.Cleanup_Blocked);
	description, status = physics.body_get(&state.world, reused);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.body_remove(&state.world, extra), physics.Status.Ok);
	testing.expect_value(t, physics.body_remove(&state.world, reused), physics.Status.Ok);
	testing.expect_value(t, destruction.body_map_remove(&state.world, &publication.mapping, 0), destruction.Commit_Status.Ok);
	testing.expect_value(t, publication.entries[0].owned_shape, physics.shape_handle_invalid());
	commit_test_release(t, &state, &publication);
}

@(test)
replacement_warm_commit_and_retirement_make_zero_allocator_requests :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
	state: Staging_Test_Fixture;
	if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
	{
		staging_test_destroy(&state);
		mem.tracking_allocator_destroy(&tracker);
		return;
	}
	for cycle: int = 0; cycle < 65; cycle += 1
	{
		publication: Commit_Test_Publication;
		commit_test_bind(t, &state, &publication);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
		commit_test_release(t, &state, &publication);
		if cycle == 0
		{
			probe.requests = 0;
			probe.fail_at = 1;
		}
		if cycle < 64
		{
			status: physics.Status;
			state.parent, status = physics.body_add(&state.world, state.plan.parent);
			testing.expect_value(t, status, physics.Status.Ok);
			staging_test_refresh(t, &state);
		}
	}
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
	staging_test_destroy(&state);
	testing.expect_value(t, len(tracker.allocation_map), 0);
	mem.tracking_allocator_destroy(&tracker);
}

@(test)
replacement_removes_real_solver_contacts_and_steps_only_fragments :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 2; variant += 1
	{
		state: Staging_Test_Fixture;
		defer staging_test_destroy(&state);
		if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
		{
			return;
		}
		// the shared mass/staging fixture uses a mode-only CCD tag to test copying
		// actual contact execution needs the positive sweep thresholds as well
		collidable: physics.Collidable_Description = state.plan.parent.collidable;
		collidable.continuity = physics.ccd_continuous();
		testing.expect_value(t, physics.body_set_collidable(&state.world, state.parent, collidable), physics.Status.Ok);
		bounds: physics.Shape_Bounds;
		status: physics.Status;
		bounds, status = physics.shape_bounds(&state.world, state.parent_shape, state.plan.parent.pose.orientation);
		testing.expect_value(t, status, physics.Status.Ok);
		floor_shape: physics.Shape_Handle;
		floor_shape, status = physics.shape_add(&state.world, physics.box(100, 2, 100));
		testing.expect_value(t, status, physics.Status.Ok);
		floor: physics.Static_Handle;
		neighbor: physics.Body_Handle;
		floor_pose: physics.Rigid_Pose = physics.pose({10, state.plan.parent.pose.position.y + bounds.min.y - 0.8, 30});
		if variant == 0
		{
			floor, status = physics.static_add(&state.world, physics.static_body(floor_shape, floor_pose), .None);
		}
		else
		{
			floor_inertia: physics.Body_Inertia;
			floor_inertia, status = physics.shape_inertia(physics.box(100, 2, 100), 1000);
			testing.expect_value(t, status, physics.Status.Ok);
			neighbor, status = physics.body_add(&state.world, physics.body_dynamic(floor_shape,
				floor_inertia, floor_pose, {}, physics.body_activity(-1)));
		}
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&state.world, 1.0 / 120.0), physics.Status.Ok);
		contacts: int;
		contacts, status = physics.body_constraint_count(&state.world, state.parent);
		testing.expect_value(t, status, physics.Status.Ok);
		if !testing.expect(t, contacts > 0)
		{
			return;
		}
		simulation_value: ^physics.Simulation;
		simulation_value, status = physics.world_borrow_simulation(&state.world);
		testing.expect_value(t, status, physics.Status.Ok);
		pair_count: int = simulation_value.narrow_phase.pair_cache.mapping.count;
		testing.expect(t, pair_count > 0);
		parent: physics.Body_State;
		stage_status: destruction.Staging_Status;
		state.target, parent, stage_status = destruction.staging_target_capture(&state.world, state.parent);
		testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
		changes: [3]destruction.Component_Change;
		for index: int = 0; index < int(state.plan.piece_count); index += 1
		{
			changes[index] = state.split.graph.changes[index];
		}
		split_status: destruction.Split_Status;
		state.plan, split_status = destruction.split_plan_prepare(state.split.instances[:], state.split.id,
			state.split.mass_data, parent, changes[:int(state.plan.piece_count)], state.split.workspace);
		testing.expect_value(t, split_status, destruction.Split_Status.Ok);
		publication: Commit_Test_Publication;
		commit_test_bind(t, &state, &publication);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
		simulation_value, status = physics.world_borrow_simulation(&state.world);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, simulation_value.solver.active_set.constraint_count, 0);
		testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 0);
		if variant == 1
		{
			neighbor_contacts: int;
			neighbor_status: physics.Status;
			neighbor_contacts, neighbor_status = physics.body_constraint_count(&state.world, neighbor);
			testing.expect_value(t, neighbor_status, physics.Status.Ok);
			testing.expect_value(t, neighbor_contacts, 0);
		}
		for step: int = 0; step < 12; step += 1
		{
			testing.expect_value(t, physics.world_step(&state.world, 1.0 / 120.0), physics.Status.Ok);
		}
		view: physics.Active_Body_View;
		view, status = physics.active_body_view(&state.world);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, view.count, 3 + variant);
		commit_test_release(t, &state, &publication);
		if variant == 0
		{
			testing.expect_value(t, physics.static_remove(&state.world, floor, .None), physics.Status.Ok);
		}
		else
		{
			testing.expect_value(t, physics.body_remove(&state.world, neighbor), physics.Status.Ok);
		}
	}
}

@(test)
replacement_event_cleanup_keeps_exact_retired_shape_obligations :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	state.parent = publication.entries[0].body;
	parent: physics.Body_State;
	stage_status: destruction.Staging_Status;
	state.target, parent, stage_status = destruction.staging_target_capture(&state.world, state.parent);
	testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
	breaks: [1]destruction.Bond_ID = {0};
	changes: []destruction.Component_Change = split_test_break(t, &state.split, breaks[:]);
	split_status: destruction.Split_Status;
	state.plan, split_status = destruction.split_plan_prepare(state.split.instances[:], state.split.id,
		state.split.mass_data, parent, changes, state.split.workspace);
	testing.expect_value(t, split_status, destruction.Split_Status.Ok);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	retired: physics.Shape_Handle = publication.events[1].retired_shape;
	extra: physics.Body_Handle;
	status: physics.Status;
	extra, status = physics.body_add(&state.world, parent);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, destruction.replacement_output_release(&state.world, &publication.output), destruction.Commit_Status.Cleanup_Blocked);
	testing.expect_value(t, publication.output.event_count, 2);
	testing.expect_value(t, publication.output.fragment_count, 5);
	testing.expect_value(t, publication.events[1].retired_shape, retired);
	testing.expect_value(t, physics.body_remove(&state.world, extra), physics.Status.Ok);
	testing.expect_value(t, destruction.replacement_output_release(&state.world, &publication.output), destruction.Commit_Status.Ok);
	testing.expect_value(t, publication.output.event_count, 0);
	testing.expect_value(t, publication.output.fragment_count, 0);
	commit_test_release(t, &state, &publication);
}

@(test)
replacement_failed_repeat_preserves_published_prefix_and_owned_source :: proc (t: ^testing.T)
{
	request_limit: int = 0;
	prefix_failures: int = 0;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		state: Staging_Test_Fixture;
		if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
		{
			staging_test_destroy(&state);
			mem.tracking_allocator_destroy(&tracker);
			return;
		}
		publication: Commit_Test_Publication;
		commit_test_bind(t, &state, &publication);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
		state.parent = publication.entries[0].body;
		simulation_value: ^physics.Simulation;
		status: physics.Status;
		simulation_value, status = physics.world_borrow_simulation(&state.world);
		testing.expect_value(t, status, physics.Status.Ok);
		simulation_value.bodies.minimum_constraint_capacity_per_body = 4097;
		parent: physics.Body_State;
		stage_status: destruction.Staging_Status;
		state.target, parent, stage_status = destruction.staging_target_capture(&state.world, state.parent);
		testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
		breaks: [1]destruction.Bond_ID = {0};
		changes: []destruction.Component_Change = split_test_break(t, &state.split, breaks[:]);
		split_status: destruction.Split_Status;
		state.plan, split_status = destruction.split_plan_prepare(state.split.instances[:], state.split.id,
			state.split.mass_data, parent, changes, state.split.workspace);
		testing.expect_value(t, split_status, destruction.Split_Status.Ok);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		old_entries: [4]destruction.Component_Body = publication.entries;
		old_event: destruction.Replacement_Event = publication.events[0];
		old_fragments: [3]destruction.Published_Fragment;
		intrinsics.mem_copy_non_overlapping(raw_data(old_fragments[:]), raw_data(publication.fragments[:3]), min(len(old_fragments[:]), len(publication.fragments[:3])) * size_of((publication.fragments[:3])[0]));
		probe.requests = 0;
		probe.fail_at = failure;
		result: destruction.Commit_Result = commit_test_apply(&state, &publication);
		if failure == 0
		{
			request_limit = probe.requests;
			testing.expect(t, request_limit > 0);
			testing.expect_value(t, result.status, destruction.Commit_Status.Ok);
		}
		else
		{
			testing.expect_value(t, result.status, destruction.Commit_Status.Structural_Failure);
			if result.added > 0
			{
				prefix_failures += 1;
			}
			testing.expect_value(t, publication.entries, old_entries);
			testing.expect_value(t, publication.output.event_count, 1);
			testing.expect_value(t, publication.output.fragment_count, 3);
			testing.expect_value(t, publication.events[0], old_event);
			for fragment, index in old_fragments
			{
				testing.expect_value(t, publication.fragments[index], fragment);
			}
			live: physics.Body_State;
			live, status = physics.body_get(&state.world, state.parent);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, live, parent);
			info: physics.Shape_Info;
			info, status = physics.shape_inspect(&state.world, old_entries[0].owned_shape);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, info.reference_count, 1);
			probe.fail_at = 0;
			if state.stage.state == .Empty
			{
				staging_test_refresh(t, &state);
				testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
			}
			testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
		}
		probe.fail_at = 0;
		testing.expect_value(t, publication.output.event_count, 2);
		testing.expect_value(t, publication.output.fragment_count, 5);
		commit_test_release(t, &state, &publication);
		staging_test_destroy(&state);
		testing.expect_value(t, len(tracker.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
	testing.expect(t, prefix_failures > 0);
}

@(test)
replacement_return_stack_reservation_is_local_to_affected_ids :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	unrelated: physics.Body_State = physics.body_shapeless(
		{inverse_mass=1, inverse_inertia_tensor={xx=1, yy=1, zz=1}}, physics.pose(), {}, physics.body_activity(-1));
	for index: int = 0; index < 65536; index += 1
	{
		handle: physics.Body_Handle;
		status: physics.Status;
		handle, status = physics.body_add(&state.world, unrelated);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, int(handle.value), index + 1);
	}
	simulation_value: ^physics.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&state.world);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, simulation_value.bodies.handle_pool.available_id_count, 0);
	testing.expect_value(t, memory.id_pool_compact(&simulation_value.bodies.handle_pool, 1, simulation_value.pool), memory.Memory_Status.Ok);
	commit_status: destruction.Commit_Status;
	commit_status, status, _ = destruction.commit_reserve_removal(&state.world, state.parent, 3);
	testing.expect_value(t, commit_status, destruction.Commit_Status.Ok);
	testing.expect_value(t, status, physics.Status.Ok);
	return_slots: int = int(simulation_value.bodies.handle_pool.available_ids.length);
	testing.expect_value(t, return_slots, 4); // three rollback IDs, not 65,540 total IDs
	staging_test_refresh(t, &state);
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	testing.expect_value(t, publication.handles[0].value, 65537);
	commit_test_release(t, &state, &publication);
	testing.expect_value(t, simulation_value.bodies.handle_pool.available_id_count, 4);
	testing.expect_value(t, int(simulation_value.bodies.handle_pool.available_ids.length), 4);
}

@(test)
replacement_reservation_failure_retains_ready_stage_for_direct_retry :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
	state: Staging_Test_Fixture;
	if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
	{
		staging_test_destroy(&state);
		mem.tracking_allocator_destroy(&tracker);
		return;
	}
	simulation_value: ^physics.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&state.world);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, memory.id_pool_compact(&simulation_value.bodies.handle_pool, 1, simulation_value.pool), memory.Memory_Status.Ok);
	staging_test_refresh(t, &state);
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	before: [4]destruction.Component_Body = publication.entries;
	// occupy only the reusable 4-ID bucket slots. the next real reserve must
	// request allocator backing, which remains unavailable through rejection
	held: [512]memory.Buffer(i32);
	held_count: int = 0;
	probe.requests = 0;
	probe.fail_at = 1;
	for held_count < len(held)
	{
		span: memory.Buffer(i32);
		memory_status: memory.Memory_Status;
		span, memory_status = memory.buffer_pool_take_at_least(simulation_value.pool, i32, 4);
		if memory_status != .Ok
		{
			break;
		}
		held[held_count] = span;
		held_count += 1;
	}
	testing.expect(t, held_count < len(held));
	testing.expect(t, probe.requests > 0);
	probe.requests = 0;
	result: destruction.Commit_Result = commit_test_apply(&state, &publication);
	testing.expect_value(t, result.status, destruction.Commit_Status.Structural_Failure);
	testing.expect_value(t, result.cause, physics.Status.Capacity_Missing);
	testing.expect_value(t, result.added, 0);
	testing.expect(t, probe.requests > 0);
	testing.expect_value(t, publication.entries, before);
	testing.expect_value(t, publication.output.event_count, 0);
	testing.expect_value(t, publication.output.fragment_count, 0);
	testing.expect_value(t, publication.transaction.state, destruction.Commit_State.Empty);
	testing.expect_value(t, state.stage.state, destruction.Shape_Stage_State.Ready);
	staging_test_parent_intact(t, &state);
	for index: int = 0; index < held_count; index += 1
	{
		testing.expect_value(t, memory.buffer_pool_return(simulation_value.pool, &held[index]), memory.Memory_Status.Ok);
	}
	probe.fail_at = 0;
	// no recapture/restage: rejection refreshed only its own view invalidation
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	commit_test_release(t, &state, &publication);
	staging_test_destroy(&state);
	testing.expect_value(t, len(tracker.allocation_map), 0);
	mem.tracking_allocator_destroy(&tracker);
}

when simulation.PRECISION_MODE == .Double_Coordinates
{
	@(test)
	mixed64_world_bindings_reject_without_mutation :: proc (t: ^testing.T)
	{
		probe: Asset_Allocation_Probe = {backing=context.allocator};
		fixture: Runtime_Cut_Test_Fixture;
		defer runtime_cut_test_destroy(t, &fixture);
		if !testing.expect_value(t, runtime_cut_test_init(t, &fixture,
			{procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
		{
			return;
		}
		position: simulation.Global_Position = {1099511627776.125, -549755813888.25, 274877906944.5};
		testing.expect_value(t, physics.body_set_global_pose(&fixture.world, fixture.parent,
			{position=position, orientation=fixture.original.pose.orientation}), physics.Status.Ok);
		before_pose: physics.Global_Pose;
		status: physics.Status;
		before_pose, status = physics.body_get_global_pose(&fixture.world, fixture.parent);
		testing.expect_value(t, status, physics.Status.Ok);
		fixture.source.slots[0] = &fixture.source.hull;
		chunks: [1]destruction.Chunk = {asset_test_chunk()};
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&fixture.metadata,
			{chunks=chunks[:], shape_slots=fixture.source.slots[:]});
		testing.expect_value(t, asset_status, destruction.Asset_Status.Ok);
		defer destruction.asset_destroy(&asset);
		instances: [1]destruction.Instance;
		id: destruction.Instance_ID;
		instance_status: destruction.Instance_Status;
		id, instance_status = destruction.instance_reserve(instances[:], 0, &fixture.metadata, &asset);
		testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
		defer destruction.instance_release(instances[:], id);
		handles: [1]physics.Shape_Handle = {fixture.shape};
		entries: [1]destruction.Component_Body = {{body=fixture.parent, owned_shape=fixture.shape}};
		before_handle: physics.Shape_Handle = handles[0];
		before_entry: destruction.Component_Body = entries[0];
		world_bytes: u64 = memory.buffer_pool_total_allocated_byte_count(&fixture.pool);
		metadata_bytes: u64 = memory.buffer_pool_total_allocated_byte_count(&fixture.metadata.pool);
		live_assets: int = fixture.metadata.live_assets;
		queue: destruction.Fragment_Admission;
		admission_slots: [1]destruction.Admission_Slot;
		testing.expect_value(t, destruction.admission_bind(&queue, admission_slots[:],
			{pending_cuts=1, staged_bytes=1024, created_bodies=2, collision_units=1024, commit_work=1024}),
			destruction.Admission_Status.Ok);
		ticket: destruction.Admission_Ticket;
		admission_status: destruction.Admission_Status;
		token: destruction.Fracture_Token = fixture.publications[0].token;
		ticket, admission_status = destruction.admission_enqueue(&queue, 1, token, 1024);
		testing.expect_value(t, admission_status, destruction.Admission_Status.Ok);
		testing.expect_value(t, destruction.admission_begin_frame(&queue, 1), destruction.Admission_Status.Ok);
		before_queue: destruction.Fragment_Admission = queue;
		before_slot: destruction.Admission_Slot = admission_slots[0];
		probe.requests = 0;
		probe.fail_at = 1;

		target: destruction.Staging_Target;
		body: physics.Body_State;
		staging_status: destruction.Staging_Status;
		target, body, staging_status = destruction.staging_target_capture(&fixture.world, fixture.parent);
		testing.expect_value(t, staging_status, destruction.Staging_Status.Invalid_Argument);
		testing.expect_value(t, target.world, physics.World(nil));
		testing.expect_value(t, body, physics.Body_State{});
		cache: destruction.Shape_Cache;
		cache, staging_status = destruction.shape_cache_bind(&fixture.world, &asset, handles[:]);
		testing.expect_value(t, staging_status, destruction.Staging_Status.Invalid_Argument);
		testing.expect_value(t, cache.state, destruction.Shape_Cache_State.Empty);
		testing.expect_value(t, handles[0], before_handle);
		testing.expect_value(t, destruction.staging_reserve_shapes(&fixture.world, 1, 1), physics.Status.Invalid_Argument);
		mapping: destruction.Body_Map;
		commit_status: destruction.Commit_Status;
		mapping, commit_status = destruction.body_map_bind(&fixture.world, instances[:], id, entries[:]);
		testing.expect_value(t, commit_status, destruction.Commit_Status.Invalid_Argument);
		testing.expect_value(t, mapping.state, destruction.Body_Map_State.Empty);
		testing.expect_value(t, entries[0], before_entry);
		cause: physics.Status;
		count: int;
		commit_status, cause, count = destruction.commit_reserve_removal(&fixture.world, fixture.parent, 2);
		testing.expect_value(t, commit_status, destruction.Commit_Status.Invalid_Argument);
		testing.expect_value(t, cause, physics.Status.Invalid_Argument);
		testing.expect_value(t, count, 0);
		testing.expect_value(t, destruction.anchor_awaken_overlaps(&fixture.world, fixture.parent), physics.Status.Invalid_Argument);
		fixture.cut.staging_status = .Stale_Target;
		testing.expect_value(t, destruction.runtime_cut_prepare(&fixture.world, &fixture.metadata,
			fixture.publications[0], token, fixture.parent, physics.material_default(), &fixture.cut),
			destruction.Runtime_Cut_Status.Invalid_Argument);
		testing.expect_value(t, fixture.cut.state, destruction.Runtime_Cut_State.Empty);
		testing.expect_value(t, fixture.cut.staging_status, destruction.Staging_Status.Stale_Target);
		transaction: destruction.Replacement_Transaction;
		stage: destruction.Shape_Stage;
		plan_backing: [64]u64;
		workspace: destruction.Split_Plan_Workspace;
		split_status: destruction.Split_Status;
		workspace, split_status = destruction.split_plan_workspace_bind(plan_backing[:], 2, 2);
		testing.expect_value(t, split_status, destruction.Split_Status.Ok);
		result: destruction.Admission_Commit_Result = destruction.admission_commit_split(&queue,
			ticket, token, &fixture.world, &mapping, instances[:], {}, workspace, &stage,
			&transaction, &fixture.output);
		testing.expect_value(t, result.status, destruction.Admission_Status.Invalid_Argument);
		testing.expect_value(t, transaction.state, destruction.Commit_State.Empty);
		admission_test_unchanged(t, queue, before_queue);
		testing.expect_value(t, admission_slots[0], before_slot);
		testing.expect_value(t, fixture.output.event_count, 0);
		testing.expect_value(t, fixture.output.fragment_count, 0);
		testing.expect_value(t, fixture.metadata.live_assets, live_assets);
		testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&fixture.pool), world_bytes);
		testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&fixture.metadata.pool), metadata_bytes);
		testing.expect_value(t, probe.requests, 0);
		probe.fail_at = 0;
		after_pose: physics.Global_Pose;
		after_pose, status = physics.body_get_global_pose(&fixture.world, fixture.parent);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, after_pose, before_pose);
		testing.expect_value(t, after_pose.position, position);
	}
}
