package destruction_tests

import "base:intrinsics"
import "core:mem"
import "core:testing"
import "core:thread"
import destruction "entasis:destruction"
import physics "entasis:physics"

admission_test_unchanged :: proc (t: ^testing.T, actual, expected: destruction.Fragment_Admission)
{
	testing.expect_value(t, actual.limits, expected.limits);
	testing.expect_value(t, actual.used, expected.used);
	testing.expect_value(t, actual.staged_bytes, expected.staged_bytes);
	testing.expect_value(t, actual.state, expected.state);
	testing.expect_value(t, actual.head, expected.head);
	testing.expect_value(t, actual.count, expected.count);
	testing.expect_value(t, actual.frame, expected.frame);
	testing.expect_value(t, actual.generation, expected.generation);
	testing.expect_value(t, actual.last_sequence, expected.last_sequence);
	testing.expect_value(t, raw_data(actual.slots), raw_data(expected.slots));
	testing.expect_value(t, len(actual.slots), len(expected.slots));
}

@(test)
admission_defers_whole_split_without_partial_bodies :: proc (t: ^testing.T)
{
	for budget: int = 0; budget < 3; budget += 1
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
		cost: destruction.Admission_Cost;
		status: destruction.Admission_Status;
		cost, status = destruction.admission_split_cost(&state.split.asset, state.plan, state.split.workspace);
		testing.expect_value(t, status, destruction.Admission_Status.Ok);
		// four cube children, even though two slot pointers refer to one hull
		testing.expect_value(t, cost, destruction.Admission_Cost{3, 4 * (1 + 8 + 6 + 24), 7});
		limits: destruction.Admission_Limits = {pending_cuts=1, staged_bytes=128,
			created_bodies=cost.created_bodies, collision_units=cost.collision_units, commit_work=cost.commit_work};
		expected: destruction.Admission_Status;
		switch budget
		{
			case 0:
				limits.created_bodies -= 1;
				expected = .Body_Limit;
			case 1:
				limits.collision_units -= 1;
				expected = .Collision_Limit;
			case 2:
				limits.commit_work -= 1;
				expected = .Work_Limit;
		}
		queue: destruction.Fragment_Admission;
		slots: [1]destruction.Admission_Slot;
		testing.expect_value(t, destruction.admission_bind(&queue, slots[:], limits), destruction.Admission_Status.Ok);
		token: destruction.Fracture_Token = {object=70000, generation=3, revision=4};
		ticket: destruction.Admission_Ticket;
		ticket, status = destruction.admission_enqueue(&queue, 1, token, 128);
		testing.expect_value(t, status, destruction.Admission_Status.Ok);
		testing.expect_value(t, destruction.admission_begin_frame(&queue, 1), destruction.Admission_Status.Ok);
		before: destruction.Fragment_Admission = queue;
		before_slot: destruction.Admission_Slot = slots[0];
		health: [3]f32;
		intrinsics.mem_copy_non_overlapping(raw_data(health[:]), raw_data(state.split.instances[0].bond_health), min(len(health[:]), len(state.split.instances[0].bond_health)) * size_of((state.split.instances[0].bond_health)[0]));
		for retry: int = 0; retry < 16; retry += 1
		{
			result: destruction.Admission_Commit_Result = destruction.admission_commit_split(&queue, ticket, token,
				&state.world, &publication.mapping, state.split.instances[:], state.plan, state.split.workspace,
				&state.stage, &publication.transaction, &publication.output);
			testing.expect_value(t, result.status, expected);
			admission_test_unchanged(t, queue, before);
			testing.expect_value(t, slots[0], before_slot);
			testing.expect_value(t, publication.output.event_count, 0);
			testing.expect_value(t, publication.output.fragment_count, 0);
			testing.expect_value(t, state.stage.state, destruction.Shape_Stage_State.Ready);
			staging_test_parent_intact(t, &state);
		}
		limits.created_bodies = cost.created_bodies;
		limits.collision_units = cost.collision_units;
		limits.commit_work = cost.commit_work;
		testing.expect_value(t, destruction.admission_set_limits(&queue, limits), destruction.Admission_Status.Ok);
		result: destruction.Admission_Commit_Result = destruction.admission_commit_split(&queue, ticket, token,
			&state.world, &publication.mapping, state.split.instances[:], state.plan, state.split.workspace,
			&state.stage, &publication.transaction, &publication.output);
		testing.expect_value(t, result.status, destruction.Admission_Status.Ok);
		testing.expect_value(t, result.commit.added, 3);
		testing.expect_value(t, publication.output.event_count, 1);
		testing.expect_value(t, publication.output.fragment_count, 3);
		testing.expect_value(t, queue.count, 0);
		testing.expect_value(t, queue.staged_bytes, u64(0));
		for value, index in health
		{
			testing.expect_value(t, state.split.instances[0].bond_health[index], value);
		}
		testing.expect_value(t, destruction.admission_start(&queue, ticket, token, cost), destruction.Admission_Status.Stale);
		commit_test_release(t, &state, &publication);
		staging_test_destroy(&state);
	}
}

@(test)
admission_pending_bytes_order_resize_and_retry_are_bounded :: proc (t: ^testing.T)
{
	slots: [3]destruction.Admission_Slot;
	queue: destruction.Fragment_Admission;
	limits: destruction.Admission_Limits = {pending_cuts=2, staged_bytes=100, created_bodies=2, collision_units=7, commit_work=9};
	testing.expect_value(t, destruction.admission_bind(&queue, slots[:], limits), destruction.Admission_Status.Ok);
	token: destruction.Fracture_Token = {1, 2, 3};
	a, b, rejected: destruction.Admission_Ticket;
	status: destruction.Admission_Status;
	a, status = destruction.admission_enqueue(&queue, 10, token, 60);
	testing.expect_value(t, status, destruction.Admission_Status.Ok);
	before: destruction.Fragment_Admission = queue;
	rejected, status = destruction.admission_enqueue(&queue, 11, token, 41);
	testing.expect_value(t, status, destruction.Admission_Status.Staged_Bytes_Limit);
	testing.expect_value(t, rejected, destruction.Admission_Ticket{});
	admission_test_unchanged(t, queue, before);
	b, status = destruction.admission_enqueue(&queue, 11, token, 40);
	testing.expect_value(t, status, destruction.Admission_Status.Ok);
	_, status = destruction.admission_enqueue(&queue, 12, token, 0);
	testing.expect_value(t, status, destruction.Admission_Status.Pending_Limit);
	testing.expect_value(t, destruction.admission_cancel(&queue, b), destruction.Admission_Status.Out_Of_Order);
	testing.expect_value(t, destruction.admission_resize(&queue, a, 61), destruction.Admission_Status.Staged_Bytes_Limit);
	testing.expect_value(t, destruction.admission_resize(&queue, a, 59), destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_resize(&queue, b, 41), destruction.Admission_Status.Ok);
	testing.expect_value(t, queue.staged_bytes, u64(100));
	testing.expect_value(t, destruction.admission_close(&queue), destruction.Admission_Status.In_Use);
	testing.expect_value(t, destruction.admission_begin_frame(&queue, 1), destruction.Admission_Status.Ok);
	cost: destruction.Admission_Cost = {2, 7, 9};
	testing.expect_value(t, destruction.admission_start(&queue, b, token, cost), destruction.Admission_Status.Out_Of_Order);
	changed: destruction.Fracture_Token = token;
	changed.generation += 1;
	testing.expect_value(t, destruction.admission_start(&queue, a, changed, cost), destruction.Admission_Status.Stale);
	testing.expect_value(t, destruction.admission_start(&queue, a, token, cost), destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_begin_frame(&queue, 2), destruction.Admission_Status.In_Use);
	testing.expect_value(t, destruction.admission_cancel(&queue, a), destruction.Admission_Status.In_Use);
	testing.expect_value(t, destruction.admission_resize(&queue, b, 0), destruction.Admission_Status.In_Use);
	testing.expect_value(t, destruction.admission_set_limits(&queue, limits), destruction.Admission_Status.In_Use);
	testing.expect_value(t, destruction.admission_finish(&queue, a, .Retry), destruction.Admission_Status.Ok);
	testing.expect_value(t, queue.used, cost);
	testing.expect_value(t, queue.staged_bytes, u64(100));
	testing.expect_value(t, destruction.admission_start(&queue, a, token, cost), destruction.Admission_Status.Body_Limit);
	testing.expect_value(t, destruction.admission_begin_frame(&queue, 1), destruction.Admission_Status.Out_Of_Order);
	testing.expect_value(t, destruction.admission_begin_frame(&queue, 2), destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_start(&queue, a, token, cost), destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_finish(&queue, a, .Published), destruction.Admission_Status.Ok);
	testing.expect_value(t, queue.staged_bytes, u64(41));
	testing.expect_value(t, destruction.admission_start(&queue, b, token, cost), destruction.Admission_Status.Body_Limit);
	testing.expect_value(t, destruction.admission_cancel(&queue, b), destruction.Admission_Status.Ok);
	testing.expect_value(t, queue.used, cost);
	testing.expect_value(t, destruction.admission_close(&queue), destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_bind(&queue, slots[:], limits), destruction.Admission_Status.Ok);
	_, status = destruction.admission_enqueue(&queue, 10, token, 1);
	testing.expect_value(t, status, destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_cancel(&queue, a), destruction.Admission_Status.Stale);
}

@(test)
admission_counters_do_not_wrap_and_faulted_work_cannot_reset :: proc (t: ^testing.T)
{
	slots: [2]destruction.Admission_Slot;
	queue: destruction.Fragment_Admission;
	limits: destruction.Admission_Limits = {2, max(u64), max(u64), max(u64), max(u64)};
	testing.expect_value(t, destruction.admission_bind(&queue, slots[:], limits), destruction.Admission_Status.Ok);
	token: destruction.Fracture_Token = {max(u64), max(u64), max(u64)};
	a, b: destruction.Admission_Ticket;
	status: destruction.Admission_Status;
	a, status = destruction.admission_enqueue(&queue, max(u64) - 1, token, max(u64) - 1);
	testing.expect_value(t, status, destruction.Admission_Status.Ok);
	_, status = destruction.admission_enqueue(&queue, max(u64), token, 2);
	testing.expect_value(t, status, destruction.Admission_Status.Staged_Bytes_Limit);
	b, status = destruction.admission_enqueue(&queue, max(u64), token, 1);
	testing.expect_value(t, status, destruction.Admission_Status.Ok);
	testing.expect_value(t, queue.staged_bytes, max(u64));
	testing.expect_value(t, destruction.admission_begin_frame(&queue, max(u64)), destruction.Admission_Status.Ok);
	cost: destruction.Admission_Cost = {max(u64), max(u64), max(u64)};
	testing.expect_value(t, destruction.admission_start(&queue, a, token, cost), destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_finish(&queue, a, .Published), destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_start(&queue, b, token, {1, 1, 1}), destruction.Admission_Status.Body_Limit);
	testing.expect_value(t, destruction.admission_cancel(&queue, b), destruction.Admission_Status.Ok);
	_, status = destruction.admission_enqueue(&queue, 1, token, 1);
	testing.expect_value(t, status, destruction.Admission_Status.Out_Of_Order);
	testing.expect_value(t, destruction.admission_close(&queue), destruction.Admission_Status.Ok);
	queue.generation = max(u64);
	testing.expect_value(t, destruction.admission_bind(&queue, slots[:], limits), destruction.Admission_Status.Overflow);
	queue.generation = 0;
	testing.expect_value(t, destruction.admission_bind(&queue, slots[:], limits), destruction.Admission_Status.Ok);
	a, status = destruction.admission_enqueue(&queue, 1, token, 1);
	testing.expect_value(t, status, destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_begin_frame(&queue, 1), destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_start(&queue, a, token, {1, 1, 1}), destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_finish(&queue, a, .Faulted), destruction.Admission_Status.Faulted);
	testing.expect_value(t, destruction.admission_start(&queue, a, token, {1, 1, 1}), destruction.Admission_Status.Faulted);
	testing.expect_value(t, destruction.admission_begin_frame(&queue, 2), destruction.Admission_Status.In_Use);
	testing.expect_value(t, destruction.admission_cancel(&queue, a), destruction.Admission_Status.In_Use);
	testing.expect_value(t, queue.staged_bytes, u64(1));
}

@(test)
admission_high_slots_ring_reuse_and_independent_owners :: proc (t: ^testing.T)
{
	count: int = 65540;
	slots: []destruction.Admission_Slot = make([]destruction.Admission_Slot, count);
	tickets: []destruction.Admission_Ticket = make([]destruction.Admission_Ticket, count);
	defer delete(slots);
	defer delete(tickets);
	queue: destruction.Fragment_Admission;
	testing.expect_value(t, destruction.admission_bind(&queue, slots, {u32(count), u64(count), 2, 8, 3}), destruction.Admission_Status.Ok);
	token: destruction.Fracture_Token = {7, 1, 1};
	for index: int = 0; index < count; index += 1
	{
		status: destruction.Admission_Status;
		tickets[index], status = destruction.admission_enqueue(&queue, u64(index + 1), token, 1);
		testing.expect_value(t, status, destruction.Admission_Status.Ok);
	}
	testing.expect_value(t, tickets[count - 1].slot, count - 1);
	last: destruction.Admission_Slot = slots[count - 1];
	testing.expect_value(t, destruction.admission_begin_frame(&queue, 1), destruction.Admission_Status.Ok);
	testing.expect_value(t, slots[count - 1], last);
	for index: int = 0; index < count; index += 1
	{
		testing.expect_value(t, destruction.admission_cancel(&queue, tickets[index]), destruction.Admission_Status.Ok);
	}
	ticket: destruction.Admission_Ticket;
	status: destruction.Admission_Status;
	ticket, status = destruction.admission_enqueue(&queue, u64(count + 1), token, 1);
	testing.expect_value(t, status, destruction.Admission_Status.Ok);
	testing.expect_value(t, ticket.slot, 0);
	testing.expect_value(t, destruction.admission_cancel(&queue, tickets[0]), destruction.Admission_Status.Stale);
	other: destruction.Fragment_Admission;
	other_slots: [1]destruction.Admission_Slot;
	testing.expect_value(t, destruction.admission_bind(&other, other_slots[:], {1, 1, 2, 8, 3}), destruction.Admission_Status.Ok);
	_, status = destruction.admission_enqueue(&other, ticket.sequence, token, 1);
	testing.expect_value(t, status, destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_cancel(&other, ticket), destruction.Admission_Status.Stale);
	testing.expect_value(t, destruction.admission_cancel(&queue, ticket), destruction.Admission_Status.Ok);
}

@(test)
admission_two_real_splits_resume_next_frame_without_damage_replay :: proc (t: ^testing.T)
{
	states: [2]Staging_Test_Fixture;
	publications: [2]Commit_Test_Publication;
	defer
	{
		for index: int = 0; index < len(states); index += 1
		{
			commit_test_release(t, &states[index], &publications[index]);
			staging_test_destroy(&states[index]);
		}
	}
	for index: int = 0; index < 2; index += 1
	{
		if !testing.expect_value(t, staging_test_init(t, &states[index]), physics.Status.Ok)
		{
			return;
		}
		commit_test_bind(t, &states[index], &publications[index]);
		testing.expect_value(t, staging_test_prepare(&states[index]), destruction.Staging_Status.Ok);
	}
	slots: [2]destruction.Admission_Slot;
	queue: destruction.Fragment_Admission;
	testing.expect_value(t, destruction.admission_bind(&queue, slots[:], {2, 512, 3, 156, 7}), destruction.Admission_Status.Ok);
	tickets: [2]destruction.Admission_Ticket;
	tokens: [2]destruction.Fracture_Token = {{1, 1, 1}, {2, 1, 1}};
	for index: int = 0; index < 2; index += 1
	{
		status: destruction.Admission_Status;
		tickets[index], status = destruction.admission_enqueue(&queue, u64(index + 1), tokens[index], 256);
		testing.expect_value(t, status, destruction.Admission_Status.Ok);
	}
	testing.expect_value(t, destruction.admission_begin_frame(&queue, 1), destruction.Admission_Status.Ok);
	for index: int = 0; index < 2; index += 1
	{
		state: ^Staging_Test_Fixture = &states[index];
		publication: ^Commit_Test_Publication = &publications[index];
		result: destruction.Admission_Commit_Result = destruction.admission_commit_split(&queue, tickets[index], tokens[index],
			&state.world, &publication.mapping, state.split.instances[:], state.plan, state.split.workspace,
			&state.stage, &publication.transaction, &publication.output);
		if index == 1
		{
			testing.expect_value(t, result.status, destruction.Admission_Status.Body_Limit);
			staging_test_parent_intact(t, state);
			testing.expect_value(t, publication.output.event_count, 0);
			// a pending parent can advance normal physics. registered staging
			// cannot cross that mutation: discard only the stage, retain the
			// partition and reservation, then capture/replan from its new state
			testing.expect_value(t, destruction.shape_stage_discard(&state.world, &state.stage), destruction.Staging_Status.Ok);
			old_parent: physics.Body_State = state.plan.parent;
			old_pieces: i32 = state.plan.piece_count;
			testing.expect_value(t, physics.world_step(&state.world, 1.0 / 60), physics.Status.Ok);
			current_parent: physics.Body_State;
			capture_status: destruction.Staging_Status;
			state.target, current_parent, capture_status = destruction.staging_target_capture(&state.world, state.parent);
			testing.expect_value(t, capture_status, destruction.Staging_Status.Ok);
			testing.expect(t, current_parent.pose.position != old_parent.pose.position);
			split_status: destruction.Split_Status;
			state.plan, split_status = destruction.split_plan_prepare(state.split.instances[:], state.split.id,
				state.split.mass_data, current_parent, state.split.graph.changes[:int(old_pieces)], state.split.workspace);
			testing.expect_value(t, split_status, destruction.Split_Status.Ok);
			testing.expect_value(t, state.plan.piece_count, old_pieces);
			testing.expect_value(t, staging_test_prepare(state), destruction.Staging_Status.Ok);
			testing.expect_value(t, destruction.admission_begin_frame(&queue, 2), destruction.Admission_Status.Ok);
			result = destruction.admission_commit_split(&queue, tickets[index], tokens[index],
				&state.world, &publication.mapping, state.split.instances[:], state.plan, state.split.workspace,
				&state.stage, &publication.transaction, &publication.output);
		}
		testing.expect_value(t, result.status, destruction.Admission_Status.Ok);
		testing.expect_value(t, publication.output.event_count, 1);
		testing.expect_value(t, publication.output.fragment_count, 3);
	}
	testing.expect_value(t, queue.count, 0);
}

@(test)
admission_failed_native_attempt_retains_reservation_and_charges_work :: proc (t: ^testing.T)
{
	request_limit: int;
	prefix_failures: int;
	for failure: int = 0; failure <= request_limit; failure += 1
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
		// exercise native per-body list allocation after an added body as well
		// as pre-add reservations. this is a fault-injection setup, not a default
		simulation: ^physics.Simulation;
		simulation, _ = physics.world_borrow_simulation(&state.world);
		simulation.bodies.minimum_constraint_capacity_per_body = 4097;
		staging_test_refresh(t, &state);
		publication: Commit_Test_Publication;
		defer
		{
			probe.fail_at = 0;
			commit_test_release(t, &state, &publication);
		}
		commit_test_bind(t, &state, &publication);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		queue: destruction.Fragment_Admission;
		slots: [1]destruction.Admission_Slot;
		testing.expect_value(t, destruction.admission_bind(&queue, slots[:], {1, 256, 3, 156, 7}), destruction.Admission_Status.Ok);
		token: destruction.Fracture_Token = {42, 1, 1};
		ticket: destruction.Admission_Ticket;
		status: destruction.Admission_Status;
		ticket, status = destruction.admission_enqueue(&queue, 1, token, 256);
		testing.expect_value(t, status, destruction.Admission_Status.Ok);
		testing.expect_value(t, destruction.admission_begin_frame(&queue, 1), destruction.Admission_Status.Ok);
		probe.requests = 0;
		probe.fail_at = failure;
		result: destruction.Admission_Commit_Result = destruction.admission_commit_split(&queue, ticket, token,
			&state.world, &publication.mapping, state.split.instances[:], state.plan, state.split.workspace,
			&state.stage, &publication.transaction, &publication.output);
		observed: int = probe.requests;
		probe.fail_at = 0;
		if failure == 0
		{
			request_limit = observed;
			testing.expect_value(t, result.status, destruction.Admission_Status.Ok);
		}
		else
		{
			testing.expect_value(t, result.status, destruction.Admission_Status.Commit_Failed);
			if result.commit.added > 0
			{
				prefix_failures += 1;
			}
			testing.expect_value(t, queue.count, 1);
			testing.expect_value(t, queue.staged_bytes, u64(256));
			testing.expect_value(t, queue.used, destruction.Admission_Cost{3, 156, 7});
			staging_test_parent_intact(t, &state);
			testing.expect_value(t, publication.output.event_count, 0);
			if state.stage.state == .Empty
			{
				staging_test_refresh(t, &state);
				testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
			}
			testing.expect_value(t, destruction.admission_begin_frame(&queue, 2), destruction.Admission_Status.Ok);
			result = destruction.admission_commit_split(&queue, ticket, token,
				&state.world, &publication.mapping, state.split.instances[:], state.plan, state.split.workspace,
				&state.stage, &publication.transaction, &publication.output);
			testing.expect_value(t, result.status, destruction.Admission_Status.Ok);
		}
		testing.expect_value(t, publication.output.event_count, 1);
	}
	testing.expect(t, prefix_failures >= 2);
}

@(test)
admission_runtime_cut_uses_existing_job_and_activation_owner :: proc (t: ^testing.T)
{
	f: Runtime_Cut_Test_Fixture;
	defer runtime_cut_test_destroy(t, &f);
	if !testing.expect_value(t, runtime_cut_test_init(t, &f), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
	slots: [1]destruction.Admission_Slot;
	queue: destruction.Fragment_Admission;
	testing.expect_value(t, destruction.admission_bind(&queue, slots[:], {1, 1 << 30, 1, 10000, 10000}), destruction.Admission_Status.Ok);
	ticket: destruction.Admission_Ticket;
	status: destruction.Admission_Status;
	token: destruction.Fracture_Token = f.publications[0].token;
	ticket, status = destruction.admission_enqueue(&queue, 1, token, 1 << 20);
	testing.expect_value(t, status, destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_begin_frame(&queue, 1), destruction.Admission_Status.Ok);
	cost: destruction.Admission_Cost;
	cost, status = destruction.admission_split_cost(&f.cut.asset, f.cut.plan,
		{children=f.cut.plan_children[:], members=f.cut.members[:], pieces=f.cut.pieces[:]});
	testing.expect_value(t, status, destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_start(&queue, ticket, token, cost), destruction.Admission_Status.Body_Limit);
	testing.expect_value(t, f.jobs[0].state, destruction.Fracture_Job_State.Published);
	parent: physics.Body_State;
	parent, _ = physics.body_get(&f.world, f.parent);
	testing.expect_value(t, parent, f.original);
	testing.expect_value(t, destruction.admission_set_limits(&queue, {1, 1 << 30, 2, 10000, 10000}), destruction.Admission_Status.Ok);
	testing.expect_value(t, destruction.admission_start(&queue, ticket, token, cost), destruction.Admission_Status.Ok);
	testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok);
	runtime_cut_test_motion(t, &f, f.original);
	// native imports and map own the pieces now. release job storage before
	// releasing its resident admission byte reservation, not on mere completion
	testing.expect_value(t, destruction.fracture_job_release(&f.jobs[0]), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, destruction.admission_finish(&queue, ticket, .Published), destruction.Admission_Status.Ok);
}

Admission_Test_Reader :: struct
{
	asset: ^destruction.Asset,
	plan: destruction.Split_Plan,
	workspace: destruction.Split_Plan_Workspace,
	failures, operations: int,
}

admission_test_reader :: proc (data: rawptr)
{
	job: ^Admission_Test_Reader = (^Admission_Test_Reader)(data);
	slots: [2]destruction.Admission_Slot;
	queue: destruction.Fragment_Admission;
	if destruction.admission_bind(&queue, slots[:], {2, 1024, 3, 156, 7}) != .Ok
	{
		job.failures += 1;
		return;
	}
	for iteration: int = 0; iteration < 1024; iteration += 1
	{
		cost: destruction.Admission_Cost;
		status: destruction.Admission_Status;
		cost, status = destruction.admission_split_cost(job.asset, job.plan, job.workspace);
		if status != .Ok || cost != (destruction.Admission_Cost{3, 156, 7})
		{
			job.failures += 1;
		}
		token: destruction.Fracture_Token = {7, 1, u64(iteration + 1)};
		ticket: destruction.Admission_Ticket;
		ticket, status = destruction.admission_enqueue(&queue, u64(iteration + 1), token, 1024);
		if status != .Ok || destruction.admission_begin_frame(&queue, u64(iteration + 1)) != .Ok ||
			destruction.admission_start(&queue, ticket, token, cost) != .Ok ||
			destruction.admission_finish(&queue, ticket, .Published) != .Ok
		{
			job.failures += 1;
		}
		job.operations += 1;
	}
}

@(test)
admission_parallel_owners_share_immutable_costs_without_allocating :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	jobs: [4]Admission_Test_Reader;
	workers: [4]^thread.Thread;
	started: int;
	for index: int = 0; index < 4; index += 1
	{
		jobs[index] = {asset=&state.split.asset, plan=state.plan, workspace=state.split.workspace};
		workers[index] = thread.create_and_start_with_data(&jobs[index], admission_test_reader);
		if !testing.expect(t, workers[index] != nil)
		{
			break;
		}
		started += 1;
	}
	for worker in workers[:started]
	{
		thread.join(worker);
		thread.destroy(worker);
	}
	for job in jobs[:started]
	{
		testing.expect_value(t, job.failures, 0);
		testing.expect_value(t, job.operations, 1024);
	}
	probe: Asset_Allocation_Probe = {backing=context.allocator, fail_at=1};
	saved_allocator: mem.Allocator = context.allocator;
	context.allocator = {procedure=asset_test_allocator, data=&probe};
	// same worker logic directly, with allocation requests prohibited
	job: Admission_Test_Reader = {asset=&state.split.asset, plan=state.plan, workspace=state.split.workspace};
	admission_test_reader(&job);
	context.allocator = saved_allocator;
	testing.expect_value(t, job.failures, 0);
	testing.expect_value(t, probe.requests, 0);
}
