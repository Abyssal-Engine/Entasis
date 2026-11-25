package destruction_tests

import "core:mem"
import destruction "entasis:destruction"
import "core:testing"
import physics "entasis:physics"
import cooking "entasis:cooking"

@(test)
session_revision_admission_faults_release_prefix_and_retry :: proc (t: ^testing.T)
{
	requests: int;
	for failure: int = 0; failure <= requests; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		defer mem.tracking_allocator_destroy(&tracker);
		{
			context.allocator = mem.tracking_allocator(&tracker);
			probe: Asset_Allocation_Probe = {backing=context.allocator};
			f: Revision_Lifecycle_Fixture;
			defer revision_lifecycle_destroy(t, &f);
			defer probe.fail_at = 0;
			if !testing.expect_value(t, revision_lifecycle_init(t, &f, {procedure=asset_test_allocator, data=&probe}), destruction.Session_Status.Ok)
			{
				return;
			}
			body: physics.Body_Handle;
			status: destruction.Session_Status;
			body, status = destruction.session_body(&f.session, f.root);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			probe.requests, probe.fail_at = 0, failure;
			_, status = destruction.session_submit_cut(&f.session, f.root, {normal={1, 0, 0}}, 1, jobs_test_limits());
			if failure == 0
			{
				requests = probe.requests;
			}
			else
			{
				testing.expect(t, status == .Capacity_Missing || status == .Cleanup_Blocked);
				testing.expect_value(t, f.session.queued, 0);
				testing.expect_value(t, f.session.object_count, 1);
				probe.fail_at = 0;
				_, status = destruction.session_submit_cut(&f.session, f.root, {normal={1, 0, 0}}, 1, jobs_test_limits());
			}
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			testing.expect_value(t, destruction.session_cancel(&f.session, f.root), destruction.Session_Status.Ok);
			testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok);
			_, status = destruction.session_commit(&f.session, 1);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			testing.expect_value(t, destruction.session_changes(&f.session)[0].cut_status, destruction.Runtime_Cut_Status.Cancelled);
			testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
			testing.expect_value(t, f.session.object_count, 1);
			testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, 0);
			after: physics.Body_Handle;
			after, status = destruction.session_body(&f.session, f.root);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			testing.expect_value(t, after, body);
		}
		testing.expect_value(t, tracker.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracker.bad_free_array), 0);
	}
	testing.expect(t, requests > 1);
}

@(test)
session_revision_job_limit_rejects_partial_batch_then_cancels_retry :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	{
		context.allocator = mem.tracking_allocator(&tracker);
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, 1), destruction.Session_Status.Ok)
		{
			return;
		}
		status: destruction.Session_Status;
		// the first member fits, but the second exceeds the same worker's admitted
		// job capacity. no partial batch may reach its intrusive execution list
		_, status = destruction.session_submit_cut(&f.session, f.root, {normal={1, 0, 0}}, 1, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Capacity_Missing);
		testing.expect_value(t, f.session.queued, 0);
		testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, 0);
		testing.expect_value(t, f.session.workers.memory[0].fracture.reserved_bytes, u64(0));
		for cycle: int = 0; cycle < 16; cycle += 1
		{
			// this plane intersects only one member, so the same admitted limit
			// accepts it after the failed two-member batch has fully released
			_, status = destruction.session_submit_cut(&f.session, f.root, {normal={0, 0, 1}, offset=1}, u64(cycle + 2), jobs_test_limits());
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			testing.expect_value(t, destruction.session_cancel(&f.session, f.root), destruction.Session_Status.Ok);
			if cycle % 2 == 0
			{
				testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok);
			}
			_, status = destruction.session_commit(&f.session, 1);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			testing.expect_value(t, destruction.session_changes(&f.session)[0].cut_status, destruction.Runtime_Cut_Status.Cancelled);
			testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
			testing.expect_value(t, f.session.object_count, 1);
		}
	}
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}

@(test)
session_revision_retirement_recovers_worker_budget :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	{
		context.allocator = mem.tracking_allocator(&tracker);
		for depth: int = 1; depth <= 2; depth += 1
		{
			f: Revision_Lifecycle_Fixture;
			defer revision_lifecycle_destroy(t, &f);
			if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, 2 * depth), destruction.Session_Status.Ok)
			{
				return;
			}
			for cycle: int = 0; cycle < 2; cycle += 1
			{
				selected: destruction.Fracture_Token = f.root;
				live: [3]destruction.Fracture_Token;
				status: destruction.Session_Status;
				for cut: int = 0; cut < depth; cut += 1
				{
					normal: physics.Vector3 = {1, 0, 0} if cut == 0 else {0, 1, 0};
					_, status = destruction.session_submit_cut(&f.session, selected, {normal=normal}, u64(cycle * 2 + cut + 1), jobs_test_limits());
					if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
						!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
					{
						return;
					}
					_, status = destruction.session_commit(&f.session, 1);
					if !testing.expect_value(t, status, destruction.Session_Status.Ok)
					{
						return;
					}
					children: []destruction.Fracture_Token = destruction.session_changes(&f.session)[0].children;
					if !testing.expect_value(t, len(children), 2)
					{
						return;
					}
					selected, live[cut], live[depth] = children[0], children[1], children[0];
					testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
				}
				for token, index in live[:depth + 1]
				{
					geometry: destruction.Session_Geometry;
					geometry, status = destruction.session_geometry(&f.session, token);
					testing.expect_value(t, status, destruction.Session_Status.Ok);
					for member in geometry.members
					{
						hull: ^cooking.Cooked_Hull = geometry.asset.shape_slots[int(geometry.asset.chunks[int(member)].shape_slot)];
						testing.expect_value(t, cooking.cooked_hull_validate(hull), physics.Status.Ok);
					}
					if index == depth
					{
						body: physics.Body_Handle;
						body, status = destruction.session_body(&f.session, token);
						testing.expect_value(t, status, destruction.Session_Status.Ok);
						state: physics.Body_State;
						physics_status: physics.Status;
						state, physics_status = physics.body_get(&f.world, body);
						testing.expect_value(t, physics_status, physics.Status.Ok);
						blocker: physics.Body_Handle;
						blocker, physics_status = physics.body_add(&f.world, state);
						testing.expect_value(t, physics_status, physics.Status.Ok);
						testing.expect_value(t, destruction.session_unregister(&f.session, token), destruction.Session_Status.Cleanup_Blocked);
						testing.expect(t, f.session.workers.memory[0].fracture.job_count > 0);
						testing.expect_value(t, physics.body_remove(&f.world, blocker), physics.Status.Ok);
					}
					testing.expect_value(t, destruction.session_unregister(&f.session, token), destruction.Session_Status.Ok);
					_, status = destruction.session_body(&f.session, token);
					testing.expect_value(t, status, destruction.Session_Status.Stale);
					if index < depth
					{
						testing.expect(t, f.session.workers.memory[0].fracture.job_count > 0);
					}
				}
				testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, 0);
				testing.expect_value(t, f.session.workers.memory[0].fracture.reserved_bytes, u64(0));
				if cycle == 0
				{
					f.root, status = destruction.session_create_compound(&f.session, {asset=&f.asset, interfaces=f.interfaces[:],
						pose=physics.pose({}), material=physics.material_default()});
					testing.expect_value(t, status, destruction.Session_Status.Ok);
				}
			}
		}
	}
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}

@(test)
session_revision_routing_failure_reserves_successor_until_acknowledgement :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	defer
	{
		testing.expect_value(t, tracker.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracker.allocation_map), 0);
		testing.expect_value(t, len(tracker.bad_free_array), 0);
	}
	{
		context.allocator = mem.tracking_allocator(&tracker);
		probe: Asset_Allocation_Probe = {backing=context.allocator};
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		defer probe.fail_at = 0;
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, 6), destruction.Session_Status.Ok)
		{
			return;
		}
		status: destruction.Session_Status;
		body: physics.Body_Handle;
		body, status = destruction.session_body(&f.session, f.root);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		// only routing can fail, while cooking and native replacement retain
		// their ordinary allocators and all existing identity routes are restored
		testing.expect_value(t, physics.body_property_destroy(&f.session.body_ids), physics.Status.Ok);
		testing.expect_value(t, physics.body_property_init(&f.session.body_ids, 0,
			{procedure=asset_test_allocator, data=&probe}), physics.Status.Ok);
		testing.expect_value(t, physics.body_property_set(&f.session.body_ids, body, f.root), physics.Status.Ok);
		_, status = destruction.session_submit_cut(&f.session, f.root, {normal={1, 0, 0}}, 1, jobs_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_commit(&f.session, 1);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		changes: []destruction.Session_Change = destruction.session_changes(&f.session);
		if !testing.expect_value(t, len(changes), 1) || !testing.expect_value(t, len(changes[0].children), 2)
		{
			return;
		}
		siblings: [2]destruction.Fracture_Token = {changes[0].children[0], changes[0].children[1]};
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		body, status = destruction.session_body(&f.session, siblings[1]);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		original: physics.Body_State;
		physics_status: physics.Status;
		original, physics_status = physics.body_get(&f.world, body);
		testing.expect_value(t, physics_status, physics.Status.Ok);
		peer_shape: physics.Shape_Handle;
		peer_shape, physics_status = physics.shape_add(&f.world, physics.box(2, 2, 2));
		testing.expect_value(t, physics_status, physics.Status.Ok);
		defer testing.expect_value(t, physics.shape_remove(&f.world, peer_shape), physics.Status.Ok);
		peers: []physics.Body_Handle = make([]physics.Body_Handle, physics.body_property_capacity(&f.session.body_ids));
		defer delete(peers);
		for &peer in peers
		{
			peer = physics.body_handle_invalid();
		}
		defer for peer in peers
		{
			if peer != physics.body_handle_invalid()
			{
				testing.expect_value(t, physics.body_remove(&f.world, peer), physics.Status.Ok);
			}
		}
		// external World growth puts replacement handles beyond routing capacity
		for &peer in peers
		{
			state: physics.Body_State = original;
			state.collidable.shape = peer_shape;
			peer, physics_status = physics.body_add(&f.world, state);
			testing.expect_value(t, physics_status, physics.Status.Ok);
		}
		_, status = destruction.session_submit_cut(&f.session, siblings[0], {normal={0, 1, 0}}, 2, jobs_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		probe.fail_at = probe.requests + 1;
		count: int;
		count, status = destruction.session_commit(&f.session, 1);
		if !testing.expect_value(t, status, destruction.Session_Status.Cleanup_Blocked)
		{
			return;
		}
		testing.expect_value(t, count, 0);
		testing.expect_value(t, len(destruction.session_changes(&f.session)), 0);
		testing.expect(t, probe.requests >= probe.fail_at);
		probe.fail_at = 0;
		// restored capacity alone must not release the migrated sibling before
		// the original request finishes publication and its consumer acknowledges
		_, status = destruction.session_submit_cut(&f.session, siblings[1], {normal={0, 1, 0}}, 3, jobs_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Busy) ||
			!testing.expect_value(t, destruction.session_unregister(&f.session, siblings[1]), destruction.Session_Status.Busy)
		{
			return;
		}
		unchanged: physics.Body_State;
		unchanged, physics_status = physics.body_get(&f.world, body);
		testing.expect_value(t, physics_status, physics.Status.Ok);
		testing.expect_value(t, unchanged, original);
		count, status = destruction.session_commit(&f.session, 1);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1)
		{
			return;
		}
		changes = destruction.session_changes(&f.session);
		if !testing.expect_value(t, len(changes), 1) || !testing.expect_value(t, len(changes[0].children), 2)
		{
			return;
		}
		testing.expect_value(t, changes[0].parent, siblings[0]);
		testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok);
		live: [4]destruction.Fracture_Token;
		live[0], live[1] = changes[0].children[0], changes[0].children[1];
		_, status = destruction.session_submit_cut(&f.session, siblings[1], {normal={0, 1, 0}}, 3, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		testing.expect_value(t, destruction.session_unregister(&f.session, siblings[1]), destruction.Session_Status.Busy);
		if !testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_submit_cut(&f.session, siblings[1], {normal={0, 1, 0}}, 3, jobs_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		count, status = destruction.session_commit(&f.session, 1);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1)
		{
			return;
		}
		changes = destruction.session_changes(&f.session);
		if !testing.expect_value(t, len(changes), 1) || !testing.expect_value(t, len(changes[0].children), 2)
		{
			return;
		}
		testing.expect_value(t, changes[0].parent, siblings[1]);
		testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok);
		live[2], live[3] = changes[0].children[0], changes[0].children[1];
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		mass: f32;
		for token in live
		{
			body, status = destruction.session_body(&f.session, token);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			_, physics_status = physics.body_get(&f.world, body);
			testing.expect_value(t, physics_status, physics.Status.Ok);
			geometry: destruction.Session_Geometry;
			geometry, status = destruction.session_geometry(&f.session, token);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			mass += geometry.mass;
			for member in geometry.members
			{
				hull: ^cooking.Cooked_Hull = geometry.asset.shape_slots[int(geometry.asset.chunks[int(member)].shape_slot)];
				testing.expect_value(t, cooking.cooked_hull_validate(hull), physics.Status.Ok);
			}
			testing.expect_value(t, destruction.session_unregister(&f.session, token), destruction.Session_Status.Ok);
		}
		testing.expect_value(t, mass, f32(2));
		testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, 0);
		testing.expect_value(t, f.session.workers.memory[0].fracture.reserved_bytes, u64(0));
	}
}

@(test)
session_revision_recut_preserves_retiring_sibling_cleanup :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	{
		context.allocator = mem.tracking_allocator(&tracker);
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, 6), destruction.Session_Status.Ok)
		{
			return;
		}
		blocker: physics.Body_Handle = physics.body_handle_invalid();
		defer if blocker != physics.body_handle_invalid()
		{
			testing.expect_value(t, physics.body_remove(&f.world, blocker), physics.Status.Ok);
		}
		selected: destruction.Fracture_Token = f.root;
		retiring: destruction.Fracture_Token;
		live: [3]destruction.Fracture_Token;
		status: destruction.Session_Status;
		physics_status: physics.Status;
		for cut: int = 0; cut < 3; cut += 1
		{
			normal: physics.Vector3 = {0, 1, 0} if cut == 1 else {1, 0, 0};
			_, status = destruction.session_submit_cut(&f.session, selected, {normal=normal}, u64(cut + 1), jobs_test_limits());
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
			{
				return;
			}
			_, status = destruction.session_commit(&f.session, 1);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			children: []destruction.Fracture_Token = destruction.session_changes(&f.session)[0].children;
			if !testing.expect_value(t, len(children), 2)
			{
				return;
			}
			selected = children[0];
			if cut == 0
			{
				retiring = children[1];
			}
			else
			{
				live[cut - 1], live[2] = children[1], selected;
			}
			if !testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
			{
				return;
			}
			if cut == 0
			{
				body: physics.Body_Handle;
				body, status = destruction.session_body(&f.session, retiring);
				testing.expect_value(t, status, destruction.Session_Status.Ok);
				state: physics.Body_State;
				state, physics_status = physics.body_get(&f.world, body);
				testing.expect_value(t, physics_status, physics.Status.Ok);
				blocker, physics_status = physics.body_add(&f.world, state);
				testing.expect_value(t, physics_status, physics.Status.Ok);
				if !testing.expect_value(t, destruction.session_unregister(&f.session, retiring), destruction.Session_Status.Cleanup_Blocked)
				{
					return;
				}
			}
			else if cut == 1
			{
				// the sibling's shape obligation moved with the recut map, even
				// though its body was already removed before this revision
				if !testing.expect_value(t, destruction.session_unregister(&f.session, retiring), destruction.Session_Status.Cleanup_Blocked)
				{
					return;
				}
				testing.expect_value(t, physics.body_remove(&f.world, blocker), physics.Status.Ok);
				blocker = physics.body_handle_invalid();
				testing.expect_value(t, destruction.session_unregister(&f.session, retiring), destruction.Session_Status.Ok);
				_, status = destruction.session_body(&f.session, retiring);
				testing.expect_value(t, status, destruction.Session_Status.Stale);
			}
			geometry: destruction.Session_Geometry;
			geometry, status = destruction.session_geometry(&f.session, selected);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			// the next cut reads the complete inherited prefix, including slots
			// no longer selected by a surviving component's active members
			for hull in geometry.asset.shape_slots
			{
				testing.expect_value(t, cooking.cooked_hull_validate(hull), physics.Status.Ok);
			}
		}
		for token in live
		{
			testing.expect_value(t, destruction.session_unregister(&f.session, token), destruction.Session_Status.Ok);
		}
		testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, 0);
		testing.expect_value(t, f.session.workers.memory[0].fracture.reserved_bytes, u64(0));
		f.root, status = destruction.session_create_compound(&f.session, {asset=&f.asset, interfaces=f.interfaces[:],
			pose=physics.pose({}), material=physics.material_default()});
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		_, status = destruction.session_submit_cut(&f.session, f.root, {normal={1, 0, 0}}, 4, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_cancel(&f.session, f.root), destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok);
		_, status = destruction.session_commit(&f.session, 1);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
	}
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}

@(test)
session_revision_recut_shared_shape_blocks_ack_and_destroy_without_losing_owners :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	{
		context.allocator = mem.tracking_allocator(&tracker);
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator), destruction.Session_Status.Ok)
		{
			return;
		}
		selected: destruction.Fracture_Token = f.root;
		live: [3]destruction.Fracture_Token;
		status: destruction.Session_Status;
		physics_status: physics.Status;
		for cut: int = 0; cut < 2; cut += 1
		{
			body: physics.Body_Handle;
			body, status = destruction.session_body(&f.session, selected);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			original: physics.Body_State;
			original, physics_status = physics.body_get(&f.world, body);
			testing.expect_value(t, physics_status, physics.Status.Ok);
			// an independent native body legitimately shares the old compound
			// registration. acknowledgement must retain that deletion obligation
			blocker: physics.Body_Handle;
			blocker, physics_status = physics.body_add(&f.world, original);
			testing.expect_value(t, physics_status, physics.Status.Ok);
			normal: physics.Vector3 = {1, 0, 0} if cut == 0 else {0, 1, 0};
			_, status = destruction.session_submit_cut(&f.session, selected, {normal=normal}, u64(cut + 1), jobs_test_limits());
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
			{
				return;
			}
			_, status = destruction.session_commit(&f.session, 1);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			changes: []destruction.Session_Change = destruction.session_changes(&f.session);
			if !testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok) ||
				!testing.expect_value(t, len(changes[0].children), 2)
			{
				return;
			}
			selected = changes[0].children[0];
			live[cut] = changes[0].children[1];
			live[2] = selected;
			testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Cleanup_Blocked);
			testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Busy);
			testing.expect_value(t, len(destruction.session_changes(&f.session)), 1);
			unchanged: physics.Body_State;
			unchanged, physics_status = physics.body_get(&f.world, blocker);
			testing.expect_value(t, physics_status, physics.Status.Ok);
			testing.expect_value(t, unchanged, original);
			testing.expect_value(t, physics.body_remove(&f.world, blocker), physics.Status.Ok);
			testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		}
		mass: f32;
		for token in live
		{
			geometry: destruction.Session_Geometry;
			geometry, status = destruction.session_geometry(&f.session, token);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			mass += geometry.mass;
			for member in geometry.members
			{
				hull: ^cooking.Cooked_Hull = geometry.asset.shape_slots[int(geometry.asset.chunks[int(member)].shape_slot)];
				testing.expect_value(t, cooking.cooked_hull_validate(hull), physics.Status.Ok);
			}
		}
		testing.expect_value(t, mass, f32(2));
		body: physics.Body_Handle;
		body, status = destruction.session_body(&f.session, selected);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		state: physics.Body_State;
		state, physics_status = physics.body_get(&f.world, body);
		testing.expect_value(t, physics_status, physics.Status.Ok);
		blocker: physics.Body_Handle;
		blocker, physics_status = physics.body_add(&f.world, state);
		testing.expect_value(t, physics_status, physics.Status.Ok);
		testing.expect_value(t, destruction.session_destroy(&f.session), destruction.Session_Status.Cleanup_Blocked);
		_, physics_status = physics.body_get(&f.world, blocker);
		testing.expect_value(t, physics_status, physics.Status.Ok);
		testing.expect_value(t, physics.body_remove(&f.world, blocker), physics.Status.Ok);
		testing.expect_value(t, destruction.session_destroy(&f.session), destruction.Session_Status.Ok);
	}
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}
