#+vet !unused-imports

package destruction_tests

import "core:mem"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

session_retirement_add_root :: proc (
	t: ^testing.T, session: ^destruction.Session, fixture: ^Runtime_Cut_Test_Fixture, hull: ^cooking.Cooked_Hull,
) -> destruction.Fracture_Token
{
	points: [8]physics.Vector3;
	for index: int = 0; index < 8; index += 1
	{
		points[index] = {f32(2 * (index & 1) - 1), f32(2 * ((index >> 1) & 1) - 1), f32(2 * ((index >> 2) & 1) - 1)};
	}
	status: physics.Status;
	hull^, status = cooking.cook_hull(&fixture.source.ctx, points[:]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return {};
	}
	shape: physics.Shape_Handle;
	shape, status = physics.shape_import_convex_hull(&fixture.world, &hull.hull);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		_ = cooking.cooked_hull_destroy(hull);
		return {};
	}
	state: physics.Body_State = fixture.original;
	state.collidable.shape = shape;
	body: physics.Body_Handle;
	body, status = physics.body_add(&fixture.world, state);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		_ = physics.shape_remove(&fixture.world, shape);
		_ = cooking.cooked_hull_destroy(hull);
		return {};
	}
	token: destruction.Fracture_Token;
	registered: destruction.Session_Status;
	token, registered = destruction.session_register(session, {geometry=hull, body=body,
		ownership=.Transferred, material=physics.material_default()});
	if !testing.expect_value(t, registered, destruction.Session_Status.Ok)
	{
		_ = physics.body_remove(&fixture.world, body);
		_ = physics.shape_remove(&fixture.world, shape);
		_ = cooking.cooked_hull_destroy(hull);
	}
	return token;
}

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_routing_failure_preserves_both_children_for_retry_and_destroy :: proc (t: ^testing.T)
	{
		for recovery: int = 0; recovery < 2; recovery += 1
		{
			tracker: mem.Tracking_Allocator;
			mem.tracking_allocator_init(&tracker, context.allocator);
			defer mem.tracking_allocator_destroy(&tracker);
			{
				context.allocator = mem.tracking_allocator(&tracker);
				fixture: Runtime_Cut_Test_Fixture;
				if !testing.expect_value(t, runtime_cut_test_init(t, &fixture), physics.Status.Ok)
				{
					return;
				}
				defer runtime_cut_test_destroy(t, &fixture);
				probe: Asset_Allocation_Probe = {backing=context.allocator};
				session: destruction.Session;
				testing.expect_value(t, destruction.session_init(&session, {world=&fixture.world, allocator=context.allocator,
					worker_count=1, jobs_per_worker=8, bytes_per_worker=1 << 30}), destruction.Session_Status.Ok);
				defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
				// isolate routing allocation from cooking, staging and native insertion
				testing.expect_value(t, physics.body_property_destroy(&session.body_ids), physics.Status.Ok);
				testing.expect_value(t, physics.body_property_init(&session.body_ids, 0,
					{procedure=asset_test_allocator, data=&probe}), physics.Status.Ok);
				root: destruction.Fracture_Token = session_test_register(t, &session, &fixture);
				if root.object == 0
				{
					return;
				}
				peer_shape: physics.Shape_Handle;
				shape_status: physics.Status;
				peer_shape, shape_status = physics.shape_add(&fixture.world, physics.box(2, 2, 2));
				testing.expect_value(t, shape_status, physics.Status.Ok);
				defer testing.expect_value(t, physics.shape_remove(&fixture.world, peer_shape), physics.Status.Ok);
				peers: []physics.Body_Handle = make([]physics.Body_Handle, physics.body_property_capacity(&session.body_ids));
				defer delete(peers);
				for &peer in peers
				{
					peer = physics.body_handle_invalid();
				}
				defer for peer in peers
				{
					if peer != physics.body_handle_invalid()
					{
						testing.expect_value(t, physics.body_remove(&fixture.world, peer), physics.Status.Ok);
					}
				}
				for &peer in peers
				{
					state: physics.Body_State = fixture.original;
					state.collidable.shape = peer_shape;
					peer, shape_status = physics.body_add(&fixture.world, state);
					testing.expect_value(t, shape_status, physics.Status.Ok);
				}
				status: destruction.Session_Status;
				_, status = destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 1, jobs_test_limits());
				testing.expect_value(t, status, destruction.Session_Status.Ok);
				testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok);
				probe.fail_at = probe.requests + 1;
				_, status = destruction.session_commit(&session, 1);
				if !testing.expect_value(t, status, destruction.Session_Status.Cleanup_Blocked)
				{
					return;
				}
				object: ^destruction.Session_Object = session_test_identity_object(&session, root);
				testing.expect_value(t, object.state, destruction.Session_Object_State.Retired);
				testing.expect_value(t, object.mapping.state, destruction.Body_Map_State.Ready);
				children: [2]physics.Body_Handle = {object.mapping.entries[0].body, object.mapping.entries[1].body};
				shapes: [2]physics.Shape_Handle = {object.mapping.entries[0].owned_shape, object.mapping.entries[1].owned_shape};
				probe.fail_at = 0;
				if recovery == 1
				{
					count: int;
					count, status = destruction.session_commit(&session, 1);
					testing.expect_value(t, count, 1);
					testing.expect_value(t, status, destruction.Session_Status.Ok);
					changes: []destruction.Session_Change = destruction.session_changes(&session);
					if !testing.expect_value(t, len(changes), 1)
					{
						return;
					}
					testing.expect_value(t, changes[0].publication.state, destruction.Fracture_Job_State.Ready);
					for token, side in changes[0].children
					{
						body: physics.Body_Handle;
						body_status: destruction.Session_Status;
						body, body_status = destruction.session_body(&session, token);
						testing.expect_value(t, body_status, destruction.Session_Status.Ok);
						testing.expect_value(t, body, children[side]);
					}
					testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
				}
				testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
				for body in children
				{
					body_status: physics.Status;
					_, body_status = physics.body_get(&fixture.world, body);
					testing.expect(t, body_status != .Ok);
				}
				for shape in shapes
				{
					removed_status: physics.Status;
					_, removed_status = physics.shape_borrow_typed(&fixture.world, shape, simulation.Convex_Hull);
					testing.expect(t, removed_status != .Ok);
				}
			}
			testing.expect_value(t, tracker.current_memory_allocated, i64(0));
			testing.expect_value(t, len(tracker.allocation_map), 0);
			testing.expect_value(t, len(tracker.bad_free_array), 0);
		}
	}

	@(test)
	session_sibling_retirement_preserves_face_ancestry :: proc (t: ^testing.T)
	{
		for retired_side: int = 0; retired_side < 2; retired_side += 1
		{
			tracker: mem.Tracking_Allocator;
			mem.tracking_allocator_init(&tracker, context.allocator);
			defer mem.tracking_allocator_destroy(&tracker);
			{
				context.allocator = mem.tracking_allocator(&tracker);
				fixture: Runtime_Cut_Test_Fixture;
				session: destruction.Session;
				root: destruction.Fracture_Token = session_test_init(t, &session, &fixture);
				defer runtime_cut_test_destroy(t, &fixture);
				defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
				if root.object == 0
				{
					return;
				}
				root_geometry: destruction.Session_Geometry;
				root_geometry, _ = destruction.session_geometry(&session, root);
				status: destruction.Session_Status;
				_, status = destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 1, jobs_test_limits());
				testing.expect_value(t, status, destruction.Session_Status.Ok);
				testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok);
				_, status = destruction.session_commit(&session, 1);
				if !testing.expect_value(t, status, destruction.Session_Status.Ok)
				{
					return;
				}
				changes: []destruction.Session_Change = destruction.session_changes(&session);
				session_test_expect_face_ancestry(t, &session, root_geometry.faces, &changes[0]);
				children: [2]destruction.Fracture_Token = {changes[0].children[0], changes[0].children[1]};
				testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
				survivor: destruction.Fracture_Token = children[1 - retired_side];
				before: destruction.Session_Geometry;
				before, status = destruction.session_geometry(&session, survivor);
				testing.expect_value(t, status, destruction.Session_Status.Ok);
				expected_faces: []destruction.Session_Face_Kind = make([]destruction.Session_Face_Kind, len(before.faces));
				defer delete(expected_faces);
				for face, index in before.faces
				{
					expected_faces[index] = face;
				}
				retired_slot := destruction.session_identity_slot(&session, children[retired_side]);
				testing.expect_value(t, destruction.session_unregister(&session, children[retired_side]), destruction.Session_Status.Ok);
				testing.expect_value(t, session.object_count, 2);
				testing.expect_value(t, session.object_ids.count, 2);
				testing.expect_value(t, destruction.session_identity_slot(&session, children[retired_side]), -1);
				after: destruction.Session_Geometry;
				after, status = destruction.session_geometry(&session, survivor);
				testing.expect_value(t, status, destruction.Session_Status.Ok);
				testing.expect_value(t, after.hull, before.hull);
				testing.expect_value(t, after.mass, before.mass);
				testing.expect_value(t, cooking.cooked_hull_validate(after.hull), physics.Status.Ok);
				if !testing.expect_value(t, len(after.faces), len(expected_faces))
				{
					return;
				}
				for face, index in after.faces
				{
					testing.expect_value(t, face, expected_faces[index]);
				}
				_, status = destruction.session_submit_cut(&session, survivor, {normal={0, 1, 0}}, 2, jobs_test_limits());
				testing.expect_value(t, status, destruction.Session_Status.Ok);
				testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok);
				_, status = destruction.session_commit(&session, 1);
				if !testing.expect_value(t, status, destruction.Session_Status.Ok)
				{
					return;
				}
				changes = destruction.session_changes(&session);
				session_test_expect_face_ancestry(t, &session, expected_faces, &changes[0]);
				descendants: [2]destruction.Fracture_Token = {changes[0].children[0], changes[0].children[1]};
				testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
				testing.expect_value(t, destruction.session_identity_slot(&session, root), -1);
				testing.expect_value(t, session.object_count, 3);
				testing.expect_value(t, session.object_ids.count, 3);
				testing.expect(t, destruction.session_identity_slot(&session, descendants[0]) == retired_slot ||
					destruction.session_identity_slot(&session, descendants[1]) == retired_slot);
				testing.expect(t, session.workers.memory[0].fracture.reserved_bytes > 0);
				for descendant in descendants
				{
					testing.expect(t, descendant.object > children[1].object);
					body: physics.Body_Handle;
					body, status = destruction.session_body(&session, descendant);
					testing.expect_value(t, status, destruction.Session_Status.Ok);
					body_status: physics.Status;
					_, body_status = physics.body_get(&fixture.world, body);
					testing.expect_value(t, body_status, physics.Status.Ok);
					testing.expect_value(t, destruction.session_unregister(&session, descendant), destruction.Session_Status.Ok);
				}
				testing.expect_value(t, session.object_count, 0);
				testing.expect_value(t, session.object_ids.count, 0);
				testing.expect_value(t, session.workers.memory[0].fracture.reserved_bytes, u64(0));
				testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
			}
			testing.expect_value(t, tracker.current_memory_allocated, i64(0));
			testing.expect_value(t, len(tracker.allocation_map), 0);
			testing.expect_value(t, len(tracker.bad_free_array), 0);
		}
	}

	@(test)
	session_unregister_collected_publication_advances_stale_prefix :: proc (t: ^testing.T)
	{
		for recovery: int = 0; recovery < 2; recovery += 1
		{
			tracker: mem.Tracking_Allocator;
			mem.tracking_allocator_init(&tracker, context.allocator);
			defer mem.tracking_allocator_destroy(&tracker);
			{
				context.allocator = mem.tracking_allocator(&tracker);
				fixture: Runtime_Cut_Test_Fixture;
				testing.expect_value(t, runtime_cut_test_init(t, &fixture), physics.Status.Ok);
				defer runtime_cut_test_destroy(t, &fixture);
				probe: Asset_Allocation_Probe = {backing=context.allocator};
				session: destruction.Session;
				testing.expect_value(t, destruction.session_init(&session, {world=&fixture.world,
					allocator=context.allocator, worker_count=1,
					jobs_per_worker=8, bytes_per_worker=1 << 30}), destruction.Session_Status.Ok);
				defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
				// isolate native metadata failure after successful child face preparation
				testing.expect_value(t, cooking.cooking_context_destroy(&session.metadata), physics.Status.Ok);
				session.metadata = {};
				testing.expect_value(t, cooking.cooking_context_init_with_allocator(&session.metadata,
					{procedure=asset_test_allocator, data=&probe}, 128), physics.Status.Ok);
				root: destruction.Fracture_Token = session_test_register(t, &session, &fixture);
				second_hull, last_hull: cooking.Cooked_Hull;
				second: destruction.Fracture_Token = session_retirement_add_root(t, &session, &fixture, &second_hull);
				last := session_retirement_add_root(t, &session, &fixture, &last_hull);
				if root.object == 0 || second.object == 0 || last.object == 0
				{
					return;
				}
				sequences: [3]u64;
				for token, index in ([3]destruction.Fracture_Token{root, second, last})
				{
					status: destruction.Session_Status;
					sequences[index], status = destruction.session_submit_cut(&session, token, {normal={1, 0, 0}}, token.object, jobs_test_limits());
					testing.expect_value(t, status, destruction.Session_Status.Ok);
				}
				testing.expect_value(t, destruction.session_cancel(&session, last), destruction.Session_Status.Ok);
				occupied, indexed := session.object_count, session.object_ids.count;
				private_slot: int = -1;
				previous_id := last.object;
				for _ in 0 ..< 2
				{
					hull: cooking.Cooked_Hull;
					unrelated := session_retirement_add_root(t, &session, &fixture, &hull);
					slot := destruction.session_identity_slot(&session, unrelated);
					if !testing.expect(t, slot >= 0 && (private_slot < 0 || slot == private_slot)) ||
						!testing.expect(t, unrelated.object > previous_id) ||
						!testing.expect_value(t, destruction.session_unregister(&session, unrelated), destruction.Session_Status.Ok) ||
						!testing.expect_value(t, destruction.session_unregister(&session, unrelated), destruction.Session_Status.Stale) ||
						!testing.expect_value(t, destruction.session_identity_slot(&session, unrelated), -1) ||
						!testing.expect_value(t, session.object_count, occupied) || !testing.expect_value(t, session.object_ids.count, indexed)
					{
						return;
					}
					private_slot, previous_id = slot, unrelated.object;
				}
				testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok);
				probe.fail_at = probe.requests + 1;
				status: destruction.Session_Status;
				_, status = destruction.session_commit(&session, 1);
				testing.expect_value(t, status, destruction.Session_Status.Capacity_Missing);
				testing.expect(t, probe.requests >= probe.fail_at);
				object: ^destruction.Session_Object = session_test_identity_object(&session, root);
				testing.expect_value(t, object.publication.state, destruction.Fracture_Job_State.Ready);
				testing.expect_value(t, session.cut.state, destruction.Runtime_Cut_State.Empty);
				probe.fail_at = 0;
				expected: destruction.Fracture_Job_State = .Stale;
				if recovery == 0
				{
					testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Ok);
				}
				else
				{
					expected = .Cancelled;
					testing.expect_value(t, destruction.session_cancel(&session, root), destruction.Session_Status.Ok);
				}
				count: int;
				count, status = destruction.session_commit(&session, 2);
				testing.expect_value(t, count, 2);
				testing.expect_value(t, status, destruction.Session_Status.Pending);
				changes: []destruction.Session_Change = destruction.session_changes(&session);
				if !testing.expect_value(t, len(changes), 2)
				{
					return;
				}
				testing.expect_value(t, changes[0].sequence, sequences[0]);
				testing.expect_value(t, changes[0].publication.state, expected);
				testing.expect_value(t, changes[0].parent, root);
				testing.expect_value(t, changes[1].sequence, sequences[1]);
				testing.expect_value(t, changes[1].publication.state, destruction.Fracture_Job_State.Ready);
				testing.expect_value(t, changes[1].parent, second);
				testing.expect_value(t, object.job.state, destruction.Fracture_Job_State.Released);
				if !testing.expect_value(t, len(changes[1].children), 2)
				{
					return;
				}
				children := [2]destruction.Fracture_Token{changes[1].children[0], changes[1].children[1]};
				if !testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok)
				{
					return;
				}
				retire_count := 2 - recovery;
				occupied, indexed = session.object_count, session.object_ids.count;
				for child in children[:retire_count]
				{
					slot := destruction.session_identity_slot(&session, child);
					if !testing.expect(t, slot >= 0) ||
						!testing.expect_value(t, destruction.session_unregister(&session, child), destruction.Session_Status.Ok) ||
						!testing.expect_value(t, destruction.session_identity_slot(&session, child), slot)
					{
						return;
					}
				}
				testing.expect_value(t, session.object_count, occupied);
				testing.expect_value(t, session.object_ids.count, indexed);
				for child in children[:retire_count]
				{
					_, stale := destruction.session_body(&session, child);
					testing.expect_value(t, stale, destruction.Session_Status.Stale);
				}
				count, status = destruction.session_commit(&session, 1);
				if !testing.expect_value(t, count, 1) || !testing.expect_value(t, status, destruction.Session_Status.Ok)
				{
					return;
				}
				changes = destruction.session_changes(&session);
				if !testing.expect_value(t, len(changes), 1) || !testing.expect_value(t, changes[0].sequence, sequences[2]) ||
					!testing.expect_value(t, changes[0].publication.state, destruction.Fracture_Job_State.Cancelled) ||
					!testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok)
				{
					return;
				}
				for child in children[:retire_count]
				{
					testing.expect_value(t, destruction.session_identity_slot(&session, child), -1);
				}
				if recovery == 1
				{
					testing.expect_value(t, destruction.session_unregister(&session, children[1]), destruction.Session_Status.Ok);
					testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Ok);
				}
				testing.expect_value(t, destruction.session_unregister(&session, last), destruction.Session_Status.Ok);
				testing.expect_value(t, session.object_count, 0);
				testing.expect_value(t, session.object_ids.count, 0);
			}
			testing.expect_value(t, tracker.current_memory_allocated, i64(0));
			testing.expect_value(t, len(tracker.allocation_map), 0);
			testing.expect_value(t, len(tracker.bad_free_array), 0);
		}
	}

	@(test)
	session_empty_batch_reservations_trim_only_after_full_acknowledgement :: proc (t: ^testing.T)
	{
		fixture: Runtime_Cut_Test_Fixture;
		session: destruction.Session;
		root: destruction.Fracture_Token = session_test_init(t, &session, &fixture);
		defer runtime_cut_test_destroy(t, &fixture);
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		second_hull: cooking.Cooked_Hull;
		second: destruction.Fracture_Token = session_retirement_add_root(t, &session, &fixture, &second_hull);
		if root.object == 0 || second.object == 0
		{
			return;
		}
		testing.expect(t, !destruction.session_has_outstanding_requests(nil));
		count_before: int = session.object_count;
		capacity: int;
		for batch: int = 0; batch < 32; batch += 1
		{
			testing.expect(t, !destruction.session_has_outstanding_requests(&session));
			for token in ([2]destruction.Fracture_Token{root, second})
			{
				status: destruction.Session_Status;
				_, status = destruction.session_submit_cut(&session, token, {normal={1, 0, 0}, offset=100}, token.object, jobs_test_limits());
				testing.expect_value(t, status, destruction.Session_Status.Ok);
				if batch & 1 == 0
				{
					testing.expect_value(t, destruction.session_cancel(&session, token), destruction.Session_Status.Ok);
				}
			}
			testing.expect(t, destruction.session_has_outstanding_requests(&session));
			if batch == 0
			{
				capacity = session.object_capacity;
			}
			testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok);
			status: destruction.Session_Status;
			_, status = destruction.session_commit(&session, 1);
			testing.expect_value(t, status, destruction.Session_Status.Pending);
			testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
			testing.expect_value(t, session.object_count, count_before + 4);
			testing.expect(t, destruction.session_has_outstanding_requests(&session));
			_, status = destruction.session_commit(&session, 1);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			testing.expect_value(t, session.object_count, count_before + 4);
			testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
			testing.expect(t, !destruction.session_has_outstanding_requests(&session));
			testing.expect_value(t, session.object_count, count_before);
			testing.expect_value(t, session.object_capacity, capacity);
		}
	}

	@(test)
	session_retiring_source_rejects_access_and_allows_unregister_retry :: proc (t: ^testing.T)
	{
		fixture: Runtime_Cut_Test_Fixture;
		session: destruction.Session;
		root: destruction.Fracture_Token = session_test_init(t, &session, &fixture);
		defer runtime_cut_test_destroy(t, &fixture);
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		if root.object == 0
		{
			return;
		}
		blocker: physics.Body_Handle;
		body_status: physics.Status;
		blocker, body_status = physics.body_add(&fixture.world, fixture.original);
		testing.expect_value(t, body_status, physics.Status.Ok);
		testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Cleanup_Blocked);
		object: ^destruction.Session_Object = session_test_identity_object(&session, root);
		testing.expect_value(t, object.state, destruction.Session_Object_State.Retiring);
		status: destruction.Session_Status;
		_, status = destruction.session_body(&session, root);
		testing.expect_value(t, status, destruction.Session_Status.Stale);
		_, status = destruction.session_geometry(&session, root);
		testing.expect_value(t, status, destruction.Session_Status.Stale);
		_, status = destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 1, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Stale);
		testing.expect_value(t, session.queued, 0);
		testing.expect_value(t, physics.body_remove(&fixture.world, blocker), physics.Status.Ok);
		testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Stale);
		testing.expect_value(t, object.owned_geometry.state, cooking.Cooked_Asset_State.Disposed);
	}
}
