#+vet !unused-imports

package destruction_tests

import "base:intrinsics"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(private)
session_test_identity_object :: proc "contextless" (session: ^destruction.Session, token: destruction.Fracture_Token) -> ^destruction.Session_Object
{
	slot: int = destruction.session_identity_slot(session, token);
	return destruction.session_object_at(session, slot) if slot >= 0 else nil;
}

session_test_register :: proc (t: ^testing.T, session: ^destruction.Session, fixture: ^Runtime_Cut_Test_Fixture) -> destruction.Fracture_Token
{
	token: destruction.Fracture_Token;
	status: destruction.Session_Status;
	token, status = destruction.session_register(session, {geometry=&fixture.source.hull,
		body=fixture.parent, ownership=.Transferred, material=physics.material_default(), application=73});
	if testing.expect_value(t, status, destruction.Session_Status.Ok)
	{
		fixture.parent, fixture.shape = physics.body_handle_invalid(), physics.shape_handle_invalid();
	}
	return token;
}

session_test_init :: proc (t: ^testing.T, session: ^destruction.Session, fixture: ^Runtime_Cut_Test_Fixture,
	storage: destruction.Session_Revision_Storage = .Inherited_Prefix) -> destruction.Fracture_Token
{
	if !testing.expect_value(t, runtime_cut_test_init(t, fixture), physics.Status.Ok)
	{
		return {};
	}
	if !testing.expect_value(t, destruction.session_init(session, {world=&fixture.world, allocator=context.allocator,
		worker_count=1, jobs_per_worker=256, bytes_per_worker=1 << 30, revision_storage=storage}), destruction.Session_Status.Ok)
	{
		return {};
	}
	testing.expect_value(t, destruction.session_reserve(session, 8, 8, 512), destruction.Session_Status.Ok);
	return session_test_register(t, session, fixture);
}

session_test_expect_face_ancestry :: proc (
	t: ^testing.T, session: ^destruction.Session, parent_faces: []destruction.Session_Face_Kind,
	change: ^destruction.Session_Change,
)
{
	for token, side in change.children
	{
		child: destruction.Session_Geometry;
		status: destruction.Session_Status;
		child, status = destruction.session_geometry(session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		ancestry: []cooking.Convex_Clip_Face = change.publication.job.result.provenance.faces[side];
		if !testing.expect_value(t, len(child.faces), len(ancestry))
		{
			return;
		}
		for face, index in ancestry
		{
			expected: destruction.Session_Face_Kind = .Fracture;
			if face.source_face >= 0
			{
				expected = parent_faces[int(face.source_face)];
			}
			testing.expect_value(t, child.faces[index], expected);
		}
	}
}

session_test_contact_floor :: proc (t: ^testing.T, world: ^physics.World, parent: physics.Body_Handle)
{
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(world, parent);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	// the staging pose may use mode-only CCD data. real steps need its thresholds
	collidable: physics.Collidable_Description = body.collidable;
	collidable.continuity = physics.ccd_continuous();
	if !testing.expect_value(t, physics.body_set_collidable(world, parent, collidable), physics.Status.Ok)
	{
		return;
	}
	bounds: physics.Shape_Bounds;
	bounds, status = physics.shape_bounds(world, collidable.shape, body.pose.orientation);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	floor: physics.Shape_Handle;
	floor, status = physics.shape_add(world, physics.box(100, 2, 100));
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	position: physics.Vector3 = body.pose.position;
	position.y += bounds.min.y - 0.8;
	_, status = physics.static_add(world, physics.static_body(floor, physics.pose(position)), .None);
	if !testing.expect_value(t, status, physics.Status.Ok) ||
		!testing.expect_value(t, physics.world_step(world, 1.0 / 120.0), physics.Status.Ok)
	{
		return;
	}
	count: int;
	count, status = physics.body_constraint_count(world, parent);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, count > 0);
}

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_constraint_policy_preserves_rejection_and_detached_report :: proc (t: ^testing.T)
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
		view_status: destruction.Session_Status;
		_, view_status = destruction.session_component_view(&session, root);
		testing.expect_value(t, view_status, destruction.Session_Status.Invalid_Argument);
		body: physics.Body_Handle;
		body, _ = destruction.session_body(&session, root);
		joint: physics.Constraint_Handle;
		physics_status: physics.Status;
		joint, physics_status = physics.constraint_add_1(&fixture.world, body,
			physics.One_Body_Linear_Motor{settings=physics.motor_settings(100, 1)});
		if !testing.expect_value(t, physics_status, physics.Status.Ok)
		{
			return;
		}
		expected: physics.Constraint_Info;
		expected, physics_status = physics.constraint_inspect(&fixture.world, joint);
		testing.expect_value(t, physics_status, physics.Status.Ok);
		status: destruction.Session_Status;
		sequence: u64;
		sequence, status = destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 1, jobs_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok)
		{
			return;
		}
		written: int;
		written, status = destruction.session_commit(&session, 1, .Reject_Connected);
		testing.expect_value(t, written, 0);
		testing.expect_value(t, status, destruction.Session_Status.Pending);
		testing.expect_value(t, session.last_commit_result.status, destruction.Commit_Status.External_Constraint);
		testing.expect_value(t, len(destruction.session_changes(&session)), 0);
		actual: physics.Body_State;
		actual, physics_status = physics.body_get(&fixture.world, body);
		testing.expect_value(t, physics_status, physics.Status.Ok);
		testing.expect_value(t, actual, fixture.original);
		retained: physics.Constraint_Info;
		retained, physics_status = physics.constraint_inspect(&fixture.world, joint);
		testing.expect_value(t, physics_status, physics.Status.Ok);
		testing.expect_value(t, retained, expected);
		written, status = destruction.session_commit(&session, 1, .Detach_And_Report);
		if !testing.expect_value(t, written, 1) || !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		changes: []destruction.Session_Change = destruction.session_changes(&session);
		testing.expect_value(t, changes[0].sequence, sequence);
		testing.expect_value(t, changes[0].output.detached_count, 1);
		testing.expect_value(t, changes[0].output.detached[0], expected);
		_, physics_status = physics.constraint_inspect(&fixture.world, joint);
		testing.expect(t, physics_status != .Ok);
		children: [2]destruction.Fracture_Token = {changes[0].children[0], changes[0].children[1]};
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		for child in children
		{
			testing.expect_value(t, destruction.session_unregister(&session, child), destruction.Session_Status.Ok);
		}
	}

	@(test)
	session_recut_retains_geometry_and_retires_job_scratch :: proc (t: ^testing.T)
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
		live: [81]destruction.Fracture_Token;
		live[0] = root;
		count: int = 1;
		maximum_depth: u32;
		for ordinal: int = 0; ordinal < 80; ordinal += 1
		{
			selected: int;
			largest: f32;
			for index: int = 0; index < count; index += 1
			{
				geometry: destruction.Session_Geometry;
				status: destruction.Session_Status;
				geometry, status = destruction.session_geometry(&session, live[index]);
				if !testing.expect_value(t, status, destruction.Session_Status.Ok)
				{
					return;
				}
				if geometry.mass > largest
				{
					selected, largest = index, geometry.mass;
				}
			}
			geometry: destruction.Session_Geometry;
			geometry, _ = destruction.session_geometry(&session, live[selected]);
			normal: physics.Vector3;
			switch geometry.depth % 3
			{
				case 0: normal.x = 1;
				case 1: normal.y = 1;
				case 2: normal.z = 1;
			}
			sequence: u64;
			status: destruction.Session_Status;
			sequence, status = destruction.session_submit_cut(&session, live[selected], {normal=normal}, u64(ordinal + 1), jobs_test_limits());
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok)
			{
				return;
			}
			written: int;
			written, status = destruction.session_commit(&session, 1);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, written, 1)
			{
				return;
			}
			changes: []destruction.Session_Change = destruction.session_changes(&session);
			if !testing.expect_value(t, changes[0].publication.state, destruction.Fracture_Job_State.Ready)
			{
				return;
			}
			testing.expect_value(t, changes[0].sequence, sequence);
			testing.expect(t, changes[0].publication.job.storage.memory == nil);
			testing.expect_value(t, changes[0].publication.job.state, destruction.Fracture_Job_State.Retained_Result);
			session_test_expect_face_ancestry(t, &session, geometry.faces, &changes[0]);
			live[selected], live[count] = changes[0].children[0], changes[0].children[1];
			count += 1;
			maximum_depth = max(maximum_depth, geometry.depth + 1);
			testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
			total_mass: f64;
			for index: int = 0; index < count; index += 1
			{
				child: destruction.Session_Geometry;
				child_status: destruction.Session_Status;
				child, child_status = destruction.session_geometry(&session, live[index]);
				testing.expect_value(t, child_status, destruction.Session_Status.Ok);
				testing.expect_value(t, cooking.cooked_hull_validate(child.hull), physics.Status.Ok);
				testing.expect_value(t, len(child.faces), int(child.hull.hull.face_start_indices.length));
				total_mass += f64(child.mass);
				body: physics.Body_Handle;
				body_status: destruction.Session_Status;
				body, body_status = destruction.session_body(&session, live[index]);
				testing.expect_value(t, body_status, destruction.Session_Status.Ok);
				routed: destruction.Fracture_Token;
				route_status: destruction.Session_Status;
				routed, route_status = destruction.session_body_identity(&session, body);
				testing.expect_value(t, route_status, destruction.Session_Status.Ok);
				testing.expect_value(t, routed, live[index]);
			}
			testing.expect(t, abs(total_mass - 12) < 1e-4);
		}
		testing.expect(t, maximum_depth > 5);
		testing.expect_value(t, count, 81);
	}

	@(test)
	session_capacity_failure_preserves_parent_and_publication_prefix :: proc (t: ^testing.T)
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
		limits: destruction.Fracture_Limits = jobs_test_limits();
		limits.working_bytes = 1;
		status: destruction.Session_Status;
		_, status = destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 1, limits);
		testing.expect_value(t, status, destruction.Session_Status.Capacity_Missing);
		parent: physics.Body_Handle;
		parent, _ = destruction.session_body(&session, root);
		body_status: physics.Status;
		_, body_status = physics.body_get(&fixture.world, parent);
		testing.expect_value(t, body_status, physics.Status.Ok);
		testing.expect_value(t, len(destruction.session_changes(&session)), 0);
		_, status = destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 1, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok);
		count: int;
		count, status = destruction.session_commit(&session, 0);
		testing.expect_value(t, count, 0);
		testing.expect_value(t, status, destruction.Session_Status.Pending);
		count, status = destruction.session_commit(&session, 1);
		testing.expect_value(t, count, 1);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_reserve(&session, 100, 100, 100), destruction.Session_Status.Busy);
		testing.expect_value(t, len(destruction.session_changes(&session)), 1);
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		testing.expect_value(t, len(destruction.session_changes(&session)), 0);
	}

	@(test)
	session_cleanup_blocked_then_release_preserves_owner :: proc (t: ^testing.T)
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
		if !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return;
		}
		status: destruction.Session_Status;
		_, status = destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 1, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok);
		_, status = destruction.session_commit(&session, 1);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		changes: []destruction.Session_Change = destruction.session_changes(&session);
		if !testing.expect_value(t, len(changes), 1)
		{
			_ = physics.body_remove(&fixture.world, blocker);
			return;
		}
		children: [2]destruction.Fracture_Token;
		intrinsics.mem_copy_non_overlapping(&children[0], raw_data(changes[0].children),
			min(len(children), len(changes[0].children)) * size_of(destruction.Fracture_Token));
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Cleanup_Blocked);
		testing.expect_value(t, len(destruction.session_changes(&session)), 1);
		testing.expect_value(t, physics.body_remove(&fixture.world, blocker), physics.Status.Ok);
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		for token in children
		{
			body: physics.Body_Handle;
			child_status: destruction.Session_Status;
			body, child_status = destruction.session_body(&session, token);
			testing.expect_value(t, child_status, destruction.Session_Status.Ok);
			_, body_status = physics.body_get(&fixture.world, body);
			testing.expect_value(t, body_status, physics.Status.Ok);
		}
		// a fragment can finish body removal while another body retains its shape
		// retry must release that shape without touching a reused native handle
		child_body: physics.Body_Handle;
		child_body, status = destruction.session_body(&session, children[0]);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		child_state: physics.Body_State;
		child_state, body_status = physics.body_get(&fixture.world, child_body);
		testing.expect_value(t, body_status, physics.Status.Ok);
		blocker, body_status = physics.body_add(&fixture.world, child_state);
		if !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return;
		}
		defer if blocker != physics.body_handle_invalid()
		{
			testing.expect_value(t, physics.body_remove(&fixture.world, blocker), physics.Status.Ok);
		}
		sleeping: [1]physics.Body_Handle = {child_body};
		testing.expect_value(t, physics.bodies_sleep_group(&fixture.world, sleeping[:]), physics.Status.Ok);
		testing.expect_value(t, destruction.session_unregister(&session, children[0]), destruction.Session_Status.Cleanup_Blocked);
		_, status = destruction.session_body(&session, children[0]);
		testing.expect_value(t, status, destruction.Session_Status.Stale);
		sibling_body: physics.Body_Handle;
		sibling_body, status = destruction.session_body(&session, children[1]);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		sibling_state: physics.Body_State;
		sibling_state, body_status = physics.body_get(&fixture.world, sibling_body);
		testing.expect_value(t, body_status, physics.Status.Ok);
		reused: physics.Body_Handle;
		reused, body_status = physics.body_add(&fixture.world, sibling_state);
		if !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.body_remove(&fixture.world, reused), physics.Status.Ok);
		testing.expect_value(t, reused, child_body);
		testing.expect_value(t, physics.body_remove(&fixture.world, blocker), physics.Status.Ok);
		blocker = physics.body_handle_invalid();
		testing.expect_value(t, destruction.session_unregister(&session, children[0]), destruction.Session_Status.Ok);
		_, body_status = physics.body_get(&fixture.world, reused);
		testing.expect_value(t, body_status, physics.Status.Ok);
		_, status = destruction.session_body_identity(&session, reused);
		testing.expect_value(t, status, destruction.Session_Status.Stale);
		testing.expect_value(t, destruction.session_unregister(&session, children[0]), destruction.Session_Status.Stale);
	}

	@(test)
	session_stale_cancel_and_reused_identity_reject_before_commit :: proc (t: ^testing.T)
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
		parent: physics.Body_Handle;
		parent, _ = destruction.session_body(&session, root);
		status: destruction.Session_Status;
		_, status = destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 1, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_cancel(&session, root), destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok);
		_, status = destruction.session_commit(&session, 1);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_changes(&session)[0].publication.state, destruction.Fracture_Job_State.Cancelled);
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		_, status = destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 2, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Ok);
		shape: physics.Shape_Handle;
		shape_status: physics.Status;
		shape, shape_status = physics.shape_import_convex_hull(&fixture.world, &fixture.jobs[0].result.front.cooked.hull);
		testing.expect_value(t, shape_status, physics.Status.Ok);
		defer testing.expect_value(t, physics.shape_remove(&fixture.world, shape), physics.Status.Ok);
		body_state: physics.Body_State = fixture.original;
		body_state.collidable.shape = shape;
		reused: physics.Body_Handle;
		body_status: physics.Status;
		reused, body_status = physics.body_add(&fixture.world, body_state);
		testing.expect_value(t, body_status, physics.Status.Ok);
		defer testing.expect_value(t, physics.body_remove(&fixture.world, reused), physics.Status.Ok);
		testing.expect_value(t, reused, parent);
		testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok);
		_, status = destruction.session_commit(&session, 1);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_changes(&session)[0].publication.state, destruction.Fracture_Job_State.Stale);
		_, body_status = physics.body_get(&fixture.world, reused);
		testing.expect_value(t, body_status, physics.Status.Ok);
		_, status = destruction.session_body_identity(&session, reused);
		testing.expect_value(t, status, destruction.Session_Status.Stale);
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
	}
}

when simulation.PRECISION_MODE == .Double_Coordinates
{
	@(test)
	session_mixed64_world_rejects_before_allocation :: proc (t: ^testing.T)
	{
		world: physics.World;
		description: physics.World_Description = physics.world_description_default();
		description.allocator = context.allocator;
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);

		probe: Asset_Allocation_Probe = {backing=context.allocator};
		session: destruction.Session;
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_init(&session, {world=&world,
			allocator={procedure=asset_test_allocator, data=&probe}, worker_count=1,
			jobs_per_worker=256, bytes_per_worker=1 << 30}), destruction.Session_Status.Invalid_Argument);
		testing.expect_value(t, session.state, destruction.Session_State.Empty);
		testing.expect(t, session.workers.memory == nil);
		testing.expect_value(t, session.workers.length, i32(0));
		testing.expect_value(t, probe.requests, 0);
	}
}
