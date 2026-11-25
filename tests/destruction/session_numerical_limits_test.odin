package destruction_tests

import "core:mem"
import "core:slice"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// the narrow half rounds its center by half an ULP at the unit face.
// its width admits the clip and volume, but cannot absorb that rounding
NUMERICAL_CENTER_PLANE :: cooking.Convex_Clip_Plane{normal={1, 0, 0}, offset=1.0 - 1.0/256 + 1.0/16777216};

numerical_limit_change :: proc(t: ^testing.T, s: ^destruction.Session, sequence: u64) -> destruction.Session_Change
{
	count, status := destruction.session_commit(s, 1);
	changes := destruction.session_changes(s);
	if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, count, 1) || !testing.expect_value(t, len(changes), 1)
	{
		return {};
	}
	change := changes[0];
	testing.expect_value(t, change.sequence, sequence);
	return change;
}

numerical_limit_ack :: proc(t: ^testing.T, s: ^destruction.Session, expected_objects: int)
{
	testing.expect_value(t, destruction.session_acknowledge_changes(s), destruction.Session_Status.Ok);
	testing.expect_value(t, len(destruction.session_changes(s)), 0);
	testing.expect_value(t, s.queued, 0);
	testing.expect_value(t, s.object_count, expected_objects);
	testing.expect_value(t, s.workers.memory[0].fracture.job_count, 0);
	testing.expect_value(t, s.workers.memory[0].fracture.reserved_bytes, u64(0));
}

numerical_limit_plain :: proc(t: ^testing.T)
{
	f: Runtime_Cut_Test_Fixture;
	s: destruction.Session;
	defer runtime_cut_test_destroy(t, &f);
	defer testing.expect_value(t, destruction.session_destroy(&s), destruction.Session_Status.Ok);
	root := session_test_init(t, &s, &f);
	if !testing.expect(t, root.object != 0)
	{
		return;
	}
	body, _ := destruction.session_body(&s, root);
	before, _ := physics.body_get(&f.world, body);
	geometry, _ := destruction.session_geometry(&s, root);
	sequence, submit := destruction.session_submit_cut(&s, root, NUMERICAL_CENTER_PLANE, 1, jobs_test_limits());
	if !testing.expect_value(t, submit, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.session_execute(&s), destruction.Session_Status.Ok)
	{
		return;
	}
	change := numerical_limit_change(t, &s, sequence);
	testing.expect_value(t, change.operation, destruction.Session_Operation.Cut);
	testing.expect_value(t, destruction.session_change_outcome(change), cooking.Cut_Outcome.Numerical_Refusal);
	testing.expect_value(t, change.parent, root);
	testing.expect_value(t, change.publication.state, destruction.Fracture_Job_State.Failed);
	testing.expect_value(t, change.publication.status, destruction.Fracture_Job_Status.Cooking_Failed);
	testing.expect_value(t, change.clip_status, cooking.Convex_Clip_Status.Ok);
	testing.expect_value(t, change.cook_status, physics.Status.Invalid_Description);
	testing.expect_value(t, change.cook_rejection, cooking.Cooked_Cut_Rejection_Reason.Center_Not_Representable);
	testing.expect_value(t, len(change.children), 0);
	numerical_limit_ack(t, &s, 1);
	current, routed := destruction.session_body_identity(&s, body);
	after, present := physics.body_get(&f.world, body);
	geometry_after, lookup := destruction.session_geometry(&s, root);
	testing.expect_value(t, routed, destruction.Session_Status.Ok);
	testing.expect_value(t, current, root);
	testing.expect_value(t, present, physics.Status.Ok);
	testing.expect_value(t, after, before);
	testing.expect_value(t, lookup, destruction.Session_Status.Ok);
	testing.expect_value(t, geometry_after.hull, geometry.hull);
	sequence, submit = destruction.session_submit_cut(&s, root, {normal={1, 0, 0}}, 2, jobs_test_limits());
	if !testing.expect_value(t, submit, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.session_execute(&s), destruction.Session_Status.Ok)
	{
		return;
	}
	change = numerical_limit_change(t, &s, sequence);
	testing.expect_value(t, change.cut_status, destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, destruction.session_change_outcome(change), cooking.Cut_Outcome.Complete);
	testing.expect_value(t, len(change.children), 2);
	testing.expect_value(t, change.cook_status, physics.Status.Ok);
	testing.expect_value(t, change.cook_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect_value(t, destruction.session_acknowledge_changes(&s), destruction.Session_Status.Ok);
}

Numerical_Limit_Case :: enum
{
	Compound_Center,
	Compound_Mixed,
	Compound_Cleanup,
	Compound_Placement,
	Compound_Bond,
	Member_Center,
	Member_Placement,
	Member_Remainder_Placement,
	Member_Bond,
}

numerical_limit_compound :: proc(t: ^testing.T, case_kind: Numerical_Limit_Case)
{
	f: Revision_Lifecycle_Fixture;
	asset: destruction.Asset;
	defer
	{
		// the Session borrows both authored assets. release it before
		// destroying the additional asset and the shared cooking context
		testing.expect_value(t, destruction.session_destroy(&f.session), destruction.Session_Status.Ok);
		if asset.state == .Ready
		{
			testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
		}
		revision_lifecycle_destroy(t, &f);
	}
	if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator), destruction.Session_Status.Ok)
	{
		return;
	}
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	chunks[0].local_pose.position.z = -1;
	chunks[1].local_pose.position.z = 1;
	#partial switch case_kind
	{
	case .Compound_Placement, .Member_Remainder_Placement:
		chunks[0].local_pose.position.x, chunks[1].local_pose.position.x = 128, 128;
	case .Member_Placement:
		chunks[0].local_pose.position.x, chunks[1].local_pose.position.x = 256, 256;
	case .Compound_Mixed, .Compound_Cleanup:
		chunks[1].local_pose.position.x = 0.25;
	}
	left: f32 = chunks[1].local_pose.position.x - 1;
	right: f32 = chunks[0].local_pose.position.x + 1;
	strength: f32 = 8;
	#partial switch case_kind
	{
	case .Compound_Placement:
		// keep the bond entirely behind the plane, so its own centroid
		// can be represented before asset-space placement is checked
		right = 127.5;
	case .Compound_Bond:
		// splitting the ring halves its strength. neither descendant
		// can retain a positive Float32 strength without rounding up
		left, right, strength = -0.5, 0.5, 1.40129846e-45;
	}
	bonds: [1]destruction.Bond = {{a=0, b=1, centroid={(left+right)/2, 0, 0},
		normal={0, 0, 1}, area=(right-left)*2, strength=strength}};
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&f.source.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=f.source.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	ring: [4]physics.Vector3 = {{left, -1, 0}, {right, -1, 0}, {right, 1, 0}, {left, 1, 0}};
	interfaces: [1]destruction.Bond_Interface = {{vertices=ring[:]}};
	root, admitted := destruction.session_create_compound(&f.session,
		{asset=&asset, interfaces=interfaces[:], pose=physics.pose({0, 10, 0}), material=physics.material_default()});
	if !testing.expect_value(t, admitted, destruction.Session_Status.Ok)
	{
		return;
	}
	body, _ := destruction.session_body(&f.session, root);
	sibling, _ := destruction.session_body(&f.session, f.root);
	before, _ := physics.body_get(&f.world, body);
	sibling_before, _ := physics.body_get(&f.world, sibling);
	object, _ := destruction.session_resolve(&f.session, root);
	health_before: f32 = object.cluster.instances[0].bond_health[0];
	geometry, _ := destruction.session_geometry(&f.session, root);
	if !testing.expect_value(t, len(geometry.members), 2)
	{
		return;
	}
	members: [2]destruction.Chunk_ID = {geometry.members[0], geometry.members[1]};
	expected_operation: destruction.Session_Operation = .Compound_Cut;

	plane := NUMERICAL_CENTER_PLANE;
	if case_kind == .Compound_Placement || case_kind == .Member_Remainder_Placement
	{
		// the plane translates by one ULP at +128. the front center
		// translates by half an ULP and fails the asset-space bound
		plane.offset = 1.0 / 65536;
	}
	else if case_kind == .Member_Placement
	{
		// just below +256, the back center lies midway between floats
		plane.offset = -1.0 / 65536;
	}
	else if case_kind == .Compound_Mixed || case_kind == .Compound_Cleanup
	{
		plane.offset -= f64(geometry.local_center.x);
	}
	if case_kind == .Compound_Bond
	{
		plane.offset = 0;
	}
	else if case_kind == .Member_Bond
	{
		// the diagonal cut retains a tiny corner of the contact ring while
		// still producing two substantial convex halves
		diagonal: f32 = 0.57735026;
		plane = {normal={diagonal, diagonal, diagonal}, offset=1.999 * f64(diagonal)};
	}
	sequence: u64;
	if case_kind == .Member_Center || case_kind == .Member_Placement ||
		case_kind == .Member_Remainder_Placement || case_kind == .Member_Bond
	{
		planes: [4]cooking.Convex_Clip_Plane = {plane, {normal={-1, 0, 0}, offset=8},
			{normal={0, 1, 0}, offset=8}, {normal={0, -1, 0}, offset=8}};
		sequence, admitted = destruction.session_submit_member_fracture(&f.session, root,
			{chunk=1, planes=planes[:], plane_id=3, cohesion_strength_per_area=4}, member_fracture_test_limits());
		expected_operation = .Member_Fracture;
	}
	else
	{
		sequence, admitted = destruction.session_submit_cut(&f.session, root, plane, 3, jobs_test_limits());
	}
	if !testing.expect_value(t, admitted, destruction.Session_Status.Ok)
	{
		return;
	}
	revision: ^destruction.Session_Revision = object.revision.memory;
	if (case_kind == .Compound_Mixed || case_kind == .Compound_Cleanup) &&
		!testing.expect_value(t, revision.job_count, 2)
	{
		return;
	}
	if case_kind == .Compound_Mixed
	{
		// use the same invalid-mass cooking control as the low-level job test
		// on the second prepared snapshot. the first runs its real narrow cut
		revision.jobs.memory[1].job.request.mass = 1e-40;
	}
	if !testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
	{
		return;
	}
	if case_kind == .Compound_Cleanup
	{
		first := &revision.jobs.memory[0].job;
		second := &revision.jobs.memory[1].job;
		if !testing.expect_value(t, first.cook_rejection, cooking.Cooked_Cut_Rejection_Reason.Center_Not_Representable) ||
			!testing.expect_value(t, second.state, destruction.Fracture_Job_State.Ready)
		{
			return;
		}
		// deny return of the second job's snapshot during cancellation.
		// collection must retain the first publication and retry the same slot
		storage_id := second.storage.id;
		second.storage.id = -1;
		destruction.fracture_job_request_cancel(second);
		for _ in 0 ..< 2
		{
			count, commit := destruction.session_commit(&f.session, 1);
			testing.expect_value(t, commit, destruction.Session_Status.Cleanup_Blocked);
			testing.expect_value(t, count, 0);
			testing.expect_value(t, revision.phase, destruction.Session_Revision_Phase.Prepared);
			testing.expect_value(t, revision.jobs.memory[0].publication.sequence, sequence);
			testing.expect_value(t, second.storage.id, i32(-1));
			testing.expect_value(t, len(destruction.session_changes(&f.session)), 0);
			blocked_body, blocked_status := physics.body_get(&f.world, body);
			testing.expect_value(t, blocked_status, physics.Status.Ok);
			testing.expect_value(t, blocked_body, before);
		}
		second.storage.id = storage_id;
		second.state = .Ready;
	}
	change := numerical_limit_change(t, &f.session, sequence);
	testing.expect_value(t, change.parent, root);
	testing.expect_value(t, change.operation, expected_operation);
	expected_outcome: cooking.Cut_Outcome = .Numerical_Refusal;
	if case_kind == .Compound_Mixed || case_kind == .Compound_Cleanup
	{
		expected_outcome = .Failed;
	}
	testing.expect_value(t, destruction.session_change_outcome(change), expected_outcome);
	testing.expect_value(t, len(change.children), 0);
	testing.expect_value(t, change.fracture_chip, destruction.Fracture_Token{});
	testing.expect(t, change.publication.job == nil && change.output == nil);
	switch case_kind
	{
	case .Compound_Center, .Member_Center:
		testing.expect_value(t, change.publication.state, destruction.Fracture_Job_State.Failed);
		testing.expect_value(t, change.publication.status, destruction.Fracture_Job_Status.Cooking_Failed);
		testing.expect_value(t, change.clip_status, cooking.Convex_Clip_Status.Ok);
		testing.expect_value(t, change.cook_status, physics.Status.Invalid_Description);
		testing.expect_value(t, change.cook_rejection, cooking.Cooked_Cut_Rejection_Reason.Center_Not_Representable);
	case .Compound_Mixed:
		testing.expect_value(t, change.publication.state, destruction.Fracture_Job_State.Failed);
		testing.expect_value(t, change.publication.status, destruction.Fracture_Job_Status.Cooking_Failed);
		testing.expect_value(t, change.cook_status, physics.Status.Invalid_Description);
		testing.expect_value(t, change.cook_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	case .Compound_Cleanup:
		testing.expect_value(t, change.publication.state, destruction.Fracture_Job_State.Cancelled);
		testing.expect_value(t, change.publication.status, destruction.Fracture_Job_Status.Cancelled);
		testing.expect_value(t, change.cook_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	case .Compound_Placement, .Member_Placement, .Member_Remainder_Placement:
		testing.expect_value(t, change.publication.state, destruction.Fracture_Job_State.Failed);
		testing.expect_value(t, change.publication.status, destruction.Fracture_Job_Status.Geometry_Rejected);
		testing.expect_value(t, change.cut_status, destruction.Runtime_Cut_Status.Physical_Rejected);
		testing.expectf(t, change.asset_update_status == .Physical_Rejected,
			"%v placement returned %v, bond=%v, clip=%v", case_kind, change.asset_update_status,
			change.bond_status, change.clip_status);
		testing.expect_value(t, change.cook_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	case .Compound_Bond, .Member_Bond:
		testing.expect_value(t, change.publication.state, destruction.Fracture_Job_State.Failed);
		testing.expect_value(t, change.publication.status, destruction.Fracture_Job_Status.Geometry_Rejected);
		testing.expect_value(t, change.clip_status,
			cooking.Convex_Clip_Status.Ambiguous_Cut if case_kind == .Member_Bond else .Ok);
		testing.expect_value(t, change.bond_status, destruction.Cut_Bonds_Status.Sliver);
		testing.expect_value(t, change.cook_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	}
	numerical_limit_ack(t, &f.session, 2);
	after, body_status := physics.body_get(&f.world, body);
	sibling_after, sibling_status := physics.body_get(&f.world, sibling);
	current, route_status := destruction.session_body_identity(&f.session, body);
	sibling_token, sibling_route := destruction.session_body_identity(&f.session, sibling);
	geometry_after, geometry_status := destruction.session_geometry(&f.session, root);
	testing.expect_value(t, body_status, physics.Status.Ok);
	testing.expect_value(t, sibling_status, physics.Status.Ok);
	testing.expect_value(t, after, before);
	testing.expect_value(t, sibling_after, sibling_before);
	testing.expect_value(t, route_status, destruction.Session_Status.Ok);
	testing.expect_value(t, sibling_route, destruction.Session_Status.Ok);
	testing.expect_value(t, current, root);
	testing.expect_value(t, sibling_token, f.root);
	testing.expect_value(t, geometry_status, destruction.Session_Status.Ok);
	testing.expect_value(t, geometry_after.asset, &asset);
	testing.expect(t, slice.equal(geometry_after.members, members[:]));
	testing.expect_value(t, object.cluster.instances[0].bond_health[0], health_before);
	testing.expect(t, object.revision.memory == nil);
	testing.expect_value(t, object.cluster.phase, destruction.Session_Cluster_Phase.Idle);

	retry: cooking.Convex_Clip_Plane = {normal={1, 0, 0}, offset=0.75 if case_kind == .Compound_Bond else 0};
	sequence, admitted = destruction.session_submit_cut(&f.session, root, retry, 4, jobs_test_limits());
	if !testing.expect_value(t, admitted, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
	{
		return;
	}
	change = numerical_limit_change(t, &f.session, sequence);
	testing.expect_value(t, change.cut_status, destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, destruction.session_change_outcome(change), cooking.Cut_Outcome.Complete);
	testing.expect(t, len(change.children) > 0);
	testing.expect_value(t, change.cook_status, physics.Status.Ok);
	testing.expect_value(t, change.cook_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect_value(t, change.bond_status, destruction.Cut_Bonds_Status.Ok);
	testing.expect_value(t, change.asset_update_status, destruction.Asset_Update_Status.Ok);
	testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
}

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_fracture_numerical_limits_preserve_source_and_diagnostics :: proc(t: ^testing.T)
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		defer mem.tracking_allocator_destroy(&tracker);
		context.allocator = mem.tracking_allocator(&tracker);
		numerical_limit_plain(t);
		testing.expect_value(t, tracker.current_memory_allocated, i64(0));
		for case_kind in Numerical_Limit_Case
		{
			before: i64 = tracker.current_memory_allocated;
			numerical_limit_compound(t, case_kind);
			testing.expectf(t, tracker.current_memory_allocated == before,
				"%v leaked %d bytes", case_kind, tracker.current_memory_allocated - before);
		}
		testing.expect_value(t, len(tracker.bad_free_array), 0);
	}
}
