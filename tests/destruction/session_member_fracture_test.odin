#+vet !unused-imports

package destruction_tests

import "core:math"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import threading "entasis:threading"
import entasis_math "entasis:math"
import simulation "entasis:internal/simulation"

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_member_fracture_partitions_chip_and_retains_anchored_remainder :: proc (t: ^testing.T)
	{
		for workers in 1 ..= 2
		{
			dispatcher: threading.Thread_Dispatcher;
			if !testing.expect_value(t, threading.thread_dispatcher_initialize_with_allocator(&dispatcher,
				workers, context.allocator, 128), threading.Threading_Status.Ok)
			{
				return;
			}
			defer testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
			modes: [2]destruction.Session_Execution = {.Caller, .Mailbox};
			for mode, mode_index in modes
			{
				f: Revision_Lifecycle_Fixture;
				defer revision_lifecycle_destroy(t, &f);
				pose: physics.Rigid_Pose = physics.pose({3, 7, -2});
				pose.orientation = entasis_math.quaternion_from_axis_angle({0, 1, 0}, 0.35);
				if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, 16, .World, workers, &dispatcher, &pose),
					destruction.Session_Status.Ok)
				{
					return;
				}
				planes: [8]cooking.Convex_Clip_Plane = {
					{normal={1, 0, 0}, offset=0.56}, {normal={-1, 0, 0}, offset=0.53},
					{normal={0, 1, 0}, offset=0.57}, {normal={0, -1, 0}, offset=0.54},
					{normal={0, 0, 1}, offset=2.1}, {normal={0, 0, -1}, offset=0.1},
					{normal={1, 1, 0}, offset=0.82}, {normal={-1, -1, 0}, offset=0.78},
				};
				count: int = 4 + (workers + mode_index - 1) * 2;
				if count == 4
				{
					planes[3] = {normal={0, 0, -1}, offset=-1.46};
				}
				else if count == 8
				{
					planes[4] = {normal={1, -1, 0}, offset=0.79};
					planes[5] = {normal={-1, 1, 0}, offset=0.81};
				}
				member_fracture_test_planes(&f.session, f.root, planes[:count]);
				_, status := destruction.session_submit_member_fracture(&f.session, f.root,
					{chunk=1, planes=planes[:count], plane_id=11, cohesion_strength_per_area=20}, member_fracture_test_limits());
				if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
					!testing.expect_value(t, member_fracture_test_execute(&f.session, mode), destruction.Session_Status.Ok)
				{
					return;
				}
				changes: []destruction.Session_Change = destruction.session_changes(&f.session);
				if !testing.expect_value(t, len(changes), 1) ||
					!testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok) ||
					!testing.expect_value(t, len(changes[0].children), 2)
				{
					return;
				}
				change: destruction.Session_Change = changes[0];
				revision: ^destruction.Asset_Revision = change.asset_revision;
				testing.expect_value(t, len(revision.partition.jobs), 8 if count == 8 else 4);
				tokens: [2]destruction.Fracture_Token = {change.children[0], change.children[1]};
				chip_token: destruction.Fracture_Token = change.fracture_chip;
				chip, chip_status := destruction.session_component_view(&f.session, chip_token);
				remaining: destruction.Fracture_Token = tokens[0] if tokens[0] != chip_token else tokens[1];
				remainder, remainder_status := destruction.session_component_view(&f.session, remaining);
				if !testing.expect_value(t, chip_status, destruction.Session_Status.Ok) ||
					!testing.expect_value(t, remainder_status, destruction.Session_Status.Ok)
				{
					return;
				}
				testing.expect_value(t, len(chip.geometry.members), 1);
				testing.expect_value(t, chip.geometry.members[0], revision.partition.chip);
				testing.expect_value(t, revision.asset.chunks[0], f.asset.chunks[0]);
				testing.expect_value(t, revision.asset.shape_slots[0], &f.source.hull);
				testing.expect(t, abs(chip.geometry.mass + remainder.geometry.mass - 2) < 1e-5);
				volume: f64;
				for job, index in revision.partition.jobs
				{
					volume += job.result.front.volume;
					if index > 0
					{
						testing.expect_value(t, job.request.mass, revision.partition.jobs[index - 1].result.back.mass);
					}
				}
				last: ^destruction.Fracture_Job = revision.partition.jobs[len(revision.partition.jobs) - 1];
				volume += last.result.back.volume;
				testing.expect(t, abs(volume - 8) < 1e-5);
				_, status = destruction.session_change_asset_plane(&f.session, 0);
				testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument);
				chip_body, _ := physics.body_get(&f.world, chip.body);
				remainder_body, _ := physics.body_get(&f.world, remainder.body);
				testing.expect(t, chip_body.local_inertia.inverse_mass > 0);
				testing.expect_value(t, remainder_body.local_inertia.inverse_mass, f32(0));
				faces, _ := destruction.session_chunk_faces(&f.session, chip_token, revision.partition.chip);
				caps: int;
				for face in faces
				{
					if face == .Fracture
					{
						caps += 1;
					}
				}
				testing.expect(t, caps >= 4);
				cohesive: int;
				for parent, bond in revision.bond_parents
				{
					if parent == destruction.ASSET_BOND_PARENT_NONE
					{
						cohesive += 1;
						testing.expect(t, len(remainder.interfaces[bond].vertices) >= 3);
						testing.expect(t, abs(revision.asset.bonds[bond].strength - revision.asset.bonds[bond].area * 20) < 1e-4);
					}
				}
				testing.expect(t, cohesive >= 3);
				testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
				if count != 4
				{
					continue;
				}
				// select a surviving generated solid. a whole-volume pulse must
				// extract its exact hull even when the depth limit is exhausted
				selected: destruction.Chunk_ID = 1;
				hull: ^cooking.Cooked_Hull = remainder.geometry.asset.shape_slots[int(remainder.geometry.asset.chunks[int(selected)].shape_slot)];
				all: [4]cooking.Convex_Clip_Plane = {
					{normal={1, 0, 0}, offset=20}, {normal={-1, 0, 0}, offset=20},
					{normal={0, 1, 0}, offset=20}, {normal={0, 0, 1}, offset=20},
				};
				limits: destruction.Fracture_Limits = member_fracture_test_limits();
				limits.cut_depth, limits.fragments = 1, 1;
				_, status = destruction.session_submit_member_fracture(&f.session, remaining,
					{chunk=selected, planes=all[:], plane_id=11, cohesion_strength_per_area=20}, limits);
				if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
					!testing.expect_value(t, member_fracture_test_execute(&f.session, mode), destruction.Session_Status.Ok)
				{
					return;
				}
				extraction: destruction.Session_Change = destruction.session_changes(&f.session)[0];
				if !testing.expect_value(t, extraction.cut_status, destruction.Runtime_Cut_Status.Ok)
				{
					return;
				}
				extracted, _ := destruction.session_component_view(&f.session, extraction.fracture_chip);
				testing.expect_value(t, len(extracted.geometry.members), 1);
				testing.expect_value(t, extracted.geometry.members[0], selected);
				testing.expect_value(t, extracted.geometry.asset.shape_slots[int(extracted.geometry.asset.chunks[int(selected)].shape_slot)], hull);
				testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
			}
		}
	}

	member_fracture_test_rejects_coplanar_and_hierarchy :: proc (
		t: ^testing.T, f: ^Revision_Lifecycle_Fixture, limits: destruction.Fracture_Limits,
	)
	{
		// this closed plate has positive volume and inertia. all of its face
		// vertices still lie within the existing classifier's tolerance at z=0
		cube: ^physics.Convex_Hull = &f.source.hull.hull;
		points: [8]physics.Vector3;
		for &point, index in points
		{
			point = physics.convex_hull_get_point(cube, index);
			point.z *= 1e-6;
		}
		thin: cooking.Cooked_Hull;
		physics_status: physics.Status = simulation.convex_hull_create(&thin.hull, raw_data(points[:]), len(points),
			cube.face_start_indices.memory, int(cube.face_start_indices.length),
			cube.face_vertex_indices.memory, int(cube.face_vertex_indices.length), &f.source.ctx.pool);
		if !testing.expect_value(t, physics_status, physics.Status.Ok)
		{
			return;
		}
		thin.state, thin.owner = .Ready, &f.source.ctx;
		f.source.ctx.live_assets += 1;
		defer testing.expect_value(t, cooking.cooked_hull_destroy(&thin), physics.Status.Ok);
		assets: ^[2]destruction.Asset = new([2]destruction.Asset);
		defer free(assets);
		defer
		{
			for &asset in assets^
			{
				if asset.state == .Ready
				{
					testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
				}
			}
		}
		// the compound registrations borrow these local fixtures until teardown
		defer testing.expect_value(t, destruction.session_destroy(&f.session), destruction.Session_Status.Ok);
		slots: [2]^cooking.Cooked_Hull = {&thin, &f.source.hull};
		flat: [1]destruction.Chunk = {asset_test_chunk()};
		hierarchy: [2]destruction.Chunk = {asset_test_chunk(support=.None), asset_test_chunk(parent=0)};
		chunks: [2][]destruction.Chunk = {flat[:], hierarchy[:]};
		tokens: [2]destruction.Fracture_Token;
		for &asset, index in assets^
		{
			asset_status: destruction.Asset_Status;
			asset, asset_status = destruction.asset_create(&f.source.ctx,
				{chunks=chunks[index], shape_slots=slots[index:index + 1]});
			if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
			{
				return;
			}
			status: destruction.Session_Status;
			tokens[index], status = destruction.session_create_compound(&f.session, {
				asset=&asset, pose=physics.pose({f32(index + 1) * 6, 0, 0}), material=physics.material_default(),
			});
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
		}

		planes: [4]cooking.Convex_Clip_Plane = {
			{normal={0, 0, 1}}, {normal={-1, 0, 0}, offset=5},
			{normal={0, 1, 0}, offset=5}, {normal={0, 0, -1}, offset=5},
		};
		request: destruction.Session_Member_Fracture = {chunk=1, planes=planes[:], cohesion_strength_per_area=4};
		_, status := destruction.session_submit_member_fracture(&f.session, tokens[1], request, limits);
		testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument);
		testing.expect_value(t, f.session.queued, 0);

		request.chunk = 0;
		retained_jobs: int = f.session.workers.memory[0].fracture.job_count;
		body, _ := destruction.session_body(&f.session, tokens[0]);
		before, _ := physics.body_get(&f.world, body);
		_, status = destruction.session_submit_member_fracture(&f.session, tokens[0], request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		changes: []destruction.Session_Change = destruction.session_changes(&f.session);
		if !testing.expect_value(t, len(changes), 1)
		{
			return;
		}
		testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Physical_Rejected);
		testing.expect_value(t, changes[0].clip_status, cooking.Convex_Clip_Status.Ambiguous_Cut);
		testing.expect_value(t, changes[0].fracture_chip, destruction.Fracture_Token{});
		testing.expect_value(t, len(changes[0].children), 0);
		testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, retained_jobs);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		after, _ := physics.body_get(&f.world, body);
		testing.expect_value(t, after, before);
	}

	@(test)
	session_member_fracture_rejects_invalid_requests_before_admission :: proc (t: ^testing.T)
	{
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, anchor=.World), destruction.Session_Status.Ok)
		{
			return;
		}
		planes: [4]cooking.Convex_Clip_Plane = {
			{normal={1, 0, 0}, offset=0.55}, {normal={-1, 0, 0}, offset=0.52},
			{normal={0, 1, 0}, offset=0.5}, {normal={0, 0, -1}, offset=-1.4},
		};
		member_fracture_test_planes(&f.session, f.root, planes[:]);
		request: destruction.Session_Member_Fracture = {chunk=1, planes=planes[:], plane_id=31, cohesion_strength_per_area=4};
		limits: destruction.Fracture_Limits = member_fracture_test_limits();
		body, _ := destruction.session_body(&f.session, f.root);
		before, _ := physics.body_get(&f.world, body);
		for bad in 0 ..< 6
		{
			invalid: destruction.Session_Member_Fracture = request;
			token: destruction.Fracture_Token = f.root;
			bad_planes: [4]cooking.Convex_Clip_Plane = planes;
			switch bad
			{
				case 0: invalid.planes = bad_planes[:3];
				case 1:
					bad_planes[3].normal = {};
					invalid.planes = bad_planes[:];
				case 2: invalid.cohesion_strength_per_area = -1;
				case 3: invalid.chunk = -1;
				case 4: invalid.chunk = 0;
				case 5: token.generation += 1;
			}
			_, status := destruction.session_submit_member_fracture(&f.session, token, invalid, limits);
			testing.expect_value(t, status, destruction.Session_Status.Stale if bad == 5 else destruction.Session_Status.Invalid_Argument);
			testing.expect_value(t, f.session.queued, 0);
		}
		status: destruction.Session_Status;
		testing.expect_value(t, physics.body_set_velocity(&f.world, body, {linear={1, 0, 0}}), physics.Status.Ok);
		_, status = destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument);
		testing.expect_value(t, physics.body_set_velocity(&f.world, body, before.velocity), physics.Status.Ok);
		after, _ := physics.body_get(&f.world, body);
		testing.expect_value(t, after.collidable.shape, before.collidable.shape);

		miss: [4]cooking.Convex_Clip_Plane = planes;
		miss[0].offset = -4;
		depth_capped: destruction.Fracture_Limits = limits;
		depth_capped.cut_depth = 0;
		for order in 0 ..< 2
		{
			if order == 1
			{
				miss[0], miss[1] = miss[1], miss[0];
			}
			_, status = destruction.session_submit_member_fracture(&f.session, f.root,
				{chunk=1, planes=miss[:], cohesion_strength_per_area=4}, depth_capped);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
			{
				return;
			}
			change: destruction.Session_Change = destruction.session_changes(&f.session)[0];
			testing.expect_value(t, change.cut_status, destruction.Runtime_Cut_Status.No_Cut);
			testing.expect_value(t, change.fracture_chip, destruction.Fracture_Token{});
			testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, 0);
			testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		}

		collinear: [4]physics.Vector3 = {{-1, 0, 0}, {-0.5, 0, 0}, {0.5, 0, 0}, {1, 0, 0}};
		malformed: [1]destruction.Bond_Interface = {{vertices=collinear[:]}};
		if !testing.expect_value(t, destruction.session_set_bond_interfaces(&f.session, f.root, malformed[:]), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		rejection: destruction.Session_Change = destruction.session_changes(&f.session)[0];
		testing.expect_value(t, rejection.cut_status, destruction.Runtime_Cut_Status.Physical_Rejected);
		testing.expect_value(t, rejection.publication.state, destruction.Fracture_Job_State.Failed);
		testing.expect_value(t, rejection.publication.status, destruction.Fracture_Job_Status.Geometry_Rejected);
		testing.expect_value(t, rejection.clip_status, cooking.Convex_Clip_Status.Ambiguous_Cut);
		testing.expect_value(t, rejection.fracture_chip, destruction.Fracture_Token{});
		after, _ = physics.body_get(&f.world, body);
		testing.expect_value(t, after, before);
		object: ^destruction.Session_Object = session_test_identity_object(&f.session, f.root);
		testing.expect_value(t, object.cluster.instances[0].bond_health[0], f.asset.bonds[0].strength);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_set_bond_interfaces(&f.session, f.root, f.interfaces[:]), destruction.Session_Status.Ok);

		_, status = destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		planes = {};
		if !testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		change: destruction.Session_Change = destruction.session_changes(&f.session)[0];
		if !testing.expect_value(t, change.cut_status, destruction.Runtime_Cut_Status.Ok)
		{
			return;
		}
		chip: destruction.Fracture_Token = change.fracture_chip;
		chip_id: destruction.Chunk_ID = change.asset_revision.partition.chip;
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		all: [4]cooking.Convex_Clip_Plane = {
			{normal={1, 0, 0}, offset=10}, {normal={-1, 0, 0}, offset=10},
			{normal={0, 1, 0}, offset=10}, {normal={0, 0, 1}, offset=10},
		};
		_, status = destruction.session_submit_member_fracture(&f.session, chip,
			{chunk=chip_id, planes=all[:], cohesion_strength_per_area=4}, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		change = destruction.session_changes(&f.session)[0];
		testing.expect_value(t, change.cut_status, destruction.Runtime_Cut_Status.No_Cut);
		testing.expect_value(t, change.fracture_chip, destruction.Fracture_Token{});
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		member_fracture_test_rejects_coplanar_and_hierarchy(t, &f, limits);
	}
}

member_fracture_test_volume :: proc "contextless" (hull: ^physics.Convex_Hull) -> f64
{
	six_volume: f64;
	for face: int = 0; face < int(hull.face_start_indices.length); face += 1
	{
		start: int = int(hull.face_start_indices.memory[face]);
		end: int = int(hull.face_vertex_indices.length);
		if face + 1 < int(hull.face_start_indices.length)
		{
			end = int(hull.face_start_indices.memory[face + 1]);
		}
		first: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[start]));
		a: [3]f64 = {f64(first.x), f64(first.y), f64(first.z)};
		for index: int = start + 1; index + 1 < end; index += 1
		{
			second: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index]));
			third: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index + 1]));
			b: [3]f64 = {f64(second.x), f64(second.y), f64(second.z)};
			c: [3]f64 = {f64(third.x), f64(third.y), f64(third.z)};
			six_volume += cooking.convex_clip_dot64(a, cooking.convex_clip_cross64(b, c));
		}
	}
	return abs(six_volume) / 6;
}

member_fracture_test_precommit :: proc (
	t: ^testing.T, f: ^Revision_Lifecycle_Fixture, planes: []cooking.Convex_Clip_Plane, sites: []physics.Vector3,
) -> destruction.Session_Status
{
	body, _ := destruction.session_body(&f.session, f.root);
	before, _ := physics.body_get(&f.world, body);
	limits: destruction.Fracture_Limits = member_fracture_test_limits();
	request: destruction.Session_Member_Fracture = {chunk=1, planes=planes, interior_sites=sites, cohesion_strength_per_area=10};
	previous_sequence: u64 = f.session.sequence;
	for diameter in ([3]f32{-0.08, math.inf_f32(1), math.nan_f32()})
	{
		sequence, status := destruction.session_submit_member_fracture(&f.session, f.root, request, limits,
			minimum_fragment_diameter=diameter);
		if !testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument) ||
			!testing.expect_value(t, sequence, u64(0)) || !testing.expect_value(t, f.session.sequence, previous_sequence) ||
			!testing.expect_value(t, f.session.queued, 0)
		{
			return .Invalid_Argument;
		}
	}
	duplicates: [2]physics.Vector3 = {sites[0], sites[0]};
	invalid: destruction.Session_Member_Fracture = request;
	invalid.interior_sites = duplicates[:];
	_, status := destruction.session_submit_member_fracture(&f.session, f.root, invalid, limits);
	if !testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument) || !testing.expect_value(t, f.session.queued, 0)
	{
		return .Invalid_Argument;
	}
	duplicates[1] = {math.nan_f32(), 0, 0};
	_, status = destruction.session_submit_member_fracture(&f.session, f.root, invalid, limits);
	if !testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument) || !testing.expect_value(t, f.session.queued, 0)
	{
		return .Invalid_Argument;
	}
	miss: [4]cooking.Convex_Clip_Plane = {planes[0], planes[1], planes[2], planes[3]};
	miss[0].offset = -4;
	invalid.planes, invalid.interior_sites = miss[:], sites;
	_, status = destruction.session_submit_member_fracture(&f.session, f.root, invalid, limits, minimum_fragment_diameter=0.08);
	if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
	{
		return .Invalid_Argument;
	}
	rejected: destruction.Session_Change = destruction.session_changes(&f.session)[0];
	if !testing.expect_value(t, rejected.cut_status, destruction.Runtime_Cut_Status.No_Cut) ||
		!testing.expect(t, rejected.material_limited == .Missing) ||
		!testing.expect_value(t, len(rejected.fracture_chips), 0) ||
		!testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
	{
		return .Invalid_Argument;
	}
	// the wholly containing envelope queues the first site split. only a later
	// split crosses the second request's two-fragment budget
	for expected in ([2]destruction.Runtime_Cut_Status{.Cancelled, .Capacity_Missing})
	{
		if expected == .Capacity_Missing
		{
			limits.fragments = 2;
		}
		_, status = destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return status;
		}
		if expected == .Cancelled && !testing.expect_value(t, destruction.session_cancel(&f.session, f.root), destruction.Session_Status.Ok)
		{
			return .Invalid_Argument;
		}
		if !testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
		{
			return .Invalid_Argument;
		}
		if expected == .Capacity_Missing
		{
			revision: ^destruction.Session_Revision = session_test_identity_object(&f.session, f.root).revision.memory;
			if !testing.expect_value(t, revision.job_count, 1) ||
				!testing.expect_value(t, revision.jobs.memory[0].job.result.kind, cooking.Cooked_Cut_Kind.Complete)
			{
				return .Invalid_Argument;
			}
		}
		_, status = destruction.session_commit(&f.session, 1);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return .Invalid_Argument;
		}
		change: destruction.Session_Change = destruction.session_changes(&f.session)[0];
		if !testing.expect_value(t, change.cut_status, expected) ||
			!testing.expect(t, change.material_limited == .Missing) ||
			!testing.expect(t, len(change.children) == 0 && len(change.fracture_chips) == 0 && change.asset_revision == nil)
		{
			return .Invalid_Argument;
		}
		if !testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
		{
			return .Invalid_Argument;
		}
		after, _ := physics.body_get(&f.world, body);
		retained, _ := destruction.session_component_view(&f.session, f.root);
		if !testing.expect_value(t, before, after) || !testing.expect_value(t, retained.bond_health[0], f32(6)) ||
			!testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, 0)
		{
			return .Invalid_Argument;
		}
	}
	return .Ok;
}

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_member_fracture_irregular_partition_preserves_material :: proc (t: ^testing.T)
	{
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, anchor=.World), destruction.Session_Status.Ok)
		{
			return;
		}
		damage: [1]destruction.Session_Damage = {{bond=0, amount=2}};
		_, status := destruction.session_submit_damage(&f.session, f.root, damage[:]);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		all: [4]cooking.Convex_Clip_Plane = {
			{normal={1, 0, 0}, offset=10}, {normal={-1, 0, 0}, offset=10},
			{normal={0, 1, 0}, offset=10}, {normal={0, 0, -1}, offset=10},
		};
		sites: [6]physics.Vector3 = {
			{-0.27, -0.12, 1.85}, {0.28, -0.11, 1.82}, {0.09, 0.23, 1.62}, {-0.15, 0.26, 1.52},
			{0.90, 0.85, 1.85}, {0, 0, 2.5},
		};
		if !testing.expect_value(t, member_fracture_test_precommit(t, &f, all[:], sites[:4]), destruction.Session_Status.Ok)
		{
			return;
		}
		planes: [9]cooking.Convex_Clip_Plane = {
			{normal={1, 0, -0.30}, offset=0.03}, {normal={0.55, 0.85, -0.20}, offset=0.23},
			{normal={-0.56, 0.82, -0.25}, offset=0.09}, {normal={-1, -0.12, -0.20}, offset=0.24},
			{normal={-0.40, -0.93, -0.20}, offset=0.16}, {normal={0.62, -0.80, -0.27}, offset=0.08},
			{normal={0.36, 0.17, -1}, offset=-1.21}, {normal={-0.42, -0.14, -1}, offset=-1.16},
			{normal={0, 0, 1}, offset=2.70},
		};
		limits: destruction.Fracture_Limits = member_fracture_test_limits();
		limits.fragments = 24;
		_, status = destruction.session_submit_member_fracture(&f.session, f.root,
			{chunk=1, planes=planes[:], interior_sites=sites[:], plane_id=73, cohesion_strength_per_area=10}, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		planes, sites = {}, {};
		if !testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		change: destruction.Session_Change = destruction.session_changes(&f.session)[0];
		if !testing.expectf(t, change.cut_status == .Ok, "cut=%v clip=%v cook=%v bond=%v asset=%v", change.cut_status,
			change.clip_status, change.cook_rejection, change.bond_status, change.asset_update_status) ||
			!testing.expect_value(t, len(change.fracture_chips), 4) || !testing.expect_value(t, len(change.children), 5) ||
			!testing.expect_value(t, change.fracture_chip, destruction.Fracture_Token{})
		{
			return;
		}
		revision: ^destruction.Asset_Revision = change.asset_revision;
		volume: f64;
		mass: f32;
		for chunk, id in revision.asset.chunks
		{
			if revision.chunk_parents[id] == 1
			{
				volume += member_fracture_test_volume(&revision.asset.shape_slots[int(chunk.shape_slot)].hull);
				mass += chunk.mass;
			}
		}
		testing.expect(t, abs(volume - 8) < 1e-5 && abs(mass - 1) < 1e-5);
		for token, index in change.fracture_chips
		{
			view, resolve := destruction.session_component_view(&f.session, token);
			if !testing.expect_value(t, resolve, destruction.Session_Status.Ok) || !testing.expect_value(t, len(view.geometry.members), 1)
			{
				return;
			}
			chunk: destruction.Chunk_ID = view.geometry.members[0];
			state, _ := physics.body_get(&f.world, view.body);
			testing.expect(t, state.local_inertia.inverse_mass > 0);
			testing.expect_value(t, chunk, revision.partition.chips[index]);
			for bond in revision.asset.bonds
			{
				testing.expect(t, bond.a != chunk && bond.b != chunk);
			}
		}
		for child in change.children
		{
			view, _ := destruction.session_component_view(&f.session, child);
			state, _ := physics.body_get(&f.world, view.body);
			if state.local_inertia.inverse_mass != 0
			{
				continue;
			}
			testing.expect(t, len(view.geometry.members) > 4);
			inherited_health, inherited_area: f32;
			for parent, id in revision.bond_parents
			{
				if parent == 0
				{
					inherited_health += view.bond_health[id];
					inherited_area += revision.asset.bonds[id].area;
				}
			}
			testing.expect(t, abs(inherited_health - 6) < 2e-5 && abs(inherited_area - 4) < 2e-5);
		}
		filter: physics.Query_Filter = physics.query_filter_mobility(physics.COLLIDABLE_KINEMATIC);
		left, left_status := physics.ray_cast_closest(&f.world, physics.ray({-0.27, 0, 3}, {0, 0, -1}, 4), filter);
		right, right_status := physics.ray_cast_closest(&f.world, physics.ray({0.35, 0, 3}, {0, 0, -1}, 4), filter);
		edge, edge_status := physics.ray_cast_closest(&f.world, physics.ray({0.88, 0, 3}, {0, 0, -1}, 4), filter);
		testing.expect(t, left_status == .Ok && right_status == .Ok && edge_status == .Ok && abs(edge.t - 1) < 1e-5);
		testing.expect(t, left.t > edge.t + 0.5 && right.t > edge.t + 0.5 && abs(left.t - right.t) > 0.03);
		testing.expect(t, left.normal.x > 0.2 && right.normal.x < -0.2);
		directions: [3]physics.Vector3 = {{1, 0, 0}, {-0.5, 0.86, 0}, {-0.4, -0.91, 0}};
		for direction in directions
		{
			rim, hit_status := physics.ray_cast_closest(&f.world, physics.ray({0, 0, 1.9}, direction, 2), filter);
			testing.expectf(t, hit_status == .Ok && rim.t > 0.35 && rim.t < 0.85 &&
				entasis_math.vector3_dot(rim.normal, direction) < -0.72, "rim direction=%v hit=%v status=%v", direction, rim, hit_status);
		}
		token: destruction.Fracture_Token = change.fracture_chips[0];
		if !testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		loose, _ := destruction.session_geometry(&f.session, token);
		selected: destruction.Chunk_ID = loose.members[0];
		near: [3]physics.Vector3 = numerical_history_sites(loose, selected, {normal={1, 0, 0}});
		for count in ([2]int{1, 3})
		{
			_, status = destruction.session_submit_member_fracture(&f.session, token,
				{chunk=selected, planes=all[:], interior_sites=near[:count], cohesion_strength_per_area=10}, limits);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
			{
				return;
			}
			whole: destruction.Session_Change = destruction.session_changes(&f.session)[0];
			if count == 1
			{
				testing.expect_value(t, whole.cut_status, destruction.Runtime_Cut_Status.No_Cut);
				testing.expect_value(t, len(whole.fracture_chips), 0);
			}
			else
			{
				testing.expect_value(t, whole.cut_status, destruction.Runtime_Cut_Status.Ok);
				testing.expect_value(t, len(whole.fracture_chips), count);
				testing.expect_value(t, len(whole.children), count);
			}
			testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		}
	}
}
