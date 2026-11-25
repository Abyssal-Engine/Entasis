package destruction_tests

import "core:math"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Asset_Update_Test_Workspace :: struct
{
	chunks: [8]destruction.Chunk,
	bonds: [12]destruction.Bond,
	slots: [9]^cooking.Cooked_Hull,
	chunk_parents: [8]destruction.Chunk_ID,
	bond_parents: [12]destruction.Bond_ID,
}

asset_update_test_workspace :: proc "contextless" (w: ^Asset_Update_Test_Workspace) -> destruction.Asset_Revision_Workspace
{
	return {chunks=w.chunks[:], bonds=w.bonds[:], shape_slots=w.slots[:], chunk_parents=w.chunk_parents[:], bond_parents=w.bond_parents[:]};
}

asset_update_test_limits :: proc "contextless" () -> destruction.Asset_Revision_Limits
{
	return {chunks=100000, bonds=100000, shape_slots=100000, live_bytes=1 << 34};
}

Asset_Update_Test_Fixture :: struct
{
	source: Asset_Test_Fixture,
	asset: destruction.Asset,
	view: destruction.Asset_Cut_View,
	bounds: [1]destruction.Asset_Cut_Bounds,
	worker: destruction.Fracture_Worker,
	jobs: [2]destruction.Fracture_Job,
	publications: [2]destruction.Fracture_Publication,
	cuts: [1]destruction.Asset_Chunk_Cut,
	replacements: [2]destruction.Bond,
	edits: [2]destruction.Asset_Bond_Edit,
}

asset_update_test_fixture_init :: proc (
	t: ^testing.T, f: ^Asset_Update_Test_Fixture,
	pose: physics.Rigid_Pose = {orientation={w=1}}, anchor: destruction.Chunk_Anchor = .Free,
)
{
	testing.expect_value(t, asset_test_fixture_init(&f.source), physics.Status.Ok);
	chunks: [3]destruction.Chunk = {asset_test_chunk(), asset_test_chunk(), asset_test_chunk()};
	chunks[0].local_pose.position.x = -4;
	chunks[1].local_pose = pose;
	chunks[1].anchor = anchor;
	chunks[2].local_pose.position.x = 4;
	bonds: [2]destruction.Bond = {asset_test_bond(0, 1), asset_test_bond(1, 2)};
	status: destruction.Asset_Status;
	f.asset, status = destruction.asset_create(&f.source.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=f.source.slots[:]});
	testing.expect_value(t, status, destruction.Asset_Status.Ok);
	request: destruction.Fracture_Request = jobs_test_request();
	request.mass = 1;
	view_status: destruction.Asset_Update_Status;
	f.view, view_status = destruction.asset_cut_view_prepare(&f.asset, request.token, f.bounds[:]);
	testing.expect_value(t, view_status, destruction.Asset_Update_Status.Ok);
	testing.expect_value(t, destruction.fracture_worker_init(&f.worker, context.allocator, 2, 1 << 32, 128), physics.Status.Ok);
	testing.expect_value(t, destruction.fracture_job_prepare(&f.worker, &f.jobs[0], &f.source.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
	job_status: destruction.Fracture_Job_Status;
	operations: u32;
	job_status, operations = destruction.fracture_job_advance(&f.jobs[0], 4);
	testing.expect_value(t, job_status, destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, operations, u32(4));
	tokens: [1]destruction.Fracture_Token = {request.token};
	collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(f.jobs[:1], tokens[:], 0, f.publications[:1], 1);
	testing.expect_value(t, collection.count, 1);
	f.cuts[0] = {chunk=1, publication=f.publications[0]};
	if anchor == .World
	{
		f.cuts[0].anchors = {.Free, .World};
	}
	f.replacements = bonds;
	f.replacements[0].b = 3;
	f.edits[0] = {bond=0, replacements=f.replacements[:1]};
	f.edits[1] = {bond=1, replacements=f.replacements[1:]};
}

asset_update_test_fixture_destroy :: proc (t: ^testing.T, f: ^Asset_Update_Test_Fixture)
{
	for &job in f.jobs
	{
		if job.worker != nil
		{
			testing.expect_value(t, destruction.fracture_job_release(&job), destruction.Fracture_Job_Status.Ok);
		}
	}
	testing.expect_value(t, destruction.fracture_worker_destroy(&f.worker), physics.Status.Ok);
	if f.asset.state == .Ready
	{
		testing.expect_value(t, destruction.asset_destroy(&f.asset), destruction.Asset_Status.Ok);
	}
	asset_test_fixture_destroy(&f.source);
}

asset_update_test_create :: proc (
	f: ^Asset_Update_Test_Fixture, w: ^Asset_Update_Test_Workspace,
	ctx: ^cooking.Cooking_Context, limits: destruction.Asset_Revision_Limits = {chunks=100000, bonds=100000, shape_slots=100000, live_bytes=1 << 34},
) -> (destruction.Asset_Revision, destruction.Asset_Update_Status)
{
	next: destruction.Fracture_Token = f.view.token;
	next.revision += 1;
	return destruction.asset_revision_create(ctx, f.view, f.view.token, next, f.cuts[:], f.edits[:], limits, asset_update_test_workspace(w));
}

// compare mass, center, tensor and support before and after the revision

asset_update_test_physical :: proc (t: ^testing.T, before, after: ^destruction.Asset)
{
	mass: [2]f64;
	first: [2][3]f64;
	assets: [2]^destruction.Asset = {before, after};
	for asset, side in assets
	{
		for child in asset.chunks
		{
			mass[side] += f64(child.mass);
			first[side] += [3]f64{f64(child.local_pose.position.x), f64(child.local_pose.position.y), f64(child.local_pose.position.z)} * f64(child.mass);
		}
	}
	testing.expect(t, abs(mass[0] - mass[1]) <= mass[0] * 1e-6);
	for axis: int = 0; axis < 3; axis += 1
	{
		testing.expect(t, abs(first[0][axis] - first[1][axis]) < 2e-5);
	}
	// native mass columns must conserve the complete tensor about the same
	// asset origin, including off-diagonal parallel-axis terms
	tensors: [2][3][3]f64;
	for asset, side in assets
	{
		backing: [8]physics.Compound_Mass_Child;
		prepared: destruction.Split_Mass_Data;
		status: destruction.Split_Status;
		prepared, status = destruction.split_mass_prepare(asset, backing[:]);
		testing.expect_value(t, status, destruction.Split_Status.Ok);
		for child in prepared.children
		{
			p: [3]f64 = {f64(child.local_position.x), f64(child.local_position.y), f64(child.local_position.z)};
			tensor: Split_Test_Matrix = split_test_matrix(child.inertia_tensor);
			dot: f64 = p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
			for row: int = 0; row < 3; row += 1
			{
				for column: int = 0; column < 3; column += 1
				{
					tensors[side][row][column] += tensor[row][column] - f64(child.mass) * p[row] * p[column];
					if row == column
					{
						tensors[side][row][column] += f64(child.mass) * dot;
					}
				}
			}
		}
	}
	for row: int = 0; row < 3; row += 1
	{
		for column: int = 0; column < 3; column += 1
		{
			testing.expect(t, abs(tensors[0][row][column] - tensors[1][row][column]) <= 2e-5 * max(1, abs(tensors[0][row][column])));
		}
	}
	for direction: int = 0; direction < 50; direction += 1
	{
		n: [3]f64 = {math.cos(f64(direction)), math.sin(f64(direction)), math.cos(f64(direction) * 0.37)};
		support: [2]f64 = {-math.F64_MAX, -math.F64_MAX};
		for asset, side in assets
		{
			for child in asset.chunks
			{
				hull: ^simulation.Convex_Hull = &asset.shape_slots[int(child.shape_slot)].hull;
				for point: int = 0; point < int(hull.point_count); point += 1
				{
					p: [3]f64 = asset_update_test_rotate(child.local_pose.orientation, simulation.convex_hull_get_point(hull, point)) +
						[3]f64{f64(child.local_pose.position.x), f64(child.local_pose.position.y), f64(child.local_pose.position.z)};
					support[side] = max(support[side], n[0] * p[0] + n[1] * p[1] + n[2] * p[2]);
				}
			}
		}
		testing.expect(t, abs(support[0] - support[1]) < 3e-5);
	}
}

@(test)
immutable_revision_preserves_untouched_children_and_explicit_bonds :: proc (t: ^testing.T)
{
	for orientation: int = 0; orientation < 8; orientation += 1
	{
		f: Asset_Update_Test_Fixture;
		angle: f64 = f64(orientation) * 0.1;
		pose: physics.Rigid_Pose = physics.pose({0, 3, 1});
		pose.orientation = {x=f32(math.sin(angle)), w=f32(math.cos(angle))};
		asset_update_test_fixture_init(t, &f, pose);
		w: Asset_Update_Test_Workspace;
		revision: destruction.Asset_Revision;
		status: destruction.Asset_Update_Status;
		revision, status = asset_update_test_create(&f, &w, &f.source.ctx);
		if testing.expect_value(t, status, destruction.Asset_Update_Status.Ok)
		{
			testing.expect_value(t, len(revision.asset.chunks), 4);
			testing.expect_value(t, len(revision.asset.shape_slots), 3);
			testing.expect_value(t, revision.inherited_shape_slots, 1);
			testing.expect_value(t, revision.asset.shape_slots[0], &f.source.hull);
			testing.expect_value(t, revision.asset.shape_slots[1], &f.jobs[0].result.front.cooked);
			testing.expect_value(t, revision.asset.shape_slots[2], &f.jobs[0].result.back.cooked);
			testing.expect_value(t, revision.asset.chunks[0], f.asset.chunks[0]);
			testing.expect_value(t, revision.asset.chunks[2], f.asset.chunks[2]);
			testing.expect_value(t, revision.asset.chunks[1].local_pose.orientation, f.asset.chunks[1].local_pose.orientation);
			testing.expect_value(t, revision.asset.bonds[0].a, destruction.Chunk_ID(0));
			testing.expect_value(t, revision.asset.bonds[0].b, destruction.Chunk_ID(3));
			testing.expect_value(t, revision.asset.bonds[1].a, destruction.Chunk_ID(1));
			testing.expect_value(t, revision.asset.bonds[1].b, destruction.Chunk_ID(2));
			testing.expect_value(t, revision.chunk_parents[3], destruction.Chunk_ID(1));
			testing.expect_value(t, revision.cuts[0].source, destruction.Chunk_ID(1));
			testing.expect_value(t, revision.cuts[0].back, destruction.Chunk_ID(3));
			testing.expect_value(t, revision.cuts[0].plane_id, f.jobs[0].request.plane_id);
			testing.expect_value(t, revision.cuts[0].sequence, f.jobs[0].request.sequence);
			testing.expect_value(t, revision.bond_parents[1], destruction.Bond_ID(1));
			asset_update_test_physical(t, &f.asset, &revision.asset);
			// these revisions own metadata, not worker/native geometry copies
			testing.expect_value(t, f.worker.ctx.live_assets, 4);
			testing.expect_value(t, destruction.asset_destroy(&f.asset), destruction.Asset_Status.Ok);
			w = {};
			f.edits = {};
			testing.expect_value(t, len(destruction.asset_neighbors(&revision.asset, 3)), 1);
			testing.expect_value(t, revision.chunk_parents[3], destruction.Chunk_ID(1));
			testing.expect_value(t, cooking.cooked_hull_validate(revision.asset.shape_slots[1]), physics.Status.Ok);
			testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
		}
		asset_update_test_fixture_destroy(t, &f);
	}
}

@(test)
repeated_compound_revision_retains_old_readers_and_slot_prefix :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	w: Asset_Update_Test_Workspace;
	first, second: destruction.Asset_Revision;
	status: destruction.Asset_Update_Status;
	first, status = asset_update_test_create(&f, &w, &f.source.ctx);
	if !testing.expect_value(t, status, destruction.Asset_Update_Status.Ok)
	{
		return;
	}
	defer destruction.asset_revision_destroy(&first);
	bounds: [3]destruction.Asset_Cut_Bounds;
	view: destruction.Asset_Cut_View;
	view, status = destruction.asset_cut_view_prepare(&first.asset, first.token, bounds[:]);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	request: destruction.Fracture_Request = jobs_test_request(101);
	request.token = first.token;
	request.mass = first.asset.chunks[1].mass;
	request.plane.normal = {0, 1, 0};
	request.source_depth = 1;
	testing.expect_value(t, destruction.fracture_job_prepare(&f.worker, &f.jobs[1], first.asset.shape_slots[1], request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
	job_status: destruction.Fracture_Job_Status;
	job_status, _ = destruction.fracture_job_advance(&f.jobs[1], 4);
	testing.expect_value(t, job_status, destruction.Fracture_Job_Status.Ok);
	tokens: [1]destruction.Fracture_Token = {first.token};
	collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(f.jobs[1:], tokens[:], 0, f.publications[1:], 1);
	testing.expect_value(t, collection.count, 1);
	cuts: [1]destruction.Asset_Chunk_Cut = {{chunk=1, publication=f.publications[1]}};
	// bond 0 is unrelated after the first split and must remain bit-identical
	replacement: [2]destruction.Bond = {first.asset.bonds[1], first.asset.bonds[1]};
	replacement[0].area = 1;
	replacement[1].area = 1;
	replacement[1].a = 4;
	edits: [1]destruction.Asset_Bond_Edit = {{bond=1, replacements=replacement[:]}};
	next: destruction.Fracture_Token = first.token;
	next.revision += 1;
	second, status = destruction.asset_revision_create(&f.source.ctx, view, view.token, next, cuts[:], edits[:], asset_update_test_limits(), asset_update_test_workspace(&w));
	if !testing.expect_value(t, status, destruction.Asset_Update_Status.Ok)
	{
		return;
	}
	defer destruction.asset_revision_destroy(&second);
	testing.expect_value(t, second.asset.bonds[0], first.asset.bonds[0]);
	for slot: int = 0; slot < 3; slot += 1
	{
		testing.expect_value(t, second.asset.shape_slots[slot], first.asset.shape_slots[slot]);
	}
	for id in ([3]int{0, 2, 3})
	{
		testing.expect_value(t, second.asset.chunks[id], first.asset.chunks[id]);
	}
	testing.expect(t, math.abs(second.asset.chunks[1].local_pose.position.x - f32(0.5)) < 1e-6);
	testing.expect(t, math.abs(second.asset.chunks[1].local_pose.position.y - f32(0.5)) < 1e-6);
	testing.expect(t, math.abs(second.asset.chunks[1].local_pose.position.z) < 1e-6);
	testing.expect(t, math.abs(second.asset.chunks[4].local_pose.position.x - f32(0.5)) < 1e-6);
	testing.expect(t, math.abs(second.asset.chunks[4].local_pose.position.y - f32(-0.5)) < 1e-6);
	testing.expect(t, math.abs(second.asset.chunks[4].local_pose.position.z) < 1e-6);
	testing.expect(t, math.abs(first.asset.chunks[1].local_pose.position.x - f32(0.5)) < 1e-6);
	testing.expect(t, math.abs(first.asset.chunks[1].local_pose.position.y - f32(0)) < 1e-6);
	testing.expect(t, math.abs(first.asset.chunks[1].local_pose.position.z) < 1e-6);
	testing.expect_value(t, len(second.asset.bonds), 3);
	testing.expect_value(t, second.bond_parents[1], destruction.Bond_ID(1));
	testing.expect_value(t, second.bond_parents[2], destruction.Bond_ID(1));
	asset_update_test_physical(t, &first.asset, &second.asset);
}

@(test)
revision_rejects_implicit_bonds_stale_tokens_and_incompatible_cuts :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	for variant: int = 0; variant < 23; variant += 1
	{
		w: Asset_Update_Test_Workspace;
		cuts: [1]destruction.Asset_Chunk_Cut = f.cuts;
		replacement: [3]destruction.Bond = {f.replacements[0], f.replacements[1], f.replacements[1]};
		edits: [2]destruction.Asset_Bond_Edit = {{bond=0, replacements=replacement[:1]}, {bond=1, replacements=replacement[1:2]}};
		edit_slice: []destruction.Asset_Bond_Edit = edits[:];
		current, next: destruction.Fracture_Token = f.view.token, f.view.token;
		next.revision += 1;
		expected: destruction.Asset_Update_Status = .Invalid_Bond_Map;
		saved_mass: f32 = f.jobs[0].request.mass;
		saved_point: i32 = f.jobs[0].snapshot.point_count;
		switch variant
		{
			case 0:
				edit_slice = edits[:1];
			case 1:
				edit_slice = nil;
			case 2:
				edits[1].bond = 0;
			case 3:
				edits[1].bond = 2;
			case 4:
				edits[0].bond = -1;
			case 5:
				replacement[0].a = 2;
			case 6:
				replacement[0].b = 2;
			case 7:
				replacement[0].b = 4;
			case 8:
				replacement[0].a = -1;
			case 9:
				replacement[0].area = 2.1;
			case 10:
				replacement[0].area = -1;
			case 11:
				replacement[0].normal = {};
			case 12:
				replacement[0].strength = 0;
			case 13:
				edits[1].replacements = replacement[1:];
			case 14:
				current.object += 1;
				expected = .Stale;
			case 15:
				next.generation += 1;
				expected = .Stale;
			case 16:
				next.revision += 1;
				expected = .Stale;
			case 17:
				cuts[0].chunk = -1;
				expected = .Invalid_Cut;
			case 18:
				cuts[0].chunk = 3;
				expected = .Invalid_Cut;
			case 19:
				cuts[0].publication.token.revision += 1;
				expected = .Invalid_Cut;
			case 20:
				f.jobs[0].request.mass = 2;
				expected = .Invalid_Cut;
			case 21:
				f.jobs[0].snapshot.point_count -= 1;
				expected = .Invalid_Cut;
			case 22:
				cuts[0].anchors[0] = .World;
				expected = .Invalid_Cut;
		}
		revision: destruction.Asset_Revision;
		status: destruction.Asset_Update_Status;
		revision, status = destruction.asset_revision_create(&f.source.ctx, f.view, current, next, cuts[:], edit_slice,
			asset_update_test_limits(), asset_update_test_workspace(&w));
		testing.expectf(t, status == expected, "variant=%d status=%v expected=%v", variant, status, expected);
		testing.expect_value(t, revision.owner, nil);
		testing.expect_value(t, f.asset.bonds[0].b, destruction.Chunk_ID(1));
		testing.expect_value(t, f.asset.chunks[1].shape_slot, i32(0));
		testing.expect_value(t, f.source.ctx.live_assets, 2);
		f.jobs[0].request.mass = saved_mass;
		f.jobs[0].snapshot.point_count = saved_point;
	}
	// detachment is explicit, not a guessed endpoint. both halves then have no bond
	edits: [2]destruction.Asset_Bond_Edit = {{bond=0}, {bond=1}};
	w: Asset_Update_Test_Workspace;
	next: destruction.Fracture_Token = f.view.token;
	next.revision += 1;
	revision: destruction.Asset_Revision;
	status: destruction.Asset_Update_Status;
	revision, status = destruction.asset_revision_create(&f.source.ctx, f.view, f.view.token, next, f.cuts[:], edits[:],
		asset_update_test_limits(), asset_update_test_workspace(&w));
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	testing.expect_value(t, len(revision.asset.bonds), 0);
	testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
}

@(test)
revision_multiple_child_cuts_keep_bond_provenance_and_mass :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	// all child frames share y=0 and identity rotation, so the same immutable
	// cooked pair legitimately instantiates at three different source positions
	testing.expect_value(t, destruction.fracture_job_release(&f.jobs[0]), destruction.Fracture_Job_Status.Ok);
	request: destruction.Fracture_Request = jobs_test_request();
	request.mass = 1;
	request.plane.normal = {0, 1, 0};
	testing.expect_value(t, destruction.fracture_job_prepare(&f.worker, &f.jobs[0], &f.source.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
	status: destruction.Fracture_Job_Status;
	status, _ = destruction.fracture_job_advance(&f.jobs[0], 4);
	testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
	tokens: [1]destruction.Fracture_Token = {request.token};
	collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(f.jobs[:1], tokens[:], 0, f.publications[:1], 1);
	testing.expect_value(t, collection.count, 1);
	cuts: [3]destruction.Asset_Chunk_Cut;
	for &cut, index in cuts
	{
		cut = {chunk=destruction.Chunk_ID(index), publication=f.publications[0]};
	}
	bonds: [4]destruction.Bond = {f.asset.bonds[0], f.asset.bonds[0], f.asset.bonds[1], f.asset.bonds[1]};
	for &bond in bonds
	{
		bond.area = 1;
	}
	bonds[1].a = 3;
	bonds[1].b = 4;
	bonds[3].a = 4;
	bonds[3].b = 5;
	edits: [2]destruction.Asset_Bond_Edit = {{bond=0, replacements=bonds[:2]}, {bond=1, replacements=bonds[2:]}};
	w: Asset_Update_Test_Workspace;
	next: destruction.Fracture_Token = f.view.token;
	next.revision += 1;
	revision: destruction.Asset_Revision;
	update: destruction.Asset_Update_Status;
	revision, update = destruction.asset_revision_create(&f.source.ctx, f.view, f.view.token, next, cuts[:], edits[:], asset_update_test_limits(), asset_update_test_workspace(&w));
	if !testing.expect_value(t, update, destruction.Asset_Update_Status.Ok)
	{
		return;
	}
	defer destruction.asset_revision_destroy(&revision);
	testing.expect_value(t, len(revision.asset.chunks), 6);
	testing.expect_value(t, len(revision.asset.shape_slots), 7);
	testing.expect_value(t, len(revision.asset.bonds), 4);
	for index: int = 0; index < 3; index += 1
	{
		testing.expect_value(t, revision.chunk_parents[index], destruction.Chunk_ID(index));
		testing.expect_value(t, revision.chunk_parents[index + 3], destruction.Chunk_ID(index));
		testing.expect_value(t, revision.asset.shape_slots[index * 2 + 1], &f.jobs[0].result.front.cooked);
		testing.expect_value(t, revision.asset.shape_slots[index * 2 + 2], &f.jobs[0].result.back.cooked);
	}
	for index: int = 0; index < 4; index += 1
	{
		testing.expect_value(t, revision.bond_parents[index], destruction.Bond_ID(index / 2));
	}
	asset_update_test_physical(t, &f.asset, &revision.asset);
}


@(test)
revision_rejects_unplanned_hierarchy_and_changed_job_snapshots :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	chunks: [2]destruction.Chunk = {asset_test_chunk(destruction.CHUNK_ID_NONE, .None), asset_test_chunk(0)};
	hierarchy: destruction.Asset;
	asset_status: destruction.Asset_Status;
	hierarchy, asset_status = destruction.asset_create(&f.source.ctx, {chunks=chunks[:], shape_slots=f.source.slots[:]});
	testing.expect_value(t, asset_status, destruction.Asset_Status.Ok);
	view: destruction.Asset_Cut_View;
	bounds: [1]destruction.Asset_Cut_Bounds;
	status: destruction.Asset_Update_Status;
	view, status = destruction.asset_cut_view_prepare(&hierarchy, f.view.token, bounds[:]);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	w: Asset_Update_Test_Workspace;
	next: destruction.Fracture_Token = f.view.token;
	next.revision += 1;
	revision: destruction.Asset_Revision;
	revision, status = destruction.asset_revision_create(&f.source.ctx, view, view.token, next, f.cuts[:], nil,
		asset_update_test_limits(), asset_update_test_workspace(&w));
	testing.expect_value(t, status, destruction.Asset_Update_Status.Unsupported_Hierarchy);
	testing.expect_value(t, revision.owner, nil);
	testing.expect_value(t, destruction.asset_destroy(&hierarchy), destruction.Asset_Status.Ok);
	for variant: int = 0; variant < 4; variant += 1
	{
		job: ^destruction.Fracture_Job = &f.jobs[0];
		saved_start: i32 = job.snapshot.face_start_indices.memory[1];
		saved_index: i32 = job.snapshot.face_vertex_indices.memory[0];
		saved_plane: simulation.Hull_Bounding_Plane_Bundle = job.snapshot.bounding_planes.memory[0];
		switch variant
		{
			case 0:
				job.snapshot.face_start_indices.memory[1] += 1;
			case 1:
				job.snapshot.face_vertex_indices.memory[0] = (saved_index + 1) % job.snapshot.point_count;
			case 2:
				job.snapshot.bounding_planes.memory[0].offset += 1;
			case 3:
				destruction.fracture_job_request_cancel(job);
		}
		revision, status = asset_update_test_create(&f, &w, &f.source.ctx);
		testing.expect_value(t, status, destruction.Asset_Update_Status.Invalid_Cut);
		testing.expect_value(t, revision.owner, nil);
		testing.expect_value(t, f.source.ctx.live_assets, 2);
		job.snapshot.face_start_indices.memory[1] = saved_start;
		job.snapshot.face_vertex_indices.memory[0] = saved_index;
		job.snapshot.bounding_planes.memory[0] = saved_plane;
		job.cancel_requested = 0;
	}
	revision, status = asset_update_test_create(&f, &w, &f.source.ctx);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
}
