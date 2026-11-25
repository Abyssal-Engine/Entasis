package destruction_tests

import "core:mem"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

@(test)
revision_limits_are_atomic_and_include_simultaneously_live_storage :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	w: Asset_Update_Test_Workspace;
	revision: destruction.Asset_Revision;
	status: destruction.Asset_Update_Status;
	revision, status = asset_update_test_create(&f, &w, &f.source.ctx);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	bytes: u64 = revision.admitted_live_bytes;
	testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
	for variant: int = 0; variant < 12; variant += 1
	{
		limits: destruction.Asset_Revision_Limits = {chunks=100000, bonds=100000, shape_slots=100000, live_bytes=1 << 34};
		workspace: destruction.Asset_Revision_Workspace = asset_update_test_workspace(&w);
		switch variant
		{
			case 0:
				limits.chunks = 3;
			case 1:
				limits.bonds = 1;
			case 2:
				limits.shape_slots = 2;
			case 3:
				limits.live_bytes = bytes - 1;
			case 4:
				limits.live_bytes = bytes;
				limits.other_live_bytes = 1;
			case 5:
				limits.other_live_bytes = max(u64);
			case 6:
				workspace.chunks = workspace.chunks[:3];
			case 7:
				workspace.bonds = workspace.bonds[:1];
			case 8:
				workspace.shape_slots = workspace.shape_slots[:2];
			case 9:
				workspace.chunk_parents = workspace.chunk_parents[:3];
			case 10:
				workspace.bond_parents = workspace.bond_parents[:1];
			case 11:
				limits.chunks = -1;
		}
		next: destruction.Fracture_Token = f.view.token;
		next.revision += 1;
		revision, status = destruction.asset_revision_create(&f.source.ctx, f.view, f.view.token, next, f.cuts[:], f.edits[:], limits, workspace);
		testing.expectf(t, status == .Capacity_Missing, "variant=%d status=%v", variant, status);
		testing.expect_value(t, revision.owner, nil);
		testing.expect_value(t, f.source.ctx.live_assets, 2);
	}
	limits: destruction.Asset_Revision_Limits = {chunks=100000, bonds=100000, shape_slots=100000, live_bytes=1 << 34};
	limits.live_bytes = bytes;
	revision, status = asset_update_test_create(&f, &w, &f.source.ctx, limits);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	testing.expect_value(t, revision.admitted_live_bytes, bytes);
	testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
}

@(test)
revision_allocation_failures_and_warm_reuse_keep_exact_owners :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	requests: int;
	for failure: int = 0; failure <= requests; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		ctx: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, {procedure=asset_test_allocator, data=&probe}, 128, 1), physics.Status.Ok);
		probe.requests = 0;
		probe.fail_at = failure;
		w: Asset_Update_Test_Workspace;
		revision: destruction.Asset_Revision;
		status: destruction.Asset_Update_Status;
		revision, status = asset_update_test_create(&f, &w, &ctx);
		if failure == 0
		{
			requests = probe.requests;
			testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
			testing.expect_value(t, ctx.live_assets, 2);
			testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
			probe.requests = 0;
			probe.fail_at = 1;
			for cycle: int = 0; cycle < 64; cycle += 1
			{
				revision, status = asset_update_test_create(&f, &w, &ctx);
				testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
				testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
			}
			testing.expect_value(t, probe.requests, 0);
		}
		else
		{
			testing.expect_value(t, status, destruction.Asset_Update_Status.Capacity_Missing);
			testing.expect_value(t, ctx.live_assets, 0);
			testing.expect_value(t, revision.owner, nil);
			probe.fail_at = 0;
			revision, status = asset_update_test_create(&f, &w, &ctx);
			testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
			testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
		}
		testing.expect_value(t, f.source.ctx.live_assets, 2);
		testing.expect_value(t, f.worker.ctx.live_assets, 4);
		testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
		testing.expect_value(t, len(tracker.allocation_map), 0);
		testing.expect_value(t, len(tracker.bad_free_array), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
}

@(test)
revision_preserves_explicit_anchors_and_rejects_unrepresentable_placement :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 4; variant += 1
	{
		f: Asset_Update_Test_Fixture;
		pose: physics.Rigid_Pose = {orientation={w=1}};
		anchor: destruction.Chunk_Anchor = .World;
		if variant == 3
		{
			anchor = .Free;
			pose.position.x = 1e8;
		}
		asset_update_test_fixture_init(t, &f, pose, anchor);
		if variant == 1
		{
			f.cuts[0].anchors = {.Free, .Free};
		}
		if variant == 2
		{
			f.cuts[0].anchors = {.World, .World};
		}
		w: Asset_Update_Test_Workspace;
		revision: destruction.Asset_Revision;
		status: destruction.Asset_Update_Status;
		revision, status = asset_update_test_create(&f, &w, &f.source.ctx);
		if variant == 1
		{
			testing.expect_value(t, status, destruction.Asset_Update_Status.Invalid_Cut);
		}
		else if variant == 3
		{
			testing.expect_value(t, status, destruction.Asset_Update_Status.Physical_Rejected);
		}
		else
		{
			testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
			testing.expect_value(t, revision.asset.chunks[3].anchor, destruction.Chunk_Anchor.World);
			testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
		}
		asset_update_test_fixture_destroy(t, &f);
	}
}

@(test)
revision_high_ids_and_exhausted_revisions_do_not_wrap :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	chunks: []destruction.Chunk = make([]destruction.Chunk, 65540);
	defer delete(chunks);
	for &child in chunks
	{
		child = asset_test_chunk();
	}
	base: destruction.Asset;
	asset_status: destruction.Asset_Status;
	base, asset_status = destruction.asset_create(&f.source.ctx, {chunks=chunks, shape_slots=f.source.slots[:]});
	testing.expect_value(t, asset_status, destruction.Asset_Status.Ok);
	defer destruction.asset_destroy(&base);
	bounds: [1]destruction.Asset_Cut_Bounds;
	view: destruction.Asset_Cut_View;
	status: destruction.Asset_Update_Status;
	view, status = destruction.asset_cut_view_prepare(&base, f.view.token, bounds[:]);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	members: [1]destruction.Chunk_ID = {65539};
	selection: [1]destruction.Asset_Cut_Child;
	count: int;
	count, status = destruction.asset_cut_select(view, view.token, {normal={1, 0, 0}}, members[:], selection[:]);
	testing.expect_value(t, count, 1);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	testing.expect_value(t, selection[0].chunk, destruction.Chunk_ID(65539));
	output_chunks: []destruction.Chunk = make([]destruction.Chunk, len(chunks) + 1);
	defer delete(output_chunks);
	parents: []destruction.Chunk_ID = make([]destruction.Chunk_ID, len(output_chunks));
	defer delete(parents);
	slots: [3]^cooking.Cooked_Hull;
	workspace: destruction.Asset_Revision_Workspace = {chunks=output_chunks, chunk_parents=parents, shape_slots=slots[:]};
	cuts: [1]destruction.Asset_Chunk_Cut = {{chunk=65539, publication=f.publications[0]}};
	next: destruction.Fracture_Token = view.token;
	next.revision += 1;
	revision: destruction.Asset_Revision;
	revision, status = destruction.asset_revision_create(&f.source.ctx, view, view.token, next, cuts[:], nil, asset_update_test_limits(), workspace);
	if !testing.expect_value(t, status, destruction.Asset_Update_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, len(revision.asset.chunks), 65541);
	testing.expect_value(t, revision.chunk_parents[65540], destruction.Chunk_ID(65539));
	testing.expect_value(t, revision.asset.chunks[65538], base.chunks[65538]);
	testing.expect_value(t, revision.asset.chunks[0], base.chunks[0]);
	testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
	view.token.revision = max(u64);
	next = view.token;
	next.revision = 0;
	revision, status = destruction.asset_revision_create(&f.source.ctx, view, view.token, next, cuts[:], nil, asset_update_test_limits(), workspace);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Stale);
	testing.expect_value(t, revision.owner, nil);
	testing.expect_value(t, base.chunks[65539].shape_slot, i32(0));
}

Asset_Update_Read_Job :: struct
{
	fixture: ^Asset_Update_Test_Fixture,
	ctx: cooking.Cooking_Context,
	probe: Asset_Allocation_Probe,
	failures, completed: int,
}

asset_update_read_worker :: proc (data: rawptr)
{
	job: ^Asset_Update_Read_Job = (^Asset_Update_Read_Job)(data);
	f: ^Asset_Update_Test_Fixture = job.fixture;
	w: Asset_Update_Test_Workspace;
	next: destruction.Fracture_Token = f.view.token;
	next.revision += 1;
	ids: [3]destruction.Chunk_ID = {0, 1, 2};
	output: [3]destruction.Asset_Cut_Child;
	for cycle: int = 0; cycle < 256; cycle += 1
	{
		count: int;
		status: destruction.Asset_Update_Status;
		count, status = destruction.asset_cut_select(f.view, f.view.token, {normal={1, 0, 0}}, ids[:], output[:]);
		if status != .Ok || count != 3 || output[0].kind != .Back || output[1].kind != .Split || output[2].kind != .Front
		{
			job.failures += 1;
			return;
		}
		revision: destruction.Asset_Revision;
		revision, status = destruction.asset_revision_create(&job.ctx, f.view, f.view.token, next, f.cuts[:], f.edits[:],
			asset_update_test_limits(), asset_update_test_workspace(&w));
		if status != .Ok
		{
			job.failures += 1;
			return;
		}
		if revision.asset.shape_slots[0] != &f.source.hull || len(destruction.asset_neighbors(&revision.asset, 3)) != 1 ||
			f.asset.chunks[1].shape_slot != 0 || f.asset.bonds[0].b != 1
		{
			job.failures += 1;
		}
		if destruction.asset_revision_destroy(&revision) != .Ok
		{
			job.failures += 1;
			return;
		}
		job.completed += 1;
	}
}

@(test)
revision_parallel_readers_share_geometry_without_hot_allocations :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	jobs: [4]Asset_Update_Read_Job;
	workers: [4]^thread.Thread;
	for &job in jobs
	{
		job.fixture = &f;
		job.probe = {backing=context.allocator};
		testing.expect_value(t, cooking.cooking_context_init_with_allocator(&job.ctx, {procedure=asset_test_allocator, data=&job.probe}, 128, 1), physics.Status.Ok);
		w: Asset_Update_Test_Workspace;
		revision: destruction.Asset_Revision;
		status: destruction.Asset_Update_Status;
		revision, status = asset_update_test_create(&f, &w, &job.ctx);
		testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
		testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
		job.probe.requests = 0;
		job.probe.fail_at = 1;
	}
	started: int;
	for index: int = 0; index < len(jobs); index += 1
	{
		workers[index] = thread.create_and_start_with_data(&jobs[index], asset_update_read_worker);
		if !testing.expect(t, workers[index] != nil)
		{
			break;
		}
		started += 1;
	}
	for index: int = 0; index < started; index += 1
	{
		thread.join(workers[index]);
		thread.destroy(workers[index]);
		testing.expect_value(t, jobs[index].failures, 0);
		testing.expect_value(t, jobs[index].completed, 256);
		testing.expect_value(t, jobs[index].probe.requests, 0);
	}
	for &job in jobs
	{
		testing.expect_value(t, cooking.cooking_context_destroy(&job.ctx), physics.Status.Ok);
	}
	testing.expect_value(t, f.source.ctx.live_assets, 2);
	testing.expect_value(t, f.worker.ctx.live_assets, 4);
}
