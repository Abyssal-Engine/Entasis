package destruction_tests

import "base:intrinsics"

import "core:testing"
import destruction "entasis:destruction"
import physics "entasis:physics"

@(test)
repeated_compound_cut_preserves_untouched_children :: proc (t: ^testing.T)
{
	for workers: i32 = 1; workers <= 4; workers *= 2
	{
		f: Revision_Activation_Test;
		revision_activation_test_init(t, &f, workers, context.allocator,
			physics.pose({0.375, -0.25, 0.125}, {0.38268343, 0, 0, 0.9238795}));
		defer revision_activation_test_destroy(t, &f);
		testing.expect_value(t, revision_activation_test_prepare(t, &f), destruction.Staging_Status.Ok);
		testing.expect_value(t, revision_activation_test_apply(&f).status, destruction.Commit_Status.Ok);
		testing.expect_value(t, destruction.instance_release(f.instances[:], f.ids[0]), destruction.Instance_Status.Ok);
		untouched: destruction.Component_Body = f.maps[1].entries[1];
		untouched_state, parent: physics.Body_State;
		native_status: physics.Status;
		untouched_state, native_status = physics.body_get(&f.world, untouched.body);
		testing.expect_value(t, native_status, physics.Status.Ok);
		parent, native_status = physics.body_get(&f.world, f.maps[1].entries[0].body);
		testing.expect_value(t, native_status, physics.Status.Ok);
		handles: [3]physics.Shape_Handle;
		intrinsics.mem_copy_non_overlapping(raw_data(handles[:]), raw_data(f.caches[1].handles), min(len(handles[:]), len(f.caches[1].handles)) * size_of((f.caches[1].handles)[0]));
		previous_event: destruction.Replacement_Event = f.output.events[0];
		previous_fragments: [2]destruction.Published_Fragment;
		intrinsics.mem_copy_non_overlapping(raw_data(previous_fragments[:]), raw_data(f.output.fragments[:2]), min(len(previous_fragments[:]), len(f.output.fragments[:2])) * size_of((f.output.fragments[:2])[0]));

		// recut the back child in its own centered local frame. the old job stays
		// alive while both immutable revisions and old native compounds coexist
		request: destruction.Fracture_Request = jobs_test_request(f.edit.jobs[0].request.sequence + 1);
		request.token = f.revision.token;
		request.plane = {normal={0, 1, 0}};
		request.plane_id += 1;
		request.mass = f.revision.asset.chunks[3].mass;
		request.source_depth = 1;
		testing.expect_value(t, destruction.fracture_job_prepare(&f.edit.worker, &f.edit.jobs[1],
			f.revision.asset.shape_slots[int(f.revision.asset.chunks[3].shape_slot)], request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
		job_status: destruction.Fracture_Job_Status;
		operations: u32;
		job_status, operations = destruction.fracture_job_advance(&f.edit.jobs[1], 4);
		testing.expect_value(t, job_status, destruction.Fracture_Job_Status.Ok);
		testing.expect_value(t, operations, u32(4));
		tokens: [1]destruction.Fracture_Token = {request.token};
		collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(f.edit.jobs[1:], tokens[:], 0, f.edit.publications[1:], 1);
		testing.expect_value(t, collection.count, 1);
		cuts: [1]destruction.Asset_Chunk_Cut = {{chunk=3, publication=f.edit.publications[1]}};
		bond: [1]destruction.Bond = {f.revision.asset.bonds[0]};
		bond[0].b = 4;
		edits: [1]destruction.Asset_Bond_Edit = {{bond=0, replacements=bond[:]}};
		bounds: [3]destruction.Asset_Cut_Bounds;
		view: destruction.Asset_Cut_View;
		update_status: destruction.Asset_Update_Status;
		view, update_status = destruction.asset_cut_view_prepare(&f.revision.asset, request.token, bounds[:]);
		testing.expect_value(t, update_status, destruction.Asset_Update_Status.Ok);
		next: destruction.Fracture_Token = request.token;
		next.revision += 1;
		f.next_revision, update_status = destruction.asset_revision_create(&f.edit.source.ctx, view, request.token, next,
			cuts[:], edits[:], asset_update_test_limits(), asset_update_test_workspace(&f.revision_work));
		testing.expect_value(t, update_status, destruction.Asset_Update_Status.Ok);
		f.migration, update_status = destruction.instance_revision_reserve(f.instances[:], f.ids[1], 0,
			&f.edit.source.ctx, &f.next_revision, request.token, .Conserve_By_Area, 1 << 32);
		testing.expect_value(t, update_status, destruction.Asset_Update_Status.Ok);
		f.ids[0] = f.migration.target;
		testing.expect_value(t, f.instances[0].bond_health[1], f.instances[1].bond_health[1]);
		result: destruction.Connectivity_Result = destruction.connectivity_update(f.instances[:], f.ids[0], &f.graph, 10000);
		testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
		testing.expect_value(t, result.published, 2);
		testing.expect_value(t, f.instances[0].component_by_chunk[1], destruction.Component_ID(1));
		testing.expect_value(t, f.instances[0].component_by_chunk[2], destruction.Component_ID(1));
		mass: destruction.Split_Mass_Data;
		split_status: destruction.Split_Status;
		mass, split_status = destruction.split_mass_prepare(&f.next_revision.asset, f.mass[:]);
		testing.expect_value(t, split_status, destruction.Split_Status.Ok);
		stage_status: destruction.Staging_Status;
		f.caches[0], stage_status = destruction.shape_cache_revision_bind(&f.world, &f.caches[1], &f.next_revision, f.cache_handles[0][:]);
		testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
		commit_status: destruction.Commit_Status;
		f.maps[0], commit_status = destruction.body_map_bind(&f.world, f.instances[:], f.ids[0], f.map_entries[0][:]);
		testing.expect_value(t, commit_status, destruction.Commit_Status.Ok);
		target: destruction.Staging_Target;
		target, parent, stage_status = destruction.staging_target_capture(&f.world, f.maps[1].entries[0].body);
		testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
		f.plan, split_status = destruction.split_plan_prepare(f.instances[:], f.ids[0], mass, parent,
			f.graph.changes[:result.published], f.plan_workspace, .Reject_Anchored, .Geometry_Revision);
		testing.expect_value(t, split_status, destruction.Split_Status.Ok);
		bytes: u64;
		stage_status, bytes = destruction.revision_shape_stage_prepare(&f.world, &f.maps[1], f.instances[:], f.migration,
			request.token, &f.caches[0], target, f.plan, f.plan_workspace, &f.stage, {live_bytes=1 << 34});
		testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
		// output pressure on a repeated replacement must preserve its old prefix
		f.output.fragments = f.fragments[:2];
		commit: destruction.Commit_Result = destruction.revision_commit_apply(&f.world, &f.maps[1], &f.maps[0], f.instances[:],
			f.migration, request.token, cuts[:], f.plan, f.plan_workspace, &f.stage, &f.commit, &f.output);
		testing.expect_value(t, commit.status, destruction.Commit_Status.Capacity_Missing);
		testing.expect_value(t, f.output.events[0], previous_event);
		for fragment, index in previous_fragments
		{
			testing.expect_value(t, f.output.fragments[index], fragment);
		}
		testing.expect_value(t, f.maps[1].entries[1], untouched);
		f.output.fragments = f.fragments[:];
		commit = destruction.revision_commit_apply(&f.world, &f.maps[1], &f.maps[0], f.instances[:],
			f.migration, request.token, cuts[:], f.plan, f.plan_workspace, &f.stage, &f.commit, &f.output);
		if !testing.expect_value(t, commit.status, destruction.Commit_Status.Ok)
		{
			continue;
		}
		testing.expect_value(t, f.output.event_count, 2);
		testing.expect_value(t, f.maps[0].entries[1], untouched);
		after: physics.Body_State;
		after, native_status = physics.body_get(&f.world, untouched.body);
		testing.expect_value(t, native_status, physics.Status.Ok);
		testing.expect_value(t, after, untouched_state);
		for handle, index in handles
		{
			testing.expect_value(t, f.caches[0].handles[index], handle);
		}
		revision_activation_test_conservation(t, &f, parent, 2);
		testing.expect_value(t, destruction.replacement_output_release(&f.world, &f.output), destruction.Commit_Status.Ok);
		for step: int = 0; step < 96; step += 1
		{
			testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
		}
	}
}

@(test)
revision_multiple_changed_children_activate_one_complete_source :: proc (t: ^testing.T)
{
	f: Revision_Activation_Test;
	revision_activation_test_init(t, &f);
	defer revision_activation_test_destroy(t, &f);
	// three identical local snapshots may share the same explicitly published
	// cut result. each source child receives its own provenance and shape slots
	cuts: [3]destruction.Asset_Chunk_Cut;
	for &cut, index in cuts
	{
		cut = {chunk=destruction.Chunk_ID(index), publication=f.edit.publications[0]};
	}
	bonds: [4]destruction.Bond = {f.edit.asset.bonds[0], f.edit.asset.bonds[0], f.edit.asset.bonds[1], f.edit.asset.bonds[1]};
	for &bond in bonds
	{
		bond.area = 1;
	}
	bonds[1].a = 3;
	bonds[1].b = 4;
	bonds[3].a = 4;
	bonds[3].b = 5;
	edits: [2]destruction.Asset_Bond_Edit = {{bond=0, replacements=bonds[:2]}, {bond=1, replacements=bonds[2:]}};
	next: destruction.Fracture_Token = f.edit.view.token;
	next.revision += 1;
	update: destruction.Asset_Update_Status;
	f.revision, update = destruction.asset_revision_create(&f.edit.source.ctx, f.edit.view, f.edit.view.token, next,
		cuts[:], edits[:], asset_update_test_limits(), asset_update_test_workspace(&f.revision_work));
	testing.expect_value(t, update, destruction.Asset_Update_Status.Ok);
	f.migration, update = destruction.instance_revision_reserve(f.instances[:], f.ids[0], 1,
		&f.edit.source.ctx, &f.revision, f.edit.view.token, .Conserve_By_Area, 1 << 32);
	testing.expect_value(t, update, destruction.Asset_Update_Status.Ok);
	f.ids[1] = f.migration.target;
	testing.expect_value(t, revision_activation_test_stage(t, &f), destruction.Staging_Status.Ok);
	testing.expect_value(t, f.plan.piece_count, i32(2));
	parent: physics.Body_State;
	status: physics.Status;
	parent, status = physics.body_get(&f.world, f.parent);
	testing.expect_value(t, status, physics.Status.Ok);
	commit: destruction.Commit_Result = destruction.revision_commit_apply(&f.world, &f.maps[0], &f.maps[1], f.instances[:],
		f.migration, f.edit.view.token, cuts[:], f.plan, f.plan_workspace, &f.stage, &f.commit, &f.output);
	if !testing.expect_value(t, commit.status, destruction.Commit_Status.Ok)
	{
		return;
	}
	revision_activation_test_conservation(t, &f, parent);
	for index: int = 0; index < 3; index += 1
	{
		testing.expect_value(t, f.instances[1].component_by_chunk[index], destruction.Component_ID(0));
		testing.expect_value(t, f.instances[1].component_by_chunk[index + 3], destruction.Component_ID(1));
	}
	for step: int = 0; step < 24; step += 1
	{
		testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
	}
}
