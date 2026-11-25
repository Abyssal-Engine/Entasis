package destruction_tests

import "base:intrinsics"

import "core:mem"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

@(test)
revision_state_conserves_remaining_health_and_never_heals_broken_bonds :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	// one original bond maps to two descendants with unequal area/strength
	replacements: [3]destruction.Bond = {asset_test_bond(0, 1), asset_test_bond(0, 3), asset_test_bond(1, 2)};
	replacements[0].area = 0.5;
	replacements[0].strength = 100;
	replacements[1].area = 1.5;
	replacements[1].strength = 1;
	f.edits[0].replacements = replacements[:2];
	f.edits[1].replacements = replacements[2:];
	work: Asset_Update_Test_Workspace;
	revision: destruction.Asset_Revision;
	status: destruction.Asset_Update_Status;
	revision, status = asset_update_test_create(&f, &work, &f.source.ctx);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	defer destruction.asset_revision_destroy(&revision);
	instances: [2]destruction.Instance;
	id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	id, instance_status = destruction.instance_reserve(instances[:], 0, &f.source.ctx, &f.asset);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	defer destruction.instance_release(instances[:], id);
	commands: [4]destruction.Damage_Command;
	queue: destruction.Damage_Queue;
	damage_status: destruction.Damage_Status;
	queue, damage_status = destruction.damage_queue_bind(instances[:], commands[:]);
	testing.expect_value(t, damage_status, destruction.Damage_Status.Ok);
	batch: [2]destruction.Damage_Command = {{instance=id, bond=0, amount=1.5}, {instance=id, bond=1, amount=9}};
	testing.expect_value(t, destruction.damage_enqueue(&queue, batch[:]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 4).status, destruction.Damage_Status.Ok);
	for cycle: int = 0; cycle < 64; cycle += 1
	{
		before_health: [2]f32;
		intrinsics.mem_copy_non_overlapping(raw_data(before_health[:]), raw_data(instances[0].bond_health), min(len(before_health[:]), len(instances[0].bond_health)) * size_of((instances[0].bond_health)[0]));
		before_components: [3]destruction.Component_ID;
		intrinsics.mem_copy_non_overlapping(raw_data(before_components[:]), raw_data(instances[0].component_by_chunk), min(len(before_components[:]), len(instances[0].component_by_chunk)) * size_of((instances[0].component_by_chunk)[0]));
		before_bits: u64 = instances[0].broken_bonds[0];
		migration: destruction.Revision_Instance;
		migration, status = destruction.instance_revision_reserve(instances[:], id, 1, &f.source.ctx, &revision,
			f.view.token, .Conserve_By_Area, 1 << 32);
		testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
		testing.expect_value(t, instances[1].bond_health[0], f32(0.875));
		testing.expect_value(t, instances[1].bond_health[1], f32(1));
		testing.expect_value(t, instances[1].bond_health[2], f32(0));
		testing.expect_value(t, instances[1].broken_bonds[0], u64(4));
		testing.expect_value(t, instances[1].dirty_count, i32(1));
		graph_bytes: [256]u64;
		graph: destruction.Connectivity_Workspace;
		graph_status: destruction.Connectivity_Status;
		graph, graph_status = destruction.connectivity_workspace_bind(graph_bytes[:], 4, 4, 4);
		testing.expect_value(t, graph_status, destruction.Connectivity_Status.Ok);
		result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], migration.target, &graph, 1000);
		testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
		testing.expect_value(t, instances[1].component_count, i32(2));
		testing.expect_value(t, instances[1].component_by_chunk[0], instances[1].component_by_chunk[3]);
		testing.expect(t, instances[1].component_by_chunk[0] != instances[1].component_by_chunk[2]);
		testing.expect_value(t, instances[0].broken_bonds[0], before_bits);
		for value, index in before_health
		{
			testing.expect_value(t, instances[0].bond_health[index], value);
		}
		for value, index in before_components
		{
			testing.expect_value(t, instances[0].component_by_chunk[index], value);
		}
		testing.expect_value(t, destruction.instance_release(instances[:], migration.target), destruction.Instance_Status.Ok);
	}
	// the narrowing contract includes subnormal health and halfway cases, not
	// only normal-sized materials. positive conversion can never exceed budget
	for bits: u32 = 1; bits < 10000; bits += 1
	{
		value: f32 = transmute(f32)bits;
		allowance: f64 = f64(value) * 0.625;
		actual: f32 = destruction.revision_health_narrow(allowance);
		testing.expect(t, actual >= 0 && f64(actual) <= allowance);
	}
}

@(test)
revision_state_rejects_identity_policy_and_capacity_before_publication :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	work: Asset_Update_Test_Workspace;
	revision: destruction.Asset_Revision;
	status: destruction.Asset_Update_Status;
	revision, status = asset_update_test_create(&f, &work, &f.source.ctx);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	defer destruction.asset_revision_destroy(&revision);
	instances: [2]destruction.Instance;
	id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	id, instance_status = destruction.instance_reserve(instances[:], 0, &f.source.ctx, &f.asset);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	defer destruction.instance_release(instances[:], id);
	for variant: int = 0; variant < 6; variant += 1
	{
		source: destruction.Instance_ID = id;
		token: destruction.Fracture_Token = f.view.token;
		policy: destruction.Revision_Health_Policy = .Conserve_By_Area;
		limit: u64 = 1 << 32;
		slot: int = 1;
		switch variant
		{
			case 0: source.generation += 1;
			case 1: token.revision += 1;
			case 2: policy = .Unspecified;
			case 3: limit = 0;
			case 4: slot = 0;
			case 5: slot = 2;
		}
		migration: destruction.Revision_Instance;
		migration, status = destruction.instance_revision_reserve(instances[:], source, slot, &f.source.ctx, &revision, token, policy, limit);
		testing.expect(t, status != .Ok);
		testing.expect_value(t, migration.revision, nil);
		testing.expect_value(t, instances[1].state, destruction.Instance_State.Vacant);
		testing.expect_value(t, instances[1].generation, u64(0));
		testing.expect_value(t, instances[0].state, destruction.Instance_State.Live);
	}
}

@(test)
revision_state_allocation_failure_and_warmed_reservation_preserve_old_owner :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	work: Asset_Update_Test_Workspace;
	revision: destruction.Asset_Revision;
	status: destruction.Asset_Update_Status;
	revision, status = asset_update_test_create(&f, &work, &f.source.ctx);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	defer destruction.asset_revision_destroy(&revision);
	instances: [2]destruction.Instance;
	id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	id, instance_status = destruction.instance_reserve(instances[:], 0, &f.source.ctx, &f.asset);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	defer destruction.instance_release(instances[:], id);
	sites: int;
	for failure: int = 0; failure <= sites; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		ctx: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, {procedure=asset_test_allocator, data=&probe}, 128), physics.Status.Ok);
		probe.requests = 0;
		probe.fail_at = failure;
		before: u64 = instances[1].generation;
		migration: destruction.Revision_Instance;
		migration, status = destruction.instance_revision_reserve(instances[:], id, 1, &ctx, &revision, f.view.token, .Conserve_By_Area, 1 << 32);
		if failure == 0
		{
			sites = probe.requests;
			testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
			testing.expect_value(t, destruction.instance_release(instances[:], migration.target), destruction.Instance_Status.Ok);
			probe.requests = 0;
			probe.fail_at = 1;
			for cycle: int = 0; cycle < 64; cycle += 1
			{
				migration, status = destruction.instance_revision_reserve(instances[:], id, 1, &ctx, &revision, f.view.token, .Conserve_By_Area, 1 << 32);
				testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
				testing.expect_value(t, destruction.instance_release(instances[:], migration.target), destruction.Instance_Status.Ok);
			}
			testing.expect_value(t, probe.requests, 0);
		}
		else
		{
			testing.expect_value(t, status, destruction.Asset_Update_Status.Capacity_Missing);
			testing.expect_value(t, instances[1].generation, before);
			testing.expect_value(t, ctx.live_assets, 0);
			probe.fail_at = 0;
			migration, status = destruction.instance_revision_reserve(instances[:], id, 1, &ctx, &revision, f.view.token, .Conserve_By_Area, 1 << 32);
			testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
			testing.expect_value(t, destruction.instance_release(instances[:], migration.target), destruction.Instance_Status.Ok);
		}
		testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
		testing.expect_value(t, len(tracker.allocation_map), 0);
		testing.expect_value(t, len(tracker.bad_free_array), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
}

@(test)
revision_state_full_width_components_only_mark_the_changed_group :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	count: int = 65540;
	chunks: []destruction.Chunk = make([]destruction.Chunk, count);
	defer delete(chunks);
	for &chunk in chunks
	{
		chunk = asset_test_chunk();
	}
	base: destruction.Asset;
	asset_status: destruction.Asset_Status;
	base, asset_status = destruction.asset_create(&f.source.ctx, {chunks=chunks, shape_slots=f.source.slots[:]});
	testing.expect_value(t, asset_status, destruction.Asset_Status.Ok);
	defer destruction.asset_destroy(&base);
	view: destruction.Asset_Cut_View;
	status: destruction.Asset_Update_Status;
	view, status = destruction.asset_cut_view_prepare(&base, f.view.token, f.bounds[:]);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	cuts: [1]destruction.Asset_Chunk_Cut = {{chunk=destruction.Chunk_ID(count - 1), publication=f.publications[0]}};
	next: destruction.Fracture_Token = view.token;
	next.revision += 1;
	new_chunks: []destruction.Chunk = make([]destruction.Chunk, count + 1);
	parents: []destruction.Chunk_ID = make([]destruction.Chunk_ID, count + 1);
	defer delete(new_chunks);
	defer delete(parents);
	slots: [3]^cooking.Cooked_Hull;
	revision: destruction.Asset_Revision;
	revision, status = destruction.asset_revision_create(&f.source.ctx, view, view.token, next, cuts[:], nil,
		asset_update_test_limits(), {chunks=new_chunks, chunk_parents=parents, shape_slots=slots[:]});
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	defer destruction.asset_revision_destroy(&revision);
	instances: [2]destruction.Instance;
	id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	id, instance_status = destruction.instance_reserve(instances[:], 0, &f.source.ctx, &base);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	defer destruction.instance_release(instances[:], id);
	migration: destruction.Revision_Instance;
	migration, status = destruction.instance_revision_reserve(instances[:], id, 1, &f.source.ctx, &revision, view.token, .Conserve_By_Area, 1 << 34);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	defer destruction.instance_release(instances[:], migration.target);
	testing.expect_value(t, instances[1].dirty_count, i32(1));
	testing.expect_value(t, instances[1].dirty_components[0], destruction.Component_ID(count - 1));
	layout: destruction.Connectivity_Layout;
	graph_status: destruction.Connectivity_Status;
	layout, graph_status = destruction.connectivity_storage_layout(count + 1, 2, 2);
	testing.expect_value(t, graph_status, destruction.Connectivity_Status.Ok);
	storage: []u64 = make([]u64, layout.word_count);
	defer delete(storage);
	graph: destruction.Connectivity_Workspace;
	graph, graph_status = destruction.connectivity_workspace_bind(storage, count + 1, 2, 2);
	testing.expect_value(t, graph_status, destruction.Connectivity_Status.Ok);
	result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], migration.target, &graph, 1000);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
	testing.expect_value(t, result.published, 2);
	for index: int = 0; index < count; index += 1
	{
		testing.expect_value(t, instances[0].component_by_chunk[index], destruction.Component_ID(index));
		testing.expect_value(t, instances[1].component_by_chunk[index], destruction.Component_ID(index));
	}
	testing.expect_value(t, instances[1].component_by_chunk[count], destruction.Component_ID(count));
	testing.expect_value(t, instances[0].dirty_count, i32(0));
}
