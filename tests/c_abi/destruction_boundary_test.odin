package destruction_boundary_tests

import "core:testing"
import entasis_c "entasis:bindings/c"
import destruction "entasis:destruction"
import physics "entasis:physics"

boundary_limits :: proc "contextless" () -> entasis_c.Entasis_Destruction_Decode_Limits
{
	return {chunks=256, bonds=512, shape_slots=256, record_bytes=1048576,
		live_span_bytes=16777216, work=20000000, hull_points=1024, hull_faces=1024,
		hull_indices=4096, hull_record_bytes=1048576, hull_live_span_bytes=4194304, hull_work=10000000};
}

@(test)
destruction_c_generation_exhaustion_preserves_slots :: proc (t: ^testing.T)
{
	owner: entasis_c.Entasis_Destruction_Context;
	description: entasis_c.Entasis_Destruction_Context_Description;
	testing.expect_value(t, entasis_c.abi_destruction_context_description_init(&description), entasis_c.Entasis_Status(physics.Status.Ok));
	if !testing.expect_value(t, entasis_c.abi_destruction_context_create(&description, &owner, nil), entasis_c.Entasis_Status(physics.Status.Ok))
	{
		return;
	}
	defer testing.expect_value(t, entasis_c.abi_destruction_context_destroy(&owner, nil), entasis_c.Entasis_Status(physics.Status.Ok));
	resource: ^entasis_c.abi_destruction_context_resource = entasis_c.abi_destruction_context_get(&owner);
	resource.assets[0].generation = max(u64);
	asset: entasis_c.Entasis_Destruction_Asset;
	limits: entasis_c.Entasis_Destruction_Decode_Limits = boundary_limits();
	bytes: string = #load("destruction_fixture.entd");
	consumed: u64 = 123;
	diagnostic: entasis_c.Entasis_Diagnostic;
	testing.expect_value(t, entasis_c.abi_destruction_asset_load(&owner, 0, ([^]u8)(raw_data(bytes)), u64(len(bytes)), &limits,
		&asset, &consumed, &diagnostic), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
	testing.expect_value(t, diagnostic.detail, i32(4));
	testing.expect_value(t, asset.generation, u64(0));
	testing.expect_value(t, consumed, u64(123));
	testing.expect_value(t, resource.assets[0].generation, max(u64));
	resource.assets[0].generation = 0;
	if !testing.expect_value(t, entasis_c.abi_destruction_asset_load(&owner, 0, ([^]u8)(raw_data(bytes)), u64(len(bytes)), &limits,
		&asset, &consumed, nil), entasis_c.Entasis_Status(physics.Status.Ok))
	{
		return;
	}
	defer testing.expect_value(t, entasis_c.abi_destruction_asset_destroy(&owner, &asset, nil), entasis_c.Entasis_Status(physics.Status.Ok));
	resource.instances[0].generation = max(u64) - 1;
	instance: entasis_c.Entasis_Destruction_Instance;
	testing.expect_value(t, entasis_c.abi_destruction_instance_create(&owner, 0, asset, &instance, nil), entasis_c.Entasis_Status(physics.Status.Ok));
	testing.expect_value(t, instance.generation, max(u64));
	testing.expect_value(t, entasis_c.abi_destruction_instance_destroy(&owner, &instance, nil), entasis_c.Entasis_Status(physics.Status.Ok));
	testing.expect_value(t, entasis_c.abi_destruction_instance_create(&owner, 0, asset, &instance, &diagnostic), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
	testing.expect_value(t, diagnostic.detail, i32(512 + int(destruction.Instance_Status.Generation_Exhausted)));
	testing.expect_value(t, instance.generation, u64(0));
	testing.expect_value(t, resource.instance_count, u64(0));
	testing.expect_value(t, resource.assets[0].instance_count, u64(0));
}

@(test)
destruction_c_buffer_rejection_is_atomic :: proc (t: ^testing.T)
{
	owner: entasis_c.Entasis_Destruction_Context;
	description: entasis_c.Entasis_Destruction_Context_Description;
	_ = entasis_c.abi_destruction_context_description_init(&description);
	if !testing.expect_value(t, entasis_c.abi_destruction_context_create(&description, &owner, nil), entasis_c.Entasis_Status(physics.Status.Ok))
	{
		return;
	}
	defer _ = entasis_c.abi_destruction_context_destroy(&owner, nil);
	asset: entasis_c.Entasis_Destruction_Asset;
	limits: entasis_c.Entasis_Destruction_Decode_Limits = boundary_limits();
	bytes: string = #load("destruction_fixture.entd");
	consumed: u64;
	if !testing.expect_value(t, entasis_c.abi_destruction_asset_load(&owner, 0, ([^]u8)(raw_data(bytes)), u64(len(bytes)), &limits,
		&asset, &consumed, nil), entasis_c.Entasis_Status(physics.Status.Ok))
	{
		return;
	}
	defer _ = entasis_c.abi_destruction_asset_destroy(&owner, &asset, nil);
	instance: entasis_c.Entasis_Destruction_Instance;
	if !testing.expect_value(t, entasis_c.abi_destruction_instance_create(&owner, 0, asset, &instance, nil), entasis_c.Entasis_Status(physics.Status.Ok))
	{
		return;
	}
	defer _ = entasis_c.abi_destruction_instance_destroy(&owner, &instance, nil);
	required: u64 = 99;
	bonds: [1]entasis_c.Entasis_Destruction_Bond = {{a=123, b=456, strength=-1}};
	testing.expect_value(t, entasis_c.abi_destruction_asset_copy_bonds(&owner, asset, raw_data(bonds[:]), 0, &required, nil), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
	testing.expect_value(t, required, u64(1));
	testing.expect_value(t, bonds[0].a, i32(123));
	testing.expect_value(t, bonds[0].strength, f32(-1));
	references: [3]entasis_c.Entasis_Destruction_Render_Reference = {{mesh=15}, {mesh=16}, {mesh=17}};
	testing.expect_value(t, entasis_c.abi_destruction_asset_copy_render_references(&owner, asset, raw_data(references[:]), 2, &required, nil), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
	testing.expect_value(t, required, u64(3));
	for item, index in references
	{
		testing.expect_value(t, item.mesh, u64(15 + index));
	}
	health: [1]f32 = {-1};
	testing.expect_value(t, entasis_c.abi_destruction_instance_copy_bond_health(&owner, instance, raw_data(health[:]), 0, &required, nil), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
	testing.expect_value(t, required, u64(1));
	testing.expect_value(t, health[0], f32(-1));
	components: [3]i32 = {17, 18, 19};
	testing.expect_value(t, entasis_c.abi_destruction_instance_copy_components(&owner, instance, raw_data(components[:]), 2, &required, nil), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
	testing.expect_value(t, required, u64(3));
	testing.expect_value(t, components, [3]i32{17, 18, 19});
	stale: entasis_c.Entasis_Destruction_Instance = instance;
	stale.generation += 1;
	required = 77;
	testing.expect_value(t, entasis_c.abi_destruction_instance_copy_components(&owner, stale, raw_data(components[:]), 3, &required, nil), entasis_c.Entasis_Status(physics.Status.Not_Found));
	testing.expect_value(t, required, u64(77));
	testing.expect_value(t, components, [3]i32{17, 18, 19});
}

update_boundary_fixture :: struct
{
	owner: entasis_c.Entasis_Destruction_Context,
	asset: entasis_c.Entasis_Destruction_Asset,
	instance: entasis_c.Entasis_Destruction_Instance,
	workspace: entasis_c.Entasis_Destruction_Workspace,
}

update_boundary_init :: proc (fixture: ^update_boundary_fixture, command_capacity, change_capacity: u64) -> entasis_c.Entasis_Status
{
	description: entasis_c.Entasis_Destruction_Context_Description;
	_ = entasis_c.abi_destruction_context_description_init(&description);
	description.asset_capacity = 2;
	status: entasis_c.Entasis_Status = entasis_c.abi_destruction_context_create(&description, &fixture.owner, nil);
	if status != entasis_c.Entasis_Status(physics.Status.Ok)
	{
		return status;
	}
	bytes: string = #load("destruction_fixture.entd");
	limits: entasis_c.Entasis_Destruction_Decode_Limits = boundary_limits();
	consumed: u64;
	status = entasis_c.abi_destruction_asset_load(&fixture.owner, 0, ([^]u8)(raw_data(bytes)), u64(len(bytes)),
		&limits, &fixture.asset, &consumed, nil);
	if status != entasis_c.Entasis_Status(physics.Status.Ok)
	{
		return status;
	}
	status = entasis_c.abi_destruction_instance_create(&fixture.owner, 0, fixture.asset, &fixture.instance, nil);
	if status != entasis_c.Entasis_Status(physics.Status.Ok)
	{
		return status;
	}
	work: entasis_c.Entasis_Destruction_Workspace_Description;
	_ = entasis_c.abi_destruction_workspace_description_init(&work);
	work.command_capacity = command_capacity;
	work.change_capacity = change_capacity;
	return entasis_c.abi_destruction_workspace_create(&fixture.owner, fixture.instance, &work, &fixture.workspace, nil);
}

update_boundary_destroy :: proc (t: ^testing.T, fixture: ^update_boundary_fixture)
{
	ok: entasis_c.Entasis_Status = entasis_c.Entasis_Status(physics.Status.Ok);
	testing.expect_value(t, entasis_c.abi_destruction_workspace_destroy(&fixture.workspace, nil), ok);
	testing.expect_value(t, entasis_c.abi_destruction_instance_destroy(&fixture.owner, &fixture.instance, nil), ok);
	testing.expect_value(t, entasis_c.abi_destruction_asset_destroy(&fixture.owner, &fixture.asset, nil), ok);
	testing.expect_value(t, entasis_c.abi_destruction_context_destroy(&fixture.owner, nil), ok);
}

@(test)
destruction_c_graph_budget_parity_and_serial_exhaustion :: proc (t: ^testing.T)
{
	ok: entasis_c.Entasis_Status = entasis_c.Entasis_Status(physics.Status.Ok);
	for event_capacity: int = 0; event_capacity <= 3; event_capacity += 1
	{
		for budget: int = 0; budget <= 10; budget += 1
		{
			fixture: update_boundary_fixture;
			if !testing.expect_value(t, update_boundary_init(&fixture, 1, u64(event_capacity)), ok)
			{
				return;
			}
			resource: ^entasis_c.abi_destruction_context_resource = entasis_c.abi_destruction_context_get(&fixture.owner);
			mirror: [1]destruction.Instance;
			mirror_id: destruction.Instance_ID;
			instance_status: destruction.Instance_Status;
			mirror_id, instance_status = destruction.instance_reserve(mirror[:], 0, &resource.cooking, &resource.assets[0].bundle.asset);
			testing.expect_value(t, instance_status, .Ok);
			queue_storage: [1]destruction.Damage_Command;
			queue: destruction.Damage_Queue;
			damage_status: destruction.Damage_Status;
			queue, damage_status = destruction.damage_queue_bind(mirror[:], queue_storage[:]);
			testing.expect_value(t, damage_status, .Ok);
			commands: [1]destruction.Damage_Command = {{instance=mirror_id, sequence=1, bond=0, amount=5}};
			testing.expect_value(t, destruction.damage_enqueue(&queue, commands[:]), .Ok);
			testing.expect_value(t, destruction.damage_apply(&queue, 1).status, .Ok);
			c_commands: [1]entasis_c.Entasis_Destruction_Damage_Command = {{sequence=1, bond=0, amount=5}};
			testing.expect_value(t, entasis_c.abi_destruction_damage_enqueue(&fixture.workspace, raw_data(c_commands[:]), 1, nil), ok);
			damage: entasis_c.Entasis_Destruction_Damage_Result;
			testing.expect_value(t, entasis_c.abi_destruction_damage_apply(&fixture.workspace, 1, &damage, nil), ok);
			backing: [32]u64;
			graph: destruction.Connectivity_Workspace;
			graph_status: destruction.Connectivity_Status;
			graph, graph_status = destruction.connectivity_workspace_bind(backing[:], 3, 3, event_capacity);
			testing.expect_value(t, graph_status, .Ok);
			expected: destruction.Connectivity_Result = destruction.connectivity_update(mirror[:], mirror_id, &graph, budget);
			actual: entasis_c.Entasis_Destruction_Connectivity_Result;
			outer: entasis_c.Entasis_Status = entasis_c.abi_destruction_connectivity_update(&fixture.workspace, u64(budget), &actual, nil);
			if expected.status == .Ok
			{
				testing.expect_value(t, outer, ok);
			}
			else
			{
				testing.expect_value(t, outer, entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
			}
			testing.expect_value(t, actual.status, entasis_c.Entasis_Destruction_Connectivity_Status(expected.status));
			testing.expect_value(t, actual.work, u64(expected.work));
			testing.expect_value(t, actual.processed, u64(expected.processed));
			testing.expect_value(t, actual.published, u64(expected.published));
			testing.expect_value(t, actual.remaining_dirty, u64(mirror[0].dirty_count));
			for value, index in mirror[0].component_by_chunk
			{
				testing.expect_value(t, resource.instances[0].component_by_chunk[index], value);
			}
			if actual.published != 0
			{
				testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&fixture.workspace, actual.batch, nil), ok);
			}
			testing.expect_value(t, destruction.instance_release(mirror[:], mirror_id), .Ok);
			update_boundary_destroy(t, &fixture);
		}
	}

	fixture: update_boundary_fixture;
	if !testing.expect_value(t, update_boundary_init(&fixture, 1, 2), ok)
	{
		return;
	}
	defer update_boundary_destroy(t, &fixture);
	work: ^entasis_c.abi_destruction_workspace_resource = entasis_c.abi_destruction_workspace_get(&fixture.workspace);
	work.batch_serial = max(u64);
	command: [1]entasis_c.Entasis_Destruction_Damage_Command = {{sequence=1, bond=0, amount=5}};
	testing.expect_value(t, entasis_c.abi_destruction_damage_enqueue(&fixture.workspace, raw_data(command[:]), 1, nil), ok);
	damage: entasis_c.Entasis_Destruction_Damage_Result;
	testing.expect_value(t, entasis_c.abi_destruction_damage_apply(&fixture.workspace, 1, &damage, nil), ok);
	result: entasis_c.Entasis_Destruction_Connectivity_Result = {batch=123, processed=456};
	diagnostic: entasis_c.Entasis_Diagnostic;
	testing.expect_value(t, entasis_c.abi_destruction_connectivity_update(&fixture.workspace, 10, &result, &diagnostic), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
	testing.expect_value(t, diagnostic.detail, i32(8));
	testing.expect_value(t, result.batch, u64(123));
	testing.expect_value(t, result.processed, u64(456));
	testing.expect_value(t, work.owner.instances[0].dirty_count, i32(1));
	work.batch_serial -= 1;
	testing.expect_value(t, entasis_c.abi_destruction_connectivity_update(&fixture.workspace, 10, &result, nil), ok);
	testing.expect_value(t, result.batch, max(u64));
	testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&fixture.workspace, result.batch, nil), ok);
	testing.expect_value(t, entasis_c.abi_destruction_connectivity_update(&fixture.workspace, 10, &result, &diagnostic), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
	testing.expect_value(t, work.batch_serial, max(u64));
}

@(test)
destruction_c_partial_batches_keep_complete_sources :: proc (t: ^testing.T)
{
	ok: entasis_c.Entasis_Status = entasis_c.Entasis_Status(physics.Status.Ok);
	fixture: update_boundary_fixture;
	if !testing.expect_value(t, update_boundary_init(&fixture, 3, 4), ok)
	{
		return;
	}
	testing.expect_value(t, entasis_c.abi_destruction_workspace_destroy(&fixture.workspace, nil), ok);
	testing.expect_value(t, entasis_c.abi_destruction_instance_destroy(&fixture.owner, &fixture.instance, nil), ok);
	resource: ^entasis_c.abi_destruction_context_resource = entasis_c.abi_destruction_context_get(&fixture.owner);
	chunks: [6]destruction.Chunk;
	bonds: [3]destruction.Bond;
	for &chunk, index in chunks
	{
		chunk = {local_pose=physics.pose({f32(index) * 2.25, 0, 0}), mass=1,
			material=physics.material_default(), parent=destruction.CHUNK_ID_NONE, support=.Support};
	}
	for &bond, index in bonds
	{
		bond = {a=destruction.Chunk_ID(2 * index), b=destruction.Chunk_ID(2 * index + 1),
			normal={1, 0, 0}, area=1, strength=5};
	}
	source: destruction.Asset;
	asset_status: destruction.Asset_Status;
	source, asset_status = destruction.asset_create(&resource.cooking,
		{chunks=chunks[:], bonds=bonds[:], shape_slots=resource.assets[0].bundle.asset.shape_slots});
	if !testing.expect_value(t, asset_status, .Ok)
	{
		return;
	}
	size: int;
	status: physics.Status;
	size, status = destruction.asset_bundle_encoded_size(&source, nil, 1048576);
	testing.expect_value(t, status, .Ok);
	bytes: []u8 = make([]u8, size);
	defer delete(bytes);
	written: int;
	written, status = destruction.asset_bundle_encode(&source, nil, 1048576, bytes);
	testing.expect_value(t, status, .Ok);
	testing.expect_value(t, written, size);
	limits: entasis_c.Entasis_Destruction_Decode_Limits = boundary_limits();
	loaded: entasis_c.Entasis_Destruction_Asset;
	consumed: u64;
	testing.expect_value(t, entasis_c.abi_destruction_asset_load(&fixture.owner, 1, raw_data(bytes), u64(len(bytes)), &limits, &loaded, &consumed, nil), ok);
	testing.expect_value(t, destruction.asset_destroy(&source), .Ok);
	testing.expect_value(t, entasis_c.abi_destruction_asset_destroy(&fixture.owner, &fixture.asset, nil), ok);
	fixture.asset = loaded;
	testing.expect_value(t, entasis_c.abi_destruction_instance_create(&fixture.owner, 0, loaded, &fixture.instance, nil), ok);
	work: entasis_c.Entasis_Destruction_Workspace_Description;
	_ = entasis_c.abi_destruction_workspace_description_init(&work);
	work.command_capacity = 3;
	work.change_capacity = 4;
	testing.expect_value(t, entasis_c.abi_destruction_workspace_create(&fixture.owner, fixture.instance, &work, &fixture.workspace, nil), ok);
	defer update_boundary_destroy(t, &fixture);
	commands: [3]entasis_c.Entasis_Destruction_Damage_Command = {{sequence=1, bond=0, amount=5},
		{sequence=2, bond=1, amount=5}, {sequence=3, bond=2, amount=5}};
	testing.expect_value(t, entasis_c.abi_destruction_damage_enqueue(&fixture.workspace, raw_data(commands[:]), 3, nil), ok);
	damage: entasis_c.Entasis_Destruction_Damage_Result;
	testing.expect_value(t, entasis_c.abi_destruction_damage_apply(&fixture.workspace, 3, &damage, nil), ok);
	testing.expect_value(t, damage.broken, u64(3));
	graph: entasis_c.Entasis_Destruction_Connectivity_Result;
	testing.expect_value(t, entasis_c.abi_destruction_connectivity_update(&fixture.workspace, 100, &graph, nil), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
	testing.expect_value(t, graph.published, u64(4));
	testing.expect_value(t, graph.processed, u64(2));
	testing.expect_value(t, graph.remaining_dirty, u64(1));
	events: [4]entasis_c.Entasis_Destruction_Component_Event;
	members: [4]i32;
	required: u64;
	testing.expect_value(t, entasis_c.abi_destruction_component_events_copy(&fixture.workspace, graph.batch, raw_data(events[:]), 4, &required, nil), ok);
	testing.expect_value(t, entasis_c.abi_destruction_component_event_members_copy(&fixture.workspace, graph.batch, raw_data(members[:]), 4, &required, nil), ok);
	testing.expect_value(t, members, [4]i32{4, 5, 2, 3});
	testing.expect_value(t, events[0].source, i32(2));
	testing.expect_value(t, events[1].source, i32(2));
	testing.expect_value(t, events[2].source, i32(1));
	testing.expect_value(t, events[3].source, i32(1));
	testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&fixture.workspace, graph.batch, nil), ok);
	first_batch: u64 = graph.batch;
	testing.expect_value(t, entasis_c.abi_destruction_connectivity_update(&fixture.workspace, 100, &graph, nil), ok);
	testing.expect_value(t, graph.published, u64(2));
	testing.expect_value(t, graph.batch, first_batch + 1);
	testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&fixture.workspace, first_batch, nil), entasis_c.Entasis_Status(physics.Status.Not_Found));
	testing.expect_value(t, entasis_c.abi_destruction_component_event_members_copy(&fixture.workspace, graph.batch, raw_data(members[:]), 4, &required, nil), ok);
	testing.expect_value(t, required, u64(2));
	testing.expect_value(t, members[0], i32(0));
	testing.expect_value(t, members[1], i32(1));
	testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&fixture.workspace, graph.batch, nil), ok);
	testing.expect_value(t, resource.instances[0].component_count, i32(6));
}
