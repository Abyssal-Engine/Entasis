package destruction_tests

import "base:intrinsics"

import "core:mem"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

// deliberately independent: traverse the original bond array, not the CSR or
// production staging routine. labels are the smallest chunk in each component
connectivity_test_reference :: proc (t: ^testing.T, instance: ^destruction.Instance)
{
	count: int = len(instance.asset.chunks);
	labels: []i32 = make([]i32, count);
	defer delete(labels);
	queue: []i32 = make([]i32, count);
	defer delete(queue);
	seen: []u32 = make([]u32, count);
	defer delete(seen);
	actual_to_reference: []i32 = make([]i32, int(instance.component_count));
	defer delete(actual_to_reference);
	for index: int = 0; index < count; index += 1
	{
		labels[index] = -1;
	}
	for index: int = 0; index < len(actual_to_reference); index += 1
	{
		actual_to_reference[index] = -1;
	}
	reference_count: int = 0;
	for root: int = 0; root < count; root += 1
	{
		if instance.asset.chunks[root].support != .Support || labels[root] >= 0
		{
			continue;
		}
		reference_count += 1;
		labels[root] = i32(root);
		queue[0] = i32(root);
		tail: int = 1;
		for head: int = 0; head < tail; head += 1
		{
			for bond_index: int = 0; bond_index < len(instance.asset.bonds); bond_index += 1
			{
				if (instance.broken_bonds[bond_index >> 6] & (u64(1) << uint(bond_index & 63))) != 0
				{
					continue;
				}
				bond: destruction.Bond = instance.asset.bonds[bond_index];
				neighbor: int = -1;
				if int(bond.a) == int(queue[head])
				{
					neighbor = int(bond.b);
				}
				else if int(bond.b) == int(queue[head])
				{
					neighbor = int(bond.a);
				}
				if neighbor >= 0 && labels[neighbor] < 0
				{
					labels[neighbor] = i32(root);
					queue[tail] = i32(neighbor);
					tail += 1;
				}
			}
		}
		component: destruction.Component_ID = instance.component_by_chunk[root];
		if !testing.expect(t, component >= 0 && int(component) < int(instance.component_count))
		{
			return;
		}
		testing.expect_value(t, actual_to_reference[int(component)], i32(-1));
		actual_to_reference[int(component)] = i32(root);
		for index: int = 0; index < tail; index += 1
		{
			testing.expect_value(t, instance.component_by_chunk[int(queue[index])], component);
		}
	}
	testing.expect_value(t, int(instance.component_count), reference_count);
	member_count: int = 0;
	for component: int = 0; component < int(instance.component_count); component += 1
	{
		range: destruction.Component_Range = instance.components[component];
		if !testing.expect(t, range.start >= 0 && range.count > 0 && int(range.start) + int(range.count) <= len(instance.component_members))
		{
			return;
		}
		for index: int = 0; index < int(range.count); index += 1
		{
			chunk: int = int(instance.component_members[int(range.start) + index]);
			if !testing.expect(t, chunk >= 0 && chunk < count)
			{
				return;
			}
			testing.expect_value(t, labels[chunk], actual_to_reference[component]);
			testing.expect_value(t, instance.component_by_chunk[chunk], destruction.Component_ID(component));
			seen[chunk] += 1;
			member_count += 1;
		}
	}
	testing.expect_value(t, member_count, int(instance.asset.support_chunk_count));
	for chunk: int = 0; chunk < count; chunk += 1
	{
		if instance.asset.chunks[chunk].support == .Support
		{
			testing.expect_value(t, seen[chunk], u32(1));
		}
		else
		{
			testing.expect_value(t, seen[chunk], u32(0));
			testing.expect_value(t, instance.component_by_chunk[chunk], destruction.COMPONENT_ID_NONE);
		}
	}
	testing.expect_value(t, instance.dirty_count, i32(0));
	for word: int = 0; word < len(instance.dirty_component_bits); word += 1
	{
		testing.expect_value(t, instance.dirty_component_bits[word], u64(0));
	}
}

@(test)
batch_breaks_match_reference_components :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [10]destruction.Chunk;
	bonds: [45]destruction.Bond;
	commands: [45]destruction.Damage_Command;
	ring: [45]destruction.Damage_Command;
	memory: [64]u64;
	for topology: int = 0; topology < 4; topology += 1
	{
		for chunk_count: int = 1; chunk_count <= len(chunks); chunk_count += 1
		{
			for index: int = 0; index < chunk_count; index += 1
			{
				chunks[index] = asset_test_chunk();
			}
			bond_count: int = 0;
			for a: int = 0; a < chunk_count; a += 1
			{
				for b: int = a + 1; b < chunk_count; b += 1
				{
					if (topology == 0 && b == a + 1) ||
						(topology == 1 && (b == a + 1 || (a == 0 && b == chunk_count - 1))) ||
						(topology == 2 && b == a + 1 && b != chunk_count / 2 && b < chunk_count - 1) ||
						(topology == 3 && (a + 2 * b) % 3 != 0)
					{
						bonds[bond_count] = asset_test_bond(destruction.Chunk_ID(a), destruction.Chunk_ID(b));
						bond_count += 1;
					}
				}
			}
			asset: destruction.Asset;
			status: destruction.Asset_Status;
			asset, status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:chunk_count], bonds=bonds[:bond_count], shape_slots=fixture.slots[:]});
			if !testing.expect_value(t, status, destruction.Asset_Status.Ok)
			{
				return;
			}
			patterns: int = 1 << uint(min(bond_count, 8));
			for pattern: int = 0; pattern < patterns; pattern += 1
			{
				instances: [1]destruction.Instance;
				id: destruction.Instance_ID;
				instance_status: destruction.Instance_Status;
				id, instance_status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
				if !testing.expect_value(t, instance_status, destruction.Instance_Status.Ok)
				{
					_ = destruction.asset_destroy(&asset);
					return;
				}
				workspace: destruction.Connectivity_Workspace;
				workspace_status: destruction.Connectivity_Status;
				for word: int = 0; word < len(memory); word += 1
				{
					memory[word] = max(u64);
				}
				workspace, workspace_status = destruction.connectivity_workspace_bind(memory[:], chunk_count, chunk_count, chunk_count);
				testing.expect_value(t, workspace_status, destruction.Connectivity_Status.Ok);
				queue: destruction.Damage_Queue;
				queue_status: destruction.Damage_Status;
				queue, queue_status = destruction.damage_queue_bind(instances[:], ring[:]);
				testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
				// two batches exercise damage after IDs have changed, not merely a
				// one-shot static partition. commands repeat in the second batch
				for batch: int = 0; batch < 2; batch += 1
				{
					command_count: int = 0;
					for bond: int = 0; bond < bond_count; bond += 1
					{
						if (pattern & (1 << uint(bond & 7))) != 0 && (batch == 1 || (bond & 1) == 0)
						{
							commands[command_count] = {instance=id, bond=destruction.Bond_ID(bond), amount=5};
							command_count += 1;
						}
					}
					testing.expect_value(t, destruction.damage_enqueue(&queue, commands[:command_count]), destruction.Damage_Status.Ok);
					testing.expect_value(t, destruction.damage_apply(&queue, command_count).status, destruction.Damage_Status.Ok);
					result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], id, &workspace, 10000);
					testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
					connectivity_test_reference(t, &instances[0]);
					for bond: int = 0; bond < bond_count; bond += 1
					{
						expected_health: f32 = 5;
						if (pattern & (1 << uint(bond & 7))) != 0 && (batch == 1 || (bond & 1) == 0)
						{
							expected_health = 0;
						}
						testing.expect_value(t, instances[0].bond_health[bond], expected_health);
					}
				}
				_ = destruction.instance_release(instances[:], id);
			}
			_ = destruction.asset_destroy(&asset);
		}
	}
}

@(test)
connectivity_workspace_admits_counts_and_stale_identity_before_reads :: proc (t: ^testing.T)
{
	memory: [32]u64;
	for index: int = 0; index < len(memory); index += 1
	{
		memory[index] = 0x0123456789abcdef;
	}
	before: [32]u64 = memory;
	workspace: destruction.Connectivity_Workspace;
	status: destruction.Connectivity_Status;
	workspace, status = destruction.connectivity_workspace_bind(memory[:], 0, 2, 2);
	testing.expect_value(t, status, destruction.Connectivity_Status.Invalid_Argument);
	workspace, status = destruction.connectivity_workspace_bind(memory[:], 2, -1, 2);
	testing.expect_value(t, status, destruction.Connectivity_Status.Invalid_Argument);
	workspace, status = destruction.connectivity_workspace_bind(memory[:], 2, 2, -1);
	testing.expect_value(t, status, destruction.Connectivity_Status.Invalid_Argument);
	workspace, status = destruction.connectivity_workspace_bind(memory[:], max(int), 2, 2);
	testing.expect_value(t, status, destruction.Connectivity_Status.Capacity_Missing);
	workspace, status = destruction.connectivity_workspace_bind(memory[:], 2, max(int), 2);
	testing.expect_value(t, status, destruction.Connectivity_Status.Capacity_Missing);
	workspace, status = destruction.connectivity_workspace_bind(memory[:], 2, 2, max(int));
	testing.expect_value(t, status, destruction.Connectivity_Status.Capacity_Missing);
	workspace, status = destruction.connectivity_workspace_bind(memory[:1], 2, 2, 2);
	testing.expect_value(t, status, destruction.Connectivity_Status.Capacity_Missing);
	workspace, status = destruction.connectivity_workspace_bind(memory[:1], 2, 0, 0);
	testing.expect_value(t, status, destruction.Connectivity_Status.Ok);
	testing.expect_value(t, len(workspace.members), 0);
	testing.expect_value(t, len(workspace.changes), 0);
	testing.expect_value(t, memory, before);
	instances: [1]destruction.Instance;
	result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], {slot=-1}, nil, 1);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Stale_Instance);
	result = destruction.connectivity_update(instances[:], {slot=1}, nil, 1);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Stale_Instance);
	result = destruction.connectivity_update(instances[:], {}, nil, 1);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Stale_Instance);
	result = destruction.connectivity_update(instances[:], {}, nil, -1);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Invalid_Argument);
}

@(test)
connectivity_budget_and_capacity_retry_preserve_complete_instance :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [6]destruction.Chunk;
	bonds: [5]destruction.Bond;
	for index: int = 0; index < len(chunks); index += 1
	{
		chunks[index] = asset_test_chunk();
		if index < len(bonds)
		{
			bonds[index] = asset_test_bond(destruction.Chunk_ID(index), destruction.Chunk_ID(index + 1));
		}
	}
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	instances: [1]destruction.Instance;
	defer damage_test_release_instances(instances[:]);
	id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	id, instance_status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
	if !testing.expect_value(t, instance_status, destruction.Instance_Status.Ok)
	{
		return;
	}
	ring: [2]destruction.Damage_Command;
	input: [2]destruction.Damage_Command = {{instance=id, bond=1, amount=5}, {instance=id, bond=3, amount=5}};
	queue: destruction.Damage_Queue;
	queue_status: destruction.Damage_Status;
	queue, queue_status = destruction.damage_queue_bind(instances[:], ring[:]);
	testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[:]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 2).broken, 2);
	bytes: []u8 = instances[0].storage.memory[:int(instances[0].storage.length)];
	snapshot: []u8 = make([]u8, len(bytes));
	defer delete(snapshot);
	intrinsics.mem_copy_non_overlapping(raw_data(snapshot), raw_data(bytes), min(len(snapshot), len(bytes)) * size_of((bytes)[0]));
	memory: [64]u64;
	workspace: destruction.Connectivity_Workspace;
	status: destruction.Connectivity_Status;
	for variant: int = 0; variant < 5; variant += 1
	{
		chunk_capacity: int = 6;
		member_capacity: int = 6;
		change_capacity: int = 6;
		switch variant
		{
			case 0: chunk_capacity = 5;
			case 1: member_capacity = 5;
			case 2: change_capacity = 0;
			case 3: change_capacity = 1;
			case 4: change_capacity = 2;
		}
		workspace, status = destruction.connectivity_workspace_bind(memory[:], chunk_capacity, member_capacity, change_capacity);
		testing.expect_value(t, status, destruction.Connectivity_Status.Ok);
		result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], id, &workspace, 1000);
		testing.expect_value(t, result.status, destruction.Connectivity_Status.Capacity_Missing);
		testing.expect_value(t, result.processed, 0);
		testing.expect_value(t, result.published, 0);
		testing.expect_value(t, mem.compare(bytes, snapshot), 0);
		testing.expect_value(t, instances[0].dirty_count, i32(1));
		testing.expect_value(t, instances[0].component_count, i32(1));
	}
	workspace, status = destruction.connectivity_workspace_bind(memory[:], 6, 6, 6);
	testing.expect_value(t, status, destruction.Connectivity_Status.Ok);
	// exact work is 3*6 member operations + 10 directed edges + 3 pieces
	// every insufficient budget, including a fully traversed but uncommitted
	// source, must preserve every byte of published and unused instance memory
	for budget: int = 0; budget < 31; budget += 1
	{
		result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], id, &workspace, budget);
		testing.expect_value(t, result.status, destruction.Connectivity_Status.Work_Remaining);
		testing.expect(t, result.work <= budget);
		testing.expect_value(t, result.processed, 0);
		testing.expect_value(t, result.published, 0);
		testing.expect_value(t, mem.compare(bytes, snapshot), 0);
		testing.expect_value(t, instances[0].dirty_count, i32(1));
		testing.expect_value(t, instances[0].component_count, i32(1));
	}
	result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], id, &workspace, 31);
	testing.expect_value(t, result, destruction.Connectivity_Result{status=.Ok, processed=1, published=3, work=31});
	connectivity_test_reference(t, &instances[0]);
	// no pending work does not inspect scratch or require positive budget
	testing.expect_value(t, destruction.connectivity_update(instances[:], id, nil, 0), destruction.Connectivity_Result{});
	// invalidate scratch via a real later break, stop, then break another bond
	// before retry. there is no stale staged partition to publish
	input[0].bond = 0;
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[:1]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 1).broken, 1);
	result = destruction.connectivity_update(instances[:], id, &workspace, 1);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Work_Remaining);
	input[0].bond = 2;
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[:1]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 1).broken, 1);
	result = destruction.connectivity_update(instances[:], id, &workspace, 1000);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
	testing.expect_value(t, result.processed, 2);
	testing.expect_value(t, result.published, 4);
	connectivity_test_reference(t, &instances[0]);
	old: destruction.Instance_ID = id;
	testing.expect_value(t, destruction.instance_release(instances[:], id), destruction.Instance_Status.Ok);
	id, instance_status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	testing.expect_value(t, destruction.connectivity_update(instances[:], old, nil, 100).status, destruction.Connectivity_Status.Stale_Instance);
	testing.expect_value(t, instances[0].component_count, i32(1));
	testing.expect_value(t, instances[0].dirty_count, i32(0));
}

@(test)
connectivity_partial_publication_preserves_untouched_ranges_and_anchor_tags :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [9]destruction.Chunk;
	for index: int = 0; index < len(chunks); index += 1
	{
		chunks[index] = asset_test_chunk();
	}
	chunks[0].anchor = .World;
	chunks[5].anchor = .World;
	bonds: [5]destruction.Bond = {asset_test_bond(0, 1), asset_test_bond(1, 2), asset_test_bond(3, 4), asset_test_bond(4, 5), asset_test_bond(6, 7)};
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	instances: [1]destruction.Instance;
	defer damage_test_release_instances(instances[:]);
	id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	id, instance_status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
	if !testing.expect_value(t, instance_status, destruction.Instance_Status.Ok)
	{
		return;
	}
	ring: [2]destruction.Damage_Command;
	input: [2]destruction.Damage_Command = {{instance=id, bond=0, amount=5}, {instance=id, bond=3, amount=5}};
	queue: destruction.Damage_Queue;
	queue_status: destruction.Damage_Status;
	queue, queue_status = destruction.damage_queue_bind(instances[:], ring[:]);
	testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[:]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 2).broken, 2);
	before_ranges: [4]destruction.Component_Range;
	intrinsics.mem_copy_non_overlapping(raw_data(before_ranges[:]), raw_data(instances[0].components[:4]), min(len(before_ranges[:]), len(instances[0].components[:4])) * size_of((instances[0].components[:4])[0]));
	memory: [64]u64;
	workspace: destruction.Connectivity_Workspace;
	status: destruction.Connectivity_Status;
	workspace, status = destruction.connectivity_workspace_bind(memory[:], 9, 3, 2);
	testing.expect_value(t, status, destruction.Connectivity_Status.Ok);
	result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], id, &workspace, 1000);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Capacity_Missing);
	testing.expect_value(t, result.processed, 1);
	testing.expect_value(t, result.published, 2);
	testing.expect_value(t, workspace.changes[0], destruction.Component_Change{source=1, component=1, range={start=3, count=2}, anchor=.Free});
	testing.expect_value(t, workspace.changes[1], destruction.Component_Change{source=1, component=4, range={start=5, count=1}, anchor=.World});
	testing.expect_value(t, instances[0].components[0], before_ranges[0]);
	testing.expect_value(t, instances[0].components[2], before_ranges[2]);
	testing.expect_value(t, instances[0].components[3], before_ranges[3]);
	testing.expect_value(t, instances[0].component_count, i32(5));
	testing.expect_value(t, instances[0].dirty_count, i32(1));
	testing.expect_value(t, instances[0].dirty_components[0], destruction.Component_ID(0));
	testing.expect_value(t, instances[0].dirty_component_bits[0], u64(1));
	for index: int = 0; index < 9; index += 1
	{
		testing.expect_value(t, instances[0].component_members[index], destruction.Chunk_ID(index));
	}
	// a new break in the unpublished component joins its pending dirty entry
	input[0].bond = 1;
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[:1]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 1).broken, 1);
	result = destruction.connectivity_update(instances[:], id, &workspace, 1000);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Capacity_Missing);
	testing.expect_value(t, result.published, 0);
	workspace, status = destruction.connectivity_workspace_bind(memory[:], 9, 3, 3);
	testing.expect_value(t, status, destruction.Connectivity_Status.Ok);
	result = destruction.connectivity_update(instances[:], id, &workspace, 1000);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
	testing.expect_value(t, result.published, 3);
	testing.expect_value(t, workspace.changes[0].component, destruction.Component_ID(0));
	testing.expect_value(t, workspace.changes[0].anchor, destruction.Chunk_Anchor.World);
	testing.expect_value(t, workspace.changes[1].component, destruction.Component_ID(5));
	testing.expect_value(t, workspace.changes[2].component, destruction.Component_ID(6));
	connectivity_test_reference(t, &instances[0]);
	// a newly published component may become dirty again using the existing
	// damage producer, without stale dirty bits or movement of the other pieces
	input[0].bond = 2;
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[:1]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 1).broken, 1);
	result = destruction.connectivity_update(instances[:], id, &workspace, 1000);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
	testing.expect_value(t, result.published, 2);
	testing.expect_value(t, instances[0].component_count, i32(8));
	testing.expect_value(t, instances[0].components[4], destruction.Component_Range{start=5, count=1});
	connectivity_test_reference(t, &instances[0]);
	// exhaust work immediately after one complete publication. the valid output
	// prefix and remaining dirty component have the same retry semantics as
	// capacity exhaustion. no already processed damage is queued again
	testing.expect_value(t, destruction.instance_release(instances[:], id), destruction.Instance_Status.Ok);
	id, instance_status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	input = {{instance=id, bond=0, amount=5}, {instance=id, bond=3, amount=5}};
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[:]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 2).broken, 2);
	result = destruction.connectivity_update(instances[:], id, &workspace, 15);
	testing.expect_value(t, result, destruction.Connectivity_Result{status=.Work_Remaining, processed=1, published=2, work=15});
	testing.expect_value(t, instances[0].dirty_count, i32(1));
	testing.expect_value(t, workspace.changes[0].source, destruction.Component_ID(1));
	result = destruction.connectivity_update(instances[:], id, &workspace, 15);
	testing.expect_value(t, result, destruction.Connectivity_Result{status=.Ok, processed=1, published=2, work=15});
	testing.expect_value(t, workspace.changes[0].source, destruction.Component_ID(0));
	connectivity_test_reference(t, &instances[0]);
}

@(test)
connectivity_hierarchy_and_sparse_large_ids_visit_only_dirty_members :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	for variant: int = 0; variant < 2; variant += 1
	{
		chunk_count: int = 6;
		first: int = 1;
		if variant == 1
		{
			chunk_count = 65540;
			first = 65535;
		}
		chunks: []destruction.Chunk = make([]destruction.Chunk, chunk_count);
		for index: int = 0; index < len(chunks); index += 1
		{
			chunks[index] = asset_test_chunk();
		}
		if variant == 0
		{
			chunks[0] = asset_test_chunk(destruction.CHUNK_ID_NONE, .None);
			for index: int = 1; index < len(chunks); index += 1
			{
				chunks[index].parent = 0;
			}
		}
		chunks[first].anchor = .World;
		bonds: [4]destruction.Bond;
		for index: int = 0; index < len(bonds); index += 1
		{
			bonds[index] = asset_test_bond(destruction.Chunk_ID(first + index), destruction.Chunk_ID(first + index + 1));
		}
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks, bonds=bonds[:], shape_slots=fixture.slots[:]});
		delete(chunks);
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		instances: [1]destruction.Instance;
		id: destruction.Instance_ID;
		instance_status: destruction.Instance_Status;
		id, instance_status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
		if !testing.expect_value(t, instance_status, destruction.Instance_Status.Ok)
		{
			_ = destruction.asset_destroy(&asset);
			return;
		}
		layout: destruction.Connectivity_Layout;
		status: destruction.Connectivity_Status;
		layout, status = destruction.connectivity_storage_layout(chunk_count, 5, 5);
		testing.expect_value(t, status, destruction.Connectivity_Status.Ok);
		memory: []u64 = make([]u64, layout.word_count + 2);
		for word: int = 0; word < len(memory); word += 1
		{
			memory[word] = 0x123456789abcdef0;
		}
		workspace: destruction.Connectivity_Workspace;
		workspace, status = destruction.connectivity_workspace_bind(memory[1:1 + layout.word_count], chunk_count, 5, 5);
		testing.expect_value(t, status, destruction.Connectivity_Status.Ok);
		ring: [4]destruction.Damage_Command;
		input: [4]destruction.Damage_Command;
		queue: destruction.Damage_Queue;
		queue_status: destruction.Damage_Status;
		queue, queue_status = destruction.damage_queue_bind(instances[:], ring[:]);
		testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
		input[0] = {instance=id, bond=1, amount=5};
		testing.expect_value(t, destruction.damage_enqueue(&queue, input[:1]), destruction.Damage_Status.Ok);
		testing.expect_value(t, destruction.damage_apply(&queue, 1).broken, 1);
		result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], id, &workspace, 25);
		testing.expect_value(t, result, destruction.Connectivity_Result{status=.Ok, processed=1, published=2, work=25});
		testing.expect_value(t, workspace.changes[0].anchor, destruction.Chunk_Anchor.World);
		testing.expect_value(t, workspace.changes[1].anchor, destruction.Chunk_Anchor.Free);
		testing.expect_value(t, memory[0], u64(0x123456789abcdef0));
		testing.expect_value(t, memory[len(memory) - 1], u64(0x123456789abcdef0));
		if variant == 0
		{
			connectivity_test_reference(t, &instances[0]);
		}
		else
		{
			// the same work count as the tiny hierarchy despite 65,535 unrelated
			// components. old ranges and scratch visit words are preserved
			for index: int = 0; index < first; index += 1
			{
				testing.expect_value(t, instances[0].component_by_chunk[index], destruction.Component_ID(index));
				testing.expect_value(t, instances[0].component_members[index], destruction.Chunk_ID(index));
				testing.expect_value(t, instances[0].components[index], destruction.Component_Range{start=i32(index), count=1});
			}
			for word: int = 0; word < first >> 6; word += 1
			{
				testing.expect_value(t, workspace.visited[word], u64(0x123456789abcdef0));
			}
			testing.expect_value(t, instances[0].component_count, i32(65537));
			testing.expect_value(t, instances[0].component_by_chunk[65535], destruction.Component_ID(65535));
			testing.expect_value(t, instances[0].component_by_chunk[65539], destruction.Component_ID(65536));
		}
		for index: int = 0; index < len(input); index += 1
		{
			input[index] = {instance=id, bond=destruction.Bond_ID(index), amount=5};
		}
		testing.expect_value(t, destruction.damage_enqueue(&queue, input[:]), destruction.Damage_Status.Ok);
		testing.expect_value(t, destruction.damage_apply(&queue, 4).broken, 3);
		result = destruction.connectivity_update(instances[:], id, &workspace, 100);
		testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
		testing.expect_value(t, result.processed, 2);
		testing.expect_value(t, result.published, 5);
		testing.expect_value(t, instances[0].component_count, asset.support_chunk_count);
		testing.expect_value(t, instances[0].dirty_count, i32(0));
		for word: int = 0; word < len(instances[0].dirty_component_bits); word += 1
		{
			testing.expect_value(t, instances[0].dirty_component_bits[word], u64(0));
		}
		for chunk: int = first; chunk < chunk_count; chunk += 1
		{
			range: destruction.Component_Range = instances[0].components[int(instances[0].component_by_chunk[chunk])];
			testing.expect_value(t, range.count, i32(1));
			testing.expect_value(t, instances[0].component_members[int(range.start)], destruction.Chunk_ID(chunk));
		}
		delete(memory);
		_ = destruction.instance_release(instances[:], id);
		_ = destruction.asset_destroy(&asset);
	}
}

@(test)
connectivity_hot_retries_and_publication_make_zero_allocator_requests :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [33]destruction.Chunk;
	bonds: [32]destruction.Bond;
	for index: int = 0; index < len(chunks); index += 1
	{
		chunks[index] = asset_test_chunk();
		if index < len(bonds)
		{
			bonds[index] = asset_test_bond(destruction.Chunk_ID(index), destruction.Chunk_ID(index + 1));
		}
	}
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
	allocator: mem.Allocator = {procedure=asset_test_allocator, data=&probe};
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, allocator, 128, 1), physics.Status.Ok)
	{
		return;
	}
	instances: [1]destruction.Instance;
	id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	id, instance_status = destruction.instance_reserve(instances[:], 0, &ctx, &asset);
	if !testing.expect_value(t, instance_status, destruction.Instance_Status.Ok)
	{
		_ = cooking.cooking_context_destroy(&ctx);
		return;
	}
	memory: [64]u64;
	workspace: destruction.Connectivity_Workspace;
	status: destruction.Connectivity_Status;
	workspace, status = destruction.connectivity_workspace_bind(memory[:], 33, 33, 2);
	testing.expect_value(t, status, destruction.Connectivity_Status.Ok);
	ring: [1]destruction.Damage_Command;
	queue: destruction.Damage_Queue;
	queue_status: destruction.Damage_Status;
	queue, queue_status = destruction.damage_queue_bind(instances[:], ring[:]);
	testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
	input: [1]destruction.Damage_Command;
	probe.requests = 0;
	probe.fail_at = 1;
	saved_allocator: mem.Allocator = context.allocator;
	context.allocator = allocator;
	errors: int = 0;
	for edge: int = 0; edge < len(bonds); edge += 1
	{
		input[0] = {instance=id, bond=destruction.Bond_ID(edge), amount=5};
		if destruction.damage_enqueue(&queue, input[:]) != .Ok || destruction.damage_apply(&queue, 1).broken != 1
		{
			errors += 1;
		}
		stopped: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], id, &workspace, 0);
		if stopped.status != .Work_Remaining || stopped.processed != 0 || stopped.published != 0
		{
			errors += 1;
		}
		result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], id, &workspace, 1000);
		if result.status != .Ok || result.processed != 1 || result.published != 2
		{
			errors += 1;
		}
	}
	context.allocator = saved_allocator;
	testing.expect_value(t, errors, 0);
	testing.expect_value(t, probe.requests, 0);
	testing.expect_value(t, instances[0].component_count, i32(33));
	connectivity_test_reference(t, &instances[0]);
	testing.expect_value(t, destruction.instance_release(instances[:], id), destruction.Instance_Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	testing.expect_value(t, probe.requests, 0);
	testing.expect_value(t, len(tracker.allocation_map), 0);
}

Connectivity_Test_Job :: struct
{
	instances: []destruction.Instance,
	id: destruction.Instance_ID,
	offset, errors, processed, published: int,
	memory: [64]u64,
	ring: [1]destruction.Damage_Command,
}

// real mutable work, each worker owns a separate instance, command backing and
// graph scratch. no pool operation or allocator occurs in this worker phase
connectivity_test_worker :: proc (data: rawptr)
{
	job: ^Connectivity_Test_Job = (^Connectivity_Test_Job)(data);
	workspace: destruction.Connectivity_Workspace;
	status: destruction.Connectivity_Status;
	workspace, status = destruction.connectivity_workspace_bind(job.memory[:], 65, 65, 2);
	if status != .Ok
	{
		job.errors += 1;
		return;
	}
	queue: destruction.Damage_Queue;
	queue_status: destruction.Damage_Status;
	queue, queue_status = destruction.damage_queue_bind(job.instances, job.ring[:]);
	if queue_status != .Ok
	{
		job.errors += 1;
		return;
	}
	input: [1]destruction.Damage_Command;
	for index: int = 0; index < 64; index += 1
	{
		input[0] = {instance=job.id, bond=destruction.Bond_ID((index + job.offset) & 63), amount=5};
		if destruction.damage_enqueue(&queue, input[:]) != .Ok || destruction.damage_apply(&queue, 1).broken != 1
		{
			job.errors += 1;
			return;
		}
		result: destruction.Connectivity_Result = destruction.connectivity_update(job.instances, job.id, &workspace, 10000);
		if result.status != .Ok || result.processed != 1 || result.published != 2
		{
			job.errors += 1;
			return;
		}
		job.processed += result.processed;
		job.published += result.published;
	}
}

@(test)
connectivity_disjoint_workers_share_only_immutable_topology :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [65]destruction.Chunk;
	bonds: [64]destruction.Bond;
	for index: int = 0; index < len(chunks); index += 1
	{
		chunks[index] = asset_test_chunk();
		if index < len(bonds)
		{
			bonds[index] = asset_test_bond(destruction.Chunk_ID(index), destruction.Chunk_ID(index + 1));
		}
	}
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	instances: [4]destruction.Instance;
	defer damage_test_release_instances(instances[:]);
	jobs: [4]Connectivity_Test_Job;
	workers: [4]^thread.Thread;
	for slot: int = 0; slot < len(instances); slot += 1
	{
		status: destruction.Instance_Status;
		jobs[slot].id, status = destruction.instance_reserve(instances[:], slot, &fixture.ctx, &asset);
		if !testing.expect_value(t, status, destruction.Instance_Status.Ok)
		{
			return;
		}
		jobs[slot].instances = instances[:];
		jobs[slot].offset = slot * 13;
	}
	started: int = 0;
	for slot: int = 0; slot < len(jobs); slot += 1
	{
		workers[slot] = thread.create_and_start_with_data(&jobs[slot], connectivity_test_worker);
		if !testing.expect(t, workers[slot] != nil)
		{
			break;
		}
		started += 1;
	}
	for slot: int = 0; slot < started; slot += 1
	{
		thread.join(workers[slot]);
		thread.destroy(workers[slot]);
		testing.expect_value(t, jobs[slot].errors, 0);
		testing.expect_value(t, jobs[slot].processed, 64);
		testing.expect_value(t, jobs[slot].published, 128);
		connectivity_test_reference(t, &instances[slot]);
	}
	testing.expect_value(t, asset.bonds[0].strength, f32(5));
	testing.expect_value(t, asset.support_chunk_count, i32(65));
}

@(test)
connectivity_long_chain_reaches_full_component_capacity_without_recursion :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunk_count: int = 65540;
	chunks: []destruction.Chunk = make([]destruction.Chunk, chunk_count);
	defer delete(chunks);
	bonds: []destruction.Bond = make([]destruction.Bond, chunk_count - 1);
	defer delete(bonds);
	for index: int = 0; index < chunk_count; index += 1
	{
		chunks[index] = asset_test_chunk();
		if index < len(bonds)
		{
			bonds[index] = asset_test_bond(destruction.Chunk_ID(index), destruction.Chunk_ID(index + 1));
		}
	}
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks, bonds=bonds, shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	instances: [1]destruction.Instance;
	defer damage_test_release_instances(instances[:]);
	id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	id, instance_status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
	if !testing.expect_value(t, instance_status, destruction.Instance_Status.Ok)
	{
		return;
	}
	layout: destruction.Connectivity_Layout;
	status: destruction.Connectivity_Status;
	layout, status = destruction.connectivity_storage_layout(chunk_count, chunk_count, chunk_count);
	testing.expect_value(t, status, destruction.Connectivity_Status.Ok);
	memory: []u64 = make([]u64, layout.word_count);
	defer delete(memory);
	workspace: destruction.Connectivity_Workspace;
	workspace, status = destruction.connectivity_workspace_bind(memory, chunk_count, chunk_count, chunk_count);
	testing.expect_value(t, status, destruction.Connectivity_Status.Ok);
	ring: []destruction.Damage_Command = make([]destruction.Damage_Command, chunk_count / 2);
	defer delete(ring);
	input: []destruction.Damage_Command = make([]destruction.Damage_Command, chunk_count / 2);
	defer delete(input);
	queue: destruction.Damage_Queue;
	queue_status: destruction.Damage_Status;
	queue, queue_status = destruction.damage_queue_bind(instances[:], ring);
	testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
	for batch: int = 0; batch < 2; batch += 1
	{
		command_count: int = 0;
		for edge: int = batch; edge < len(bonds); edge += 2
		{
			input[command_count] = {instance=id, bond=destruction.Bond_ID(edge), amount=5};
			command_count += 1;
		}
		testing.expect_value(t, destruction.damage_enqueue(&queue, input[:command_count]), destruction.Damage_Status.Ok);
		testing.expect_value(t, destruction.damage_apply(&queue, command_count).broken, command_count);
		result: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], id, &workspace, 1000000);
		testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
		if batch == 0
		{
			testing.expect_value(t, result.processed, 1);
			testing.expect_value(t, result.published, chunk_count / 2 + 1);
			testing.expect_value(t, result.work, 5 * chunk_count - 2 + result.published);
			for chunk: int = 0; chunk < chunk_count; chunk += 1
			{
				component: destruction.Component_ID = instances[0].component_by_chunk[chunk];
				testing.expect_value(t, component, destruction.Component_ID((chunk + 1) / 2));
			}
		}
		else
		{
			testing.expect_value(t, result.processed, command_count);
			testing.expect_value(t, result.published, command_count * 2);
			testing.expect_value(t, result.work, command_count * 12);
			testing.expect_value(t, int(instances[0].component_count), chunk_count);
			for chunk: int = 0; chunk < chunk_count; chunk += 1
			{
				range: destruction.Component_Range = instances[0].components[int(instances[0].component_by_chunk[chunk])];
				testing.expect_value(t, range.count, i32(1));
				testing.expect_value(t, instances[0].component_members[int(range.start)], destruction.Chunk_ID(chunk));
			}
		}
		testing.expect_value(t, instances[0].dirty_count, i32(0));
		for word: int = 0; word < len(instances[0].dirty_component_bits); word += 1
		{
			testing.expect_value(t, instances[0].dirty_component_bits[word], u64(0));
		}
	}
}
