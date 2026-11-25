package destruction_tests

import memory "entasis:memory"

import "core:math"
import "core:mem"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

// fixtures reuse the D12 cooking/asset producers. cleanup reads only live slots
damage_test_release_instances :: proc (instances: []destruction.Instance)
{
	for slot: int = 0; slot < len(instances); slot += 1
	{
		if instances[slot].state == .Live
		{
			_ = destruction.instance_release(instances, {slot=i32(slot), generation=instances[slot].generation});
		}
	}
}

@(test)
damage_capacity_and_generation_fail_before_mutation :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [3]destruction.Chunk = {asset_test_chunk(), asset_test_chunk(), asset_test_chunk()};
	bonds: [2]destruction.Bond = {asset_test_bond(0, 1), asset_test_bond(1, 2)};
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	// reuse against different topology with no bonds. a stale command must
	// reject the generation before any now-invalid old bond index is read
	replacement: destruction.Asset;
	replacement, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&replacement);
	instances: [3]destruction.Instance;
	defer damage_test_release_instances(instances[:]);
	ids: [2]destruction.Instance_ID;
	for slot: int = 0; slot < len(ids); slot += 1
	{
		status: destruction.Instance_Status;
		ids[slot], status = destruction.instance_reserve(instances[:], slot, &fixture.ctx, &asset);
		if !testing.expect_value(t, status, destruction.Instance_Status.Ok)
		{
			return;
		}
	}
	ring: [4]destruction.Damage_Command;
	for index: int = 0; index < len(ring); index += 1
	{
		ring[index].sequence = u64(0xfeed + index);
	}
	queue: destruction.Damage_Queue;
	queue_status: destruction.Damage_Status;
	queue, queue_status = destruction.damage_queue_bind(instances[:], ring[:]);
	testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
	input: [4]destruction.Damage_Command;
	for index: int = 0; index < len(input); index += 1
	{
		input[index] = {instance=ids[0], sequence=u64(90 - index), bond=0, amount=1};
	}
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[:1]), destruction.Damage_Status.Ok);
	before: [4]destruction.Damage_Command = ring;
	for variant: int = 0; variant < 13; variant += 1
	{
		batch: [3]destruction.Damage_Command = {input[0], input[1], input[2]};
		expected: destruction.Damage_Status = .Invalid_Command;
		switch variant
		{
			case 0: batch[2].amount = 0;
			case 1: batch[2].amount = -1;
			case 2: batch[2].amount = math.nan_f32();
			case 3: batch[2].amount = math.inf_f32(1);
			case 4: batch[2].amount = math.inf_f32(-1);
			case 5: batch[2].amount = -f32(0);
			case 6: batch[2].bond = -1;
			case 7: batch[2].bond = 2;
			case 8:
				batch[2].instance.generation = 0;
				expected = .Stale_Instance;
			case 9:
				batch[2].instance.generation += 1;
				expected = .Stale_Instance;
			case 10:
				batch[2].instance.slot = -1;
				expected = .Stale_Instance;
			case 11:
				batch[2].instance.slot = i32(len(instances));
				expected = .Stale_Instance;
			case 12:
				batch[2].instance.slot = 2;
				expected = .Stale_Instance;
		}
		testing.expectf(t, destruction.damage_enqueue(&queue, batch[:]) == expected, "variant=%d", variant);
		testing.expect_value(t, ring, before);
		testing.expect_value(t, queue.count, 1);
		testing.expect_value(t, queue.head, 0);
		testing.expect_value(t, instances[0].bond_health[0], f32(5));
		testing.expect_value(t, instances[0].dirty_count, i32(0));
	}
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[:]), destruction.Damage_Status.Capacity_Missing);
	testing.expect_value(t, destruction.damage_enqueue(&queue, ring[:1]), destruction.Damage_Status.Invalid_Argument);
	testing.expect_value(t, ring, before);
	result: destruction.Damage_Result = destruction.damage_apply(&queue, 1);
	testing.expect_value(t, result, destruction.Damage_Result{status=.Ok, processed=1});
	testing.expect_value(t, instances[0].bond_health[0], f32(4));
	// a valid prefix must stay applied, while a stale middle and the suffix stay
	// queued. reusing the same numeric slot must not touch the new instance
	input[0] = {instance=ids[1], sequence=70, bond=0, amount=1};
	input[1] = {instance=ids[0], sequence=1, bond=0, amount=3};
	input[2] = {instance=ids[1], sequence=70, bond=0, amount=2};
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[:3]), destruction.Damage_Status.Ok);
	old: destruction.Instance_ID = ids[0];
	testing.expect_value(t, destruction.instance_release(instances[:], old), destruction.Instance_Status.Ok);
	status: destruction.Instance_Status;
	ids[0], status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &replacement);
	testing.expect_value(t, status, destruction.Instance_Status.Ok);
	testing.expect_value(t, ids[0].generation, old.generation + 1);
	result = destruction.damage_apply(&queue, 3);
	testing.expect_value(t, result, destruction.Damage_Result{status=.Stale_Instance, processed=1});
	testing.expect_value(t, queue.count, 2);
	testing.expect_value(t, ring[queue.head], input[1]);
	testing.expect_value(t, len(instances[0].bond_health), 0);
	testing.expect_value(t, len(instances[0].broken_bonds), 0);
	testing.expect_value(t, instances[0].dirty_count, i32(0));
	testing.expect_value(t, instances[1].bond_health[0], f32(4));
	result = destruction.damage_apply(&queue, 3);
	testing.expect_value(t, result, destruction.Damage_Result{status=.Stale_Instance});
	testing.expect_value(t, destruction.damage_discard(&queue, 1), destruction.Damage_Status.Ok);
	result = destruction.damage_apply(&queue, 3);
	testing.expect_value(t, result, destruction.Damage_Result{status=.Ok, processed=1});
	testing.expect_value(t, instances[1].bond_health[0], f32(2));
	testing.expect_value(t, destruction.damage_enqueue(&queue, input[1:2]), destruction.Damage_Status.Stale_Instance);
	testing.expect_value(t, destruction.instance_release(instances[:], old), destruction.Instance_Status.Stale_Instance);
	resolved: ^destruction.Instance;
	resolved, status = destruction.instance_resolve(instances[:], old);
	testing.expect_value(t, status, destruction.Instance_Status.Stale_Instance);
	testing.expect_value(t, resolved, nil);
}

@(test)
damage_fifo_wrap_budget_and_dirty_dedup_match_ordered_reference :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [6]destruction.Chunk;
	for index: int = 0; index < len(chunks); index += 1
	{
		chunks[index] = asset_test_chunk();
	}
	bonds: [3]destruction.Bond = {asset_test_bond(0, 1), asset_test_bond(1, 2), asset_test_bond(3, 4)};
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	instances: [2]destruction.Instance;
	defer damage_test_release_instances(instances[:]);
	ids: [2]destruction.Instance_ID;
	for slot: int = 0; slot < len(ids); slot += 1
	{
		status: destruction.Instance_Status;
		ids[slot], status = destruction.instance_reserve(instances[:], slot, &fixture.ctx, &asset);
		if !testing.expect_value(t, status, destruction.Instance_Status.Ok)
		{
			return;
		}
	}
	commands: [6]destruction.Damage_Command = {
		{instance=ids[0], sequence=80, bond=0, amount=1},
		{instance=ids[0], sequence=5, bond=1, amount=3},
		{instance=ids[0], sequence=0, bond=0, amount=4},
		{instance=ids[0], sequence=80, bond=2, amount=5},
		{instance=ids[0], sequence=6, bond=1, amount=2},
		{instance=ids[0], sequence=0, bond=0, amount=f32(math.F32_MAX)},
	};
	ring: [3]destruction.Damage_Command;
	queue: destruction.Damage_Queue;
	queue_status: destruction.Damage_Status;
	queue, queue_status = destruction.damage_queue_bind(instances[:], ring[:]);
	testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
	expected: [3]f32 = {5, 5, 5};
	enqueued, consumed, total_broken: int;
	for consumed < len(commands)
	{
		// initial two entries then full batches force a wrapped two-span write
		count: int = min(len(commands) - enqueued, len(ring) - queue.count);
		if enqueued == 0
		{
			count = 2;
		}
		testing.expect_value(t, destruction.damage_enqueue(&queue, commands[enqueued:enqueued + count]), destruction.Damage_Status.Ok);
		enqueued += count;
		before: [3]destruction.Damage_Command = ring;
		before_count: int = queue.count;
		before_head: int = queue.head;
		testing.expect_value(t, destruction.damage_apply(&queue, 0), destruction.Damage_Result{status=.Work_Remaining});
		testing.expect_value(t, destruction.damage_apply(&queue, -1), destruction.Damage_Result{status=.Invalid_Argument});
		testing.expect_value(t, destruction.damage_discard(&queue, -1), destruction.Damage_Status.Invalid_Argument);
		testing.expect_value(t, destruction.damage_discard(&queue, queue.count + 1), destruction.Damage_Status.Invalid_Argument);
		testing.expect_value(t, queue.head, before_head);
		testing.expect_value(t, queue.count, before_count);
		testing.expect_value(t, ring, before);
		command: destruction.Damage_Command = commands[consumed];
		testing.expect_value(t, ring[queue.head], command);
		old: f32 = expected[int(command.bond)];
		expected[int(command.bond)] -= command.amount;
		if expected[int(command.bond)] < 0
		{
			expected[int(command.bond)] = 0;
		}
		broken: int = 0;
		if old > 0 && expected[int(command.bond)] == 0
		{
			broken = 1;
		}
		result: destruction.Damage_Result = destruction.damage_apply(&queue, 1);
		testing.expect_value(t, result.processed, 1);
		testing.expect_value(t, result.broken, broken);
		total_broken += result.broken;
		for bond: int = 0; bond < len(expected); bond += 1
		{
			testing.expect_value(t, instances[0].bond_health[bond], expected[bond]);
			testing.expect_value(t, instances[1].bond_health[bond], f32(5));
		}
		consumed += 1;
	}
	testing.expect_value(t, total_broken, 3);
	testing.expect_value(t, instances[0].broken_bonds[0], u64(7));
	testing.expect_value(t, instances[0].dirty_count, i32(2));
	testing.expect_value(t, instances[0].dirty_components[0], destruction.Component_ID(0));
	testing.expect_value(t, instances[0].dirty_components[1], destruction.Component_ID(1));
	testing.expect_value(t, instances[0].dirty_component_bits[0], u64(3));
	testing.expect_value(t, instances[0].component_count, i32(3));
	testing.expect_value(t, instances[1].dirty_count, i32(0));
	testing.expect_value(t, instances[1].broken_bonds[0], u64(0));
	testing.expect_value(t, destruction.damage_apply(&queue, max(int)), destruction.Damage_Result{status=.Ok});
	// zero queue capacity remains usable and allocation-free, but admits nothing
	queue, queue_status = destruction.damage_queue_bind(instances[:], nil);
	testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_enqueue(&queue, commands[:1]), destruction.Damage_Status.Capacity_Missing);
	testing.expect_value(t, destruction.damage_enqueue(&queue, nil), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_discard(&queue, 0), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 10), destruction.Damage_Result{status=.Ok});
	_, queue_status = destruction.damage_queue_bind(nil, ring[:]);
	testing.expect_value(t, queue_status, destruction.Damage_Status.Invalid_Argument);
}

@(test)
instance_initial_components_support_coverage_and_generation_exhaustion :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	// root 0 is only a hierarchy node. supports 1..4 cover its descendants
	// support 5 owns a subsupport child 6. graphs: {1,3}, {2,4}, {5}, {7}
	chunks: [8]destruction.Chunk = {
		asset_test_chunk(destruction.CHUNK_ID_NONE, .None), asset_test_chunk(0),
		asset_test_chunk(0), asset_test_chunk(0), asset_test_chunk(0),
		asset_test_chunk(), asset_test_chunk(5, .None), asset_test_chunk(),
	};
	chunks[5].anchor = .World;
	bonds: [2]destruction.Bond = {asset_test_bond(4, 2), asset_test_bond(3, 1)};
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	instances: [2]destruction.Instance;
	defer damage_test_release_instances(instances[:]);
	instances[0].generation = max(u64) - 1;
	id: destruction.Instance_ID;
	status: destruction.Instance_Status;
	id, status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
	if !testing.expect_value(t, status, destruction.Instance_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, id.generation, max(u64));
	expected_components: [8]destruction.Component_ID = {-1, 0, 1, 0, 1, 2, -1, 3};
	expected_members: [6]destruction.Chunk_ID = {1, 3, 2, 4, 5, 7};
	for index: int = 0; index < len(chunks); index += 1
	{
		testing.expect_value(t, instances[0].component_by_chunk[index], expected_components[index]);
	}
	for index: int = 0; index < len(expected_members); index += 1
	{
		testing.expect_value(t, instances[0].component_members[index], expected_members[index]);
	}
	expected_ranges: [4]destruction.Component_Range = {{start=0, count=2}, {start=2, count=2}, {start=4, count=1}, {start=5, count=1}};
	for component: int = 0; component < len(expected_ranges); component += 1
	{
		testing.expect_value(t, instances[0].components[component], expected_ranges[component]);
	}
	testing.expect_value(t, instances[0].component_count, i32(4));
	testing.expect_value(t, instances[0].dirty_count, i32(0));
	testing.expect_value(t, instances[0].asset, &asset);
	testing.expect_value(t, fixture.ctx.live_assets, 3);
	testing.expect_value(t, cooking.cooking_context_destroy(&fixture.ctx), physics.Status.Shape_In_Use);
	_, status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
	testing.expect_value(t, status, destruction.Instance_Status.Slot_In_Use);
	_, status = destruction.instance_reserve(instances[:], -1, &fixture.ctx, &asset);
	testing.expect_value(t, status, destruction.Instance_Status.Invalid_Slot);
	_, status = destruction.instance_reserve(instances[:], 2, &fixture.ctx, &asset);
	testing.expect_value(t, status, destruction.Instance_Status.Invalid_Slot);
	_, status = destruction.instance_reserve(instances[:], 1, nil, &asset);
	testing.expect_value(t, status, destruction.Instance_Status.Invalid_Context);
	_, status = destruction.instance_reserve(instances[:], 1, &fixture.ctx, nil);
	testing.expect_value(t, status, destruction.Instance_Status.Invalid_Asset);
	testing.expect_value(t, instances[1].generation, u64(0));
	testing.expect_value(t, destruction.instance_release(instances[:], id), destruction.Instance_Status.Ok);
	_, status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
	testing.expect_value(t, status, destruction.Instance_Status.Generation_Exhausted);
	testing.expect_value(t, instances[0].generation, max(u64));
	testing.expect_value(t, instances[0].state, destruction.Instance_State.Vacant);
	testing.expect_value(t, destruction.instance_release(instances[:], id), destruction.Instance_Status.Stale_Instance);
	// no bonds is a valid instance: each support starts as its own component
	testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], shape_slots=fixture.slots[:]});
	testing.expect_value(t, asset_status, destruction.Asset_Status.Ok);
	id, status = destruction.instance_reserve(instances[:], 1, &fixture.ctx, &asset);
	if testing.expect_value(t, status, destruction.Instance_Status.Ok)
	{
		testing.expect_value(t, instances[1].component_count, i32(6));
		testing.expect_value(t, len(instances[1].bond_health), 0);
		testing.expect_value(t, len(instances[1].broken_bonds), 0);
		testing.expect_value(t, instances[1].dirty_count, i32(0));
	}
}

@(test)
instance_large_graph_ids_and_damage_bitset_boundaries :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	count: int = 65540;
	chunks: []destruction.Chunk = make([]destruction.Chunk, count);
	bonds: []destruction.Bond = make([]destruction.Bond, count - 1);
	instances: []destruction.Instance = make([]destruction.Instance, count);
	defer delete(chunks);
	defer delete(bonds);
	defer delete(instances);
	for index: int = 0; index < count; index += 1
	{
		chunks[index] = asset_test_chunk();
	}
	for topology: int = 0; topology < 2; topology += 1
	{
		bond_count: int = count - 1;
		if topology == 1
		{
			bond_count = count / 2;
		}
		for index: int = 0; index < bond_count; index += 1
		{
			a: int = index;
			if topology == 1
			{
				a = 2 * index;
			}
			bonds[index] = asset_test_bond(destruction.Chunk_ID(a), destruction.Chunk_ID(a + 1));
		}
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks, bonds=bonds[:bond_count], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		id: destruction.Instance_ID;
		status: destruction.Instance_Status;
		id, status = destruction.instance_reserve(instances, count - 1, &fixture.ctx, &asset);
		if !testing.expect_value(t, status, destruction.Instance_Status.Ok)
		{
			_ = destruction.asset_destroy(&asset);
			return;
		}
		instance: ^destruction.Instance = &instances[count - 1];
		testing.expect_value(t, id.slot, i32(65539));
		expected_components: i32 = 1;
		if topology == 1
		{
			expected_components = i32(count / 2);
		}
		testing.expect_value(t, instance.component_count, expected_components);
		testing.expect_value(t, instance.component_by_chunk[count - 1], destruction.Component_ID(expected_components - 1));
		selected: [5]int = {0, 63, 64, bond_count - 2, bond_count - 1};
		ring: [5]destruction.Damage_Command;
		input: [5]destruction.Damage_Command;
		for index: int = 0; index < len(input); index += 1
		{
			input[index] = {instance=id, sequence=u64(index), bond=destruction.Bond_ID(selected[index]), amount=f32(math.F32_MAX)};
		}
		queue: destruction.Damage_Queue;
		queue_status: destruction.Damage_Status;
		queue, queue_status = destruction.damage_queue_bind(instances, ring[:]);
		testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
		testing.expect_value(t, destruction.damage_enqueue(&queue, input[:]), destruction.Damage_Status.Ok);
		testing.expect_value(t, destruction.damage_apply(&queue, 5), destruction.Damage_Result{status=.Ok, processed=5, broken=5});
		for word: int = 0; word < len(instance.broken_bonds); word += 1
		{
			expected: u64 = 0;
			for index: int = 0; index < len(selected); index += 1
			{
				if selected[index] / 64 == word
				{
					expected |= u64(1) << uint(selected[index] % 64);
				}
			}
			testing.expect_value(t, instance.broken_bonds[word], expected);
		}
		expected_dirty: i32 = 1;
		if topology == 1
		{
			expected_dirty = 5;
		}
		testing.expect_value(t, instance.dirty_count, expected_dirty);
		for word: int = 0; word < len(instance.dirty_component_bits); word += 1
		{
			expected: u64 = 0;
			for index: int = 0; index < int(expected_dirty); index += 1
			{
				component: int = 0;
				if topology == 1
				{
					component = selected[index];
				}
				testing.expect_value(t, instance.dirty_components[index], destruction.Component_ID(component));
				if component / 64 == word
				{
					expected |= u64(1) << uint(component % 64);
				}
			}
			testing.expect_value(t, instance.dirty_component_bits[word], expected);
		}
		for index: int = 0; index < len(input); index += 1
		{
			testing.expect_value(t, instance.bond_health[selected[index]], f32(0));
		}
		// the large slot table has only one active entry, never an update scan
		testing.expect_value(t, instances[0].generation, u64(0));
		testing.expect_value(t, destruction.instance_release(instances, id), destruction.Instance_Status.Ok);
		testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
	}
	limits: [5]int = {1 << 30, int(max(i32)), int(max(i32)) + 1, max(int) / 2 + 1, max(int)};
	for index: int = 0; index < len(limits); index += 1
	{
		layout: destruction.Instance_Layout;
		status: destruction.Instance_Status;
		layout, status = destruction.instance_storage_layout(limits[index], 0, 1);
		testing.expect_value(t, status, destruction.Instance_Status.Capacity_Missing);
		testing.expect_value(t, layout.byte_count, 0);
		_, status = destruction.instance_storage_layout(1, limits[index], 1);
		testing.expect_value(t, status, destruction.Instance_Status.Capacity_Missing);
		_, status = destruction.instance_storage_layout(limits[index], 0, limits[index]);
		testing.expect_value(t, status, destruction.Instance_Status.Capacity_Missing);
	}
	invalid: destruction.Instance_Status;
	_, invalid = destruction.instance_storage_layout(0, 0, 0);
	testing.expect_value(t, invalid, destruction.Instance_Status.Invalid_Asset);
	_, invalid = destruction.instance_storage_layout(1, -1, 1);
	testing.expect_value(t, invalid, destruction.Instance_Status.Invalid_Asset);
	_, invalid = destruction.instance_storage_layout(1, 0, 2);
	testing.expect_value(t, invalid, destruction.Instance_Status.Invalid_Asset);
	maximum_bytes: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	_, invalid = destruction.instance_storage_layout(maximum_bytes / 4, 0, 1);
	testing.expect_value(t, invalid, destruction.Instance_Status.Capacity_Missing);
}

@(test)
instance_reserve_failure_recovery_and_hot_damage_do_not_allocate :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [3]destruction.Chunk = {asset_test_chunk(), asset_test_chunk(), asset_test_chunk()};
	bonds: [2]destruction.Bond = {asset_test_bond(0, 1), asset_test_bond(1, 2)};
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	request_limit: int = 0;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		allocator: mem.Allocator = {procedure=asset_test_allocator, data=&probe};
		ctx: cooking.Cooking_Context;
		if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, allocator, 128, 1), physics.Status.Ok)
		{
			mem.tracking_allocator_destroy(&tracker);
			return;
		}
		instances: [1]destruction.Instance;
		instances[0].generation = 7;
		id: destruction.Instance_ID;
		status: destruction.Instance_Status;
		probe.requests = 0;
		probe.fail_at = failure;
		id, status = destruction.instance_reserve(instances[:], 0, &ctx, &asset);
		if failure == 0
		{
			testing.expect_value(t, status, destruction.Instance_Status.Ok);
			request_limit = probe.requests;
			testing.expect(t, request_limit > 0);
		}
		else
		{
			testing.expect_value(t, status, destruction.Instance_Status.Capacity_Missing);
			testing.expect_value(t, instances[0].generation, u64(7));
			testing.expect_value(t, instances[0].state, destruction.Instance_State.Vacant);
			testing.expect_value(t, instances[0].storage.memory, nil);
			testing.expect_value(t, ctx.live_assets, 0);
			for power: int = 0; power <= memory.MAXIMUM_SPAN_SIZE_POWER; power += 1
			{
				testing.expect_value(t, ctx.pool.pools[power].free_count, ctx.pool.pools[power].next_slot);
			}
			probe.fail_at = 0;
			id, status = destruction.instance_reserve(instances[:], 0, &ctx, &asset);
			testing.expect_value(t, status, destruction.Instance_Status.Ok);
		}
		if status != .Ok
		{
			_ = cooking.cooking_context_destroy(&ctx);
			mem.tracking_allocator_destroy(&tracker);
			return;
		}
		testing.expect_value(t, id.generation, u64(8));
		testing.expect_value(t, cooking.cooking_context_clear(&ctx), physics.Status.Shape_In_Use);
		ring: [4]destruction.Damage_Command;
		input: [4]destruction.Damage_Command;
		for index: int = 0; index < len(input); index += 1
		{
			input[index] = {instance=id, sequence=u64(index), bond=0, amount=1};
		}
		queue: destruction.Damage_Queue;
		queue_status: destruction.Damage_Status;
		queue, queue_status = destruction.damage_queue_bind(instances[:], ring[:]);
		testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
		before_storage: [^]u8 = instances[0].storage.memory;
		errors: int = 0;
		probe.requests = 0;
		probe.fail_at = 1;
		// observe both the owner pool and accidental ambient allocator use
		saved_allocator: mem.Allocator = context.allocator;
		context.allocator = allocator;
		for repeat: int = 0; repeat < 256; repeat += 1
		{
			if destruction.damage_enqueue(&queue, input[:3]) != .Ok
			{
				errors += 1;
			}
			if destruction.damage_enqueue(&queue, input[:2]) != .Capacity_Missing
			{
				errors += 1;
			}
			first: destruction.Damage_Result = destruction.damage_apply(&queue, 1);
			if first.processed != 1 || first.status != .Work_Remaining
			{
				errors += 1;
			}
			if destruction.damage_enqueue(&queue, input[:2]) != .Ok
			{
				errors += 1;
			}
			second: destruction.Damage_Result = destruction.damage_apply(&queue, 2);
			if second.processed != 2 || second.status != .Work_Remaining
			{
				errors += 1;
			}
			if destruction.damage_discard(&queue, 1) != .Ok
			{
				errors += 1;
			}
			last: destruction.Damage_Result = destruction.damage_apply(&queue, 2);
			if last.processed != 1 || last.status != .Ok
			{
				errors += 1;
			}
			input[3].amount = -1;
			if destruction.damage_enqueue(&queue, input[:]) != .Invalid_Command
			{
				errors += 1;
			}
			input[3].amount = 1;
		}
		context.allocator = saved_allocator;
		testing.expect_value(t, errors, 0);
		testing.expect_value(t, probe.requests, 0);
		testing.expect_value(t, instances[0].storage.memory, before_storage);
		testing.expect_value(t, instances[0].bond_health[0], f32(0));
		testing.expect_value(t, instances[0].bond_health[1], f32(5));
		testing.expect_value(t, instances[0].dirty_count, i32(1));
		// a warmed pool can re-reserve/reset this exact layout without allocating
		for repeat: int = 0; repeat < 32; repeat += 1
		{
			testing.expect_value(t, destruction.instance_release(instances[:], id), destruction.Instance_Status.Ok);
			id, status = destruction.instance_reserve(instances[:], 0, &ctx, &asset);
			testing.expect_value(t, status, destruction.Instance_Status.Ok);
			testing.expect_value(t, instances[0].dirty_count, i32(0));
			testing.expect_value(t, instances[0].broken_bonds[0], u64(0));
			testing.expect_value(t, instances[0].bond_health[0], f32(5));
		}
		testing.expect_value(t, probe.requests, 0);
		testing.expect_value(t, destruction.instance_release(instances[:], id), destruction.Instance_Status.Ok);
		testing.expect_value(t, ctx.live_assets, 0);
		testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
		testing.expect_value(t, tracker.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracker.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
}

Damage_Test_Job :: struct
{
	instances: []destruction.Instance,
	id: destruction.Instance_ID,
	bond: destruction.Bond_ID,
	ring: [4]destruction.Damage_Command,
	errors, processed, broken: int,
}

// no allocator, pool or World mutation in this concurrent phase. each worker
// owns one slot and ring. only D12's immutable asset is shared
damage_test_worker :: proc (data: rawptr)
{
	job: ^Damage_Test_Job = (^Damage_Test_Job)(data);
	queue: destruction.Damage_Queue;
	status: destruction.Damage_Status;
	queue, status = destruction.damage_queue_bind(job.instances, job.ring[:]);
	if status != .Ok
	{
		job.errors += 1;
		return;
	}
	input: [4]destruction.Damage_Command;
	for iteration: int = 0; iteration < 1000; iteration += 1
	{
		for command: int = 0; command < len(input); command += 1
		{
			input[command] = {instance=job.id, bond=job.bond, sequence=u64(iteration * 4 + command), amount=0.25};
		}
		if destruction.damage_enqueue(&queue, input[:]) != .Ok
		{
			job.errors += 1;
			return;
		}
		result: destruction.Damage_Result = destruction.damage_apply(&queue, 4);
		if result.status != .Ok || result.processed != 4
		{
			job.errors += 1;
			return;
		}
		job.processed += result.processed;
		job.broken += result.broken;
	}
}

@(test)
damage_disjoint_workers_share_assets_without_mutable_state_aliasing :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [4]destruction.Chunk = {asset_test_chunk(), asset_test_chunk(), asset_test_chunk(), asset_test_chunk()};
	bonds: [3]destruction.Bond = {asset_test_bond(0, 1), asset_test_bond(1, 2), asset_test_bond(2, 3)};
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
	jobs: [4]Damage_Test_Job;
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
		jobs[slot].bond = destruction.Bond_ID(slot % len(bonds));
	}
	started: int = 0;
	for slot: int = 0; slot < len(jobs); slot += 1
	{
		workers[slot] = thread.create_and_start_with_data(&jobs[slot], damage_test_worker);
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
		testing.expect_value(t, jobs[slot].processed, 4000);
		testing.expect_value(t, jobs[slot].broken, 1);
		testing.expect_value(t, instances[slot].dirty_count, i32(1));
		testing.expect_value(t, instances[slot].asset, &asset);
		for bond: int = 0; bond < len(bonds); bond += 1
		{
			expected: f32 = 5;
			if bond == int(jobs[slot].bond)
			{
				expected = 0;
			}
			testing.expect_value(t, instances[slot].bond_health[bond], expected);
			testing.expect_value(t, asset.bonds[bond].strength, f32(5));
		}
	}
}
