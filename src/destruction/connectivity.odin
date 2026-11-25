// deletion-aware connectivity over the last published dirty member ranges
package destruction

import memory "entasis:memory"


Connectivity_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Stale_Instance,
	Capacity_Missing,
	Work_Remaining,
}

// a complete published piece of source. the first piece retains source's ID.
// subsequent pieces append dense IDs. IDs belong to this instance generation.
// anchor aggregates support-chunk tags only. it does not create a static body
// or resolve external World attachments. the range is in component_members
Component_Change :: struct
{
	source, component: Component_ID,
	range: Component_Range,
	anchor: Chunk_Anchor,
}

Connectivity_Layout :: struct
{
	members, changes, word_count: int,
}

// one caller-owned block per concurrent worker, reusable across instances.
// bind at setup. never edit these views or alias the backing with live assets,
// instances, queues, or another active workspace. no allocator is captured.
// members is both the BFS queue and staged output. changes stages whole source
// components. only the result's published prefix is readable after update
Connectivity_Workspace :: struct
{
	chunk_capacity: int,
	visited: []u64,
	members: []Chunk_ID,
	changes: []Component_Change,
}

Connectivity_Result :: struct
{
	status: Connectivity_Status,
	processed, published, work: int,
}

// setup-only count admission. an undersized or zero member/change capacity is
// valid: update will report Capacity_Missing without changing that component.
// the existing pool span limit also bounds caller scratch arithmetic on AMD64
connectivity_storage_layout :: proc "contextless" (
	chunk_capacity, member_capacity, change_capacity: int,
) -> (Connectivity_Layout, Connectivity_Status)
{
	if chunk_capacity <= 0 || member_capacity < 0 || change_capacity < 0
	{
		return {}, .Invalid_Argument;
	}
	maximum_bytes: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if chunk_capacity > int(max(i32)) ||
		member_capacity > maximum_bytes / size_of(Chunk_ID) ||
		change_capacity > maximum_bytes / size_of(Component_Change)
	{
		return {}, .Capacity_Missing;
	}
	layout: Connectivity_Layout;
	layout.members = ((chunk_capacity + 63) >> 6) * size_of(u64);
	layout.changes = (layout.members + member_capacity * size_of(Chunk_ID) + 7) & ~int(7);
	byte_count: int = layout.changes + change_capacity * size_of(Component_Change);
	if byte_count > maximum_bytes
	{
		return {}, .Capacity_Missing;
	}
	layout.word_count = (byte_count + 7) >> 3;
	return layout, .Ok;
}

// u64 backing establishes alignment. validated byte offsets establish disjoint
// spans. binding never reads or initializes the block. old arbitrary visit bits
// are safe: update resets only the current source's members before traversal
connectivity_workspace_bind :: proc "contextless" (
	backing: []u64, chunk_capacity, member_capacity, change_capacity: int,
) -> (Connectivity_Workspace, Connectivity_Status)
{
	layout: Connectivity_Layout;
	status: Connectivity_Status;
	layout, status = connectivity_storage_layout(chunk_capacity, member_capacity, change_capacity);
	if status != .Ok
	{
		return {}, status;
	}
	if len(backing) < layout.word_count
	{
		return {}, .Capacity_Missing;
	}
	bytes: [^]u8 = ([^]u8)(raw_data(backing));
	return {
		chunk_capacity=chunk_capacity,
		visited=backing[:(chunk_capacity + 63) >> 6],
		members=([^]Chunk_ID)(&bytes[layout.members])[:member_capacity],
		changes=([^]Component_Change)(&bytes[layout.changes])[:change_capacity],
	}, .Ok;
}

// stage exactly one dirty component without changing the instance. the validated asset
// graph and last published partition guarantee no live edge leaves source.
// each scratch member enters the queue once. visited bits outside source are
// neither cleared nor read. complete parts occupy the output suffix at first.
// work counts member reset, seed inspection and each directed adjacency visit
connectivity_stage :: proc "contextless" (
	instance: ^Instance, source: Component_ID, workspace: ^Connectivity_Workspace,
	first, maximum_work: int,
) -> (part_count, work: int, status: Connectivity_Status)
{
	range: Component_Range = instance.components[int(source)];
	count: int = int(range.count);
	if count > len(workspace.members)
	{
		return 0, 0, .Capacity_Missing;
	}
	if maximum_work < count
	{
		return 0, 0, .Work_Remaining;
	}
	published: []Chunk_ID = instance.component_members[int(range.start):int(range.start) + count];
	visited: []u64 = workspace.visited;
	for index: int = 0; index < count; index += 1
	{
		chunk: int = int(published[index]);
		visited[chunk >> 6] &= ~(u64(1) << uint(chunk & 63));
	}
	work = count;
	member_count: int = 0;
	for seed: int = 0; seed < count; seed += 1
	{
		if work == maximum_work
		{
			return part_count, work, .Work_Remaining;
		}
		work += 1;
		root: int = int(published[seed]);
		root_bit: u64 = u64(1) << uint(root & 63);
		if (visited[root >> 6] & root_bit) != 0
		{
			continue;
		}
		if first + part_count == len(workspace.changes)
		{
			return part_count, work, .Capacity_Missing;
		}
		start: int = member_count;
		workspace.members[member_count] = Chunk_ID(root);
		member_count += 1;
		visited[root >> 6] |= root_bit;
		anchor: Chunk_Anchor = .Free;
		for cursor: int = start; cursor < member_count; cursor += 1
		{
			chunk: Chunk_ID = workspace.members[cursor];
			if instance.asset.chunks[int(chunk)].anchor == .World
			{
				anchor = .World;
			}
			neighbors: []Adjacency_Entry = asset_neighbors(instance.asset, chunk);
			for edge: int = 0; edge < len(neighbors); edge += 1
			{
				if work == maximum_work
				{
					return part_count, work, .Work_Remaining;
				}
				work += 1;
				bond: int = int(neighbors[edge].bond);
				if (instance.broken_bonds[bond >> 6] & (u64(1) << uint(bond & 63))) != 0
				{
					continue;
				}
				neighbor: int = int(neighbors[edge].neighbor);
				bit: u64 = u64(1) << uint(neighbor & 63);
				if (visited[neighbor >> 6] & bit) == 0
				{
					visited[neighbor >> 6] |= bit;
					workspace.members[member_count] = Chunk_ID(neighbor);
					member_count += 1;
				}
			}
		}
		component: Component_ID = source;
		if part_count > 0
		{
			// edge deletion only subdivides components. reserved component slots
			// cover every support member, so this append cannot exceed capacity
			component = Component_ID(int(instance.component_count) + part_count - 1);
		}
		workspace.changes[first + part_count] = {
			source=source, component=component,
			range={start=range.start + i32(start), count=i32(member_count - start)},
			anchor=anchor,
		};
		part_count += 1;
	}
	return part_count, work, .Ok;
}

// single mutable owner, synchronous component transactions. the dirty queue is
// consumed from its end (LIFO), avoiding shifts of unrelated pending entries.
// within each source, seed order is its existing member order and BFS follows
// immutable CSR order. a one-part change points to the unchanged member range
// in the instance, which can differ from the BFS order in workspace.members
// untouched ranges and their IDs never move
//
// max_work counts member resets, seed inspections and directed edge visits.
// publication charges one unit per source member and resulting part, including
// range.count + 1 when the only part reuses its range. publication is admitted
// in full. a failed component changes no instance bytes, health or dirtiness.
// earlier complete components remain published. result.published is the
// readable changes prefix
//
// work/capacity retry restarts only the unfinished source, from current damage.
// it does not retain a traversal across calls or pin instance lifetime. thus a
// caller may apply more damage or release/reuse slots between calls. increase an
// insufficient budget/capacity. repeated sub-component budgets alone cannot
// finish a larger atomic transaction. health must not be applied a second time.
// workspace output is borrowed until the next update/bind. consume its prefix
// even when status is Work_Remaining or Capacity_Missing. no callback occurs
connectivity_update :: proc "contextless" (
	instances: []Instance, id: Instance_ID,
	workspace: ^Connectivity_Workspace, maximum_work: int,
) -> Connectivity_Result
{
	if maximum_work < 0
	{
		return {status=.Invalid_Argument};
	}
	instance: ^Instance;
	instance_status: Instance_Status;
	instance, instance_status = instance_resolve(instances, id);
	if instance_status != .Ok
	{
		return {status=.Stale_Instance};
	}
	result: Connectivity_Result;
	if instance.dirty_count == 0
	{
		return result;
	}
	if workspace.chunk_capacity < len(instance.asset.chunks)
	{
		return {status=.Capacity_Missing};
	}
	for instance.dirty_count > 0
	{
		source: Component_ID = instance.dirty_components[int(instance.dirty_count) - 1];
		part_count, work: int;
		part_count, work, result.status = connectivity_stage(instance, source, workspace, result.published, maximum_work - result.work);
		result.work += work;
		if result.status != .Ok
		{
			return result;
		}
		range: Component_Range = instance.components[int(source)];
		publication_work: int = int(range.count) + part_count;
		if maximum_work - result.work < publication_work
		{
			result.status = .Work_Remaining;
			return result;
		}
		// all capacity, topology work and publication budget are admitted.
		// no recoverable failure or external mutation is possible below
		if part_count > 1
		{
			member: int = 0;
			for part: int = 0; part < part_count; part += 1
			{
				change: Component_Change = workspace.changes[result.published + part];
				instance.components[int(change.component)] = change.range;
				for index: int = 0; index < int(change.range.count); index += 1
				{
					chunk: Chunk_ID = workspace.members[member];
					instance.component_members[int(range.start) + member] = chunk;
					instance.component_by_chunk[int(chunk)] = change.component;
					member += 1;
				}
			}
		}
		instance.component_count += i32(part_count - 1);
		instance.dirty_count -= 1;
		instance.dirty_component_bits[int(source) >> 6] &= ~(u64(1) << uint(int(source) & 63));
		result.work += publication_work;
		result.processed += 1;
		result.published += part_count;
	}
	return result;
}
