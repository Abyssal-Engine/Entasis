// reserved mutable state. Asset topology stays shared and immutable
package destruction

import memory "entasis:memory"

import cooking "entasis:cooking"

Component_ID :: distinct i32;
COMPONENT_ID_NONE :: Component_ID(-1);

// IDs are scoped to one caller-owned slot array's lifetime, not a World.
// initialize that array once, keep its address stable, and never clear/rebind it
// while IDs or queues survive. a released slot retains its generation forever
Instance_ID :: struct
{
	generation: u64,
	slot: i32,
}

Instance_State :: enum u8
{
	Vacant,
	Live,
}

Instance_Status :: enum u8
{
	Ok,
	Invalid_Context,
	Invalid_Asset,
	Invalid_Slot,
	Slot_In_Use,
	Stale_Instance,
	Generation_Exhausted,
	Capacity_Missing,
}

Component_Range :: struct
{
	start, count: i32,
}

// one mutable owner per live slot. do not shallow-copy a live instance. only
// setup/release touch the pool. keep asset, its borrowed hulls, owner and this
// slot array alive and stable. release instances before destroying the asset
//
// initial components are established once at reserve, including disconnected
// support graphs. non-support hierarchy nodes have COMPONENT_ID_NONE. components
// index ranges in component_members. unused capacity has no readable contents.
// dirty entries are unique component IDs, written only on a bond's first break.
// ranges describe the last published partition. a dirty component may no
// longer be connected until the connectivity consumer publishes its update
Instance :: struct
{
	generation: u64,
	state: Instance_State,
	asset: ^Asset,
	bond_health: []f32,
	broken_bonds: []u64,
	component_by_chunk: []Component_ID,
	component_members: []Chunk_ID,
	components: []Component_Range,
	dirty_components: []Component_ID,
	dirty_component_bits: []u64,
	component_count: i32,
	dirty_count: i32,
	storage: memory.Buffer(u8),
	owner: ^cooking.Cooking_Context,
}

Instance_Layout :: struct
{
	broken_bonds, component_by_chunk, component_members: int,
	components, dirty_components, dirty_component_bits, byte_count: int,
}

// count-only admission occurs before multiplying, narrowing or reading input.
// the same existing pool span limit applies. every intermediate fits AMD64 int
instance_storage_layout :: proc "contextless" (
	chunk_count, bond_count, support_count: int,
) -> (Instance_Layout, Instance_Status)
{
	if chunk_count <= 0 || bond_count < 0 || support_count <= 0 || support_count > chunk_count
	{
		return {}, .Invalid_Asset;
	}
	maximum_bytes: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if chunk_count > maximum_bytes / size_of(Component_ID) ||
		bond_count > maximum_bytes / size_of(f32) ||
		support_count > maximum_bytes / size_of(Component_Range)
	{
		return {}, .Capacity_Missing;
	}
	layout: Instance_Layout;
	layout.broken_bonds = (bond_count * size_of(f32) + 7) & ~int(7);
	layout.component_by_chunk = layout.broken_bonds + ((bond_count + 63) >> 6) * size_of(u64);
	layout.component_members = (layout.component_by_chunk + chunk_count * size_of(Component_ID) + 7) & ~int(7);
	layout.components = (layout.component_members + support_count * size_of(Chunk_ID) + 7) & ~int(7);
	layout.dirty_components = layout.components + support_count * size_of(Component_Range);
	layout.dirty_component_bits = (layout.dirty_components + support_count * size_of(Component_ID) + 7) & ~int(7);
	layout.byte_count = layout.dirty_component_bits + ((support_count + 63) >> 6) * size_of(u64);
	if layout.byte_count > maximum_bytes
	{
		return {}, .Capacity_Missing;
	}
	return layout, .Ok;
}

// linear cold traversal, using the final member stream as the BFS queue. no
// second graph or temporary allocation. asset_create already validates every endpoint
instance_initialize_components :: proc "contextless" (instance: ^Instance)
{
	for index: int = 0; index < len(instance.component_by_chunk); index += 1
	{
		instance.component_by_chunk[index] = COMPONENT_ID_NONE;
	}
	member_count: int = 0;
	for root: int = 0; root < len(instance.asset.chunks); root += 1
	{
		if instance.asset.chunks[root].support != .Support || instance.component_by_chunk[root] != COMPONENT_ID_NONE
		{
			continue;
		}
		component: Component_ID = Component_ID(instance.component_count);
		start: int = member_count;
		instance.component_members[member_count] = Chunk_ID(root);
		member_count += 1;
		instance.component_by_chunk[root] = component;
		for cursor: int = start; cursor < member_count; cursor += 1
		{
			neighbors: []Adjacency_Entry = asset_neighbors(instance.asset, instance.component_members[cursor]);
			for edge: int = 0; edge < len(neighbors); edge += 1
			{
				neighbor: int = int(neighbors[edge].neighbor);
				if instance.component_by_chunk[neighbor] == COMPONENT_ID_NONE
				{
					instance.component_by_chunk[neighbor] = component;
					instance.component_members[member_count] = Chunk_ID(neighbor);
					member_count += 1;
				}
			}
		}
		instance.components[int(component)] = {start=i32(start), count=i32(member_count - start)};
		instance.component_count += 1;
	}
}

// reserve the exact asset-dependent state in one pool take. failure changes
// neither the slot nor its generation. slots themselves are caller-backed.
// bond strength defines initial health in caller damage units. area is not
// multiplied in here. mapping solved impulses into damage belongs to the contact-damage adapter.
// shared storage producer for intact setup and revision migration. the returned
// block is owned but not published/counted. the caller completes every readable
// column before publishing it and incrementing owner.live_assets. no callback or
// fallible operation belongs between allocation and that publication
instance_reserve_storage :: proc (
	instances: []Instance, slot: int, ctx: ^cooking.Cooking_Context, asset: ^Asset,
	allocation: ^memory.Memory_Status = nil,
) -> (Instance, Instance_Status)
{
	if len(instances) > int(max(i32)) || slot < 0 || slot >= len(instances)
	{
		return {}, .Invalid_Slot;
	}
	if instances[slot].state != .Vacant
	{
		return {}, .Slot_In_Use;
	}
	if instances[slot].generation == max(u64)
	{
		return {}, .Generation_Exhausted;
	}
	if ctx == nil || ctx.state != .Ready || ctx.pool.allocation_scope != .All_Owned
	{
		return {}, .Invalid_Context;
	}
	if asset == nil || asset.state != .Ready
	{
		return {}, .Invalid_Asset;
	}
	if ctx.live_assets == max(int)
	{
		return {}, .Capacity_Missing;
	}
	layout: Instance_Layout;
	status: Instance_Status;
	layout, status = instance_storage_layout(len(asset.chunks), len(asset.bonds), int(asset.support_chunk_count));
	if status != .Ok
	{
		return {}, status;
	}
	storage: memory.Buffer(u8);
	memory_status: memory.Memory_Status;
	storage, memory_status = memory.buffer_pool_take(&ctx.pool, u8, layout.byte_count);
	if memory_status != .Ok
	{
		memory.record_allocator_refusal(memory_status, allocation);
		return {}, .Capacity_Missing;
	}
	instance: Instance = {
		generation=instances[slot].generation + 1, state=.Live, asset=asset,
		bond_health=([^]f32)(storage.memory)[:len(asset.bonds)],
		broken_bonds=([^]u64)(&storage.memory[layout.broken_bonds])[:(len(asset.bonds) + 63) >> 6],
		component_by_chunk=([^]Component_ID)(&storage.memory[layout.component_by_chunk])[:len(asset.chunks)],
		component_members=([^]Chunk_ID)(&storage.memory[layout.component_members])[:int(asset.support_chunk_count)],
		components=([^]Component_Range)(&storage.memory[layout.components])[:int(asset.support_chunk_count)],
		dirty_components=([^]Component_ID)(&storage.memory[layout.dirty_components])[:int(asset.support_chunk_count)],
		dirty_component_bits=([^]u64)(&storage.memory[layout.dirty_component_bits])[:(int(asset.support_chunk_count) + 63) >> 6],
		storage=storage, owner=ctx,
	};
	return instance, .Ok;
}

// intact setup retains the established public behavior. revision migration uses
// the same storage producer, without an unnecessary intact-graph traversal
instance_reserve :: proc (
	instances: []Instance, slot: int, ctx: ^cooking.Cooking_Context, asset: ^Asset,
	allocation: ^memory.Memory_Status = nil,
) -> (Instance_ID, Instance_Status)
{
	instance: Instance;
	status: Instance_Status;
	instance, status = instance_reserve_storage(instances, slot, ctx, asset, allocation);
	if status != .Ok
	{
		return {}, status;
	}
	for bond: int = 0; bond < len(asset.bonds); bond += 1
	{
		instance.bond_health[bond] = asset.bonds[bond].strength;
	}
	for word: int = 0; word < len(instance.broken_bonds); word += 1
	{
		instance.broken_bonds[word] = 0;
	}
	for word: int = 0; word < len(instance.dirty_component_bits); word += 1
	{
		instance.dirty_component_bits[word] = 0;
	}
	instance_initialize_components(&instance);
	instances[slot] = instance;
	ctx.live_assets += 1;
	return {generation=instance.generation, slot=i32(slot)}, .Ok;
}

// a generation is rechecked at application because release/reuse may occur
// after enqueue. resolving a stale ID never reads the asset or the pool block
instance_resolve :: proc "contextless" (instances: []Instance, id: Instance_ID) -> (^Instance, Instance_Status)
{
	if id.slot < 0 || int(id.slot) >= len(instances)
	{
		return nil, .Stale_Instance;
	}
	instance: ^Instance = &instances[int(id.slot)];
	if instance.state != .Live || instance.generation != id.generation
	{
		return nil, .Stale_Instance;
	}
	return instance, .Ok;
}

// join all writers/readers first. queued commands need not be searched or
// removed: application will report their stale generation. no wrap or reuse of
// an exhausted generation is allowed, including after the final release
instance_release :: proc (instances: []Instance, id: Instance_ID) -> Instance_Status
{
	instance: ^Instance;
	status: Instance_Status;
	instance, status = instance_resolve(instances, id);
	if status != .Ok
	{
		return status;
	}
	owner: ^cooking.Cooking_Context = instance.owner;
	if memory.buffer_pool_return(&owner.pool, &instance.storage) != .Ok
	{
		return .Capacity_Missing;
	}
	owner.live_assets -= 1;
	instance^ = {generation=id.generation};
	return .Ok;
}
