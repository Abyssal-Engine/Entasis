package physics

import memory "entasis:memory"
import threading "entasis:threading"

import "core:mem"
import simulation "entasis:internal/simulation"

// Query_Context owns an independent collision batcher and traversal pool. one
// caller may execute it at a time. keep its attached world alive until destroy
Query_Context :: distinct rawptr;
@(private)
Query_Context_Ownership :: enum u8
{
	Borrowed, Owned
}

@(private)
Query_Context_Execution :: enum u8
{
	Idle, Executing
}

@(private)
Query_Early_Out :: enum u8
{
	Disabled, Enabled
}

Query_Hit_State :: enum u8
{
	Miss, Hit
}

// Query_Context_Description reserves ordinary collision and traversal storage.
// reservation is a capacity hint, not a hard allocation budget. queries may
// grow only their private pool. they never borrow mutable world/worker scratch
Query_Context_Description :: struct
{
	pair_capacity: i32,
	child_capacity: i32,
	traversal_maximum_power: i32,
	traversal_slots_per_power: i32,
}

@(private)
query_context_data :: struct
{
	world: ^world_data,
	next: ^query_context_data,
	owned_pool: Buffer_Pool,
	pool: ^Buffer_Pool,
	allocator: mem.Allocator,
	pairs: memory.Buffer(simulation.Collision_Batcher_Pair),
	scratch: simulation.Collision_Batcher_Scratch,
	collision: simulation.Collision_Batcher,
	overlap: simulation.Query_Overlap_Batcher,
	description: Query_Context_Description,
	ownership: Query_Context_Ownership,
	execution: Query_Context_Execution,
	distance_storage: ^distance_query_storage,
}

query_context_description_default :: proc "contextless" () -> Query_Context_Description
{
	return {pair_capacity=16, child_capacity=1024, traversal_maximum_power=12, traversal_slots_per_power=4};
}

@(private)
query_context_get :: #force_inline proc "contextless" (query_context: ^Query_Context) -> ^query_context_data
{
	if query_context == nil || query_context^ == nil
	{
		return nil;
	}
	return cast(^query_context_data)query_context^;
}

@(private)
query_context_description_validate :: proc "contextless" (description: Query_Context_Description) -> Status
{
	return .Ok if description.pair_capacity > 0 && description.child_capacity > 0 &&
	description.traversal_maximum_power >= 8 && description.traversal_maximum_power <= memory.MAXIMUM_SPAN_SIZE_POWER &&
	description.traversal_slots_per_power > 0 else .Invalid_Description;
}

@(private)
query_context_reserve_returns :: proc(pool: ^Buffer_Pool, additional_slots: int) -> Status
{
	if pool.allocation_scope == .All_Owned
	{
		return .Ok;
	}
	// cold, context-local metadata reservation. this does not change Legacy world
	// pool growth. reserve enough IDs before taking replacement scratch, so every
	// valid return during partial-initialization cleanup or commit cannot allocate
	for &power in pool.pools
	{
		if power.next_slot > memory.BUFFER_POOL_ID_SLOT_COUNT - additional_slots
		{
			return .Capacity_Missing;
		}
		status: memory.Memory_Status = memory.power_pool_resize_free_slots(pool, &power, power.next_slot + additional_slots);
		if status != .Ok
		{
			return world_memory_status(status);
		}
	}
	return .Ok;
}

@(private)
query_context_reserve_buffer :: proc (
	pool: ^Buffer_Pool, buffer: ^memory.Buffer($T), count: int, returns_reserved: ^simulation.Reference_State,
) -> Status
{
	if buffer.memory != nil
	{
		capacity: int;
		status: memory.Memory_Status;
		capacity, status = memory.buffer_capacity(buffer^);
		if status != .Ok
		{
			return world_memory_status(status);
		}
		if capacity >= count
		{
			buffer.length = i32(capacity);
			return .Ok;
		}
	}
	if returns_reserved^ == .Missing
	{
		// at most thirteen scratch buffers can be acquired. reserve cleanup IDs once,
		// only when real growth occurs, before taking any replacement storage
		status: Status = query_context_reserve_returns(pool, 32);
		if status != .Ok
		{
			return status;
		}
		returns_reserved^ = .Present;
	}
	replacement: memory.Buffer(T);
	status: memory.Memory_Status;
	replacement, status = memory.buffer_pool_take_at_least(pool, T, count);
	if status != .Ok
	{
		return world_memory_status(status);
	}
	buffer^ = replacement;
	return .Ok;
}

@(private)
query_context_return_replaced_buffer :: proc (
	pool: ^Buffer_Pool, buffer: ^memory.Buffer($T), retained: memory.Buffer(T),
)
{
	if buffer.memory != nil && buffer.memory != retained.memory
	{
		_ = memory.buffer_pool_return(pool, buffer);
	}
}

@(private)
query_context_return_replaced_scratch :: proc (
	pool: ^Buffer_Pool, scratch: ^simulation.Collision_Batcher_Scratch,
	retained: ^simulation.Collision_Batcher_Scratch,
)
{
	query_context_return_replaced_buffer(pool, &scratch.children.combined, retained.children.combined);
	query_context_return_replaced_buffer(pool, &scratch.children.headers, retained.children.headers);
	query_context_return_replaced_buffer(pool, &scratch.children.offsets_a, retained.children.offsets_a);
	query_context_return_replaced_buffer(pool, &scratch.children.contact_data, retained.children.contact_data);
	query_context_return_replaced_buffer(pool, &scratch.children.depths, retained.children.depths);
	query_context_return_replaced_buffer(pool, &scratch.children.subpairs, retained.children.subpairs);
	query_context_return_replaced_buffer(pool, &scratch.children.next, retained.children.next);
	query_context_return_replaced_buffer(pool, &scratch.continuations, retained.continuations);
	query_context_return_replaced_buffer(pool, &scratch.mesh_reduction_sources, retained.mesh_reduction_sources);
	query_context_return_replaced_buffer(pool, &scratch.mesh_reduction_results, retained.mesh_reduction_results);
	query_context_return_replaced_buffer(pool, &scratch.mesh_reduction_nodes, retained.mesh_reduction_nodes);
	if scratch.candidate_refs.memory != nil && scratch.candidate_refs.memory != retained.candidate_refs.memory
	{
		simulation.collision_candidate_storage_return(pool, &scratch.candidate_refs);
	}
}

@(private)
query_context_reserve_data :: proc (data: ^query_context_data, description: Query_Context_Description) -> Status
{
	if query_context_description_validate(description) != .Ok
	{
		return .Invalid_Description;
	}
	if data.pairs.memory != nil && int(data.pairs.length) >= int(description.pair_capacity) &&
	data.collision.children.length >= description.child_capacity
	{
		// reservation is a lower bound, not a request to shrink existing scratch.
		// check the live pool rather than caching a traversal reservation promise
		for power in 8 ..= int(description.traversal_maximum_power)
		{
			status: memory.Memory_Status = memory.buffer_pool_ensure_available_slot_count(data.pool, power, int(description.traversal_slots_per_power));
			if status != .Ok
			{
				return world_memory_status(status);
			}
		}
		data.description = description;
		return .Ok;
	}
	return query_context_grow_data(data, description);
}

@(private)
query_context_grow_data :: #force_no_inline proc (data: ^query_context_data, description: Query_Context_Description) -> Status
{
	// keep replacement storage and its larger stack frame off satisfied reserves
	pairs: memory.Buffer(simulation.Collision_Batcher_Pair) = data.pairs;
	scratch: simulation.Collision_Batcher_Scratch = data.scratch;
	// until commit, original buffers remain bound. on failure return only newly
	// acquired buffers. already sufficient arrays are borrowed, not copied
	defer
	{
		query_context_return_replaced_buffer(data.pool, &pairs, data.pairs);
		query_context_return_replaced_scratch(data.pool, &scratch, &data.scratch);
	}
	returns_reserved: simulation.Reference_State = .Missing;
	status: Status = query_context_reserve_buffer(data.pool, &pairs, int(description.pair_capacity), &returns_reserved);
	if status != .Ok
	{
		return status;
	}
	status = query_context_reserve_buffer(data.pool, &scratch.continuations, int(pairs.length), &returns_reserved);
	if status != .Ok
	{
		return status;
	}
	child_capacity: int = int(description.child_capacity);
	if child_capacity > simulation.COLLISION_MESH_REDUCTION_CHILD_CAPACITY_MAX
	{
		return .Capacity_Missing;
	}
	status = query_context_reserve_buffer(data.pool, &scratch.mesh_reduction_sources, child_capacity, &returns_reserved);
	if status != .Ok
	{
		return status;
	}
	status = query_context_reserve_buffer(data.pool, &scratch.mesh_reduction_results, child_capacity, &returns_reserved);
	if status != .Ok
	{
		return status;
	}
	status = query_context_reserve_buffer(data.pool, &scratch.mesh_reduction_nodes, 2 * child_capacity, &returns_reserved);
	if status != .Ok
	{
		return status;
	}
	candidate_capacity: int = child_capacity * simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT;
	if scratch.children.format == .Combined || child_capacity > simulation.COLLISION_BATCHER_SPLIT_CHILD_CAPACITY_MAX
	{
		combined: memory.Buffer(simulation.Collision_Batcher_Child_Scratch) = scratch.children.combined;
		status = query_context_reserve_buffer(data.pool, &combined, child_capacity, &returns_reserved);
		if status != .Ok
		{
			return status;
		}
		scratch.children = {format=.Combined, length=i32(child_capacity), combined=combined};
	}
	else
	{
		scratch.children.length = i32(child_capacity);
		status = query_context_reserve_buffer(data.pool, &scratch.children.headers, child_capacity, &returns_reserved);
		if status != .Ok
		{
			return status;
		}
		status = query_context_reserve_buffer(data.pool, &scratch.children.offsets_a, child_capacity, &returns_reserved);
		if status != .Ok
		{
			return status;
		}
		status = query_context_reserve_buffer(data.pool, &scratch.children.contact_data, candidate_capacity, &returns_reserved);
		if status != .Ok
		{
			return status;
		}
		status = query_context_reserve_buffer(data.pool, &scratch.children.depths, candidate_capacity, &returns_reserved);
		if status != .Ok
		{
			return status;
		}
		status = query_context_reserve_buffer(data.pool, &scratch.children.subpairs, child_capacity, &returns_reserved);
		if status != .Ok
		{
			return status;
		}
		status = query_context_reserve_buffer(data.pool, &scratch.children.next, child_capacity, &returns_reserved);
		if status != .Ok
		{
			return status;
		}
	}
	if scratch.candidate_refs.format == .Packed_U32 || child_capacity > 1 << 14
	{
		candidates: memory.Buffer(u32);
		if scratch.candidate_refs.format == .Packed_U32
		{
			candidates = {memory=cast([^]u32)scratch.candidate_refs.memory, length=scratch.candidate_refs.length, id=scratch.candidate_refs.id};
		}
		status = query_context_reserve_buffer(data.pool, &candidates, candidate_capacity, &returns_reserved);
		if status != .Ok
		{
			return status;
		}
		scratch.candidate_refs = {memory=rawptr(candidates.memory), length=candidates.length, id=candidates.id, format=.Packed_U32};
	}
	else
	{
		candidates: memory.Buffer(u16) = memory.Buffer(u16){memory=cast([^]u16)scratch.candidate_refs.memory, length=scratch.candidate_refs.length, id=scratch.candidate_refs.id};
		status = query_context_reserve_buffer(data.pool, &candidates, candidate_capacity, &returns_reserved);
		if status != .Ok
		{
			return status;
		}
		scratch.candidate_refs = {memory=rawptr(candidates.memory), length=candidates.length, id=candidates.id, format=.Packed_U16};
	}
	for power in 8 ..= int(description.traversal_maximum_power)
	{
		memory_status: memory.Memory_Status = memory.buffer_pool_ensure_available_slot_count(data.pool, power, int(description.traversal_slots_per_power));
		if memory_status != .Ok
		{
			return world_memory_status(memory_status);
		}
	}
	simulation_value: ^simulation.Simulation = &data.world.simulation;
	collision: simulation.Collision_Batcher;
	status = simulation.collision_batcher_initialize_bound(&collision, pairs,
		simulation.simulation_shape_registry(simulation_value), &simulation_value.collision_tasks,
		{pair_completed=simulation.query_overlap_pair_completed}, &data.overlap, data.pool, scratch, child_capacity);
	if status != .Ok
	{
		return status;
	}
	query_context_return_replaced_buffer(data.pool, &data.pairs, pairs);
	query_context_return_replaced_scratch(data.pool, &data.scratch, &scratch);
	data.pairs = pairs;
	data.scratch = scratch;
	data.collision = collision;
	data.overlap = {collision=&data.collision, narrow=&simulation_value.narrow_phase, state=.Ready};
	data.description = description;
	return .Ok;
}

query_context_init :: proc (
	query_context: ^Query_Context, world: ^World,
	description: Query_Context_Description = {16, 1024, 12, 4},
	borrowed_pool: ^Buffer_Pool = nil,
) -> Status
{
	if query_context == nil || query_context^ != nil
	{
		return .Invalid_Argument;
	}
	owner: ^world_data;
	ready: Status;
	owner, ready = query_world_data(world);
	if ready != .Ok
	{
		return ready;
	}
	if query_context_description_validate(description) != .Ok
	{
		return .Invalid_Description;
	}
	if borrowed_pool != nil
	{
		if borrowed_pool.state != .Ready || borrowed_pool == owner.pool
		{
			return .Invalid_Argument;
		}
		if owner.dispatcher != nil && owner.dispatcher.worker_pool != nil
		{
			for worker in 0 ..< owner.dispatcher.worker_count
			{
				worker_pool: ^Buffer_Pool;
				worker_status: threading.Threading_Status;
				worker_pool, worker_status = owner.dispatcher.worker_pool(owner.dispatcher, worker);
				if worker_status != .Ok || borrowed_pool == worker_pool
				{
					return .Invalid_Argument;
				}
			}
		}
		for attached: ^query_context_data = owner.query_contexts; attached != nil; attached = attached.next
		{
			if attached.pool == borrowed_pool
			{
				return .Invalid_Argument;
			}
		}
	}
	data: ^query_context_data;
	error: mem.Allocator_Error;
	data, error = new(query_context_data, allocator=owner.allocator);
	if error != nil || data == nil
	{
		return .Capacity_Missing;
	}
	data.world = owner;
	data.allocator = owner.allocator;
	data.pool = borrowed_pool;
	data.ownership = .Owned if borrowed_pool == nil else .Borrowed;
	if data.ownership == .Owned
	{
		status: Status = world_memory_status(memory.buffer_pool_initialize_internal(
				&data.owned_pool, 16384, 16,
				world_allocator({}) if owner.allocation_scope == .Legacy else owner.allocator, owner.allocation_scope));
		if status != .Ok
		{
			_ = memory.allocation_free(data, size_of(query_context_data), align_of(query_context_data), owner.allocator, owner.allocation_scope);
			return status;
		}
		data.pool = &data.owned_pool;
	}
	status: Status = query_context_reserve_data(data, description);
	if status != .Ok
	{
		if data.ownership == .Owned
		{
			_ = buffer_pool_destroy(data.pool);
		}
		_ = memory.allocation_free(data, size_of(query_context_data), align_of(query_context_data), owner.allocator, owner.allocation_scope);
		return status;
	}
	data.next = owner.query_contexts;
	owner.query_contexts = data;
	query_context^ = Query_Context(data);
	return .Ok;
}

query_context_reserve :: proc (
	query_context: ^Query_Context, description: Query_Context_Description,
) -> Status
{
	data: ^query_context_data = query_context_get(query_context);
	if data == nil
	{
		return .Disposed;
	}
	if data.execution == .Executing || data.world.simulation.state != .Ready
	{
		return .Invalid_Argument;
	}
	return query_context_reserve_data(data, description);
}

query_context_destroy :: proc (query_context: ^Query_Context) -> Status
{
	data: ^query_context_data = query_context_get(query_context);
	if data == nil
	{
		return .Disposed;
	}
	if data.execution == .Executing || data.world.simulation.state != .Ready
	{
		return .Invalid_Argument;
	}
	distance_query_storage_destroy(&data.distance_storage, data.pool, data.allocator, data.world.allocation_scope);
	// an owned pool has no external live buffers and can be released directly.
	// a borrowed pool keeps its capacity and must receive each bound buffer back
	if data.ownership == .Owned
	{
		status: Status = buffer_pool_destroy(data.pool);
		if status != .Ok
		{
			return status;
		}
	}
	else
	{
		status: Status = query_context_reserve_returns(data.pool, 0);
		if status != .Ok
		{
			return status;
		}
		simulation.collision_batcher_return_scratch(data.pool, &data.scratch);
		status = world_memory_status(memory.buffer_pool_return(data.pool, &data.pairs));
		if status != .Ok
		{
			return status;
		}
	}
	link: ^^query_context_data = &data.world.query_contexts;
	for link^ != nil && link^ != data
	{
		link = &link^.next;
	}
	if link^ == data
	{
		link^ = data.next;
	}
	allocator: mem.Allocator = data.allocator;
	query_context^ = nil;
	_ = memory.allocation_free(data, size_of(query_context_data), align_of(query_context_data), allocator, data.world.allocation_scope);
	return .Ok;
}

@(private)
query_context_begin :: proc "contextless" (query_context: ^Query_Context) -> (^query_context_data, Status)
{
	data: ^query_context_data = query_context_get(query_context);
	if data == nil
	{
		return nil, .Disposed;
	}
	if data.execution == .Executing || data.world.simulation.state != .Ready || data.pool.state != .Ready
	{
		return nil, .Invalid_Argument;
	}
	// registry roots stay at stable addresses. no epoch-local shape/broadphase
	// pointers are retained between calls. the resolver is constructed per query
	data.execution = .Executing;
	return data, .Ok;
}
