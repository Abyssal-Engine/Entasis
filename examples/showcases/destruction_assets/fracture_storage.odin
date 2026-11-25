package destruction_assets

import "base:intrinsics"
import "base:runtime"
import "core:mem"
import "core:sync"
import collections "entasis:collections"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"

// flush before a debris pile accumulates every parent pair's child work
FRACTURE_COLLISION_PARENT_BATCH :: 8;

fracture_rank_collision_size :: proc "contextless" (ranked: []int, value: int)
{
	remainder: int = value;
	for &size in ranked
	{
		if remainder > size
		{
			size, remainder = remainder, size;
		}
	}
}

fracture_collision_child_bound :: proc "contextless" (moving, fixed: [FRACTURE_COLLISION_PARENT_BATCH+1]int,
	batch: int = FRACTURE_COLLISION_PARENT_BATCH) -> int
{
	// every active pair has a dynamic side. the largest k distinct pair
	// products use at most the largest k+1 collidables from either side
	largest: [FRACTURE_COLLISION_PARENT_BATCH]int;
	for a, index in moving
	{
		for other in index+1 ..< len(moving)
		{
			fracture_rank_collision_size(largest[:], a*moving[other]);
		}
		for b in fixed
		{
			fracture_rank_collision_size(largest[:], a*b);
		}
	}
	total: int;
	for children in largest[:batch]
	{
		if children > int(max(i32))-total
		{
			return max(int);
		}
		total += children;
	}
	return total;
}

fracture_reserve_collision_children :: proc(world: ^physics.World, description: ^physics.World_Description, children_per_worker: int) -> physics.Status
{
	workers: int = int(description.threading.worker_count);
	if children_per_worker > int(max(i32))/workers
	{
		return .Capacity_Missing;
	}
	required: int = children_per_worker*workers;
	if required <= int(description.capacity.collision_child_pairs)
	{
		return .Ok;
	}
	hints: physics.Capacity_Hints = description.capacity;
	hints.collision_child_pairs = i32(required);
	status: physics.Status = physics.world_ensure_capacity(world, hints);
	if status == .Ok
	{
		description.capacity = hints;
	}
	return status;
}

fracture_live_collision_capacity :: proc(world: ^physics.World, description: ^physics.World_Description, session: ^destruction.Session,
	live: ^Fracture_Live_Bodies, admitted: ^u32, topology: u32, accessory_moving, accessory_fixed: int) -> physics.Status
{
	if admitted^ == topology
	{
		return .Ok;
	}
	moving, fixed: [FRACTURE_COLLISION_PARENT_BATCH+1]int;
	fracture_rank_collision_size(moving[:], accessory_moving);
	fracture_rank_collision_size(fixed[:], accessory_fixed);
	for _ in 0 ..< int(description.capacity.statics)
	{
		fracture_rank_collision_size(fixed[:], 1);
	}
	for token, index in live.tokens[:live.token_count]
	{
		body, status := physics.body_get(world, live.body_handles[index]);
		if status != .Ok
		{
			return status;
		}
		geometry, route := destruction.session_geometry(session, token);
		if route != .Ok
		{
			return fracture_session_status(route);
		}
		if body.local_inertia.inverse_mass > 0
		{
			fracture_rank_collision_size(moving[:], len(geometry.members));
		}
		else
		{
			fracture_rank_collision_size(fixed[:], len(geometry.members));
		}
	}
	required: int = fracture_collision_child_bound(moving, fixed, int(description.capacity.pending_pairs_per_worker));
	status: physics.Status = fracture_reserve_collision_children(world, description, required);
	if status == .Ok
	{
		admitted^ = topology;
	}
	return status;
}

Fracture_Allocator :: struct
{
	backing: mem.Allocator,
	mutex: sync.Mutex,
	limit, retained, required: u64,
	allocation: memory.Memory_Status,
}

Fracture_Allocation :: struct
{
	base: rawptr,
	bytes, size, alignment: int,
}

Fracture_Live_Bodies :: struct
{
	tokens: []destruction.Fracture_Token,
	body_handles: []physics.Body_Handle,
	token_sources: []int,
	token_count: int,
	token_storage: memory.Buffer(destruction.Fracture_Token),
	handle_storage: memory.Buffer(physics.Body_Handle),
	source_storage: memory.Buffer(int),
}

Fracture_Clear :: struct
{
	count: int,
	mass: f32,
	performed: collections.Presence_Status,
	status: physics.Status,
}

fracture_clear_rubble :: proc (
	live: ^Fracture_Live_Bodies, world: ^physics.World, pool: ^memory.Buffer_Pool,
	session: ^destruction.Session, backing: ^memory.Backing_Budget,
) -> (Fracture_Clear, physics.Status)
{
	if live.token_count == 0
	{
		return {performed=.Present}, .Ok;
	}
	selection, allocation := memory.buffer_pool_take(pool, destruction.Fracture_Token, live.token_count);
	if allocation != .Ok
	{
		return {}, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(pool, &selection);
	count: int;
	for token in live.tokens[:live.token_count]
	{
		eligible, status := destruction.session_rubble_eligible(session, token);
		if status != .Ok
		{
			return {}, fracture_session_status(status);
		}
		if eligible == .Present
		{
			selection.memory[count] = token;
			count += 1;
		}
	}
	if count == 0
	{
		return {performed=.Present}, .Ok;
	}
	status: destruction.Session_Status = destruction.session_prepare_material_clear(session, selection.memory[:count], backing);
	if status != .Ok
	{
		return {}, fracture_session_status(status);
	}
	result: Fracture_Clear = {performed=.Present};
	cleanup: destruction.Session_Status;
	for token in selection.memory[:count]
	{
		index: int;
		for live.tokens[index] != token
		{
			index += 1;
		}
		geometry, geometry_status := destruction.session_geometry(session, token);
		if geometry_status != .Ok
		{
			cleanup = geometry_status;
			break;
		}
		body: physics.Body_Handle = live.body_handles[index];
		mass: f32 = geometry.mass;
		status = destruction.session_unregister(session, token);
		_, body_status := physics.body_get(world, body);
		if body_status == .Not_Found
		{
			result.count += 1;
			result.mass += mass;
			fracture_remove_binding(live, index);
			if status != .Ok
			{
				cleanup = status;
			}
		}
		else if status != .Ok
		{
			cleanup = status;
			break;
		}
	}
	finish: destruction.Session_Status = destruction.session_finish_material_clear(session);
	result.status = fracture_session_status(finish if cleanup == .Ok else cleanup);
	return result, result.status;
}

fracture_remove_binding :: proc "contextless" (live: ^Fracture_Live_Bodies, index: int)
{
	live.token_count -= 1;
	live.tokens[index] = live.tokens[live.token_count];
	live.body_handles[index] = live.body_handles[live.token_count];
	live.token_sources[index] = live.token_sources[live.token_count];
}

fracture_live_reserve :: proc (
	live: ^Fracture_Live_Bodies, pool: ^memory.Buffer_Pool, count: int,
) -> physics.Status
{
	if memory.buffer_pool_resize_to_at_least(pool, &live.token_storage, count, live.token_count) != .Ok
	{
		return .Capacity_Missing;
	}
	live.tokens = live.token_storage.memory[:int(live.token_storage.length)];
	if memory.buffer_pool_resize_to_at_least(pool, &live.handle_storage, count, live.token_count) != .Ok
	{
		return .Capacity_Missing;
	}
	live.body_handles = live.handle_storage.memory[:int(live.handle_storage.length)];
	if memory.buffer_pool_resize_to_at_least(pool, &live.source_storage, count, live.token_count) != .Ok
	{
		return .Capacity_Missing;
	}
	live.token_sources = live.source_storage.memory[:int(live.source_storage.length)];
	return .Ok;
}

fracture_publication_reserve :: proc (
	live: ^Fracture_Live_Bodies, world: ^physics.World, pool: ^memory.Buffer_Pool,
	session: ^destruction.Session, description: ^physics.World_Description, children: int,
	backing: ^memory.Backing_Budget,
) -> physics.Status
{
	if children > int(max(i32)) - live.token_count - 1
	{
		return .Capacity_Missing;
	}
	peak: int = live.token_count + children + 1;
	status: physics.Status = fracture_live_reserve(live, pool, peak);
	if status != .Ok
	{
		return status;
	}
	capacity: physics.Capacity_Hints = description.capacity;
	shape_peak: int = children + 1;
	for token in live.tokens[:live.token_count]
	{
		geometry, route := destruction.session_geometry(session, token);
		if route != .Ok
		{
			return fracture_session_status(route);
		}
		if len(geometry.members) > int(max(i32))-shape_peak
		{
			return .Capacity_Missing;
		}
		shape_peak += len(geometry.members);
	}
	if peak > int(capacity.bodies) || shape_peak > int(capacity.shapes_per_type)
	{
		capacity.bodies = max(capacity.bodies, i32(len(live.tokens)));
		if shape_peak > int(capacity.shapes_per_type)
		{
			capacity.shapes_per_type = i32(max(shape_peak, min(int(max(i32)), 2*int(capacity.shapes_per_type))));
		}
		status = physics.world_ensure_capacity(world, capacity);
		if status != .Ok
		{
			return status;
		}
		description.capacity = capacity;
	}
	return fracture_session_status(destruction.session_reserve(session, 0, 1, int(capacity.bodies), backing));
}

fracture_live_destroy :: proc (live: ^Fracture_Live_Bodies, pool: ^memory.Buffer_Pool) -> physics.Status
{
	if (live.token_storage.memory != nil && memory.buffer_pool_return(pool, &live.token_storage) != .Ok) ||
		(live.handle_storage.memory != nil && memory.buffer_pool_return(pool, &live.handle_storage) != .Ok) ||
		(live.source_storage.memory != nil && memory.buffer_pool_return(pool, &live.source_storage) != .Ok)
	{
		return .Shape_In_Use;
	}
	live^ = {};
	return .Ok;
}

fracture_allocator_init :: proc "contextless" (owner: ^Fracture_Allocator, backing: mem.Allocator, limit: u64) -> mem.Allocator
{
	owner^ = {backing=backing, limit=limit};
	return {procedure=fracture_allocator_proc, data=owner};
}

// called while the World and Session are idle. workers report through one
// locked counter, and the caller reads them only after dispatch has joined
fracture_allocator_budget :: proc "contextless" (owner: ^Fracture_Allocator, limit: u64) -> memory.Backing_Budget
{
	owner.limit, owner.required, owner.allocation = limit, 0, .Ok;
	return {available=limit-min(limit, owner.retained)};
}

fracture_allocation_take :: proc (owner: ^Fracture_Allocator, mode: mem.Allocator_Mode, size, alignment: int,
	location: runtime.Source_Code_Location) -> ([]byte, mem.Allocator_Error)
{
	if size == 0
	{
		return nil, nil;
	}
	alignment_for_header: int = max(alignment, align_of(Fracture_Allocation));
	offset: int = (size_of(Fracture_Allocation)+alignment_for_header-1)&~(alignment_for_header-1);
	if size < 0 || size > max(int)-offset
	{
		return nil, .Invalid_Argument;
	}
	bytes: int = size+offset;
	required: u64 = owner.retained+u64(bytes);
	if required > owner.limit
	{
		owner.required = max(owner.required, required);
		return nil, .Out_Of_Memory;
	}
	storage, error := owner.backing.procedure(owner.backing.data, mode, bytes, alignment_for_header, nil, 0, location);
	if error != nil
	{
		if error == .Out_Of_Memory
		{
			owner.allocation = .Out_Of_Memory;
		}
		return nil, error;
	}
	header: ^Fracture_Allocation = (^Fracture_Allocation)(&storage[offset-size_of(Fracture_Allocation)]);
	header^ = {raw_data(storage), bytes, size, alignment_for_header};
	owner.retained += u64(bytes);
	return storage[offset:offset+size], nil;
}

fracture_allocation_lookup :: proc "contextless" (value: rawptr) -> Fracture_Allocation
{
	return (^Fracture_Allocation)(uintptr(value)-size_of(Fracture_Allocation))^;
}

fracture_allocation_return :: proc (owner: ^Fracture_Allocator, header: Fracture_Allocation,
	location: runtime.Source_Code_Location) -> mem.Allocator_Error
{
	bytes: int = header.bytes;
	error: mem.Allocator_Error;
	_, error = owner.backing.procedure(owner.backing.data, .Free, 0, header.alignment, header.base, bytes, location);
	if error == nil
	{
		owner.retained -= u64(bytes);
	}
	return error;
}

fracture_allocator_proc :: proc (data: rawptr, mode: mem.Allocator_Mode, size, alignment: int,
	old_memory: rawptr, old_size: int, location: runtime.Source_Code_Location) -> ([]byte, mem.Allocator_Error)
{
	owner: ^Fracture_Allocator = (^Fracture_Allocator)(data);
	sync.mutex_lock(&owner.mutex);
	defer sync.mutex_unlock(&owner.mutex);
	switch mode
	{
	case .Alloc, .Alloc_Non_Zeroed:
		return fracture_allocation_take(owner, mode, size, alignment, location);
	case .Free:
		return nil, fracture_allocation_return(owner, fracture_allocation_lookup(old_memory), location) if old_memory != nil else nil;
	case .Resize, .Resize_Non_Zeroed:
		allocation_mode: mem.Allocator_Mode = .Alloc if mode == .Resize else .Alloc_Non_Zeroed;
		if old_memory == nil
		{
			return fracture_allocation_take(owner, allocation_mode, size, alignment, location);
		}
		header: Fracture_Allocation = fracture_allocation_lookup(old_memory);
		if size == 0
		{
			return nil, fracture_allocation_return(owner, header, location);
		}
		replacement, error := fracture_allocation_take(owner, allocation_mode, size, alignment, location);
		if error != nil
		{
			return nil, error;
		}
		intrinsics.mem_copy_non_overlapping(raw_data(replacement), old_memory, min(size, header.size));
		error = fracture_allocation_return(owner, header, location);
		if error != nil
		{
			_ = fracture_allocation_return(owner, fracture_allocation_lookup(raw_data(replacement)), location);
			return nil, error;
		}
		return replacement, nil;
	case .Query_Features:
		(^mem.Allocator_Mode_Set)(old_memory)^ = {.Alloc, .Alloc_Non_Zeroed, .Free, .Resize, .Resize_Non_Zeroed, .Query_Features};
		return nil, nil;
	case .Free_All, .Query_Info:
	}
	return nil, .Mode_Not_Implemented;
}
