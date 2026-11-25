// public tokens resolve to separately reserved, nonmoving private slots
package destruction

import collections "entasis:collections"
import memory "entasis:memory"

// resolved slots are borrowed for the current owner-thread operation
session_identity_slot :: proc "contextless" (session: ^Session, token: Fracture_Token) -> int
{
	id := token.object;
	slot, presence := collections.quick_dictionary_try_get(&session.object_ids, &id);
	if presence == .Missing
	{
		return -1;
	}
	object: ^Session_Object = session_object_at(session, slot^);
	return slot^ if fracture_token_matches(object.token, token) == .Present else -1;
}

@(private)
session_identity_reserve :: proc (
	session: ^Session, objects: int, starting_bytes: u64, backing: ^memory.Backing_Budget,
) -> Session_Status
{
	additional: int = max(0, objects - session.object_count);
	if u64(additional) + u64(session.unpublished_ids) > max(u64) - session.last_object_id
	{
		return .Capacity_Missing;
	}
	if objects <= int(session.object_ids.keys.length)
	{
		return .Ok;
	}
	count, status := memory.buffer_pool_capacity_for_count(u64, objects);
	if status != .Ok || count > int(max(i32)) / 2
	{
		return .Capacity_Missing;
	}
	if backing != nil && backing.available != max(u64)
	{
		slots: [memory.BUFFER_POOL_POWER_COUNT]int;
		if memory.buffer_pool_count_resize_slot(memory.Buffer(u64){}, count, &slots) != .Ok ||
			memory.buffer_pool_count_resize_slot(memory.Buffer(int){}, count, &slots) != .Ok ||
			memory.buffer_pool_count_resize_slot(memory.Buffer(i32){}, count * 2, &slots) != .Ok ||
			session_admit_pool_growth(session, slots[:], starting_bytes, backing) != .Ok
		{
			return .Capacity_Missing;
		}
	}
	result: collections.Collection_Status;
	if session.object_ids.keys.memory == nil
	{
		result = collections.quick_dictionary_initialize(&session.object_ids, objects, &session.pool,
			collections.primitive_u64_hash_equal(), 1);
	}
	else
	{
		result = collections.quick_dictionary_ensure_capacity(&session.object_ids, objects, &session.pool);
	}
	if result != .Ok
	{
		if result == .Out_Of_Memory && backing != nil
		{
			memory.record_allocator_refusal(.Out_Of_Memory, &backing.allocation);
		}
		return .Capacity_Missing;
	}
	return .Ok;
}

@(private)
session_take_slot :: proc "contextless" (session: ^Session) -> ^Session_Object
{
	index: int = session.free_slot;
	if index < 0
	{
		index = session.used_slots;
		session.used_slots += 1;
	}
	else
	{
		session.free_slot = session_object_at(session, index).next;
	}
	object: ^Session_Object = session_object_at(session, index);
	object^ = {state=.Reserved, slot=index, parent=-1, next=-1, children={-1, -1}};
	session.object_count += 1;
	session.unpublished_ids += 1;
	return object;
}

@(private)
session_publish_identity :: proc (session: ^Session, object: ^Session_Object) -> Fracture_Token
{
	if object.token.object == 0
	{
		session.last_object_id += 1;
		object.token = {object=session.last_object_id, generation=1, revision=1};
		_ = collections.quick_dictionary_add_unsafely(&session.object_ids, object.token.object, object.slot);
		session.unpublished_ids -= 1;
	}
	return object.token;
}

@(private)
session_return_slot :: proc (session: ^Session, object: ^Session_Object)
{
	if object.token.object != 0
	{
		_ = collections.quick_dictionary_fast_remove(&session.object_ids, &object.token.object);
	}
	else
	{
		session.unpublished_ids -= 1;
	}
	index: int = object.slot;
	object^ = {next=session.free_slot};
	session.free_slot = index;
	session.object_count -= 1;
}

@(private)
session_reserve_child_slots :: proc (
	session: ^Session, parent: ^Session_Object, count: int, allocation: ^memory.Memory_Status = nil,
) -> Session_Status
{
	status := memory.buffer_pool_resize(&session.pool, &parent.child_slots, count, 0);
	if status != .Ok
	{
		memory.record_allocator_refusal(status, allocation);
		return .Capacity_Missing;
	}
	for index: int = 0; index < count; index += 1
	{
		parent.child_slots.memory[index] = session_take_slot(session).slot;
	}
	return .Ok;
}

@(private)
session_child_bindings :: proc "contextless" (parent: ^Session_Object) -> []int
{
	if parent.operation == .Cut
	{
		return parent.children[:];
	}
	return parent.child_slots.memory[:int(parent.child_slots.length)];
}

@(private)
session_release_child_reservations :: proc (session: ^Session, parent: ^Session_Object) -> Session_Status
{
	for &index in session_child_bindings(parent)
	{
		if index < 0
		{
			continue;
		}
		child := session_object_at(session, index);
		if child.state == .Reserved
		{
			if child.faces.memory != nil && memory.buffer_pool_return(&session.pool, &child.faces) != .Ok
			{
				return .Cleanup_Blocked;
			}
			index = -1;
			session_return_slot(session, child);
		}
		else if child.state == .Retired
		{
			index = -1;
			if child.parent == parent.slot
			{
				child.parent = -1;
			}
			session_recycle_retired(session, child);
		}
	}
	if parent.child_slots.memory != nil && memory.buffer_pool_return(&session.pool, &parent.child_slots) != .Ok
	{
		return .Cleanup_Blocked;
	}
	return .Ok;
}

@(private)
session_unlink_completed_work :: proc "contextless" (session: ^Session, object: ^Session_Object)
{
	lane: ^Session_Worker = &session.workers.memory[object.worker];
	if lane.head == object.slot
	{
		lane.head = object.next;
		if lane.head < 0
		{
			lane.tail = -1;
		}
	}
	if object.operation != .Compound_Cut || object.revision.memory == nil
	{
		return;
	}
	revision: ^Session_Revision = object.revision.memory;
	for &item in revision.jobs.memory[:revision.job_count]
	{
		worker: ^Session_Worker = &session.workers.memory[item.worker];
		if worker.compound_head == &item
		{
			worker.compound_head = item.next;
			if worker.compound_head == nil
			{
				worker.compound_tail = nil;
			}
		}
	}
}

@(private)
session_recycle_retired :: proc (session: ^Session, object: ^Session_Object)
{
	if object.state != .Retired || object.owned_cluster.memory != nil || object.expansion.memory != nil ||
		object.revision.memory != nil || object.job.worker != nil || object.faces.memory != nil || object.detached.memory != nil ||
		object.child_slots.memory != nil
	{
		return;
	}
	for slot in session.queue.memory[:session.queued]
	{
		if slot == object.slot
		{
			return;
		}
		for child in session_child_bindings(session_object_at(session, slot))
		{
			if child == object.slot
			{
				return;
			}
		}
	}
	if object.cluster != nil && object.cluster.object_indices.memory != nil &&
		object.cluster.object_indices.memory[int(object.component)] == object.slot
	{
		object.cluster.object_indices.memory[int(object.component)] = -1;
	}
	session_return_slot(session, object);
}
