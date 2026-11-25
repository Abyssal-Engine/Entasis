package physics

import memory "entasis:memory"

// Body_Property_Key identifies one body-property lifetime. a key becomes invalid
// when its entry is removed, the table is cleared or destroyed, or the table is
// reinitialized. ready tables must remain at a stable address and must not be copied
Body_Property_Key :: struct
{
	handle:     Body_Handle,
	generation: u64,
	epoch:      u64,
	owner:      rawptr,
}

// Body_Property_Table stores caller-owned dense values indexed by Body_Handle.
// values and generation metadata use separate contiguous arrays. the table grows
// geometrically through its selected allocator and performs no allocation on get
Body_Property_Table :: struct($T: typeid)
{
	storage: property_storage(T),
}

// body_property_init initializes a zero or previously destroyed table. capacity is
// an initial hint and may be zero. a nil allocator selects the runtime heap
// ownership: caller owned. keep the table at a stable address until destroy
body_property_init :: proc (
	table: ^Body_Property_Table($T),
	initial_capacity: int = 0,
	allocator: Allocator = {},
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return property_storage_init(&table.storage, initial_capacity, allocator);
}

// body_property_ensure_capacity grows storage geometrically when required. existing
// values and lifetime generations are preserved
body_property_ensure_capacity :: proc (
	table: ^Body_Property_Table($T), capacity: int, allocation: ^memory.Memory_Status = nil,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return property_storage_ensure_capacity(&table.storage, capacity, allocation);
}

// body_property_capacity returns the current dense slot capacity, or zero when the
// table is not ready
body_property_capacity :: #force_inline proc "contextless" (
	table: ^Body_Property_Table($T),
) -> int
{
	if table == nil || table.storage.state != .Ready
	{
		return 0;
	}
	return table.storage.capacity;
}

// body_property_set creates or updates one value. creating a missing value begins a
// new generation. updating a present value preserves existing keys. allocation may
// occur only when the handle index exceeds current capacity
body_property_set :: proc (
	table: ^Body_Property_Table($T), handle: Body_Handle, value: T,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	_, status := property_storage_set(&table.storage, int(handle.value), value);
	return status;
}

// body_property_set_batch applies values in input order and returns the committed
// prefix before the first failure. input and output storage remain caller owned
body_property_set_batch :: proc (
	table: ^Body_Property_Table($T), handles: []Body_Handle, values: []T,
) -> (int, Status)
{
	if table == nil || len(handles) != len(values)
	{
		return 0, .Invalid_Argument;
	}
	for index in 0 ..< len(handles)
	{
		status := body_property_set(table, handles[index], values[index]);
		if status != .Ok
		{
			return index, status;
		}
	}
	return len(handles), .Ok;
}

// body_property_get returns the current value for a handle. allocation: none. the
// returned pointer is invalidated by growth, clear, destroy, or reinitialization
body_property_get :: #force_inline proc "contextless" (
	table: ^Body_Property_Table($T), handle: Body_Handle,
) -> (^T, Status)
{
	if table == nil
	{
		return nil, .Invalid_Argument;
	}
	return property_storage_get(&table.storage, int(handle.value));
}

// body_property_key captures a generation-protected key for the current entry
body_property_key :: #force_inline proc "contextless" (
	table: ^Body_Property_Table($T), handle: Body_Handle,
) -> (Body_Property_Key, Status)
{
	if table == nil
	{
		return {}, .Invalid_Argument;
	}
	generation, epoch, status := property_storage_key_data(&table.storage, int(handle.value));
	if status != .Ok
	{
		return {}, status;
	}
	return {
		handle=handle,
		generation=generation,
		epoch=epoch,
		owner=rawptr(table),
	}, .Ok;
}

// body_property_get_key resolves a key only while the same table and property
// lifetime remain active. allocation: none
body_property_get_key :: #force_inline proc "contextless" (
	table: ^Body_Property_Table($T), key: Body_Property_Key,
) -> (^T, Status)
{
	if table == nil
	{
		return nil, .Invalid_Argument;
	}
	if key.owner != rawptr(table)
	{
		return nil, .Not_Found;
	}
	return property_storage_get_generation(
		&table.storage,
		int(key.handle.value),
		key.generation,
		key.epoch,
	);
}

// body_property_remove clears one property and invalidates every key for its prior
// lifetime. call it after a successful body removal or for the committed prefix of
// body_remove_batch
body_property_remove :: proc (
	table: ^Body_Property_Table($T), handle: Body_Handle,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return property_storage_remove(&table.storage, int(handle.value));
}

// body_property_remove_batch removes entries in input order and returns the removed
// prefix before the first missing or invalid handle
body_property_remove_batch :: proc (
	table: ^Body_Property_Table($T), handles: []Body_Handle,
) -> (int, Status)
{
	if table == nil
	{
		return 0, .Invalid_Argument;
	}
	for index in 0 ..< len(handles)
	{
		status := body_property_remove(table, handles[index]);
		if status != .Ok
		{
			return index, status;
		}
	}
	return len(handles), .Ok;
}

// body_property_clear removes all entries, retains capacity, and invalidates all
// previously issued keys
body_property_clear :: proc (table: ^Body_Property_Table($T)) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return property_storage_clear(&table.storage);
}

// body_property_destroy releases owned storage and invalidates all keys. the table
// may be initialized again at the same address
body_property_destroy :: proc (table: ^Body_Property_Table($T)) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return property_storage_destroy(&table.storage);
}
