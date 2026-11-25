package physics


// Static_Property_Key identifies one static-property lifetime and rejects stale
// references after numeric static-handle reuse
Static_Property_Key :: struct
{
	handle:     Static_Handle,
	generation: u64,
	epoch:      u64,
	owner:      rawptr,
}

// Static_Property_Table stores caller-owned dense values indexed by Static_Handle
Static_Property_Table :: struct($T: typeid)
{
	storage: property_storage(T),
}

// static_property_init initializes a dense caller-owned static property table
static_property_init :: proc (
	table: ^Static_Property_Table($T),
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

// static_property_ensure_capacity grows static property storage geometrically
static_property_ensure_capacity :: proc (
	table: ^Static_Property_Table($T), capacity: int,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return property_storage_ensure_capacity(&table.storage, capacity);
}

// static_property_capacity returns the current static slot capacity
static_property_capacity :: #force_inline proc "contextless" (
	table: ^Static_Property_Table($T),
) -> int
{
	if table == nil || table.storage.state != .Ready
	{
		return 0;
	}
	return table.storage.capacity;
}

// static_property_set creates or updates one static value. allocation may occur on
// growth. updating an existing value preserves its key generation
static_property_set :: proc (
	table: ^Static_Property_Table($T), handle: Static_Handle, value: T,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	_, status := property_storage_set(&table.storage, int(handle.value), value);
	return status;
}

// static_property_set_batch applies values in input order and returns the committed
// prefix before the first failure
static_property_set_batch :: proc (
	table: ^Static_Property_Table($T), handles: []Static_Handle, values: []T,
) -> (int, Status)
{
	if table == nil || len(handles) != len(values)
	{
		return 0, .Invalid_Argument;
	}
	for index in 0 ..< len(handles)
	{
		status := static_property_set(table, handles[index], values[index]);
		if status != .Ok
		{
			return index, status;
		}
	}
	return len(handles), .Ok;
}

// static_property_get returns one current value without allocation
static_property_get :: #force_inline proc "contextless" (
	table: ^Static_Property_Table($T), handle: Static_Handle,
) -> (^T, Status)
{
	if table == nil
	{
		return nil, .Invalid_Argument;
	}
	return property_storage_get(&table.storage, int(handle.value));
}

// static_property_key captures a generation-protected key for one entry
static_property_key :: #force_inline proc "contextless" (
	table: ^Static_Property_Table($T), handle: Static_Handle,
) -> (Static_Property_Key, Status)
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

// static_property_get_key rejects removed, cleared, destroyed, or reused lifetimes
static_property_get_key :: #force_inline proc "contextless" (
	table: ^Static_Property_Table($T), key: Static_Property_Key,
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

// static_property_remove clears one property and invalidates its prior keys. call
// it after the matching successful static removal
static_property_remove :: proc (
	table: ^Static_Property_Table($T), handle: Static_Handle,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return property_storage_remove(&table.storage, int(handle.value));
}

// static_property_remove_batch removes entries in input order and returns the
// successful prefix
static_property_remove_batch :: proc (
	table: ^Static_Property_Table($T), handles: []Static_Handle,
) -> (int, Status)
{
	if table == nil
	{
		return 0, .Invalid_Argument;
	}
	for index in 0 ..< len(handles)
	{
		status := static_property_remove(table, handles[index]);
		if status != .Ok
		{
			return index, status;
		}
	}
	return len(handles), .Ok;
}

// static_property_clear removes all entries while retaining capacity
static_property_clear :: proc (table: ^Static_Property_Table($T)) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return property_storage_clear(&table.storage);
}

// static_property_destroy releases storage and permits later reinitialization
static_property_destroy :: proc (table: ^Static_Property_Table($T)) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return property_storage_destroy(&table.storage);
}
