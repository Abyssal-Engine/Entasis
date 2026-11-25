package physics


// Collidable_Property_Key identifies one body or static property lifetime while
// preserving the separate body and static handle namespaces
Collidable_Property_Key :: struct
{
	collidable: Collidable_Reference,
	generation: u64,
	epoch:      u64,
	owner:      rawptr,
}

// Collidable_Property_Table combines independent body and static tables so equal
// numeric body and static handles never alias the same property slot
Collidable_Property_Table :: struct($T: typeid)
{
	bodies:  Body_Property_Table(T),
	statics: Static_Property_Table(T),
}

// collidable_property_init initializes independent body and static property spaces
// using one allocator policy
collidable_property_init :: proc (
	table: ^Collidable_Property_Table($T),
	body_capacity: int = 0,
	static_capacity: int = 0,
	allocator: Allocator = {},
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	body_status := body_property_init(&table.bodies, body_capacity, allocator);
	if body_status != .Ok
	{
		return body_status;
	}
	static_status := static_property_init(&table.statics, static_capacity, allocator);
	if static_status != .Ok
	{
		_ = body_property_destroy(&table.bodies);
		return static_status;
	}
	return .Ok;
}

// collidable_property_ensure_capacity grows body and static spaces independently
collidable_property_ensure_capacity :: proc (
	table: ^Collidable_Property_Table($T), body_capacity, static_capacity: int,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	body_status := body_property_ensure_capacity(&table.bodies, body_capacity);
	if body_status != .Ok
	{
		return body_status;
	}
	return static_property_ensure_capacity(&table.statics, static_capacity);
}

@(private)
collidable_property_body_index :: #force_inline proc "contextless" (
	collidable: Collidable_Reference,
) -> (int, Status)
{
	mobility := collidable_mobility(collidable);
	if mobility != .Dynamic && mobility != .Kinematic
	{
		return -1, .Invalid_Argument;
	}
	handle, status := collidable_body_handle(collidable);
	if status != .Ok
	{
		return -1, status;
	}
	return int(handle.value), .Ok;
}

@(private)
collidable_property_static_index :: #force_inline proc "contextless" (
	collidable: Collidable_Reference,
) -> (int, Status)
{
	if collidable_mobility(collidable) != .Static
	{
		return -1, .Invalid_Argument;
	}
	handle, status := collidable_static_handle(collidable);
	if status != .Ok
	{
		return -1, status;
	}
	return int(handle.value), .Ok;
}

// collidable_property_set dispatches to the body or static namespace encoded in the
// collidable reference
collidable_property_set :: proc (
	table: ^Collidable_Property_Table($T), collidable: Collidable_Reference, value: T,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	if collidable_mobility(collidable) == .Static
	{
		index, status := collidable_property_static_index(collidable);
		if status != .Ok
		{
			return status;
		}
		_, status = property_storage_set(&table.statics.storage, index, value);
		return status;
	}
	index, status := collidable_property_body_index(collidable);
	if status != .Ok
	{
		return status;
	}
	_, status = property_storage_set(&table.bodies.storage, index, value);
	return status;
}

// collidable_property_get performs allocation-free dense lookup in the selected
// body or static namespace
collidable_property_get :: #force_inline proc "contextless" (
	table: ^Collidable_Property_Table($T), collidable: Collidable_Reference,
) -> (^T, Status)
{
	if table == nil
	{
		return nil, .Invalid_Argument;
	}
	if collidable_mobility(collidable) == .Static
	{
		index, status := collidable_property_static_index(collidable);
		if status != .Ok
		{
			return nil, status;
		}
		return property_storage_get(&table.statics.storage, index);
	}
	index, status := collidable_property_body_index(collidable);
	if status != .Ok
	{
		return nil, status;
	}
	return property_storage_get(&table.bodies.storage, index);
}

// collidable_property_key captures one generation-protected collidable property key
collidable_property_key :: #force_inline proc "contextless" (
	table: ^Collidable_Property_Table($T), collidable: Collidable_Reference,
) -> (Collidable_Property_Key, Status)
{
	if table == nil
	{
		return {}, .Invalid_Argument;
	}
	generation, epoch: u64;
	status: Status;
	if collidable_mobility(collidable) == .Static
	{
		index, index_status := collidable_property_static_index(collidable);
		if index_status != .Ok
		{
			return {}, index_status;
		}
		generation, epoch, status = property_storage_key_data(&table.statics.storage, index);
	}
	else
	{
		index, index_status := collidable_property_body_index(collidable);
		if index_status != .Ok
		{
			return {}, index_status;
		}
		generation, epoch, status = property_storage_key_data(&table.bodies.storage, index);
	}
	if status != .Ok
	{
		return {}, status;
	}
	return {
		collidable=collidable,
		generation=generation,
		epoch=epoch,
		owner=rawptr(table),
	}, .Ok;
}

// collidable_property_get_key validates table identity, epoch, and slot generation
collidable_property_get_key :: #force_inline proc "contextless" (
	table: ^Collidable_Property_Table($T), key: Collidable_Property_Key,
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
	if collidable_mobility(key.collidable) == .Static
	{
		index, status := collidable_property_static_index(key.collidable);
		if status != .Ok
		{
			return nil, status;
		}
		return property_storage_get_generation(
			&table.statics.storage, index, key.generation, key.epoch,
		);
	}
	index, status := collidable_property_body_index(key.collidable);
	if status != .Ok
	{
		return nil, status;
	}
	return property_storage_get_generation(
		&table.bodies.storage, index, key.generation, key.epoch,
	);
}

// collidable_property_remove clears the selected body or static property lifetime
collidable_property_remove :: proc (
	table: ^Collidable_Property_Table($T), collidable: Collidable_Reference,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	if collidable_mobility(collidable) == .Static
	{
		index, status := collidable_property_static_index(collidable);
		if status != .Ok
		{
			return status;
		}
		return property_storage_remove(&table.statics.storage, index);
	}
	index, status := collidable_property_body_index(collidable);
	if status != .Ok
	{
		return status;
	}
	return property_storage_remove(&table.bodies.storage, index);
}

// collidable_property_clear clears both namespaces and retains their capacities
collidable_property_clear :: proc (table: ^Collidable_Property_Table($T)) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	body_status := body_property_clear(&table.bodies);
	static_status := static_property_clear(&table.statics);
	if body_status != .Ok
	{
		return body_status;
	}
	return static_status;
}

// collidable_property_destroy releases both namespaces
collidable_property_destroy :: proc (table: ^Collidable_Property_Table($T)) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	body_status := body_property_destroy(&table.bodies);
	static_status := static_property_destroy(&table.statics);
	if body_status != .Ok
	{
		return body_status;
	}
	return static_status;
}

// collidable_property_set_batch applies body and static values in exact input order
collidable_property_set_batch :: proc (
	table: ^Collidable_Property_Table($T),
	collidables: []Collidable_Reference,
	values: []T,
) -> (int, Status)
{
	if table == nil || len(collidables) != len(values)
	{
		return 0, .Invalid_Argument;
	}
	for index in 0 ..< len(collidables)
	{
		status := collidable_property_set(table, collidables[index], values[index]);
		if status != .Ok
		{
			return index, status;
		}
	}
	return len(collidables), .Ok;
}

// collidable_property_remove_batch removes entries in exact input order and returns
// the successful prefix
collidable_property_remove_batch :: proc (
	table: ^Collidable_Property_Table($T),
	collidables: []Collidable_Reference,
) -> (int, Status)
{
	if table == nil
	{
		return 0, .Invalid_Argument;
	}
	for index in 0 ..< len(collidables)
	{
		status := collidable_property_remove(table, collidables[index]);
		if status != .Ok
		{
			return index, status;
		}
	}
	return len(collidables), .Ok;
}
