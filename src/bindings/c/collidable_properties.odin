package entasis_c

import shared "entasis:bindings/c/shared"
import physics "entasis:physics"

ENTASIS_COLLIDABLE_PROPERTY_MAGIC :: u64(0x454E544350524F50);

abi_collidable_property_resource_v1 :: struct
{
	magic:     u64,
	allocator: shared.Allocator,
	bodies:    abi_property_storage,
	statics:   abi_property_storage,
}

abi_collidable_property_get_resource :: #force_inline proc "contextless" (
	handle: ^Entasis_Collidable_Property_Table,
) -> ^abi_collidable_property_resource_v1
{
	if handle == nil || handle.opaque == nil
	{
		return nil;
	}
	resource := (^abi_collidable_property_resource_v1)(handle.opaque);
	if resource.magic != ENTASIS_COLLIDABLE_PROPERTY_MAGIC
	{
		return nil;
	}
	return resource;
}

abi_property_collidable_index :: #force_inline proc "contextless" (
	collidable: Entasis_Collidable_Reference,
) -> (index: int, mobility: physics.Body_Mobility, status: physics.Status)
{
	packed_mobility: u8 = u8(collidable.packed >> 30);
	if packed_mobility > 2
	{
		return -1, .Dynamic, .Invalid_Argument;
	}
	index = int(collidable.packed & 0x3fff_ffff);
	return index, physics.Body_Mobility(packed_mobility), .Ok;
}

// collidable properties keep body and static handle spaces separate within one resource
abi_collidable_property_init :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	value_size, value_alignment, body_capacity, static_capacity: u64,
	allocator: ^Entasis_Allocator,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if table == nil || table.opaque != nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	memory, allocator_copy, status := abi_resource_allocate(
		size_of(abi_collidable_property_resource_v1), align_of(abi_collidable_property_resource_v1), allocator,
	);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .None);
	}
	resource := (^abi_collidable_property_resource_v1)(memory);
	resource.allocator = allocator_copy;
	status = abi_property_storage_configure(
		&resource.bodies,
		value_size,
		value_alignment,
		body_capacity,
		&resource.allocator
	);
	if status == .Ok
	{
		status = abi_property_storage_configure(
			&resource.statics,
			value_size,
			value_alignment,
			static_capacity,
			&resource.allocator
		);
	}
	if status != .Ok
	{
		abi_property_storage_release(&resource.bodies, &resource.allocator);
		abi_property_storage_release(&resource.statics, &resource.allocator);
		abi_resource_free(
			resource,
			size_of(abi_collidable_property_resource_v1),
			align_of(abi_collidable_property_resource_v1),
			&resource.allocator
		);
		return abi_status_finish(status, diagnostic, .None);
	}
	resource.magic = ENTASIS_COLLIDABLE_PROPERTY_MAGIC;
	table.opaque = resource;
	return abi_status_finish(.Ok, diagnostic, .None);
}

abi_collidable_property_ensure_capacity :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	body_capacity, static_capacity: u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource := abi_collidable_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	if !abi_count_valid(body_capacity) || !abi_count_valid(static_capacity)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	status := abi_property_storage_grow(&resource.bodies, int(body_capacity), &resource.allocator);
	if status == .Ok
	{
		status = abi_property_storage_grow(&resource.statics, int(static_capacity), &resource.allocator);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_collidable_property_set :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	collidable: Entasis_Collidable_Reference,
	value: rawptr,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource := abi_collidable_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	index: int;
	mobility: physics.Body_Mobility;
	status: physics.Status;
	index, mobility, status = abi_property_collidable_index(collidable);
	if status == .Ok
	{
		storage: ^abi_property_storage = &resource.statics if mobility == .Static else &resource.bodies;
		status = abi_property_storage_set(storage, index, value, &resource.allocator);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_collidable_property_set_batch :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	collidables: [^]Entasis_Collidable_Reference,
	values: rawptr,
	value_stride, count: u64,
	out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	resource := abi_collidable_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	if !abi_count_valid(count) || !abi_count_valid(value_stride) ||
	(count > 0 && (collidables == nil || values == nil)) || value_stride < u64(resource.bodies.value_size)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	body_max, static_max := -1, -1;
	for index in 0 ..< int(count)
	{
		slot: int;
		mobility: physics.Body_Mobility;
		status: physics.Status;
		slot, mobility, status = abi_property_collidable_index(collidables[index]);
		if status != .Ok
		{
			return abi_status_finish(status, diagnostic, .None, i32(index));
		}
		if mobility == .Static
		{
			static_max = max(static_max, slot);
		}
		else
		{
			body_max = max(body_max, slot);
		}
	}
	status := physics.Status.Ok;
	if body_max >= 0
	{
		status = abi_property_storage_grow(&resource.bodies, body_max + 1, &resource.allocator);
	}
	if status == .Ok && static_max >= 0
	{
		status = abi_property_storage_grow(&resource.statics, static_max + 1, &resource.allocator);
	}
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .None);
	}
	for index in 0 ..< int(count)
	{
		slot: int;
		mobility: physics.Body_Mobility;
		slot, mobility, _ = abi_property_collidable_index(collidables[index]);
		storage: ^abi_property_storage = &resource.statics if mobility == .Static else &resource.bodies;
		value := rawptr(uintptr(values) + uintptr(index) * uintptr(value_stride));
		status = abi_property_storage_set(storage, slot, value, &resource.allocator);
		if status != .Ok
		{
			return abi_status_finish(status, diagnostic, .None, i32(index));
		}
		if out_completed != nil
		{
			out_completed^ = u64(index + 1);
		}
	}
	return abi_status_finish(.Ok, diagnostic, .None);
}

abi_collidable_property_get :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	collidable: Entasis_Collidable_Reference,
	out_value: ^rawptr,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_value == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_value^ = nil;
	resource := abi_collidable_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	index: int;
	mobility: physics.Body_Mobility;
	status: physics.Status;
	index, mobility, status = abi_property_collidable_index(collidable);
	if status == .Ok
	{
		storage: ^abi_property_storage = &resource.statics if mobility == .Static else &resource.bodies;
		value: rawptr;
		value, status = abi_property_storage_get(storage, index);
		if status == .Ok
		{
			out_value^ = value;
		}
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_collidable_property_key :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	collidable: Entasis_Collidable_Reference,
	out_key: ^Entasis_Collidable_Property_Key,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_key == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_key^ = {};
	resource := abi_collidable_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	index: int;
	mobility: physics.Body_Mobility;
	status: physics.Status;
	index, mobility, status = abi_property_collidable_index(collidable);
	if status == .Ok
	{
		storage: ^abi_property_storage = &resource.statics if mobility == .Static else &resource.bodies;
		generation, epoch: u64;
		generation, epoch, status = abi_property_storage_key_data(storage, index);
		if status == .Ok
		{
			out_key^ = {collidable=collidable, generation=generation, epoch=epoch, owner=u64(uintptr(resource))};
		}
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_collidable_property_get_key :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	key: Entasis_Collidable_Property_Key,
	out_value: ^rawptr,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_value == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_value^ = nil;
	resource := abi_collidable_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	if key.owner != u64(uintptr(resource))
	{
		return abi_status_finish(.Not_Found, diagnostic, .None);
	}
	index: int;
	mobility: physics.Body_Mobility;
	status: physics.Status;
	index, mobility, status = abi_property_collidable_index(key.collidable);
	if status == .Ok
	{
		storage: ^abi_property_storage = &resource.statics if mobility == .Static else &resource.bodies;
		value: rawptr;
		value, status = abi_property_storage_get_key(storage, index, key.generation, key.epoch);
		if status == .Ok
		{
			out_value^ = value;
		}
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_collidable_property_remove :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	collidable: Entasis_Collidable_Reference,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource := abi_collidable_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	index: int;
	mobility: physics.Body_Mobility;
	status: physics.Status;
	index, mobility, status = abi_property_collidable_index(collidable);
	if status == .Ok
	{
		storage: ^abi_property_storage = &resource.statics if mobility == .Static else &resource.bodies;
		status = abi_property_storage_remove(storage, index);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_collidable_property_remove_batch :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	collidables: [^]Entasis_Collidable_Reference,
	count: u64,
	out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	resource := abi_collidable_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	if !abi_count_valid(count) || (count > 0 && collidables == nil)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	for index in 0 ..< int(count)
	{
		slot: int;
		mobility: physics.Body_Mobility;
		status: physics.Status;
		slot, mobility, status = abi_property_collidable_index(collidables[index]);
		if status == .Ok
		{
			storage: ^abi_property_storage = &resource.statics if mobility == .Static else &resource.bodies;
			status = abi_property_storage_remove(storage, slot);
		}
		if status != .Ok
		{
			return abi_status_finish(status, diagnostic, .None, i32(index));
		}
		if out_completed != nil
		{
			out_completed^ = u64(index + 1);
		}
	}
	return abi_status_finish(.Ok, diagnostic, .None);
}

abi_collidable_property_clear :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource := abi_collidable_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	status := abi_property_storage_clear(&resource.bodies);
	if status == .Ok
	{
		status = abi_property_storage_clear(&resource.statics);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_collidable_property_destroy :: proc "contextless" (
	table: ^Entasis_Collidable_Property_Table,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource := abi_collidable_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	allocator := resource.allocator;
	abi_property_storage_release(&resource.bodies, &allocator);
	abi_property_storage_release(&resource.statics, &allocator);
	resource.magic = 0;
	table.opaque = nil;
	abi_resource_free(
		resource,
		size_of(abi_collidable_property_resource_v1),
		align_of(abi_collidable_property_resource_v1),
		&allocator
	);
	return abi_status_finish(.Ok, diagnostic, .None);
}
