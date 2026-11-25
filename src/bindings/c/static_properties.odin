package entasis_c

import shared "entasis:bindings/c/shared"
import physics "entasis:physics"

ENTASIS_STATIC_PROPERTY_MAGIC     :: u64(0x454E545350524F50);

abi_static_property_resource :: struct
{
	magic:     u64,
	allocator: shared.Allocator,
	storage:   abi_property_storage,
}

abi_static_property_get_resource :: #force_inline proc "contextless" (
	handle: ^Entasis_Static_Property_Table,
) -> ^abi_static_property_resource
{
	if handle == nil || handle.opaque == nil
	{
		return nil;
	}
	resource := (^abi_static_property_resource)(handle.opaque);
	if resource.magic != ENTASIS_STATIC_PROPERTY_MAGIC
	{
		return nil;
	}
	return resource;
}

// static property wrappers mirror the body table while preserving an independent namespace
abi_static_property_init :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	value_size, value_alignment, initial_capacity: u64,
	allocator: ^Entasis_Allocator,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if table == nil || table.opaque != nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	memory, allocator_copy, status := abi_resource_allocate(
		size_of(abi_static_property_resource), align_of(abi_static_property_resource), allocator,
	);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .None);
	}
	resource := (^abi_static_property_resource)(memory);
	resource.allocator = allocator_copy;
	status = abi_property_storage_configure(
		&resource.storage,
		value_size,
		value_alignment,
		initial_capacity,
		&resource.allocator
	);
	if status != .Ok
	{
		abi_property_storage_release(&resource.storage, &resource.allocator);
		abi_resource_free(
			resource,
			size_of(abi_static_property_resource),
			align_of(abi_static_property_resource),
			&resource.allocator
		);
		return abi_status_finish(status, diagnostic, .None);
	}
	resource.magic = ENTASIS_STATIC_PROPERTY_MAGIC;
	table.opaque = resource;
	return abi_status_finish(.Ok, diagnostic, .None);
}

abi_static_property_ensure_capacity :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	capacity: u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	if !abi_count_valid(capacity)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	return abi_status_finish(
		abi_property_storage_grow(&resource.storage, int(capacity), &resource.allocator),
		diagnostic,
		.None
	);
}

abi_static_property_capacity :: #force_inline proc "contextless" (table: ^Entasis_Static_Property_Table) -> u64
{
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return 0;
	}
	return u64(resource.storage.capacity);
}

abi_static_property_set :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	handle: Entasis_Static_Handle,
	value: rawptr,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	index, status := abi_property_identity_index(handle.value);
	if status == .Ok
	{
		status = abi_property_storage_set(&resource.storage, index, value, &resource.allocator);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_static_property_set_batch :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	handles: [^]Entasis_Static_Handle,
	values: rawptr,
	value_stride, count: u64,
	out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	if !abi_count_valid(count) || !abi_count_valid(value_stride) ||
	(count > 0 && (handles == nil || values == nil)) || value_stride < u64(resource.storage.value_size)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	maximum_index := -1;
	for index in 0 ..< int(count)
	{
		if handles[index].value < 0
		{
			return abi_status_finish(.Invalid_Argument, diagnostic, .None, i32(index));
		}
		maximum_index = max(maximum_index, int(handles[index].value));
	}
	status := physics.Status.Ok;
	if maximum_index >= 0
	{
		status = abi_property_storage_grow(&resource.storage, maximum_index + 1, &resource.allocator);
	}
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .None);
	}
	for index in 0 ..< int(count)
	{
		value := rawptr(uintptr(values) + uintptr(index) * uintptr(value_stride));
		status = abi_property_storage_set(&resource.storage, int(handles[index].value), value, &resource.allocator);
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

abi_static_property_get :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	handle: Entasis_Static_Handle,
	out_value: ^rawptr,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_value == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_value^ = nil;
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	value, status := abi_property_storage_get(&resource.storage, int(handle.value));
	if status == .Ok
	{
		out_value^ = value;
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_static_property_key :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	handle: Entasis_Static_Handle,
	out_key: ^Entasis_Static_Property_Key,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_key == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_key^ = {};
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	generation, epoch, status := abi_property_storage_key_data(&resource.storage, int(handle.value));
	if status == .Ok
	{
		out_key^ = {handle=handle, generation=generation, epoch=epoch, owner=u64(uintptr(resource))};
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_static_property_get_key :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	key: Entasis_Static_Property_Key,
	out_value: ^rawptr,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_value == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_value^ = nil;
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	if key.owner != u64(uintptr(resource))
	{
		return abi_status_finish(.Not_Found, diagnostic, .None);
	}
	value, status := abi_property_storage_get_key(&resource.storage, int(key.handle.value), key.generation, key.epoch);
	if status == .Ok
	{
		out_value^ = value;
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_static_property_remove :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	handle: Entasis_Static_Handle,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	return abi_status_finish(abi_property_storage_remove(&resource.storage, int(handle.value)), diagnostic, .None);
}

abi_static_property_remove_batch :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	handles: [^]Entasis_Static_Handle,
	count: u64,
	out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	if !abi_count_valid(count) || (count > 0 && handles == nil)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	for index in 0 ..< int(count)
	{
		status := abi_property_storage_remove(&resource.storage, int(handles[index].value));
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

abi_static_property_clear :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	return abi_status_finish(abi_property_storage_clear(&resource.storage), diagnostic, .None);
}

abi_static_property_destroy :: proc "contextless" (
	table: ^Entasis_Static_Property_Table,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource := abi_static_property_get_resource(table);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .None);
	}
	allocator := resource.allocator;
	abi_property_storage_release(&resource.storage, &allocator);
	resource.magic = 0;
	table.opaque = nil;
	abi_resource_free(
		resource,
		size_of(abi_static_property_resource),
		align_of(abi_static_property_resource),
		&allocator
	);
	return abi_status_finish(.Ok, diagnostic, .None);
}
