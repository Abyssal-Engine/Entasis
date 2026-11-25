package entasis_c

import shared "entasis:bindings/c/shared"
import "base:intrinsics"
import collections "entasis:collections"
import physics "entasis:physics"

// all bridge operations stay outside the direct Odin hot path.
// query and view records use fixed layouts. all-hit outputs and event drains
// write directly to caller-owned storage and perform no bridge allocation

ENTASIS_PROPERTY_MINIMUM_CAPACITY :: 16;
ENTASIS_PROPERTY_MAX_ALIGNMENT    :: 4096;
// -----------------------------------------------------------------------------
// type-erased dense property tables
// -----------------------------------------------------------------------------

abi_property_storage :: struct
{
	allocation:           rawptr,
	generations:          [^]u64,
	values:               rawptr,
	capacity:             int,
	value_size:           int,
	value_stride:         int,
	value_alignment:      int,
	allocation_size:      int,
	allocation_alignment: int,
	epoch:                u64,
}

abi_property_align_up :: #force_inline proc "contextless" (
	value, alignment: int,
) -> (int, physics.Status)
{
	if alignment <= 0 || alignment & (alignment - 1) != 0 ||
		value < 0 || value > max(int) - (alignment - 1)
	{
		return 0, .Capacity_Missing;
	}
	return (value + alignment - 1) & ~(alignment - 1), .Ok;
}

abi_property_epoch_next :: #force_inline proc "contextless" (epoch: u64) -> u64
{
	if epoch == max(u64)
	{
		return 1;
	}
	return epoch + 1;
}

abi_property_generation_present :: #force_inline proc "contextless" (generation: u64) -> collections.Presence_Status
{
	return .Present if generation & 1 != 0 else .Missing;
}

abi_property_storage_layout :: proc "contextless" (
	capacity, value_stride, value_alignment: int,
) -> (values_offset, allocation_size, allocation_alignment: int, status: physics.Status)
{
	if capacity < 0 || value_stride <= 0 || value_alignment <= 0 ||
	capacity > max(int) / size_of(u64)
	{
		return 0, 0, 0, .Capacity_Missing;
	}
	generation_bytes: int = capacity * size_of(u64);
	values_offset, status = abi_property_align_up(generation_bytes, value_alignment);
	if status != .Ok || capacity > (max(int) - values_offset) / value_stride
	{
		return 0, 0, 0, .Capacity_Missing;
	}
	allocation_size = values_offset + capacity * value_stride;
	allocation_alignment = max(align_of(u64), value_alignment);
	return values_offset, allocation_size, allocation_alignment, .Ok;
}

abi_property_storage_release :: proc "contextless" (
	storage: ^abi_property_storage,
	allocator: ^shared.Allocator,
)
{
	if storage == nil
	{
		return;
	}
	if storage.allocation != nil
	{
		abi_resource_free(
			storage.allocation,
			storage.allocation_size,
			storage.allocation_alignment,
			allocator,
		);
	}
	storage.allocation = nil;
	storage.generations = nil;
	storage.values = nil;
	storage.capacity = 0;
	storage.allocation_size = 0;
	storage.allocation_alignment = 0;
}

abi_property_storage_grow :: proc "contextless" (
	storage: ^abi_property_storage,
	minimum_capacity: int,
	allocator: ^shared.Allocator,
) -> physics.Status
{
	if storage == nil || minimum_capacity < 0
	{
		return .Invalid_Argument;
	}
	if minimum_capacity <= storage.capacity
	{
		return .Ok;
	}
	target := max(storage.capacity, ENTASIS_PROPERTY_MINIMUM_CAPACITY);
	for target < minimum_capacity
	{
		if target > max(int) / 2
		{
			target = minimum_capacity;
			break;
		}
		target *= 2;
	}
	values_offset, allocation_size, allocation_alignment: int;
	layout_status: physics.Status;
	values_offset, allocation_size, allocation_alignment, layout_status = abi_property_storage_layout(
		target, storage.value_stride, storage.value_alignment,
	);
	if layout_status != .Ok
	{
		return .Capacity_Missing;
	}
	memory, _, status := abi_resource_allocate_owned(allocation_size, allocation_alignment, allocator);
	if status != .Ok
	{
		return status;
	}
	new_generations := ([^]u64)(memory);
	new_values := rawptr(uintptr(memory) + uintptr(values_offset));
	if storage.capacity > 0
	{
		intrinsics.mem_copy_non_overlapping(
			new_generations, storage.generations, storage.capacity * size_of(u64),
		);
		intrinsics.mem_copy_non_overlapping(
			new_values, storage.values, storage.capacity * storage.value_stride,
		);
	}
	old_allocation := storage.allocation;
	old_size := storage.allocation_size;
	old_alignment := storage.allocation_alignment;
	storage.allocation = memory;
	storage.generations = new_generations;
	storage.values = new_values;
	storage.capacity = target;
	storage.allocation_size = allocation_size;
	storage.allocation_alignment = allocation_alignment;
	if old_allocation != nil
	{
		abi_resource_free(old_allocation, old_size, old_alignment, allocator);
	}
	return .Ok;
}

abi_property_storage_configure :: proc "contextless" (
	storage: ^abi_property_storage,
	value_size, value_alignment, initial_capacity: u64,
	allocator: ^shared.Allocator,
) -> physics.Status
{
	if storage == nil || value_size == 0 || !abi_count_valid(value_size) ||
	!abi_count_valid(value_alignment) || !abi_count_valid(initial_capacity)
	{
		return .Invalid_Argument;
	}
	alignment := int(value_alignment);
	if alignment == 0
	{
		alignment = align_of(uintptr);
	}
	if alignment > ENTASIS_PROPERTY_MAX_ALIGNMENT || alignment <= 0 || alignment & (alignment - 1) != 0
	{
		return .Invalid_Argument;
	}
	stride: int;
	stride_status: physics.Status;
	stride, stride_status = abi_property_align_up(int(value_size), alignment);
	if stride_status != .Ok || stride <= 0
	{
		return .Capacity_Missing;
	}
	storage.value_size = int(value_size);
	storage.value_stride = stride;
	storage.value_alignment = alignment;
	storage.epoch = 1;
	if initial_capacity > 0
	{
		return abi_property_storage_grow(storage, int(initial_capacity), allocator);
	}
	return .Ok;
}

abi_property_value_pointer :: #force_inline proc "contextless" (
	storage: ^abi_property_storage,
	index: int,
) -> rawptr
{
	return rawptr(uintptr(storage.values) + uintptr(index * storage.value_stride));
}

abi_property_storage_set :: proc "contextless" (
	storage: ^abi_property_storage,
	index: int,
	value: rawptr,
	allocator: ^shared.Allocator,
) -> physics.Status
{
	if storage == nil || value == nil || index < 0
	{
		return .Invalid_Argument;
	}
	status := abi_property_storage_grow(storage, index + 1, allocator);
	if status != .Ok
	{
		return status;
	}
	generation: u64 = storage.generations[index];
	if abi_property_generation_present(generation) == .Missing
	{
		generation += 1;
		storage.generations[index] = generation;
	}
	destination := abi_property_value_pointer(storage, index);
	intrinsics.mem_zero(destination, storage.value_stride);
	intrinsics.mem_copy_non_overlapping(destination, value, storage.value_size);
	return .Ok;
}

abi_property_storage_get :: #force_inline proc "contextless" (
	storage: ^abi_property_storage,
	index: int,
) -> (rawptr, physics.Status)
{
	if storage == nil || index < 0
	{
		return nil, .Invalid_Argument;
	}
	if index >= storage.capacity || abi_property_generation_present(storage.generations[index]) == .Missing
	{
		return nil, .Not_Found;
	}
	return abi_property_value_pointer(storage, index), .Ok;
}

abi_property_storage_key_data :: #force_inline proc "contextless" (
	storage: ^abi_property_storage,
	index: int,
) -> (u64, u64, physics.Status)
{
	if storage == nil || index < 0
	{
		return 0, 0, .Invalid_Argument;
	}
	if index >= storage.capacity || abi_property_generation_present(storage.generations[index]) == .Missing
	{
		return 0, 0, .Not_Found;
	}
	return storage.generations[index], storage.epoch, .Ok;
}

abi_property_storage_get_key :: #force_inline proc "contextless" (
	storage: ^abi_property_storage,
	index: int,
	generation, epoch: u64,
) -> (rawptr, physics.Status)
{
	if storage == nil || index < 0
	{
		return nil, .Invalid_Argument;
	}
	if epoch == 0 || epoch != storage.epoch || generation == 0 ||
	index >= storage.capacity || storage.generations[index] != generation ||
	abi_property_generation_present(generation) == .Missing
	{
		return nil, .Not_Found;
	}
	return abi_property_value_pointer(storage, index), .Ok;
}

abi_property_storage_remove :: proc "contextless" (
	storage: ^abi_property_storage,
	index: int,
) -> physics.Status
{
	value, status := abi_property_storage_get(storage, index);
	if status != .Ok
	{
		return status;
	}
	intrinsics.mem_zero(value, storage.value_stride);
	generation := storage.generations[index];
	if generation == max(u64)
	{
		storage.generations[index] = 0;
		storage.epoch = abi_property_epoch_next(storage.epoch);
	}
	else
	{
		storage.generations[index] = generation + 1;
	}
	return .Ok;
}

abi_property_storage_clear :: proc "contextless" (
	storage: ^abi_property_storage,
) -> physics.Status
{
	if storage == nil
	{
		return .Invalid_Argument;
	}
	if storage.capacity > 0
	{
		intrinsics.mem_zero(storage.generations, storage.capacity * size_of(u64));
		intrinsics.mem_zero(storage.values, storage.capacity * storage.value_stride);
	}
	storage.epoch = abi_property_epoch_next(storage.epoch);
	return .Ok;
}

abi_property_identity_index :: #force_inline proc "contextless" (value: i32) -> (int, physics.Status)
{
	if value < 0
	{
		return -1, .Invalid_Argument;
	}
	return int(value), .Ok;
}
