package physics

import "base:intrinsics"
import "base:runtime"
import "core:mem"
import collections "entasis:collections"
import pool "entasis:memory"

@(private)
property_table_state :: enum u8
{
	Uninitialized,
	Ready,
	Disposed,
}

@(private)
property_storage :: struct($T: typeid)
{
	values:      [^]T,
	generations: [^]u64,
	capacity:    int,
	allocator:   Allocator,
	epoch:       u64,
	state:       property_table_state,
}

@(private)
property_allocator :: #force_inline proc (allocator: Allocator) -> Allocator
{
	if allocator.procedure == nil
	{
		return runtime.heap_allocator();
	}
	return allocator;
}

@(private)
property_epoch_next :: #force_inline proc "contextless" (epoch: u64) -> u64
{
	next := epoch + 1;
	if next == 0
	{
		next = 1;
	}
	return next;
}

@(private)
property_generation_present :: #force_inline proc "contextless" (generation: u64) -> collections.Presence_Status
{
	return .Present if generation & 1 == 1 else .Missing;
}

@(private)
property_generation_activate :: #force_inline proc "contextless" (generation: u64) -> u64
{
	if property_generation_present(generation) == .Present
	{
		return generation;
	}
	return generation + 1;
}

@(private)
property_storage_memory_size :: proc "contextless" ($T: typeid, capacity: int) -> (int, Status)
{
	if capacity < 0
	{
		return 0, .Invalid_Argument;
	}
	if capacity == 0
	{
		return 0, .Ok;
	}
	value_size := size_of(T);
	if value_size <= 0 || capacity > max(int) / value_size
	{
		return 0, .Capacity_Missing;
	}
	return capacity * value_size, .Ok;
}

@(private)
property_storage_allocate_values :: proc (
	$T: typeid, capacity: int, allocator: Allocator, allocation: ^pool.Memory_Status = nil,
) -> ([^]T, Status)
{
	byte_count, size_status := property_storage_memory_size(T, capacity);
	if size_status != .Ok
	{
		return nil, size_status;
	}
	if byte_count == 0
	{
		return nil, .Ok;
	}
	memory, allocation_error := mem.alloc(byte_count, align_of(T), allocator);
	if allocation_error != nil || memory == nil
	{
		pool.record_allocator_refusal(.Out_Of_Memory, allocation);
		return nil, .Capacity_Missing;
	}
	intrinsics.mem_zero(memory, byte_count);
	return ([^]T)(memory), .Ok;
}

@(private)
property_storage_allocate_generations :: proc (
	capacity: int, allocator: Allocator, allocation: ^pool.Memory_Status = nil,
) -> ([^]u64, Status)
{
	if capacity < 0 || capacity > max(int) / size_of(u64)
	{
		return nil, .Capacity_Missing;
	}
	if capacity == 0
	{
		return nil, .Ok;
	}
	byte_count := capacity * size_of(u64);
	memory, allocation_error := mem.alloc(byte_count, align_of(u64), allocator);
	if allocation_error != nil || memory == nil
	{
		pool.record_allocator_refusal(.Out_Of_Memory, allocation);
		return nil, .Capacity_Missing;
	}
	intrinsics.mem_zero(memory, byte_count);
	return ([^]u64)(memory), .Ok;
}

@(private)
property_storage_release :: proc (storage: ^property_storage($T)) -> Status
{
	if storage == nil
	{
		return .Invalid_Argument;
	}
	result := Status.Ok;
	if storage.values != nil
	{
		if mem.free(storage.values, storage.allocator) != .None
		{
			result = .Invalid_Argument;
		}
	}
	if storage.generations != nil
	{
		if mem.free(storage.generations, storage.allocator) != .None && result == .Ok
		{
			result = .Invalid_Argument;
		}
	}
	storage.values = nil;
	storage.generations = nil;
	storage.capacity = 0;
	return result;
}

@(private)
property_storage_init :: proc (
	storage: ^property_storage($T), initial_capacity: int, allocator: Allocator,
) -> Status
{
	if storage == nil || initial_capacity < 0 || storage.state == .Ready
	{
		return .Invalid_Argument;
	}
	actual_allocator := property_allocator(allocator);
	values, values_status := property_storage_allocate_values(T, initial_capacity, actual_allocator);
	if values_status != .Ok
	{
		return values_status;
	}
	generations, generations_status := property_storage_allocate_generations(initial_capacity, actual_allocator);
	if generations_status != .Ok
	{
		if values != nil
		{
			_ = mem.free(values, actual_allocator);
		}
		return generations_status;
	}
	epoch := property_epoch_next(storage.epoch);
	storage^ = {
		values=values,
		generations=generations,
		capacity=initial_capacity,
		allocator=actual_allocator,
		epoch=epoch,
		state=.Ready,
	};
	return .Ok;
}

@(private)
property_storage_growth_capacity :: proc "contextless" (
	current_capacity, required_capacity: int,
) -> (int, Status)
{
	if current_capacity < 0 || required_capacity < 0
	{
		return 0, .Invalid_Argument;
	}
	if required_capacity <= current_capacity
	{
		return current_capacity, .Ok;
	}
	target := max(current_capacity, 16);
	for target < required_capacity
	{
		if target > max(int) / 2
		{
			target = required_capacity;
			break;
		}
		target *= 2;
	}
	return target, .Ok;
}

@(private)
property_storage_ensure_capacity :: proc (
	storage: ^property_storage($T), required_capacity: int, allocation: ^pool.Memory_Status = nil,
) -> Status
{
	if storage == nil || storage.state != .Ready
	{
		return .Disposed;
	}
	if required_capacity < 0
	{
		return .Invalid_Argument;
	}
	if required_capacity <= storage.capacity
	{
		return .Ok;
	}
	target, growth_status := property_storage_growth_capacity(storage.capacity, required_capacity);
	if growth_status != .Ok
	{
		return growth_status;
	}
	new_values, values_status := property_storage_allocate_values(T, target, storage.allocator, allocation);
	if values_status != .Ok
	{
		return values_status;
	}
	new_generations, generations_status := property_storage_allocate_generations(target, storage.allocator, allocation);
	if generations_status != .Ok
	{
		if new_values != nil
		{
			_ = mem.free(new_values, storage.allocator);
		}
		return generations_status;
	}
	if storage.capacity > 0
	{
		intrinsics.mem_copy(
			new_values,
			storage.values,
			storage.capacity * size_of(T),
		);
		intrinsics.mem_copy(
			new_generations,
			storage.generations,
			storage.capacity * size_of(u64),
		);
	}
	old_values := storage.values;
	old_generations := storage.generations;
	storage.values = new_values;
	storage.generations = new_generations;
	storage.capacity = target;
	if old_values != nil
	{
		_ = mem.free(old_values, storage.allocator);
	}
	if old_generations != nil
	{
		_ = mem.free(old_generations, storage.allocator);
	}
	return .Ok;
}

@(private)
property_storage_set :: proc (
	storage: ^property_storage($T), index: int, value: T,
) -> (u64, Status)
{
	if storage == nil || storage.state != .Ready
	{
		return 0, .Disposed;
	}
	if index < 0
	{
		return 0, .Invalid_Argument;
	}
	capacity_status := property_storage_ensure_capacity(storage, index + 1);
	if capacity_status != .Ok
	{
		return 0, capacity_status;
	}
	generation := property_generation_activate(storage.generations[index]);
	storage.generations[index] = generation;
	storage.values[index] = value;
	return generation, .Ok;
}

@(private)
property_storage_get :: #force_inline proc "contextless" (
	storage: ^property_storage($T), index: int,
) -> (^T, Status)
{
	if storage == nil || storage.state != .Ready
	{
		return nil, .Disposed;
	}
	if index < 0
	{
		return nil, .Invalid_Argument;
	}
	if index >= storage.capacity || property_generation_present(storage.generations[index]) == .Missing
	{
		return nil, .Not_Found;
	}
	return &storage.values[index], .Ok;
}

@(private)
property_storage_get_generation :: #force_inline proc "contextless" (
	storage: ^property_storage($T), index: int, generation: u64, epoch: u64,
) -> (^T, Status)
{
	if storage == nil || storage.state != .Ready
	{
		return nil, .Disposed;
	}
	if index < 0
	{
		return nil, .Invalid_Argument;
	}
	if epoch != storage.epoch || index >= storage.capacity ||
		generation == 0 || storage.generations[index] != generation ||
		property_generation_present(generation) == .Missing
	{
		return nil, .Not_Found;
	}
	return &storage.values[index], .Ok;
}

@(private)
property_storage_key_data :: #force_inline proc "contextless" (
	storage: ^property_storage($T), index: int,
) -> (u64, u64, Status)
{
	if storage == nil || storage.state != .Ready
	{
		return 0, 0, .Disposed;
	}
	if index < 0
	{
		return 0, 0, .Invalid_Argument;
	}
	if index >= storage.capacity || property_generation_present(storage.generations[index]) == .Missing
	{
		return 0, 0, .Not_Found;
	}
	return storage.generations[index], storage.epoch, .Ok;
}

@(private)
property_storage_remove :: proc (
	storage: ^property_storage($T), index: int,
) -> Status
{
	if storage == nil || storage.state != .Ready
	{
		return .Disposed;
	}
	if index < 0
	{
		return .Invalid_Argument;
	}
	if index >= storage.capacity || property_generation_present(storage.generations[index]) == .Missing
	{
		return .Not_Found;
	}
	storage.values[index] = {};
	generation := storage.generations[index];
	if generation == max(u64)
	{
		storage.generations[index] = 0;
		storage.epoch = property_epoch_next(storage.epoch);
	}
	else
	{
		storage.generations[index] = generation + 1;
	}
	return .Ok;
}

@(private)
property_storage_clear :: proc (storage: ^property_storage($T)) -> Status
{
	if storage == nil || storage.state != .Ready
	{
		return .Disposed;
	}
	if storage.capacity > 0
	{
		intrinsics.mem_zero(storage.values, storage.capacity * size_of(T));
		intrinsics.mem_zero(storage.generations, storage.capacity * size_of(u64));
	}
	storage.epoch = property_epoch_next(storage.epoch);
	return .Ok;
}

@(private)
property_storage_destroy :: proc (storage: ^property_storage($T)) -> Status
{
	if storage == nil || storage.state != .Ready
	{
		return .Disposed;
	}
	epoch := property_epoch_next(storage.epoch);
	result := property_storage_release(storage);
	storage.epoch = epoch;
	storage.state = .Disposed;
	return result;
}
