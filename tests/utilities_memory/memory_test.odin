package utilities_memory_tests

import memory "entasis:memory"

import "core:testing"

next_random_u32 :: proc(state: ^u32) -> u32
{
	state^ = state^ * 1664525 + 1013904223;
	return state^;
}

@(test)
aligned_allocation_boundaries :: proc(t: ^testing.T)
{
	_, invalid_alignment := memory.aligned_allocate(128, 24);
	testing.expect_value(t, invalid_alignment, memory.Memory_Status.Invalid_Alignment);
	_, invalid_count := memory.aligned_allocate(0, 32);
	testing.expect_value(t, invalid_count, memory.Memory_Status.Invalid_Count);

	allocation, allocation_status := memory.aligned_allocate(257, 128);
	if !testing.expect_value(t, allocation_status, memory.Memory_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, allocation.byte_count, 257);
	testing.expect_value(t, allocation.alignment, 128);
	testing.expect_value(t, uintptr(allocation.memory) & 127, uintptr(0));
	testing.expect_value(t, memory.aligned_release(&allocation), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.aligned_release(&allocation), memory.Memory_Status.Invalid_Buffer);
}

@(test)
buffer_pool_bucket_ownership_and_churn :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	defer memory.buffer_pool_dispose(&pool);

	capacity, capacity_status := memory.buffer_pool_capacity_for_count(u32, 3);
	testing.expect_value(t, capacity_status, memory.Memory_Status.Ok);
	testing.expect_value(t, capacity, 4);
	testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(&pool, 128, 4), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), u64(128));
	caller_storage: [4]u32;
	caller_buffer := memory.Buffer(u32){memory=&caller_storage[0], length=i32(len(caller_storage)), id=-1};
	caller_capacity, caller_capacity_status := memory.buffer_capacity(caller_buffer);
	testing.expect_value(t, caller_capacity_status, memory.Memory_Status.Ok);
	testing.expect_value(t, caller_capacity, len(caller_storage));

	for _ in 0 ..< 2
	{
		buffer, take_status := memory.buffer_pool_take(&pool, u32, 3);
		if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, buffer.length, 3);
		buffer_capacity, buffer_capacity_status := memory.buffer_capacity(buffer);
		testing.expect_value(t, buffer_capacity_status, memory.Memory_Status.Ok);
		testing.expect_value(t, buffer_capacity, 4);
		testing.expect_value(t, uintptr(buffer.memory) & 15, uintptr(0));
		testing.expect_value(t, memory.buffer_pool_return(&pool, &buffer), memory.Memory_Status.Ok);
	}

	testing.expect_value(t, memory.buffer_pool_clear(&pool), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), u64(0));
	testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(&pool, 128, 4), memory.Memory_Status.Ok);
	reused, reused_status := memory.buffer_pool_take(&pool, u32, 3);
	testing.expect_value(t, reused_status, memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_return(&pool, &reused), memory.Memory_Status.Ok);
}

when ODIN_DEBUG
{
	@(test)
	buffer_pool_debug_rejects_invalid_returns_without_corrupting_ownership :: proc(t: ^testing.T)
	{
		pool_a: memory.Buffer_Pool;
		pool_b: memory.Buffer_Pool;
		testing.expect_value(t, memory.buffer_pool_initialize(&pool_a, 128), memory.Memory_Status.Ok);
		defer memory.buffer_pool_dispose(&pool_a);
		testing.expect_value(t, memory.buffer_pool_initialize(&pool_b, 128), memory.Memory_Status.Ok);
		defer memory.buffer_pool_dispose(&pool_b);

		duplicate, duplicate_status := memory.buffer_pool_take(&pool_a, u32, 4);
		if !testing.expect_value(t, duplicate_status, memory.Memory_Status.Ok)
		{
			return;
		}
		stale_duplicate := duplicate;
		stale_duplicate_memory := stale_duplicate.memory;
		testing.expect_value(t, memory.buffer_pool_return(&pool_a, &duplicate), memory.Memory_Status.Ok);
		testing.expect_value(
			t, memory.buffer_pool_return(&pool_a, &stale_duplicate),
			memory.Memory_Status.Invalid_Buffer,
		);
		testing.expect_value(t, stale_duplicate.memory, stale_duplicate_memory);

		pool_a_buffer, pool_a_status := memory.buffer_pool_take(&pool_a, u32, 4);
		pool_b_buffer, pool_b_status := memory.buffer_pool_take(&pool_b, u32, 4);
		if !testing.expect_value(t, pool_a_status, memory.Memory_Status.Ok) ||
			!testing.expect_value(t, pool_b_status, memory.Memory_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, pool_a_buffer.id, pool_b_buffer.id);
		wrong_pool := pool_a_buffer;
		testing.expect_value(
			t, memory.buffer_pool_return(&pool_b, &wrong_pool),
			memory.Memory_Status.Invalid_Buffer,
		);
		testing.expect_value(t, wrong_pool.memory, pool_a_buffer.memory);

		wrong_address := pool_a_buffer;
		wrong_address.memory = &wrong_address.memory[1];
		testing.expect_value(
			t, memory.buffer_pool_return(&pool_a, &wrong_address),
			memory.Memory_Status.Invalid_Buffer,
		);
		testing.expect_value(t, wrong_address.memory, &pool_a_buffer.memory[1]);

		over_extent := pool_a_buffer;
		over_extent.length += 1;
		testing.expect_value(
			t, memory.buffer_pool_return(&pool_a, &over_extent),
			memory.Memory_Status.Invalid_Buffer,
		);
		testing.expect_value(t, over_extent.length, pool_a_buffer.length + 1);

		testing.expect_value(
			t, memory.buffer_pool_return(&pool_a, &pool_a_buffer),
			memory.Memory_Status.Ok,
		);
		testing.expect_value(
			t, memory.buffer_pool_return(&pool_b, &pool_b_buffer),
			memory.Memory_Status.Ok,
		);
	}
}

@(test)
buffer_growth_is_automatic_and_resize_preserves_requested_elements :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	defer memory.buffer_pool_dispose(&pool);
	buffer, take_status := memory.buffer_pool_take(&pool, u32, 3);
	if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
	{
		return;
	}
	buffer.memory[0] = 11;
	buffer.memory[1] = 22;
	buffer.memory[2] = 33;
	testing.expect_value(t, memory.buffer_pool_resize(&pool, &buffer, 8, 3), memory.Memory_Status.Ok);
	testing.expect_value(t, buffer.length, 8);
	capacity, capacity_status := memory.buffer_capacity(buffer);
	testing.expect_value(t, capacity_status, memory.Memory_Status.Ok);
	testing.expect_value(t, capacity, 8);
	testing.expect_value(t, buffer.memory[0], u32(11));
	testing.expect_value(t, buffer.memory[1], u32(22));
	testing.expect_value(t, buffer.memory[2], u32(33));
	testing.expect_value(t, memory.buffer_pool_return(&pool, &buffer), memory.Memory_Status.Ok);
}

@(test)
buffer_views_do_not_own_storage :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	defer memory.buffer_pool_dispose(&pool);
	testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(&pool, 128, 5), memory.Memory_Status.Ok);
	buffer, take_status := memory.buffer_pool_take(&pool, u32, 8);
	if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
	{
		return;
	}
	for index in 0 ..< buffer.length
	{
		buffer.memory[index] = u32(index + 10);
	}
	view, slice_status := memory.buffer_slice(buffer, 2, 3);
	testing.expect_value(t, slice_status, memory.Memory_Status.Ok);
	testing.expect_value(t, view.memory[0], u32(12));
	testing.expect_value(t, view.memory[2], u32(14));
	testing.expect_value(t, memory.buffer_pool_return(&pool, &buffer), memory.Memory_Status.Ok);
}

@(test)
id_pool_capacity_maintenance_and_randomized_valid_churn :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	defer memory.buffer_pool_dispose(&pool);
	for power in 4 ..= 7
	{
		testing.expect_value(
			t,
			memory.buffer_pool_ensure_capacity_for_power(&pool, 128, power),
			memory.Memory_Status.Ok
		);
	}
	id_pool: memory.Id_Pool;
	testing.expect_value(t, memory.id_pool_initialize(&id_pool, 4, &pool), memory.Memory_Status.Ok);
	defer memory.id_pool_dispose(&id_pool, &pool);

	claimed: [5]i32;
	for index in 0 ..< len(claimed)
	{
		id, status := memory.id_pool_take(&id_pool);
		testing.expect_value(t, status, memory.Memory_Status.Ok);
		testing.expect_value(t, id, i32(index));
		claimed[index] = id;
	}
	for index in 0 ..< 4
	{
		testing.expect_value(t, memory.id_pool_return(&id_pool, claimed[index], &pool), memory.Memory_Status.Ok);
	}
	testing.expect_value(t, memory.id_pool_return(&id_pool, claimed[4], &pool), memory.Memory_Status.Ok);
	for expected in 0 ..< len(claimed)
	{
		id, status := memory.id_pool_take(&id_pool);
		testing.expect_value(t, status, memory.Memory_Status.Ok);
		testing.expect_value(t, id, i32(len(claimed) - 1 - expected));
	}

	memory.id_pool_clear(&id_pool);
	testing.expect_value(t, memory.id_pool_resize(&id_pool, 32, &pool), memory.Memory_Status.Ok);
	active: [32]i32;
	model_available: [32]i32;
	active_count := 0;
	model_available_count := 0;
	next_id := i32(0);
	random_state := u32(0x7b51_29d3);
	for _ in 0 ..< 128
	{
		random_value := next_random_u32(&random_state);
		if active_count == 0 || (active_count < len(active) && (random_value >> 31) == 0)
		{
			actual, status := memory.id_pool_take(&id_pool);
			testing.expect_value(t, status, memory.Memory_Status.Ok);
			expected := next_id;
			if model_available_count > 0
			{
				model_available_count -= 1;
				expected = model_available[model_available_count];
			}
			else
			{
				next_id += 1;
			}
			testing.expect_value(t, actual, expected);
			active[active_count] = actual;
			active_count += 1;
		}
		else
		{
			active_index := int(random_value % u32(active_count));
			returned := active[active_index];
			testing.expect_value(t, memory.id_pool_return(&id_pool, returned, &pool), memory.Memory_Status.Ok);
			model_available[model_available_count] = returned;
			model_available_count += 1;
			active_count -= 1;
			active[active_index] = active[active_count];
		}
	}
	for active_index in 0 ..< active_count
	{
		testing.expect_value(
			t,
			memory.id_pool_return(&id_pool, active[active_index], &pool),
			memory.Memory_Status.Ok
		);
	}
	memory.id_pool_clear(&id_pool);
	testing.expect_value(t, memory.id_pool_compact(&id_pool, 4, &pool), memory.Memory_Status.Ok);
	available_capacity, available_capacity_status := memory.buffer_capacity(id_pool.available_ids);
	testing.expect_value(t, available_capacity_status, memory.Memory_Status.Ok);
	testing.expect_value(t, available_capacity, 4);
	first_after_clear, first_after_clear_status := memory.id_pool_take(&id_pool);
	testing.expect_value(t, first_after_clear_status, memory.Memory_Status.Ok);
	testing.expect_value(t, first_after_clear, i32(0));
}

@(test)
worker_pools_keep_ownership_separate :: proc(t: ^testing.T)
{
	workers: memory.Worker_Buffer_Pools;
	testing.expect_value(t, memory.worker_buffer_pools_initialize(&workers, 2, 128), memory.Memory_Status.Ok);
	defer memory.worker_buffer_pools_dispose(&workers);
	worker0, status0 := memory.worker_buffer_pool_get(&workers, 0);
	worker1, status1 := memory.worker_buffer_pool_get(&workers, 1);
	testing.expect_value(t, status0, memory.Memory_Status.Ok);
	testing.expect_value(t, status1, memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(worker0, 128, 4), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(worker1, 128, 4), memory.Memory_Status.Ok);
	buffer0, take_status0 := memory.buffer_pool_take(worker0, u32, 4);
	buffer1, take_status1 := memory.buffer_pool_take(worker1, u32, 4);
	testing.expect_value(t, take_status0, memory.Memory_Status.Ok);
	testing.expect_value(t, take_status1, memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_return(worker0, &buffer0), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_return(worker1, &buffer1), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.worker_buffer_pools_total_allocated_byte_count(&workers), u64(256));
}
