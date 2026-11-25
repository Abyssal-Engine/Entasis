package tests

import collections "entasis:collections"
import memory "entasis:memory"
import "core:testing"

@(test)
buffer_pool_grows_without_manual_preallocation :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	status := memory.buffer_pool_initialize(&pool, 1024, 2);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	buffers: [80]memory.Buffer(u8);
	for index in 0 ..< len(buffers)
	{
		buffer, take_status := memory.buffer_pool_take(&pool, u8, 64);
		if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
		{
			return;
		}
		buffers[index] = buffer;
		buffers[index].memory[0] = u8(index);
	}

	power := int(buffers[0].id) >> memory.BUFFER_POOL_ID_POWER_SHIFT;
	power_pool := &pool.pools[power];
	testing.expect_value(t, power_pool.block_count, 5);
	testing.expect(t, power_pool.block_capacity >= power_pool.block_count);
	for index in 0 ..< len(buffers)
	{
		testing.expect_value(t, buffers[index].memory[0], u8(index));
		testing.expect_value(t, memory.buffer_pool_return(&pool, &buffers[index]), memory.Memory_Status.Ok);
	}
	testing.expect_value(t, power_pool.free_count, len(buffers));
	testing.expect(t, power_pool.slot_capacity >= len(buffers));

	for index in 0 ..< len(buffers)
	{
		buffer, take_status := memory.buffer_pool_take(&pool, u8, 64);
		if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
		{
			return;
		}
		buffers[index] = buffer;
		buffers[index].memory[0] = u8(index + len(buffers));
	}
	testing.expect_value(t, power_pool.block_count, 5);
	for index in 0 ..< len(buffers)
	{
		testing.expect_value(t, buffers[index].memory[0], u8(index + len(buffers)));
	}
	for &buffer in buffers
	{
		testing.expect_value(t, memory.buffer_pool_return(&pool, &buffer), memory.Memory_Status.Ok);
	}
}

@(test)
buffer_pool_clear_retains_metadata_and_remains_usable :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	status := memory.buffer_pool_initialize(&pool, 1024, 2);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	buffers: [40]memory.Buffer(u8);
	for index in 0 ..< len(buffers)
	{
		buffer, take_status := memory.buffer_pool_take(&pool, u8, 64);
		if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
		{
			return;
		}
		buffers[index] = buffer;
	}
	power := int(buffers[0].id) >> memory.BUFFER_POOL_ID_POWER_SHIFT;
	block_capacity := pool.pools[power].block_capacity;
	slot_capacity := pool.pools[power].slot_capacity;
	testing.expect(t, pool.pools[power].block_count > 0);

	testing.expect_value(t, memory.buffer_pool_clear(&pool), memory.Memory_Status.Ok);
	testing.expect_value(t, pool.pools[power].block_count, 0);
	testing.expect_value(t, pool.pools[power].next_slot, 0);
	testing.expect_value(t, pool.pools[power].free_count, 0);
	testing.expect_value(t, pool.pools[power].block_capacity, block_capacity);
	testing.expect_value(t, pool.pools[power].slot_capacity, slot_capacity);

	buffer, take_status := memory.buffer_pool_take(&pool, u8, 64);
	if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
	{
		return;
	}
	buffer.memory[0] = 77;
	testing.expect_value(t, buffer.memory[0], u8(77));
	testing.expect_value(t, memory.buffer_pool_return(&pool, &buffer), memory.Memory_Status.Ok);
}

@(test)
buffer_pool_resize_preserves_data :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	status := memory.buffer_pool_initialize(&pool, 1024);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	buffer, take_status := memory.buffer_pool_take(&pool, i32, 3);
	if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
	{
		return;
	}
	defer if buffer.memory != nil
	{
		memory.buffer_pool_return(&pool, &buffer);
	}
	buffer.memory[0] = 11;
	buffer.memory[1] = 22;
	buffer.memory[2] = 33;

	testing.expect_value(
		t, memory.buffer_pool_resize_to_at_least(&pool, &buffer, 100, 3), memory.Memory_Status.Ok,
	);
	testing.expect(t, int(buffer.length) >= 100);
	testing.expect_value(t, buffer.memory[0], i32(11));
	testing.expect_value(t, buffer.memory[1], i32(22));
	testing.expect_value(t, buffer.memory[2], i32(33));
}

@(test)
buffer_pool_optional_prewarm_remains_supported :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	status := memory.buffer_pool_initialize(&pool, 1024);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	power, power_status := memory.buffer_pool_power_for_count(u8, 64);
	if !testing.expect_value(t, power_status, memory.Memory_Status.Ok)
	{
		return;
	}
	testing.expect_value(
		t, memory.buffer_pool_ensure_capacity_for_power(&pool, 100 * 64, power), memory.Memory_Status.Ok,
	);
	block_count := pool.pools[power].block_count;
	available, available_status := memory.buffer_pool_available_slot_count(&pool, power);
	testing.expect_value(t, available_status, memory.Memory_Status.Ok);
	testing.expect(t, available >= 100);

	buffers: [100]memory.Buffer(u8);
	for index in 0 ..< len(buffers)
	{
		buffer, take_status := memory.buffer_pool_take(&pool, u8, 64);
		if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
		{
			return;
		}
		buffers[index] = buffer;
	}
	testing.expect_value(t, pool.pools[power].block_count, block_count);
	for index in 0 ..< len(buffers)
	{
		testing.expect_value(t, memory.buffer_pool_return(&pool, &buffers[index]), memory.Memory_Status.Ok);
	}
}

@(test)
id_pool_return_grows_automatically :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	status := memory.buffer_pool_initialize(&pool, 1024);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	ids: memory.Id_Pool;
	if !testing.expect_value(t, memory.id_pool_initialize(&ids, 1, &pool), memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.id_pool_dispose(&ids, &pool);

	claimed: [64]i32;
	for index in 0 ..< len(claimed)
	{
		id, take_status := memory.id_pool_take(&ids);
		if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
		{
			return;
		}
		claimed[index] = id;
		testing.expect_value(t, id, i32(index));
	}
	for id in claimed
	{
		if !testing.expect_value(t, memory.id_pool_return(&ids, id, &pool), memory.Memory_Status.Ok)
		{
			return;
		}
	}
	testing.expect_value(t, ids.available_id_count, len(claimed));
	testing.expect(t, int(ids.available_ids.length) >= len(claimed));

	seen: [64]bool;
	for _ in 0 ..< len(claimed)
	{
		id, take_status := memory.id_pool_take(&ids);
		if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
		{
			return;
		}
		testing.expect(t, id >= 0 && id < i32(len(seen)));
		if id >= 0 && id < i32(len(seen))
		{
			testing.expect(t, !seen[id]);
			seen[id] = true;
		}
	}
	for present in seen
	{
		testing.expect(t, present);
	}
}

@(test)
quick_list_grows_through_buffer_pool :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	status := memory.buffer_pool_initialize(&pool, 1024);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);

	list: collections.Quick_List(i32);
	if !testing.expect_value(
		t, collections.quick_list_initialize(&list, 1, &pool), collections.Collection_Status.Ok,
	)
	{
		return;
	}
	defer collections.quick_list_dispose(&list, &pool);

	for index in 0 ..< 1000
	{
		if !testing.expect_value(
			t, collections.quick_list_add(&list, i32(index * 3), &pool), collections.Collection_Status.Ok,
		)
		{
			return;
		}
	}
	testing.expect_value(t, list.count, 1000);
	testing.expect(t, int(list.span.length) >= 1000);
	for index in 0 ..< list.count
	{
		testing.expect_value(t, list.span.memory[index], i32(index * 3));
	}
}

@(test)
worker_buffer_pools_clear_and_reuse :: proc(t: ^testing.T)
{
	workers: memory.Worker_Buffer_Pools;
	status := memory.worker_buffer_pools_initialize(&workers, 3, 1024);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.worker_buffer_pools_dispose(&workers);

	for worker_index in 0 ..< workers.worker_count
	{
		pool, get_status := memory.worker_buffer_pool_get(&workers, worker_index);
		if !testing.expect_value(t, get_status, memory.Memory_Status.Ok)
		{
			return;
		}
		for allocation_index in 0 ..< 32
		{
			buffer, take_status := memory.buffer_pool_take(pool, u8, 64);
			if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
			{
				return;
			}
			buffer.memory[0] = u8(worker_index + allocation_index);
		}
	}
	testing.expect(t, memory.worker_buffer_pools_total_allocated_byte_count(&workers) > 0);
	testing.expect_value(t, memory.worker_buffer_pools_clear(&workers), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.worker_buffer_pools_total_allocated_byte_count(&workers), u64(0));

	for worker_index in 0 ..< workers.worker_count
	{
		pool, get_status := memory.worker_buffer_pool_get(&workers, worker_index);
		if !testing.expect_value(t, get_status, memory.Memory_Status.Ok)
		{
			return;
		}
		buffer, take_status := memory.buffer_pool_take(pool, u8, 64);
		if !testing.expect_value(t, take_status, memory.Memory_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, memory.buffer_pool_return(pool, &buffer), memory.Memory_Status.Ok);
	}
}
