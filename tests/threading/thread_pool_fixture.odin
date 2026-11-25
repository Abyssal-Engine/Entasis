package simulation_threading_tests

import memory "entasis:memory"
import threading "entasis:threading"
import "core:testing"

prepare_pool :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool)
{
	testing.expect_value(t, memory.buffer_pool_initialize(pool, 256), memory.Memory_Status.Ok);
	for power in 0 ..= 22
	{
		testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(pool, 524288, power), memory.Memory_Status.Ok);
	}
}

pool_block_count :: proc "contextless" (pool: ^memory.Buffer_Pool) -> int
{
	count := 0;
	for power in 0 ..< memory.BUFFER_POOL_POWER_COUNT
	{
		count += pool.pools[power].block_count;
	}
	return count;
}

worker_pool_block_count :: proc "contextless" (dispatcher: ^threading.Thread_Dispatcher) -> int
{
	count := 0;
	for worker_index in 0 ..< dispatcher.worker_pools.worker_count
	{
		count += pool_block_count(&dispatcher.worker_pools.pools[worker_index]);
	}
	return count;
}

pool_outstanding_slot_count :: proc "contextless" (pool: ^memory.Buffer_Pool) -> int
{
	count := 0;
	for power in 0 ..< memory.BUFFER_POOL_POWER_COUNT
	{
		power_pool := &pool.pools[power];
		count += power_pool.next_slot - power_pool.free_count;
	}
	return count;
}

worker_pool_outstanding_slot_count :: proc "contextless" (
	dispatcher: ^threading.Thread_Dispatcher,
) -> int
{
	count := 0;
	for worker_index in 0 ..< dispatcher.worker_pools.worker_count
	{
		count += pool_outstanding_slot_count(
			&dispatcher.worker_pools.pools[worker_index],
		);
	}
	return count;
}
