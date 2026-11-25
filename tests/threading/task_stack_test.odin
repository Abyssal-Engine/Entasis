package simulation_threading_tests

import memory "entasis:memory"
import threading "entasis:threading"
import "core:testing"

tasking_probe :: proc "contextless" (
	task_id: i64, task_context: rawptr, range_start, range_end: i64,
	worker_index: int, dispatcher: ^threading.Thread_Dispatcher_Boundary,
)
{
	_, _, _, _, _, _ = task_id, task_context, range_start, range_end, worker_index, dispatcher;
}

tasking_stop :: proc "contextless" (
	task_id: i64, task_context: rawptr, range_start, range_end: i64,
	worker_index: int, dispatcher: ^threading.Thread_Dispatcher_Boundary,
)
{
	_, _, _, _, _ = task_id, range_start, range_end, worker_index, dispatcher;
	threading.task_stack_request_stop((^threading.Task_Stack)(task_context));
}

@(test)
task_stack_initialization_allocates_only_worker_metadata :: proc(t: ^testing.T)
{
	worker_counts := [2]int{1, 5};
	for worker_count in worker_counts
	{
		pool: memory.Buffer_Pool;
		testing.expect_value(
			t, memory.buffer_pool_initialize(&pool, 256), memory.Memory_Status.Ok,
		);
		procedures := [2]threading.Task_Procedure{tasking_probe, tasking_stop};
		procedure_buffer := memory.Buffer(threading.Task_Procedure){
			memory=&procedures[0],
			length=2,
			id=-1,
		};
		stack: threading.Task_Stack;
		testing.expect_value(
			t, threading.task_stack_initialize(
			&stack, worker_count, procedure_buffer, &pool,
		),
			threading.Task_Scheduling_Status.Ok,
		);
		testing.expect_value(t, int(stack.workers.length), worker_count);
		testing.expect_value(t, stack.epoch, threading.Task_Epoch_State.Inactive);
		testing.expect_value(t, stack.head, uintptr(0));
		for worker_index in 0 ..< worker_count
		{
			testing.expect_value(
				t, stack.workers.memory[worker_index].job_head, uintptr(0),
			);
			testing.expect_value(
				t, stack.workers.memory[worker_index].continuation_head, uintptr(0),
			);
		}
		testing.expect_value(t, pool_outstanding_slot_count(&pool), 1);
		metadata_bytes := memory.buffer_pool_total_allocated_byte_count(&pool);
		metadata_byte_limit := max(
			256, worker_count * size_of(threading.Task_Worker) * 2,
		);
		testing.expect(t, metadata_bytes > 0);
		testing.expect(t, metadata_bytes <= u64(metadata_byte_limit));

		dispatcher: threading.Thread_Dispatcher;
		testing.expect_value(
			t, threading.thread_dispatcher_initialize(&dispatcher, worker_count),
			threading.Threading_Status.Ok,
		);
		boundary := threading.thread_dispatcher_boundary(&dispatcher);
		initial_outstanding := worker_pool_outstanding_slot_count(&dispatcher);
		testing.expect_value(
			t, memory.worker_buffer_pools_total_allocated_byte_count(
			&dispatcher.worker_pools,
		),
			u64(0),
		);
		general_allocations := dispatcher.general_allocator_call_count;
		warmed_block_count := 0;
		warmed_allocated_bytes := u64(0);
		for epoch_index in 0 ..< 2
		{
			testing.expect_value(
				t, threading.task_stack_begin_epoch(&stack, boundary),
				threading.Task_Scheduling_Status.Ok,
			);
			completion := threading.Task_Record{
				task_context=&stack,
				procedure_index=1,
				procedure_state=.Present,
			};
			task_count := worker_count * 2 + 1;
			reservation, reserve_status := threading.task_stack_reserve_batch(
				&stack, boundary, 0, task_count, u64(epoch_index),
				.Present, completion,
			);
			testing.expect_value(
				t, reserve_status, threading.Task_Scheduling_Status.Ok,
			);
			for task_index in 0 ..< task_count
			{
				reservation.tasks[task_index] = {
					task_id=i64(task_index),
					procedure_state=.Present,
				};
			}
			testing.expect_value(
				t, threading.task_stack_commit_batch(
				&stack, boundary, &reservation,
			),
				threading.Task_Scheduling_Status.Ok,
			);
			continuation := reservation.continuation_handle;
			testing.expect_value(
				t, boundary.dispatch(
				boundary, threading.task_stack_dispatch_worker,
				worker_count, &stack,
			),
				threading.Threading_Status.Ok,
			);
			testing.expect_value(
				t, threading.task_stack_continuation_state(&stack, continuation),
				threading.Continuation_State.Completed,
			);
			testing.expect_value(
				t, threading.task_stack_end_epoch(&stack, boundary),
				threading.Task_Scheduling_Status.Ok,
			);
			testing.expect_value(
				t, worker_pool_outstanding_slot_count(&dispatcher),
				initial_outstanding,
			);
			if epoch_index == 0
			{
				warmed_block_count = worker_pool_block_count(&dispatcher);
				warmed_allocated_bytes =
					memory.worker_buffer_pools_total_allocated_byte_count(
					&dispatcher.worker_pools,
				);
			}
			else
			{
				testing.expect_value(
					t, worker_pool_block_count(&dispatcher),
					warmed_block_count,
				);
				testing.expect_value(
					t, memory.worker_buffer_pools_total_allocated_byte_count(
					&dispatcher.worker_pools,
				),
					warmed_allocated_bytes,
				);
			}
			testing.expect_value(
				t, dispatcher.general_allocator_call_count,
				general_allocations,
			);
		}
		testing.expect_value(
			t, threading.thread_dispatcher_shutdown(&dispatcher),
			threading.Threading_Status.Ok,
		);
		testing.expect_value(
			t, threading.task_stack_dispose(&stack, &pool),
			threading.Task_Scheduling_Status.Ok,
		);
		testing.expect_value(t, pool_outstanding_slot_count(&pool), 0);
		testing.expect_value(
			t, memory.buffer_pool_dispose(&pool), memory.Memory_Status.Ok,
		);
	}
}
