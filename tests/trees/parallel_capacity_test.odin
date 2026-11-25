package trees_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"

import "core:testing"
import simulation "entasis:internal/simulation"

// compare complete pair multiplicities, not order: workers may claim jobs in any order.
// reusing the same bounded workspace must not lose pending subtrees or stale its cursor
@(test)
parallel_dense_queries_preserve_all_pairs_with_bounded_jobs :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	tree_a, tree_b: simulation.Tree;
	testing.expect_value(t, simulation.tree_initialize(&tree_a, MAX_LEAVES, &pool), simulation.Physics_Status.Ok);
	defer simulation.tree_dispose(&tree_a);
	testing.expect_value(t, simulation.tree_initialize(&tree_b, MAX_LEAVES, &pool), simulation.Physics_Status.Ok);
	defer simulation.tree_dispose(&tree_b);
	bounds_a, bounds_b: [MAX_LEAVES]math.Bounding_Box;
	self_storage, inter_storage, serial_storage: [MAX_PAIRS]simulation.Tree_Leaf_Pair;
	serial: memory.Buffer(simulation.Tree_Leaf_Pair) = {memory=&serial_storage[0], length=MAX_PAIRS, id=-1};
	counts: [9][2]int = {{64, 64}, {0, 0}, {1, 0}, {0, 64}, {1, 1}, {64, 0}, {65, 33}, {96, 96}, {0, 0}};
	worker_counts: [6]int = {1, 2, 3, 4, 5, 8};
	for workers in worker_counts
	{
		dispatcher: threading.Thread_Dispatcher;
		testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, workers), threading.Threading_Status.Ok);
		boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
		workspace: simulation.Tree_Parallel_Query_Workspace;
		testing.expect_value(t, simulation.tree_parallel_query_workspace_initialize(&workspace, workers, MAX_LEAVES, 1, &pool), simulation.Physics_Status.Ok);
		admitted_jobs: int = workspace.maximum_jobs;
		pool_bytes: u64 = memory.buffer_pool_total_allocated_byte_count(&pool);
		allocator_calls: u64 = dispatcher.general_allocator_call_count;
		for layout in 0 ..< 3
		{
			for i in 0 ..< MAX_LEAVES
			{
				x: f32 = 0;
				if layout != 0
				{
					x = f32(i % 7) * 1.75;
				}
				bounds_a[i] = {min={x - 1, -1, -1}, max={x + 1, 1, 1}};
				bounds_b[i] = bounds_a[i];
				if layout == 2
				{
					bounds_b[i].min.y += 5;
					bounds_b[i].max.y += 5;
				}
			}
			for sizes in counts
			{
				testing.expect_value(t, simulation.tree_build(&tree_a, &bounds_a[0], sizes[0]), simulation.Physics_Status.Ok);
				testing.expect_value(t, simulation.tree_build(&tree_b, &bounds_b[0], sizes[1]), simulation.Physics_Status.Ok);
				expected_self, expected_inter: [MAX_PAIRS]u8;
				self_count: int;
				self_status: simulation.Physics_Status;
				self_count, self_status = simulation.tree_self_query(&tree_a, serial);
				testing.expect_value(t, self_status, simulation.Physics_Status.Ok);
				for i in 0 ..< self_count
				{
					pair: simulation.Tree_Leaf_Pair = serial.memory[i];
					expected_self[int(pair.a) * MAX_LEAVES + int(pair.b)] += 1;
				}
				inter_count: int;
				inter_status: simulation.Physics_Status;
				inter_count, inter_status = simulation.tree_intertree_query(&tree_a, &tree_b, serial);
				testing.expect_value(t, inter_status, simulation.Physics_Status.Ok);
				for i in 0 ..< inter_count
				{
					pair: simulation.Tree_Leaf_Pair = serial.memory[i];
					expected_inter[int(pair.a) * MAX_LEAVES + int(pair.b)] += 1;
				}
				budgets: [7]int = {admitted_jobs, 5, 6, 7, 16, 31, admitted_jobs - 1};
				for budget in budgets
				{
					workspace.maximum_jobs = budget;
					self_context: simulation.Tree_Parallel_Buffer_Visitor_Context = {output={memory=&self_storage[0], length=MAX_PAIRS, id=-1}};
					inter_context: simulation.Tree_Parallel_Buffer_Visitor_Context = {output={memory=&inter_storage[0], length=MAX_PAIRS, id=-1}};
					status: simulation.Physics_Status = simulation.tree_self_intertree_visit_parallel(
						&tree_a, &tree_b, boundary, &workspace, simulation.tree_parallel_buffer_visitor,
						&self_context, &inter_context,
					);
					testing.expect_value(t, status, simulation.Physics_Status.Ok);
					if status != .Ok
					{
						simulation.tree_parallel_query_workspace_dispose(&workspace);
						threading.thread_dispatcher_shutdown(&dispatcher);
						return;
					}
					testing.expect_value(t, int(self_context.cursor), self_count);
					testing.expect_value(t, int(inter_context.cursor), inter_count);
					actual_self, actual_inter: [MAX_PAIRS]u8;
					for i in 0 ..< int(self_context.cursor)
					{
						pair: simulation.Tree_Leaf_Pair = self_storage[i];
						testing.expect(t, 0 <= pair.a && pair.a < pair.b && int(pair.b) < sizes[0]);
						if pair.a < 0 || pair.b <= pair.a || int(pair.b) >= sizes[0]
						{
							continue;
						}
						actual_self[int(pair.a) * MAX_LEAVES + int(pair.b)] += 1;
					}
					for i in 0 ..< int(inter_context.cursor)
					{
						pair: simulation.Tree_Leaf_Pair = inter_storage[i];
						testing.expect(t, 0 <= pair.a && int(pair.a) < sizes[0] && 0 <= pair.b && int(pair.b) < sizes[1]);
						if pair.a < 0 || int(pair.a) >= sizes[0] || pair.b < 0 || int(pair.b) >= sizes[1]
						{
							continue;
						}
						actual_inter[int(pair.a) * MAX_LEAVES + int(pair.b)] += 1;
					}
					testing.expect_value(t, actual_self, expected_self);
					testing.expect_value(t, actual_inter, expected_inter);
					// separate entrypoints use the same bounded collector but different root reservations
					self_result: int;
					self_result_status: simulation.Physics_Status;
					self_result, self_result_status = simulation.tree_self_query_parallel(&tree_a, boundary, &workspace, self_context.output);
					inter_result: int;
					inter_result_status: simulation.Physics_Status;
					inter_result, inter_result_status = simulation.tree_intertree_query_parallel(&tree_a, &tree_b, boundary, &workspace, inter_context.output);
					testing.expect_value(t, self_result_status, simulation.Physics_Status.Ok);
					testing.expect_value(t, inter_result_status, simulation.Physics_Status.Ok);
					testing.expect_value(t, self_result, self_count);
					testing.expect_value(t, inter_result, inter_count);
				}
			}
		}
		testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), pool_bytes);
		testing.expect_value(t, dispatcher.general_allocator_call_count, allocator_calls);
		workspace.maximum_jobs = admitted_jobs;
		testing.expect_value(t, simulation.tree_parallel_query_workspace_dispose(&workspace), simulation.Physics_Status.Ok);
		testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
	}
}

@(test)
parallel_query_capacity_failure_keeps_pending_subtrees_and_allows_retry :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	tree_a, tree_b: simulation.Tree;
	testing.expect_value(t, simulation.tree_initialize(&tree_a, 64, &pool), simulation.Physics_Status.Ok);
	defer simulation.tree_dispose(&tree_a);
	testing.expect_value(t, simulation.tree_initialize(&tree_b, 64, &pool), simulation.Physics_Status.Ok);
	defer simulation.tree_dispose(&tree_b);
	bounds: [64]math.Bounding_Box;
	for &box in bounds
	{
		box = {min={-1, -1, -1}, max={1, 1, 1}};
	}
	testing.expect_value(t, simulation.tree_build(&tree_a, &bounds[0], 64), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.tree_build(&tree_b, &bounds[0], 64), simulation.Physics_Status.Ok);
	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, 4), threading.Threading_Status.Ok);
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
	workspace: simulation.Tree_Parallel_Query_Workspace;
	testing.expect_value(t, simulation.tree_parallel_query_workspace_initialize(&workspace, 4, 64, 1, &pool), simulation.Physics_Status.Ok);
	defer simulation.tree_parallel_query_workspace_dispose(&workspace);
	// a disjoint subtree needs no scheduler slot, even when the quota is exhausted
	disjoint_child: simulation.Tree_Node_Child = tree_b.nodes.memory[0].a;
	disjoint_child.min = simulation.tree_position_from_local({10, 10, 10});
	disjoint_child.max = simulation.tree_position_from_local({11, 11, 11});
	job_count: int = 0;
	testing.expect_value(t, simulation.tree_parallel_collect_pair_jobs(
		&tree_a, tree_a.nodes.memory[0].a, &tree_b, disjoint_child,
		.Intertree, 2, &workspace, &job_count, 0,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, job_count, 0);
	self_storage, inter_storage: [4096]simulation.Tree_Leaf_Pair;
	for budget in 0 ..< 5
	{
		workspace.maximum_jobs = budget;
		self_context: simulation.Tree_Parallel_Buffer_Visitor_Context = {output={memory=&self_storage[0], length=4096, id=-1}};
		inter_context: simulation.Tree_Parallel_Buffer_Visitor_Context = {output={memory=&inter_storage[0], length=4096, id=-1}};
		testing.expect_value(t, simulation.tree_self_intertree_visit_parallel(
			&tree_a, &tree_b, boundary, &workspace, simulation.tree_parallel_buffer_visitor, &self_context, &inter_context,
		), simulation.Physics_Status.Capacity_Missing);
		testing.expect_value(t, self_context.cursor, u32(0));
		testing.expect_value(t, inter_context.cursor, u32(0));
	}
	// five jobs suffice for all 6,112 pairs. pair-buffer capacity remains an independent
	// caller contract. a failed visitor must not cause later calls to skip old work
	workspace.maximum_jobs = 5;
	pool_bytes: u64 = memory.buffer_pool_total_allocated_byte_count(&pool);
	allocator_calls: u64 = dispatcher.general_allocator_call_count;
	for _ in 0 ..< 32
	{
		for limit in 0 ..< 2
		{
			self_context: simulation.Tree_Parallel_Buffer_Visitor_Context = {output={memory=&self_storage[0], length=i32(limit), id=-1}};
			inter_context: simulation.Tree_Parallel_Buffer_Visitor_Context = {output={memory=&inter_storage[0], length=i32(limit), id=-1}};
			testing.expect_value(t, simulation.tree_self_intertree_visit_parallel(
				&tree_a, &tree_b, boundary, &workspace, simulation.tree_parallel_buffer_visitor, &self_context, &inter_context,
			), simulation.Physics_Status.Capacity_Missing);
			testing.expect(t, self_context.cursor <= u32(limit) && inter_context.cursor <= u32(limit));
		}
		self_context: simulation.Tree_Parallel_Buffer_Visitor_Context = {output={memory=&self_storage[0], length=4096, id=-1}};
		inter_context: simulation.Tree_Parallel_Buffer_Visitor_Context = {output={memory=&inter_storage[0], length=4096, id=-1}};
		for i in 5 ..< int(workspace.jobs.length)
		{
			workspace.jobs.memory[i].node_index = 123456;
		}
		testing.expect_value(t, simulation.tree_self_intertree_visit_parallel(
			&tree_a, &tree_b, boundary, &workspace, simulation.tree_parallel_buffer_visitor, &self_context, &inter_context,
		), simulation.Physics_Status.Ok);
		testing.expect_value(t, self_context.cursor, u32(2016));
		testing.expect_value(t, inter_context.cursor, u32(4096));
		for i in 5 ..< int(workspace.jobs.length)
		{
			testing.expect_value(t, workspace.jobs.memory[i].node_index, i32(123456));
		}
	}
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), pool_bytes);
	testing.expect_value(t, dispatcher.general_allocator_call_count, allocator_calls);
}

// the public benchmark/dispatcher contract admits 1..64 workers. this is a
// correctness sweep with oversubscription, not evidence of 64-core scalability
@(test)
parallel_dense_collection_covers_every_admitted_worker_count :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	tree_a, tree_b: simulation.Tree;
	testing.expect_value(t, simulation.tree_initialize(&tree_a, 64, &pool), simulation.Physics_Status.Ok);
	defer simulation.tree_dispose(&tree_a);
	testing.expect_value(t, simulation.tree_initialize(&tree_b, 64, &pool), simulation.Physics_Status.Ok);
	defer simulation.tree_dispose(&tree_b);
	bounds: [64]math.Bounding_Box;
	for &box in bounds
	{
		box = {min={-1, -1, -1}, max={1, 1, 1}};
	}
	testing.expect_value(t, simulation.tree_build(&tree_a, &bounds[0], 64), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.tree_build(&tree_b, &bounds[0], 64), simulation.Physics_Status.Ok);
	self_storage, inter_storage: [4096]simulation.Tree_Leaf_Pair;
	for workers in 1 ..= 64
	{
		dispatcher: threading.Thread_Dispatcher;
		testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, workers), threading.Threading_Status.Ok);
		workspace: simulation.Tree_Parallel_Query_Workspace;
		testing.expect_value(t, simulation.tree_parallel_query_workspace_initialize(&workspace, workers, 64, 1, &pool), simulation.Physics_Status.Ok);
		boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
		self_context: simulation.Tree_Parallel_Buffer_Visitor_Context = {output={memory=&self_storage[0], length=4096, id=-1}};
		inter_context: simulation.Tree_Parallel_Buffer_Visitor_Context = {output={memory=&inter_storage[0], length=4096, id=-1}};
		status: simulation.Physics_Status = simulation.tree_self_intertree_visit_parallel(
			&tree_a, &tree_b, boundary, &workspace, simulation.tree_parallel_buffer_visitor, &self_context, &inter_context,
		);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, self_context.cursor, u32(2016));
		testing.expect_value(t, inter_context.cursor, u32(4096));
		seen_self, seen_inter: [4096]u16;
		if status == .Ok
		{
			for i in 0 ..< int(self_context.cursor)
			{
				pair: simulation.Tree_Leaf_Pair = self_storage[i];
				testing.expect(t, 0 <= pair.a && pair.a < pair.b && pair.b < 64);
				if pair.a >= 0 && pair.a < pair.b && pair.b < 64
				{
					seen_self[int(pair.a) * 64 + int(pair.b)] += 1;
				}
			}
			for i in 0 ..< int(inter_context.cursor)
			{
				pair: simulation.Tree_Leaf_Pair = inter_storage[i];
				testing.expect(t, 0 <= pair.a && pair.a < 64 && 0 <= pair.b && pair.b < 64);
				if pair.a >= 0 && pair.a < 64 && pair.b >= 0 && pair.b < 64
				{
					seen_inter[int(pair.a) * 64 + int(pair.b)] += 1;
				}
			}
			for a in 0 ..< 64
			{
				for b in 0 ..< 64
				{
					expected: u16 = 0;
					if a < b
					{
						expected = 1;
					}
					testing.expect_value(t, seen_self[a * 64 + b], expected);
					testing.expect_value(t, seen_inter[a * 64 + b], u16(1));
				}
			}
		}
		testing.expect_value(t, simulation.tree_parallel_query_workspace_dispose(&workspace), simulation.Physics_Status.Ok);
		testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
	}
}
