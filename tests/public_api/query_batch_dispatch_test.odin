package public_api_tests

import math "entasis:math"
import threading "entasis:threading"

import "base:runtime"
import "core:sync"
import "core:testing"
import "core:thread"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Query_Batch_Dispatch_Callback :: struct
{
	caller_thread, calls, wrong_thread: int,
}

query_batch_dispatch_reject :: proc "contextless" (
	raw: rawptr, _collidable: physics.Collidable_Reference,
) -> bool
{
	state: ^Query_Batch_Dispatch_Callback = cast(^Query_Batch_Dispatch_Callback)raw;
	state.calls += 1;
	if sync.current_thread_id() != state.caller_thread
	{
		state.wrong_thread += 1;
	}
	return false;
}

Query_Batch_Dispatch_Busy :: struct
{
	world: ^physics.World,
	queries: []physics.Query,
	results: []physics.Query_Result,
	status: physics.Status,
}

query_batch_dispatch_while_busy :: proc "contextless" (
	_index: int, boundary: ^threading.Thread_Dispatcher_Boundary,
)
{
	state: ^Query_Batch_Dispatch_Busy = cast(^Query_Batch_Dispatch_Busy)boundary.unmanaged_context;
	state.status = physics.query_batch(state.world, state.queries, state.results);
}

query_batch_dispatch_external_failure :: proc "contextless" (
	boundary: ^threading.Thread_Dispatcher_Boundary, _worker: threading.Dispatcher_Worker_Proc,
	_count: int, _payload: rawptr,
) -> threading.Threading_Status
{
	calls: ^int = cast(^int)boundary.dispatcher;
	calls^ += 1;
	return .Capacity_Missing;
}

query_batch_dispatch_inputs :: proc(queries: []physics.Query)
{
	filters: [6]physics.Query_Filter = {
		{},
		{include=physics.COLLIDABLE_STATIC},
		{include=physics.COLLIDABLE_BODIES},
		{include=physics.COLLIDABLE_ALL, exclude=physics.COLLIDABLE_DYNAMIC},
		{include=physics.COLLIDABLE_KINEMATIC},
		{exclude=physics.COLLIDABLE_BODIES},
	};
	for &query, index in queries
	{
		y: f32 = 100 if index % 11 == 3 else 0;
		query = physics.query_ray_closest(physics.ray({-10, y, 0}, {1, 0, 0}, 30), filters[(index / 37) % len(filters)]);
	}
}

query_batch_dispatch_expect_guard :: proc(t: ^testing.T, result, guard: physics.Query_Result)
{
	testing.expect_value(t, result.status, guard.status);
	testing.expect_value(t, result.count, guard.count);
	testing.expect_value(t, result.hit, guard.hit);
	testing.expect_value(t, result.ray_hit.t, guard.ray_hit.t);
	testing.expect_value(t, result.ray_hit.child_index, guard.ray_hit.child_index);
}

Query_Batch_Dispatch_Concurrent :: struct
{
	world: ^physics.World,
	queries: []physics.Query,
	reference: []physics.Query_Result,
	results: [785]physics.Query_Result,
	start: ^sync.Barrier,
	failures: int,
}

query_batch_dispatch_concurrent :: proc(host: ^thread.Thread)
{
	context = runtime.default_context();
	state: ^Query_Batch_Dispatch_Concurrent = cast(^Query_Batch_Dispatch_Concurrent)host.data;
	for _ in 0 ..< 2
	{
		for &result in state.results
		{
			result.status = .Disposed;
		}
		_ = sync.barrier_wait(state.start);
		if physics.query_batch(state.world, state.queries, state.results[:]) != .Not_Found
		{
			state.failures += 1;
		}
		for result, index in state.results
		{
			expected: physics.Query_Result = state.reference[index];
			if result.status != expected.status || result.hit != expected.hit || result.count != expected.count ||
			result.ray_hit.collidable != expected.ray_hit.collidable ||
			result.ray_hit.child_index != expected.ray_hit.child_index || result.ray_hit.ray_id != expected.ray_hit.ray_id ||
			abs(result.ray_hit.t - expected.ray_hit.t) > 2e-4 * max(f32(1), abs(expected.ray_hit.t)) ||
			math.vector3_distance(result.ray_hit.location, expected.ray_hit.location) > 2e-4 * max(f32(1), math.vector3_length(expected.ray_hit.location)) ||
			math.vector3_distance(result.ray_hit.normal, expected.ray_hit.normal) > 2e-4
			{
				state.failures += 1;
			}
		}
	}
}

@(test)
query_batch_owned_dispatch_preserves_results_and_serial_fallbacks :: proc(t: ^testing.T)
{
	queries: [785]physics.Query;
	results: [787]physics.Query_Result;
	guard: physics.Query_Result = {status=.Disposed, count=-91, ray_hit={t=-123, child_index=91}};
	for workers in ([2]int{1, 3})
	{
		scene: Query_Test_Scene;
		if !query_test_scene_init(t, &scene, workers)
		{
			return;
		}
		defer query_test_scene_destroy(&scene);
		query_batch_dispatch_inputs(queries[:]);
		for &result in results
		{
			result = guard;
		}
		testing.expect_value(t, physics.query_batch(&scene.world, queries[:], results[1:786]), physics.Status.Not_Found);
		for query, index in queries
		{
			query_expect_scalar(t, &scene.world, query, results[index + 1]);
		}
		query_batch_dispatch_expect_guard(t, results[0], guard);
		query_batch_dispatch_expect_guard(t, results[786], guard);
		if workers == 1
		{
			continue;
		}
		baseline: [785]physics.Query_Result;
		for &result, index in baseline
		{
			result = results[index + 1];
		}

		callback: Query_Batch_Dispatch_Callback = {caller_thread=sync.current_thread_id()};
		callback_input: physics.Query = queries[400];
		queries[400] = physics.query_ray_closest(physics.ray({-10, 0, 0}, {1, 0, 0}, 30),
			{allow=query_batch_dispatch_reject, user_context=&callback});
		results[401].status = .Disposed;
		results[785].status = .Disposed;
		testing.expect_value(t, physics.query_batch(&scene.world, queries[:], results[1:786]), physics.Status.Not_Found);
		testing.expect(t, callback.calls > 0);
		testing.expect_value(t, callback.wrong_thread, 0);
		testing.expect_value(t, results[401].status, physics.Status.Not_Found);
		testing.expect_value(t, results[401].count, i32(0));
		testing.expect_value(t, results[785].status, baseline[784].status);
		queries[400] = callback_input;

		all_input: physics.Query = queries[600];
		ray_hits, expected_hits: [3]physics.Ray_Hit;
		ray: physics.Ray = physics.ray({-10, 0, 0}, {1, 0, 0}, 30);
		count: int;
		all_status: physics.Status;
		count, all_status = physics.ray_cast_all(&scene.world, ray, expected_hits[:]);
		testing.expect_value(t, all_status, physics.Status.Ok);
		testing.expect_value(t, count, 3);
		queries[600] = physics.query_ray_all(ray, physics.query_output(0, 3));
		scratch: physics.Query_Scratch = physics.query_scratch(ray_hits[:], nil, nil);
		results[601].status = .Disposed;
		results[785].status = .Disposed;
		testing.expect_value(t, physics.query_batch(&scene.world, queries[:], results[1:786], &scratch), physics.Status.Not_Found);
		testing.expect_value(t, results[601].status, physics.Status.Ok);
		testing.expect_value(t, results[601].count, i32(3));
		testing.expect_value(t, ray_hits, expected_hits);
		testing.expect_value(t, results[785].status, baseline[784].status);
		queries[600] = all_input;

		first: physics.Query = queries[0];
		queries[0] = physics.query_ray_closest(physics.ray({}, {}, 30));
		queries[700] = physics.query_ray_closest(physics.ray({}, {}, 30));
		queries[784] = first;
		for attempt in 0 ..< 2
		{
			results[1].status = .Disposed;
			results[701].status = .Disposed;
			results[785].status = .Disposed;
			testing.expect_value(t, physics.query_batch(&scene.world, queries[:], results[1:786]),
				physics.Status.Invalid_Argument if attempt == 0 else physics.Status.Not_Found);
			testing.expect_value(t, results[1].status, physics.Status.Invalid_Argument if attempt == 0 else physics.Status.Ok);
			testing.expect_value(t, results[701].status, physics.Status.Invalid_Argument);
			testing.expect_value(t, results[785].status, physics.Status.Ok);
			testing.expect_value(t, results[785].ray_hit, baseline[0].ray_hit);
			query_batch_dispatch_expect_guard(t, results[0], guard);
			query_batch_dispatch_expect_guard(t, results[786], guard);
			queries[0] = first;
		}

		query_batch_dispatch_inputs(queries[:]);
		boundary: ^physics.Dispatcher;
		status: physics.Status;
		boundary, status = physics.world_borrow_dispatcher(&scene.world);
		testing.expect_value(t, status, physics.Status.Ok);
		for &result in results[1:786]
		{
			result.status = .Disposed;
		}
		busy: Query_Batch_Dispatch_Busy = {world=&scene.world, queries=queries[:], results=results[1:786]};
		testing.expect_value(t, boundary.dispatch(boundary, query_batch_dispatch_while_busy, 1, &busy), threading.Threading_Status.Ok);
		testing.expect_value(t, busy.status, physics.Status.Not_Found);
		for result, index in results[1:786]
		{
			testing.expect_value(t, result.status, baseline[index].status);
			testing.expect_value(t, result.count, baseline[index].count);
			testing.expect_value(t, result.hit, baseline[index].hit);
			testing.expect_value(t, result.ray_hit, baseline[index].ray_hit);
		}
		start: sync.Barrier;
		sync.barrier_init(&start, 2);
		calls: [2]Query_Batch_Dispatch_Concurrent;
		hosts: [2]^thread.Thread;
		for &host, index in hosts
		{
			calls[index].world = &scene.world;
			calls[index].queries = queries[:];
			calls[index].reference = baseline[:];
			calls[index].start = &start;
			host = thread.create(query_batch_dispatch_concurrent);
			if !testing.expect(t, host != nil)
			{
				for created in hosts
				{
					if created != nil
					{
						thread.destroy(created);
					}
				}
				return;
			}
			host.data = &calls[index];
		}
		for host in hosts
		{
			thread.start(host);
		}
		for host in hosts
		{
			thread.join(host);
			thread.destroy(host);
		}
		for &call in calls
		{
			testing.expect_value(t, call.failures, 0);
		}

		testing.expect_value(t, physics.static_remove(&scene.world, scene.static_body, .None), physics.Status.Ok);
		for _ in 0 ..< 301
		{
			add_status: physics.Status;
			_, add_status = physics.static_add(&scene.world, physics.static_body(scene.box_shape, physics.pose({2, 0, 0})), .None);
			testing.expect_value(t, add_status, physics.Status.Ok);
		}
		// fixture-only access creates a valid depth beyond the inline traversal stack
		simulation_value: ^simulation.Simulation = cast(^simulation.Simulation)rawptr(scene.world);
		query_make_deep_tree(&simulation_value.broad_phase.static_tree);
		for &query, index in queries
		{
			y: f32 = 100 if index % 11 == 3 else 0;
			query = physics.query_ray_closest(physics.ray({0, y, 0}, {1, 0, 0}, 10), {include=physics.COLLIDABLE_STATIC});
		}
		deep_hits: [2]physics.Ray_Hit;
		deep_statuses: [2]physics.Status;
		for query_index, index in ([2]int{0, 3})
		{
			deep_hits[index], deep_statuses[index] = physics.ray_cast_closest(
				&scene.world, queries[query_index].ray_data.ray, queries[query_index].ray_data.filter,
			);
		}
		for _ in 0 ..< 2
		{
			for &result in results[1:786]
			{
				result.status = .Disposed;
			}
			testing.expect_value(t, physics.query_batch(&scene.world, queries[:], results[1:786]), physics.Status.Not_Found);
			for result, index in results[1:786]
			{
				reference: int = 1 if index % 11 == 3 else 0;
				testing.expect_value(t, result.status, deep_statuses[reference]);
				testing.expect_value(t, result.hit, deep_statuses[reference] == .Ok);
				testing.expect_value(t, result.count, i32(deep_statuses[reference] == .Ok));
				if result.status == .Ok
				{
					testing.expect_value(t, result.ray_hit.collidable, deep_hits[reference].collidable);
					testing.expect_value(t, result.ray_hit.child_index, deep_hits[reference].child_index);
					testing.expect(t, abs(result.ray_hit.t - deep_hits[reference].t) <= 2e-4);
					testing.expect(t, math.vector3_distance(result.ray_hit.location, deep_hits[reference].location) <= 2e-4);
					testing.expect(t, math.vector3_distance(result.ray_hit.normal, deep_hits[reference].normal) <= 2e-4);
				}
			}
		}
		query_batch_dispatch_expect_guard(t, results[0], guard);
		query_batch_dispatch_expect_guard(t, results[786], guard);
	}

	external_calls: int;
	external: physics.Dispatcher = {
		dispatcher=&external_calls, dispatch=query_batch_dispatch_external_failure, worker_count=3,
	};
	world: physics.World;
	description: physics.World_Description = small_world_description();
	description.threading.external_dispatcher = &external;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	shape: physics.Shape_Handle;
	status: physics.Status;
	shape, status = physics.shape_add(&world, physics.box(2, 2, 2));
	testing.expect_value(t, status, physics.Status.Ok);
	_, status = physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	query_batch_dispatch_inputs(queries[:]);
	testing.expect_value(t, physics.query_batch(&world, queries[:], results[1:786]), physics.Status.Not_Found);
	testing.expect_value(t, external_calls, 0);
	for query, index in queries
	{
		query_expect_scalar(t, &world, query, results[index + 1]);
	}
	query_batch_dispatch_expect_guard(t, results[0], guard);
	query_batch_dispatch_expect_guard(t, results[786], guard);
}
