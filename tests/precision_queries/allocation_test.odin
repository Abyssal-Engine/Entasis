package precision_queries_tests

import threading "entasis:threading"

import "base:runtime"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
global_query_and_pose_export_prepared_loop_has_no_allocations :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	shape: simulation.Typed_Index = add_shape(t, &scene, .Big_Compound);
	references: [16]physics.Collidable_Reference;
	for &reference, index in references
	{
		handle: simulation.Static_Handle = add_static(t, &scene, shape, {1e9 + f64(index * 4), 0, 0});
		reference, _ = simulation.collidable_reference_create(.Static, int(handle.value));
	}
	stack: [128]i32;
	hits: [64]physics.Global_Ray_Hit;
	poses: [16]physics.Global_Pose;
	segment: simulation.World_Precision_Segment = {start={1e9 - 4, 0, 0}, end={1e9 + 70, 0, 0}};
	_, warm_status := physics.ray_cast_global_all_with_context(&scene.query, segment, hits[:], stack[:]);
	testing.expect_value(t, warm_status, physics.Status.Ok);
	allocations: i64 = scene.tracker.total_allocation_count;
	bytes: i64 = scene.tracker.current_memory_allocated;
	for _ in 0 ..< 1024
	{
		count, status := physics.ray_cast_global_all_with_context(&scene.query, segment, hits[:], stack[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, 32);
		_, status = physics.ray_cast_global_closest_with_context(&scene.query, segment, stack[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		_, status = physics.ray_cast_global_any_with_context(&scene.query, segment, stack[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		count, status = physics.world_export_global_poses(&scene.world, references[:], poses[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, 16);
	}
	testing.expect_value(t, scene.tracker.total_allocation_count, allocations);
	testing.expect_value(t, scene.tracker.current_memory_allocated, bytes);
}

Parallel_Reads :: struct
{
	queries: [4]physics.Query_Context,
	stacks: [4][128]i32,
	errors: [4]int,
}
parallel_read :: proc "contextless" (worker: int, boundary: ^threading.Thread_Dispatcher_Boundary)
{
	context = runtime.default_context();
	state: ^Parallel_Reads = (^Parallel_Reads)(boundary.unmanaged_context);
	segment: simulation.World_Precision_Segment = {start={1e9 - 2, 0.25, 0}, end={1e9 + 2, 0.25, 0}};
	for _ in 0 ..< 1024
	{
		hit, status := physics.ray_cast_global_closest_with_context(&state.queries[worker], segment, state.stacks[worker][:]);
		if status != .Ok || hit.location.x != 1e9 - 0.5
		{
			state.errors[worker] += 1;
		}
	}
}

@(test)
global_independent_query_contexts_read_concurrently :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	shape: simulation.Typed_Index = add_shape(t, &scene, .Box);
	_ = add_body(t, &scene, shape, {1e9, 0, 0});
	state: Parallel_Reads;
	for &query in state.queries
	{
		testing.expect_value(t, physics.query_context_init(&query, &scene.world), physics.Status.Ok);
	}
	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, 4, 4096), threading.Threading_Status.Ok);
	boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
	testing.expect_value(t, boundary.dispatch(boundary, parallel_read, 4, &state), threading.Threading_Status.Ok);
	for error in state.errors
	{
		testing.expect_value(t, error, 0);
	}
	testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
	for &query in state.queries
	{
		testing.expect_value(t, physics.query_context_destroy(&query), physics.Status.Ok);
	}
}
