package precision_queries_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"

import "base:runtime"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
global_distance_prepared_queries_reuse_epa_without_allocation :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	sphere: physics.Shape_Handle = add_shape(t, &scene, .Sphere);
	hull: physics.Shape_Handle = add_shape(t, &scene, .Hull);
	compound: physics.Shape_Handle = add_shape(t, &scene, .Big_Compound);
	body: simulation.Body_Handle = add_body(t, &scene, compound, {1e9, -1e9, 1e9});
	ref: physics.Collidable_Reference;
	ref, _ = simulation.collidable_reference_create(.Dynamic, int(body.value));
	testing.expect_value(t, physics.distance_query_reserve_with_context(&scene.query, {512, 1024, 1024}), physics.Status.Ok);
	a: physics.Global_Pose = {position={1e9 + 0.125, -1e9, 1e9}, orientation=math.quaternion_identity()};
	b: physics.Global_Pose = a;
	b.position.x += 0.75;
	allocations: i64 = scene.tracker.total_allocation_count;
	bytes: i64 = scene.tracker.current_memory_allocated;
	for _ in 0 ..< 1024
	{
		result: physics.Global_Shape_Distance_Result;
		status: physics.Status;
		result, status = physics.shape_closest_point_global_with_context(&scene.query, {a.position.x + 4, a.position.y, a.position.z}, compound, a);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, result.geometry.distance, f32(3));
		result, status = physics.shape_distance_global_with_context(&scene.query, sphere, b, compound, a);
		testing.expect_value(t, status, physics.Status.Ok);
		result, status = physics.shape_penetration_global_with_context(&scene.query, hull, a, hull, b);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, abs(result.geometry.depth - 0.25) < 1e-5);
		correction: physics.Shape_Correction_Result;
		correction, status = physics.shape_depenetrate_global_with_context(&scene.query, sphere, b, compound, a);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, correction.translation.x > 0);
		_, _, status = physics.collidable_shape_global_pose_with_context(&scene.query, ref);
		testing.expect_value(t, status, physics.Status.Ok);
		// a failed high request restores the same owner for both API families
		result, status = physics.shape_penetration_global_with_context(&scene.query, compound, a, hull, b);
		testing.expect(t, status != .Ok);
		testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
		local: physics.Shape_Distance_Result;
		local, status = physics.shape_penetration_with_context(&scene.query, hull, physics.pose(), hull, physics.pose({0.75, 0, 0}));
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, abs(local.geometry.depth - 0.25) < 1e-5);
		testing.expect_value(t, physics.distance_query_reserve_with_context(&scene.query, {4, 4, 3}), physics.Status.Ok);
	}
	testing.expect_value(t, scene.tracker.total_allocation_count, allocations);
	testing.expect_value(t, scene.tracker.current_memory_allocated, bytes);
}

Distance_Parallel :: struct
{
	queries: [4]physics.Query_Context,
	sphere, hull, compound: physics.Shape_Handle,
	errors: [4]int,
}
distance_parallel_worker :: proc "contextless" (worker: int, boundary: ^threading.Thread_Dispatcher_Boundary)
{
	context = runtime.default_context();
	state: ^Distance_Parallel = (^Distance_Parallel)(boundary.unmanaged_context);
	query: ^physics.Query_Context = &state.queries[worker];
	a: physics.Global_Pose = {position={1e9 + 0.125 + 16*f64(worker), -1e9, 1e9}, orientation=math.quaternion_identity()};
	b: physics.Global_Pose = a;
	b.position.x += 0.75;
	for _ in 0 ..< 1024
	{
		result: physics.Global_Shape_Distance_Result;
		status: physics.Status;
		result, status = physics.shape_closest_point_global_with_context(query, {a.position.x + 4, a.position.y, a.position.z}, state.compound, a);
		if status != .Ok || result.geometry.distance != 3
		{
			state.errors[worker] += 1;
		}
		result, status = physics.shape_distance_global_with_context(query, state.sphere, b, state.compound, a);
		if status != .Ok || result.geometry.state != .Intersecting
		{
			state.errors[worker] += 1;
		}
		result, status = physics.shape_penetration_global_with_context(query, state.hull, a, state.hull, b);
		if status != .Ok || abs(result.geometry.depth - 0.25) > 1e-5
		{
			state.errors[worker] += 1;
		}
		correction: physics.Shape_Correction_Result;
		correction, status = physics.shape_depenetrate_global_with_context(query, state.sphere, b, state.compound, a);
		if status != .Ok || correction.translation.x <= 0
		{
			state.errors[worker] += 1;
		}
	}
}

@(test)
global_distance_independent_contexts_and_borrowed_scratch :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	state: Distance_Parallel = {sphere=add_shape(t, &scene, .Sphere), hull=add_shape(t, &scene, .Hull), compound=add_shape(t, &scene, .Big_Compound)};
	borrowed: physics.Buffer_Pool;
	testing.expect_value(t, physics.buffer_pool_init(&borrowed, 16384), physics.Status.Ok);
	for &query, index in state.queries
	{
		testing.expect_value(t, physics.query_context_init(&query, &scene.world, borrowed_pool=&borrowed if index == 0 else nil), physics.Status.Ok);
		testing.expect_value(t, physics.distance_query_reserve_with_context(&query, {512, 1024, 1024}), physics.Status.Ok);
	}
	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, 4, 4096), threading.Threading_Status.Ok);
	boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
	testing.expect_value(t, boundary.dispatch(boundary, distance_parallel_worker, 4, &state), threading.Threading_Status.Ok);
	for errors in state.errors
	{
		testing.expect_value(t, errors, 0);
	}
	testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
	for &query in state.queries
	{
		testing.expect_value(t, physics.query_context_destroy(&query), physics.Status.Ok);
	}
	testing.expect_value(t, borrowed.state, memory.Pool_State.Ready);
	testing.expect_value(t, physics.buffer_pool_destroy(&borrowed), physics.Status.Ok);
}
