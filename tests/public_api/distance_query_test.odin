package public_api_tests

import math "entasis:math"
import memory "entasis:memory"

import "core:testing"
import core_math "core:math"
import "core:thread"
import "core:simd"
import "base:runtime"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
nested_query_bounds_reuse_preserves_shrinking_limits :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	status: physics.Status;
	sphere, inner, target, source: physics.Shape_Handle;
	sphere, status = physics.shape_add(&world, physics.sphere(0.5));
	testing.expect_value(t, status, physics.Status.Ok);
	children: [4]physics.Compound_Child;
	for &child, index in children
	{
		child = physics.compound_child(sphere, physics.pose({f32(index)*8, 0, 0}));
	}
	inner, status = physics.shape_import_big_compound(&world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	branches: [2]physics.Compound_Child = {physics.compound_child(inner, physics.pose()), physics.compound_child(inner, physics.pose({0, 0, 16}))};
	target, status = physics.shape_import_compound(&world, branches[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	leaves: [2]physics.Compound_Child = {physics.compound_child(sphere, physics.pose({8, 5, 16})), physics.compound_child(sphere, physics.pose({24, 1.5, 16}))};
	source, status = physics.shape_import_compound(&world, leaves[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &world), physics.Status.Ok);
	defer physics.query_context_destroy(&query_context);
	for origin in ([3]physics.Vector3{{}, {1048576, -524288, 262144}, {-1048576, 524288, -262144}})
	{
		// later outer leaves must restart B with their own bounds after a best hit
		result: physics.Shape_Distance_Result;
		result, status = physics.shape_distance_with_context(&query_context, source, physics.pose(origin), target, physics.pose(origin));
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, result.geometry.distance, f32(0.5));
		testing.expect_value(t, result.child_a, i32(1));
		testing.expect_value(t, result.child_b, i32(1));
		for point in ([4]physics.Vector3{{24, 2, 16}, {8, 3, 0}, {16, 4, 16}, {0, 5, 0}})
		{
			result, status = physics.shape_closest_point_with_context(&query_context, math.vector3_add(origin, point), target, physics.pose(origin));
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, result.geometry.distance, point.y-0.5);
			testing.expect_value(t, result.child_b, i32(1) if point.z == 16 else i32(0));
			testing.expect_value(t, result.geometry.point_b, math.vector3_add(origin, {point.x, 0.5, point.z}));
		}
	}
	for offset in ([2]f32{170141183460469231731687303715884105728.0, -170141183460469231731687303715884105728.0})
	{
		point: physics.Vector3 = {offset, 0, 0};
		result: physics.Shape_Distance_Result;
		result, status = physics.shape_closest_point_with_context(&query_context, point, target, physics.pose(point));
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, result.geometry.distance, f32(0));
		testing.expect_value(t, result.geometry.point_b, point);
		testing.expect_value(t, result.child_b, i32(0));
	}
	x_wall, y_wall, box, walls, nested_walls: physics.Shape_Handle;
	x_wall, status = physics.shape_add(&world, physics.box(4, 8, 8));
	testing.expect_value(t, status, physics.Status.Ok);
	y_wall, status = physics.shape_add(&world, physics.box(2, 2, 8));
	testing.expect_value(t, status, physics.Status.Ok);
	box, status = physics.shape_add(&world, physics.box(1, 1, 1));
	testing.expect_value(t, status, physics.Status.Ok);
	wall_children: [2]physics.Compound_Child = {physics.compound_child(x_wall, physics.pose({-0.5, 0, 0})), physics.compound_child(y_wall, physics.pose({2, -1, 0}))};
	walls, status = physics.shape_import_big_compound(&world, wall_children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	wrapper: [1]physics.Compound_Child = {physics.compound_child(walls, physics.pose())};
	nested_walls, status = physics.shape_import_compound(&world, wrapper[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.distance_query_reserve_with_context(&query_context, {512, 1024, 512}), physics.Status.Ok);
	correction: physics.Shape_Correction_Result;
	correction, status = physics.shape_depenetrate_with_context(&query_context, box, physics.pose(), nested_walls, physics.pose());
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, correction.iterations >= 2);
	testing.expect(t, correction.translation.x >= 1.9999 && correction.translation.y >= 0.4999);
	for child in wall_children
	{
		result: physics.Shape_Distance_Result;
		result, status = physics.shape_penetration_with_context(&query_context, box, physics.pose(correction.translation), child.shape_index, physics.pose(child.local_position));
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, result.geometry.state != .Penetrating);
	}
	// a live best distance must prune a later failing contextual leaf
	state: Distance_Late_Failure_State = {base={scale=1}, fail_after=1};
	registration: physics.Contextual_Custom_Shape_Registration = contextual_sphere_registration(&state.base);
	registration.user_context = &state;
	registration.support = distance_late_failure_support;
	type_id: physics.Shape_Type_ID;
	type_id, status = physics.custom_shape_register_contextual(&world, registration);
	testing.expect_value(t, status, physics.Status.Ok);
	custom, error_tree, error_outer: physics.Shape_Handle;
	custom, status = physics.custom_shape_add(&world, type_id, &Custom_Sphere{radius=1});
	testing.expect_value(t, status, physics.Status.Ok);
	error_children: [2]physics.Compound_Child = {physics.compound_child(sphere, physics.pose()), physics.compound_child(custom, physics.pose({100, 0, 0}))};
	error_tree, status = physics.shape_import_big_compound(&world, error_children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	wrapper[0] = physics.compound_child(error_tree, physics.pose());
	error_outer, status = physics.shape_import_compound(&world, wrapper[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	state.calls = 0;
	result: physics.Shape_Distance_Result;
	result, status = physics.shape_closest_point_with_context(&query_context, {2, 0, 0}, error_outer, physics.pose());
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.geometry.distance, f32(1.5));
	testing.expect_value(t, state.calls, 0);
	for failure in ([3]physics.Status{.Not_Found, .Capacity_Missing, .No_Convergence})
	{
		state.calls = 0;
		state.injected_status = failure;
		result, status = physics.shape_closest_point_with_context(&query_context, {102, 0, 0}, error_outer, physics.pose());
		testing.expect_value(t, status, failure);
		testing.expect_value(t, result.geometry.state, physics.Distance_Query_State.Unresolved);
		testing.expect_value(t, state.calls, 1);
	}

}

@(test)
distance_facade_scalar_context_and_batch_contracts :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	box, sphere, compound: physics.Shape_Handle;
	box, _ = physics.shape_add(&world, physics.box(2, 2, 2));
	sphere, _ = physics.shape_add(&world, physics.sphere(1));
	children: [2]physics.Compound_Child = {physics.compound_child(box, physics.pose()), physics.compound_child(box, physics.pose({4, 0, 0}))};
	compound, _ = physics.shape_import_big_compound(&world, children[:]);
	point: physics.Shape_Distance_Result;
	status: physics.Status;
	point, status = physics.shape_closest_point(&world, {4, 3, 0}, compound, physics.pose());
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, point.child_b, i32(1));
	testing.expect(t, abs(point.geometry.distance-2)<1e-5);
	pair: physics.Shape_Distance_Result;
	pair, status = physics.shape_distance(&world, sphere, physics.pose({8, 0, 0}), compound, physics.pose());
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, abs(pair.geometry.distance-2)<1e-5);
	reverse: physics.Shape_Distance_Result;
	reverse, status = physics.shape_distance(&world, compound, physics.pose(), sphere, physics.pose({8, 0, 0}));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, reverse.child_a, pair.child_b);
	testing.expect(t, math.vector3_distance(reverse.geometry.point_a, pair.geometry.point_b)<1e-5);
	testing.expect_value(t, reverse.geometry.normal, math.vector3_negate(pair.geometry.normal));
	pair, status = physics.shape_penetration(&world, box, physics.pose(), box, physics.pose({1.5, 0, 0}));
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, pair.geometry.state, physics.Distance_Query_State.Unresolved);
	testing.expect_value(t, physics.distance_query_reserve(&world), physics.Status.Ok);
	pair, status = physics.shape_penetration(&world, box, physics.pose(), box, physics.pose({1.5, 0, 0}));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, pair.geometry.state, physics.Distance_Query_State.Penetrating);
	testing.expect(t, abs(pair.geometry.depth-0.5)<1e-4);
	correction: physics.Shape_Correction_Result;
	correction, status = physics.shape_depenetrate(&world, box, physics.pose({1.5, 0, 0}), compound, physics.pose());
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, correction.iterations>0);
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &world), physics.Status.Ok);
	defer physics.query_context_destroy(&query_context);
	pair, status = physics.shape_penetration_with_context(&query_context, box, physics.pose(), box, physics.pose({1.5, 0, 0}));
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, physics.distance_query_reserve_with_context(&query_context), physics.Status.Ok);
	settings: physics.Distance_Query_Settings = physics.distance_query_settings_default();
	queries: [6]physics.Distance_Query = {
		{kind=.Closest_Point, point={4, 3, 0}, shape_b=compound, pose_b=physics.pose(), settings=settings},
		{kind=.Distance, shape_a=sphere, shape_b=compound, pose_a=physics.pose({8, 0, 0}), pose_b=physics.pose(), settings=settings},
		{kind=.Penetration, shape_a=box, shape_b=box, pose_a=physics.pose(), pose_b=physics.pose({1.5, 0, 0}), settings=settings},
		{kind=.Depenetration, shape_a=box, shape_b=compound, pose_a=physics.pose({1.5, 0, 0}), pose_b=physics.pose(), settings=settings},
		{kind=.Closest_Point, shape_b=box, pose_b=physics.pose()}, // invalid zero tolerances
		{kind=.Closest_Point, point={}, shape_b=box, pose_b=physics.pose(), settings=settings},
	};
	results, context_results: [6]physics.Distance_Query_Result;
	results[0].status = .Shape_In_Use;
	testing.expect_value(t, physics.distance_query_batch(&world, queries[:], results[:2]), physics.Status.Invalid_Argument);
	testing.expect_value(t, results[0].status, physics.Status.Shape_In_Use);
	testing.expect_value(t, physics.distance_query_batch(&world, queries[:], results[:]), physics.Status.Invalid_Argument);
	testing.expect_value(t, physics.distance_query_batch_with_context(&query_context, queries[:], context_results[:]), physics.Status.Invalid_Argument);
	for result, i in results
	{
		testing.expect_value(t, result, context_results[i]);
		testing.expect_value(t, result.status, physics.Status.Invalid_Argument if i==4 else physics.Status.Ok);
	}
	testing.expect_value(t, results[5].shape.geometry.state, physics.Distance_Query_State.Intersecting);
	queries[0].kind = physics.Distance_Query_Kind(255);
	testing.expect_value(t, physics.distance_query_batch(&world, queries[:1], results[:1]), physics.Status.Invalid_Argument);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Invalid_Argument);
}

@(test)
distance_facade_scratch_ownership_reuse_and_failure :: proc (t: ^testing.T)
{
	tracker: allocation_test_tracker;
	description: physics.World_Description = small_world_description();
	description.allocator = allocation_test_allocator(&tracker);
	world: physics.World;
	if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
	{
		return;
	}
	box: physics.Shape_Handle;
	box, _ = physics.shape_add(&world, physics.box(2, 2, 2));
	testing.expect_value(t, physics.distance_query_reserve(&world), physics.Status.Ok);
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &world), physics.Status.Ok);
	testing.expect_value(t, physics.distance_query_reserve_with_context(&query_context), physics.Status.Ok);
	overlap_add: physics.Status;
	_, overlap_add = physics.static_add(&world, physics.static_body(box, physics.pose()), .None);
	testing.expect_value(t, overlap_add, physics.Status.Ok);
	overlap_warm: physics.Status;
	_, overlap_warm = physics.overlap_any(&world, box, physics.pose());
	testing.expect_value(t, overlap_warm, physics.Status.Ok);
	requests: int = tracker.requests;
	tracker.fail_from = requests+1;
	testing.expect_value(t, physics.distance_query_reserve(&world), physics.Status.Ok);
	testing.expect_value(t, physics.distance_query_reserve(&world, {4, 4, 3}), physics.Status.Ok);
	testing.expect_value(t, physics.distance_query_reserve_with_context(&query_context), physics.Status.Ok);
	for _ in 0..<100
	{
		result: physics.Shape_Distance_Result;
		status: physics.Status;
		result, status = physics.shape_penetration(&world, box, physics.pose(), box, physics.pose({1.5, 0, 0}));
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, abs(result.geometry.depth-0.5)<1e-4);
		result, status = physics.shape_penetration_with_context(&query_context, box, physics.pose(), box, physics.pose({1.5, 0, 0}));
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, abs(result.geometry.depth-0.5)<1e-4);
		presence: physics.Overlap_State;
		overlap_status: physics.Status;
		presence, overlap_status = physics.overlap_any(&world, box, physics.pose());
		testing.expect_value(t, overlap_status, physics.Status.Ok);
		testing.expect_value(t, presence, physics.Overlap_State.Intersecting);
		presence, overlap_status = physics.overlap_any_with_context(&query_context, box, physics.pose());
		testing.expect_value(t, overlap_status, physics.Status.Ok);
		testing.expect_value(t, presence, physics.Overlap_State.Intersecting);
	}
	testing.expect_value(t, tracker.requests, requests);
	testing.expect_value(t, physics.distance_query_reserve(&world, {32768, 65536, 32768}), physics.Status.Capacity_Missing);
	result: physics.Shape_Distance_Result;
	status: physics.Status;
	result, status = physics.shape_penetration(&world, box, physics.pose(), box, physics.pose({1.5, 0, 0}));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, abs(result.geometry.depth-0.5)<1e-4);
	testing.expect_value(t, physics.query_context_destroy(&query_context), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	allocation_test_empty(t, &tracker);
	// fail each allocation in a new reservation without losing the empty owner
	for failure in 1..=18
	{
		tracker = {};
		world = nil;
		testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok);
		tracker.fail_from = tracker.requests+failure;
		status = physics.distance_query_reserve(&world);
		testing.expect(t, status==.Ok || status==.Capacity_Missing);
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		allocation_test_empty(t, &tracker);
	}
}

Distance_Context_Run :: struct
{
	query_context: physics.Query_Context,
	box, compound: physics.Shape_Handle,
	failures: int,
}

distance_context_thread :: proc (host: ^thread.Thread)
{
	context = runtime.default_context();
	call: ^Distance_Context_Run = (^Distance_Context_Run)(host.data);
	for _ in 0..<100
	{
		result: physics.Shape_Distance_Result;
		status: physics.Status;
		result, status = physics.shape_penetration_with_context(&call.query_context, call.box, physics.pose(), call.box, physics.pose({1.5, 0, 0}));
		if status != .Ok || abs(result.geometry.depth-0.5)>1e-4
		{
			call.failures += 1;
		}
		result, status = physics.shape_distance_with_context(&call.query_context, call.compound, physics.pose(), call.box, physics.pose({8, 0, 0}));
		if status != .Ok || abs(result.geometry.distance-2)>1e-4 || result.child_a != 1
		{
			call.failures += 1;
		}
		result, status = physics.shape_closest_point_with_context(&call.query_context, {4, 3, 0}, call.compound, physics.pose());
		if status != .Ok || abs(result.geometry.distance-2)>1e-4 || result.child_b != 1
		{
			call.failures += 1;
		}
		correction: physics.Shape_Correction_Result;
		correction, status = physics.shape_depenetrate_with_context(&call.query_context, call.box, physics.pose({-1.5, 0, 0}), call.compound, physics.pose());
		if status != .Ok || abs(correction.translation.x+0.5)>1e-4
		{
			call.failures += 1;
		}
	}
}

@(test)
distance_facade_parallel_private_scratch_and_borrowed_owner :: proc(t: ^testing.T)
{
	distance_test_parallel_private_scratch_and_borrowed_owner(t, .Flat);
}

distance_test_parallel_private_scratch_and_borrowed_owner :: proc(t: ^testing.T, layout: Compound_Test_Layout)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	box, compound: physics.Shape_Handle;
	box, _ = physics.shape_add(&world, physics.box(2, 2, 2));
	child: physics.Shape_Handle = box;
	if layout == .Nested
	{
		status: physics.Status;
		child, status = physics.shape_import_compound(&world, []physics.Compound_Child{physics.compound_child(box, physics.pose())});
		testing.expect_value(t, status, physics.Status.Ok);
	}
	children: [2]physics.Compound_Child = {physics.compound_child(child, physics.pose()), physics.compound_child(child, physics.pose({4, 0, 0}))};
	compound, _ = physics.shape_import_big_compound(&world, children[:]);
	pool: physics.Buffer_Pool;
	testing.expect_value(t, physics.buffer_pool_init(&pool, 16384), physics.Status.Ok);
	defer physics.buffer_pool_destroy(&pool);
	calls: [4]Distance_Context_Run;
	hosts: [4]^thread.Thread;
	for &call, i in calls
	{
		call.box = box;
		call.compound = compound;
		testing.expect_value(t, physics.query_context_init(&call.query_context, &world, borrowed_pool=&pool if i==0 else nil), physics.Status.Ok);
		testing.expect_value(t, physics.distance_query_reserve_with_context(&call.query_context), physics.Status.Ok);
		hosts[i] = thread.create(distance_context_thread);
		hosts[i].data = &call;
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
		testing.expect_value(t, physics.query_context_destroy(&call.query_context), physics.Status.Ok);
	}
	testing.expect_value(t, pool.state, memory.Pool_State.Ready);
	buffer: memory.Buffer(u8);
	memory_status: memory.Memory_Status;
	buffer, memory_status = memory.buffer_pool_take(&pool, u8, 128);
	testing.expect_value(t, memory_status, memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_return(&pool, &buffer), memory.Memory_Status.Ok);
}

Distance_Reentry_State :: struct
{
	base: Contextual_Shape_State,
	query_context: ^physics.Query_Context,
	shape: physics.Shape_Handle,
	calls: int,
	query_status, reserve_status, destroy_status: physics.Status,
}

distance_context_reentrant_support :: proc "contextless" (
	raw, shape: rawptr, direction: ^math.Vector3,
	access: physics.Shape_Access, result: ^math.Vector3,
) -> physics.Status
{
	context = runtime.default_context();
	state: ^Distance_Reentry_State = (^Distance_Reentry_State)(raw);
	state.calls += 1;
	_, state.query_status = physics.shape_distance_with_context(state.query_context, state.shape, physics.pose(), state.shape, physics.pose({8, 0, 0}));
	state.reserve_status = physics.distance_query_reserve_with_context(state.query_context);
	state.destroy_status = physics.query_context_destroy(state.query_context);
	return contextual_shape_support_test(&state.base, shape, direction, access, result);
}

@(test)
distance_facade_context_callback_reentry_is_rejected :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	state: Distance_Reentry_State;
	state.base.scale = 1;
	description: physics.Contextual_Custom_Shape_Registration = contextual_sphere_registration(&state.base);
	description.user_context = &state;
	description.support = distance_context_reentrant_support;
	type_id: physics.Shape_Type_ID;
	status: physics.Status;
	type_id, status = physics.custom_shape_register_contextual(&world, description);
	testing.expect_value(t, status, physics.Status.Ok);
	shape_data: Custom_Sphere = {radius=1};
	state.shape, status = physics.custom_shape_add(&world, type_id, &shape_data);
	testing.expect_value(t, status, physics.Status.Ok);
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &world), physics.Status.Ok);
	state.query_context = &query_context;
	result: physics.Shape_Distance_Result;
	result, status = physics.shape_distance_with_context(&query_context, state.shape, physics.pose(), state.shape, physics.pose({4, 0, 0}));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, abs(result.geometry.distance-2)<1e-4);
	testing.expect(t, state.calls>0);
	testing.expect_value(t, state.query_status, physics.Status.Invalid_Argument);
	testing.expect_value(t, state.reserve_status, physics.Status.Invalid_Argument);
	testing.expect_value(t, state.destroy_status, physics.Status.Invalid_Argument);
	testing.expect_value(t, physics.query_context_destroy(&query_context), physics.Status.Ok);
}

@(test)
distance_facade_failed_growth_preserves_each_owner_and_clear_reuse :: proc (t: ^testing.T)
{
	for failure in 1..=18
	{
		tracker: allocation_test_tracker;
		description: physics.World_Description = small_world_description();
		description.allocator = allocation_test_allocator(&tracker);
		world: physics.World;
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		box: physics.Shape_Handle;
		box, _ = physics.shape_add(&world, physics.box(2, 2, 2));
		testing.expect_value(t, physics.distance_query_reserve(&world), physics.Status.Ok);
		tracker.fail_from = tracker.requests+failure;
		status: physics.Status = physics.distance_query_reserve(&world, {32768, 65536, 32768});
		testing.expect(t, status == .Ok || status == .Capacity_Missing);
		requests: int = tracker.requests;
		result: physics.Shape_Distance_Result;
		result, status = physics.shape_penetration(&world, box, physics.pose(), box, physics.pose({1.5, 0, 0}));
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, abs(result.geometry.depth-0.5)<1e-4);
		testing.expect_value(t, tracker.requests, requests);
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		allocation_test_empty(t, &tracker);
	}
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &world), physics.Status.Ok);
	defer physics.query_context_destroy(&query_context);
	testing.expect_value(t, physics.distance_query_reserve(&world), physics.Status.Ok);
	testing.expect_value(t, physics.distance_query_reserve_with_context(&query_context), physics.Status.Ok);
	for _ in 0..<2
	{
		shape: physics.Shape_Handle;
		shape, _ = physics.shape_add(&world, physics.box(2, 2, 2));
		handle: physics.Static_Handle;
		handle, _ = physics.static_add(&world, physics.static_body(shape, physics.pose({4, 0, 0})), .None);
		reference: physics.Collidable_Reference;
		reference, _ = simulation.collidable_reference_create(.Static, int(handle.value));
		resolved: physics.Shape_Handle;
		pose_value: physics.Rigid_Pose;
		status: physics.Status;
		resolved, pose_value, status = physics.collidable_shape_pose_with_context(&query_context, reference);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, resolved, shape);
		testing.expect_value(t, pose_value.position, physics.Vector3{4, 0, 0});
		result: physics.Shape_Distance_Result;
		result, status = physics.shape_penetration_with_context(&query_context, shape, physics.pose({3, 0, 0}), resolved, pose_value);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, abs(result.geometry.depth-1)<1e-4);
		resolved, pose_value, status = physics.collidable_shape_pose(&world, reference);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, resolved, shape);
		testing.expect_value(t, physics.world_clear(&world), physics.Status.Ok);
		_, _, status = physics.collidable_shape_pose(&world, reference);
		testing.expect_value(t, status, physics.Status.Not_Found);
	}
}

Distance_Any_Trace :: struct
{
	calls: int,
	ctx: ^physics.Query_Context,
	shape: physics.Shape_Handle,
	reentry: physics.Status,
}

distance_any_trace :: proc "contextless" (raw: rawptr, _collidable: physics.Collidable_Reference) -> bool
{
	trace: ^Distance_Any_Trace = cast(^Distance_Any_Trace)raw;
	trace.calls += 1;
	if trace.ctx != nil
	{
		_, trace.reentry = physics.overlap_any_with_context(trace.ctx, trace.shape, physics.pose());
	}
	return true;
	// existing query_filter callback ABI is boolean
}

@(test)
distance_overlap_any_early_out_geometry_and_context_reentry :: proc (t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	sphere: physics.Shape_Handle;
	sphere, _ = physics.shape_add(&world, physics.sphere(1));
	for _ in 0..<4
	{
		status: physics.Status;
		_, status = physics.static_add(&world, physics.static_body(sphere, physics.pose()), .None);
		testing.expect_value(t, status, physics.Status.Ok);
	}
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &world), physics.Status.Ok);
	defer physics.query_context_destroy(&query_context);
	trace: Distance_Any_Trace;
	state: physics.Overlap_State;
	status: physics.Status;
	state, status = physics.overlap_any(&world, sphere, physics.pose(), {allow=distance_any_trace, user_context=&trace});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, state, physics.Overlap_State.Intersecting);
	testing.expect_value(t, trace.calls, 1);
	// not an all-hit query into a one-element buffer
	trace = {ctx=&query_context, shape=sphere};
	state, status = physics.overlap_any_with_context(&query_context, sphere, physics.pose(), {allow=distance_any_trace, user_context=&trace});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, state, physics.Overlap_State.Intersecting);
	testing.expect_value(t, trace.calls, 1);
	testing.expect_value(t, trace.reentry, physics.Status.Invalid_Argument);
	for offset in ([3]math.Vector3{{1.9, 1.9, 0}, {3, 0, 0}, {2, 0, 0}})
	{
		state, status = physics.overlap_any(&world, sphere, physics.pose(offset));
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, state, physics.Overlap_State.Intersecting if offset.x==2 else physics.Overlap_State.Separated);
	}
	state, status = physics.overlap_any(&world, sphere, physics.pose({core_math.inf_f32(1), 0, 0}));
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, state, physics.Overlap_State.Separated);
}

Distance_Any_Callback :: struct
{
	depth: f32,
	status: physics.Status,
}

distance_any_scalar :: proc "contextless" (
	user_context: rawptr, _a, _b: rawptr, _pa, _pb: simulation.Rigid_Pose,
	_margin: f32, _shapes: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, physics.Status)
{
	state: ^Distance_Any_Callback = cast(^Distance_Any_Callback)user_context;
	manifold: simulation.Convex_Contact_Manifold = {count=1, normal={0, 1, 0}};
	manifold.contacts[0].depth = state.depth;
	return manifold, state.status;
}

distance_any_wide :: proc "contextless" (
	user_context: rawptr, bundle: ^simulation.Collision_Convex_Wide_Bundle,
	_shapes: ^simulation.Shape_Registry, result: ^simulation.Collision_Wide_Manifold_Result,
) -> physics.Status
{
	state: ^Distance_Any_Callback = cast(^Distance_Any_Callback)user_context;
	result^ = {kind=.One_Contact};
	for lane in 0..<bundle.count
	{
		result.one.normal.y = simd.replace(result.one.normal.y, lane, 1);
		result.one.depth = simd.replace(result.one.depth, lane, state.depth);
		result.one.contact_exists = simd.replace(result.one.contact_exists, lane, -1);
	}
	return state.status;
}

@(test)
distance_overlap_any_negative_contacts_and_task_errors_are_not_hits :: proc (t: ^testing.T)
{
	f: Contextual_Task_Fixture;
	if contextual_shape_only(t, &f, small_world_description()) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&f.world);
	add_status: physics.Status;
	_, add_status = physics.static_add(&f.world, physics.static_body(f.sphere, physics.pose()), .None);
	testing.expect_value(t, add_status, physics.Status.Ok);
	state: physics.Overlap_State;
	status: physics.Status;
	state, status = physics.overlap_any(&f.world, f.custom, physics.pose());
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect_value(t, state, physics.Overlap_State.Separated);
	callback: Distance_Any_Callback;
	_, status = physics.collision_task_register_contextual(&f.world, {shape_type_a=f.type_id, shape_type_b=physics.SHAPE_TYPE_SPHERE,
			batch_size=16, user_context=&callback, test=distance_any_scalar, wide_test=distance_any_wide});
	testing.expect_value(t, status, physics.Status.Ok);
	for depth in ([3]f32{-0.01, 0, 0.1})
	{
		callback.depth = depth;
		state, status = physics.overlap_any(&f.world, f.custom, physics.pose());
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, state, physics.Overlap_State.Separated if depth<0 else physics.Overlap_State.Intersecting);
	}
	for failure in ([3]physics.Status{.Not_Found, .Capacity_Missing, .No_Convergence})
	{
		callback.status = failure;
		state, status = physics.overlap_any(&f.world, f.custom, physics.pose());
		testing.expect_value(t, status, failure);
		testing.expect_value(t, state, physics.Overlap_State.Separated);
	}
}

@(test)
distance_overlap_any_composite_filters_and_failure_recovery :: proc (t: ^testing.T)
{
	f: Contextual_Task_Fixture;
	if contextual_shape_only(t, &f, small_world_description()) != .Ok || contextual_bind_fixture(t, &f) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&f.world);
	children: [2]physics.Compound_Child = {physics.compound_child(f.custom, physics.pose({-0.4, 0, 0})), physics.compound_child(f.custom, physics.pose({0.4, 0, 0}))};
	compound: physics.Shape_Handle;
	status: physics.Status;
	compound, status = physics.shape_import_compound(&f.world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	_, status = physics.static_add(&f.world, physics.static_body(compound, physics.pose()), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &f.world), physics.Status.Ok);
	defer physics.query_context_destroy(&query_context);
	state: physics.Overlap_State;
	primitive: physics.Static_Handle;
	primitive, status = physics.static_add(&f.world, physics.static_body(f.sphere, physics.pose({10, 0, 0})), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	reference: physics.Collidable_Reference;
	reference, status = physics.static_collidable_reference(&f.world, primitive);
	testing.expect_value(t, status, physics.Status.Ok);
	for accepted in ([2]i32{-1, 0})
	{
		for route in 0..<2
		{
			filter_state: Query_Primitive_Filter_State = {target=reference, accepted_child=accepted};
			filter: physics.Query_Filter = {allow=query_primitive_target_filter, allow_child=query_primitive_child_filter, user_context=&filter_state};
			if route == 0
			{
				state, status = physics.overlap_any(&f.world, f.sphere, physics.pose({10, 0, 0}), filter);
			}
			else
			{
				state, status = physics.overlap_any_with_context(&query_context, f.sphere, physics.pose({10, 0, 0}), filter);
			}
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, state, physics.Overlap_State.Intersecting if accepted == 0 else physics.Overlap_State.Separated);
			testing.expect_value(t, filter_state.targets, 1);
			testing.expect_value(t, filter_state.children, 1);
			testing.expect_value(t, filter_state.errors, 0);
		}
	}
	state, status = physics.overlap_any(&f.world, f.sphere, physics.pose(), {allow_child=query_reject_every_child});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, state, physics.Overlap_State.Separated);
	for failure in ([3]physics.Status{.Not_Found, .Capacity_Missing, .Invalid_Description})
	{
		f.state.wide_status = failure;
		state, status = physics.overlap_any(&f.world, f.sphere, physics.pose());
		testing.expect_value(t, status, failure);
		testing.expect_value(t, state, physics.Overlap_State.Separated);
		state, status = physics.overlap_any_with_context(&query_context, f.sphere, physics.pose());
		testing.expect_value(t, status, failure);
		testing.expect_value(t, state, physics.Overlap_State.Separated);
		f.state.wide_status = .Ok;
		state, status = physics.overlap_any_with_context(&query_context, f.sphere, physics.pose());
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, state, physics.Overlap_State.Intersecting);
		state, status = physics.overlap_any(&f.world, f.sphere, physics.pose());
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, state, physics.Overlap_State.Intersecting);
	}
}

@(test)
distance_overlap_any_does_not_publish_or_consume_trigger_history :: proc (t: ^testing.T)
{
	scene: Trigger_Test_Scene;
	if trigger_test_scene(t, &scene) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&scene.world);
	testing.expect_value(t, physics.world_step(&scene.world, 0.01), physics.Status.Ok);
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &scene.world), physics.Status.Ok);
	defer physics.query_context_destroy(&query_context);
	for _ in 0..<8
	{
		state: physics.Overlap_State;
		status: physics.Status;
		state, status = physics.overlap_any_with_context(&query_context, scene.shape, physics.pose());
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, state, physics.Overlap_State.Intersecting);
	}
	events: [2]physics.Trigger_Event;
	written, required: int;
	status: physics.Status;
	written, required, status = physics.trigger_events_drain(&scene.world, events[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, 1);
	testing.expect_value(t, required, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter);
}

@(test)
distance_custom_smooth_penetration_explicit_budget_and_recheck :: proc (t: ^testing.T)
{
	f: Contextual_Task_Fixture;
	if contextual_shape_only(t, &f, small_world_description()) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&f.world);
	testing.expect_value(t, physics.distance_query_reserve(&f.world, {512, 1024, 1536}), physics.Status.Ok);
	settings: physics.Distance_Query_Settings = physics.distance_query_settings_default();
	settings.maximum_iterations = 1;
	result: physics.Shape_Distance_Result;
	status: physics.Status;
	result, status = physics.shape_penetration(&f.world, f.sphere, physics.pose({0, 0.25, 0}), f.custom, physics.pose(), settings);
	testing.expect_value(t, status, physics.Status.No_Convergence);
	testing.expect_value(t, result.geometry.state, physics.Distance_Query_State.Unresolved);
	settings.maximum_iterations = 512;
	for x in ([5]f32{0, 0.005, 0.01, 0.025, 0.04})
	{
		result, status = physics.shape_penetration(&f.world, f.sphere, physics.pose({x, 0.25, 0}), f.custom, physics.pose(), settings);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			continue;
		}
		expected: f64 = 1.5-core_math.sqrt(f64(x)*f64(x)+0.25*0.25);
		testing.expect_value(t, result.geometry.state, physics.Distance_Query_State.Penetrating);
		testing.expect(t, abs(f64(result.geometry.depth)-expected) < 3e-5);
		correction: physics.Shape_Correction_Result;
		correction, status = physics.shape_depenetrate(&f.world, f.sphere, physics.pose({x, 0.25, 0}), f.custom, physics.pose(), settings);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			continue;
		}
		position: math.Vector3 = math.vector3_add({x, 0.25, 0}, correction.translation);
		separation: f64 = core_math.sqrt(f64(position.x)*f64(position.x)+f64(position.y)*f64(position.y)+f64(position.z)*f64(position.z));
		testing.expect(t, separation >= 1.5-1e-5);
	}
}

@(test)
distance_overlap_any_reports_missing_compound_child_route :: proc (t: ^testing.T)
{
	f: Contextual_Task_Fixture;
	if contextual_shape_only(t, &f, small_world_description()) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&f.world);
	children: [1]physics.Compound_Child = {physics.compound_child(f.custom, physics.pose())};
	compound: physics.Shape_Handle;
	status: physics.Status;
	compound, status = physics.shape_import_compound(&f.world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	target: physics.Static_Handle;
	target, status = physics.static_add(&f.world, physics.static_body(compound, physics.pose()), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &f.world), physics.Status.Ok);
	defer physics.query_context_destroy(&query_context);
	state: physics.Overlap_State;
	state, status = physics.overlap_any(&f.world, f.sphere, physics.pose());
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect_value(t, state, physics.Overlap_State.Separated);
	state, status = physics.overlap_any_with_context(&query_context, f.sphere, physics.pose());
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect_value(t, state, physics.Overlap_State.Separated);
	state, status = physics.overlap_any_with_context(&query_context, f.sphere, physics.pose(), {allow_child=query_reject_every_child});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, state, physics.Overlap_State.Separated);
	// the original query/target child ordering must survive the flipped parent route
	testing.expect_value(t, physics.static_remove(&f.world, target, .None), physics.Status.Ok);
	_, status = physics.static_add(&f.world, physics.static_body(f.sphere, physics.pose()), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	state, status = physics.overlap_any_with_context(&query_context, compound, physics.pose());
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect_value(t, state, physics.Overlap_State.Separated);
	if contextual_bind_fixture(t, &f) != .Ok
	{
		return;
	}
	state, status = physics.overlap_any_with_context(&query_context, compound, physics.pose());
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, state, physics.Overlap_State.Intersecting);
}

@(test)
distance_hierarchy_parallel_private_scratch_and_borrowed_owner :: proc(t: ^testing.T)
{
	distance_test_parallel_private_scratch_and_borrowed_owner(t, .Nested);
}
