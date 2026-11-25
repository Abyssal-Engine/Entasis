package public_api_tests

import memory "entasis:memory"

import "core:testing"
import "core:thread"
import "base:runtime"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import cooking "entasis:cooking"

Context_Filter_Trace :: struct
{
	count: int, ids: [16]u32,
}

context_trace_filter :: proc "contextless" (raw: rawptr, collidable: physics.Collidable_Reference) -> bool
{
	trace: ^Context_Filter_Trace = cast(^Context_Filter_Trace)raw;
	if trace.count < len(trace.ids)
	{
		trace.ids[trace.count] = collidable.packed;
	}
	trace.count += 1;
	return true;
}

@(test)
query_context_matches_scalar_capacity_misses_filters_and_batches :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);
	ctx: physics.Query_Context;
	if !testing.expect_value(t, physics.query_context_init(&ctx, &scene.world), physics.Status.Ok)
	{
		return;
	}
	defer physics.query_context_destroy(&ctx);
	ray: physics.Ray = physics.ray({-10, 0, 0}, {1, 0, 0}, 30);
	for y in ([2]f32{0, 100})
	{
		value: physics.Ray = ray;
		value.origin.y = y;
		a: physics.Ray_Hit;
		sa: physics.Status;
		a, sa = physics.ray_cast_closest(&scene.world, value);
		b: physics.Ray_Hit;
		sb: physics.Status;
		b, sb = physics.ray_cast_closest_with_context(&ctx, value);
		testing.expect_value(t, sb, sa);
		testing.expect_value(t, b, a);
	}
	invalid: physics.Ray = ray;
	invalid.maximum_t = -1;
	a: physics.Ray_Hit;
	sa: physics.Status;
	a, sa = physics.ray_cast_closest(&scene.world, invalid);
	b: physics.Ray_Hit;
	sb: physics.Status;
	b, sb = physics.ray_cast_closest_with_context(&ctx, invalid);
	testing.expect_value(t, sb, sa);
	testing.expect_value(t, b, a);
	for capacity in ([3]int{0, 1, 8})
	{
		trace_a, trace_b: Context_Filter_Trace;
		filter_a: physics.Query_Filter = physics.Query_Filter{allow=context_trace_filter, user_context=&trace_a};
		filter_b: physics.Query_Filter = physics.Query_Filter{allow=context_trace_filter, user_context=&trace_b};
		rays_a, rays_b: [8]physics.Ray_Hit;
		na: int;
		ra: physics.Status;
		na, ra = physics.ray_cast_all(&scene.world, ray, rays_a[:capacity], filter_a);
		nb: int;
		rb: physics.Status;
		nb, rb = physics.ray_cast_all_with_context(&ctx, ray, rays_b[:capacity], filter_b);
		testing.expect_value(t, nb, na);
		testing.expect_value(t, rb, ra);
		testing.expect_value(t, trace_b, trace_a);
		for i in 0..<na
		{
			testing.expect_value(t, rays_b[i], rays_a[i]);
		}
		for x in ([2]f32{-5, 0})
		{
			trace_a = {};
			trace_b = {};
			hits_a, hits_b: [8]physics.Sweep_Hit;
			pose: physics.Rigid_Pose = physics.pose({x, 0, 0});
			velocity: physics.Body_Velocity = physics.velocity({1, 0, 0});
			sa_count: int;
			sa_status: physics.Status;
			sa_count, sa_status = physics.sweep_all(&scene.world, scene.sphere_shape, pose, velocity, 20, hits_a[:capacity], filter_a);
			sb_count: int;
			sb_status: physics.Status;
			sb_count, sb_status = physics.sweep_all_with_context(&ctx, scene.sphere_shape, pose, velocity, 20, hits_b[:capacity], filter_b);
			testing.expect_value(t, sb_status, sa_status);
			testing.expect_value(t, sb_count, sa_count);
			testing.expect_value(t, trace_b, trace_a);
			for i in 0..<sa_count
			{
				testing.expect_value(t, hits_b[i], hits_a[i]);
			}
		}
	}
	queries: [8]physics.Query = [8]physics.Query{
		physics.query_ray_any(ray), physics.query_ray_closest(ray),
		physics.query_ray_all(ray, physics.query_output(0, 8)),
		physics.query_sweep_closest(scene.sphere_shape, physics.pose({-5, 0, 0}), physics.velocity({1, 0, 0}), 20),
		physics.query_overlap_all(scene.sphere_shape, physics.pose({0.5, 0, 0}), physics.query_output(0, 8)),
		physics.query_volume_all({min={-2, -2, -2}, max={2, 2, 2}}, physics.query_output(0, 8)),
		physics.query_ray_closest(physics.ray({0, 100, 0}, {1, 0, 0}, 30)), physics.query_ray_closest(invalid),
	};
	results_a, results_b: [8]physics.Query_Result;
	rays_a, rays_b: [8]physics.Ray_Hit;
	overlaps_a, overlaps_b: [8]physics.Overlap_Hit;
	volumes_a, volumes_b: [8]physics.Volume_Hit;
	scratch_a: physics.Query_Scratch = physics.Query_Scratch{ray_hits=rays_a[:], overlap_hits=overlaps_a[:], volume_hits=volumes_a[:]};
	scratch_b: physics.Query_Scratch = physics.Query_Scratch{ray_hits=rays_b[:], overlap_hits=overlaps_b[:], volume_hits=volumes_b[:]};
	status_a: physics.Status = physics.query_batch(&scene.world, queries[:], results_a[:], &scratch_a);
	status_b: physics.Status = physics.query_batch_with_context(&ctx, queries[:], results_b[:], &scratch_b);
	testing.expect_value(t, status_b, status_a);
	for result, i in results_a
	{
		testing.expect_value(t, results_b[i].status, result.status);
		testing.expect_value(t, results_b[i].hit, result.hit);
		testing.expect_value(t, results_b[i].count, result.count);
		if queries[i].kind == .Ray_Closest
		{
			testing.expect_value(t, results_b[i].ray_hit, result.ray_hit);
		}
		if queries[i].kind == .Sweep_Closest
		{
			testing.expect_value(t, results_b[i].sweep_hit, result.sweep_hit);
		}
	}
	testing.expect_value(t, rays_b, rays_a);
	testing.expect_value(t, overlaps_b, overlaps_a);
	testing.expect_value(t, volumes_b, volumes_a);
	pairs: [4]physics.Collision_Query = [4]physics.Collision_Query{
		{shape_a=scene.sphere_shape, shape_b=scene.box_shape, pose_a=physics.pose(), pose_b=physics.pose({0.5, 0, 0})},
		{shape_a=scene.sphere_shape, shape_b=scene.box_shape, pose_a=physics.pose(), pose_b=physics.pose({50, 0, 0})},
		{shape_a=scene.sphere_shape, shape_b=scene.box_shape, pose_a=physics.pose(), pose_b=physics.pose(), speculative_margin=-1},
		{shape_a=scene.sphere_shape, shape_b=scene.box_shape, pose_a=physics.pose(), pose_b=physics.pose({0.25, 0, 0})},
	};
	pair_a, pair_b: [4]physics.Collision_Query_Result;
	testing.expect_value(t, physics.collision_query_batch_with_context(&ctx, pairs[:], pair_b[:]), physics.collision_query_batch(&scene.world, pairs[:], pair_a[:]));
	testing.expect_value(t, pair_b, pair_a);
	testing.expect_value(t, pair_a[0].status, physics.Status.Ok);
	testing.expect_value(t, pair_a[1].status, physics.Status.Not_Found);
	testing.expect_value(t, pair_a[2].status, physics.Status.Invalid_Argument);
	testing.expect_value(t, pair_a[3].status, physics.Status.Ok);
}

@(test)
query_context_lifetime_reservation_and_borrowed_pool_ownership :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);
	ctx, other: physics.Query_Context;
	description: physics.Query_Context_Description = physics.query_context_description_default();
	testing.expect_value(t, physics.query_context_init(&ctx, &scene.world, description, &scene.pool), physics.Status.Invalid_Argument);
	pool: physics.Buffer_Pool;
	if !testing.expect_value(t, physics.buffer_pool_init(&pool, 4096), physics.Status.Ok)
	{
		return;
	}
	defer physics.buffer_pool_destroy(&pool);
	if !testing.expect_value(t, physics.query_context_init(&ctx, &scene.world, description, &pool), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.query_context_init(&other, &scene.world, description, &pool), physics.Status.Invalid_Argument);
	testing.expect_value(t, physics.world_destroy(&scene.world), physics.Status.Invalid_Argument);
	invalid: physics.Query_Context_Description = description;
	invalid.pair_capacity = 0;
	testing.expect_value(t, physics.query_context_reserve(&ctx, invalid), physics.Status.Invalid_Description);
	invalid = description;
	invalid.child_capacity = i32(simulation.COLLISION_MESH_REDUCTION_CHILD_CAPACITY_MAX+1);
	testing.expect_value(t, physics.query_context_reserve(&ctx, invalid), physics.Status.Capacity_Missing);
	description.child_capacity *= 2;
	testing.expect_value(t, physics.query_context_reserve(&ctx, description), physics.Status.Ok);
	testing.expect_value(t, physics.world_clear(&scene.world), physics.Status.Ok);
	hit: physics.Query_Hit_State;
	status: physics.Status;
	hit, status = physics.ray_cast_any_with_context(&ctx, physics.ray({-10, 0, 0}, {1, 0, 0}, 30));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, hit, physics.Query_Hit_State.Miss);
	shape: physics.Shape_Handle;
	shape_status: physics.Status;
	shape, shape_status = physics.shape_add(&scene.world, physics.sphere(1));
	testing.expect_value(t, shape_status, physics.Status.Ok);
	add_status: physics.Status;
	_, add_status = physics.static_add(&scene.world, physics.static_body(shape, physics.pose()), .None);
	testing.expect_value(t, add_status, physics.Status.Ok);
	hit, status = physics.ray_cast_any_with_context(&ctx, physics.ray({-10, 0, 0}, {1, 0, 0}, 30));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, hit, physics.Query_Hit_State.Hit);
	testing.expect_value(t, physics.query_context_destroy(&ctx), physics.Status.Ok);
	testing.expect_value(t, ctx, physics.Query_Context(nil));
	testing.expect(t, pool.state == .Ready);
	testing.expect_value(t, physics.query_context_destroy(&ctx), physics.Status.Disposed);
	buffer: memory.Buffer(u8);
	take_status: memory.Memory_Status;
	buffer, take_status = memory.buffer_pool_take_at_least(&pool, u8, 128);
	testing.expect_value(t, take_status, memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_return(&pool, &buffer), memory.Memory_Status.Ok);
	// each failed growth keeps the original context bound and returns every
	// newly acquired buffer, including partial mesh reduction scratch
	growth_requests: int = context_reservation_failure_case(t, &scene.world, shape, 0);
	for fail_offset: int = 1; fail_offset <= growth_requests; fail_offset += 1
	{
		_ = context_reservation_failure_case(t, &scene.world, shape, fail_offset);
	}
}

context_reservation_failure_case :: proc(t: ^testing.T, world: ^physics.World,
	shape: physics.Shape_Handle, fail_offset: int) -> int
{
	state: allocation_test_tracker;
	pool: physics.Buffer_Pool;
	if !testing.expect_value(t, physics.buffer_pool_init_with_allocator(&pool,
		allocation_test_allocator(&state), 128), physics.Status.Ok)
	{
		return 0;
	}
	ctx: physics.Query_Context;
	description: physics.Query_Context_Description = {3, 17, 8, 2};
	if !testing.expect_value(t, physics.query_context_init(&ctx, world, description, &pool), physics.Status.Ok)
	{
		_ = physics.buffer_pool_destroy(&pool);
		return 0;
	}
	requests: int = state.requests;
	if fail_offset > 0
	{
		state.fail_from = requests+fail_offset;
	}
	description.pair_capacity, description.child_capacity = 128, 4096;
	status: physics.Status = physics.query_context_reserve(&ctx, description);
	growth_requests: int = state.requests-requests;
	if fail_offset == 0
	{
		testing.expect_value(t, status, physics.Status.Ok);
	}
	else
	{
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
	}
	state.fail_from = 0;
	expected, actual: physics.Manifold_Result;
	expected_status, actual_status: physics.Status;
	expected, expected_status = physics.collision_query(world, shape, physics.pose(), shape, physics.pose({0.5, 0, 0}));
	actual, actual_status = physics.collision_query_with_context(&ctx, shape, physics.pose(), shape, physics.pose({0.5, 0, 0}));
	testing.expect_value(t, actual_status, expected_status);
	testing.expect_value(t, actual, expected);
	testing.expect_value(t, physics.query_context_destroy(&ctx), physics.Status.Ok);
	testing.expect_value(t, pool.state, memory.Pool_State.Ready);
	testing.expect_value(t, physics.buffer_pool_destroy(&pool), physics.Status.Ok);
	allocation_test_empty(t, &state);
	return growth_requests;
}

Context_Concurrent_Call :: struct
{
	ctx: physics.Query_Context,
	query_shape, target: physics.Shape_Handle,
	failures: int,
}

context_concurrent_entry :: proc(host: ^thread.Thread)
{
	context = runtime.default_context();
	call: ^Context_Concurrent_Call = cast(^Context_Concurrent_Call)host.data;
	for _ in 0..<32
	{
		ray: physics.Ray_Hit;
		ray_status: physics.Status;
		ray, ray_status = physics.ray_cast_closest_with_context(&call.ctx, physics.ray({0, 4, 0}, {0, -1, 0}, 8));
		if ray_status != .Ok || ray.t < 0 || ray.t > 4
		{
			call.failures += 1;
		}
		sweep: physics.Sweep_Hit;
		sweep_status: physics.Status;
		sweep, sweep_status = physics.sweep_closest_with_context(&call.ctx, call.query_shape, physics.pose({0, 4, 0}), physics.velocity({0, -5, 0}), 1);
		if sweep_status != .Ok || sweep.sweep.t1 < 0 || sweep.sweep.t1 > 1
		{
			call.failures += 1;
		}
		overlaps: [8]physics.Overlap_Hit;
		count: int;
		overlap_status: physics.Status;
		count, overlap_status = physics.overlap_all_with_context(&call.ctx, call.query_shape, physics.pose({0, 0.25, 0}), overlaps[:]);
		if overlap_status != .Ok || count != 1
		{
			call.failures += 1;
		}
		presence: physics.Overlap_State;
		presence_status: physics.Status;
		presence, presence_status = physics.overlap_any_with_context(&call.ctx, call.query_shape, physics.pose({0, 0.25, 0}));
		if presence_status != .Ok || presence != .Intersecting
		{
			call.failures += 1;
		}
		collision_status: physics.Status;
		_, collision_status = physics.collision_query_with_context(&call.ctx, call.query_shape, physics.pose({0, 0.25, 0}), call.target, physics.pose());
		if collision_status != .Ok
		{
			call.failures += 1;
		}
	}
}

@(test)
query_context_concurrent_convex_compound_mesh_and_native_custom_routes :: proc(t: ^testing.T)
{
	for route in 0..<4
	{
		world: physics.World;
		description: physics.World_Description = small_world_description();
		description.gravity = {};
		if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
		{
			return;
		}
		query_shape: physics.Shape_Handle;
		status: physics.Status;
		query_shape, status = physics.shape_add(&world, physics.sphere(0.5));
		testing.expect_value(t, status, physics.Status.Ok);
		target: physics.Shape_Handle;
		switch route
		{
			case 0: target, status = physics.shape_add(&world, physics.sphere(1));
			case 1:
			child: physics.Shape_Handle;
			child_status: physics.Status;
			child, child_status = physics.shape_add(&world, physics.sphere(0.7));
			testing.expect_value(t, child_status, physics.Status.Ok);
			children: [2]physics.Compound_Child = [2]physics.Compound_Child{physics.compound_child(child, physics.pose({-0.4, 0, 0})), physics.compound_child(child, physics.pose({0.4, 0, 0}))};
			target, status = physics.shape_import_compound(&world, children[:]);
			case 2:
			cook: cooking.Cooking_Context;
			testing.expect_value(t, cooking.cooking_context_init(&cook), physics.Status.Ok);
			triangles: [2]physics.Triangle = [2]physics.Triangle{physics.triangle({-2, 0, -2}, {2, 0, -2}, {2, 0, 2}), physics.triangle({-2, 0, -2}, {2, 0, 2}, {-2, 0, 2})};
			mesh: cooking.Cooked_Mesh;
			cook_status: physics.Status;
			mesh, cook_status = cooking.cook_mesh(&cook, triangles[:]);
			testing.expect_value(t, cook_status, physics.Status.Ok);
			target, status = cooking.cooked_mesh_import(&world, &mesh);
			testing.expect_value(t, cooking.cooked_mesh_destroy(&mesh), physics.Status.Ok);
			testing.expect_value(t, cooking.cooking_context_destroy(&cook), physics.Status.Ok);
			case 3:
			type_id: physics.Shape_Type_ID;
			registration_status: physics.Status;
			type_id, registration_status = register_custom_sphere(t, &world);
			if registration_status != .Ok
			{
				_ = physics.world_destroy(&world);
				return;
			}
			value: Custom_Sphere = Custom_Sphere{radius=1};
			target, status = physics.custom_shape_add(&world, type_id, &value);
		}
		testing.expect_value(t, status, physics.Status.Ok);
		_, status = physics.static_add(&world, physics.static_body(target, physics.pose()), .None);
		testing.expect_value(t, status, physics.Status.Ok);
		calls: [4]Context_Concurrent_Call;
		hosts: [4]^thread.Thread;
		for &call, i in calls
		{
			call.query_shape = query_shape;
			call.target = target;
			testing.expect_value(t, physics.query_context_init(&call.ctx, &world), physics.Status.Ok);
			hosts[i] = thread.create(context_concurrent_entry);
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
			testing.expect_value(t, physics.query_context_destroy(&call.ctx), physics.Status.Ok);
		}
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	}
}

@(test)
query_context_equal_and_smaller_reservations_preserve_borrowed_pool_storage :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);
	for scope in ([2]memory.Allocation_Scope{.Legacy, .All_Owned})
	{
		pool: physics.Buffer_Pool;
		status: memory.Memory_Status = memory.buffer_pool_initialize_internal(&pool, 16384, 16, runtime.heap_allocator(), scope);
		if !testing.expect_value(t, status, memory.Memory_Status.Ok)
		{
			return;
		}
		ctx: physics.Query_Context;
		description: physics.Query_Context_Description = physics.query_context_description_default();
		if !testing.expect_value(t, physics.query_context_init(&ctx, &scene.world, description, &pool), physics.Status.Ok)
		{
			_ = physics.buffer_pool_destroy(&pool);
			return;
		}
		snapshot: [memory.BUFFER_POOL_POWER_COUNT]memory.Power_Pool = pool.pools;
		smaller: physics.Query_Context_Description = description;
		smaller.pair_capacity = 1;
		smaller.child_capacity = 1;
		smaller.traversal_maximum_power = 8;
		smaller.traversal_slots_per_power = 1;
		for _ in 0..<4
		{
			testing.expect_value(t, physics.query_context_reserve(&ctx, smaller), physics.Status.Ok);
			testing.expect_value(t, physics.query_context_reserve(&ctx, description), physics.Status.Ok);
		}
		// no new slots, returned slots, blocks or metadata arrays on either path
		testing.expect_value(t, pool.pools, snapshot);
		testing.expect_value(t, physics.query_context_destroy(&ctx), physics.Status.Ok);
		testing.expect_value(t, pool.state, memory.Pool_State.Ready);
		testing.expect_value(t, physics.buffer_pool_destroy(&pool), physics.Status.Ok);
	}
}

@(test)
query_context_reuses_rounded_capacity_without_allocation :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);
	state: allocation_test_tracker;
	pool: physics.Buffer_Pool;
	if !testing.expect_value(t, physics.buffer_pool_init_with_allocator(&pool, allocation_test_allocator(&state), 16384), physics.Status.Ok)
	{
		return;
	}
	ctx: physics.Query_Context;
	description: physics.Query_Context_Description = physics.Query_Context_Description{3, 17, 8, 2};
	if !testing.expect_value(t, physics.query_context_init(&ctx, &scene.world, description, &pool), physics.Status.Ok)
	{
		_ = physics.buffer_pool_destroy(&pool);
		return;
	}
	requests: int;
	bytes: int;
	requests, bytes = state.requests, state.live_bytes;
	state.fail_from = requests + 1;
	// both requests fit the rounded backing allocations, but exceed the original
	// logical hints. this must rebind in place instead of acquiring a new group
	description.pair_capacity = 4;
	description.child_capacity = 18;
	testing.expect_value(t, physics.query_context_reserve(&ctx, description), physics.Status.Ok);
	testing.expect_value(t, state.requests, requests);
	testing.expect_value(t, state.live_bytes, bytes);
	expected: physics.Manifold_Result;
	expected_status: physics.Status;
	expected, expected_status = physics.collision_query(&scene.world, scene.sphere_shape, physics.pose(), scene.box_shape, physics.pose({0.5, 0, 0}));
	actual: physics.Manifold_Result;
	actual_status: physics.Status;
	actual, actual_status = physics.collision_query_with_context(&ctx, scene.sphere_shape, physics.pose(), scene.box_shape, physics.pose({0.5, 0, 0}));
	testing.expect_value(t, actual_status, expected_status);
	testing.expect_value(t, actual, expected);
	testing.expect_value(t, physics.query_context_destroy(&ctx), physics.Status.Ok);
	testing.expect_value(t, physics.buffer_pool_destroy(&pool), physics.Status.Ok);
	testing.expect_value(t, state.requests, requests);
	allocation_test_empty(t, &state);
}

Collision_Batch_Trace :: struct
{
	results, expected: []physics.Collision_Query_Result,
	calls, prefix: int,
	validation: physics.Status,
}

collision_batch_barrier :: proc "contextless" (
	user_context: rawptr, a, b: rawptr, pose_a, pose_b: simulation.Rigid_Pose,
	margin: f32, registry: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, physics.Status)
{
	trace: ^Collision_Batch_Trace = (^Collision_Batch_Trace)(user_context);
	trace.calls += 1;
	if len(trace.results) > 0
	{
		for index in 0..<trace.prefix
		{
			if trace.results[index] != trace.expected[index]
			{
				trace.validation = .Invalid_Description;
			}
		}
	}
	trace.prefix = 17 if trace.calls == 1 else 28;
	if pose_a.position.y == 11
	{
		return {}, .Invalid_Description;
	}
	return simulation.sphere_box_test(a, b, pose_a, pose_b, margin, registry);
}

collision_batch_override_box :: proc "contextless" (
	a, b: rawptr, pose_a, pose_b: simulation.Rigid_Pose, margin: f32, registry: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, physics.Status)
{
	manifold: simulation.Convex_Contact_Manifold;
	status: physics.Status;
	manifold, status = simulation.box_pair_test(a, b, pose_a, pose_b, margin, registry);
	for index in 0..<int(manifold.count)
	{
		manifold.contacts[index].feature_id = 7654;
	}
	return manifold, status;
}

collision_batch_contextual_box :: proc "contextless" (
	user_context: rawptr, a, b: rawptr, pose_a, pose_b: simulation.Rigid_Pose,
	margin: f32, registry: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, physics.Status)
{
	trace: ^Collision_Batch_Trace = (^Collision_Batch_Trace)(user_context);
	trace.calls += 1;
	return collision_batch_override_box(a, b, pose_a, pose_b, margin, registry);
}

@(test)
collision_batch_native_runs_preserve_barriers_errors_and_tails :: proc(t: ^testing.T)
{
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer physics.world_destroy(&world);
	box_a, box_b, sphere: physics.Shape_Handle;
	status: physics.Status;
	box_a, status = physics.shape_add(&world, physics.box(2, 3, 4));
	testing.expect_value(t, status, physics.Status.Ok);
	box_b, status = physics.shape_add(&world, physics.box(1, 2, 3));
	testing.expect_value(t, status, physics.Status.Ok);
	sphere, status = physics.shape_add(&world, physics.sphere(1));
	testing.expect_value(t, status, physics.Status.Ok);
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &world), physics.Status.Ok);
	defer physics.query_context_destroy(&query_context);
	queries: [41]physics.Collision_Query;
	expected, actual: [41]physics.Collision_Query_Result;
	for &query, index in queries
	{
		query = {shape_a=box_a, shape_b=box_b, pose_a=physics.pose(), pose_b=physics.pose()};
		switch index%8
		{
		case 0:
			query.pose_b.position.x = 0.5;
		case 1:
			query.pose_b.position.x = 3;
		case 2:
			query.pose_b.position.x = 1.5;
		case 3:
			query.pose_b.position.x = 1.75;
			query.speculative_margin = 0.25;
		case 4:
			query.pose_a = physics.pose({1048576, -1048576, 1048576});
			query.pose_b = physics.pose({1048577, -1048576, 1048576});
		case 5:
			query.pose_b.orientation = {0, 0.38268343, 0, 0.9238795};
		case 6:
			query.pose_b.position = {1.2, 1.7, 2.5};
		case 7:
			query.pose_b.position = {0, 0, 0};
		}
		if index%2 == 1
		{
			query.shape_a, query.shape_b = query.shape_b, query.shape_a;
			query.pose_a, query.pose_b = query.pose_b, query.pose_a;
		}
	}
	for count in ([13]int{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 31, 32, 33})
	{
		for index in 0..<count
		{
			expected[index].manifold, expected[index].status = physics.collision_query(&world,
				queries[index].shape_a, queries[index].pose_a, queries[index].shape_b,
				queries[index].pose_b, queries[index].speculative_margin);
			expected[index].hit = expected[index].status == .Ok;
		}
		for route in 0..<2
		{
			actual = {};
			status = physics.collision_query_batch(&world, queries[:count], actual[:count]) if route == 0 else
				physics.collision_query_batch_with_context(&query_context, queries[:count], actual[:count]);
			testing.expect_value(t, status, physics.Status.Ok);
			for index in 0..<count
			{
				testing.expect_value(t, actual[index], expected[index]);
			}
		}
	}
	// the contextual sphere-box item observes every preceding published result
	simulation_value: ^physics.Simulation;
	simulation_value, status = physics.world_borrow_simulation(&world);
	testing.expect_value(t, status, physics.Status.Ok);
	registry: ^simulation.Shape_Registry = simulation.simulation_shape_registry(simulation_value);
	task: ^simulation.Collision_Task;
	task, _, status = simulation.collision_task_registry_lookup(&simulation_value.collision_tasks, int(physics.SHAPE_TYPE_SPHERE), int(physics.SHAPE_TYPE_BOX));
	testing.expect_value(t, status, physics.Status.Ok);
	saved_task: simulation.Collision_Task = task^;
	trace: Collision_Batch_Trace = {prefix=7};
	binding: simulation.Contextual_Collision_Task_Binding = {user_context=&trace, test=collision_batch_barrier};
	task.dispatch = .Contextual;
	task.contextual = &binding;
	defer task^ = saved_task;
	queries[7] = {shape_a=sphere, shape_b=box_a, pose_a=physics.pose(), pose_b=physics.pose({0.5, 0, 0})};
	queries[17] = queries[7];
	queries[17].pose_a.position.y = 11;
	queries[25].speculative_margin = -1;
	queries[26].shape_a = {};
	queries[27].shape_b = {};
	queries[28] = queries[7];
	for index in 0..<len(queries)
	{
		expected[index].manifold, expected[index].status = physics.collision_query(&world,
			queries[index].shape_a, queries[index].pose_a, queries[index].shape_b,
			queries[index].pose_b, queries[index].speculative_margin);
		expected[index].hit = expected[index].status == .Ok;
	}
	for route in 0..<2
	{
		for &result in actual
		{
			result = {status=.Disposed};
		}
		trace.calls, trace.validation, trace.prefix = 0, .Ok, 7;
		trace.results, trace.expected = actual[:], expected[:];
		status = physics.collision_query_batch(&world, queries[:], actual[:]) if route == 0 else
			physics.collision_query_batch_with_context(&query_context, queries[:], actual[:]);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, trace.calls, 3);
		testing.expect_value(t, trace.validation, physics.Status.Ok);
		for index in 0..<len(queries)
		{
			testing.expect_value(t, actual[index], expected[index]);
		}
	}
	trace.results = nil;
	// advanced registered overrides and flipped routes retain their scalar owner
	box_task: ^simulation.Collision_Task;
	reference: simulation.Collision_Task_Reference;
	box_task, reference, status = simulation.collision_task_registry_lookup(&simulation_value.collision_tasks, int(physics.SHAPE_TYPE_BOX), int(physics.SHAPE_TYPE_BOX));
	testing.expect_value(t, status, physics.Status.Ok);
	original_box_task: simulation.Collision_Task = box_task^;
	defer box_task^ = original_box_task;
	box_binding: simulation.Contextual_Collision_Task_Binding = {user_context=&trace, test=collision_batch_contextual_box};
	for mode in 0..<4
	{
		box_task^ = original_box_task;
		if mode == 0
		{
			box_task.convex_test = collision_batch_override_box;
		}
		if mode == 1
		{
			registry.batches[physics.SHAPE_TYPE_BOX].metadata.bounds = simulation.sphere_bounds_proc;
		}
		matrix_index: int = simulation.collision_task_matrix_index(int(physics.SHAPE_TYPE_BOX), int(physics.SHAPE_TYPE_BOX));
		if mode == 2
		{
			simulation_value.collision_tasks.routes[matrix_index].order = .Flipped;
		}
		if mode == 3
		{
			box_task.dispatch = .Contextual;
			box_task.contextual = &box_binding;
		}
		for index in 0..<7
		{
			expected[index].manifold, expected[index].status = physics.collision_query(&world,
				queries[index].shape_a, queries[index].pose_a, queries[index].shape_b,
				queries[index].pose_b, queries[index].speculative_margin);
			expected[index].hit = expected[index].status == .Ok;
		}
		for route in 0..<2
		{
			trace.calls = 0;
			status = physics.collision_query_batch(&world, queries[:7], actual[:7]) if route == 0 else
				physics.collision_query_batch_with_context(&query_context, queries[:7], actual[:7]);
			testing.expect_value(t, status, physics.Status.Ok);
			if mode == 3
			{
				testing.expect_value(t, trace.calls, 7);
			}
			for index in 0..<7
			{
				testing.expect_value(t, actual[index], expected[index]);
			}
		}
		registry.batches[physics.SHAPE_TYPE_BOX].metadata.bounds = simulation.box_bounds_proc;
		simulation_value.collision_tasks.routes[matrix_index] = reference;
	}
	box_task^ = original_box_task;
	raw_box: rawptr;
	raw_box, _, status = simulation.shape_registry_resolve(registry, box_a);
	testing.expect_value(t, status, physics.Status.Ok);
	stored_box: simulation.Box = (^simulation.Box)(raw_box)^;
	(^simulation.Box)(raw_box).half_width = -1;
	expected[0].manifold, expected[0].status = physics.collision_query(&world, queries[0].shape_a, queries[0].pose_a, queries[0].shape_b, queries[0].pose_b);
	expected[0].hit = expected[0].status == .Ok;
	for route in 0..<2
	{
		status = physics.collision_query_batch(&world, queries[:1], actual[:1]) if route == 0 else
			physics.collision_query_batch_with_context(&query_context, queries[:1], actual[:1]);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, actual[0], expected[0]);
	}
	(^simulation.Box)(raw_box)^ = stored_box;

	testing.expect_value(t, physics.collision_query_batch(&world, queries[:2], actual[:1]), physics.Status.Invalid_Argument);
	testing.expect_value(t, physics.collision_query_batch_with_context(&query_context, queries[:2], actual[:1]), physics.Status.Invalid_Argument);
}
