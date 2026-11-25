package public_api_tests

import math "entasis:math"
import memory "entasis:memory"

import "core:testing"
import "core:thread"
import "base:runtime"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

query_allow_only_static :: proc "contextless" (
	_user_context: rawptr,
	collidable: physics.Collidable_Reference,
) -> bool
{
	return physics.collidable_mobility(collidable) == .Static;
}

query_reject_every_child :: proc "contextless" (
	_user_context: rawptr,
	_collidable: physics.Collidable_Reference,
	_child_index: i32,
) -> bool
{
	return false;
}

Query_Primitive_Filter_State :: struct
{
	target: physics.Collidable_Reference,
	accepted_child: i32,
	targets, children, errors: int,
}

query_primitive_target_filter :: proc "contextless" (user: rawptr, target: physics.Collidable_Reference) -> bool
{
	state: ^Query_Primitive_Filter_State = (^Query_Primitive_Filter_State)(user);
	state.targets += 1;
	if target != state.target
	{
		state.errors += 1;
	}
	return true;
}

query_primitive_child_filter :: proc "contextless" (user: rawptr, target: physics.Collidable_Reference, child: i32) -> bool
{
	state: ^Query_Primitive_Filter_State = (^Query_Primitive_Filter_State)(user);
	state.children += 1;
	if target != state.target || child != 0 || state.targets != state.children
	{
		state.errors += 1;
	}
	return child == state.accepted_child;
}

query_primitive_sweep_filter :: proc "contextless" (user: rawptr, pair, child_a, child_b: i32) -> simulation.Collision_Testing_State
{
	state: ^Query_Primitive_Filter_State = (^Query_Primitive_Filter_State)(user);
	state.children += 1;
	if pair != 0 || child_a != 0 || child_b != 0
	{
		state.errors += 1;
	}
	return .Allow if state.accepted_child == 0 else .Reject;
}

Query_Test_Scene :: struct
{
	world:          physics.World,
	pool:           memory.Buffer_Pool,
	sphere_shape:   physics.Shape_Handle,
	box_shape:      physics.Shape_Handle,
	dynamic_body:   physics.Body_Handle,
	kinematic_body: physics.Body_Handle,
	static_body:    physics.Static_Handle,
}

query_test_scene_init :: proc(
	t: ^testing.T,
	scene: ^Query_Test_Scene,
	worker_count: int = 1,
) -> bool
{
	if !testing.expect_value(
		t, memory.buffer_pool_initialize(&scene.pool, 4096, 4), memory.Memory_Status.Ok,
	)
	{
		return false;
	}
	description := small_world_description();
	description.threading.worker_count = i32(worker_count);
	description.capacity.bodies = 8;
	description.capacity.statics = 8;
	description.capacity.shapes_per_type = 8;
	description.capacity.broad_phase_candidates = 32;
	description.capacity.pairs = 32;
	description.capacity.pending_pairs_per_worker = 16;
	if !testing.expect_value(
		t, physics.world_init_with_pool(&scene.world, description, &scene.pool), physics.Status.Ok,
	)
	{
		_ = memory.buffer_pool_dispose(&scene.pool);
		return false;
	}

	sphere_value := physics.sphere(1);
	box_value := physics.box(2, 2, 2);
	status: physics.Status;
	scene.sphere_shape, status = physics.shape_add(&scene.world, sphere_value);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return false;
	}
	scene.box_shape, status = physics.shape_add(&scene.world, box_value);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return false;
	}
	inertia, inertia_status := physics.shape_inertia(sphere_value, 1);
	if !testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return false;
	}

	scene.dynamic_body, status = physics.body_add(
		&scene.world,
		physics.body_dynamic(
		scene.sphere_shape,
		inertia,
		physics.pose({0, 0, 0}),
		{},
		physics.body_activity(-1, 255),
	),
	);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return false;
	}
	scene.kinematic_body, status = physics.body_add(
		&scene.world,
		physics.body_kinematic(
		scene.sphere_shape,
		physics.pose({8, 0, 0}),
		{},
		physics.body_activity(-1, 255),
	),
	);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return false;
	}
	scene.static_body, status = physics.static_add(
		&scene.world,
		physics.static_body(scene.box_shape, physics.pose({5, 0, 0})),
		.None,
	);
	return testing.expect_value(t, status, physics.Status.Ok);
}

query_test_scene_destroy :: proc(scene: ^Query_Test_Scene)
{
	_ = physics.world_destroy(&scene.world);
	_ = memory.buffer_pool_dispose(&scene.pool);
}

@(test)
ray_any_closest_all_and_filters_match_advanced_collector :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);

	ray_value := physics.ray({-10, 0, 0}, {1, 0, 0}, 30);
	any_hit, any_status := physics.ray_cast_any(&scene.world, ray_value);
	testing.expect_value(t, any_status, physics.Status.Ok);
	testing.expect(t, any_hit);

	closest, closest_status := physics.ray_cast_closest(&scene.world, ray_value);
	if !testing.expect_value(t, closest_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.collidable_mobility(closest.collidable), physics.Body_Mobility.Dynamic);
	testing.expect_value(t, closest.t, f32(9));
	body_handle, body_status := physics.collidable_body_handle(closest.collidable);
	testing.expect_value(t, body_status, physics.Status.Ok);
	testing.expect_value(t, body_handle, scene.dynamic_body);

	advanced_hits: [1]physics.Ray_Query_Hit;
	advanced_collector: physics.Ray_Query_Collector;
	advanced_storage := memory.Buffer(physics.Ray_Query_Hit){
		memory=&advanced_hits[0], length=1, id=memory.BUFFER_CALLER_OWNED_ID,
	};
	testing.expect_value(
		t, simulation.ray_query_collector_initialize(
		&advanced_collector, advanced_storage, .Earliest,
	),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, physics.ray_query(&scene.world, ray_value, &advanced_collector, &scene.pool),
		physics.Status.Ok,
	);
	testing.expect_value(t, advanced_collector.count, 1);
	testing.expect_value(t, closest.t, advanced_hits[0].t);
	testing.expect_value(t, closest.location, advanced_hits[0].location);
	testing.expect_value(t, closest.normal, advanced_hits[0].normal);
	testing.expect_value(t, closest.collidable.packed, u32(advanced_hits[0].target_id));

	hits: [8]physics.Ray_Hit;
	count, all_status := physics.ray_cast_all(&scene.world, ray_value, hits[:]);
	if !testing.expect_value(t, all_status, physics.Status.Ok)
	{
		return;
	}
	if !testing.expect_value(t, count, 3)
	{
		return;
	}
	found_dynamic, found_kinematic, found_static := false, false, false;
	for hit in hits[:count]
	{
		switch physics.collidable_mobility(hit.collidable)
		{
			case .Dynamic:
				handle, status := physics.collidable_body_handle(hit.collidable);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, handle, scene.dynamic_body);
				testing.expect_value(t, hit.t, f32(9));
				found_dynamic = true;
			case .Kinematic:
				handle, status := physics.collidable_body_handle(hit.collidable);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, handle, scene.kinematic_body);
				testing.expect_value(t, hit.t, f32(17));
				found_kinematic = true;
			case .Static:
				handle, status := physics.collidable_static_handle(hit.collidable);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, handle, scene.static_body);
				testing.expect_value(t, hit.t, f32(14));
				found_static = true;
		}
	}
	testing.expect(t, found_dynamic && found_kinematic && found_static);

	static_filter := physics.query_filter_mobility(physics.COLLIDABLE_STATIC);
	static_closest, static_status := physics.ray_cast_closest(
		&scene.world, ray_value, static_filter,
	);
	if !testing.expect_value(t, static_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.collidable_mobility(static_closest.collidable), physics.Body_Mobility.Static);
	static_handle, static_handle_status := physics.collidable_static_handle(static_closest.collidable);
	testing.expect_value(t, static_handle_status, physics.Status.Ok);
	testing.expect_value(t, static_handle, scene.static_body);

	body_filter := physics.query_filter_mobility(physics.COLLIDABLE_BODIES);
	body_count, body_query_status := physics.ray_cast_all(
		&scene.world, ray_value, hits[:], body_filter,
	);
	testing.expect_value(t, body_query_status, physics.Status.Ok);
	testing.expect_value(t, body_count, 2);
	for index in 0 ..< body_count
	{
		testing.expect(t, physics.collidable_mobility(hits[index].collidable) != .Static);
	}
}

@(test)
query_callbacks_filter_targets_and_children_without_allocation :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);

	ray_value := physics.ray({-10, 0, 0}, {1, 0, 0}, 30);
	hits: [8]physics.Ray_Hit;
	static_count, static_status := physics.ray_cast_all(
		&scene.world,
		ray_value,
		hits[:],
		{allow=query_allow_only_static},
	);
	if !testing.expect_value(t, static_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, static_count, 1);
	testing.expect_value(
		t, physics.collidable_mobility(hits[0].collidable), physics.Body_Mobility.Static,
	);

	child_count, child_status := physics.ray_cast_all(
		&scene.world,
		ray_value,
		hits[:],
		{allow_child=query_reject_every_child},
	);
	testing.expect_value(t, child_status, physics.Status.Ok);
	testing.expect_value(t, child_count, 0);
	query_context: physics.Query_Context;
	testing.expect_value(t, physics.query_context_init(&query_context, &scene.world), physics.Status.Ok);
	defer physics.query_context_destroy(&query_context);
	reference: physics.Collidable_Reference;
	reference, _ = physics.static_collidable_reference(&scene.world, scene.static_body);
	overlaps: [8]physics.Overlap_Hit;
	for accepted in ([2]i32{-1, 0})
	{
		for route in 0..<2
		{
			state: Query_Primitive_Filter_State = {target=reference, accepted_child=accepted};
			filter: physics.Query_Filter = {include=physics.COLLIDABLE_STATIC,
				allow=query_primitive_target_filter, allow_child=query_primitive_child_filter, user_context=&state};
			count: int;
			status: physics.Status;
			if route == 0
			{
				count, status = physics.overlap_all(&scene.world, scene.sphere_shape, physics.pose({5, 0, 0}), overlaps[:], filter);
			}
			else
			{
				count, status = physics.overlap_all_with_context(&query_context, scene.sphere_shape, physics.pose({5, 0, 0}), overlaps[:], filter);
			}
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, count, int(accepted+1));
			testing.expect_value(t, state.targets, 1);
			testing.expect_value(t, state.children, 1);
			testing.expect_value(t, state.errors, 0);
		}
	}
}

@(test)
all_hit_contents_match_the_low_level_collector_without_order_contract :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);

	ray_value := physics.ray({-10, 0, 0}, {1, 0, 0}, 30);
	facade_hits: [8]physics.Ray_Hit;
	facade_count, facade_status := physics.ray_cast_all(
		&scene.world, ray_value, facade_hits[:],
	);
	if !testing.expect_value(t, facade_status, physics.Status.Ok)
	{
		return;
	}

	advanced_hits: [8]physics.Ray_Query_Hit;
	advanced_storage := memory.Buffer(physics.Ray_Query_Hit){
		memory=&advanced_hits[0],
		length=i32(len(advanced_hits)),
		id=memory.BUFFER_CALLER_OWNED_ID,
	};
	advanced_collector: physics.Ray_Query_Collector;
	if !testing.expect_value(
		t,
		simulation.ray_query_collector_initialize(
		&advanced_collector, advanced_storage, .All,
	),
		simulation.Physics_Status.Ok,
	)
	{
		return;
	}
	if !testing.expect_value(
		t,
		physics.ray_query(&scene.world, ray_value, &advanced_collector, &scene.pool),
		physics.Status.Ok,
	)
	{
		return;
	}
	advanced_count := int(advanced_collector.count);
	if !testing.expect_value(t, facade_count, advanced_count)
	{
		return;
	}

	matched: [len(advanced_hits)]bool;
	for facade_hit in facade_hits[:facade_count]
	{
		found := false;
		for advanced_hit, advanced_index in advanced_hits[:advanced_count]
		{
			if matched[advanced_index]
			{
				continue;
			}
			if facade_hit.t != advanced_hit.t ||
				facade_hit.location != advanced_hit.location ||
				facade_hit.normal != advanced_hit.normal ||
				facade_hit.collidable.packed != u32(advanced_hit.target_id) ||
				facade_hit.child_index != advanced_hit.child_index ||
				facade_hit.ray_id != advanced_hit.ray_id
			{
				continue;
			}
			matched[advanced_index] = true;
			found = true;
			break;
		}
		testing.expect(t, found);
	}
}

query_all_hit_semantic_mask :: proc(
	t: ^testing.T,
	scene: ^Query_Test_Scene,
	hits: []physics.Ray_Hit,
) -> u8
{
	mask: u8;
	for hit in hits
	{
		switch physics.collidable_mobility(hit.collidable)
		{
			case .Dynamic:
				handle, status := physics.collidable_body_handle(hit.collidable);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, handle, scene.dynamic_body);
				testing.expect_value(t, hit.t, f32(9));
				mask |= 1 << 0;
			case .Static:
				handle, status := physics.collidable_static_handle(hit.collidable);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, handle, scene.static_body);
				testing.expect_value(t, hit.t, f32(14));
				mask |= 1 << 1;
			case .Kinematic:
				handle, status := physics.collidable_body_handle(hit.collidable);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, handle, scene.kinematic_body);
				testing.expect_value(t, hit.t, f32(17));
				mask |= 1 << 2;
		}
	}
	return mask;
}

@(test)
all_hit_contents_match_across_world_worker_counts_as_sets :: proc(t: ^testing.T)
{
	one_worker: Query_Test_Scene;
	if !query_test_scene_init(t, &one_worker, 1)
	{
		return;
	}
	defer query_test_scene_destroy(&one_worker);
	two_workers: Query_Test_Scene;
	if !query_test_scene_init(t, &two_workers, 2)
	{
		return;
	}
	defer query_test_scene_destroy(&two_workers);

	ray_value := physics.ray({-10, 0, 0}, {1, 0, 0}, 30);
	one_hits: [8]physics.Ray_Hit;
	two_hits: [8]physics.Ray_Hit;
	one_count, one_status := physics.ray_cast_all(&one_worker.world, ray_value, one_hits[:]);
	two_count, two_status := physics.ray_cast_all(&two_workers.world, ray_value, two_hits[:]);
	if !testing.expect_value(t, one_status, physics.Status.Ok) ||
		!testing.expect_value(t, two_status, physics.Status.Ok) ||
		!testing.expect_value(t, one_count, 3) ||
		!testing.expect_value(t, two_count, one_count)
	{
		return;
	}
	expected := u8(0b111);
	testing.expect_value(
		t, query_all_hit_semantic_mask(t, &one_worker, one_hits[:one_count]), expected,
	);
	testing.expect_value(
		t, query_all_hit_semantic_mask(t, &two_workers, two_hits[:two_count]), expected,
	);
}

@(test)
caller_owned_all_hit_buffers_report_capacity :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);

	ray_value := physics.ray({-10, 0, 0}, {1, 0, 0}, 30);
	tiny: [1]physics.Ray_Hit;
	count, status := physics.ray_cast_all(&scene.world, ray_value, tiny[:]);
	testing.expect_value(t, count, 1);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);

	empty_count, empty_status := physics.ray_cast_all(
		&scene.world, ray_value, []physics.Ray_Hit{},
	);
	testing.expect_value(t, empty_count, 0);
	testing.expect_value(t, empty_status, physics.Status.Capacity_Missing);
}

@(test)
sweep_overlap_and_volume_helpers_use_registered_shapes_and_filters :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);

	sweep_hit, sweep_status := physics.sweep_closest(
		&scene.world,
		scene.sphere_shape,
		physics.pose({-5, 0, 0}),
		physics.velocity({1, 0, 0}),
		20,
	);
	if !testing.expect_value(t, sweep_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.collidable_mobility(sweep_hit.collidable), physics.Body_Mobility.Dynamic);
	testing.expect(t, sweep_hit.sweep.t1 >= 0);
	testing.expect(t, sweep_hit.sweep.t1 <= 5);
	reference: physics.Collidable_Reference;
	reference, _ = physics.static_collidable_reference(&scene.world, scene.static_body);
	simulation_value: ^simulation.Simulation;
	simulation_value, _ = physics.world_borrow_simulation(&scene.world);
	for angle in ([2]f32{0, 0.25})
	{
		box_pose: physics.Rigid_Pose = physics.pose({5, 0, 0});
		box_pose.orientation = math.quaternion_from_axis_angle({0, 0, 1}, angle);
		testing.expect_value(t, physics.static_set_pose(&scene.world, scene.static_body, box_pose), physics.Status.Ok);
		for accepted in ([2]i32{-1, 0})
		{
			state: Query_Primitive_Filter_State = {target=reference, accepted_child=accepted};
			pose: physics.Rigid_Pose = physics.pose({0, 0, 0});
			pose.orientation = math.quaternion_from_axis_angle({0, 0, 1}, angle);
			hit: physics.Sweep_Hit;
			status: physics.Status;
			hit, status = physics.sweep_closest(&scene.world, scene.sphere_shape, pose, physics.velocity({1, 0, 0}), 10,
				{include=physics.COLLIDABLE_STATIC, allow=query_primitive_target_filter,
				allow_child=query_primitive_child_filter, user_context=&state});
			testing.expect_value(t, status, physics.Status.Ok if accepted == 0 else physics.Status.Not_Found);
			if accepted == 0
			{
				testing.expect_value(t, hit.sweep.state, simulation.Sweep_Hit_State.Hit);
				testing.expect_value(t, hit.collidable, reference);
			}
			else
			{
				testing.expect_value(t, hit.sweep.state, simulation.Sweep_Hit_State.Miss);
			}
			testing.expect_value(t, state.targets, 1);
			testing.expect_value(t, state.children, 1);
			testing.expect_value(t, state.errors, 0);
			for order in 0..<2
			{
				state = {accepted_child=accepted};
				shapes: [2]simulation.Typed_Index = {scene.sphere_shape, scene.box_shape};
				poses: [2]simulation.Rigid_Pose = {pose, box_pose};
				velocities: [2]simulation.Body_Velocity = {{linear={1, 0, 0}}, {}};
				result: simulation.Sweep_Result;
				result, status = simulation.sweep_task_registry_test(&simulation_value.sweep_tasks,
					shapes[order], shapes[1-order], poses[order], poses[1-order], velocities[order], velocities[1-order],
					10, 1e-5, 1e-5, 64, &simulation_value.shapes, &simulation_value.collision_tasks,
					query_primitive_sweep_filter, &state, &scene.pool);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, state.children, 1);
				testing.expect_value(t, state.errors, 0);
				if accepted == -1
				{
					testing.expect_value(t, result.state, simulation.Sweep_Hit_State.Miss);
					testing.expect_value(t, result.t0, f32(10));
					testing.expect_value(t, result.t1, f32(10));
					testing.expect_value(t, result.child_a, i32(-1));
					testing.expect_value(t, result.child_b, i32(-1));
				}
				else
				{
					testing.expect_value(t, result.state, simulation.Sweep_Hit_State.Hit);
				}
			}
		}
	}
	testing.expect_value(t, physics.static_set_pose(&scene.world, scene.static_body, physics.pose({5, 0, 0})), physics.Status.Ok);

	overlap_hits: [8]physics.Overlap_Hit;
	overlap_count, overlap_status := physics.overlap_all(
		&scene.world,
		scene.sphere_shape,
		physics.pose({0.5, 0, 0}),
		overlap_hits[:],
	);
	if !testing.expect_value(t, overlap_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, overlap_count >= 1);
	for index in 0 ..< overlap_count
	{
		for previous in 0 ..< index
		{
			testing.expect(
				t, overlap_hits[previous].collidable.packed != overlap_hits[index].collidable.packed,
			);
		}
	}

	volume_hits: [8]physics.Volume_Hit;
	volume_count, volume_status := physics.volume_all(
		&scene.world,
		{min={-2, -2, -2}, max={2, 2, 2}},
		volume_hits[:],
	);
	if !testing.expect_value(t, volume_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, volume_count, 1);
	testing.expect_value(t, physics.collidable_mobility(volume_hits[0].collidable), physics.Body_Mobility.Dynamic);
}

@(test)
query_batch_matches_scalar_results_and_uses_caller_owned_ranges :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);

	ray_value := physics.ray({-10, 0, 0}, {1, 0, 0}, 30);
	scalar_closest, scalar_closest_status := physics.ray_cast_closest(&scene.world, ray_value);
	scalar_sweep, scalar_sweep_status := physics.sweep_closest(
		&scene.world,
		scene.sphere_shape,
		physics.pose({-5, 0, 0}),
		physics.velocity({1, 0, 0}),
		20,
	);

	queries := [6]physics.Query{
		physics.query_ray_any(ray_value),
		physics.query_ray_closest(ray_value),
		physics.query_ray_all(ray_value, physics.query_output(0, 8)),
		physics.query_sweep_closest(
			scene.sphere_shape,
			physics.pose({-5, 0, 0}),
			physics.velocity({1, 0, 0}),
			20,
		),
		physics.query_overlap_all(
			scene.sphere_shape, physics.pose({0.5, 0, 0}), physics.query_output(0, 8),
		),
		physics.query_volume_all(
			{min={-2, -2, -2}, max={2, 2, 2}}, physics.query_output(0, 8),
		),
	};
	results: [6]physics.Query_Result;
	ray_hits: [8]physics.Ray_Hit;
	overlap_hits: [8]physics.Overlap_Hit;
	volume_hits: [8]physics.Volume_Hit;
	scratch := physics.query_scratch(ray_hits[:], overlap_hits[:], volume_hits[:]);
	status := physics.query_batch(&scene.world, queries[:], results[:], &scratch);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}

	testing.expect(t, results[0].hit);
	testing.expect_value(t, results[0].count, i32(1));
	testing.expect_value(t, results[1].status, scalar_closest_status);
	testing.expect_value(t, results[1].ray_hit, scalar_closest);
	testing.expect_value(t, results[2].count, i32(3));
	testing.expect_value(t, results[3].status, scalar_sweep_status);
	testing.expect_value(t, results[3].sweep_hit, scalar_sweep);
	testing.expect(t, results[4].count >= 1);
	testing.expect_value(t, results[5].count, i32(1));
	packet_queries: [37]physics.Query;
	packet_results: [37]physics.Query_Result;
	for &query, i in packet_queries
	{
		query = physics.query_ray_closest(physics.ray({-10, f32(i%3)*0.75, 0}, {1, 0, 0}, 30));
	}
	packet_queries[18] = physics.query_ray_closest(physics.ray({}, {}, 30));
	packet_queries[0] = physics.query_ray_all(ray_value, physics.query_output(0, 4));
	packet_queries[36] = physics.query_ray_all(ray_value, physics.query_output(4, 4));
	testing.expect_value(t, physics.query_batch(&scene.world, packet_queries[:], packet_results[:], &scratch), physics.Status.Not_Found);
	for i in 1 ..< 36
	{
		query_expect_scalar(t, &scene.world, packet_queries[i], packet_results[i]);
	}
	testing.expect_value(t, packet_results[0].count, i32(3));
	testing.expect_value(t, packet_results[36].count, i32(3));
	for i in 0 ..< 3
	{
		testing.expect_value(t, ray_hits[i], ray_hits[i+4]);
	}

	// uninterrupted closest-ray runs cross the staging boundary while reusing
	// poisoned output storage. results outside the supplied subrange stay intact
	run_queries: [65]physics.Query;
	run_results: [67]physics.Query_Result;
	poison: physics.Query_Result = results[1];
	poison.status = .Invalid_Argument;
	poison.count = -7;
	poison.ray_hit.t = -123;
	poison.ray_hit.child_index = 123;
	for run_length in ([4]int{31, 32, 33, 65})
	{
		for offset in 0 ..< 2
		{
			for &query, i in run_queries[:run_length]
			{
				query = physics.query_ray_closest(physics.ray({-10, f32((i + offset) % 2) * 100, 0}, {1, 0, 0}, 30));
			}
			for &result in run_results
			{
				result = poison;
			}
			testing.expect_value(
				t, physics.query_batch(&scene.world, run_queries[:run_length], run_results[1:run_length + 1]), physics.Status.Not_Found,
			);
			for query, i in run_queries[:run_length]
			{
				query_expect_scalar(t, &scene.world, query, run_results[i + 1]);
			}
			for result, i in run_results
			{
				if i == 0 || i > run_length
				{
					testing.expect_value(t, result.status, poison.status);
					testing.expect_value(t, result.count, poison.count);
					testing.expect_value(t, result.hit, poison.hit);
					testing.expect_value(t, result.ray_hit, poison.ray_hit);
				}
			}
		}
	}

	// a stale active leaf fails one lane, which must not visit its remaining
	// active siblings or the would-be static hit. other lanes still complete.
	// fixture-only access: world_data stores Simulation as its first field.
	// adversarial trees and stale references cannot be created through ordinary queries
	simulation_value := (^simulation.Simulation)(rawptr(scene.world));
	original := simulation_value.broad_phase.active_leaves.memory[0];
	simulation_value.broad_phase.active_leaves.memory[0], _ = simulation.collidable_reference_create(.Dynamic, (1<<30)-1);
	defer simulation_value.broad_phase.active_leaves.memory[0] = original;
	for &query, i in packet_queries
	{
		query = physics.query_ray_closest(physics.ray({-10+f32(i%2)*12, 0, 0}, {1, 0, 0}, 30));
	}
	_ = physics.query_batch(&scene.world, packet_queries[:], packet_results[:], nil);
	for query, i in packet_queries
	{
		query_expect_scalar(t, &scene.world, query, packet_results[i]);
	}

	// the x=2 rays hit the active kinematic sphere at t=5 before stale static
	// bounds at t=2 fail resolution. the x=-10 rays clip those bounds out
	simulation_value.broad_phase.active_leaves.memory[0] = original;
	static_original: simulation.Collidable_Reference = simulation_value.broad_phase.static_leaves.memory[0];
	simulation_value.broad_phase.static_leaves.memory[0], _ = simulation.collidable_reference_create(.Static, (1 << 30) - 1);
	defer simulation_value.broad_phase.static_leaves.memory[0] = static_original;
	testing.expect_value(
		t, physics.query_batch(&scene.world, packet_queries[:], packet_results[:], nil), physics.Status.Not_Found,
	);
	for query, i in packet_queries
	{
		query_expect_scalar(t, &scene.world, query, packet_results[i]);
		if i % 2 != 0
		{
			testing.expect_value(t, packet_results[i].status, physics.Status.Not_Found);
			testing.expect(t, !packet_results[i].hit);
			testing.expect_value(t, packet_results[i].count, i32(0));
			testing.expect_value(t, packet_results[i].ray_hit, physics.Ray_Hit{child_index=-1});
		}
		else
		{
			testing.expect_value(t, packet_results[i].status, physics.Status.Ok);
			testing.expect(t, packet_results[i].hit);
			testing.expect_value(t, packet_results[i].count, i32(1));
			testing.expect_value(t, packet_results[i].ray_hit.t, f32(9));
		}
	}
	simulation_value.broad_phase.static_leaves.memory[0] = static_original;
}

@(test)
query_wrappers_do_not_grow_the_pool_after_warmup :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);

	ray_value := physics.ray({-10, 0, 0}, {1, 0, 0}, 30);
	ray_hits: [8]physics.Ray_Hit;
	overlap_hits: [8]physics.Overlap_Hit;
	volume_hits: [8]physics.Volume_Hit;
	_, _ = physics.ray_cast_all(&scene.world, ray_value, ray_hits[:]);
	_, _ = physics.sweep_closest(
		&scene.world, scene.sphere_shape, physics.pose({-5, 0, 0}),
		physics.velocity({1, 0, 0}), 20,
	);
	_, _ = physics.overlap_all(
		&scene.world, scene.sphere_shape, physics.pose({0.5, 0, 0}), overlap_hits[:],
	);
	_, _ = physics.volume_all(
		&scene.world, {min={-2, -2, -2}, max={2, 2, 2}}, volume_hits[:],
	);
	before := memory.buffer_pool_total_allocated_byte_count(&scene.pool);
	for _ in 0 ..< 16
	{
		_, _ = physics.ray_cast_all(&scene.world, ray_value, ray_hits[:]);
		_, _ = physics.sweep_closest(
			&scene.world, scene.sphere_shape, physics.pose({-5, 0, 0}),
			physics.velocity({1, 0, 0}), 20,
		);
		_, _ = physics.overlap_all(
			&scene.world, scene.sphere_shape, physics.pose({0.5, 0, 0}), overlap_hits[:],
		);
		_, _ = physics.volume_all(
			&scene.world, {min={-2, -2, -2}, max={2, 2, 2}}, volume_hits[:],
		);
	}
	after := memory.buffer_pool_total_allocated_byte_count(&scene.pool);
	testing.expect_value(t, after, before);
}

query_expect_scalar :: proc(t: ^testing.T, world: ^physics.World, query: physics.Query, result: physics.Query_Result)
{
	hit, status := physics.ray_cast_closest(world, query.ray_data.ray, query.ray_data.filter);
	testing.expect_value(t, result.status, status);
	testing.expect_value(t, result.hit, status == .Ok);
	testing.expect_value(t, result.count, i32(status == .Ok));
	testing.expect_value(t, result.ray_hit.collidable, hit.collidable);
	testing.expect_value(t, result.ray_hit.child_index, hit.child_index);
	testing.expect_value(t, result.ray_hit.ray_id, hit.ray_id);
	testing.expect(t, abs(result.ray_hit.t-hit.t) <= 2e-4*max(f32(1), abs(hit.t)));
	testing.expect(t, math.vector3_distance(result.ray_hit.location, hit.location) <= 2e-4*max(f32(1), math.vector3_length(hit.location)));
	testing.expect(t, math.vector3_distance(result.ray_hit.normal, hit.normal) <= 2e-4);
}

Query_Order_State :: struct
{
	results: []physics.Query_Result,
	calls, failures, published_index: int,
}
Query_Custom_Shape :: struct
{
	radius: f32, state: ^Query_Order_State,
}
query_order_custom_ray :: proc "contextless" (
shape: rawptr, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray, registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	value := (^Query_Custom_Shape)(shape);
	state := value.state;
	index := state.calls;
	if index > 0 && state.results[index-1].count != i32(index-1 != 7)
	{
		state.failures += 1;
	}
	state.calls += 1;
	if index == 7
	{
		return {}, .Invalid_Description;
	}
	return simulation.sphere_ray_test({radius=value.radius}, pose, ray);
}
query_order_allow :: proc "contextless" (user: rawptr, collidable: physics.Collidable_Reference) -> bool
{
	state := (^Query_Order_State)(user);
	state.calls += 1;
	if state.results[state.published_index].count != 1
	{
		state.failures += 1;
	}
	return physics.collidable_mobility(collidable) == .Static;
}
query_order_child :: proc "contextless" (user: rawptr, collidable: physics.Collidable_Reference, child: i32) -> bool
{
	state := (^Query_Order_State)(user);
	state.calls += 1;
	if state.results[state.published_index].count != 1
	{
		state.failures += 1;
	}
	return child < 0; // callback-owned rejection is visible in this input's result
}

@(test)
query_batch_preserves_callback_and_custom_shape_order :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);
	queries: [21]physics.Query;
	results: [21]physics.Query_Result;
	for &query in queries
	{
		query = physics.query_ray_closest(physics.ray({-10, 0, 0}, {1, 0, 0}, 30));
	}
	state := Query_Order_State{results=results[:], published_index=9};
	queries[10].ray_data.filter = {allow=query_order_allow, allow_child=query_order_child, user_context=&state};
	testing.expect_value(t, physics.query_batch(&scene.world, queries[:], results[:], nil), physics.Status.Not_Found);
	testing.expect(t, state.calls > 0);
	testing.expect_value(t, state.failures, 0);
	testing.expect_value(t, results[10].count, i32(0));
	testing.expect_value(t, results[20].count, i32(1));

	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer physics.world_destroy(&world);
	registration := physics.custom_shape_registration(Query_Custom_Shape, .Convex, custom_sphere_bounds,
	custom_sphere_inertia, query_order_custom_ray, custom_sphere_support);
	type_id, registration_status := physics.custom_shape_register(&world, registration);
	testing.expect_value(t, registration_status, physics.Status.Ok);
	sphere, _ := physics.shape_add(&world, physics.sphere(1));
	static, _ := physics.static_add(&world, physics.static_body(sphere, physics.pose()), .None);
	for &query in queries
	{
		query = physics.query_ray_closest(physics.ray({-10, 0, 0}, {1, 0, 0}, 30));
	}
	testing.expect_value(t, physics.query_batch(&world, queries[:], results[:], nil), physics.Status.Ok);
	for query, i in queries
	{
		query_expect_scalar(t, &world, query, results[i]);
	}
	testing.expect_value(t, physics.static_remove(&world, static, .None), physics.Status.Ok);
	state = {results=results[:]};
	custom, custom_status := physics.custom_shape_add(&world, type_id, &Query_Custom_Shape{1, &state});
	testing.expect_value(t, custom_status, physics.Status.Ok);
	children := [1]physics.Compound_Child{physics.compound_child(custom, physics.pose())};
	compound, _ := physics.shape_import_compound(&world, children[:]);
	_, add_status := physics.static_add(&world, physics.static_body(compound, physics.pose()), .None);
	testing.expect_value(t, add_status, physics.Status.Ok);
	results = {};
	testing.expect_value(t, physics.query_batch(&world, queries[:], results[:], nil), physics.Status.Invalid_Description);
	testing.expect_value(t, state.calls, len(queries));
	testing.expect_value(t, state.failures, 0);
	testing.expect_value(t, results[7].status, physics.Status.Invalid_Description);
	testing.expect_value(t, results[20].count, i32(1));
}

@(test)
query_batch_covers_builtin_shapes_masks_and_closest_boundaries :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);
	shapes: [9]physics.Shape_Handle;
	shapes[0] = scene.sphere_shape;
	shapes[1] = scene.box_shape;
	shapes[2], _ = physics.shape_add(&scene.world, physics.capsule(1, 2));
	shapes[3], _ = physics.shape_add(&scene.world, physics.cylinder(1, 2));
	triangle := simulation.Triangle{{-1, 0, -1}, {0, 0, 1}, {1, 0, -1}};
	shapes[4], _ = physics.shape_add(&scene.world, triangle);
	points := [8]math.Vector3{{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}};
	starts := [6]i32{0, 4, 8, 12, 16, 20};
	indices := [24]i32{0, 3, 2, 1, 4, 5, 6, 7, 0, 4, 7, 3, 1, 2, 6, 5, 0, 1, 5, 4, 3, 7, 6, 2};
	hull: simulation.Convex_Hull;
	testing.expect_value(t, simulation.convex_hull_create(&hull, &points[0], 8, &starts[0], 6, &indices[0], 24, &scene.pool), simulation.Physics_Status.Ok);
	defer simulation.convex_hull_dispose(&hull, &scene.pool);
	shapes[5], _ = physics.shape_import_convex_hull(&scene.world, &hull);
	children := [2]physics.Compound_Child{physics.compound_child(scene.sphere_shape, physics.pose()), physics.compound_child(scene.box_shape, physics.pose({2, 0, 0}))};
	shapes[6], _ = physics.shape_import_compound(&scene.world, children[:]);
	shapes[7], _ = physics.shape_import_big_compound(&scene.world, children[:]);
	mesh: simulation.Mesh;
	testing.expect_value(t, simulation.mesh_create(&mesh, &triangle, 1, {1, 1, 1}, &scene.pool), simulation.Physics_Status.Ok);
	defer simulation.mesh_dispose(&mesh, &scene.pool);
	shapes[8], _ = physics.shape_import_mesh(&scene.world, &mesh);
	rays := [12]physics.Ray{
		physics.ray({0, 5, 0}, {0, -1, 0}, 20), physics.ray({-5, 0, 0}, {2, 0, 0}, 20),
		physics.ray({-5, 1, 0}, {1, 0, 0}, 20), physics.ray({-5, 0, 0}, {1, 1e-21, -0.0}, 4),
		physics.ray({-5, 0, 0}, {1, 1e-19, 0}, 3.999), physics.ray({0, 0, 0}, {1, 0, 0}, 0),
		physics.ray({-5, 0, 0}, {1, 1e-16, 0}, 20), physics.ray({5, 0, 0}, {-1, 0, 0}, 20),
		physics.ray({-1e10, 0, 0}, {1e10, 0, 0}, 2), physics.ray({-5, 0, 0}, {1, 0, 0}, 4),
		physics.ray({-5, 2, 0}, {1, 0, 0}, 20), physics.ray({0, 5, 0}, {0, -2, 0}, 2.5),
	};
	filters := [6]physics.Query_Filter{{}, {include=physics.COLLIDABLE_ALL}, {include={.Static}},
		{include={.Dynamic, .Kinematic}}, {exclude={.Static}}, {include={.Static}, exclude={.Static}}};
	queries: [25]physics.Query;
	results: [25]physics.Query_Result;
	for shape in shapes
	{
		target, status := physics.static_add(&scene.world, physics.static_body(shape, physics.pose({0, 0, 20})), .None);
		testing.expect_value(t, status, physics.Status.Ok);
		// duplicate target gives exact entry and geometry ties
		tied, _ := physics.static_add(&scene.world, physics.static_body(shape, physics.pose({0, 0, 20})), .None);
		for filter in filters
		{
			for &query, i in queries
			{
				ray := rays[i%len(rays)];
				ray.origin.z += 20;
				query = physics.query_ray_closest(ray, filter);
			}
			_ = physics.query_batch(&scene.world, queries[:], results[:], nil);
			for query, i in queries
			{
				query_expect_scalar(t, &scene.world, query, results[i]);
			}
		}
		testing.expect_value(t, physics.static_remove(&scene.world, tied, .None), physics.Status.Ok);
		testing.expect_value(t, physics.static_remove(&scene.world, target, .None), physics.Status.Ok);
	}
	for filter in filters
	{
		for &query in queries
		{
			query = physics.query_ray_closest(physics.ray({-10, 0, 0}, {1, 0, 0}, 30), filter);
		}
		_ = physics.query_batch(&scene.world, queries[:], results[:], nil);
		for query, i in queries
		{
			query_expect_scalar(t, &scene.world, query, results[i]);
		}
	}
	// an equal-distance static hit must not replace the active dynamic hit
	tied_static: physics.Static_Handle;
	tie_status: physics.Status;
	tied_static, tie_status = physics.static_add(
		&scene.world, physics.static_body(scene.sphere_shape, physics.pose({0, 0, 0})), .None,
	);
	if !testing.expect_value(t, tie_status, physics.Status.Ok)
	{
		return;
	}
	for &query in queries
	{
		query = physics.query_ray_closest(physics.ray({-10, 0, 0}, {1, 0, 0}, 30));
	}
	testing.expect_value(t, physics.query_batch(&scene.world, queries[:], results[:], nil), physics.Status.Ok);
	for query, i in queries
	{
		query_expect_scalar(t, &scene.world, query, results[i]);
		testing.expect_value(t, results[i].ray_hit.t, f32(9));
		testing.expect_value(t, physics.collidable_mobility(results[i].ray_hit.collidable), physics.Body_Mobility.Dynamic);
		hit_body: physics.Body_Handle;
		hit_status: physics.Status;
		hit_body, hit_status = physics.collidable_body_handle(results[i].ray_hit.collidable);
		testing.expect_value(t, hit_status, physics.Status.Ok);
		testing.expect_value(t, hit_body, scene.dynamic_body);
	}
	testing.expect_value(t, physics.static_remove(&scene.world, tied_static, .None), physics.Status.Ok);
	sleepers := [1]physics.Body_Handle{scene.dynamic_body};
	testing.expect_value(t, physics.bodies_sleep_group(&scene.world, sleepers[:]), physics.Status.Ok);
	sleeping, sleep_status := physics.body_is_sleeping(&scene.world, scene.dynamic_body);
	testing.expect_value(t, sleep_status, physics.Status.Ok);
	testing.expect(t, sleeping);
	for filter in filters
	{
		for &query in queries
		{
			query = physics.query_ray_closest(physics.ray({-10, 0, 0}, {1, 0, 0}, 30), filter);
		}
		_ = physics.query_batch(&scene.world, queries[:], results[:], nil);
		for query, i in queries
		{
			query_expect_scalar(t, &scene.world, query, results[i]);
		}
	}

}

query_make_deep_tree :: proc(tree: ^simulation.Tree)
{
	count := tree.leaf_count-1;
	tree.node_count = count;
	for i in 0 ..< count
	{
		node := &tree.nodes.memory[i];
		node.a = {min={1, -1, -1}, max={3, 1, 1}, index=simulation.tree_encode_leaf(i), leaf_count=1};
		node.b = {min={1, -1, -1}, max={3, 1, 1}, index=i32(i+1), leaf_count=i32(count-i)};
		tree.metanodes.memory[i] = {parent=i32(i-1), index_in_parent=1};
		tree.leaves.memory[i] = simulation.tree_leaf_create(i, 0);
	}
	tree.nodes.memory[count-1].b.index = simulation.tree_encode_leaf(count);
	tree.leaves.memory[count] = simulation.tree_leaf_create(count-1, 1);
}

Query_Deep_Order :: struct
{
	ids: [512]physics.Collidable_Reference, count: int,
}
query_deep_allow :: proc "contextless" (user: rawptr, collidable: physics.Collidable_Reference) -> bool
{
	state := (^Query_Deep_Order)(user);
	state.ids[state.count] = collidable;
	state.count += 1;
	return physics.collidable_mobility(collidable) == .Static;
}

@(test)
query_batch_deep_trees_continue_without_replay_or_pool_growth :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);
	testing.expect_value(t, physics.static_remove(&scene.world, scene.static_body, .None), physics.Status.Ok);
	children: [301]physics.Compound_Child;
	for &child in children
	{
		child = physics.compound_child(scene.box_shape, physics.pose({2, 0, 0}));
	}
	compound, status := physics.shape_import_big_compound(&scene.world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	// fixture-only access: world_data stores Simulation as its first field.
	// adversarial trees and stale references cannot be created through ordinary queries
	simulation_value := (^simulation.Simulation)(rawptr(scene.world));
	raw, _, resolve_status := simulation.shape_registry_resolve(simulation.simulation_shape_registry(simulation_value), compound);
	testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
	query_make_deep_tree(&(^simulation.Big_Compound)(raw).tree);
	for _ in 0 ..< 301
	{
		_, add_status := physics.static_add(&scene.world, physics.static_body(compound, physics.pose()), .None);
		testing.expect_value(t, add_status, physics.Status.Ok);
	}
	query_make_deep_tree(&simulation_value.broad_phase.static_tree);
	before := scene.pool;
	queries: [19]physics.Query;
	results: [19]physics.Query_Result;
	for &query in queries
	{
		query = physics.query_ray_closest(physics.ray({0, 0, 0}, {1, 0, 0}, 10), {include={.Static}});
	}
	for _ in 0 ..< 3
	{
		testing.expect_value(t, physics.query_batch(&scene.world, queries[:], results[:], nil), physics.Status.Ok);
		for query, i in queries
		{
			query_expect_scalar(t, &scene.world, query, results[i]);
		}
	}
	expected_order, actual_order: Query_Deep_Order;
	expected_hit, expected_status := physics.ray_cast_closest(&scene.world, queries[9].ray_data.ray,
	{include={.Static}, allow=query_deep_allow, user_context=&expected_order});
	queries[9].ray_data.filter = {include={.Static}, allow=query_deep_allow, user_context=&actual_order};
	testing.expect_value(t, physics.query_batch(&scene.world, queries[:], results[:], nil), physics.Status.Ok);
	testing.expect_value(t, results[9].status, expected_status);
	testing.expect_value(t, results[9].ray_hit, expected_hit);
	testing.expect_value(t, actual_order, expected_order);
	testing.expect_value(t, actual_order.count, 301);

	for pool, i in scene.pool.pools
	{
		testing.expect_value(t, pool.block_count, before.pools[i].block_count);
		testing.expect_value(t, pool.free_count, before.pools[i].free_count);
		testing.expect_value(t, pool.next_slot, before.pools[i].next_slot);
	}
}

Query_Concurrent_Call :: struct
{
	world: ^physics.World,
	queries: [19]physics.Query,
	results: [19]physics.Query_Result,
	failures: int,
}
query_concurrent_entry :: proc(host: ^thread.Thread)
{
	context = runtime.default_context();
	call := (^Query_Concurrent_Call)(host.data);
	for _ in 0 ..< 50
	{
		status := physics.query_batch(call.world, call.queries[:], call.results[:], nil);
		if status != .Ok
		{
			call.failures += 1;
		}
	}
}
@(test)
query_batch_concurrent_callers_own_independent_scratch :: proc(t: ^testing.T)
{
	scene: Query_Test_Scene;
	if !query_test_scene_init(t, &scene)
	{
		return;
	}
	defer query_test_scene_destroy(&scene);
	calls: [4]Query_Concurrent_Call;
	hosts: [4]^thread.Thread;
	before := scene.pool;
	for &call, worker in calls
	{
		call.world = &scene.world;
		for &query, i in call.queries
		{
			query = physics.query_ray_closest(physics.ray({-10, f32((i+worker)%4)*0.1, 0}, {1, 0, 0}, 30));
		}
		hosts[worker] = thread.create(query_concurrent_entry);
		hosts[worker].data = &call;
		thread.start(hosts[worker]);
	}
	for host in hosts
	{
		thread.join(host);
		thread.destroy(host);
	}
	for call in calls
	{
		testing.expect_value(t, call.failures, 0);
		for query, i in call.queries
		{
			query_expect_scalar(t, &scene.world, query, call.results[i]);
		}
	}
	for pool, i in scene.pool.pools
	{
		testing.expect_value(t, pool.block_count, before.pools[i].block_count);
		testing.expect_value(t, pool.free_count, before.pools[i].free_count);
		testing.expect_value(t, pool.next_slot, before.pools[i].next_slot);
	}
}
