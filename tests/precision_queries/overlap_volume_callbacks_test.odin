package precision_queries_tests

import math "entasis:math"

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Overlap_Observation :: enum u8
{
	Idle,
	Inspect,
}
Overlap_Callback_State :: struct
{
	query: ^physics.Query_Context,
	observation: Overlap_Observation,
	result: simulation.Physics_Status,
	bounds_calls, pair_calls, errors: int,
	depth: f32,
	expected_a, expected_b: math.Vector3,
}
Overlap_Custom_Sphere :: struct
{
	radius: f32,
	state: ^Overlap_Callback_State,
}

overlap_custom_bounds :: proc "contextless" (shape: rawptr, orientation: math.Quaternion, _registry: ^simulation.Shape_Registry) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	value: ^Overlap_Custom_Sphere = (^Overlap_Custom_Sphere)(shape);
	if value.state.observation == .Inspect
	{
		value.state.bounds_calls += 1;
		_, status := physics.volume_global_all_with_context(value.state.query, {}, nil, nil);
		if status != .Invalid_Argument
		{
			value.state.errors += 1;
		}
	}
	return simulation.sphere_bounds({value.radius}, orientation), .Ok;
}
overlap_custom_inertia :: proc "contextless" (shape: rawptr, _registry: ^simulation.Shape_Registry, mass: f32) -> (simulation.Body_Inertia, simulation.Physics_Status)
{
	return simulation.sphere_inertia({(^Overlap_Custom_Sphere)(shape).radius}, mass);
}
overlap_custom_support :: proc "contextless" (shape: rawptr, direction: math.Vector3, _registry: ^simulation.Shape_Registry) -> (math.Vector3, simulation.Physics_Status)
{
	return simulation.sphere_support({(^Overlap_Custom_Sphere)(shape).radius}, direction);
}
overlap_custom_ray :: proc "contextless" (shape: rawptr, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray, _registry: ^simulation.Shape_Registry) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	return simulation.sphere_ray_test({(^Overlap_Custom_Sphere)(shape).radius}, pose, ray);
}
overlap_custom_pair :: proc "contextless" (shape_a, _shape_b: rawptr, pose_a, pose_b: simulation.Rigid_Pose, _margin: f32,
	_shapes: ^simulation.Shape_Registry) -> (simulation.Convex_Contact_Manifold, simulation.Physics_Status)
{
	state: ^Overlap_Callback_State = (^Overlap_Custom_Sphere)(shape_a).state;
	state.pair_calls += 1;
	if state.observation == .Inspect
	{
		if pose_a.position != state.expected_a || pose_b.position != state.expected_b
		{
			state.errors += 1;
		}
		_, status := physics.volume_global_all_with_context(state.query, {}, nil, nil);
		if status != .Invalid_Argument
		{
			state.errors += 1;
		}
	}
	// a custom route can distinguish a speculative negative-depth contact
	// from an actual overlap. all preserves it, while any must not report a hit
	return {count=1, offset_b=pose_b.position, normal={1, 0, 0}, contacts={
		0={offset={0.5, 0, 0}, depth=state.depth, feature_id=37},
	}}, state.result;
}
overlap_custom_pair_wide :: proc "contextless" (bundle: ^simulation.Collision_Convex_Wide_Bundle, _registry: ^simulation.Shape_Registry) -> (simulation.Collision_Wide_Manifold_Result, simulation.Physics_Status)
{
	a, b: simulation.Sphere_Wide;
	for lane in 0 ..< bundle.count
	{
		simulation.sphere_wide_write_slot_trusted(&a, lane, {(^Overlap_Custom_Sphere)(bundle.shape_a[lane]).radius});
		simulation.sphere_wide_write_slot_trusted(&b, lane, (^simulation.Sphere)(bundle.shape_b[lane])^);
	}
	wide, status := simulation.sphere_pair_test_wide(a, b, bundle.speculative_margin, bundle.offset_b, bundle.count);
	return {kind=.One_Contact, one=wide}, status;
}

@(test)
global_overlap_custom_frame_callback_errors_reentrancy_and_preflight :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	state: Overlap_Callback_State = {query=&scene.query, depth=-0.002, expected_b={0.125, 0, 0}};
	registration: physics.Custom_Shape_Registration = physics.custom_shape_registration(
		Overlap_Custom_Sphere, .Convex, overlap_custom_bounds, overlap_custom_inertia, overlap_custom_ray, overlap_custom_support);
	type_id, status := physics.custom_shape_register(&scene.world, registration);
	testing.expect_value(t, status, physics.Status.Ok);
	value: Overlap_Custom_Sphere = {radius=0.5, state=&state};
	query_shape: simulation.Typed_Index;
	query_shape, status = physics.custom_shape_add(&scene.world, type_id, &value);
	testing.expect_value(t, status, physics.Status.Ok);
	_, status = physics.collision_task_register(&scene.world,
		physics.collision_task_convex(type_id, physics.SHAPE_TYPE_SPHERE, 16, .Sphere, overlap_custom_pair, overlap_custom_pair_wide));
	testing.expect_value(t, status, physics.Status.Ok);
	sphere: simulation.Typed_Index = add_shape(t, &scene, .Sphere);
	_ = add_static(t, &scene, sphere, {1e9 + 0.125, -1e9, 1e9});
	pose: physics.Global_Pose = {position={1e9, -1e9, 1e9}, orientation=math.quaternion_identity()};
	stack: [128]i32;
	hits: [4]physics.Overlap_Hit;
	state.observation = .Inspect;
	count: int;
	count, status = physics.overlap_global_all_with_context(&scene.query, query_shape, pose, hits[:], nil);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, count, 0);
	testing.expect_value(t, state.bounds_calls, 0);
	testing.expect_value(t, state.pair_calls, 0);
	count, status = physics.overlap_global_all_with_context(&scene.query, query_shape, pose, hits[:], stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, count, 1);
	testing.expect_value(t, hits[0].manifold.convex.contacts[0].depth, f32(-0.002));
	result: physics.Overlap_State;
	result, status = physics.overlap_global_any_with_context(&scene.query, query_shape, pose, stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result, physics.Overlap_State.Separated);
	for failure in ([3]simulation.Physics_Status{.Invalid_Description, .Not_Found, .Capacity_Missing})
	{
		state.result = failure;
		state.depth = 0.002;
		sentinel: physics.Overlap_Hit = {collidable={packed=0xdeadbeef}};
		hits[0] = sentinel;
		count, status = physics.overlap_global_all_with_context(&scene.query, query_shape, pose, hits[:], stack[:]);
		testing.expect_value(t, status, failure);
		testing.expect_value(t, count, 0);
		testing.expect_value(t, hits[0], sentinel);
		result, status = physics.overlap_global_any_with_context(&scene.query, query_shape, pose, stack[:]);
		testing.expect_value(t, status, failure);
		testing.expect_value(t, result, physics.Overlap_State.Separated);
	}
	state.result = .Ok;
	result, status = physics.overlap_global_any_with_context(&scene.query, query_shape, pose, stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result, physics.Overlap_State.Intersecting);
	testing.expect_value(t, state.errors, 0);
	testing.expect_value(t, state.pair_calls, 9);
	testing.expect_value(t, state.bounds_calls, 9);
}

@(test)
global_overlap_volume_filters_mobility_parent_and_child_identity :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	shape: simulation.Typed_Index = add_shape(t, &scene, .Sphere);
	_ = add_body(t, &scene, shape, {1e9, 0, 0});
	_ = add_body(t, &scene, shape, {1e9, 0.125, 0}, .Kinematic);
	_ = add_static(t, &scene, shape, {1e9, 0.25, 0});
	stack: [128]i32;
	hits: [16]physics.Overlap_Hit;
	volumes: [16]physics.Volume_Hit;
	pose: physics.Global_Pose = {position={1e9, 0, 0}, orientation=math.quaternion_identity()};
	for mobility in simulation.Body_Mobility
	{
		count, status := physics.overlap_global_all_with_context(&scene.query, shape, pose, hits[:], stack[:], {include={mobility}});
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, 1);
		testing.expect_value(t, simulation.collidable_reference_mobility(hits[0].collidable), mobility);
		count, status = physics.volume_global_all_with_context(&scene.query,
			{min={1e9 - 2, -2, -2}, max={1e9 + 2, 2, 2}}, volumes[:], stack[:], {include={mobility}});
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, 1);
		testing.expect_value(t, simulation.collidable_reference_mobility(volumes[0].collidable), mobility);
	}
	compound: simulation.Typed_Index = add_shape(t, &scene, .Big_Compound);
	handle: simulation.Static_Handle = add_static(t, &scene, compound, {1e9, 4, 0});
	pose.position = {1e9, 4, 0};
	batcher: simulation.Query_Overlap_Batcher;
	testing.expect_value(t, simulation.query_overlap_batcher_bind(&batcher, &scene.simulation.narrow_phase), simulation.Physics_Status.Ok);
	low_hits: [16]simulation.Overlap_Query_Hit;
	filter_state: Filter_State = {rejected=-1, accepted_child=1};
	collector: simulation.Overlap_Query_Collector = {
		hits={memory=&low_hits[0], length=i32(len(low_hits)), id=-1},
		filter={allow_target=allow_target, allow_child=allow_child}, user_context=&filter_state,
	};
	pose.position = {1e9, 0, 0};
	for accepted in ([2]i32{-1, 0})
	{
		filter_state = {rejected=-1, accepted_child=accepted};
		collector.count = 0;
		testing.expect_value(t, simulation.simulation_global_overlap_query(scene.simulation, shape, pose, &collector, stack[:], &batcher, &scene.pool), simulation.Physics_Status.Ok);
		testing.expect_value(t, collector.count, 3 if accepted == 0 else 0);
		testing.expect_value(t, filter_state.targets, 3);
		testing.expect_value(t, filter_state.children, 3);
		filter_state = {rejected=-1, accepted_child=accepted};
		primitive_result, primitive_status := simulation.simulation_global_overlap_any_query(scene.simulation, shape, pose,
			collector.filter, &filter_state, stack[:], &batcher, &scene.pool);
		testing.expect_value(t, primitive_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, primitive_result, simulation.Overlap_Query_State.Intersecting if accepted == 0 else simulation.Overlap_Query_State.Separated);
		testing.expect_value(t, filter_state.targets, 1 if accepted == 0 else 3);
		testing.expect_value(t, filter_state.children, 1 if accepted == 0 else 3);
	}
	pose.position = {1e9, 4, 0};
	filter_state = {rejected=-1, accepted_child=1};
	collector.count = 0;
	testing.expect_value(t, simulation.simulation_global_overlap_query(scene.simulation, shape, pose, &collector, stack[:], &batcher, &scene.pool), simulation.Physics_Status.Ok);
	testing.expect_value(t, collector.count, 1);
	testing.expect(t, filter_state.children >= 2);
	// only the +X child can contribute when child index 1 is selected
	testing.expect_value(t, low_hits[0].manifold.kind, simulation.Manifold_Kind.Nonconvex);
	testing.expect_value(t, low_hits[0].manifold.nonconvex.count, i32(1));
	testing.expect(t, low_hits[0].manifold.nonconvex.contacts[0].offset.x > 0);
	ref, _ := simulation.collidable_reference_create(.Static, int(handle.value));
	testing.expect_value(t, low_hits[0].target_id, i32(ref.packed));
	filter_state = {rejected=i32(ref.packed), accepted_child=1};
	collector.count = 0;
	testing.expect_value(t, simulation.simulation_global_overlap_query(scene.simulation, shape, pose, &collector, stack[:], &batcher, &scene.pool), simulation.Physics_Status.Ok);
	testing.expect_value(t, collector.count, 0);
	testing.expect_value(t, filter_state.children, 0);
	filter_state = {rejected=-1, accepted_child=-1};
	result, status := simulation.simulation_global_overlap_any_query(scene.simulation, shape, pose,
		collector.filter, &filter_state, stack[:], &batcher, &scene.pool);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, result, simulation.Overlap_Query_State.Separated);
	testing.expect(t, filter_state.children >= 2);
	filter_state = {rejected=-1, accepted_child=1};
	result, status = simulation.simulation_global_overlap_any_query(scene.simulation, shape, pose,
		collector.filter, &filter_state, stack[:], &batcher, &scene.pool);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, result, simulation.Overlap_Query_State.Intersecting);
	// the world-owned batcher is borrowed only by this explicit low-level test.
	// native high entry points use their own Query_Context batchers instead
	testing.expect_value(t, simulation.query_overlap_batcher_dispose(&batcher), simulation.Physics_Status.Ok);
}

@(test)
global_overlap_failure_preserves_active_prefix_and_any_early_exit :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	state: Overlap_Callback_State = {query=&scene.query, result=.Not_Found, depth=0.002, expected_a={0.125, 0, 0}};
	type_id, status := physics.custom_shape_register(&scene.world, physics.custom_shape_registration(
		Overlap_Custom_Sphere, .Convex, overlap_custom_bounds, overlap_custom_inertia, overlap_custom_ray, overlap_custom_support));
	testing.expect_value(t, status, physics.Status.Ok);
	value: Overlap_Custom_Sphere = {radius=0.5, state=&state};
	custom: simulation.Typed_Index;
	custom, status = physics.custom_shape_add(&scene.world, type_id, &value);
	testing.expect_value(t, status, physics.Status.Ok);
	_, status = physics.collision_task_register(&scene.world, physics.collision_task_convex(
		type_id, physics.SHAPE_TYPE_SPHERE, 16, .Sphere, overlap_custom_pair, overlap_custom_pair_wide));
	testing.expect_value(t, status, physics.Status.Ok);
	sphere: simulation.Typed_Index = add_shape(t, &scene, .Sphere);
	body: simulation.Body_Handle = add_body(t, &scene, sphere, {1e9, 0, 0});
	_ = add_static(t, &scene, custom, {1e9 + 0.125, 0, 0});
	state.observation = .Inspect;
	pose: physics.Global_Pose = {position={1e9, 0, 0}, orientation=math.quaternion_identity()};
	stack: [128]i32;
	sentinel: physics.Overlap_Hit = {collidable={packed=0xdeadbeef}};
	hits: [4]physics.Overlap_Hit = {sentinel, sentinel, sentinel, sentinel};
	count: int;
	count, status = physics.overlap_global_all_with_context(&scene.query, sphere, pose, hits[:], stack[:]);
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect_value(t, count, 1);
	reference, _ := simulation.collidable_reference_create(.Dynamic, int(body.value));
	testing.expect_value(t, hits[0].collidable, reference);
	for hit in hits[1:]
	{
		testing.expect_value(t, hit, sentinel);
	}
	testing.expect_value(t, state.pair_calls, 1);
	result: physics.Overlap_State;
	result, status = physics.overlap_global_any_with_context(&scene.query, sphere, pose, stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result, physics.Overlap_State.Intersecting);
	testing.expect_value(t, state.pair_calls, 1);
	result, status = physics.overlap_global_any_with_context(&scene.query, sphere, pose, stack[:], {include={.Static}});
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect_value(t, result, physics.Overlap_State.Separated);
	state.result = .Ok;
	count, status = physics.overlap_global_all_with_context(&scene.query, sphere, pose, hits[:], stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, count, 2);
	testing.expect_value(t, state.errors, 0);
}
