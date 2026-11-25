package precision_queries_tests

import math "entasis:math"

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Sweep_Callback_State :: struct
{
	query: ^physics.Query_Context,
	calls, errors: int,
	status: simulation.Physics_Status,
	expected_a, expected_b: math.Vector3,
	velocity_a, velocity_b: simulation.Body_Velocity,
}
sweep_custom_task :: proc "contextless" (
	user: rawptr, _a, _b: rawptr, _type_a, _type_b: int,
	pose_a, pose_b: simulation.Rigid_Pose, va, vb: simulation.Body_Velocity,
	_maximum_t, _progression, _convergence: f32, _iterations: int,
	_shapes: ^simulation.Shape_Registry, _tasks: ^simulation.Collision_Task_Registry,
	_filter: simulation.Collision_Child_Filter_Proc, _filter_context: rawptr,
) -> (simulation.Sweep_Result, simulation.Physics_Status)
{
	state: ^Sweep_Callback_State = (^Sweep_Callback_State)(user);
	state.calls += 1;
	if pose_a.position != state.expected_a || pose_b.position != state.expected_b ||
		va != state.velocity_a || vb != state.velocity_b
	{
		state.errors += 1;
	}
	_, status := physics.volume_global_all_with_context(state.query, {}, nil, nil);
	if status != .Invalid_Argument
	{
		state.errors += 1;
	}
	return {state=.Hit, t0=0.125, t1=0.25, location={0.0625, -0.125, 0.25}, normal={1, 0, 0}, child_a=3, child_b=7}, state.status;
}
sweep_custom_child :: proc "contextless" (
	_user: rawptr, _a, _b: rawptr, _type_a, _type_b: int,
	_pa, _pb, _la, _lb: simulation.Rigid_Pose, _va, _vb: simulation.Body_Velocity,
	_maximum_t, _progression, _convergence: f32, _iterations: int,
	_shapes: ^simulation.Shape_Registry, _tasks: ^simulation.Collision_Task_Registry,
) -> (simulation.Sweep_Result, simulation.Physics_Status)
{
	return {}, .Not_Found;
}

@(test)
global_sweep_custom_frame_errors_reentrancy_and_preflight :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	bounds_state: Overlap_Callback_State = {query=&scene.query};
	type_id, status := physics.custom_shape_register(&scene.world, physics.custom_shape_registration(
		Overlap_Custom_Sphere, .Convex, overlap_custom_bounds, overlap_custom_inertia, overlap_custom_ray, overlap_custom_support));
	testing.expect_value(t, status, physics.Status.Ok);
	value: Overlap_Custom_Sphere = {radius=0.5, state=&bounds_state};
	shape: simulation.Typed_Index;
	shape, status = physics.custom_shape_add(&scene.world, type_id, &value);
	testing.expect_value(t, status, physics.Status.Ok);
	state: Sweep_Callback_State = {query=&scene.query, expected_b={0.125, 0, 0}, velocity_a={linear={1, 0, 0}}};
	_, status = physics.sweep_task_register_contextual(&scene.world, {shape_type_a=type_id, shape_type_b=physics.SHAPE_TYPE_SPHERE,
		user_context=&state, test=sweep_custom_task, child_test=sweep_custom_child});
	testing.expect_value(t, status, physics.Status.Ok);
	sphere: simulation.Typed_Index = add_shape(t, &scene, .Sphere);
	_ = add_static(t, &scene, sphere, {1e9 + 0.125, -1e9, 1e9});
	pose: physics.Global_Pose = {position={1e9, -1e9, 1e9}, orientation=math.quaternion_identity()};
	velocity: physics.Body_Velocity = {linear={1, 0, 0}};
	stack: [128]i32;
	hits: [4]physics.Global_Sweep_Hit;
	bounds_state.observation = .Inspect;
	count: int;
	count, status = physics.sweep_global_all_with_context(&scene.query, shape, pose, velocity, 1, hits[:], nil);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, count, 0);
	testing.expect_value(t, bounds_state.bounds_calls, 0);
	testing.expect_value(t, state.calls, 0);
	hit: physics.Global_Sweep_Hit;
	hit, status = physics.sweep_global_closest_with_context(&scene.query, shape, pose, velocity, 1, stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	expect_position(t, hit.sweep.location, {1e9 + 0.0625, -1e9 - 0.125, 1e9 + 0.25}, 0);
	testing.expect_value(t, hit.sweep.t0, f32(0.125));
	testing.expect_value(t, hit.sweep.t1, f32(0.25));
	testing.expect_value(t, hit.sweep.child_a, i32(3));
	testing.expect_value(t, hit.sweep.child_b, i32(7));
	for failure in ([2]simulation.Physics_Status{.Invalid_Description, .Capacity_Missing})
	{
		state.status = failure;
		sentinel: physics.Global_Sweep_Hit = {collidable={packed=0xdeadbeef}};
		hits[0] = sentinel;
		count, status = physics.sweep_global_all_with_context(&scene.query, shape, pose, velocity, 1, hits[:], stack[:]);
		testing.expect_value(t, status, failure);
		testing.expect_value(t, count, 0);
		testing.expect_value(t, hits[0], sentinel);
		result: physics.Query_Hit_State;
		result, status = physics.sweep_global_any_with_context(&scene.query, shape, pose, velocity, 1, stack[:]);
		testing.expect_value(t, status, failure);
		testing.expect_value(t, result, physics.Query_Hit_State.Miss);
	}
	// existing sweep task Not_Found is a miss, unlike other callback errors
	state.status = .Not_Found;
	count, status = physics.sweep_global_all_with_context(&scene.query, shape, pose, velocity, 1, hits[:], stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, count, 0);
	state.status = .Ok;
	result, any_status := physics.sweep_global_any_with_context(&scene.query, shape, pose, velocity, 1, stack[:]);
	testing.expect_value(t, any_status, physics.Status.Ok);
	testing.expect_value(t, result, physics.Query_Hit_State.Hit);
	testing.expect_value(t, state.calls, 7);
	testing.expect_value(t, state.errors, 0);
	testing.expect_value(t, bounds_state.errors, 0);
}

@(test)
global_sweep_mobility_parent_and_child_filters :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	shape: simulation.Typed_Index = add_shape(t, &scene, .Sphere);
	_ = add_body(t, &scene, shape, {1e9, 0, 0});
	_ = add_body(t, &scene, shape, {1e9, 0.125, 0}, .Kinematic);
	_ = add_static(t, &scene, shape, {1e9, 0.25, 0});
	stack: [128]i32;
	hits: [16]physics.Global_Sweep_Hit;
	pose: physics.Global_Pose = {position={1e9 - 3, 0, 0}, orientation=math.quaternion_identity()};
	velocity: physics.Body_Velocity = {linear={1, 0, 0}};
	for mobility in simulation.Body_Mobility
	{
		count, status := physics.sweep_global_all_with_context(&scene.query, shape, pose, velocity, 4, hits[:], stack[:], {include={mobility}});
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, 1);
		testing.expect_value(t, simulation.collidable_reference_mobility(hits[0].collidable), mobility);
	}
	compound: simulation.Typed_Index = add_shape(t, &scene, .Big_Compound);
	handle: simulation.Static_Handle = add_static(t, &scene, compound, {1e9, 4, 0});
	pose.position = {1e9 - 3, 4, 0};
	low_hits: [16]simulation.Global_Sweep_Query_Hit;
	state: Filter_State = {rejected=-1, accepted_child=1};
	pose.position = {1e9 - 3, 0, 0};
	for accepted in ([2]i32{-1, 0})
	{
		state = {rejected=-1, accepted_child=accepted};
		primitive_count, primitive_status := simulation.simulation_global_sweep_query(scene.simulation, shape, pose, velocity, 4, 1e-5, 1e-5, 25,
			.All, low_hits[:], stack[:], &scene.pool, {allow_target=allow_target, allow_child=allow_child}, &state);
		testing.expect_value(t, primitive_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, primitive_count, 3 if accepted == 0 else 0);
		testing.expect_value(t, state.targets, 3);
		testing.expect_value(t, state.children, 3);
	}
	pose.position = {1e9 - 3, 4, 0};
	state = {rejected=-1, accepted_child=1};
	testing.expect_value(t, simulation.world_precision_sweep_admit(scene.simulation, pose, velocity, 4, stack[:]), simulation.Physics_Status.Ok);
	count, status := simulation.simulation_global_sweep_query(scene.simulation, shape, pose, velocity, 4, 1e-5, 1e-5, 25,
		.All, low_hits[:], stack[:], &scene.pool, {allow_target=allow_target, allow_child=allow_child}, &state);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, count, 1);
	testing.expect_value(t, low_hits[0].sweep.child_b, i32(1));
	testing.expect(t, abs(low_hits[0].sweep.t1 - 2.5) < 1e-4);
	testing.expect(t, state.children >= 2);
	reference, _ := simulation.collidable_reference_create(.Static, int(handle.value));
	testing.expect_value(t, low_hits[0].target_id, i32(reference.packed));
	state = {rejected=i32(reference.packed), accepted_child=1};
	count, status = simulation.simulation_global_sweep_query(scene.simulation, shape, pose, velocity, 4, 1e-5, 1e-5, 25,
		.All, low_hits[:], stack[:], &scene.pool, {allow_target=allow_target, allow_child=allow_child}, &state);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, count, 0);
	testing.expect_value(t, state.children, 0);
	state = {rejected=-1, accepted_child=-1};
	count, status = simulation.simulation_global_sweep_query(scene.simulation, shape, pose, velocity, 4, 1e-5, 1e-5, 25,
		.All, low_hits[:], stack[:], &scene.pool, {allow_target=allow_target, allow_child=allow_child}, &state);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, count, 0);
	testing.expect(t, state.children >= 2);
}

@(test)
global_sweep_callback_failure_preserves_prefix_and_reverse_route :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	bounds_state: Overlap_Callback_State = {query=&scene.query};
	type_id, status := physics.custom_shape_register(&scene.world, physics.custom_shape_registration(
		Overlap_Custom_Sphere, .Convex, overlap_custom_bounds, overlap_custom_inertia, overlap_custom_ray, overlap_custom_support));
	testing.expect_value(t, status, physics.Status.Ok);
	value: Overlap_Custom_Sphere = {radius=0.5, state=&bounds_state};
	custom: simulation.Typed_Index;
	custom, status = physics.custom_shape_add(&scene.world, type_id, &value);
	testing.expect_value(t, status, physics.Status.Ok);
	state: Sweep_Callback_State = {query=&scene.query, status=.Invalid_Description,
		expected_a={0.125, 0, 0}, velocity_b={linear={1, 0, 0}}};
	_, status = physics.sweep_task_register_contextual(&scene.world, {shape_type_a=type_id, shape_type_b=physics.SHAPE_TYPE_SPHERE,
		user_context=&state, test=sweep_custom_task, child_test=sweep_custom_child});
	testing.expect_value(t, status, physics.Status.Ok);
	sphere: simulation.Typed_Index = add_shape(t, &scene, .Sphere);
	body: simulation.Body_Handle = add_body(t, &scene, sphere, {1e9, 0, 0});
	_ = add_static(t, &scene, custom, {1e9 + 0.125, 0, 0});
	pose: physics.Global_Pose = {position={1e9, 0, 0}, orientation=math.quaternion_identity()};
	velocity: physics.Body_Velocity = {linear={1, 0, 0}};
	stack: [128]i32;
	sentinel: physics.Global_Sweep_Hit = {collidable={packed=0xdeadbeef}};
	hits: [4]physics.Global_Sweep_Hit = {sentinel, sentinel, sentinel, sentinel};
	count: int;
	count, status = physics.sweep_global_all_with_context(&scene.query, sphere, pose, velocity, 1, hits[:], stack[:]);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, count, 1);
	reference, _ := simulation.collidable_reference_create(.Dynamic, int(body.value));
	testing.expect_value(t, hits[0].collidable, reference);
	for hit in hits[1:]
	{
		testing.expect_value(t, hit, sentinel);
	}
	testing.expect_value(t, state.calls, 1);
	result: physics.Query_Hit_State;
	result, status = physics.sweep_global_any_with_context(&scene.query, sphere, pose, velocity, 1, stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result, physics.Query_Hit_State.Hit);
	testing.expect_value(t, state.calls, 1);
	result, status = physics.sweep_global_any_with_context(&scene.query, sphere, pose, velocity, 1, stack[:], {include={.Static}});
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, result, physics.Query_Hit_State.Miss);
	state.status = .Ok;
	hit: physics.Global_Sweep_Hit;
	hit, status = physics.sweep_global_closest_with_context(&scene.query, sphere, pose, velocity, 1, stack[:], {include={.Static}});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, hit.sweep.child_a, i32(7));
	testing.expect_value(t, hit.sweep.child_b, i32(3));
	testing.expect_value(t, hit.sweep.normal, math.Vector3{-1, 0, 0});
	expect_position(t, hit.sweep.location, {1e9 + 0.0625, -0.125, 0.25}, 0);
	testing.expect_value(t, state.errors, 0);
}
