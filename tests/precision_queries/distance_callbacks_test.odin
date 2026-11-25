package precision_queries_tests

import math "entasis:math"

import "base:runtime"
import core_math "core:math"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Distance_Callback_Mode :: enum u8
{
	Normal,
	Reenter,
}
Distance_Callback_State :: struct
{
	query: ^physics.Query_Context,
	other: physics.Shape_Handle,
	mode: Distance_Callback_Mode,
	calls, errors, fail_at: int,
	failure: physics.Status,
}
Distance_Custom_Sphere :: struct
{
	radius: f32,
	state: ^Distance_Callback_State,
}

distance_custom_bounds :: proc "contextless" (shape: rawptr, orientation: math.Quaternion, _shapes: ^simulation.Shape_Registry) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	return simulation.sphere_bounds({(^Distance_Custom_Sphere)(shape).radius}, orientation), .Ok;
}
distance_custom_inertia :: proc "contextless" (shape: rawptr, _shapes: ^simulation.Shape_Registry, mass: f32) -> (simulation.Body_Inertia, simulation.Physics_Status)
{
	return simulation.sphere_inertia({(^Distance_Custom_Sphere)(shape).radius}, mass);
}
distance_custom_ray :: proc "contextless" (shape: rawptr, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray, _shapes: ^simulation.Shape_Registry) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	return simulation.sphere_ray_test({(^Distance_Custom_Sphere)(shape).radius}, pose, ray);
}
distance_custom_support :: proc "contextless" (shape: rawptr, direction: math.Vector3, _shapes: ^simulation.Shape_Registry) -> (math.Vector3, simulation.Physics_Status)
{
	context = runtime.default_context();
	value: ^Distance_Custom_Sphere = (^Distance_Custom_Sphere)(shape);
	state: ^Distance_Callback_State = value.state;
	state.calls += 1;
	if state.mode == .Reenter
	{
		pose: physics.Global_Pose = {position={1e9, 0, 0}, orientation=math.quaternion_identity()};
		_, status := physics.shape_distance_global_with_context(state.query, state.other, pose, state.other, pose);
		if status != .Invalid_Argument
		{
			state.errors += 1;
		}
		_, status = physics.shape_closest_point_global_with_context(state.query, pose.position, state.other, pose);
		if status != .Invalid_Argument
		{
			state.errors += 1;
		}
		_, _, status = physics.collidable_shape_global_pose_with_context(state.query, {});
		if status != .Invalid_Argument
		{
			state.errors += 1;
		}
		if physics.distance_query_reserve_with_context(state.query) != .Invalid_Argument || physics.query_context_destroy(state.query) != .Invalid_Argument
		{
			state.errors += 1;
		}
	}
	if state.fail_at == state.calls
	{
		return {}, state.failure;
	}
	return simulation.sphere_support({value.radius}, direction);
}

distance_add_custom :: proc(t: ^testing.T, scene: ^Scene, state: ^Distance_Callback_State) -> physics.Shape_Handle
{
	registration: physics.Custom_Shape_Registration = physics.custom_shape_registration(Distance_Custom_Sphere, .Convex,
		distance_custom_bounds, distance_custom_inertia, distance_custom_ray, distance_custom_support);
	type_id: physics.Shape_Type_ID;
	status: physics.Status;
	type_id, status = physics.custom_shape_register(&scene.world, registration);
	testing.expect_value(t, status, physics.Status.Ok);
	value: Distance_Custom_Sphere = {radius=0.5, state=state};
	shape: physics.Shape_Handle;
	shape, status = physics.custom_shape_add(&scene.world, type_id, &value);
	testing.expect_value(t, status, physics.Status.Ok);
	return shape;
}

@(test)
global_distance_custom_support_reentry_and_numeric_preflight :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	sphere: physics.Shape_Handle = add_shape(t, &scene, .Sphere);
	state: Distance_Callback_State = {query=&scene.query, other=sphere, mode=.Reenter};
	shape: physics.Shape_Handle = distance_add_custom(t, &scene, &state);
	a: physics.Global_Pose = {position={1e9 + 0.125, -1e9, 1e9}, orientation=math.quaternion_identity()};
	b: physics.Global_Pose = a;
	b.position.x += 1.002;
	result: physics.Global_Shape_Distance_Result;
	status: physics.Status;
	result, status = physics.shape_distance_global_with_context(&scene.query, shape, a, sphere, b);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, state.calls > 0);
	testing.expect_value(t, state.errors, 0);
	testing.expect(t, abs(f64(result.geometry.distance) - (b.position.x - a.position.x - 1)) < 0.000002);
	expect_position(t, result.geometry.point_a, {a.position.x + 0.5, a.position.y, a.position.z});
	expect_position(t, result.geometry.point_b, {b.position.x - 0.5, b.position.y, b.position.z});
	calls: int = state.calls;
	for value in ([3]f64{core_math.inf_f64(1), core_math.nan_f64(), core_math.F64_MAX})
	{
		bad: physics.Global_Pose = b;
		bad.position.y = value;
		result, status = physics.shape_distance_global_with_context(&scene.query, shape, a, sphere, bad);
		testing.expect_value(t, status, physics.Status.Invalid_Argument);
		testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
		testing.expect_value(t, state.calls, calls);
	}
	result, status = physics.shape_distance_global_with_context(&scene.query, shape, a, sphere, b);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, state.errors, 0);
}

@(test)
global_distance_callback_failures_publish_no_partial_witnesses :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	sphere: physics.Shape_Handle = add_shape(t, &scene, .Sphere);
	state: Distance_Callback_State = {query=&scene.query, other=sphere};
	shape: physics.Shape_Handle = distance_add_custom(t, &scene, &state);
	testing.expect_value(t, physics.distance_query_reserve_with_context(&scene.query), physics.Status.Ok);
	a: physics.Global_Pose = {position={1e9 + 0.125, -1e9, 1e9}, orientation=math.quaternion_identity()};
	b: physics.Global_Pose = a;
	b.position.x += 3;
	for failure in ([4]physics.Status{.Not_Found, .Capacity_Missing, .No_Convergence, .Invalid_Description})
	{
		state.calls = 0;
		state.fail_at = 1;
		state.failure = failure;
		result: physics.Global_Shape_Distance_Result;
		status: physics.Status;
		result, status = physics.shape_distance_global_with_context(&scene.query, shape, a, sphere, b);
		testing.expect_value(t, status, failure);
		testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
		state.calls = 0;
		result, status = physics.shape_closest_point_global_with_context(&scene.query, b.position, shape, a);
		testing.expect_value(t, status, failure);
		testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
		// coincident convex supports enter the penetration expansion. the third
		// support is a late error, not a miss or an approximate successful depth
		state.calls = 0;
		state.fail_at = 3;
		result, status = physics.shape_penetration_global_with_context(&scene.query, shape, a, sphere, a);
		testing.expect_value(t, status, failure);
		testing.expect_value(t, state.calls, 3);
		testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
		state.calls = 0;
		state.fail_at = 1;
		correction: physics.Shape_Correction_Result;
		correction, status = physics.shape_depenetrate_global_with_context(&scene.query, shape, a, sphere, a);
		testing.expect_value(t, status, failure);
		testing.expect_value(t, correction, physics.Shape_Correction_Result{});
		state.fail_at = 0;
		result, status = physics.shape_distance_global_with_context(&scene.query, shape, a, sphere, b);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, result.geometry.distance, f32(2));
	}
}
