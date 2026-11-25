package precision_queries_tests

import math "entasis:math"

import core_math "core:math"
import "core:testing"
import physics "entasis:physics"

@(test)
global_distance_numeric_admission_errors_and_context_recovery :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	shape: physics.Shape_Handle = add_shape(t, &scene, .Sphere);
	good: physics.Global_Pose = {position={1e9 + 0.125, -1e9, 1e9}, orientation=math.quaternion_identity()};
	result: physics.Global_Shape_Distance_Result;
	status: physics.Status;
	for value in ([5]f64{core_math.inf_f64(1), -core_math.inf_f64(1), core_math.nan_f64(), core_math.F64_MAX, -core_math.F64_MAX})
	{
		for axis in 0 ..< 3
		{
			position: [3]f64 = {good.position.x, good.position.y, good.position.z};
			position[axis] = value;
			bad: physics.Global_Pose = {position={position[0], position[1], position[2]}, orientation=good.orientation};
			result, status = physics.shape_distance_global_with_context(&scene.query, shape, good, shape, bad);
			testing.expect_value(t, status, physics.Status.Invalid_Argument);
			testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
			result, status = physics.shape_distance_global_with_context(&scene.query, shape, bad, shape, good);
			testing.expect_value(t, status, physics.Status.Invalid_Argument);
			testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
			result, status = physics.shape_closest_point_global_with_context(&scene.query, bad.position, shape, good);
			testing.expect_value(t, status, physics.Status.Invalid_Argument);
			testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
			result, status = physics.shape_closest_point_global_with_context(&scene.query, good.position, shape, good);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, result.geometry.state, physics.Distance_Query_State.Intersecting);
		}
	}
	for orientation in ([4]math.Quaternion{{}, {0, 0, 0, 2}, {core_math.nan_f32(), 0, 0, 1}, {0, core_math.inf_f32(1), 0, 1}})
	{
		bad: physics.Global_Pose = good;
		bad.orientation = orientation;
		result, status = physics.shape_distance_global_with_context(&scene.query, shape, good, shape, bad);
		testing.expect_value(t, status, physics.Status.Invalid_Argument);
		testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
		result, status = physics.shape_distance_global_with_context(&scene.query, shape, bad, shape, good);
		testing.expect_value(t, status, physics.Status.Invalid_Argument);
		result, status = physics.shape_closest_point_global_with_context(&scene.query, good.position, shape, bad);
		testing.expect_value(t, status, physics.Status.Invalid_Argument);
	}
	for settings in ([5]physics.Distance_Query_Settings{{}, {core_math.nan_f32(), 1e-5, 128}, {1e-5, core_math.inf_f32(1), 128}, {1e-5, 1e-5, 0}, {1e-5, 1e-5, 4097}})
	{
		result, status = physics.shape_distance_global_with_context(&scene.query, shape, good, shape, good, settings);
		testing.expect_value(t, status, physics.Status.Invalid_Argument);
		result, status = physics.shape_closest_point_global_with_context(&scene.query, good.position, shape, good, settings);
		testing.expect_value(t, status, physics.Status.Invalid_Argument);
		result, status = physics.shape_penetration_global_with_context(&scene.query, shape, good, shape, good, settings);
		testing.expect_value(t, status, physics.Status.Invalid_Argument);
	}
	result, status = physics.shape_distance_global_with_context(&scene.query, {}, good, shape, good);
	testing.expect(t, status != .Ok);
	testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
	dead: physics.Query_Context;
	result, status = physics.shape_distance_global_with_context(&dead, shape, good, shape, good);
	testing.expect_value(t, status, physics.Status.Disposed);
	result, status = physics.shape_closest_point_global_with_context(&dead, good.position, shape, good);
	testing.expect_value(t, status, physics.Status.Disposed);
	result, status = physics.shape_penetration_global_with_context(&dead, shape, good, shape, good);
	testing.expect_value(t, status, physics.Status.Disposed);
	correction: physics.Shape_Correction_Result;
	correction, status = physics.shape_depenetrate_global_with_context(&dead, shape, good, shape, good);
	testing.expect_value(t, status, physics.Status.Disposed);
	testing.expect_value(t, correction, physics.Shape_Correction_Result{});
	_, _, status = physics.collidable_shape_global_pose_with_context(&dead, {});
	testing.expect_value(t, status, physics.Status.Disposed);
	result, status = physics.shape_distance_global_with_context(&scene.query, shape, good, shape, good);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.geometry.state, physics.Distance_Query_State.Intersecting);
}

@(test)
global_distance_explicit_epa_capacity_and_local_contracts :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	hull: physics.Shape_Handle = add_shape(t, &scene, .Hull);
	box: physics.Shape_Handle = add_shape(t, &scene, .Box);
	compound: physics.Shape_Handle = add_shape(t, &scene, .Big_Compound);
	a: physics.Global_Pose = {position={1e9 + 0.125, -1e9, 1e9}, orientation=math.quaternion_identity()};
	b: physics.Global_Pose = a;
	b.position.x += 0.75;
	result: physics.Global_Shape_Distance_Result;
	status: physics.Status;
	result, status = physics.shape_penetration_global_with_context(&scene.query, hull, a, hull, b);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
	// reserving the world must not create an implicit shared context owner
	testing.expect_value(t, physics.distance_query_reserve(&scene.world), physics.Status.Ok);
	result, status = physics.shape_penetration_global_with_context(&scene.query, hull, a, hull, b);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, physics.distance_query_reserve_with_context(&scene.query, {4, 4, 3}), physics.Status.Ok);
	result, status = physics.shape_penetration_global_with_context(&scene.query, hull, a, hull, b);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
	testing.expect_value(t, physics.distance_query_reserve_with_context(&scene.query, {512, 1024, 1024}), physics.Status.Ok);
	result, status = physics.shape_penetration_global_with_context(&scene.query, hull, a, hull, b);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.geometry.state, physics.Distance_Query_State.Penetrating);
	testing.expect(t, abs(result.geometry.depth - 0.25) < 1e-5);
	// same reserved scratch serves the old float API without changing its frame
	local: physics.Shape_Distance_Result;
	local, status = physics.shape_penetration_with_context(&scene.query, hull, physics.pose(), hull, physics.pose({0.75, 0, 0}));
	testing.expect_value(t, status, physics.Status.Ok);
	distance_expect_local(t, result, local, a.position);
	// high APIs must not silently promote unsupported composite penetration
	_, expected := physics.shape_penetration_with_context(&scene.query, box, physics.pose(), compound, physics.pose());
	result, status = physics.shape_penetration_global_with_context(&scene.query, box, a, compound, a);
	testing.expect_value(t, status, expected);
	testing.expect(t, status != .Ok);
	testing.expect_value(t, result, physics.Global_Shape_Distance_Result{});
	correction: physics.Shape_Correction_Result;
	_, expected = physics.shape_depenetrate_with_context(&scene.query, compound, physics.pose(), box, physics.pose());
	correction, status = physics.shape_depenetrate_global_with_context(&scene.query, compound, a, box, a);
	testing.expect_value(t, status, expected);
	testing.expect(t, status != .Ok);
	testing.expect_value(t, correction, physics.Shape_Correction_Result{});
	result, status = physics.shape_distance_global_with_context(&scene.query, hull, a, hull, b);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.geometry.state, physics.Distance_Query_State.Intersecting);
}
