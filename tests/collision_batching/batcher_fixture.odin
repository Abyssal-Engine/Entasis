package collision_batching_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"
import "core:testing"
import simulation "entasis:internal/simulation"

Child_Callback_Mode :: enum u8
{
	Observe,
	Mutate,
	Fail,
}

Callback_Context :: struct
{
	results:              [64]simulation.Manifold_Result,
	pair_ids:             [64]i32,
	child_pair_ids:       [64]i32,
	child_as:             [64]i32,
	child_bs:             [64]i32,
	child_contact_counts: [64]i32,
	result_count:         int,
	child_count:          int,
	allowed_child:        i32,
	child_mode:           Child_Callback_Mode,
}

Custom_Wide_Shape :: struct
{
	radius: f32,
}

custom_wide_shape_bounds :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	_ = orientation;
	_ = registry;
	radius := (^Custom_Wide_Shape)(shape).radius;
	if radius <= 0
	{
		return {}, .Invalid_Description;
	}
	extent := math.Vector3{radius, radius, radius};
	return {min=math.vector3_negate(extent), max=extent, maximum_radius=radius}, .Ok;
}

custom_wide_shape_inertia :: proc "contextless" (
	shape: rawptr, registry: ^simulation.Shape_Registry, mass: f32,
) -> (simulation.Body_Inertia, simulation.Physics_Status)
{
	_ = registry;
	return simulation.sphere_inertia({(^Custom_Wide_Shape)(shape).radius}, mass);
}

custom_wide_shape_support :: proc "contextless" (
	shape: rawptr, direction: math.Vector3, registry: ^simulation.Shape_Registry,
) -> (math.Vector3, simulation.Physics_Status)
{
	_ = registry;
	return simulation.sphere_support({(^Custom_Wide_Shape)(shape).radius}, direction);
}

custom_wide_shape_ray :: proc "contextless" (
	shape: rawptr, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray, registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	_ = registry;
	return simulation.sphere_ray_test({(^Custom_Wide_Shape)(shape).radius}, pose, ray);
}

custom_scalar_collision_test :: proc "contextless" (
	shape_a, shape_b: rawptr, pose_a, pose_b: simulation.Rigid_Pose,
	speculative_margin: f32, shapes: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, simulation.Physics_Status)
{
	_ = shapes;
	a := simulation.Sphere{(^Custom_Wide_Shape)(shape_a).radius};
	b := simulation.Sphere{(^Custom_Wide_Shape)(shape_b).radius};
	return simulation.sphere_pair_test(&a, &b, pose_a, pose_b, speculative_margin, nil);
}

custom_wide_collision_test :: proc "contextless" (
	bundle: ^simulation.Collision_Convex_Wide_Bundle, shapes: ^simulation.Shape_Registry,
) -> (simulation.Collision_Wide_Manifold_Result, simulation.Physics_Status)
{
	_ = shapes;
	if bundle == nil || bundle.count <= 0 || bundle.count > wide.PRODUCTION_LANE_COUNT
	{
		return {}, .Invalid_Argument;
	}
	result := simulation.Collision_Wide_Manifold_Result{kind=.One_Contact};
	for lane in 0 ..< bundle.count
	{
		if bundle.shape_a[lane] == nil || bundle.shape_b[lane] == nil
		{
			return {}, .Invalid_Description;
		}
		a := (^Custom_Wide_Shape)(bundle.shape_a[lane]);
		b := (^Custom_Wide_Shape)(bundle.shape_b[lane]);
		offset_b := wide.vector3_wide_read_slot(bundle.offset_b, lane);
		source := simulation.Convex_Contact_Manifold{
			count=1,
			normal={1, 0, 0},
		};
		source.contacts[0] = {
			offset={a.radius, 0, 0},
			depth=a.radius+b.radius-offset_b.x,
			feature_id=i32(bundle.count*100+lane),
		};
		status := simulation.convex_1_manifold_wide_write_lane(&result.one, lane, source);
		if status != .Ok
		{
			return {}, status;
		}
	}
	return result, .Ok;
}

custom_wide_collision_failure_test :: proc "contextless" (
	bundle: ^simulation.Collision_Convex_Wide_Bundle, shapes: ^simulation.Shape_Registry,
) -> (simulation.Collision_Wide_Manifold_Result, simulation.Physics_Status)
{
	_ = bundle;
	_ = shapes;
	return {}, .Invalid_Description;
}

sphere_custom_scalar_collision_test :: proc "contextless" (
	shape_a, shape_b: rawptr, pose_a, pose_b: simulation.Rigid_Pose,
	speculative_margin: f32, shapes: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, simulation.Physics_Status)
{
	_ = shapes;
	a := (^simulation.Sphere)(shape_a);
	b := simulation.Sphere{(^Custom_Wide_Shape)(shape_b).radius};
	return simulation.sphere_pair_test(a, &b, pose_a, pose_b, speculative_margin, nil);
}

sphere_custom_wide_collision_test :: proc "contextless" (
	bundle: ^simulation.Collision_Convex_Wide_Bundle, shapes: ^simulation.Shape_Registry,
) -> (simulation.Collision_Wide_Manifold_Result, simulation.Physics_Status)
{
	_ = shapes;
	if bundle == nil || bundle.count <= 0 || bundle.count > wide.PRODUCTION_LANE_COUNT
	{
		return {}, .Invalid_Argument;
	}
	result := simulation.Collision_Wide_Manifold_Result{kind=.One_Contact};
	for lane in 0 ..< bundle.count
	{
		if bundle.shape_a[lane] == nil || bundle.shape_b[lane] == nil
		{
			return {}, .Invalid_Description;
		}
		a := (^simulation.Sphere)(bundle.shape_a[lane]);
		b := (^Custom_Wide_Shape)(bundle.shape_b[lane]);
		offset_b := wide.vector3_wide_read_slot(bundle.offset_b, lane);
		source := simulation.Convex_Contact_Manifold{count=1, normal={1, 0, 0}};
		source.contacts[0] = {
			offset={a.radius, 0, 0},
			depth=a.radius+b.radius-offset_b.x,
			feature_id=i32(5000+lane),
		};
		status := simulation.convex_1_manifold_wide_write_lane(&result.one, lane, source);
		if status != .Ok
		{
			return {}, status;
		}
	}
	return result, .Ok;
}

prepare_pool :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool)
{
	testing.expect_value(t, memory.buffer_pool_initialize(pool, 128), memory.Memory_Status.Ok);
	for power in 0 ..= 20
	{
		testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(pool, 131072, power), memory.Memory_Status.Ok);
	}
}

cube_hull_data :: proc() -> (points: [8]math.Vector3, face_starts: [6]i32, face_indices: [24]i32)
{
	points = {
		{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
		{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1},
	};
	face_starts = {0, 4, 8, 12, 16, 20};
	face_indices = {
		0, 3, 2, 1, 4, 5, 6, 7, 0, 4, 7, 3,
		1, 2, 6, 5, 0, 1, 5, 4, 3, 7, 6, 2,
	};
	return;
}

pair_completed :: proc "contextless" (
	user_context: rawptr, pair_id: i32, manifold: ^simulation.Manifold_Result,
) -> simulation.Physics_Status
{
	callback := (^Callback_Context)(user_context);
	if callback == nil || manifold == nil || callback.result_count >= len(callback.results)
	{
		return .Capacity_Missing;
	}
	callback.pair_ids[callback.result_count] = pair_id;
	callback.results[callback.result_count] = manifold^;
	callback.result_count += 1;
	return .Ok;
}

child_completed :: proc "contextless" (
	user_context: rawptr, pair_id, child_a, child_b: i32, manifold: ^simulation.Convex_Contact_Manifold,
) -> simulation.Physics_Status
{
	callback := (^Callback_Context)(user_context);
	if callback == nil || manifold == nil || callback.child_count >= len(callback.child_pair_ids)
	{
		return .Capacity_Missing;
	}
	callback.child_pair_ids[callback.child_count] = pair_id;
	callback.child_as[callback.child_count] = child_a;
	callback.child_bs[callback.child_count] = child_b;
	callback.child_contact_counts[callback.child_count] = manifold.count;
	callback.child_count += 1;
	switch callback.child_mode
	{
		case .Observe:
		case .Mutate:
			manifold.count = 1;
			manifold.normal = {0, 1, 0};
			manifold.contacts[0] = {
				offset={1, 0, 0},
				depth=1,
				feature_id=77,
			};
		case .Fail:
			return .Invalid_Description;
	}
	return .Ok;
}

allow_child :: proc "contextless" (
	user_context: rawptr, pair_id, child_a, child_b: i32,
) -> simulation.Collision_Testing_State
{
	_ = pair_id;
	_ = child_a;
	callback := (^Callback_Context)(user_context);
	if callback.allowed_child < 0 || callback.allowed_child == child_b
	{
		return .Allow;
	}
	return .Reject;
}
