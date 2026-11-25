package extension_fixtures

import math "entasis:math"
import wide "entasis:internal/wide"

import core_math "core:math"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Custom_Sphere :: struct
{
	radius: f32,
}

custom_sphere_value :: #force_inline proc "contextless" (shape: rawptr) -> simulation.Sphere
{
	return {radius=(^Custom_Sphere)(shape).radius};
}

custom_sphere_bounds :: proc "contextless" (
shape: rawptr, orientation: math.Quaternion, registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	_ = registry;
	value: simulation.Sphere = custom_sphere_value(shape);
	if simulation.sphere_validate(value) != .Ok
	{
		return {}, .Invalid_Description;
	}
	return simulation.sphere_bounds(value, orientation), .Ok;
}

custom_sphere_inertia :: proc "contextless" (
shape: rawptr, registry: ^simulation.Shape_Registry, mass: f32,
) -> (simulation.Body_Inertia, simulation.Physics_Status)
{
	_ = registry;
	return simulation.sphere_inertia(custom_sphere_value(shape), mass);
}

custom_sphere_ray :: proc "contextless" (
shape: rawptr, pose_value: simulation.Rigid_Pose, ray_value: simulation.Tree_Ray,
registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	_ = registry;
	return simulation.sphere_ray_test(custom_sphere_value(shape), pose_value, ray_value);
}

custom_sphere_support :: proc "contextless" (
shape: rawptr, direction: math.Vector3, registry: ^simulation.Shape_Registry,
) -> (math.Vector3, simulation.Physics_Status)
{
	_ = registry;
	return simulation.sphere_support(custom_sphere_value(shape), direction);
}

custom_sphere_pair :: proc "contextless" (
shape_a, shape_b: rawptr,
pose_a, pose_b: simulation.Rigid_Pose,
speculative_margin: f32,
shapes: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, simulation.Physics_Status)
{
	a: simulation.Sphere = custom_sphere_value(shape_a);
	b: simulation.Sphere = custom_sphere_value(shape_b);
	return simulation.sphere_pair_test(&a, &b, pose_a, pose_b, speculative_margin, shapes);
}

custom_sphere_builtin_pair :: proc "contextless" (
shape_a, shape_b: rawptr,
pose_a, pose_b: simulation.Rigid_Pose,
speculative_margin: f32,
shapes: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, simulation.Physics_Status)
{
	a: simulation.Sphere = custom_sphere_value(shape_a);
	return simulation.sphere_pair_test(&a, shape_b, pose_a, pose_b, speculative_margin, shapes);
}

custom_sweep_radius :: #force_inline proc "contextless" (shape: rawptr, type_id: int) -> f32
{
	if type_id == simulation.SPHERE_TYPE_ID
	{
		return (^simulation.Sphere)(shape).radius;
	}
	return (^Custom_Sphere)(shape).radius;
}

custom_sphere_sweep :: proc "contextless" (
shape_a, shape_b: rawptr,
type_a, type_b: int,
pose_a, pose_b: simulation.Rigid_Pose,
velocity_a, velocity_b: simulation.Body_Velocity,
maximum_t, minimum_progression, convergence_threshold: f32,
maximum_iteration_count: int,
shapes: ^simulation.Shape_Registry,
collision_tasks: ^simulation.Collision_Task_Registry,
filter: simulation.Collision_Child_Filter_Proc,
user_context: rawptr,
) -> (simulation.Sweep_Result, simulation.Physics_Status)
{
	_, _, _, _, _ = minimum_progression, convergence_threshold, maximum_iteration_count, shapes, collision_tasks;
	_, _ = filter, user_context;
	radius: f32 = custom_sweep_radius(shape_a, type_a) + custom_sweep_radius(shape_b, type_b);
	position: math.Vector3 = math.vector3_subtract(pose_a.position, pose_b.position);
	velocity_value: math.Vector3 = math.vector3_subtract(velocity_a.linear, velocity_b.linear);
	c: f32 = math.vector3_dot(position, position) - radius * radius;
	t: f32 = f32(0);
	if c > 0
	{
		a: f32 = math.vector3_dot(velocity_value, velocity_value);
		if a <= 1e-20
		{
			return {state=.Miss, t0=maximum_t, t1=maximum_t, child_a=-1, child_b=-1}, .Ok;
		}
		b: f32 = math.vector3_dot(position, velocity_value);
		discriminant: f32 = b * b - a * c;
		if discriminant < 0
		{
			return {state=.Miss, t0=maximum_t, t1=maximum_t, child_a=-1, child_b=-1}, .Ok;
		}
		t = (-b - core_math.sqrt(discriminant)) / a;
		if t < 0 || t > maximum_t
		{
			return {state=.Miss, t0=maximum_t, t1=maximum_t, child_a=-1, child_b=-1}, .Ok;
		}
	}
	center_a: math.Vector3 = math.vector3_add(pose_a.position, math.vector3_scale(velocity_a.linear, t));
	center_b: math.Vector3 = math.vector3_add(pose_b.position, math.vector3_scale(velocity_b.linear, t));
	offset: math.Vector3 = math.vector3_subtract(center_a, center_b);
	distance: f32 = math.vector3_length(offset);
	normal: math.Vector3 = math.Vector3{1, 0, 0};
	if distance > 1e-20
	{
		normal = math.vector3_scale(offset, 1 / distance);
	}
	return {
		state=.Hit, t0=t, t1=t,
		location=math.vector3_add(center_b, math.vector3_scale(normal, custom_sweep_radius(shape_b, type_b))),
		normal=normal, child_a=-1, child_b=-1,
	}, .Ok;
}

custom_sphere_sweep_child :: proc "contextless" (
shape_a, shape_b: rawptr,
type_a, type_b: int,
parent_pose_a, parent_pose_b: simulation.Rigid_Pose,
local_pose_a, local_pose_b: simulation.Rigid_Pose,
velocity_a, velocity_b: simulation.Body_Velocity,
maximum_t, minimum_progression, convergence_threshold: f32,
maximum_iteration_count: int,
shapes: ^simulation.Shape_Registry,
collision_tasks: ^simulation.Collision_Task_Registry,
) -> (simulation.Sweep_Result, simulation.Physics_Status)
{
	return custom_sphere_sweep(
	shape_a, shape_b, type_a, type_b,
	simulation.rigid_pose_concatenate(local_pose_a, parent_pose_a),
	simulation.rigid_pose_concatenate(local_pose_b, parent_pose_b),
	velocity_a, velocity_b, maximum_t, minimum_progression,
	convergence_threshold, maximum_iteration_count,
	shapes, collision_tasks, nil, nil,
	);
}

custom_sphere_box_pair :: proc "contextless" (
a, b: rawptr, pa, pb: simulation.Rigid_Pose, margin: f32, shapes: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, simulation.Physics_Status)
{
	sphere: simulation.Sphere = custom_sphere_value(a);
	return simulation.sphere_box_test(&sphere, b, pa, pb, margin, shapes);
}

// includes the otherwise-missing custom-versus-built-in floor route
extension_register_sphere :: proc(world: ^physics.World) -> (physics.Shape_Type_ID, physics.Status)
{
	next: physics.Shape_Type_ID;
	next_status: physics.Status;
	next, next_status = physics.custom_shape_next_type_id(world);
	if next_status != .Ok
	{
		return {}, next_status;
	}
	id: physics.Shape_Type_ID;
	status: physics.Status;
	id, status = physics.custom_shape_register(world, physics.custom_shape_registration(
	Custom_Sphere, .Convex, custom_sphere_bounds, custom_sphere_inertia,
	custom_sphere_ray, custom_sphere_support, expected_type_id=next,
	));
	if status != .Ok
	{
		return {}, status;
	}
	_, status = physics.collision_task_register(world, physics.collision_task_convex(
	id, id, 16, .Sphere, custom_sphere_pair, custom_sphere_pair_wide,
	));
	if status != .Ok
	{
		return {}, status;
	}
	_, status = physics.collision_task_register(world, physics.collision_task_convex(
	id, physics.SHAPE_TYPE_SPHERE, 16, .Sphere, custom_sphere_builtin_pair,
	custom_sphere_pair_wide,
	));
	if status != .Ok
	{
		return {}, status;
	}
	_, status = physics.collision_task_register(world, physics.collision_task_convex(
	id, physics.SHAPE_TYPE_BOX, 16, .Sphere_Including, custom_sphere_box_pair,
	custom_sphere_box_wide,
	));
	if status != .Ok
	{
		return {}, status;
	}
	_, status = physics.sweep_task_register(world, physics.sweep_task_registration(
	id, id, custom_sphere_sweep, custom_sphere_sweep_child,
	));
	if status != .Ok
	{
		return {}, status;
	}
	_, status = physics.sweep_task_register(world, physics.sweep_task_registration(
	physics.SHAPE_TYPE_SPHERE, id, custom_sphere_sweep, custom_sphere_sweep_child,
	));
	if status != .Ok
	{
		return {}, status;
	}
	return id, .Ok;
}

// the built-in gather only fills typed payloads for built-in type IDs. a native
// custom task must pack its own raw shape pointers before invoking a wide kernel.
// reusing example 22's built-in callback directly would silently test empty data
custom_sphere_pair_wide :: proc "contextless" (
bundle: ^simulation.Collision_Convex_Wide_Bundle, _: ^simulation.Shape_Registry,
) -> (simulation.Collision_Wide_Manifold_Result, simulation.Physics_Status)
{
	a, b: simulation.Sphere_Wide;
	for lane in 0..<wide.PRODUCTION_LANE_COUNT
	{
		simulation.sphere_wide_write_slot_trusted(&a, lane, custom_sphere_value(bundle.shape_a[lane]));
		simulation.sphere_wide_write_slot_trusted(&b, lane, custom_sphere_value(bundle.shape_b[lane]));
	}
	wide_value: simulation.Convex_1_Contact_Manifold_Wide;
	status: simulation.Physics_Status;
	wide_value, status = simulation.sphere_pair_test_wide(a, b, bundle.speculative_margin, bundle.offset_b, bundle.count);
	return {kind=.One_Contact, one=wide_value}, status;
}

custom_sphere_box_wide :: proc "contextless" (
bundle: ^simulation.Collision_Convex_Wide_Bundle, _: ^simulation.Shape_Registry,
) -> (simulation.Collision_Wide_Manifold_Result, simulation.Physics_Status)
{
	a: simulation.Sphere_Wide;
	for lane in 0..<wide.PRODUCTION_LANE_COUNT
	{
		simulation.sphere_wide_write_slot_trusted(&a, lane, custom_sphere_value(bundle.shape_a[lane]));
	}
	wide_value: simulation.Convex_1_Contact_Manifold_Wide;
	status: simulation.Physics_Status;
	wide_value, status = simulation.sphere_box_test_wide(a, bundle.b.box, bundle.speculative_margin, bundle.offset_b, bundle.orientation_b, bundle.count);
	return {kind=.One_Contact, one=wide_value}, status;
}
