package public_api_tests

import math "entasis:math"
import wide "entasis:internal/wide"

import "core:testing"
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
	value := custom_sphere_value(shape);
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

// custom IDs do not populate built-in packed lanes. this fixture's radius
// payload is explicitly gathered before calling the existing sphere SIMD kernel
custom_sphere_pair_wide :: proc "contextless" (bundle:^simulation.Collision_Convex_Wide_Bundle, registry:^simulation.Shape_Registry) -> (simulation.Collision_Wide_Manifold_Result, simulation.Physics_Status)
{
	_=registry;
	a, b:simulation.Sphere_Wide;
	for lane in 0..<wide.PRODUCTION_LANE_COUNT
	{
		simulation.sphere_wide_write_slot_trusted(&a, lane, custom_sphere_value(bundle.shape_a[lane]));
		simulation.sphere_wide_write_slot_trusted(&b, lane, custom_sphere_value(bundle.shape_b[lane]));
	}
	wide_value, status:=simulation.sphere_pair_test_wide(a, b, bundle.speculative_margin, bundle.offset_b, bundle.count);
	return {kind=.One_Contact, one=wide_value}, status;
}

custom_sphere_pair :: proc "contextless" (
	shape_a, shape_b: rawptr,
	pose_a, pose_b: simulation.Rigid_Pose,
	speculative_margin: f32,
	shapes: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, simulation.Physics_Status)
{
	a := custom_sphere_value(shape_a);
	b := custom_sphere_value(shape_b);
	return simulation.sphere_pair_test(&a, &b, pose_a, pose_b, speculative_margin, shapes);
}

custom_sphere_builtin_pair :: proc "contextless" (
	shape_a, shape_b: rawptr,
	pose_a, pose_b: simulation.Rigid_Pose,
	speculative_margin: f32,
	shapes: ^simulation.Shape_Registry,
) -> (simulation.Convex_Contact_Manifold, simulation.Physics_Status)
{
	a := custom_sphere_value(shape_a);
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
	radius := custom_sweep_radius(shape_a, type_a) + custom_sweep_radius(shape_b, type_b);
	position := math.vector3_subtract(pose_a.position, pose_b.position);
	velocity_value := math.vector3_subtract(velocity_a.linear, velocity_b.linear);
	c := math.vector3_dot(position, position) - radius * radius;
	t := f32(0);
	if c > 0
	{
		a := math.vector3_dot(velocity_value, velocity_value);
		if a <= 1e-20
		{
			return {state=.Miss, t0=maximum_t, t1=maximum_t, child_a=-1, child_b=-1}, .Ok;
		}
		b := math.vector3_dot(position, velocity_value);
		discriminant := b * b - a * c;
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
	center_a := math.vector3_add(pose_a.position, math.vector3_scale(velocity_a.linear, t));
	center_b := math.vector3_add(pose_b.position, math.vector3_scale(velocity_b.linear, t));
	offset := math.vector3_subtract(center_a, center_b);
	distance := math.vector3_length(offset);
	normal := math.Vector3{1, 0, 0};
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

register_custom_sphere :: proc(
	t: ^testing.T, world: ^physics.World,
) -> (physics.Shape_Type_ID, physics.Status)
{
	next_id, next_status := physics.custom_shape_next_type_id(world);
	if !testing.expect_value(t, next_status, physics.Status.Ok)
	{
		return {}, next_status;
	}
	registration := physics.custom_shape_registration(
		Custom_Sphere,
		.Convex,
		custom_sphere_bounds,
		custom_sphere_inertia,
		custom_sphere_ray,
		custom_sphere_support,
		expected_type_id=next_id,
	);
	type_id, status := physics.custom_shape_register(world, registration);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return {}, status;
	}
	if !testing.expect_value(t, type_id, next_id)
	{
		return {}, .Invalid_Description;
	}
	_, status = physics.collision_task_register(
		world,
		physics.collision_task_convex(
			type_id,
			type_id,
			16,
			.Sphere,
			custom_sphere_pair,
			custom_sphere_pair_wide
		),
	);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return {}, status;
	}
	_, status = physics.collision_task_register(
		world,
		physics.collision_task_convex(
			type_id,
			physics.SHAPE_TYPE_SPHERE,
			16,
			.Sphere,
			custom_sphere_builtin_pair,
			custom_sphere_pair_wide
		),
	);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return {}, status;
	}
	_, status = physics.sweep_task_register(
		world,
		physics.sweep_task_registration(type_id, type_id, custom_sphere_sweep, custom_sphere_sweep_child)
	);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return {}, status;
	}
	_, status = physics.sweep_task_register(
		world,
		physics.sweep_task_registration(
			physics.SHAPE_TYPE_SPHERE,
			type_id,
			custom_sphere_sweep,
			custom_sphere_sweep_child
		)
	);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return {}, status;
	}
	return type_id, .Ok;
}

@(test)
custom_shape_registration_ray_collision_and_sweep_use_registered_tasks :: proc(t: ^testing.T)
{
	description := small_world_description();
	description.gravity = {};
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	type_id, registration_status := register_custom_sphere(t, &world);
	if registration_status != .Ok
	{
		return;
	}
	custom_shape := Custom_Sphere{radius=1};
	custom_handle, custom_status := physics.custom_shape_add(&world, type_id, &custom_shape);
	if !testing.expect_value(t, custom_status, physics.Status.Ok)
	{
		return;
	}
	_, static_status := physics.static_add(
		&world, physics.static_body(custom_handle, physics.pose({0, 0, 0})), .None,
	);
	if !testing.expect_value(t, static_status, physics.Status.Ok)
	{
		return;
	}
	hit, ray_status := physics.ray_cast_closest(
		&world, physics.ray({-4, 0, 0}, {1, 0, 0}, 10),
	);
	if !testing.expect_value(t, ray_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, hit.t > 2.9 && hit.t < 3.1);
	built_in_handle, sphere_status := physics.shape_add(&world, physics.sphere(0.5));
	if !testing.expect_value(t, sphere_status, physics.Status.Ok)
	{
		return;
	}
	sweep_hit, sweep_status := physics.sweep_closest(
		&world,
		built_in_handle,
		physics.pose({-4, 0, 0}),
		physics.velocity({1, 0, 0}),
		10,
	);
	if !testing.expect_value(t, sweep_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, sweep_hit.sweep.t0 > 2.4 && sweep_hit.sweep.t0 < 2.6);
	hits: [4]physics.Overlap_Hit;
	overlap_count, overlap_status := physics.overlap_all(
		&world, built_in_handle, physics.pose({0, 0.5, 0}), hits[:],
	);
	testing.expect_value(t, overlap_status, physics.Status.Ok);
	testing.expect_value(t, overlap_count, 1);
}

@(test)
custom_shape_registration_rejects_wrong_order_and_late_registration :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	next_id, status := physics.custom_shape_next_type_id(&world);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	wrong := physics.custom_shape_registration(
		Custom_Sphere, .Convex, custom_sphere_bounds, custom_sphere_inertia,
		custom_sphere_ray, custom_sphere_support,
		expected_type_id=physics.Shape_Type_ID(int(next_id) + 1),
	);
	_, status = physics.custom_shape_register(&world, wrong);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
	{
		return;
	}
	valid := physics.custom_shape_registration(
		Custom_Sphere, .Convex, custom_sphere_bounds, custom_sphere_inertia,
		custom_sphere_ray, custom_sphere_support,
	);
	_, status = physics.custom_shape_register(&world, valid);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
}

@(test)
custom_shape_registration_reports_fixed_registry_capacity :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	for expected in physics.BUILT_IN_SHAPE_TYPE_COUNT ..< physics.MAXIMUM_SHAPE_TYPE_COUNT
	{
		next_id, next_status := physics.custom_shape_next_type_id(&world);
		if !testing.expect_value(t, next_status, physics.Status.Ok)
		{
			return;
		}
		if !testing.expect_value(t, int(next_id), expected)
		{
			return;
		}
		registration := physics.custom_shape_registration(
			Custom_Sphere, .Convex,
			custom_sphere_bounds, custom_sphere_inertia,
			custom_sphere_ray, custom_sphere_support,
			expected_type_id=next_id,
		);
		registered, register_status := physics.custom_shape_register(&world, registration);
		if !testing.expect_value(t, register_status, physics.Status.Ok)
		{
			return;
		}
		if !testing.expect_value(t, registered, next_id)
		{
			return;
		}
	}
	next_id, next_status := physics.custom_shape_next_type_id(&world);
	testing.expect_value(t, next_status, physics.Status.Capacity_Missing);
	testing.expect_value(t, next_id, physics.SHAPE_TYPE_INVALID);
	registration := physics.custom_shape_registration(
		Custom_Sphere, .Convex,
		custom_sphere_bounds, custom_sphere_inertia,
		custom_sphere_ray, custom_sphere_support,
	);
	_, register_status := physics.custom_shape_register(&world, registration);
	testing.expect_value(t, register_status, physics.Status.Capacity_Missing);
}
