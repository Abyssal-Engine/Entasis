package custom_shape

import math "entasis:math"

import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Custom_Sphere :: struct
{
	radius: f32,
}

value :: #force_inline proc "contextless" (shape: rawptr) -> simulation.Sphere
{
	return {radius=(^Custom_Sphere)(shape).radius};
}
bounds :: proc "contextless" (
	shape: rawptr,
	q: math.Quaternion,
	_: ^simulation.Shape_Registry
) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	v := value(shape);
	if simulation.sphere_validate(v) != .Ok
	{
		return {}, .Invalid_Description;
	}
	return simulation.sphere_bounds(v, q), .Ok;
}
inertia :: proc "contextless" (
	shape: rawptr,
	_: ^simulation.Shape_Registry,
	mass: f32
) -> (simulation.Body_Inertia, simulation.Physics_Status)
{
	return simulation.sphere_inertia(value(shape), mass);
}
ray_test :: proc "contextless" (
	shape: rawptr,
	pose: simulation.Rigid_Pose,
	ray: simulation.Tree_Ray,
	_: ^simulation.Shape_Registry
) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	return simulation.sphere_ray_test(value(shape), pose, ray);
}
support :: proc "contextless" (
	shape: rawptr,
	d: math.Vector3,
	_: ^simulation.Shape_Registry
) -> (math.Vector3, simulation.Physics_Status)
{
	return simulation.sphere_support(value(shape), d);
}
pair :: proc "contextless" (
	a,
	b: rawptr,
	pa,
	pb: simulation.Rigid_Pose,
	margin: f32,
	shapes: ^simulation.Shape_Registry
) -> (simulation.Convex_Contact_Manifold, simulation.Physics_Status)
{
	sa, sb := value(a), value(b);
	return simulation.sphere_pair_test(&sa, &sb, pa, pb, margin, shapes);
}

STEPS :: 1;
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	shape: physics.Shape_Handle,
	shape_value: Custom_Sphere,
	ray: physics.Ray,
	hit: physics.Ray_Hit,
	tick: int,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	c.description = description;
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	type_id: physics.Shape_Type_ID;
	type_id, status = physics.custom_shape_next_type_id(&c.world);
	if status != .Ok
	{
		return status;
	}
	registration: physics.Custom_Shape_Registration = physics.custom_shape_registration(
		Custom_Sphere, .Convex, bounds, inertia, ray_test, support, expected_type_id=type_id);
	_, status = physics.custom_shape_register(&c.world, registration);
	if status != .Ok
	{
		return status;
	}
	_, status = physics.collision_task_register(&c.world, physics.collision_task_convex(
		type_id, type_id, 16, .Sphere, pair, simulation.collision_task_execute_sphere_pair_wide));
	if status != .Ok
	{
		return status;
	}
	c.shape_value = {radius=1};
	c.shape, status = physics.custom_shape_add(&c.world, type_id, &c.shape_value);
	if status != .Ok
	{
		return status;
	}
	_, status = physics.static_add(&c.world, physics.static_body(c.shape, physics.pose()), .None);
	c.ray = physics.ray({-3, 0, 0}, {1, 0, 0}, 6);
	return status;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status;
	c.hit, status = physics.ray_cast_closest(&c.world, c.ray);
	if status == .Ok
	{
		c.tick += 1;
	}
	return status;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
