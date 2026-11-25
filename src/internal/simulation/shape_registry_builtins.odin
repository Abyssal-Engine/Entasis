// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"


sphere_bounds_proc :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^Shape_Registry,
) -> (Shape_Bounds, Physics_Status)
{
	_ = registry;
	typed := (^Sphere)(shape);
	status := sphere_validate(typed^);
	if status != .Ok
	{
		return {}, status;
	}
	return sphere_bounds(typed^, orientation), .Ok;
}

sphere_inertia_proc :: proc "contextless" (
	shape: rawptr,
	registry: ^Shape_Registry,
	mass: f32
) -> (Body_Inertia, Physics_Status)
{
	_ = registry;
	return sphere_inertia((^Sphere)(shape)^, mass);
}

sphere_ray_proc :: proc "contextless" (
	shape: rawptr,
	pose: Rigid_Pose,
	ray: Tree_Ray,
	registry: ^Shape_Registry
) -> (Shape_Ray_Hit, Physics_Status)
{
	_ = registry;
	return sphere_ray_test((^Sphere)(shape)^, pose, ray);
}

sphere_support_proc :: proc "contextless" (
	shape: rawptr,
	direction: math.Vector3,
	registry: ^Shape_Registry
) -> (math.Vector3, Physics_Status)
{
	_ = registry;
	return sphere_support((^Sphere)(shape)^, direction);
}

capsule_bounds_proc :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^Shape_Registry,
) -> (Shape_Bounds, Physics_Status)
{
	_ = registry;
	typed := (^Capsule)(shape);
	status := capsule_validate(typed^);
	if status != .Ok
	{
		return {}, status;
	}
	return capsule_bounds(typed^, orientation), .Ok;
}

capsule_inertia_proc :: proc "contextless" (
	shape: rawptr,
	registry: ^Shape_Registry,
	mass: f32
) -> (Body_Inertia, Physics_Status)
{
	_ = registry;
	return capsule_inertia((^Capsule)(shape)^, mass);
}

capsule_ray_proc :: proc "contextless" (
	shape: rawptr,
	pose: Rigid_Pose,
	ray: Tree_Ray,
	registry: ^Shape_Registry
) -> (Shape_Ray_Hit, Physics_Status)
{
	_ = registry;
	return capsule_ray_test((^Capsule)(shape)^, pose, ray);
}

capsule_support_proc :: proc "contextless" (
	shape: rawptr,
	direction: math.Vector3,
	registry: ^Shape_Registry
) -> (math.Vector3, Physics_Status)
{
	_ = registry;
	return capsule_support((^Capsule)(shape)^, direction);
}

box_bounds_proc :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^Shape_Registry,
) -> (Shape_Bounds, Physics_Status)
{
	_ = registry;
	typed := (^Box)(shape);
	status := box_validate(typed^);
	if status != .Ok
	{
		return {}, status;
	}
	return box_bounds(typed^, orientation), .Ok;
}

box_inertia_proc :: proc "contextless" (
	shape: rawptr,
	registry: ^Shape_Registry,
	mass: f32
) -> (Body_Inertia, Physics_Status)
{
	_ = registry;
	return box_inertia((^Box)(shape)^, mass);
}

box_ray_proc :: proc "contextless" (
	shape: rawptr,
	pose: Rigid_Pose,
	ray: Tree_Ray,
	registry: ^Shape_Registry
) -> (Shape_Ray_Hit, Physics_Status)
{
	_ = registry;
	return box_ray_test((^Box)(shape)^, pose, ray);
}

box_support_proc :: proc "contextless" (
	shape: rawptr,
	direction: math.Vector3,
	registry: ^Shape_Registry
) -> (math.Vector3, Physics_Status)
{
	_ = registry;
	return box_support((^Box)(shape)^, direction);
}

triangle_bounds_proc :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^Shape_Registry,
) -> (Shape_Bounds, Physics_Status)
{
	_ = registry;
	typed := (^Triangle)(shape);
	status := triangle_validate(typed^);
	if status != .Ok
	{
		return {}, status;
	}
	return triangle_bounds(typed^, orientation), .Ok;
}

triangle_inertia_proc :: proc "contextless" (
	shape: rawptr,
	registry: ^Shape_Registry,
	mass: f32
) -> (Body_Inertia, Physics_Status)
{
	_ = registry;
	return triangle_inertia((^Triangle)(shape)^, mass);
}

triangle_ray_proc :: proc "contextless" (
	shape: rawptr,
	pose: Rigid_Pose,
	ray: Tree_Ray,
	registry: ^Shape_Registry
) -> (Shape_Ray_Hit, Physics_Status)
{
	_ = registry;
	return triangle_ray_test((^Triangle)(shape)^, pose, ray);
}

triangle_support_proc :: proc "contextless" (
	shape: rawptr,
	direction: math.Vector3,
	registry: ^Shape_Registry
) -> (math.Vector3, Physics_Status)
{
	_ = registry;
	return triangle_support((^Triangle)(shape)^, direction);
}

cylinder_bounds_proc :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^Shape_Registry,
) -> (Shape_Bounds, Physics_Status)
{
	_ = registry;
	typed := (^Cylinder)(shape);
	status := cylinder_validate(typed^);
	if status != .Ok
	{
		return {}, status;
	}
	return cylinder_bounds(typed^, orientation), .Ok;
}

cylinder_inertia_proc :: proc "contextless" (
	shape: rawptr,
	registry: ^Shape_Registry,
	mass: f32
) -> (Body_Inertia, Physics_Status)
{
	_ = registry;
	return cylinder_inertia((^Cylinder)(shape)^, mass);
}

cylinder_ray_proc :: proc "contextless" (
	shape: rawptr,
	pose: Rigid_Pose,
	ray: Tree_Ray,
	registry: ^Shape_Registry
) -> (Shape_Ray_Hit, Physics_Status)
{
	_ = registry;
	return cylinder_ray_test((^Cylinder)(shape)^, pose, ray);
}

cylinder_support_proc :: proc "contextless" (
	shape: rawptr,
	direction: math.Vector3,
	registry: ^Shape_Registry
) -> (math.Vector3, Physics_Status)
{
	_ = registry;
	return cylinder_support((^Cylinder)(shape)^, direction);
}

convex_hull_bounds_proc :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^Shape_Registry,
) -> (Shape_Bounds, Physics_Status)
{
	_ = registry;
	typed := (^Convex_Hull)(shape);
	status := convex_hull_validate(typed);
	if status != .Ok
	{
		return {}, status;
	}
	return convex_hull_bounds(typed, orientation), .Ok;
}

convex_hull_inertia_proc :: proc "contextless" (
	shape: rawptr,
	registry: ^Shape_Registry,
	mass: f32
) -> (Body_Inertia, Physics_Status)
{
	_ = registry;
	return convex_hull_inertia((^Convex_Hull)(shape), mass);
}

convex_hull_ray_proc :: proc "contextless" (
	shape: rawptr,
	pose: Rigid_Pose,
	ray: Tree_Ray,
	registry: ^Shape_Registry
) -> (Shape_Ray_Hit, Physics_Status)
{
	_ = registry;
	return convex_hull_ray_test((^Convex_Hull)(shape), pose, ray);
}

convex_hull_support_proc :: proc "contextless" (
	shape: rawptr,
	direction: math.Vector3,
	registry: ^Shape_Registry
) -> (math.Vector3, Physics_Status)
{
	_ = registry;
	return convex_hull_support((^Convex_Hull)(shape), direction);
}

convex_hull_dispose_proc :: proc (shape: rawptr, pool: ^memory.Buffer_Pool) -> Physics_Status
{
	return convex_hull_dispose((^Convex_Hull)(shape), pool);
}

compound_bounds_proc :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^Shape_Registry,
) -> (Shape_Bounds, Physics_Status)
{
	return compound_bounds((^Compound)(shape), orientation, registry);
}

compound_inertia_proc :: proc "contextless" (
	shape: rawptr,
	registry: ^Shape_Registry,
	mass: f32
) -> (Body_Inertia, Physics_Status)
{
	_, _, _ = shape, registry, mass;
	return {}, .Invalid_Argument;
}

compound_ray_proc :: proc "contextless" (
	shape: rawptr,
	pose: Rigid_Pose,
	ray: Tree_Ray,
	registry: ^Shape_Registry
) -> (Shape_Ray_Hit, Physics_Status)
{
	return compound_ray_test((^Compound)(shape).children, pose, ray, registry);
}

compound_support_proc :: proc "contextless" (
	shape: rawptr,
	direction: math.Vector3,
	registry: ^Shape_Registry
) -> (math.Vector3, Physics_Status)
{
	_ = shape;
	_ = direction;
	_ = registry;
	return {}, .Invalid_Argument;
}

compound_dispose_proc :: proc (shape: rawptr, pool: ^memory.Buffer_Pool) -> Physics_Status
{
	return compound_dispose((^Compound)(shape), pool);
}

big_compound_bounds_proc :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^Shape_Registry,
) -> (Shape_Bounds, Physics_Status)
{
	_ = registry;
	return big_compound_bounds((^Big_Compound)(shape), orientation), .Ok;
}

big_compound_inertia_proc :: proc "contextless" (
	shape: rawptr,
	registry: ^Shape_Registry,
	mass: f32
) -> (Body_Inertia, Physics_Status)
{
	_, _, _ = shape, registry, mass;
	return {}, .Invalid_Argument;
}

big_compound_ray_proc :: proc "contextless" (
	shape: rawptr,
	pose: Rigid_Pose,
	ray: Tree_Ray,
	registry: ^Shape_Registry
) -> (Shape_Ray_Hit, Physics_Status)
{
	return compound_ray_test((^Big_Compound)(shape).children, pose, ray, registry);
}

big_compound_support_proc :: proc "contextless" (
	shape: rawptr,
	direction: math.Vector3,
	registry: ^Shape_Registry
) -> (math.Vector3, Physics_Status)
{
	_ = shape;
	_ = direction;
	_ = registry;
	return {}, .Invalid_Argument;
}

big_compound_dispose_proc :: proc (shape: rawptr, pool: ^memory.Buffer_Pool) -> Physics_Status
{
	return big_compound_dispose((^Big_Compound)(shape), pool);
}

mesh_bounds_proc :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^Shape_Registry,
) -> (Shape_Bounds, Physics_Status)
{
	_ = registry;
	mesh := (^Mesh)(shape);
	if mesh.triangles.memory == nil || mesh.triangles.length <= 0
	{
		return {}, .Invalid_Description;
	}
	return mesh_bounds(mesh, orientation), .Ok;
}

mesh_inertia_proc :: proc "contextless" (
	shape: rawptr,
	registry: ^Shape_Registry,
	mass: f32
) -> (Body_Inertia, Physics_Status)
{
	_ = registry;
	return mesh_closed_inertia((^Mesh)(shape), mass);
}

mesh_ray_proc :: proc "contextless" (
	shape: rawptr,
	pose: Rigid_Pose,
	ray: Tree_Ray,
	registry: ^Shape_Registry
) -> (Shape_Ray_Hit, Physics_Status)
{
	_ = registry;
	return mesh_ray_test((^Mesh)(shape), pose, ray);
}

mesh_support_proc :: proc "contextless" (
	shape: rawptr,
	direction: math.Vector3,
	registry: ^Shape_Registry
) -> (math.Vector3, Physics_Status)
{
	_ = registry;
	mesh := (^Mesh)(shape);
	if mesh.triangles.memory == nil || mesh.triangles.length <= 0 || math.vector3_length_squared(direction) <= 1e-20
	{
		return {}, .Invalid_Argument;
	}
	best := math.vector3_multiply(mesh.triangles.memory[0].a, mesh.scale);
	best_dot := math.vector3_dot(best, direction);
	for index in 0 ..< mesh.triangles.length
	{
		triangle := mesh.triangles.memory[index];
		vertices := [3]math.Vector3{
			math.vector3_multiply(triangle.a, mesh.scale),
			math.vector3_multiply(triangle.b, mesh.scale),
			math.vector3_multiply(triangle.c, mesh.scale),
		};
		for vertex in vertices
		{
			candidate_dot := math.vector3_dot(vertex, direction);
			if candidate_dot > best_dot
			{
				best = vertex;
				best_dot = candidate_dot;
			}
		}
	}
	return best, .Ok;
}

mesh_dispose_proc :: proc (shape: rawptr, pool: ^memory.Buffer_Pool) -> Physics_Status
{
	return mesh_dispose((^Mesh)(shape), pool);
}
