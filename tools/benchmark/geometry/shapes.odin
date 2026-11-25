package geometry

import workload "entasis_tools:benchmark/workload"

import physics "entasis:physics"
import cooking "entasis:cooking"

register_uncached_shape :: proc(world: ^physics.World, kind: workload.Shape, size: [3]f32) -> (physics.Shape_Handle, physics.Status)
{
	switch kind
	{
		case .Box: return physics.shape_add(world, physics.box(size[0], size[1], size[2]));
		case .Sphere: return physics.shape_add(world, physics.sphere(size[0] / 2));
		case .Capsule: return physics.shape_add(world, physics.capsule(size[0] / 2, size[1] - size[0]));
		case .Cylinder: return physics.shape_add(world, physics.cylinder(size[0] / 2, size[1]));
		case .Hull:
		cooker: cooking.Cooking_Context;
		if cooking.cooking_context_init(&cooker, 65_536) != .Ok
		{
			return {}, .Capacity_Missing;
		}
		x, y, z := size[0] / 2, size[1] / 2, size[2] / 2;
		points := [8]physics.Vector3{{-x, -y, -z}, {x, -y, -z}, {-x, y, -z}, {x, y, -z}, {-x, -y, z}, {x, -y, z}, {-x, y, z}, {x, y, z}};
		cooked, status := cooking.cook_hull(&cooker, points[:]);
		shape: physics.Shape_Handle;
		result := physics.Status.Ok;
		if status == .Ok
		{
			shape, result = cooking.cooked_hull_import(world, &cooked);
			if cooking.cooked_hull_destroy(&cooked) != .Ok && result == .Ok
			{
				result = .Invalid_Description;
			}
		}
		else
		{
			result = .Invalid_Argument;
		}
		if cooking.cooking_context_destroy(&cooker) != .Ok && result == .Ok
		{
			result = .Invalid_Description;
		}
		return shape, result;
	}
	unreachable();
}

register_dynamic :: proc(world: ^physics.World, cache: ^Shape_Cache, kind: workload.Shape, size: [3]f32, density: f32) -> (physics.Shape_Handle, physics.Body_Inertia, physics.Status)
{
	shape, status := register_shape(world, cache, kind, size);
	if status != .Ok
	{
		return {}, {}, status;
	}
	inertia, inertia_status := physics.shape_registered_inertia(world, shape, density * workload.shape_volume(kind, size));
	return shape, inertia, inertia_status;
}

// each workload registers at most four distinct shapes per world. the cache
// shares coincident custom cuboids as well as repeated floor/body instances
Shape_Entry :: struct
{
	kind: workload.Shape,
	size: [3]f32,
	handle: physics.Shape_Handle,
}
Shape_Cache :: struct
{
	entries: [4]Shape_Entry,
	count: int,
}
register_shape :: proc(world: ^physics.World, cache: ^Shape_Cache, kind: workload.Shape, size: [3]f32) -> (physics.Shape_Handle, physics.Status)
{
	for entry in cache.entries[:cache.count]
	{
		if entry.kind == kind && entry.size == size
		{
			return entry.handle, .Ok;
		}
	}
	handle, status := register_uncached_shape(world, kind, size);
	if status == .Ok
	{
		cache.entries[cache.count] = {kind, size, handle};
		cache.count += 1;
	}
	return handle, status;
}
