// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"

import core_math "core:math"

MESH_CLOSED_MINIMUM_VOLUME :: 1e-10;

mesh_create_admit_backing :: proc (
	pool: ^memory.Buffer_Pool, triangle_count: int, backing: ^memory.Backing_Budget,
) -> Physics_Status
{
	slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	for status in ([2]memory.Memory_Status{
		memory.buffer_pool_count_resize_slot(memory.Buffer(Triangle){}, triangle_count, &slots),
		memory.buffer_pool_count_resize_slot(memory.Buffer(math.Bounding_Box){}, triangle_count, &slots),
	})
	{
		if status != .Ok
		{
			return physics_memory_status(status);
		}
	}
	tree_status: Physics_Status = tree_count_initial_slots(triangle_count, &slots);
	if tree_status != .Ok
	{
		return tree_status;
	}
	required: u64;
	status: memory.Memory_Status;
	required, status = memory.buffer_pool_additional_backing_bytes(pool, slots[:]);
	if status != .Ok
	{
		return physics_memory_status(status);
	}
	if required > backing.available
	{
		backing.required = required;
		return .Capacity_Missing;
	}
	return .Ok;
}

mesh_create :: proc (
	mesh: ^Mesh, triangles: [^]Triangle, triangle_count: int, scale: math.Vector3, pool: ^memory.Buffer_Pool,
	backing: ^memory.Backing_Budget = nil,
) -> Physics_Status
{
	if mesh == nil || pool == nil || triangles == nil || triangle_count <= 0 ||
		constraint_vector3_finite(scale) == .Missing ||
		abs(scale.x) <= 1e-20 || abs(scale.y) <= 1e-20 || abs(scale.z) <= 1e-20
	{
		return .Invalid_Description;
	}
	for index in 0 ..< triangle_count
	{
		if triangle_validate(triangles[index]) != .Ok
		{
			return .Invalid_Description;
		}
	}
	if backing != nil && backing.available != max(u64)
	{
		status: Physics_Status = mesh_create_admit_backing(pool, triangle_count, backing);
		if status != .Ok
		{
			return status;
		}
	}
	allocation: ^memory.Memory_Status = &backing.allocation if backing != nil else nil;
	buffer, status := shape_copy_buffer(pool, triangles, triangle_count, allocation);
	if status != .Ok
	{
		return status;
	}
	bounds_buffer, bounds_status := memory.buffer_pool_take_at_least(pool, math.Bounding_Box, triangle_count);
	if bounds_status != .Ok
	{
		physics_return_buffer(pool, &buffer);
		return physics_memory_status(bounds_status, allocation);
	}
	bounds_buffer.length = i32(triangle_count);
	for index in 0 ..< triangle_count
	{
		triangle := triangles[index];
		a := math.vector3_multiply(triangle.a, scale);
		b := math.vector3_multiply(triangle.b, scale);
		c := math.vector3_multiply(triangle.c, scale);
		if constraint_vector3_finite(a) == .Missing || constraint_vector3_finite(b) == .Missing ||
			constraint_vector3_finite(c) == .Missing
		{
			physics_return_buffer(pool, &bounds_buffer);
			physics_return_buffer(pool, &buffer);
			return .Invalid_Description;
		}
		bounds_buffer.memory[index] = {
			min=math.vector3_min(a, math.vector3_min(b, c)),
			max=math.vector3_max(a, math.vector3_max(b, c)),
		};
	}
	tree: Tree;
	tree_status := tree_initialize(&tree, triangle_count, pool, allocation);
	if tree_status != .Ok
	{
		physics_return_buffer(pool, &bounds_buffer);
		physics_return_buffer(pool, &buffer);
		return tree_status;
	}
	build_status := tree_build(&tree, bounds_buffer.memory, triangle_count);
	if build_status != .Ok
	{
		_ = tree_dispose(&tree);
		physics_return_buffer(pool, &bounds_buffer);
		physics_return_buffer(pool, &buffer);
		return build_status;
	}
	mesh^ = {triangles=buffer, triangle_bounds=bounds_buffer, tree=tree, scale=scale};
	return .Ok;
}

mesh_dispose :: proc (mesh: ^Mesh, pool: ^memory.Buffer_Pool) -> Physics_Status
{
	if mesh == nil || pool == nil || mesh.triangles.memory == nil
	{
		return .Disposed;
	}
	_ = tree_dispose(&mesh.tree);
	physics_return_buffer(pool, &mesh.triangle_bounds);
	physics_return_buffer(pool, &mesh.triangles);
	mesh^ = {};
	return .Ok;
}

mesh_bounds :: proc "contextless" (mesh: ^Mesh, orientation: math.Quaternion) -> Shape_Bounds
{
	result := Shape_Bounds{
		min={f32(core_math.F32_MAX), f32(core_math.F32_MAX), f32(core_math.F32_MAX)},
		max={-f32(core_math.F32_MAX), -f32(core_math.F32_MAX), -f32(core_math.F32_MAX)},
	};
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
			world := math.quaternion_transform(vertex, orientation);
			result.min = math.vector3_min(result.min, world);
			result.max = math.vector3_max(result.max, world);
			result.maximum_radius = max(result.maximum_radius, math.vector3_length(vertex));
		}
	}
	// Mesh geometry is not implicitly recentered around the local origin
	result.maximum_angular_expansion = 2 * result.maximum_radius;
	return result;
}

mesh_closed_inertia :: proc "contextless" (mesh: ^Mesh, mass: f32) -> (Body_Inertia, Physics_Status)
{
	if mesh == nil || mesh.triangles.memory == nil || mesh.triangles.length <= 0 ||
		constraint_positive_finite(mass) == .Missing
	{
		return {}, .Invalid_Argument;
	}
	volume: f32;
	summed: math.Symmetric3x3;
	for index in 0 ..< mesh.triangles.length
	{
		triangle := mesh.triangles.memory[index];
		a := math.vector3_multiply(triangle.a, mesh.scale);
		b := math.vector3_multiply(triangle.b, mesh.scale);
		c := math.vector3_multiply(triangle.c, mesh.scale);
		tetrahedron_volume := mesh_tetrahedron_volume(a, b, c);
		volume += tetrahedron_volume;
		summed = math.symmetric3x3_add(summed, mesh_tetrahedron_inertia_tensor(a, b, c, tetrahedron_volume));
	}
	if abs(volume) <= MESH_CLOSED_MINIMUM_VOLUME
	{
		return {}, .Invalid_Description;
	}
	if volume < 0
	{
		volume = -volume;
		summed = math.symmetric3x3_scale(summed, -1);
	}
	return shape_inertia_from_tensor(math.symmetric3x3_scale(summed, mass / volume), mass);
}

mesh_open_inertia :: proc "contextless" (mesh: ^Mesh, mass: f32) -> (Body_Inertia, Physics_Status)
{
	if mesh == nil || mesh.triangles.memory == nil || mesh.triangles.length <= 0 ||
		constraint_positive_finite(mass) == .Missing
	{
		return {}, .Invalid_Argument;
	}
	total_area: f32;
	summed: math.Symmetric3x3;
	for index in 0 ..< mesh.triangles.length
	{
		triangle := mesh.triangles.memory[index];
		triangle.a = math.vector3_multiply(triangle.a, mesh.scale);
		triangle.b = math.vector3_multiply(triangle.b, mesh.scale);
		triangle.c = math.vector3_multiply(triangle.c, mesh.scale);
		area := 0.5 * math.vector3_length(math.vector3_cross(
			math.vector3_subtract(triangle.b, triangle.a), math.vector3_subtract(triangle.c, triangle.a),
		));
		total_area += area;
		summed = math.symmetric3x3_add(summed, triangle_inertia_tensor(triangle, area));
	}
	if total_area <= 1e-10
	{
		return {}, .Invalid_Description;
	}
	return shape_inertia_from_tensor(math.symmetric3x3_scale(summed, mass / total_area), mass);
}

mesh_closed_center_of_mass :: proc "contextless" (
	mesh: ^Mesh,
) -> (volume: f32, center: math.Vector3, status: Physics_Status)
{
	if mesh == nil || mesh.triangles.memory == nil || mesh.triangles.length <= 0
	{
		return 0, {}, .Invalid_Argument;
	}
	scale: [3]f64 = {f64(mesh.scale.x), f64(mesh.scale.y), f64(mesh.scale.z)};
	anchor := mesh.triangles.memory[0].a;
	origin: [3]f64 = {f64(anchor.x), f64(anchor.y), f64(anchor.z)};
	origin *= scale;
	volume64: f64;
	first: [3]f64;
	for index in 0 ..< mesh.triangles.length
	{
		triangle := mesh.triangles.memory[index];
		a: [3]f64 = {f64(triangle.a.x), f64(triangle.a.y), f64(triangle.a.z)};
		b: [3]f64 = {f64(triangle.b.x), f64(triangle.b.y), f64(triangle.b.z)};
		c: [3]f64 = {f64(triangle.c.x), f64(triangle.c.y), f64(triangle.c.z)};
		a, b, c = a * scale - origin, b * scale - origin, c * scale - origin;
		// retain clockwise signed volume while keeping tetrahedra near the mesh
		tetrahedron_volume: f64 = ((b[1]*a[2] - b[2]*a[1])*c[0] +
			(b[2]*a[0] - b[0]*a[2])*c[1] + (b[0]*a[1] - b[1]*a[0])*c[2]) / 6;
		volume64 += tetrahedron_volume;
		first += (a + b + c) * tetrahedron_volume;
	}
	if abs(volume64) <= MESH_CLOSED_MINIMUM_VOLUME
	{
		return 0, {}, .Invalid_Description;
	}
	center64: [3]f64 = origin + first / (volume64 * 4);
	volume = f32(volume64);
	center = {f32(center64[0]), f32(center64[1]), f32(center64[2])};
	if constraint_finite(volume) == .Missing || constraint_vector3_finite(center) == .Missing
	{
		return 0, {}, .Invalid_Description;
	}
	return volume, center, .Ok;
}

mesh_open_center_of_mass :: proc "contextless" (
	mesh: ^Mesh,
) -> (center: math.Vector3, status: Physics_Status)
{
	if mesh == nil || mesh.triangles.memory == nil || mesh.triangles.length <= 0
	{
		return {}, .Invalid_Argument;
	}
	total_area: f32;
	for index in 0 ..< mesh.triangles.length
	{
		triangle := mesh.triangles.memory[index];
		a := math.vector3_multiply(triangle.a, mesh.scale);
		b := math.vector3_multiply(triangle.b, mesh.scale);
		c := math.vector3_multiply(triangle.c, mesh.scale);
		area := 0.5 * math.vector3_length(math.vector3_cross(
			math.vector3_subtract(b, a), math.vector3_subtract(c, a),
		));
		total_area += area;
		center = math.vector3_add(center, math.vector3_scale(
			math.vector3_add(math.vector3_add(a, b), c), area,
		));
	}
	if total_area <= 1e-10
	{
		return {}, .Invalid_Description;
	}
	return math.vector3_scale(center, 1 / (total_area * 3)), .Ok;
}

mesh_inertia_offset :: #force_inline proc "contextless" (
	mass: f32, offset: math.Vector3,
) -> math.Symmetric3x3
{
	squared := math.vector3_multiply(offset, offset);
	diagonal := squared.x + squared.y + squared.z;
	return {
		mass * (squared.x - diagonal),
		mass * (offset.x * offset.y),
		mass * (squared.y - diagonal),
		mass * (offset.x * offset.z),
		mass * (offset.y * offset.z),
		mass * (squared.z - diagonal),
	};
}

mesh_recenter :: proc "contextless" (
	mesh: ^Mesh, center: math.Vector3,
) -> Physics_Status
{
	if mesh == nil || mesh.triangles.memory == nil || mesh.triangles.length <= 0 ||
		mesh.scale.x == 0 || mesh.scale.y == 0 || mesh.scale.z == 0
	{
		return .Invalid_Argument;
	}
	scaled_offset := math.Vector3{
		center.x / mesh.scale.x,
		center.y / mesh.scale.y,
		center.z / mesh.scale.z,
	};
	for index in 0 ..< mesh.triangles.length
	{
		triangle := &mesh.triangles.memory[index];
		triangle.a = math.vector3_subtract(triangle.a, scaled_offset);
		triangle.b = math.vector3_subtract(triangle.b, scaled_offset);
		triangle.c = math.vector3_subtract(triangle.c, scaled_offset);
	}
	for index in 0 ..< mesh.triangle_bounds.length
	{
		bounds := &mesh.triangle_bounds.memory[index];
		bounds.min = math.vector3_subtract(bounds.min, center);
		bounds.max = math.vector3_subtract(bounds.max, center);
	}
	for index in 0 ..< mesh.tree.node_count
	{
		node := &mesh.tree.nodes.memory[index];
		node.a.min = tree_position_subtract(node.a.min, tree_position_from_local(center));
		node.a.max = tree_position_subtract(node.a.max, tree_position_from_local(center));
		node.b.min = tree_position_subtract(node.b.min, tree_position_from_local(center));
		node.b.max = tree_position_subtract(node.b.max, tree_position_from_local(center));
	}
	return .Ok;
}

mesh_closed_inertia_recenter :: proc "contextless" (
	mesh: ^Mesh, mass: f32,
) -> (inertia: Body_Inertia, center: math.Vector3, status: Physics_Status)
{
	if constraint_positive_finite(mass) == .Missing
	{
		return {}, {}, .Invalid_Argument;
	}
	_, computed_center, center_status := mesh_closed_center_of_mass(mesh);
	if center_status != .Ok
	{
		return {}, {}, center_status;
	}
	scale: [3]f64 = {f64(mesh.scale.x), f64(mesh.scale.y), f64(mesh.scale.z)};
	center64: [3]f64 = {f64(computed_center.x), f64(computed_center.y), f64(computed_center.z)};
	volume: f64;
	diagonal: [3]f64;
	off_diagonal: [3]f64;
	for index in 0 ..< mesh.triangles.length
	{
		triangle := mesh.triangles.memory[index];
		a: [3]f64 = {f64(triangle.a.x), f64(triangle.a.y), f64(triangle.a.z)};
		b: [3]f64 = {f64(triangle.b.x), f64(triangle.b.y), f64(triangle.b.z)};
		c: [3]f64 = {f64(triangle.c.x), f64(triangle.c.y), f64(triangle.c.z)};
		a, b, c = a * scale - center64, b * scale - center64, c * scale - center64;
		tetrahedron_volume: f64 = ((b[1]*a[2] - b[2]*a[1])*c[0] +
			(b[2]*a[0] - b[0]*a[2])*c[1] + (b[0]*a[1] - b[1]*a[0])*c[2]) / 6;
		volume += tetrahedron_volume;
		sum: [3]f64 = a + b + c;
		// integrate moments about the published f32 center before any inversion
		diagonal += (a*a + b*b + c*c + sum*sum) * (tetrahedron_volume / 20);
		off_diagonal[0] += (a[0]*a[1] + b[0]*b[1] + c[0]*c[1] + sum[0]*sum[1]) * (tetrahedron_volume / 20);
		off_diagonal[1] += (a[0]*a[2] + b[0]*b[2] + c[0]*c[2] + sum[0]*sum[2]) * (tetrahedron_volume / 20);
		off_diagonal[2] += (a[1]*a[2] + b[1]*b[2] + c[1]*c[2] + sum[1]*sum[2]) * (tetrahedron_volume / 20);
	}
	if abs(volume) <= MESH_CLOSED_MINIMUM_VOLUME
	{
		return {}, {}, .Invalid_Description;
	}
	factor: f64 = f64(mass) / volume;
	tensor: math.Symmetric3x3 = {
		f32((diagonal[1] + diagonal[2]) * factor), f32(-off_diagonal[0] * factor),
		f32((diagonal[0] + diagonal[2]) * factor), f32(-off_diagonal[1] * factor),
		f32(-off_diagonal[2] * factor), f32((diagonal[0] + diagonal[1]) * factor),
	};
	values: [6]f32 = {tensor.xx, tensor.yx, tensor.yy, tensor.zx, tensor.zy, tensor.zz};
	for value in values
	{
		if constraint_finite(value) == .Missing
		{
			return {}, {}, .Invalid_Description;
		}
	}
	tensor_scale: f32 = max(tensor.xx, max(tensor.yy, tensor.zz));
	if constraint_positive_finite(tensor_scale) == .Missing
	{
		return {}, {}, .Invalid_Description;
	}
	normalized: math.Symmetric3x3 = {
		tensor.xx / tensor_scale, tensor.yx / tensor_scale, tensor.yy / tensor_scale,
		tensor.zx / tensor_scale, tensor.zy / tensor_scale, tensor.zz / tensor_scale,
	};
	inertia, status = shape_inertia_from_tensor(normalized, mass);
	if status != .Ok
	{
		return {}, {}, status;
	}
	inverse := &inertia.inverse_inertia_tensor;
	inverse^ = {
		inverse.xx / tensor_scale, inverse.yx / tensor_scale, inverse.yy / tensor_scale,
		inverse.zx / tensor_scale, inverse.zy / tensor_scale, inverse.zz / tensor_scale,
	};
	values = {inverse.xx, inverse.yx, inverse.yy, inverse.zx, inverse.zy, inverse.zz};
	for value in values
	{
		if constraint_finite(value) == .Missing
		{
			return {}, {}, .Invalid_Description;
		}
	}
	if constraint_positive_finite(inertia.inverse_mass) == .Missing
	{
		return {}, {}, .Invalid_Description;
	}
	status = mesh_recenter(mesh, computed_center);
	if status != .Ok
	{
		return {}, {}, status;
	}
	return inertia, computed_center, .Ok;
}

mesh_open_inertia_recenter :: proc "contextless" (
	mesh: ^Mesh, mass: f32,
) -> (inertia: Body_Inertia, center: math.Vector3, status: Physics_Status)
{
	if constraint_positive_finite(mass) == .Missing
	{
		return {}, {}, .Invalid_Argument;
	}
	computed_center, center_status := mesh_open_center_of_mass(mesh);
	if center_status != .Ok
	{
		return {}, {}, center_status;
	}
	origin_inertia, inertia_status := mesh_open_inertia(mesh, mass);
	if inertia_status != .Ok
	{
		return {}, {}, inertia_status;
	}
	origin_tensor := math.symmetric3x3_invert(origin_inertia.inverse_inertia_tensor);
	recentered_tensor := math.symmetric3x3_add(origin_tensor, mesh_inertia_offset(mass, computed_center));
	inertia, status = shape_inertia_from_tensor(recentered_tensor, mass);
	if status != .Ok
	{
		return {}, {}, status;
	}
	status = mesh_recenter(mesh, computed_center);
	if status != .Ok
	{
		return {}, {}, status;
	}
	return inertia, computed_center, .Ok;
}
