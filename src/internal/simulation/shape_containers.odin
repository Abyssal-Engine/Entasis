// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"


Convex_Hull_Wide :: struct
{
	hulls: [wide.PRODUCTION_LANE_COUNT]^Convex_Hull,
}

Hull_Bounding_Plane_Bundle :: struct
{
	normal: wide.Vector3_Wide,
	offset: wide.F32x8,
}

Convex_Hull :: struct
{
	points:              memory.Buffer(wide.Vector3_Wide),
	bounding_planes:     memory.Buffer(Hull_Bounding_Plane_Bundle),
	face_start_indices:  memory.Buffer(i32),
	face_vertex_indices: memory.Buffer(i32),
	point_count:         i32,
}

Compound_Child :: struct
{
	local_position:    math.Vector3,
	local_orientation: math.Quaternion,
	shape_index:       Typed_Index,
}

Compound :: struct
{
	children: memory.Buffer(Compound_Child),
}

Big_Compound :: struct
{
	children:     memory.Buffer(Compound_Child),
	child_bounds: memory.Buffer(math.Bounding_Box),
	tree:         Tree,
}

Mesh :: struct
{
	triangles:      memory.Buffer(Triangle),
	triangle_bounds: memory.Buffer(math.Bounding_Box),
	tree:           Tree,
	scale:          math.Vector3,
}

shape_copy_buffer :: proc (
	pool: ^memory.Buffer_Pool, source: [^]$T, count: int,
	allocation: ^memory.Memory_Status = nil,
) -> (memory.Buffer(T), Physics_Status)
{
	if pool == nil || source == nil || count <= 0
	{
		return {}, .Invalid_Argument;
	}
	buffer, status := memory.buffer_pool_take_at_least(pool, T, count);
	if status != .Ok
	{
		return {}, physics_memory_status(status, allocation);
	}
	copy_status := memory.buffer_copy(
		memory.Buffer_View(T){memory=source, length=count, capacity=count}, 0, memory.buffer_view(buffer), 0, count,
	);
	if copy_status != .Ok
	{
		physics_return_buffer(pool, &buffer);
		return {}, physics_memory_status(copy_status);
	}
	buffer.length = i32(count);
	return buffer, .Ok;
}

mesh_tetrahedron_volume :: proc "contextless" (a, b, c: math.Vector3) -> f32
{
	return (1.0 / 6.0) * math.vector3_dot(math.vector3_cross(b, a), c);
}

mesh_tetrahedron_inertia_tensor :: proc "contextless" (a, b, c: math.Vector3, mass: f32) -> math.Symmetric3x3
{
	diagonal_scaling := mass * (6.0 / 60.0);
	off_scaling := mass * (6.0 / 120.0);
	return {
		diagonal_scaling * (
			a.y*a.y + a.z*a.z + b.y*b.y + b.z*b.z + c.y*c.y + c.z*c.z +
			b.y*c.y + b.z*c.z + a.y*(b.y+c.y) + a.z*(b.z+c.z)),
		off_scaling * (
			-2*b.x*b.y - 2*c.x*c.y - b.y*c.x - b.x*c.y -
			a.y*(b.x+c.x) - a.x*(2*a.y+b.y+c.y)),
		diagonal_scaling * (
			a.x*a.x + a.z*a.z + b.x*b.x + b.z*b.z + c.x*c.x + c.z*c.z +
			b.x*c.x + b.z*c.z + a.x*(b.x+c.x) + a.z*(b.z+c.z)),
		off_scaling * (
			-2*b.x*b.z - 2*c.x*c.z - b.z*c.x - b.x*c.z -
			a.z*(b.x+c.x) - a.x*(2*a.z+b.z+c.z)),
		off_scaling * (
			-2*b.y*b.z - 2*c.y*c.z - b.z*c.y - b.y*c.z -
			a.z*(b.y+c.y) - a.y*(2*a.z+b.z+c.z)),
		diagonal_scaling * (
			a.x*a.x + a.y*a.y + b.x*b.x + b.y*b.y + c.x*c.x + c.y*c.y +
			b.x*c.x + b.y*c.y + a.x*(b.x+c.x) + a.y*(b.y+c.y)),
	};
}
