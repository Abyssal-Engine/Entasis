package convex_shards

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:intrinsics"
import core_math "core:math"
import simulation "entasis:internal/simulation"

Geometry :: enum u8
{
	Cube8,
	Skew8,
	Tetra4,
	Icosa12,
	Hex12,
	Prism32,
	Mixed,
}
GEOMETRY_NAMES :: [Geometry]string{
	.Cube8="cube8", .Skew8="skew8", .Tetra4="tetra4", .Icosa12="icosa12",
	.Hex12="hex12", .Prism32="prism32", .Mixed="mixed",
};
BANK_COUNT :: int(Geometry.Mixed);

Hull_Info :: struct
{
	points, faces, maximum_face: int,
	top, bottom: math.Vector3,
	payload_bytes: u64,
}
Hull_Bank :: struct
{
	pool: memory.Buffer_Pool,
	hulls: [BANK_COUNT]simulation.Convex_Hull,
	info: [BANK_COUNT]Hull_Info,
	created: int,
}

hull_payload_bytes :: proc "contextless" (hull: ^simulation.Convex_Hull) -> u64
{
	return u64(size_of(simulation.Convex_Hull)) +
		u64(hull.points.length) * u64(size_of(wide.Vector3_Wide)) +
		u64(hull.bounding_planes.length) * u64(size_of(simulation.Hull_Bounding_Plane_Bundle)) +
		u64(hull.face_start_indices.length + hull.face_vertex_indices.length) * 4;
}

hull_info :: proc "contextless" (hull: ^simulation.Convex_Hull) -> Hull_Info
{
	info: Hull_Info = {points=int(hull.point_count), faces=int(hull.face_start_indices.length),
		payload_bytes=hull_payload_bytes(hull)};
	low, high: f32 = core_math.F32_MAX, -core_math.F32_MAX;
	for index: int = 0; index < info.points; index += 1
	{
		point: math.Vector3 = simulation.convex_hull_get_point(hull, index);
		low, high = min(low, point.y), max(high, point.y);
	}
	top_count, bottom_count: int;
	// the centroid of each horizontal support feature gives matched face/edge/vertex contact
	for index: int = 0; index < info.points; index += 1
	{
		point: math.Vector3 = simulation.convex_hull_get_point(hull, index);
		if abs(point.y-high) < 1e-5
		{
			info.top = math.vector3_add(info.top, point);
			top_count += 1;
		}
		if abs(point.y-low) < 1e-5
		{
			info.bottom = math.vector3_add(info.bottom, point);
			bottom_count += 1;
		}
	}
	info.top = math.vector3_scale(info.top, 1/f32(top_count));
	info.bottom = math.vector3_scale(info.bottom, 1/f32(bottom_count));
	for face: int = 0; face < info.faces; face += 1
	{
		start, end: int;
		status: simulation.Physics_Status;
		start, end, status = simulation.convex_hull_face_range(hull, face);
		if status != .Ok
		{
			return {};
		}
		info.maximum_face = max(info.maximum_face, end-start);
	}
	return info;
}

bank_create :: proc(bank: ^Hull_Bank) -> simulation.Physics_Status
{
	if memory.buffer_pool_initialize(&bank.pool, 4096) != .Ok
	{
		return .Capacity_Missing;
	}
	for kind: int = 0; kind < BANK_COUNT; kind += 1
	{
		points: [32]math.Vector3;
		count: int;
		switch Geometry(kind)
		{
		case .Cube8, .Skew8:
			corners: [8]math.Vector3 = {
				{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
				{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1},
			};
			count = len(corners);
			intrinsics.mem_copy_non_overlapping(&points[0], &corners[0], size_of(corners));
			if Geometry(kind) == .Skew8
			{
				for &point in points[:count]
				{
					point.x += 0.25*point.y + 0.11*point.z;
				}
			}
		case .Tetra4:
			count = 4;
			points[0] = {0, 1.5, 0};
			for index: int = 0; index < 3; index += 1
			{
				angle: f64 = f64(index)*2*core_math.PI/3;
				points[index+1] = {f32(core_math.cos(angle)), -0.5, f32(core_math.sin(angle))};
			}
		case .Icosa12:
			phi: f32 = f32((1+core_math.sqrt(5.0))*0.5);
			vertices: [12]math.Vector3 = {
				{0, -1, -phi}, {0, -1, phi}, {0, 1, -phi}, {0, 1, phi},
				{-1, -phi, 0}, {-1, phi, 0}, {1, -phi, 0}, {1, phi, 0},
				{-phi, 0, -1}, {-phi, 0, 1}, {phi, 0, -1}, {phi, 0, 1},
			};
			count = len(vertices);
			intrinsics.mem_copy_non_overlapping(&points[0], &vertices[0], size_of(vertices));
		case .Hex12, .Prism32:
			sides: int = 6;
			if Geometry(kind) == .Prism32
			{
				sides = 16;
			}
			count = 2*sides;
			for index: int = 0; index < sides; index += 1
			{
				angle: f64 = f64(index)*2*core_math.PI/f64(sides);
				points[index] = {f32(core_math.cos(angle)), -1, f32(core_math.sin(angle))};
				points[index+sides] = {points[index].x, 1, points[index].z};
			}
		case .Mixed:
			unreachable();
		}
		center: math.Vector3;
		status: simulation.Physics_Status;
		status = simulation.convex_hull_create_from_point_cloud(&bank.hulls[kind], &center, &points[0], count, &bank.pool);
		if status != .Ok
		{
			return status;
		}
		bank.created += 1;
		bank.info[kind] = hull_info(&bank.hulls[kind]);
		if bank.info[kind].points != count || bank.info[kind].faces < 4 ||
			(Geometry(kind) == .Hex12 && bank.info[kind].maximum_face != 6) ||
			(Geometry(kind) == .Prism32 && bank.info[kind].maximum_face != 16)
		{
			return .Invalid_Description;
		}
	}
	return .Ok;
}

bank_dispose :: proc(bank: ^Hull_Bank)
{
	for index: int = 0; index < bank.created; index += 1
	{
		_ = simulation.convex_hull_dispose(&bank.hulls[index], &bank.pool);
	}
	_ = memory.buffer_pool_dispose(&bank.pool);
	bank^ = {};
}

// copy the prepared payload, not merely its header. the four source buffers and padding
// remain bit-identical while every clone owns disjoint pool allocations
hull_copy :: proc(destination, source: ^simulation.Convex_Hull, pool: ^memory.Buffer_Pool) -> simulation.Physics_Status
{
	status: simulation.Physics_Status;
	destination.points, status = simulation.shape_copy_buffer(pool, source.points.memory, int(source.points.length));
	if status != .Ok
	{
		return status;
	}
	destination.bounding_planes, status = simulation.shape_copy_buffer(pool, source.bounding_planes.memory, int(source.bounding_planes.length));
	if status == .Ok
	{
		destination.face_start_indices, status = simulation.shape_copy_buffer(pool, source.face_start_indices.memory, int(source.face_start_indices.length));
	}
	if status == .Ok
	{
		destination.face_vertex_indices, status = simulation.shape_copy_buffer(pool, source.face_vertex_indices.memory, int(source.face_vertex_indices.length));
	}
	if status != .Ok
	{
		_ = simulation.convex_hull_dispose(destination, pool);
		return status;
	}
	destination.point_count = source.point_count;
	return .Ok;
}
