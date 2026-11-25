// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:simd"

CONVEX_HULL_MINIMUM_VOLUME :: f32(1e-10);

convex_hull_get_point :: #force_inline proc "contextless" (hull: ^Convex_Hull, point_index: int) -> math.Vector3
{
	bundle_index := point_index / wide.PRODUCTION_LANE_COUNT;
	lane := point_index % wide.PRODUCTION_LANE_COUNT;
	return wide.vector3_wide_read_slot(hull.points.memory[bundle_index], lane);
}

convex_hull_get_face_plane :: #force_inline proc "contextless" (
	hull: ^Convex_Hull, face_index: int,
) -> (normal: math.Vector3, offset: f32)
{
	bundle_index := face_index / wide.PRODUCTION_LANE_COUNT;
	lane := face_index % wide.PRODUCTION_LANE_COUNT;
	bundle := hull.bounding_planes.memory[bundle_index];
	return wide.vector3_wide_read_slot(bundle.normal, lane), simd.extract(bundle.offset, lane);
}

// the complete oriented area defines the face plane, independently of face size
// widen before subtracting and scale the area before computing its unit normal
convex_hull_face_normal :: proc "contextless" (
	points: [^]math.Vector3, face: []i32,
) -> (math.Vector3, Physics_Status)
{
	anchor: math.Vector3 = points[face[0]];
	origin: [3]f64 = {f64(anchor.x), f64(anchor.y), f64(anchor.z)};
	previous: math.Vector3 = points[face[1]];
	previous_offset: [3]f64 = {f64(previous.x)-origin.x, f64(previous.y)-origin.y, f64(previous.z)-origin.z};
	area: [3]f64;
	for index: int = 2; index < len(face); index += 1
	{
		point: math.Vector3 = points[face[index]];
		offset: [3]f64 = {f64(point.x)-origin.x, f64(point.y)-origin.y, f64(point.z)-origin.z};
		area += [3]f64{
			previous_offset.y*offset.z-previous_offset.z*offset.y,
			previous_offset.z*offset.x-previous_offset.x*offset.z,
			previous_offset.x*offset.y-previous_offset.y*offset.x,
		};
		previous_offset = offset;
	}
	maximum: f64;
	for value in area
	{
		if !(abs(value) <= core_math.F64_MAX)
		{
			return {}, .Invalid_Description;
		}
		maximum = max(maximum, abs(value));
	}
	if maximum == 0
	{
		return {}, .Invalid_Description;
	}
	area /= maximum;
	length: f64 = core_math.sqrt((area.x*area.x+area.y*area.y)+area.z*area.z);
	area /= length;
	return {f32(area.x), f32(area.y), f32(area.z)}, .Ok;
}

convex_hull_create :: proc (
	hull: ^Convex_Hull,
	points: [^]math.Vector3, point_count: int,
	face_start_indices: [^]i32, face_count: int,
	face_vertex_indices: [^]i32, face_vertex_count: int,
	pool: ^memory.Buffer_Pool,
	allocation: ^memory.Memory_Status = nil,
) -> Physics_Status
{
	if hull == nil || pool == nil || points == nil || point_count < 4 ||
		face_start_indices == nil || face_count < 4 || face_vertex_indices == nil || face_vertex_count < 12
	{
		return .Invalid_Description;
	}
	previous_start := -1;
	for face_index in 0 ..< face_count
	{
		start := int(face_start_indices[face_index]);
		end := face_vertex_count;
		if face_index + 1 < face_count
		{
			end = int(face_start_indices[face_index + 1]);
		}
		if start <= previous_start || start < 0 || end - start < 3 || end > face_vertex_count
		{
			return .Invalid_Description;
		}
		for index in start ..< end
		{
			if face_vertex_indices[index] < 0 || int(face_vertex_indices[index]) >= point_count
			{
				return .Invalid_Description;
			}
		}
		previous_start = start;
	}
	point_bundle_count := (point_count + wide.PRODUCTION_LANE_COUNT - 1) / wide.PRODUCTION_LANE_COUNT;
	point_buffer, point_status := memory.buffer_pool_take(pool, wide.Vector3_Wide, point_bundle_count);
	if point_status != .Ok
	{
		return physics_memory_status(point_status, allocation);
	}
	_ = memory.buffer_clear(point_buffer, 0, point_bundle_count);
	for point_index in 0 ..< point_bundle_count * wide.PRODUCTION_LANE_COUNT
	{
		point := points[0];
		if point_index < point_count
		{
			point = points[point_index];
		}
		wide.vector3_wide_write_slot(
			&point_buffer.memory[point_index / wide.PRODUCTION_LANE_COUNT],
			point_index % wide.PRODUCTION_LANE_COUNT, point,
		);
	}
	plane_bundle_count := (face_count + wide.PRODUCTION_LANE_COUNT - 1) / wide.PRODUCTION_LANE_COUNT;
	bounding_planes, plane_status := memory.buffer_pool_take(pool, Hull_Bounding_Plane_Bundle, plane_bundle_count);
	if plane_status != .Ok
	{
		physics_return_buffer(pool, &point_buffer);
		return physics_memory_status(plane_status, allocation);
	}
	_ = memory.buffer_clear(bounding_planes, 0, plane_bundle_count);
	for face_index in 0 ..< plane_bundle_count * wide.PRODUCTION_LANE_COUNT
	{
		normal: math.Vector3;
		offset := -f32(core_math.F32_MAX);
		if face_index < face_count
		{
			start: int = int(face_start_indices[face_index]);
			end: int = face_vertex_count;
			if face_index+1 < face_count
			{
				end = int(face_start_indices[face_index+1]);
			}
			normal_status: Physics_Status;
			normal, normal_status = convex_hull_face_normal(points, face_vertex_indices[start:end]);
			if normal_status != .Ok
			{
				physics_return_buffer(pool, &bounding_planes);
				physics_return_buffer(pool, &point_buffer);
				return normal_status;
			}
			a: math.Vector3 = points[face_vertex_indices[start]];
			offset = f32((f64(normal.x)*f64(a.x)+f64(normal.y)*f64(a.y))+f64(normal.z)*f64(a.z));
			if !(abs(offset) <= core_math.F32_MAX)
			{
				physics_return_buffer(pool, &bounding_planes);
				physics_return_buffer(pool, &point_buffer);
				return .Invalid_Description;
			}
		}
		bundle_index := face_index / wide.PRODUCTION_LANE_COUNT;
		lane := face_index % wide.PRODUCTION_LANE_COUNT;
		wide.vector3_wide_write_slot(&bounding_planes.memory[bundle_index].normal, lane, normal);
		bounding_planes.memory[bundle_index].offset = simd.replace(
			bounding_planes.memory[bundle_index].offset, lane, offset,
		);
	}
	face_start_buffer, face_status := shape_copy_buffer(pool, face_start_indices, face_count, allocation);
	if face_status != .Ok
	{
		physics_return_buffer(pool, &bounding_planes);
		physics_return_buffer(pool, &point_buffer);
		return face_status;
	}
	face_vertex_buffer, vertex_status := shape_copy_buffer(pool, face_vertex_indices, face_vertex_count, allocation);
	if vertex_status != .Ok
	{
		physics_return_buffer(pool, &face_start_buffer);
		physics_return_buffer(pool, &bounding_planes);
		physics_return_buffer(pool, &point_buffer);
		return vertex_status;
	}
	hull^ = {
		points=point_buffer,
		bounding_planes=bounding_planes,
		face_start_indices=face_start_buffer,
		face_vertex_indices=face_vertex_buffer,
		point_count=i32(point_count),
	};
	return .Ok;
}

convex_hull_dispose :: proc (hull: ^Convex_Hull, pool: ^memory.Buffer_Pool) -> Physics_Status
{
	if hull == nil || pool == nil || hull.points.memory == nil
	{
		return .Disposed;
	}
	physics_return_buffer(pool, &hull.face_vertex_indices);
	physics_return_buffer(pool, &hull.face_start_indices);
	physics_return_buffer(pool, &hull.bounding_planes);
	physics_return_buffer(pool, &hull.points);
	hull^ = {};
	return .Ok;
}

convex_hull_validate :: proc "contextless" (hull: ^Convex_Hull) -> Physics_Status
{
	if hull == nil || hull.points.memory == nil || hull.point_count < 4 ||
		hull.bounding_planes.memory == nil || hull.bounding_planes.length <= 0 ||
		hull.face_start_indices.memory == nil || hull.face_start_indices.length < 4 ||
		hull.face_vertex_indices.memory == nil || hull.face_vertex_indices.length < 12
	{
		return .Invalid_Description;
	}
	return .Ok;
}

convex_hull_bounds :: proc "contextless" (hull: ^Convex_Hull, orientation: math.Quaternion) -> Shape_Bounds
{
	orientation_wide: wide.Quaternion_Wide = wide.quaternion_wide_broadcast(orientation);
	orientation_matrix: wide.Matrix3x3_Wide = wide.matrix3x3_wide_from_quaternion(orientation_wide);
	min_wide: wide.Vector3_Wide = wide.vector3_wide_broadcast({f32(core_math.F32_MAX), f32(core_math.F32_MAX), f32(core_math.F32_MAX)});
	max_wide: wide.Vector3_Wide = wide.vector3_wide_broadcast({-f32(core_math.F32_MAX), -f32(core_math.F32_MAX), -f32(core_math.F32_MAX)});
	maximum_radius_squared_wide: wide.F32x8 = wide.F32x8(0);
	for bundle_index: int = 0; bundle_index < int(hull.points.length); bundle_index += 1
	{
		point: wide.Vector3_Wide = hull.points.memory[bundle_index];
		world: wide.Vector3_Wide = wide.matrix3x3_wide_transform(point, orientation_matrix);
		min_wide = wide.vector3_wide_min(min_wide, world);
		max_wide = wide.vector3_wide_max(max_wide, world);
		radius_squared: wide.F32x8 = wide.vector3_wide_length_squared(point);
		maximum_radius_squared_wide = simd.max(maximum_radius_squared_wide, radius_squared);
	}
	min_bound: math.Vector3 = wide.vector3_wide_read_slot(min_wide, 0);
	max_bound: math.Vector3 = wide.vector3_wide_read_slot(max_wide, 0);
	maximum_radius_squared: f32 = simd.extract(maximum_radius_squared_wide, 0);
	for lane: int = 1; lane < wide.PRODUCTION_LANE_COUNT; lane += 1
	{
		min_bound = math.vector3_min(min_bound, wide.vector3_wide_read_slot(min_wide, lane));
		max_bound = math.vector3_max(max_bound, wide.vector3_wide_read_slot(max_wide, lane));
		maximum_radius_squared = max(maximum_radius_squared, simd.extract(maximum_radius_squared_wide, lane));
	}
	// a vertex minimum is not an inner radius. the producer stores normalized
	// outward face planes. mask its negative sentinel offsets in the last bundle
	last_plane_bundle: int = int(hull.bounding_planes.length) - 1;
	last_plane_count: int = int(hull.face_start_indices.length) - last_plane_bundle * wide.PRODUCTION_LANE_COUNT;
	minimum_offset_wide: wide.F32x8 = simd.select(
		simd.lanes_lt(wide.F32x8{0, 1, 2, 3, 4, 5, 6, 7}, wide.F32x8(f32(last_plane_count))),
		hull.bounding_planes.memory[last_plane_bundle].offset, wide.F32x8(f32(core_math.F32_MAX)),
	);
	for bundle_index: int = 0; bundle_index < last_plane_bundle; bundle_index += 1
	{
		minimum_offset_wide = simd.min(minimum_offset_wide, hull.bounding_planes.memory[bundle_index].offset);
	}
	// valid face offsets are finite. an explicit min tree avoids the generic
	// reduction's serial NaN-preserving lane extraction in this compiler
	minimum_offset_wide = simd.min(minimum_offset_wide, simd.shuffle(
		minimum_offset_wide, minimum_offset_wide, 4, 5, 6, 7, 0, 1, 2, 3,
	));
	minimum_offset_wide = simd.min(minimum_offset_wide, simd.shuffle(
		minimum_offset_wide, minimum_offset_wide, 2, 3, 0, 1, 6, 7, 4, 5,
	));
	minimum_offset_wide = simd.min(minimum_offset_wide, simd.shuffle(
		minimum_offset_wide, minimum_offset_wide, 1, 0, 3, 2, 5, 4, 7, 6,
	));
	minimum_offset: f32 = simd.extract(minimum_offset_wide, 0);
	// round the outer radius outward and the plane-derived inner radius inward.
	// the scale-relative allowance covers normalized-plane/dot-product rounding.
	// an uncertain or outside origin must not receive the contained-origin cap
	maximum_radius: f32 = core_math.sqrt(maximum_radius_squared) * (1 + 4 * core_math.F32_EPSILON);
	minimum_radius: f32 = minimum_offset - 16 * core_math.F32_EPSILON * maximum_radius;
	maximum_angular_expansion: f32 = 2 * maximum_radius;
	if minimum_radius > 0
	{
		// every orientation contains the inner sphere and lies in the outer one
		maximum_angular_expansion = maximum_radius - minimum_radius;
	}
	return {
		min=min_bound,
		max=max_bound,
		maximum_radius=maximum_radius,
		maximum_angular_expansion=maximum_angular_expansion,
	};
}

convex_hull_wide_bounds :: proc "contextless" (
	shape: Convex_Hull_Wide, orientation: wide.Quaternion_Wide,
) -> (min_bound, max_bound: wide.Vector3_Wide, status: Physics_Status)
{
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		if convex_hull_validate(shape.hulls[lane]) != .Ok
		{
			return {}, {}, .Invalid_Description;
		}
		bounds := convex_hull_bounds(shape.hulls[lane], wide.quaternion_wide_read_slot(orientation, lane));
		wide.vector3_wide_write_slot(&min_bound, lane, bounds.min);
		wide.vector3_wide_write_slot(&max_bound, lane, bounds.max);
	}
	return min_bound, max_bound, .Ok;
}

convex_hull_support_trusted :: proc "contextless" (
	hull: ^Convex_Hull,
	direction: math.Vector3,
) -> math.Vector3
{
	direction_wide := wide.vector3_wide_broadcast(direction);
	best_points := hull.points.memory[0];
	best_dots := wide.vector3_wide_dot(best_points, direction_wide);
	for bundle_index in 1 ..< int(hull.points.length)
	{
		candidate := hull.points.memory[bundle_index];
		candidate_dots := wide.vector3_wide_dot(candidate, direction_wide);
		use_candidate := transmute(wide.I32x8)simd.lanes_gt(candidate_dots, best_dots);
		best_points = wide.vector3_wide_select(use_candidate, candidate, best_points);
		best_dots = wide.wide_select_f32(use_candidate, candidate_dots, best_dots);
	}
	best_lane := 0;
	best_dot := simd.extract(best_dots, 0);
	for lane in 1 ..< wide.PRODUCTION_LANE_COUNT
	{
		candidate_dot := simd.extract(best_dots, lane);
		if candidate_dot > best_dot
		{
			best_dot = candidate_dot;
			best_lane = lane;
		}
	}
	return wide.vector3_wide_read_slot(best_points, best_lane);
}

convex_hull_support :: proc "contextless" (
	hull: ^Convex_Hull,
	direction: math.Vector3,
) -> (math.Vector3, Physics_Status)
{
	if convex_hull_validate(hull) != .Ok || math.vector3_length_squared(direction) <= 1e-20
	{
		return {}, .Invalid_Argument;
	}
	return convex_hull_support_trusted(hull, direction), .Ok;
}

convex_hull_inertia :: proc "contextless" (hull: ^Convex_Hull, mass: f32) -> (Body_Inertia, Physics_Status)
{
	if convex_hull_validate(hull) != .Ok || mass <= 0
	{
		return {}, .Invalid_Argument;
	}
	volume: f32;
	summed: math.Symmetric3x3;
	for face_index in 0 ..< int(hull.face_start_indices.length)
	{
		start := int(hull.face_start_indices.memory[face_index]);
		end := int(hull.face_vertex_indices.length);
		if face_index + 1 < int(hull.face_start_indices.length)
		{
			end = int(hull.face_start_indices.memory[face_index + 1]);
		}
		a := convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[start]));
		for face_vertex in start + 1 ..< end - 1
		{
			b := convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[face_vertex]));
			c := convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[face_vertex + 1]));
			tetrahedron_volume := mesh_tetrahedron_volume(a, b, c);
			volume += tetrahedron_volume;
			summed = math.symmetric3x3_add(summed, mesh_tetrahedron_inertia_tensor(a, b, c, tetrahedron_volume));
		}
	}
	if abs(volume) <= CONVEX_HULL_MINIMUM_VOLUME
	{
		return {}, .Invalid_Description;
	}
	if volume < 0
	{
		volume = -volume;
		summed = math.symmetric3x3_scale(summed, -1);
	}
	tensor := math.symmetric3x3_scale(summed, mass / volume);
	return shape_inertia_from_tensor(tensor, mass);
}
