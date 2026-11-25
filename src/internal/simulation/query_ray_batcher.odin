// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import "core:simd"

wide_ray_test_shape :: proc "contextless" (
	shapes: ^Shape_Registry, target: Shape_Query_Target, query: Wide_Ray_Query,
) -> Wide_Ray_Result
{
	result: Wide_Ray_Result;
	if shapes == nil || query.lane_count < 0 || query.lane_count > wide.PRODUCTION_LANE_COUNT
	{
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			result.status[lane] = .Invalid_Argument;
		}
		return result;
	}
	shape, _, resolve_status := shape_registry_resolve(shapes, target.shape);
	if resolve_status != .Ok
	{
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			result.status[lane] = resolve_status;
		}
		return result;
	}
	switch typed_index_type(target.shape)
	{
		case SPHERE_TYPE_ID:
		return wide_ray_test_sphere((^Sphere)(shape)^, target.pose, query);
		case CAPSULE_TYPE_ID:
		return wide_ray_test_capsule((^Capsule)(shape)^, target.pose, query);
		case BOX_TYPE_ID:
		return wide_ray_test_box((^Box)(shape)^, target.pose, query);
		case TRIANGLE_TYPE_ID:
		return wide_ray_test_triangle((^Triangle)(shape)^, target.pose, query);
		case CYLINDER_TYPE_ID:
		return wide_ray_test_cylinder((^Cylinder)(shape)^, target.pose, query);
		case CONVEX_HULL_TYPE_ID:
		return wide_ray_test_convex_hull((^Convex_Hull)(shape), target.pose, query);
	}
	for lane in 0 ..< query.lane_count
	{
		hit, status := shape_registry_ray_test(shapes, target.shape, target.pose, query.rays[lane]);
		result.hits[lane] = hit;
		result.status[lane] = status;
	}
	for lane in query.lane_count ..< wide.PRODUCTION_LANE_COUNT
	{
		result.hits[lane] = shape_ray_miss();
		result.status[lane] = .Ok;
	}
	return result;
}

wide_ray_test_sphere :: proc "contextless" (
	sphere: Sphere, pose: Rigid_Pose, query: Wide_Ray_Query,
) -> Wide_Ray_Result
{
	result: Wide_Ray_Result;
	if sphere_validate(sphere) != .Ok || query.lane_count < 0 || query.lane_count > wide.PRODUCTION_LANE_COUNT
	{
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			result.status[lane] = .Invalid_Argument;
		}
		return result;
	}
	origin, direction: wide.Vector3_Wide;
	maximum_t: wide.F32x8;
	active: wide.I32x8;
	for lane in 0 ..< query.lane_count
	{
		ray := query.rays[lane];
		status := shape_ray_valid(ray);
		result.status[lane] = status;
		if status != .Ok
		{
			continue;
		}
		wide.vector3_wide_write_slot(&origin, lane, math.vector3_subtract(ray.origin, pose.position));
		wide.vector3_wide_write_slot(&direction, lane, ray.direction);
		maximum_t = simd.replace(maximum_t, lane, ray.maximum_t);
		active = simd.replace(active, lane, -1);
	}
	direction_length := wide.vector3_wide_length(direction);
	inverse_direction_length := simd.div(wide.F32x8(1), direction_length);
	normalized_direction := wide.vector3_wide_scale(direction, inverse_direction_length);
	t_offset := simd.max(
		wide.F32x8(0),
		simd.sub(simd.neg(wide.vector3_wide_dot(origin, normalized_direction)), wide.F32x8(sphere.radius)),
	);
	shifted_origin := wide.vector3_wide_add(origin, wide.vector3_wide_scale(normalized_direction, t_offset));
	b := wide.vector3_wide_dot(shifted_origin, normalized_direction);
	c := simd.sub(wide.vector3_wide_dot(shifted_origin, shifted_origin), wide.F32x8(sphere.radius * sphere.radius));
	discriminant := simd.sub(simd.mul(b, b), c);
	local_t := simd.max(
		simd.sub(simd.neg(b), simd.sqrt(simd.max(wide.F32x8(0), discriminant))),
		simd.neg(t_offset),
	);
	t := simd.mul(simd.add(local_t, t_offset), inverse_direction_length);
	normal := wide.vector3_wide_scale(
		wide.vector3_wide_add(shifted_origin, wide.vector3_wide_scale(normalized_direction, local_t)),
		wide.F32x8(1 / sphere.radius),
	);
	hit_mask := active &
	~(transmute(wide.I32x8)simd.lanes_gt(b, wide.F32x8(0)) & transmute(wide.I32x8)simd.lanes_gt(c, wide.F32x8(0))) &
	transmute(wide.I32x8)simd.lanes_ge(discriminant, wide.F32x8(0)) &
	transmute(wide.I32x8)simd.lanes_ge(t, wide.F32x8(0)) &
	transmute(wide.I32x8)simd.lanes_le(t, maximum_t);
	for lane in 0 ..< query.lane_count
	{
		if simd.extract(hit_mask, lane) < 0
		{
			result.hits[lane] = {
				t=simd.extract(t, lane), normal=wide.vector3_wide_read_slot(normal, lane),
				child_index=0, state=.Present,
			};
		}
		else
		{
			result.hits[lane] = shape_ray_miss();
		}
	}
	for lane in query.lane_count ..< wide.PRODUCTION_LANE_COUNT
	{
		result.hits[lane] = shape_ray_miss();
		result.status[lane] = .Ok;
	}
	return result;
}

ray_batcher_initialize :: proc "contextless" (
	batcher: ^Ray_Batcher, storage: memory.Buffer(Ray_Batcher_Request), pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	if batcher == nil || storage.memory == nil || storage.length <= 0 ||
	pool == nil || pool.state != .Ready
	{
		return .Invalid_Argument;
	}
	batcher^ = {requests=storage, pool=pool, state=.Ready};
	return .Ok;
}

ray_batcher_add :: proc "contextless" (
	batcher: ^Ray_Batcher, target: Shape_Query_Target, ray: Tree_Ray, ray_id: i32 = 0,
) -> Physics_Status
{
	if batcher == nil || batcher.state != .Ready || shape_ray_valid(ray) != .Ok
	{
		return .Invalid_Argument;
	}
	if batcher.count >= int(batcher.requests.length)
	{
		return .Capacity_Missing;
	}
	batcher.requests.memory[batcher.count] = {target=target, ray=ray, ray_id=ray_id};
	batcher.count += 1;
	return .Ok;
}

ray_batcher_targets_match :: proc "contextless" (a, b: Shape_Query_Target) -> Reference_State
{
	if a.shape != b.shape || a.target_id != b.target_id
	{
		return .Missing;
	}
	if a.pose.position.x != b.pose.position.x || a.pose.position.y != b.pose.position.y ||
	a.pose.position.z != b.pose.position.z ||
	a.pose.orientation.x != b.pose.orientation.x || a.pose.orientation.y != b.pose.orientation.y ||
	a.pose.orientation.z != b.pose.orientation.z || a.pose.orientation.w != b.pose.orientation.w
	{
		return .Missing;
	}
	return .Present;
}

ray_batcher_flush :: proc "contextless" (
	batcher: ^Ray_Batcher, shapes: ^Shape_Registry, collector: ^Ray_Query_Collector,
) -> Physics_Status
{
	if batcher == nil || batcher.state != .Ready || shapes == nil || collector == nil
	{
		return .Invalid_Argument;
	}
	for start := 0; start < batcher.count;
	{
		first := batcher.requests.memory[start];
		type_id := int(typed_index_type(first.target.shape));
		if type_id >= COMPOUND_TYPE_ID
		{
			status := query_ray_shape_with_maximum(
				shapes, first.target, first.ray, collector,
				&batcher.requests.memory[start].ray.maximum_t, first.ray_id, batcher.pool,
			);
			if status != .Ok
			{
				return status;
			}
			start += 1;
			continue;
		}
		query: Wide_Ray_Query;
		request_indices: [wide.PRODUCTION_LANE_COUNT]int;
		for request_index := start;
		request_index < batcher.count && query.lane_count < wide.PRODUCTION_LANE_COUNT;
		request_index += 1
		{
			request := batcher.requests.memory[request_index];
			if ray_batcher_targets_match(first.target, request.target) == .Missing
			{
				break;
			}
			lane := query.lane_count;
			query.rays[lane] = request.ray;
			request_indices[lane] = request_index;
			query.lane_count += 1;
		}
		if query_filter_target(
			collector.callbacks.filter, collector.callbacks.user_context, first.target.target_id,
		) != .Allow || query_filter_child(
			collector.callbacks.filter, collector.callbacks.user_context, first.target.target_id, 0,
		) != .Allow
		{
			start += query.lane_count;
			continue;
		}
		wide_value := wide_ray_test_shape(shapes, first.target, query);
		for lane in 0 ..< query.lane_count
		{
			if wide_value.status[lane] != .Ok
			{
				return wide_value.status[lane];
			}
			if wide_value.hits[lane].state == .Missing
			{
				continue;
			}
			request := &batcher.requests.memory[request_indices[lane]];
			status := ray_query_collector_report(collector, request.ray, {
					t=wide_value.hits[lane].t,
					location=math.vector3_add(
						request.ray.origin, math.vector3_scale(request.ray.direction, wide_value.hits[lane].t),
					),
					normal=wide_value.hits[lane].normal,
					target_id=request.target.target_id,
					child_index=wide_value.hits[lane].child_index,
					ray_id=request.ray_id,
				}, &request.ray.maximum_t);
			if status != .Ok
			{
				return status;
			}
		}
		start += query.lane_count;
	}
	for index in 0 ..< batcher.count
	{
		batcher.requests.memory[index] = {};
	}
	batcher.count = 0;
	return .Ok;
}
