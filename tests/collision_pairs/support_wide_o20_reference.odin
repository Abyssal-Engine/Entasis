// frozen O20 support callbacks. test-only oracle. not linked into runtime libraries.
// derived from BEPUphysics2 by Ross Nordby, ported and modified for Entasis.
// see LICENSE and NOTICE
package collision_pairs_tests

import math "entasis:math"
import wide "entasis:internal/wide"

import "core:simd"
import simulation "entasis:internal/simulation"

o20_box_hull_depth_support_wide :: proc "contextless" (
	user_context: rawptr, direction: wide.Vector3_Wide, terminated_lanes: wide.I32x8,
) -> (support, support_on_a: wide.Vector3_Wide, status: simulation.Physics_Status)
{
	depth_context: ^simulation.Box_Hull_Depth_Context_Wide = (^simulation.Box_Hull_Depth_Context_Wide)(user_context);
	if depth_context == nil
	{
		return {}, {}, .Invalid_Argument;
	}
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		if simd.extract(terminated_lanes, lane) < 0
		{
			continue;
		}
		hull: ^simulation.Convex_Hull = depth_context.hulls.hulls[lane];
		if simulation.convex_hull_validate(hull) != .Ok
		{
			return {}, {}, .Invalid_Description;
		}
		direction_hull: math.Vector3 = wide.vector3_wide_read_slot(direction, lane);
		r_box: math.Matrix3x3 = wide.matrix3x3_wide_read_slot(depth_context.hull_local_r_box, lane);
		direction_box: math.Vector3 = math.matrix3x3_transform_transpose(math.vector3_negate(direction_hull), r_box);
		hull_support: math.Vector3;
		hull_status: simulation.Physics_Status;
		hull_support, hull_status = simulation.convex_hull_support(hull, direction_hull);
		if hull_status != .Ok
		{
			return {}, {}, hull_status;
		}
		box: simulation.Box = simulation.Box{
			simd.extract(depth_context.boxes.half_width, lane),
			simd.extract(depth_context.boxes.half_height, lane),
			simd.extract(depth_context.boxes.half_length, lane),
		};
		box_support: math.Vector3;
		box_status: simulation.Physics_Status;
		box_support, box_status = simulation.box_support(box, direction_box);
		if box_status != .Ok
		{
			return {}, {}, box_status;
		}
		box_support = math.vector3_add(
			math.matrix3x3_transform(box_support, r_box),
			wide.vector3_wide_read_slot(depth_context.local_offset_a, lane),
		);
		wide.vector3_wide_write_slot(&support_on_a, lane, hull_support);
		wide.vector3_wide_write_slot(&support, lane, math.vector3_subtract(hull_support, box_support));
	}
	return support, support_on_a, .Ok;
}
