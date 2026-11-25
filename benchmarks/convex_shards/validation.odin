package convex_shards

import math "entasis:math"
import wide "entasis:internal/wide"

import "core:fmt"
import core_math "core:math"
import simulation "entasis:internal/simulation"

VALIDATION_TOLERANCE :: f64(0.003);
Validation :: struct
{
	active_pairs, inactive_lanes, contact_count_differences: u64,
	maximum_depth_difference, maximum_halfspace_excess: f64,
}

// independent double-precision inverse rotation, followed by plane containment.
// this is not a second collision algorithm: it checks the reported contact witnesses
local_point_f64 :: proc "contextless" (point: math.Vector3, pose: simulation.Rigid_Pose) -> [3]f64
{
	v: [3]f64 = {f64(point.x)-f64(pose.position.x), f64(point.y)-f64(pose.position.y), f64(point.z)-f64(pose.position.z)};
	q: [3]f64 = {-f64(pose.orientation.x), -f64(pose.orientation.y), -f64(pose.orientation.z)};
	w: f64 = f64(pose.orientation.w);
	t: [3]f64 = {2*(q[1]*v[2]-q[2]*v[1]), 2*(q[2]*v[0]-q[0]*v[2]), 2*(q[0]*v[1]-q[1]*v[0])};
	return {v[0]+w*t[0]+q[1]*t[2]-q[2]*t[1],
		v[1]+w*t[1]+q[2]*t[0]-q[0]*t[2], v[2]+w*t[2]+q[0]*t[1]-q[1]*t[0]};
}

halfspace_excess :: proc "contextless" (hull: ^simulation.Convex_Hull, point: math.Vector3, pose: simulation.Rigid_Pose) -> f64
{
	local: [3]f64 = local_point_f64(point, pose);
	excess: f64;
	for face: int = 0; face < int(hull.face_start_indices.length); face += 1
	{
		normal: math.Vector3;
		offset: f32;
		normal, offset = simulation.convex_hull_get_face_plane(hull, face);
		value: f64 = f64(normal.x)*local[0]+f64(normal.y)*local[1]+f64(normal.z)*local[2]-f64(offset);
		excess = max(excess, value);
	}
	return excess;
}

validate_scene :: proc(scene: ^Scene, lanes: int, state: Contact_State, validation: ^Validation) -> simulation.Physics_Status
{
	for group: int = 0; group < GROUP_COUNT; group += 1
	{
		wide_value: simulation.Convex_4_Contact_Manifold_Wide;
		offset: wide.Vector3_Wide;
		status: simulation.Physics_Status = simulation.narrow_phase_hull_direct_test_group(&scene.records[0], group*8, lanes, &offset, &wide_value);
		if status != .Ok
		{
			return status;
		}
		for lane: int = 0; lane < 8; lane += 1
		{
			result: simulation.Convex_Contact_Manifold;
			result, status = simulation.convex_4_manifold_wide_read_lane(&wide_value, offset, lane);
			if status != .Ok
			{
				return status;
			}
			if lane >= lanes
			{
				if result.count != 0
				{
					return .Invalid_Description;
				}
				validation.inactive_lanes += 1;
				continue;
			}
			validation.active_pairs += 1;
			record: ^simulation.Narrow_Phase_Convex_Direct_Record = &scene.records[group*8+lane];
			a, b: ^simulation.Convex_Hull = (^simulation.Convex_Hull)(record.shape_data_a), (^simulation.Convex_Hull)(record.shape_data_b);
			reference: simulation.Convex_Contact_Manifold;
			reference, status = simulation.convex_hull_pair_test_source(a, b, record.pose_a, record.pose_b, MARGIN);
			if status != .Ok
			{
				return status;
			}
			if (result.count == 0) != (reference.count == 0) ||
				(state == .Separated && result.count != 0) || (state != .Separated && result.count == 0)
			{
				fmt.eprintfln("classification mismatch group=%d lane=%d state=%v wide=%d reference=%d", group, lane, state, result.count, reference.count);
				return .Invalid_Description;
			}
			if result.count != reference.count
			{
				validation.contact_count_differences += 1;
			}
			if result.count == 0
			{
				continue;
			}
			if !(abs(f64(math.vector3_length_squared(result.normal))-1) <= 0.001)
			{
				return .Invalid_Description;
			}
			deepest, reference_deepest: f32 = -core_math.F32_MAX, -core_math.F32_MAX;
			for contact: int = 0; contact < int(reference.count); contact += 1
			{
				reference_deepest = max(reference_deepest, reference.contacts[contact].depth);
			}
			for contact: int = 0; contact < int(result.count); contact += 1
			{
				value: simulation.Convex_Contact = result.contacts[contact];
				if !(value.depth >= -MARGIN-0.001 && value.depth <= 1 && abs(value.offset.x) <= 10 && abs(value.offset.y) <= 10 && abs(value.offset.z) <= 10)
				{
					return .Invalid_Description;
				}
				deepest = max(deepest, value.depth);
				// hull clipping stores its B-face witness relative to the A origin
				point_b: math.Vector3 = math.vector3_add(record.pose_a.position, value.offset);
				point_a: math.Vector3 = math.vector3_subtract(point_b, math.vector3_scale(result.normal, value.depth));
				excess: f64 = max(halfspace_excess(a, point_a, record.pose_a), halfspace_excess(b, point_b, record.pose_b));
				validation.maximum_halfspace_excess = max(validation.maximum_halfspace_excess, excess);
				if !(excess <= VALIDATION_TOLERANCE)
				{
					fmt.eprintfln("contact witness outside hull group=%d lane=%d contact=%d excess=%.9f", group, lane, contact, excess);
					return .Invalid_Description;
				}
			}
			difference: f64 = abs(f64(deepest)-f64(reference_deepest));
			validation.maximum_depth_difference = max(validation.maximum_depth_difference, difference);
			if !(difference <= VALIDATION_TOLERANCE)
			{
				fmt.eprintfln("depth mismatch group=%d lane=%d difference=%.9f", group, lane, difference);
				return .Invalid_Description;
			}
		}
	}
	return .Ok;
}
