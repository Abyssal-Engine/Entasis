// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:simd"

Triangle_Hull_Depth_Context_Wide :: struct
{
	hull:                  ^Convex_Hull,
	triangle:              Triangle,
	local_triangle_center: math.Vector3,
}

triangle_hull_depth_support_wide :: proc "contextless" (
	user_context: rawptr, direction: wide.Vector3_Wide, terminated_lanes: wide.I32x8,
) -> (support, support_on_a: wide.Vector3_Wide, status: Physics_Status)
{
	depth_context := (^Triangle_Hull_Depth_Context_Wide)(user_context);
	if depth_context == nil || convex_hull_validate(depth_context.hull) != .Ok
	{
		return {}, {}, .Invalid_Argument;
	}
	if simd.extract(terminated_lanes, 0) < 0
	{
		return {}, {}, .Ok;
	}
	direction_lane := wide.vector3_wide_read_slot(direction, 0);
	hull_support, hull_status := convex_hull_support(depth_context.hull, direction_lane);
	if hull_status != .Ok
	{
		return {}, {}, hull_status;
	}
	triangle_direction := math.vector3_negate(direction_lane);
	triangle_support := depth_context.triangle.a;
	if math.vector3_dot(
		depth_context.triangle.b,
		triangle_direction
	) > math.vector3_dot(triangle_support, triangle_direction)
	{
		triangle_support = depth_context.triangle.b;
	}
	if math.vector3_dot(
		depth_context.triangle.c,
		triangle_direction
	) > math.vector3_dot(triangle_support, triangle_direction)
	{
		triangle_support = depth_context.triangle.c;
	}
	triangle_support = math.vector3_add(triangle_support, depth_context.local_triangle_center);
	wide.vector3_wide_write_slot(&support_on_a, 0, hull_support);
	wide.vector3_wide_write_slot(&support, 0, math.vector3_subtract(hull_support, triangle_support));
	return support, support_on_a, .Ok;
}

triangle_hull_add_edge_candidates :: proc "contextless" (
	candidates: ^[MAXIMUM_MANIFOLD_CANDIDATE_COUNT]Manifold_Candidate_Scalar,
	candidate_count: ^int,
	edge_start, edge_offset, tangent_x, tangent_y: math.Vector3,
	latest_entry, earliest_exit: f32,
	feature_id_min, feature_id_max: i32,
)
{
	entry := max(f32(0), latest_entry);
	exit := min(f32(1), earliest_exit);
	if exit >= entry && candidate_count^ < len(candidates^)
	{
		point := math.vector3_add(edge_start, math.vector3_scale(edge_offset, exit));
		candidates[candidate_count^] = {
			x=math.vector3_dot(point, tangent_x), y=math.vector3_dot(point, tangent_y),
			feature_id=feature_id_max,
		};
		candidate_count^ += 1;
	}
	if entry < exit && entry > 0 && candidate_count^ < len(candidates^)
	{
		point := math.vector3_add(edge_start, math.vector3_scale(edge_offset, entry));
		candidates[candidate_count^] = {
			x=math.vector3_dot(point, tangent_x), y=math.vector3_dot(point, tangent_y),
			feature_id=feature_id_min,
		};
		candidate_count^ += 1;
	}
}

triangle_convex_hull_test_source :: proc "contextless" (
	triangle_a: Triangle, hull_b: ^Convex_Hull,
	pose_a, pose_b: Rigid_Pose, speculative_margin: f32,
) -> (Convex_Contact_Manifold, Physics_Status)
{
	if triangle_validate(triangle_a) != .Ok || convex_hull_validate(hull_b) != .Ok || speculative_margin < 0
	{
		return {}, .Invalid_Description;
	}
	world_r_a := math.matrix3x3_from_quaternion(pose_a.orientation);
	world_r_b := math.matrix3x3_from_quaternion(pose_b.orientation);
	hull_local_triangle_orientation := math.matrix3x3_multiply(world_r_a, math.matrix3x3_transpose(world_r_b));
	offset_b := math.vector3_subtract(pose_b.position, pose_a.position);
	local_offset_b := math.matrix3x3_transform_transpose(offset_b, world_r_b);

	triangle := Triangle{
		a=math.matrix3x3_transform(triangle_a.a, hull_local_triangle_orientation),
		b=math.matrix3x3_transform(triangle_a.b, hull_local_triangle_orientation),
		c=math.matrix3x3_transform(triangle_a.c, hull_local_triangle_orientation),
	};
	centroid := math.vector3_scale(math.vector3_add(triangle.a, math.vector3_add(triangle.b, triangle.c)), 1.0 / 3.0);
	triangle.a = math.vector3_subtract(triangle.a, centroid);
	triangle.b = math.vector3_subtract(triangle.b, centroid);
	triangle.c = math.vector3_subtract(triangle.c, centroid);
	local_triangle_center := math.vector3_subtract(centroid, local_offset_b);
	triangle_ab := math.vector3_subtract(triangle.b, triangle.a);
	triangle_bc := math.vector3_subtract(triangle.c, triangle.b);
	triangle_ca := math.vector3_subtract(triangle.a, triangle.c);
	triangle_a_local := math.vector3_add(triangle.a, local_triangle_center);
	triangle_b_local := math.vector3_add(triangle.b, local_triangle_center);
	triangle_c_local := math.vector3_add(triangle.c, local_triangle_center);
	triangle_normal_unnormalized := math.vector3_cross(triangle_ab, triangle_ca);
	triangle_normal_length := math.vector3_length(triangle_normal_unnormalized);
	epsilon_scale_triangle := core_math.sqrt(max(
		math.vector3_length_squared(triangle_ab), math.vector3_length_squared(triangle_ca),
	));
	if triangle_normal_length <= 1e-6 * epsilon_scale_triangle
	{
		return {offset_b=offset_b}, .Ok;
	}
	triangle_normal := math.vector3_scale(triangle_normal_unnormalized, 1 / triangle_normal_length);
	edge_plane_ab := math.vector3_cross(triangle_ab, triangle_normal);
	edge_plane_bc := math.vector3_cross(triangle_bc, triangle_normal);
	edge_plane_ca := math.vector3_cross(triangle_ca, triangle_normal);
	hull_below_plane := math.vector3_dot(triangle_normal, local_triangle_center) >= 0;
	hull_inside_triangle_edge_planes :=
		math.vector3_dot(edge_plane_ab, triangle_a_local) <= 0 &&
		math.vector3_dot(edge_plane_bc, triangle_b_local) <= 0 &&
		math.vector3_dot(edge_plane_ca, triangle_c_local) <= 0;
	if hull_below_plane && hull_inside_triangle_edge_planes
	{
		return {offset_b=offset_b}, .Ok;
	}

	hull_point := convex_hull_get_point(hull_b, 0);
	epsilon_scale_hull := (abs(hull_point.x) + abs(hull_point.y) + abs(hull_point.z)) * (1.0 / 3.0);
	epsilon_scale := min(epsilon_scale_triangle, epsilon_scale_hull);
	center_distance := math.vector3_length(local_triangle_center);
	initial_normal := math.Vector3{0, 1, 0};
	if center_distance >= 1e-10
	{
		initial_normal = math.vector3_scale(local_triangle_center, 1 / center_distance);
	}
	negated_triangle_normal := math.vector3_negate(triangle_normal);
	hull_support, support_status := convex_hull_support(hull_b, negated_triangle_normal);
	if support_status != .Ok
	{
		return {}, support_status;
	}
	support_from_triangle_center := math.vector3_subtract(hull_support, local_triangle_center);
	triangle_face_depth := math.vector3_dot(support_from_triangle_center, negated_triangle_normal);
	extreme_ab := math.vector3_dot(edge_plane_ab, math.vector3_subtract(triangle_a_local, hull_support));
	extreme_bc := math.vector3_dot(edge_plane_bc, math.vector3_subtract(triangle_b_local, hull_support));
	extreme_ca := math.vector3_dot(edge_plane_ca, math.vector3_subtract(triangle_c_local, hull_support));
	triangle_normal_is_minimal := !hull_below_plane && hull_inside_triangle_edge_planes &&
		extreme_ab <= 0 && extreme_bc <= 0 && extreme_ca <= 0;
	depth_threshold := -speculative_margin;
	local_normal := negated_triangle_normal;
	closest_on_hull := hull_support;
	depth := triangle_face_depth;
	if !triangle_normal_is_minimal
	{
		depth_context := Triangle_Hull_Depth_Context_Wide{
			hull=hull_b, triangle=triangle, local_triangle_center=local_triangle_center,
		};
		initial_normal_wide: wide.Vector3_Wide;
		wide.vector3_wide_write_slot(&initial_normal_wide, 0, initial_normal);
		inactive_lanes := wide.I32x8(-1);
		inactive_lanes = simd.replace(inactive_lanes, 0, 0);
		depth_wide, normal_wide, closest_wide, refine_status := depth_refiner_find_minimum_depth_wide(
			triangle_hull_depth_support_wide, &depth_context, initial_normal_wide, inactive_lanes,
			wide.F32x8(1e-4 * epsilon_scale), wide.F32x8(depth_threshold), {}, {},
		);
		if refine_status != .Ok
		{
			return {}, refine_status;
		}
		depth = simd.extract(depth_wide, 0);
		local_normal = wide.vector3_wide_read_slot(normal_wide, 0);
		closest_on_hull = wide.vector3_wide_read_slot(closest_wide, 0);
	}
	triangle_normal_dot_local_normal := math.vector3_dot(triangle_normal, local_normal);
	if triangle_normal_dot_local_normal > -TRIANGLE_BACKFACE_REJECTION_THRESHOLD || depth < depth_threshold
	{
		return {offset_b=offset_b}, .Ok;
	}

	hull_face_normal, hull_face_index, face_status := convex_hull_pick_representative_face(
		hull_b, local_normal, closest_on_hull, 1e-3 * epsilon_scale,
	);
	if face_status != .Ok
	{
		return {}, face_status;
	}
	face_start, face_end, range_status := convex_hull_face_range(hull_b, hull_face_index);
	if range_status != .Ok
	{
		return {}, range_status;
	}
	face_vertex_count := face_end - face_start;
	if face_vertex_count > MAXIMUM_MANIFOLD_CANDIDATE_COUNT
	{
		return {}, .Capacity_Missing;
	}

	inverse_hull_face_denominator := 1 / math.vector3_dot(local_normal, hull_face_normal);
	project_to_hull := proc "contextless" (
		point, closest, normal, face_normal: math.Vector3, inverse_denominator: f32,
	) -> math.Vector3
	{
		t := math.vector3_dot(math.vector3_subtract(point, closest), face_normal) * inverse_denominator;
		return math.vector3_subtract(point, math.vector3_scale(normal, t));
	};
	a_on_hull := project_to_hull(
		triangle_a_local,
		closest_on_hull,
		local_normal,
		hull_face_normal,
		inverse_hull_face_denominator
	);
	b_on_hull := project_to_hull(
		triangle_b_local,
		closest_on_hull,
		local_normal,
		hull_face_normal,
		inverse_hull_face_denominator
	);
	c_on_hull := project_to_hull(
		triangle_c_local,
		closest_on_hull,
		local_normal,
		hull_face_normal,
		inverse_hull_face_denominator
	);
	ab_on_hull := math.vector3_subtract(b_on_hull, a_on_hull);
	bc_on_hull := math.vector3_subtract(c_on_hull, b_on_hull);
	ca_on_hull := math.vector3_subtract(a_on_hull, c_on_hull);
	ab_edge_plane_on_hull := math.vector3_cross(ab_on_hull, hull_face_normal);
	bc_edge_plane_on_hull := math.vector3_cross(bc_on_hull, hull_face_normal);
	ca_edge_plane_on_hull := math.vector3_cross(ca_on_hull, hull_face_normal);
	triangle_tangent_x := math.vector3_normalize(triangle_ab);
	triangle_tangent_y := math.vector3_cross(triangle_tangent_x, triangle_normal);
	inverse_triangle_normal_dot_local_normal := 1 / triangle_normal_dot_local_normal;

	candidates: [MAXIMUM_MANIFOLD_CANDIDATE_COUNT]Manifold_Candidate_Scalar;
	candidate_count := 0;
	previous_index := int(hull_b.face_vertex_indices.memory[face_end - 1]);
	hull_face_origin := convex_hull_get_point(hull_b, previous_index);
	previous_vertex := hull_face_origin;
	latest_entry_ab := -f32(core_math.F32_MAX);
	earliest_exit_ab := f32(core_math.F32_MAX);
	latest_entry_bc := -f32(core_math.F32_MAX);
	earliest_exit_bc := f32(core_math.F32_MAX);
	latest_entry_ca := -f32(core_math.F32_MAX);
	earliest_exit_ca := f32(core_math.F32_MAX);
	for face_vertex_index in 0 ..< face_vertex_count
	{
		point_index := int(hull_b.face_vertex_indices.memory[face_start + face_vertex_index]);
		vertex := convex_hull_get_point(hull_b, point_index);
		hull_edge_offset := math.vector3_subtract(vertex, previous_vertex);
		ap := math.vector3_subtract(vertex, a_on_hull);
		bp := math.vector3_subtract(vertex, b_on_hull);
		if math.vector3_dot(ap, ab_edge_plane_on_hull) < 0 &&
			math.vector3_dot(bp, bc_edge_plane_on_hull) < 0 &&
			math.vector3_dot(ap, ca_edge_plane_on_hull) < 0 &&
			candidate_count < len(candidates)
		{
			projection_t := math.vector3_dot(math.vector3_subtract(vertex, triangle_a_local), triangle_normal) *
				inverse_triangle_normal_dot_local_normal;
			projected_vertex := math.vector3_subtract(vertex, math.vector3_scale(local_normal, projection_t));
			to_vertex := math.vector3_subtract(projected_vertex, triangle_a_local);
			candidates[candidate_count] = {
				x=math.vector3_dot(to_vertex, triangle_tangent_x),
				y=math.vector3_dot(to_vertex, triangle_tangent_y),
				feature_id=i32(6 + face_vertex_index),
			};
			candidate_count += 1;
		}
		hull_edge_plane_normal := math.vector3_cross(hull_edge_offset, local_normal);
		starts := [3]math.Vector3{a_on_hull, b_on_hull, c_on_hull};
		offsets := [3]math.Vector3{ab_on_hull, bc_on_hull, ca_on_hull};
		for edge_index in 0 ..< 3
		{
			numerator := math.vector3_dot(
				math.vector3_subtract(previous_vertex, starts[edge_index]),
				hull_edge_plane_normal
			);
			denominator := math.vector3_dot(hull_edge_plane_normal, offsets[edge_index]);
			latest := &latest_entry_ab;
			earliest := &earliest_exit_ab;
			if edge_index == 1
			{
				latest=&latest_entry_bc;
				earliest=&earliest_exit_bc;
			}
			else if edge_index == 2
			{
				latest=&latest_entry_ca;
				earliest=&earliest_exit_ca;
			}
			if denominator < 0
			{
				if latest^ * denominator > numerator
				{
					latest^ = numerator / denominator;
				}
			}
			else if denominator > 0
			{
				if earliest^ * denominator > numerator
				{
					earliest^ = numerator / denominator;
				}
			}
			else if numerator < 0
			{
				earliest^ = -f32(core_math.F32_MAX);
				latest^ = f32(core_math.F32_MAX);
			}
		}
		previous_vertex = vertex;
	}
	triangle_ab_from_a := triangle_ab;
	triangle_bc_from_a := triangle_ab;
	triangle_ca_from_a := math.vector3_negate(triangle_ca);
	triangle_hull_add_edge_candidates(
		&candidates, &candidate_count, {}, triangle_ab_from_a, triangle_tangent_x, triangle_tangent_y,
		latest_entry_ab, earliest_exit_ab, 1, 0,
	);
	triangle_hull_add_edge_candidates(
		&candidates, &candidate_count, triangle_bc_from_a, triangle_bc, triangle_tangent_x, triangle_tangent_y,
		latest_entry_bc, earliest_exit_bc, 3, 2,
	);
	triangle_hull_add_edge_candidates(
		&candidates, &candidate_count, triangle_ca_from_a, triangle_ca, triangle_tangent_x, triangle_tangent_y,
		latest_entry_ca, earliest_exit_ca, 5, 4,
	);
	world_normal := math.matrix3x3_transform(local_normal, world_r_b);
	manifold, reduce_status := manifold_candidate_reduce(
		&candidates, candidate_count, hull_face_normal,
		-1 / math.vector3_dot(hull_face_normal, local_normal),
		previous_vertex, triangle_a_local, triangle_tangent_x, triangle_tangent_y,
		epsilon_scale, depth_threshold, world_r_b, offset_b, world_normal,
	);
	if reduce_status != .Ok
	{
		return {}, reduce_status;
	}
	if manifold.count > 0 && triangle_normal_dot_local_normal < -MESH_REDUCTION_MINIMUM_DOT_FOR_FACE_COLLISION
	{
		manifold.contacts[0].feature_id += MESH_REDUCTION_FACE_COLLISION_FLAG;
	}
	return manifold, .Ok;
}

Triangle_Hull_Batch_Depth_Context_Wide :: struct
{
	hulls:                 Convex_Hull_Wide,
	triangles:             Triangle_Wide,
	local_triangle_center: wide.Vector3_Wide,
}

triangle_hull_batch_depth_support_wide :: proc "contextless" (
	user_context: rawptr, direction: wide.Vector3_Wide, terminated_lanes: wide.I32x8,
) -> (support, support_on_b: wide.Vector3_Wide, status: Physics_Status)
{
	depth_context := (^Triangle_Hull_Batch_Depth_Context_Wide)(user_context);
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
		hull := depth_context.hulls.hulls[lane];
		if convex_hull_validate(hull) != .Ok
		{
			return {}, {}, .Invalid_Description;
		}
		direction_lane := wide.vector3_wide_read_slot(direction, lane);
		hull_support, hull_status := convex_hull_support(hull, direction_lane);
		if hull_status != .Ok
		{
			return {}, {}, hull_status;
		}
		triangle_direction := math.vector3_negate(direction_lane);
		triangle := Triangle{
			a=wide.vector3_wide_read_slot(depth_context.triangles.a, lane),
			b=wide.vector3_wide_read_slot(depth_context.triangles.b, lane),
			c=wide.vector3_wide_read_slot(depth_context.triangles.c, lane),
		};
		triangle_support := triangle.a;
		if math.vector3_dot(triangle.b, triangle_direction) > math.vector3_dot(triangle_support, triangle_direction)
		{
			triangle_support = triangle.b;
		}
		if math.vector3_dot(triangle.c, triangle_direction) > math.vector3_dot(triangle_support, triangle_direction)
		{
			triangle_support = triangle.c;
		}
		triangle_support = math.vector3_add(
			triangle_support, wide.vector3_wide_read_slot(depth_context.local_triangle_center, lane),
		);
		wide.vector3_wide_write_slot(&support_on_b, lane, hull_support);
		wide.vector3_wide_write_slot(&support, lane, math.vector3_subtract(hull_support, triangle_support));
	}
	return support, support_on_b, .Ok;
}

collision_triangle_hull_build_manifold :: proc "contextless" (
	hull: ^Convex_Hull, pose_a, pose_b: Rigid_Pose, triangle: Triangle,
	local_triangle_center, triangle_normal, local_normal, closest_on_hull: math.Vector3,
	world_r_b: math.Matrix3x3, epsilon_scale, depth_threshold: f32,
) -> (Convex_Contact_Manifold, Physics_Status)
{
	triangle_ab := math.vector3_subtract(triangle.b, triangle.a);
	triangle_bc := math.vector3_subtract(triangle.c, triangle.b);
	triangle_ca := math.vector3_subtract(triangle.a, triangle.c);
	triangle_a_local := math.vector3_add(triangle.a, local_triangle_center);
	triangle_b_local := math.vector3_add(triangle.b, local_triangle_center);
	triangle_c_local := math.vector3_add(triangle.c, local_triangle_center);
	triangle_normal_dot_local_normal := math.vector3_dot(triangle_normal, local_normal);
	if triangle_normal_dot_local_normal > -TRIANGLE_BACKFACE_REJECTION_THRESHOLD
	{
		return {offset_b=math.vector3_subtract(pose_b.position, pose_a.position)}, .Ok;
	}
	hull_face_normal, hull_face_index, face_status := convex_hull_pick_representative_face(
		hull, local_normal, closest_on_hull, 1e-3 * epsilon_scale,
	);
	if face_status != .Ok
	{
		return {}, face_status;
	}
	face_start, face_end, range_status := convex_hull_face_range(hull, hull_face_index);
	if range_status != .Ok
	{
		return {}, range_status;
	}
	face_vertex_count := face_end - face_start;
	if face_vertex_count > MAXIMUM_MANIFOLD_CANDIDATE_COUNT
	{
		return {}, .Capacity_Missing;
	}
	inverse_hull_face_denominator := 1 / math.vector3_dot(local_normal, hull_face_normal);
	project_to_hull := proc "contextless" (
		point, closest, normal, face_normal: math.Vector3, inverse_denominator: f32,
	) -> math.Vector3
	{
		t := math.vector3_dot(math.vector3_subtract(point, closest), face_normal) * inverse_denominator;
		return math.vector3_subtract(point, math.vector3_scale(normal, t));
	};
	a_on_hull := project_to_hull(
		triangle_a_local,
		closest_on_hull,
		local_normal,
		hull_face_normal,
		inverse_hull_face_denominator
	);
	b_on_hull := project_to_hull(
		triangle_b_local,
		closest_on_hull,
		local_normal,
		hull_face_normal,
		inverse_hull_face_denominator
	);
	c_on_hull := project_to_hull(
		triangle_c_local,
		closest_on_hull,
		local_normal,
		hull_face_normal,
		inverse_hull_face_denominator
	);
	ab_on_hull := math.vector3_subtract(b_on_hull, a_on_hull);
	bc_on_hull := math.vector3_subtract(c_on_hull, b_on_hull);
	ca_on_hull := math.vector3_subtract(a_on_hull, c_on_hull);
	ab_edge_plane_on_hull := math.vector3_cross(ab_on_hull, hull_face_normal);
	bc_edge_plane_on_hull := math.vector3_cross(bc_on_hull, hull_face_normal);
	ca_edge_plane_on_hull := math.vector3_cross(ca_on_hull, hull_face_normal);
	triangle_tangent_x := math.vector3_normalize(triangle_ab);
	triangle_tangent_y := math.vector3_cross(triangle_tangent_x, triangle_normal);
	inverse_triangle_normal_dot_local_normal := 1 / triangle_normal_dot_local_normal;
	candidates: [MAXIMUM_MANIFOLD_CANDIDATE_COUNT]Manifold_Candidate_Scalar;
	candidate_count := 0;
	previous_index := int(hull.face_vertex_indices.memory[face_end - 1]);
	hull_face_origin := convex_hull_get_point(hull, previous_index);
	previous_vertex := hull_face_origin;
	latest_entry_ab := -f32(core_math.F32_MAX);
	earliest_exit_ab := f32(core_math.F32_MAX);
	latest_entry_bc := -f32(core_math.F32_MAX);
	earliest_exit_bc := f32(core_math.F32_MAX);
	latest_entry_ca := -f32(core_math.F32_MAX);
	earliest_exit_ca := f32(core_math.F32_MAX);
	for face_vertex_index in 0 ..< face_vertex_count
	{
		point_index := int(hull.face_vertex_indices.memory[face_start + face_vertex_index]);
		vertex := convex_hull_get_point(hull, point_index);
		hull_edge_offset := math.vector3_subtract(vertex, previous_vertex);
		ap := math.vector3_subtract(vertex, a_on_hull);
		bp := math.vector3_subtract(vertex, b_on_hull);
		if math.vector3_dot(ap, ab_edge_plane_on_hull) < 0 &&
			math.vector3_dot(bp, bc_edge_plane_on_hull) < 0 &&
			math.vector3_dot(ap, ca_edge_plane_on_hull) < 0 &&
			candidate_count < len(candidates)
		{
			projection_t := math.vector3_dot(math.vector3_subtract(vertex, triangle_a_local), triangle_normal) *
				inverse_triangle_normal_dot_local_normal;
			projected_vertex := math.vector3_subtract(vertex, math.vector3_scale(local_normal, projection_t));
			to_vertex := math.vector3_subtract(projected_vertex, triangle_a_local);
			candidates[candidate_count] = {
				x=math.vector3_dot(to_vertex, triangle_tangent_x),
				y=math.vector3_dot(to_vertex, triangle_tangent_y),
				feature_id=i32(6 + face_vertex_index),
			};
			candidate_count += 1;
		}
		hull_edge_plane_normal := math.vector3_cross(hull_edge_offset, local_normal);
		starts := [3]math.Vector3{a_on_hull, b_on_hull, c_on_hull};
		offsets := [3]math.Vector3{ab_on_hull, bc_on_hull, ca_on_hull};
		for edge_index in 0 ..< 3
		{
			numerator := math.vector3_dot(
				math.vector3_subtract(previous_vertex, starts[edge_index]),
				hull_edge_plane_normal
			);
			denominator := math.vector3_dot(hull_edge_plane_normal, offsets[edge_index]);
			latest := &latest_entry_ab;
			earliest := &earliest_exit_ab;
			if edge_index == 1
			{
				latest=&latest_entry_bc;
				earliest=&earliest_exit_bc;
			}
			else if edge_index == 2
			{
				latest=&latest_entry_ca;
				earliest=&earliest_exit_ca;
			}
			if denominator < 0
			{
				if latest^ * denominator > numerator
				{
					latest^ = numerator / denominator;
				}
			}
			else if denominator > 0
			{
				if earliest^ * denominator > numerator
				{
					earliest^ = numerator / denominator;
				}
			}
			else if numerator < 0
			{
				earliest^ = -f32(core_math.F32_MAX);
				latest^ = f32(core_math.F32_MAX);
			}
		}
		previous_vertex = vertex;
	}
	triangle_hull_add_edge_candidates(
		&candidates, &candidate_count, {}, triangle_ab, triangle_tangent_x, triangle_tangent_y,
		latest_entry_ab, earliest_exit_ab, 1, 0,
	);
	triangle_hull_add_edge_candidates(
		&candidates, &candidate_count, triangle_ab, triangle_bc, triangle_tangent_x, triangle_tangent_y,
		latest_entry_bc, earliest_exit_bc, 3, 2,
	);
	triangle_hull_add_edge_candidates(
		&candidates, &candidate_count, math.vector3_negate(triangle_ca), triangle_ca, triangle_tangent_x, triangle_tangent_y,
		latest_entry_ca, earliest_exit_ca, 5, 4,
	);
	world_normal := math.matrix3x3_transform(local_normal, world_r_b);
	manifold, reduce_status := manifold_candidate_reduce(
		&candidates, candidate_count, hull_face_normal,
		-1 / math.vector3_dot(hull_face_normal, local_normal),
		previous_vertex, triangle_a_local, triangle_tangent_x, triangle_tangent_y,
		epsilon_scale, depth_threshold, world_r_b,
		math.vector3_subtract(pose_b.position, pose_a.position), world_normal,
	);
	if reduce_status != .Ok
	{
		return {}, reduce_status;
	}
	if manifold.count > 0 && triangle_normal_dot_local_normal < -MESH_REDUCTION_MINIMUM_DOT_FOR_FACE_COLLISION
	{
		manifold.contacts[0].feature_id += MESH_REDUCTION_FACE_COLLISION_FLAG;
	}
	return manifold, .Ok;
}

triangle_convex_hull_test_wide :: proc "contextless" (
	triangle_a: Triangle_Wide, hulls: Convex_Hull_Wide, speculative_margin: wide.F32x8,
	offset_b: wide.Vector3_Wide, orientation_a, orientation_b: wide.Quaternion_Wide, pair_count: int,
) -> (Convex_4_Contact_Manifold_Wide, Physics_Status)
{
	active, status := collision_active_lane_mask(pair_count);
	if status != .Ok
	{
		return {}, status;
	}
	inactive := ~active;
	world_r_a := wide.matrix3x3_wide_from_quaternion(orientation_a);
	world_r_b := wide.matrix3x3_wide_from_quaternion(orientation_b);
	hull_local_triangle_orientation := wide.matrix3x3_wide_multiply_by_transpose(world_r_a, world_r_b);
	local_offset_b := wide.matrix3x3_wide_transform_transposed(offset_b, world_r_b);
	triangle := Triangle_Wide{
		a=wide.matrix3x3_wide_transform(triangle_a.a, hull_local_triangle_orientation),
		b=wide.matrix3x3_wide_transform(triangle_a.b, hull_local_triangle_orientation),
		c=wide.matrix3x3_wide_transform(triangle_a.c, hull_local_triangle_orientation),
	};
	centroid := wide.vector3_wide_scale(
		wide.vector3_wide_add(triangle.a, wide.vector3_wide_add(triangle.b, triangle.c)), wide.F32x8(1.0 / 3.0),
	);
	triangle.a = wide.vector3_wide_subtract(triangle.a, centroid);
	triangle.b = wide.vector3_wide_subtract(triangle.b, centroid);
	triangle.c = wide.vector3_wide_subtract(triangle.c, centroid);
	local_triangle_center := wide.vector3_wide_subtract(centroid, local_offset_b);
	triangle_ab := wide.vector3_wide_subtract(triangle.b, triangle.a);
	triangle_bc := wide.vector3_wide_subtract(triangle.c, triangle.b);
	triangle_ca := wide.vector3_wide_subtract(triangle.a, triangle.c);
	triangle_a_local := wide.vector3_wide_add(triangle.a, local_triangle_center);
	triangle_b_local := wide.vector3_wide_add(triangle.b, local_triangle_center);
	triangle_c_local := wide.vector3_wide_add(triangle.c, local_triangle_center);
	triangle_normal_unnormalized := wide.vector3_wide_cross(triangle_ab, triangle_ca);
	triangle_normal_length := wide.vector3_wide_length(triangle_normal_unnormalized);
	epsilon_scale_triangle := simd.sqrt(simd.max(
		wide.vector3_wide_length_squared(triangle_ab), wide.vector3_wide_length_squared(triangle_ca),
	));
	inactive |= transmute(wide.I32x8)simd.lanes_le(
		triangle_normal_length, simd.mul(wide.F32x8(1e-6), epsilon_scale_triangle),
	);
	triangle_normal := wide.vector3_wide_scale(
		triangle_normal_unnormalized, simd.div(wide.F32x8(1), triangle_normal_length),
	);
	edge_plane_ab := wide.vector3_wide_cross(triangle_ab, triangle_normal);
	edge_plane_bc := wide.vector3_wide_cross(triangle_bc, triangle_normal);
	edge_plane_ca := wide.vector3_wide_cross(triangle_ca, triangle_normal);
	hull_below_plane := transmute(wide.I32x8)simd.lanes_ge(
		wide.vector3_wide_dot(triangle_normal, local_triangle_center), wide.F32x8(0),
	);
	hull_inside_edge_planes :=
		transmute(wide.I32x8)simd.lanes_le(wide.vector3_wide_dot(edge_plane_ab, triangle_a_local), wide.F32x8(0)) &
		transmute(wide.I32x8)simd.lanes_le(wide.vector3_wide_dot(edge_plane_bc, triangle_b_local), wide.F32x8(0)) &
		transmute(wide.I32x8)simd.lanes_le(wide.vector3_wide_dot(edge_plane_ca, triangle_c_local), wide.F32x8(0));
	inactive |= hull_below_plane & hull_inside_edge_planes;
	hull_epsilon_scale: wide.F32x8;
	hull_support_bundle: wide.Vector3_Wide;
	negated_triangle_normal := wide.vector3_wide_negate(triangle_normal);
	for lane in 0 ..< pair_count
	{
		hull := hulls.hulls[lane];
		if convex_hull_validate(hull) != .Ok
		{
			return {}, .Invalid_Description;
		}
		point := convex_hull_get_point(hull, 0);
		hull_epsilon_scale = simd.replace(
			hull_epsilon_scale, lane, (abs(point.x) + abs(point.y) + abs(point.z)) * (1.0 / 3.0),
		);
		support, support_status := convex_hull_support(
			hull, wide.vector3_wide_read_slot(negated_triangle_normal, lane),
		);
		if support_status != .Ok
		{
			return {}, support_status;
		}
		wide.vector3_wide_write_slot(&hull_support_bundle, lane, support);
	}
	epsilon_scale := simd.min(epsilon_scale_triangle, hull_epsilon_scale);
	support_from_triangle_center := wide.vector3_wide_subtract(hull_support_bundle, local_triangle_center);
	triangle_face_depth := wide.vector3_wide_dot(support_from_triangle_center, negated_triangle_normal);
	extreme_ab := wide.vector3_wide_dot(
		edge_plane_ab,
		wide.vector3_wide_subtract(triangle_a_local, hull_support_bundle)
	);
	extreme_bc := wide.vector3_wide_dot(
		edge_plane_bc,
		wide.vector3_wide_subtract(triangle_b_local, hull_support_bundle)
	);
	extreme_ca := wide.vector3_wide_dot(
		edge_plane_ca,
		wide.vector3_wide_subtract(triangle_c_local, hull_support_bundle)
	);
	triangle_normal_minimal := ~hull_below_plane & hull_inside_edge_planes &
		transmute(wide.I32x8)simd.lanes_le(extreme_ab, wide.F32x8(0)) &
		transmute(wide.I32x8)simd.lanes_le(extreme_bc, wide.F32x8(0)) &
		transmute(wide.I32x8)simd.lanes_le(extreme_ca, wide.F32x8(0));
	center_distance := wide.vector3_wide_length(local_triangle_center);
	initial_normal := wide.vector3_wide_scale(local_triangle_center, simd.div(wide.F32x8(1), center_distance));
	initial_normal = wide.vector3_wide_select(
		transmute(wide.I32x8)simd.lanes_lt(center_distance, wide.F32x8(1e-10)),
		{y=wide.F32x8(1)}, initial_normal,
	);
	depth_threshold := simd.neg(speculative_margin);
	depth_context := Triangle_Hull_Batch_Depth_Context_Wide{
		hulls=hulls, triangles=triangle, local_triangle_center=local_triangle_center,
	};
	refined_depth, refined_normal, refined_closest, refine_status := depth_refiner_find_minimum_depth_wide(
		triangle_hull_batch_depth_support_wide, &depth_context, initial_normal,
		inactive | triangle_normal_minimal,
		simd.mul(wide.F32x8(1e-4), epsilon_scale), depth_threshold, {}, {},
	);
	if refine_status != .Ok
	{
		return {}, refine_status;
	}
	depth := wide.wide_select_f32(triangle_normal_minimal, triangle_face_depth, refined_depth);
	local_normal := wide.vector3_wide_select(triangle_normal_minimal, negated_triangle_normal, refined_normal);
	closest_on_hull := wide.vector3_wide_select(triangle_normal_minimal, hull_support_bundle, refined_closest);
	triangle_normal_dot_local_normal := wide.vector3_wide_dot(triangle_normal, local_normal);
	inactive |= transmute(wide.I32x8)simd.lanes_gt(
		triangle_normal_dot_local_normal, wide.F32x8(-TRIANGLE_BACKFACE_REJECTION_THRESHOLD),
	) | transmute(wide.I32x8)simd.lanes_lt(depth, depth_threshold);
	manifold: Convex_4_Contact_Manifold_Wide;
	for lane in 0 ..< pair_count
	{
		if simd.extract(inactive, lane) < 0
		{
			continue;
		}
		pose_a := Rigid_Pose{orientation=wide.quaternion_wide_read_slot(orientation_a, lane)};
		pose_b := Rigid_Pose{
			position=wide.vector3_wide_read_slot(offset_b, lane),
			orientation=wide.quaternion_wide_read_slot(orientation_b, lane),
		};
		triangle_lane := Triangle{
			a=wide.vector3_wide_read_slot(triangle.a, lane),
			b=wide.vector3_wide_read_slot(triangle.b, lane),
			c=wide.vector3_wide_read_slot(triangle.c, lane),
		};
		lane_manifold, lane_status := collision_triangle_hull_build_manifold(
			hulls.hulls[lane], pose_a, pose_b, triangle_lane,
			wide.vector3_wide_read_slot(local_triangle_center, lane),
			wide.vector3_wide_read_slot(triangle_normal, lane),
			wide.vector3_wide_read_slot(local_normal, lane),
			wide.vector3_wide_read_slot(closest_on_hull, lane),
			wide.matrix3x3_wide_read_slot(world_r_b, lane),
			simd.extract(epsilon_scale, lane), simd.extract(depth_threshold, lane),
		);
		if lane_status != .Ok
		{
			return {}, lane_status;
		}
		write_status := convex_4_manifold_wide_write_lane(&manifold, lane, lane_manifold);
		if write_status != .Ok
		{
			return {}, write_status;
		}
	}
	return manifold, .Ok;
}
