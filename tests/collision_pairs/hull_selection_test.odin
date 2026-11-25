package collision_pairs_tests

import math "entasis:math"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:simd"
import "core:testing"
import simulation "entasis:internal/simulation"

@(test)
hull_shared_support_preserves_first_maximum_and_point_bits :: proc(t: ^testing.T)
{
	seed := u32(436711);
	points: wide.Vector3_Wide;
	hull := simulation.Convex_Hull{points={memory=&points, length=1}};
	for iteration in 0 ..< 512
	{
		for point_index in 0 ..< 8
		{
			point := math.Vector3{
				hull_test_random(&seed) * 4 - 2,
				hull_test_random(&seed) * 4 - 2,
				hull_test_random(&seed) * 4 - 2,
			};
			if point_index == 0 && iteration % 5 == 0
			{
				point.y = transmute(f32)u32(0x80000000);
			}
			if iteration % 4 == 0
			{
				point.x = f32(point_index / 2);
			}
			if point_index >= 4 && iteration % 3 == 0
			{
				point = wide.vector3_wide_read_slot(points, 0);
			}
			if iteration % 17 == 0 && point_index == (iteration / 17) % 8
			{
				point.z = transmute(f32)u32(0x7fc00001);
			}
			wide.vector3_wide_write_slot(&points, point_index, point);
		}
		directions: wide.Vector3_Wide;
		for lane in 0 ..< 8
		{
			direction := math.Vector3{
				hull_test_random(&seed) * 2 - 1,
				hull_test_random(&seed) * 2 - 1,
				hull_test_random(&seed) * 2 - 1,
			};
			if lane == 0
			{
				direction = {};
			}
			else if lane == 1
			{
				direction = {1, 0, 0};
			}
			else if lane == 2
			{
				direction = {-1, 0, 0};
			}
			wide.vector3_wide_write_slot(&directions, lane, direction);
		}
		actual := simulation.hull_pair_support_shared_bundle_wide(&hull, directions);
		for lane in 0 ..< 8
		{
			direction := wide.vector3_wide_read_slot(directions, lane);
			expected := wide.vector3_wide_read_slot(points, 0);
			best_dot := math.vector3_dot(expected, direction);
			for point_index in 1 ..< 8
			{
				point := wide.vector3_wide_read_slot(points, point_index);
				dot := math.vector3_dot(point, direction);
				if dot > best_dot
				{
					expected, best_dot = point, dot;
				}
			}
			selected := wide.vector3_wide_read_slot(actual, lane);
			testing.expect_value(t, transmute([3]u32)selected, transmute([3]u32)expected);
		}
	}
}

@(test)
hull_shared_face_selection_preserves_ordered_error_ties :: proc(t: ^testing.T)
{
	seed := u32(160511);
	planes: simulation.Hull_Bounding_Plane_Bundle;
	hull := simulation.Convex_Hull{bounding_planes={memory=&planes, length=1}};
	for face_count in 1 ..= 8
	{
		hull.face_start_indices.length = i32(face_count);
		for iteration in 0 ..< 64
		{
			for face in 0 ..< face_count
			{
				normal := math.Vector3{
					hull_test_random(&seed) * 2 - 1,
					hull_test_random(&seed) * 2 - 1,
					hull_test_random(&seed) * 2 - 1,
				};
				normal = math.vector3_scale(normal, 1 / core_math.sqrt(math.vector3_length_squared(normal)));
				offset := hull_test_random(&seed) * 2;
				if face > 0 && iteration % 3 == 0
				{
					normal = wide.vector3_wide_read_slot(planes.normal, 0);
					offset = simd.extract(planes.offset, 0);
				}
				wide.vector3_wide_write_slot(&planes.normal, face, normal);
				planes.offset = simd.replace(planes.offset, face, offset);
			}
			normals, closest: wide.Vector3_Wide;
			for lane in 0 ..< 8
			{
				wide.vector3_wide_write_slot(&normals, lane, {
					hull_test_random(&seed), hull_test_random(&seed), hull_test_random(&seed),
				});
				wide.vector3_wide_write_slot(&closest, lane, {
					hull_test_random(&seed), hull_test_random(&seed), hull_test_random(&seed),
				});
			}
			epsilon := f32(0.001);
			if iteration % 3 == 1
			{
				epsilon = 0;
			}
			else if iteration % 3 == 2
			{
				epsilon = 1e-7;
			}
			actual_normal, actual_index := simulation.hull_pair_pick_representative_face_shared_bundle_wide(
				&hull, normals, closest, wide.F32x8(epsilon),
			);
			for lane in 0 ..< 8
			{
				normal := wide.vector3_wide_read_slot(normals, lane);
				point := wide.vector3_wide_read_slot(closest, lane);
				selected := wide.vector3_wide_read_slot(planes.normal, 0);
				best_dot := math.vector3_dot(selected, normal);
				best_error := abs(math.vector3_dot(selected, point) - simd.extract(planes.offset, 0));
				best_index := 0;
				for face in 1 ..< face_count
				{
					candidate := wide.vector3_wide_read_slot(planes.normal, face);
					dot := math.vector3_dot(candidate, normal);
					error := abs(math.vector3_dot(candidate, point) - simd.extract(planes.offset, face));
					improvement := best_error - error;
					if improvement >= epsilon || improvement > -epsilon && dot > best_dot
					{
						selected, best_index, best_dot, best_error = candidate, face, dot, error;
					}
				}
				testing.expect_value(t, simd.extract(actual_index, lane), i32(best_index));
				actual := wide.vector3_wide_read_slot(actual_normal, lane);
				testing.expect_value(t, transmute([3]u32)actual, transmute([3]u32)selected);
			}
		}
	}
}

@(test)
depth_refiner_full_and_mixed_slot_masks_preserve_values :: proc(t: ^testing.T)
{
	for mask in 0 ..< 256
	{
		for terminated_pattern in 0 ..< 4
		{
			exists, terminated: wide.I32x8;
			for lane in 0 ..< 8
			{
				exists = simd.replace(exists, lane, -i32((mask >> u32(lane)) & 1));
				terminated = simd.replace(terminated, lane, -i32(((terminated_pattern * 85) >> u32(lane)) & 1));
			}
			vertex := simulation.Depth_Refiner_Vertex_With_Witness_Wide{
				support={x=wide.F32x8(1), y=wide.F32x8(2), z=wide.F32x8(3)},
				support_on_a={x=wide.F32x8(4), y=wide.F32x8(5), z=wide.F32x8(6)},
				weight=wide.F32x8(0.75), exists=exists,
			};
			support := wide.vector3_wide_negate(vertex.support);
			witness := wide.vector3_wide_negate(vertex.support_on_a);
			expected := vertex;
			dont_fill := exists | terminated;
			expected.support = wide.vector3_wide_select(dont_fill, expected.support, support);
			expected.support_on_a = wide.vector3_wide_select(dont_fill, expected.support_on_a, witness);
			expected.exists = simulation.depth_refiner_select_i32(dont_fill, expected.exists, wide.I32x8(-1));
			simulation.depth_refiner_fill_slot_wide(&vertex, support, witness, terminated);
			for lane in 0 ..< 8
			{
				testing.expect_value(t, wide.vector3_wide_read_slot(vertex.support, lane), wide.vector3_wide_read_slot(expected.support, lane));
				testing.expect_value(t, wide.vector3_wide_read_slot(vertex.support_on_a, lane), wide.vector3_wide_read_slot(expected.support_on_a, lane));
				testing.expect_value(t, simd.extract(vertex.exists, lane), simd.extract(expected.exists, lane));
				testing.expect_value(t, simd.extract(vertex.weight, lane), simd.extract(expected.weight, lane));
			}
		}
	}
}

@(test)
hull_distinct_support_packing_preserves_all_masks_shared_sides_and_point_bits :: proc(t: ^testing.T)
{
	// this is the support-stage contract, including sparse terminated lanes rather
	// than only prefix tails. geometry storage is independently owned per slot
	points: [16][4]wide.Vector3_Wide;
	hulls: [16]simulation.Convex_Hull;
	counts: [8]int = {8, 4, 9, 12, 16, 17, 24, 32};
	seed: u32 = 41035;
	for index: int = 0; index < len(hulls); index += 1
	{
		count: int = counts[index % len(counts)];
		hulls[index].point_count = i32(count);
		hulls[index].points = {memory=&points[index][0], length=i32((count+7)/8)};
		for point: int = 0; point < 32; point += 1
		{
			value: math.Vector3 = {
				hull_test_random(&seed)*4-2,
				hull_test_random(&seed)*4-2,
				hull_test_random(&seed)*4-2,
			};
			if point % 3 == 0
			{
				value.x = transmute(f32)u32(0x80000000);
			}
			if point >= count
			{
				value = wide.vector3_wide_read_slot(points[index][0], 0);
			}
			wide.vector3_wide_write_slot(&points[index][point/8], point%8, value);
		}
	}
	for shared: int = 0; shared < 4; shared += 1
	{
		for mask: int = 0; mask < 256; mask += 1
		{
			for trial: int = 0; trial < 8; trial += 1
			{
				depth_context: simulation.Hull_Pair_Depth_Context_Wide;
				direction: wide.Vector3_Wide;
				terminated: wide.I32x8;
				if shared & 1 != 0
				{
					depth_context.shared_hull_a = &hulls[0];
				}
				if shared & 2 != 0
				{
					depth_context.shared_hull_b = &hulls[1];
				}
				for lane: int = 0; lane < 8; lane += 1
				{
					angle: f32 = f32(trial*8+lane)*0.013;
					rotation: math.Matrix3x3 = math.matrix3x3_from_quaternion({0, core_math.sin(angle), 0, core_math.cos(angle)});
					wide.vector3_wide_write_slot(&depth_context.b_local_r_a.x, lane, rotation.x);
					wide.vector3_wide_write_slot(&depth_context.b_local_r_a.y, lane, rotation.y);
					wide.vector3_wide_write_slot(&depth_context.b_local_r_a.z, lane, rotation.z);
					wide.vector3_wide_write_slot(&depth_context.local_offset_a, lane, {f32(lane)*0.17, -0.2, f32(trial)*0.11});
					value: math.Vector3 = {hull_test_random(&seed)*2-1, hull_test_random(&seed)*2-1, hull_test_random(&seed)*2-1};
					if trial == 0
					{
						value = {1, transmute(f32)u32(0x80000000), 0};
					}
					wide.vector3_wide_write_slot(&direction, lane, value);
					if mask & (1 << u32(lane)) == 0
					{
						// no hull pointer is available for an inactive unique lane
						terminated = simd.replace(terminated, lane, -1);
					}
					else
					{
						depth_context.hull_a[lane] = &hulls[(lane+trial)%8];
						depth_context.hull_b[lane] = &hulls[8+(lane+trial)%8];
					}
				}
				// preserve the original vector-merge construction as the independent
				// packing oracle. the scalar support selection itself is unchanged
				direction_a: wide.Vector3_Wide = wide.matrix3x3_wide_transform_transposed(
					wide.vector3_wide_negate(direction), depth_context.b_local_r_a);
				a, b: wide.Vector3_Wide;
				if shared & 1 != 0
				{
					a = simulation.hull_pair_support_shared_bundle_wide(depth_context.shared_hull_a, direction_a);
				}
				if shared & 2 != 0
				{
					b = simulation.hull_pair_support_shared_bundle_wide(depth_context.shared_hull_b, direction);
				}
				for lane: int = 0; lane < 8; lane += 1
				{
					if mask & (1 << u32(lane)) == 0
					{
						continue;
					}
					if shared & 1 == 0
					{
						value: math.Vector3 = simulation.convex_hull_support_trusted(depth_context.hull_a[lane], wide.vector3_wide_read_slot(direction_a, lane));
						wide.vector3_wide_write_slot(&a, lane, value);
					}
					if shared & 2 == 0
					{
						value: math.Vector3 = simulation.convex_hull_support_trusted(depth_context.hull_b[lane], wide.vector3_wide_read_slot(direction, lane));
						wide.vector3_wide_write_slot(&b, lane, value);
					}
				}
				expected_a: wide.Vector3_Wide = wide.vector3_wide_add(
					wide.matrix3x3_wide_transform(a, depth_context.b_local_r_a), depth_context.local_offset_a);
				expected_support: wide.Vector3_Wide = wide.vector3_wide_select(~terminated, wide.vector3_wide_subtract(b, expected_a), {});
				expected_witness: wide.Vector3_Wide = wide.vector3_wide_select(~terminated, b, {});
				actual, witness: wide.Vector3_Wide;
				status: simulation.Physics_Status;
				actual, witness, status = simulation.hull_pair_depth_support_wide(&depth_context, direction, terminated);
				testing.expect_value(t, status, simulation.Physics_Status.Ok);
				testing.expect_value(t, transmute([24]u32)actual, transmute([24]u32)expected_support);
				testing.expect_value(t, transmute([24]u32)witness, transmute([24]u32)expected_witness);
			}
		}
	}
}
