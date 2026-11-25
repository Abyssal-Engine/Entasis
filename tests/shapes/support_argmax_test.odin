package shapes_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"
import core_math "core:math"
import "core:testing"
import simulation "entasis:internal/simulation"

// scalar reference follows the existing two-stage comparison order. a NaN
// freezes its lane's initial winner. equal dots do not replace earlier points
support_argmax_scalar_reference :: proc "contextless" (points: []math.Vector3, direction: math.Vector3) -> math.Vector3
{
	lane_points: [wide.PRODUCTION_LANE_COUNT]math.Vector3;
	lane_dots: [wide.PRODUCTION_LANE_COUNT]f32;
	for lane: int = 0; lane < wide.PRODUCTION_LANE_COUNT; lane += 1
	{
		point: math.Vector3 = points[0];
		if lane < len(points)
		{
			point = points[lane];
		}
		lane_points[lane] = point;
		lane_dots[lane] = (point.x * direction.x + point.y * direction.y) + point.z * direction.z;
		for index: int = lane + wide.PRODUCTION_LANE_COUNT; index < ((len(points) + 7) / 8) * 8; index += wide.PRODUCTION_LANE_COUNT
		{
			point = points[0];
			if index < len(points)
			{
				point = points[index];
			}
			dot: f32 = (point.x * direction.x + point.y * direction.y) + point.z * direction.z;
			if dot > lane_dots[lane]
			{
				lane_dots[lane] = dot;
				lane_points[lane] = point;
			}
		}
	}
	winner: int = 0;
	for lane: int = 1; lane < wide.PRODUCTION_LANE_COUNT; lane += 1
	{
		if lane_dots[lane] > lane_dots[winner]
		{
			winner = lane;
		}
	}
	return lane_points[winner];
}

@(test)
support_argmax_preserves_lane_ties_and_padded_tails :: proc(t: ^testing.T)
{
	// these caller-backed point streams isolate trusted support selection. they
	// do not pretend to validate arbitrary topology through the public wrapper
	points: [1032]math.Vector3;
	bundles: [129]wide.Vector3_Wide;
	directions: [76]math.Vector3;
	for index: int = 0; index < 64; index += 1
	{
		directions[index] = {
			f32((index * 17) % 31 - 15) * 0.25,
			f32((index * 13) % 29 - 14) * 0.5,
			f32((index * 23) % 37 - 18) * 0.125,
		};
	}
	directions[64] = {1, 0, 0};
	directions[65] = {-1, 0, 0};
	directions[66] = {};
	directions[67] = {transmute(f32)u32(0x80000000), 0, 0};
	directions[68] = {transmute(f32)u32(1), 0, 0};
	directions[69] = {core_math.F32_MAX, core_math.F32_MAX, -core_math.F32_MAX};
	directions[70] = {transmute(f32)u32(0x7f800000), 1, 0};
	directions[71] = {transmute(f32)u32(0x7fc00001), 0, 1};
	directions[72] = {1, transmute(f32)u32(0xff800000), 1};
	directions[73] = {1, -1, transmute(f32)u32(0x33800000)};
	directions[74] = {1, transmute(f32)u32(0xbf800001), 1};
	directions[75] = {1e-11, -1e-11, 1e-11};
	ranges: [4][2]int = {{4, 40}, {65, 72}, {257, 264}, {1025, 1032}};
	scales: [4]f32 = {1, 1, 1e20, 1e-20};
	for range_index: int = 0; range_index < len(ranges); range_index += 1
	{
		for count: int = ranges[range_index][0]; count <= ranges[range_index][1]; count += 1
		{
			for variant: int = 0; variant < len(scales); variant += 1
			{
				for index: int = 0; index < count; index += 1
				{
					points[index] = {
						f32((index * 47) % 127 - 63) * scales[variant],
						f32((index * 31) % 113 - 56) * scales[variant],
						f32((index * 19) % 109 - 54) * scales[variant],
					};
				}
				if variant == 1
				{
					points[0] = {transmute(f32)u32(0x80000000), 0, 0};
					points[1] = {128, -1, 1};
					if count > 8
					{
						points[8] = {128, 2, 2};
					}
					if count > 16
					{
						points[16] = {128, 3, 3};
					}
				}
				bundle_count: int = (count + 7) / 8;
				for index: int = 0; index < bundle_count * 8; index += 1
				{
					point: math.Vector3 = points[0];
					if index < count
					{
						point = points[index];
					}
					wide.vector3_wide_write_slot(&bundles[index / 8], index % 8, point);
				}
				hull: simulation.Convex_Hull = {points={memory=&bundles[0], length=i32(bundle_count)}, point_count=i32(count)};
				for direction_index: int = 0; direction_index < len(directions); direction_index += 1
				{
					actual: math.Vector3 = simulation.convex_hull_support_trusted(&hull, directions[direction_index]);
					expected: math.Vector3 = support_argmax_scalar_reference(points[:count], directions[direction_index]);
					if !testing.expectf(t,
						transmute(u32)actual.x == transmute(u32)expected.x &&
						transmute(u32)actual.y == transmute(u32)expected.y &&
						transmute(u32)actual.z == transmute(u32)expected.z,
						"count=%d variant=%d direction=%d actual=%v expected=%v", count, variant, direction_index, actual, expected,
					)
					{
						return;
					}
				}
				if variant == 1 && count > 8
				{
					// lowest absolute index would pick 1. >= would pick 16
					testing.expect_value(t, simulation.convex_hull_support_trusted(&hull, {1, 0, 0}), points[8]);
				}
			}
		}
	}

	// exercise the actual public producer and wrapper, not the partial streams
	pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok)
	{
		return;
	}
	defer _ = memory.buffer_pool_dispose(&pool);
	cube_points: [8]math.Vector3;
	face_starts: [6]i32;
	face_indices: [24]i32;
	cube_points, face_starts, face_indices, _ = cube_data();
	hull: simulation.Convex_Hull;
	if !testing.expect_value(t, simulation.convex_hull_create(
		&hull, &cube_points[0], len(cube_points), &face_starts[0], len(face_starts), &face_indices[0], len(face_indices), &pool,
	), simulation.Physics_Status.Ok)
	{
		return;
	}
	defer _ = simulation.convex_hull_dispose(&hull, &pool);
	for direction_index: int = 0; direction_index < len(directions); direction_index += 1
	{
		direction: math.Vector3 = directions[direction_index];
		point: math.Vector3;
		status: simulation.Physics_Status;
		point, status = simulation.convex_hull_support(&hull, direction);
		if math.vector3_length_squared(direction) <= 1e-20
		{
			testing.expect_value(t, status, simulation.Physics_Status.Invalid_Argument);
			testing.expect_value(t, point, math.Vector3{});
		}
		else
		{
			// the existing wrapper does not reject NaN/Inf. preserve that scope
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			testing.expect_value(t, point, support_argmax_scalar_reference(cube_points[:], direction));
		}
	}
	invalid_status: simulation.Physics_Status;
	_, invalid_status = simulation.convex_hull_support(nil, {1, 0, 0});
	testing.expect_value(t, invalid_status, simulation.Physics_Status.Invalid_Argument);
}
