package collision_pairs_tests

import math "entasis:math"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:simd"
import "core:testing"
import cooking "entasis:cooking"
import simulation "entasis:internal/simulation"

box_hull_support_prism :: proc(ctx: ^cooking.Cooking_Context, sides: int, half_height: f32) -> (cooking.Cooked_Hull, simulation.Physics_Status)
{
	points: []math.Vector3 = make([]math.Vector3, sides * 2);
	defer delete(points);
	for index: int = 0; index < sides; index += 1
	{
		angle: f64 = 2 * core_math.PI * f64(index) / f64(sides) + 0.19;
		points[index] = {1.3 * f32(core_math.cos(angle)), -half_height, f32(core_math.sin(angle))};
		points[index+sides] = {points[index].x, half_height, points[index].z};
	}
	return cooking.cook_hull(ctx, points);
}

@(test)
o21_support_callbacks_preserve_o20_all_active_masks :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), simulation.Physics_Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	hulls: [8]cooking.Cooked_Hull;
	sizes: [8]int = {4, 7, 16, 33, 64, 128, 4, 16};
	for lane: int = 0; lane < 8; lane += 1
	{
		status: simulation.Physics_Status;
		hulls[lane], status = box_hull_support_prism(&ctx, sizes[lane], 0.8 + f32(lane) * 0.1);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
	}
	for index: int = 0; index < 48; index += 1
	{
		box_context: simulation.Box_Hull_Depth_Context_Wide;
		directions: wide.Vector3_Wide;
		for lane: int = 0; lane < 8; lane += 1
		{
			hull_lane: int = lane;
			if index & 1 == 0
			{
				hull_lane = index % 8;
			}
			box_context.hulls.hulls[lane] = &hulls[hull_lane].hull;
			angle: f32 = f32(index * 8 + lane) * 0.13;
			direction: math.Vector3 = {core_math.sin(angle), core_math.cos(angle), f32(index % 5 - 2) * 0.19};
			if index % 9 == 0
			{
				direction = {transmute(f32)u32(0x80000000), 1, 0};
			}
			wide.vector3_wide_write_slot(&directions, lane, direction);
			_ = simulation.box_wide_write_slot(&box_context.boxes, lane, {0.2 + f32(index % 5) * 0.3, 0.7, 1.1});
			rotation: math.Matrix3x3 = math.matrix3x3_from_quaternion(math.quaternion_normalize({0.05 * f32(lane - 3), core_math.sin(angle * 0.5), 0.02, core_math.cos(angle * 0.5)}));
			wide.vector3_wide_write_slot(&box_context.hull_local_r_box.x, lane, rotation.x);
			wide.vector3_wide_write_slot(&box_context.hull_local_r_box.y, lane, rotation.y);
			wide.vector3_wide_write_slot(&box_context.hull_local_r_box.z, lane, rotation.z);
			offset: math.Vector3 = {0.13 * f32(index % 5 - 2), 0.2 * f32(lane), -0.11};
			wide.vector3_wide_write_slot(&box_context.local_offset_a, lane, offset);
		}
		for mask: int = 0; mask < 256; mask += 1
		{
			terminated: wide.I32x8;
			for lane: int = 0; lane < 8; lane += 1
			{
				if mask & (1 << uint(lane)) != 0
				{
					terminated = simd.replace(terminated, lane, -1 - i32(lane));
				}
				else
				{
					terminated = simd.replace(terminated, lane, i32(lane));
				}
			}
			actual, actual_on, expected, expected_on: wide.Vector3_Wide;
			actual_status, expected_status: simulation.Physics_Status;
			actual, actual_on, actual_status = simulation.box_hull_depth_support_wide(&box_context, directions, terminated);
			expected, expected_on, expected_status = o20_box_hull_depth_support_wide(&box_context, directions, terminated);
			testing.expect_value(t, actual_status, expected_status);
			testing.expect_value(t, transmute([24]u32)actual, transmute([24]u32)expected);
			testing.expect_value(t, transmute([24]u32)actual_on, transmute([24]u32)expected_on);
		}
	}
	for lane: int = 0; lane < 8; lane += 1
	{
		testing.expect_value(t, cooking.cooked_hull_destroy(&hulls[lane]), simulation.Physics_Status.Ok);
	}
}

@(test)
o21_support_callbacks_preserve_o20_special_bits_and_errors :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), simulation.Physics_Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	hull: cooking.Cooked_Hull;
	status: simulation.Physics_Status;
	hull, status = box_hull_support_prism(&ctx, 16, 1);
	defer cooking.cooked_hull_destroy(&hull);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	bits: [12]u32 = {0, 0x80000000, 1, 0x80000001, 0x00800000, 0x80800000, 0x7f800000, 0xff800000, 0x7fc12345, 0xffc23456, 0x7f812345, 0x3f800000};
	for fault: int = 0; fault < 12; fault += 1
	{
		word_count: int = 1 if fault >= 4 && fault <= 9 else len(bits);
		for word in bits[:word_count]
		{
			for lane: int = 0; lane < 8; lane += 1
			{
				for mask: int = 0; mask < 256; mask += 1
				{
					box_context: simulation.Box_Hull_Depth_Context_Wide;
					directions: wide.Vector3_Wide = {wide.F32x8(0.3), wide.F32x8(0.9), wide.F32x8(-0.1)};
					box_context.boxes = {wide.F32x8(0.7), wide.F32x8(0.6), wide.F32x8(1.1)};
					box_context.hull_local_r_box.x.x = wide.F32x8(1);
					box_context.hull_local_r_box.y.y = wide.F32x8(1);
					box_context.hull_local_r_box.z.z = wide.F32x8(1);
					terminated: wide.I32x8;
					for slot: int = 0; slot < 8; slot += 1
					{
						box_context.hulls.hulls[slot] = &hull.hull;
						if mask & (1 << uint(slot)) != 0
						{
							terminated = simd.replace(terminated, slot, -1);
						}
					}
					value: f32 = transmute(f32)word;
					switch fault
					{
					case 0: directions.x = simd.replace(directions.x, lane, value);
					case 1: box_context.boxes.half_width = simd.replace(box_context.boxes.half_width, lane, value);
					case 2: box_context.hull_local_r_box.x.y = simd.replace(box_context.hull_local_r_box.x.y, lane, value);
					case 3: box_context.local_offset_a.z = simd.replace(box_context.local_offset_a.z, lane, value);
					case 4: box_context.hulls.hulls[lane] = nil;
					case 5: wide.vector3_wide_write_slot(&directions, lane, {});
					case 6: wide.vector3_wide_write_slot(&box_context.hull_local_r_box.x, lane, {});
					        wide.vector3_wide_write_slot(&box_context.hull_local_r_box.y, lane, {});
					        wide.vector3_wide_write_slot(&box_context.hull_local_r_box.z, lane, {});
					case 7: wide.vector3_wide_write_slot(&directions, lane, {1e-11, 0, 0});
					case 8: box_context.hulls.hulls[(lane + 1) % 8] = nil;
					        wide.vector3_wide_write_slot(&directions, lane, {});
					case 9: box_context.boxes.half_width = simd.replace(box_context.boxes.half_width, lane, -1);
					case 10: wide.vector3_wide_write_slot(&directions, lane, {value, value, value});
					case 11: box_context.hull_local_r_box.x.x = simd.replace(box_context.hull_local_r_box.x.x, lane, value);
					         box_context.local_offset_a.x = simd.replace(box_context.local_offset_a.x, lane, value);
					}
					actual, actual_on, expected, expected_on: wide.Vector3_Wide;
					actual_status, expected_status: simulation.Physics_Status;
					actual, actual_on, actual_status = simulation.box_hull_depth_support_wide(&box_context, directions, terminated);
					expected, expected_on, expected_status = o20_box_hull_depth_support_wide(&box_context, directions, terminated);
					testing.expect_value(t, actual_status, expected_status);
					testing.expect_value(t, transmute([24]u32)actual, transmute([24]u32)expected);
					testing.expect_value(t, transmute([24]u32)actual_on, transmute([24]u32)expected_on);
				}
			}
		}
	}
	for mask: int = 0; mask < 2; mask += 1
	{
		actual, actual_on, expected, expected_on: wide.Vector3_Wide;
		actual_status, expected_status: simulation.Physics_Status;
		actual, actual_on, actual_status = simulation.box_hull_depth_support_wide(nil, {}, wide.I32x8(-i32(mask)));
		expected, expected_on, expected_status = o20_box_hull_depth_support_wide(nil, {}, wide.I32x8(-i32(mask)));
		testing.expect_value(t, actual_status, expected_status);
		testing.expect_value(t, transmute([24]u32)actual, transmute([24]u32)expected);
		testing.expect_value(t, transmute([24]u32)actual_on, transmute([24]u32)expected_on);
	}
}
