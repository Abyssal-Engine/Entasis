// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package wide

import math "entasis:math"

import "base:intrinsics"

math_validate_f32x8 :: proc "contextless" (value: F32x8, lane_count: int = -1)
{
	when math.CHECKMATH != 0
	{
		count := lane_count;
		if count < -1 || count > PRODUCTION_LANE_COUNT
		{
			intrinsics.debug_trap();
			return;
		}
		if count == -1
		{
			count = PRODUCTION_LANE_COUNT;
		}
		lanes := transmute([PRODUCTION_LANE_COUNT]f32)value;
		for lane in 0 ..< count
		{
			if math.math_check_f32(lanes[lane]) != .Ok
			{
				intrinsics.debug_trap();
			}
		}
	}
}

math_validate_f32x8_masked :: proc "contextless" (value: F32x8, lane_mask: I32x8)
{
	when math.CHECKMATH != 0
	{
		lanes := transmute([PRODUCTION_LANE_COUNT]f32)value;
		masks := transmute([PRODUCTION_LANE_COUNT]i32)lane_mask;
		for lane in 0 ..< PRODUCTION_LANE_COUNT
		{
			if masks[lane] != 0 && math.math_check_f32(lanes[lane]) != .Ok
			{
				intrinsics.debug_trap();
			}
		}
	}
}

math_validate_vector2_wide :: proc "contextless" (value: Vector2_Wide, lane_count: int = -1)
{
	when math.CHECKMATH != 0
	{
		math_validate_f32x8(value.x, lane_count);
		math_validate_f32x8(value.y, lane_count);
	}
}

math_validate_vector3_wide :: proc "contextless" (value: Vector3_Wide, lane_count: int = -1)
{
	when math.CHECKMATH != 0
	{
		math_validate_f32x8(value.x, lane_count);
		math_validate_f32x8(value.y, lane_count);
		math_validate_f32x8(value.z, lane_count);
	}
}

math_validate_matrix2x2_wide :: proc "contextless" (value: Matrix2x2_Wide, lane_count: int = -1)
{
	when math.CHECKMATH != 0
	{
		math_validate_vector2_wide(value.x, lane_count);
		math_validate_vector2_wide(value.y, lane_count);
	}
}

math_validate_matrix2x3_wide :: proc "contextless" (value: Matrix2x3_Wide, lane_count: int = -1)
{
	when math.CHECKMATH != 0
	{
		math_validate_vector3_wide(value.x, lane_count);
		math_validate_vector3_wide(value.y, lane_count);
	}
}

math_validate_matrix3x3_wide :: proc "contextless" (value: Matrix3x3_Wide, lane_count: int = -1)
{
	when math.CHECKMATH != 0
	{
		math_validate_vector3_wide(value.x, lane_count);
		math_validate_vector3_wide(value.y, lane_count);
		math_validate_vector3_wide(value.z, lane_count);
	}
}

math_validate_quaternion_wide :: proc "contextless" (value: Quaternion_Wide, lane_count: int = -1)
{
	when math.CHECKMATH != 0
	{
		math_validate_f32x8(value.x, lane_count);
		math_validate_f32x8(value.y, lane_count);
		math_validate_f32x8(value.z, lane_count);
		math_validate_f32x8(value.w, lane_count);
	}
}

math_validate_symmetric3x3_wide :: proc "contextless" (value: Symmetric3x3_Wide, lane_count: int = -1)
{
	when math.CHECKMATH != 0
	{
		math_validate_f32x8(value.xx, lane_count);
		math_validate_f32x8(value.yx, lane_count);
		math_validate_f32x8(value.yy, lane_count);
		math_validate_f32x8(value.zx, lane_count);
		math_validate_f32x8(value.zy, lane_count);
		math_validate_f32x8(value.zz, lane_count);
	}
}

math_validate_symmetric6x6_wide :: proc "contextless" (value: Symmetric6x6_Wide, lane_count: int = -1)
{
	when math.CHECKMATH != 0
	{
		math_validate_symmetric3x3_wide(value.a, lane_count);
		math_validate_matrix3x3_wide(value.b, lane_count);
		math_validate_symmetric3x3_wide(value.d, lane_count);
	}
}

math_validate_vector2_wide_masked :: proc "contextless" (value: Vector2_Wide, lane_mask: I32x8)
{
	when math.CHECKMATH != 0
	{
		math_validate_f32x8_masked(value.x, lane_mask);
		math_validate_f32x8_masked(value.y, lane_mask);
	}
}

math_validate_vector3_wide_masked :: proc "contextless" (value: Vector3_Wide, lane_mask: I32x8)
{
	when math.CHECKMATH != 0
	{
		math_validate_f32x8_masked(value.x, lane_mask);
		math_validate_f32x8_masked(value.y, lane_mask);
		math_validate_f32x8_masked(value.z, lane_mask);
	}
}

math_validate_matrix2x2_wide_masked :: proc "contextless" (value: Matrix2x2_Wide, lane_mask: I32x8)
{
	when math.CHECKMATH != 0
	{
		math_validate_vector2_wide_masked(value.x, lane_mask);
		math_validate_vector2_wide_masked(value.y, lane_mask);
	}
}

math_validate_matrix2x3_wide_masked :: proc "contextless" (value: Matrix2x3_Wide, lane_mask: I32x8)
{
	when math.CHECKMATH != 0
	{
		math_validate_vector3_wide_masked(value.x, lane_mask);
		math_validate_vector3_wide_masked(value.y, lane_mask);
	}
}

math_validate_matrix3x3_wide_masked :: proc "contextless" (value: Matrix3x3_Wide, lane_mask: I32x8)
{
	when math.CHECKMATH != 0
	{
		math_validate_vector3_wide_masked(value.x, lane_mask);
		math_validate_vector3_wide_masked(value.y, lane_mask);
		math_validate_vector3_wide_masked(value.z, lane_mask);
	}
}

math_validate_quaternion_wide_masked :: proc "contextless" (value: Quaternion_Wide, lane_mask: I32x8)
{
	when math.CHECKMATH != 0
	{
		math_validate_f32x8_masked(value.x, lane_mask);
		math_validate_f32x8_masked(value.y, lane_mask);
		math_validate_f32x8_masked(value.z, lane_mask);
		math_validate_f32x8_masked(value.w, lane_mask);
	}
}

math_validate_symmetric3x3_wide_masked :: proc "contextless" (value: Symmetric3x3_Wide, lane_mask: I32x8)
{
	when math.CHECKMATH != 0
	{
		math_validate_f32x8_masked(value.xx, lane_mask);
		math_validate_f32x8_masked(value.yx, lane_mask);
		math_validate_f32x8_masked(value.yy, lane_mask);
		math_validate_f32x8_masked(value.zx, lane_mask);
		math_validate_f32x8_masked(value.zy, lane_mask);
		math_validate_f32x8_masked(value.zz, lane_mask);
	}
}

math_validate_symmetric6x6_wide_masked :: proc "contextless" (value: Symmetric6x6_Wide, lane_mask: I32x8)
{
	when math.CHECKMATH != 0
	{
		math_validate_symmetric3x3_wide_masked(value.a, lane_mask);
		math_validate_matrix3x3_wide_masked(value.b, lane_mask);
		math_validate_symmetric3x3_wide_masked(value.d, lane_mask);
	}
}
