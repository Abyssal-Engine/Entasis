// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package entasis_math

import "base:intrinsics"
import "core:math"

CHECKMATH :: #config(CHECKMATH, 0);

math_check_f32 :: proc "contextless" (value: f32) -> Math_Check_Status
{
	if math.is_nan(value) || math.is_inf(value, 0)
	{
		return .Non_Finite;
	}
	return .Ok;
}

math_validate_f32 :: proc "contextless" (value: f32)
{
	when CHECKMATH != 0
	{
		if math_check_f32(value) != .Ok
		{
			intrinsics.debug_trap();
		}
	}
}

math_validate_vector2 :: proc "contextless" (value: Vector2)
{
	when CHECKMATH != 0
	{
		if math_check_f32(vector2_length_squared(value)) != .Ok
		{
			intrinsics.debug_trap();
		}
	}
}

math_validate_vector3 :: proc "contextless" (value: Vector3)
{
	when CHECKMATH != 0
	{
		if math_check_f32(vector3_length_squared(value)) != .Ok
		{
			intrinsics.debug_trap();
		}
	}
}

math_validate_vector4 :: proc "contextless" (value: Vector4)
{
	when CHECKMATH != 0
	{
		if math_check_f32(vector4_length_squared(value)) != .Ok
		{
			intrinsics.debug_trap();
		}
	}
}

math_validate_matrix3x3 :: proc "contextless" (value: Matrix3x3)
{
	when CHECKMATH != 0
	{
		math_validate_vector3(value.x);
		math_validate_vector3(value.y);
		math_validate_vector3(value.z);
	}
}

math_validate_matrix :: proc "contextless" (value: Matrix)
{
	when CHECKMATH != 0
	{
		math_validate_vector4(value.x);
		math_validate_vector4(value.y);
		math_validate_vector4(value.z);
		math_validate_vector4(value.w);
	}
}

math_validate_quaternion :: proc "contextless" (value: Quaternion)
{
	when CHECKMATH != 0
	{
		if math_check_f32(quaternion_length_squared(value)) != .Ok
		{
			intrinsics.debug_trap();
		}
	}
}

math_validate_orientation :: proc "contextless" (value: Quaternion)
{
	when CHECKMATH != 0
	{
		length_squared := quaternion_length_squared(value);
		if math_check_f32(length_squared) != .Ok && abs(1 - length_squared) < 1e-5
		{
			intrinsics.debug_trap();
		}
	}
}

math_validate_symmetric3x3 :: proc "contextless" (value: Symmetric3x3)
{
	when CHECKMATH != 0
	{
		math_validate_f32(value.xx);
		math_validate_f32(value.yx);
		math_validate_f32(value.yy);
		math_validate_f32(value.zx);
		math_validate_f32(value.zy);
		math_validate_f32(value.zz);
	}
}

math_validate_affine :: proc "contextless" (value: Affine_Transform)
{
	when CHECKMATH != 0
	{
		math_validate_matrix3x3(value.linear_transform);
		math_validate_vector3(value.translation);
	}
}

math_validate_bounding_box :: proc "contextless" (value: Bounding_Box)
{
	when CHECKMATH != 0
	{
		math_validate_vector3(value.min);
		math_validate_vector3(value.max);
	}
}

math_validate_bounding_sphere :: proc "contextless" (value: Bounding_Sphere)
{
	when CHECKMATH != 0
	{
		math_validate_vector3(value.center);
		math_validate_f32(value.radius);
	}
}
