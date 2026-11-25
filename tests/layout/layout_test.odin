package layout_tests

import math "entasis:math"
import wide "entasis:internal/wide"

import "core:testing"

@(test)
fixed_simd_layout :: proc(t: ^testing.T)
{
	testing.expect_value(t, size_of(wide.F32x8), 32);
	testing.expect_value(t, align_of(wide.F32x8), 32);
	testing.expect_value(t, size_of(wide.I32x8), 32);
	testing.expect_value(t, size_of(wide.Mask32x8), 32);
	testing.expect_value(t, align_of(wide.Vector3_Wide), wide.PRODUCTION_ALIGNMENT);
}

@(test)
scalar_math_and_memory_layout :: proc(t: ^testing.T)
{
	testing.expect_value(t, offset_of(math.Bounding_Box, min), uintptr(0));
}
