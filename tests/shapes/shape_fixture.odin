package shapes_tests

import math "entasis:math"
import memory "entasis:memory"
import "core:testing"
import simulation "entasis:internal/simulation"

prepare_pool :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool)
{
	testing.expect_value(t, memory.buffer_pool_initialize(pool, 128), memory.Memory_Status.Ok);
	for power in 0 ..= 20
	{
		testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(pool, 131072, power), memory.Memory_Status.Ok);
	}
}

expect_near :: proc(t: ^testing.T, actual, expected, epsilon: f32)
{
	testing.expect(t, abs(actual - expected) <= epsilon);
}

cube_data :: proc() -> (
	points: [8]math.Vector3, face_starts: [6]i32, face_indices: [24]i32, triangles: [12]simulation.Triangle,
)
{
	points = {
		{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
		{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1},
	};
	face_starts = {0, 4, 8, 12, 16, 20};
	face_indices = {
		0, 3, 2, 1,
		4, 5, 6, 7,
		0, 4, 7, 3,
		1, 2, 6, 5,
		0, 1, 5, 4,
		3, 7, 6, 2,
	};
	for face in 0 ..< len(face_starts)
	{
		start := int(face_starts[face]);
		a := points[face_indices[start]];
		b := points[face_indices[start + 1]];
		c := points[face_indices[start + 2]];
		d := points[face_indices[start + 3]];
		triangles[face * 2] = {a, b, c};
		triangles[face * 2 + 1] = {a, c, d};
	}
	return;
}
