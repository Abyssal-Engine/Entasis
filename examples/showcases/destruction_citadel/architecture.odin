// convex stone architecture. the runtime creates every later fracture surface
package destruction_citadel

import "core:math"
import physics "entasis:physics"

architecture_points :: proc "contextless" (
	root: int, points: []physics.Vector3,
) -> (count: int, position: physics.Vector3, mass: f32)
{
	if root < 4
	{
		heights: [4]f32 = {-6, -5.6, 5.6, 6};
		radii: [4]f32 = {1.8, 2.1, 1.5, 1.2};
		for ring: int = 0; ring < 4; ring += 1
		{
			for vertex: int = 0; vertex < 8; vertex += 1
			{
				angle: f64 = 2 * math.PI * f64(vertex) / 8 + math.PI / 8;
				points[8 * ring + vertex] = {radii[ring] * f32(math.cos(angle)), heights[ring], radii[ring] * f32(math.sin(angle))};
			}
		}
		return 32, {f32(2 * (root % 2) - 1) * 7, 6.02, f32(2 * (root / 2) - 1) * 4}, 1000;
	}
	if root < 6
	{
		for corner: int = 0; corner < 8; corner += 1
		{
			x, y, z: f32 = f32(2 * (corner & 1) - 1), f32(2 * ((corner >> 1) & 1) - 1), f32(2 * ((corner >> 2) & 1) - 1);
			points[3 * corner] = {x * 9.65, y * 1.6, z * 2};
			points[3 * corner + 1] = {x * 10, y * 1.25, z * 2};
			points[3 * corner + 2] = {x * 10, y * 1.6, z * 1.65};
		}
		return 24, {0, 13.62, f32(2 * (root - 4) - 1) * 4}, 1200;
	}
	if root == 6
	{
		section: [6][2]f32 = {{-10, -1.15}, {10, -1.15}, {10, -0.35}, {2, 1.15}, {-2, 1.15}, {-10, -0.35}};
		for side: int = 0; side < 2; side += 1
		{
			for point, index in section
			{
				points[side * 6 + index] = {point[0], point[1], f32(2 * side - 1) * 6.5};
			}
		}
		return 12, {0, 16.37, 0}, 1600;
	}
	height: [3]f32 = {-4, 2.8, 4};
	radius: [3]f32 = {1.7, 0.9, 0.08};
	for ring: int = 0; ring < 3; ring += 1
	{
		for vertex: int = 0; vertex < 8; vertex += 1
		{
			angle: f64 = 2 * math.PI * f64(vertex) / 8;
			points[8 * ring + vertex] = {radius[ring] * f32(math.cos(angle)), height[ring], radius[ring] * f32(math.sin(angle))};
		}
	}
	return 24, {0, 21.52, 0}, 600;
}
