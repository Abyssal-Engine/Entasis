package cooking_tests

import cooking "entasis:cooking"
import physics "entasis:physics"

recipe_test_limits :: proc "contextless" () -> cooking.Fracture_Recipe_Limits
{
	return {points=4096, faces=1024, indices=16384, leaves=1024, depth=128, output_bytes=1<<28, working_bytes=1<<29};
}

recipe_test_box :: proc (ctx: ^cooking.Cooking_Context, extent: physics.Vector3 = {1, 1, 1}) -> (cooking.Cooked_Hull, physics.Status)
{
	points: [8]physics.Vector3;
	for index: int = 0; index < 8; index += 1
	{
		points[index] = {f32(2*(index&1)-1)*extent.x, f32(2*((index>>1)&1)-1)*extent.y, f32(2*((index>>2)&1)-1)*extent.z};
	}
	return cooking.cook_hull(ctx, points[:]);
}

recipe_test_rotation :: proc "contextless" (q: physics.Quaternion) -> [3][3]f64
{
	x, y, z, w: f64 = f64(q.x), f64(q.y), f64(q.z), f64(q.w);
	return {
		{w*w+x*x-y*y-z*z, 2*(x*y-z*w), 2*(x*z+y*w)},
		{2*(x*y+z*w), w*w-x*x+y*y-z*z, 2*(y*z-x*w)},
		{2*(x*z-y*w), 2*(y*z+x*w), w*w-x*x-y*y+z*z},
	};
}

recipe_test_world_point :: proc "contextless" (pose: physics.Rigid_Pose, point: physics.Vector3) -> [3]f64
{
	r: [3][3]f64 = recipe_test_rotation(pose.orientation);
	p: [3]f64 = {f64(point.x), f64(point.y), f64(point.z)};
	return {
		f64(pose.position.x) + r[0][0]*p[0] + r[0][1]*p[1] + r[0][2]*p[2],
		f64(pose.position.y) + r[1][0]*p[0] + r[1][1]*p[1] + r[1][2]*p[2],
		f64(pose.position.z) + r[2][0]*p[0] + r[2][1]*p[1] + r[2][2]*p[2],
	};
}
