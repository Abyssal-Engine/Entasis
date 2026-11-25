package rendering

import "core:math"
import rl "vendor:raylib"
import gl "vendor:raylib/rlgl"
import scene "entasis_tools:physics/scene"

Renderer_Frustum :: struct
{
	planes: [6][4]f32,
	availability: scene.Availability,
}

renderer_frustum :: proc (clip_transform: rl.Matrix) -> Renderer_Frustum
{
	result: Renderer_Frustum = {availability=.Available};
	for axis: int = 0; axis < 3; axis += 1
	{
		for side: int = 0; side < 2; side += 1
		{
			sign: f32 = 1 if side == 0 else -1;
			plane: ^[4]f32 = &result.planes[axis * 2 + side];
			for column: int = 0; column < 4; column += 1
			{
				plane[column] = clip_transform[3, column] + sign * clip_transform[axis, column];
			}
			length: f32 = math.sqrt(plane[0] * plane[0] + plane[1] * plane[1] + plane[2] * plane[2]);
			if !(length > 0)
			{
				return {};
			}
			for &value in plane
			{
				value /= length;
			}
		}
	}
	return result;
}

renderer_camera_frustum :: proc (camera: rl.Camera3D, aspect: f32) -> Renderer_Frustum
{
	near_plane: f64 = gl.GetCullDistanceNear();
	far_plane: f64 = max(gl.GetCullDistanceFar(), f64(rl.Vector3Distance(camera.position, camera.target)) * 4);
	projection: rl.Matrix = rl.MatrixPerspective(camera.fovy * math.PI / 180, aspect, f32(near_plane), f32(far_plane));
	if camera.projection == .ORTHOGRAPHIC
	{
		top: f32 = camera.fovy * 0.5;
		projection = rl.MatrixOrtho(-top * aspect, top * aspect, -top, top, f32(near_plane), f32(far_plane));
	}
	return renderer_frustum(projection * rl.GetCameraMatrix(camera));
}

// scene geometry already carries immutable local bounds from admission. the
// enclosing sphere is conservative under rotation, including offset local COM
renderer_bound_visible :: proc (frustum: ^Renderer_Frustum, geometry: ^scene.Geometry, pose: scene.Pose, marker_scale: f32) -> scene.Availability
{
	if frustum.availability == .Unavailable
	{
		return .Available;
	}
	scale: f32 = max(1, marker_scale) if geometry.kind == .Marker else 1;
	center: scene.Vec3 = scene.pose_transform(pose, (geometry.minimum + geometry.maximum) * (0.5 * scale));
	extent: scene.Vec3 = (geometry.maximum - geometry.minimum) * (0.5 * scale);
	radius: f32 = math.sqrt(extent.x * extent.x + extent.y * extent.y + extent.z * extent.z);
	for plane in frustum.planes
	{
		if plane[0] * center.x + plane[1] * center.y + plane[2] * center.z + plane[3] < -radius
		{
			return .Unavailable;
		}
	}
	return .Available;
}
