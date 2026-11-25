#+test
package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:math"
import "core:testing"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"

@(test)
renderer_bounds_cull_without_losing_visible_fragments :: proc (t: ^testing.T)
{
	projection: rl.Matrix = rl.MatrixPerspective(math.PI / 4, 1, 0.1, 100);
	view: rl.Matrix = rl.MatrixLookAt({0, 0, 5}, {}, {0, 1, 0});
	frustum: rendering.Renderer_Frustum = rendering.renderer_frustum(projection * view);
	box: scene.Geometry = {kind=.Box, minimum={-0.5, -0.5, -0.5}, maximum={0.5, 0.5, 0.5}};
	testing.expect_value(t, rendering.renderer_bound_visible(&frustum, &box, scene.IDENTITY, 1), scene.Availability.Available);
	testing.expect_value(t, rendering.renderer_bound_visible(&frustum, &box, {position={20, 0, 0}, orientation=quaternion128(1)}, 1), scene.Availability.Unavailable);
	// intersecting the near plane must not make a fragment disappear
	testing.expect_value(t, rendering.renderer_bound_visible(&frustum, &box, {position={0, 0, 4.95}, orientation=quaternion128(1)}, 1), scene.Availability.Available);
	testing.expect_value(t, rendering.renderer_bound_visible(&frustum, &box, {position={0, 0, 10}, orientation=quaternion128(1)}, 1), scene.Availability.Unavailable);
	local: scene.Pose = {position={2, 0, 0}, orientation=quaternion128(1)};
	parent: scene.Pose = {orientation=rl.QuaternionFromAxisAngle({0, 1, 0}, math.PI / 2)};
	testing.expect_value(t, rendering.renderer_bound_visible(&frustum, &box, scene.pose_compose(parent, local), 1), scene.Availability.Available);
	parent.position.x = 100;
	testing.expect_value(t, rendering.renderer_bound_visible(&frustum, &box, scene.pose_compose(parent, local), 1), scene.Availability.Unavailable);
	parent.position.x = 0;
	testing.expect_value(t, rendering.renderer_bound_visible(&frustum, &box, scene.pose_compose(parent, local), 1), scene.Availability.Available);
}
