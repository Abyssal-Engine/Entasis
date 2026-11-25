// successor motion uses the current parent pose and the same blade response
package destruction_slice

import math "entasis:math"
import physics "entasis:physics"

case_path_body_description :: proc "contextless" (c: ^Case, node: ^Fracture_Node,
	parent: physics.Body_State, side: int, inertia: physics.Body_Inertia) -> physics.Body_Description
{
	p: ^Path_Cut = &c.path;
	offset: physics.Vector3 = math.quaternion_transform(math.vector3_subtract(p.centers[side], node.root_offset), parent.pose.orientation);
	description: physics.Body_Description = parent;
	description.pose.position = math.vector3_add(parent.pose.position, offset);
	description.local_inertia, description.collidable.shape = inertia, p.shapes[side];
	description.velocity.linear = math.vector3_add(parent.velocity.linear, math.vector3_cross(parent.velocity.angular, offset));
	sign: f32 = 1 if side == 0 else -1;
	normal, tangent: physics.Vector3 = c.request.normal, c.request.tangent;
	if p.ray_count > 0
	{
		normal = math.quaternion_transform(normal, parent.pose.orientation);
		tangent = math.quaternion_transform(tangent, parent.pose.orientation);
	}
	description.velocity.linear = math.vector3_add(description.velocity.linear, math.vector3_scale(normal, sign*0.35));
	description.velocity.angular = math.vector3_add(parent.velocity.angular, math.vector3_scale(tangent, sign*0.45));
	return description;
}
