// one bounded owner-thread cut per visible step, using the production jobs API
package destruction_citadel

import math "entasis:math"

import core_math "core:math"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

case_cut_plane :: proc "contextless" (node: ^Fracture_Node, ordinal: int) -> cooking.Convex_Clip_Plane
{
	first: physics.Vector3 = physics.convex_hull_get_point(&node.source.hull, 0);
	lower, upper: physics.Vector3 = first, first;
	for vertex: int = 1; vertex < int(node.source.hull.point_count); vertex += 1
	{
		point: physics.Vector3 = physics.convex_hull_get_point(&node.source.hull, vertex);
		lower = {min(lower.x, point.x), min(lower.y, point.y), min(lower.z, point.z)};
		upper = {max(upper.x, point.x), max(upper.y, point.y), max(upper.z, point.z)};
	}
	extent: physics.Vector3 = math.vector3_subtract(upper, lower);
	normal: physics.Vector3 = {0.31, 0.23, 0.29};
	if extent.x >= extent.y && extent.x >= extent.z
	{
		normal.x = 1;
	}
	else if extent.y >= extent.z
	{
		normal.y = 1;
	}
	else
	{
		normal.z = 1;
	}
	if ordinal & 1 != 0
	{
		normal.x = -normal.x;
	}
	if ordinal & 2 != 0
	{
		normal.z = -normal.z;
	}
	length: f32 = core_math.sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
	return {normal=math.vector3_scale(normal, 1 / length), offset=0};
}

case_cut_next :: proc (c: ^Case) -> physics.Status
{
	index: int = c.pending[c.pending_head];
	node: ^Fracture_Node = &c.nodes[index];
	job_index: int = c.cut_count;
	c.operation = "runtime source awaken";
	status: physics.Status = physics.body_awaken(&c.world, node.body);
	if status != .Ok
	{
		return status;
	}
	parent: physics.Body_State;
	parent, status = physics.body_get(&c.world, node.body);
	if status != .Ok
	{
		return status;
	}
	plane: cooking.Convex_Clip_Plane = case_cut_plane(node, index);
	if node.depth == 0 && node.root == c.impact_root
	{
		local_impact: physics.Vector3 = physics.rigid_pose_transform_by_inverse(c.impact_position, parent.pose);
		plane.offset = 0.65 * f64(math.vector3_dot(plane.normal, local_impact));
	}
	limits: destruction.Fracture_Limits = {points=256, faces=MAX_FACES, indices=2048,
		cut_depth=4, fragments=2, output_bytes=1 << 20, working_bytes=1 << 20};
	c.operation = "runtime cut admission";
	submit_status: destruction.Session_Status;
	_, submit_status = destruction.session_submit_cut(&c.session, node.token, plane, u64(job_index + 1), limits);
	if submit_status != .Ok || destruction.session_execute(&c.session, .Mailbox) != .Ok
	{
		return .Invalid_Description;
	}
	c.operation = "runtime replacement commit";
	commit_status: destruction.Session_Status;
	_, commit_status = destruction.session_commit(&c.session, 1);
	if commit_status != .Ok
	{
		return .Invalid_Description;
	}
	change: destruction.Session_Change = destruction.session_changes(&c.session)[0];
	if change.publication.state != .Ready
	{
		return .Invalid_Description;
	}
	node.state = .Retired;
	if node.depth == 0
	{
		c.parents[node.root] = physics.body_handle_invalid();
	}
	c.cut_records[job_index] = {parent=index, children={c.node_count, c.node_count + 1},
		tick=c.tick, parent_body=node.body, parent_pose=parent.pose, lineage=change.lineage};
	status = physics.contact_user_remove_body(&c.users, node.body);
	if status != .Ok
	{
		return status;
	}
	for token, side in change.children
	{
		child_index: int = c.node_count;
		geometry: destruction.Session_Geometry;
		geometry_status: destruction.Session_Status;
		geometry, geometry_status = destruction.session_geometry(&c.session, token);
		body: physics.Body_Handle = change.output.fragments[side].body;
		if geometry_status != .Ok
		{
			return .Invalid_Description;
		}
		child: ^Fracture_Node = &c.nodes[child_index];
		child^ = {root=node.root, parent=index, depth=geometry.depth, source=geometry.hull,
			mass=geometry.mass, body=body, token=token, face_kinds=geometry.faces};
		c.node_count += 1;
		status = physics.contact_user_set_body(&c.users, child.body, NODE_USER_BASE + u64(child_index));
		if status != .Ok
		{
			return status;
		}
		if child.depth < c.root_cut_depth[child.root]
		{
			child.state = .Queued;
			c.pending[c.pending_count] = child_index;
			c.pending_count += 1;
		}
		else
		{
			// one small separation impulse per final leaf. the solver's actual
			// impact and inherited rigid motion supply the dominant momentum
			speed: f32 = 1.5 if child.root == c.impact_root else 0.7;
			direction: physics.Vector3 = math.quaternion_transform(plane.normal, parent.pose.orientation);
			if side == 1
			{
				direction = math.vector3_scale(direction, -1);
			}
			status = physics.body_apply_linear_impulse(&c.world, child.body, math.vector3_scale(direction, child.mass * speed));
			if status != .Ok
			{
				return status;
			}
		}
	}
	c.operation = "runtime publication retirement";
	if destruction.session_acknowledge_changes(&c.session) != .Ok
	{
		return .Shape_In_Use;
	}
	if node.depth == 0
	{
		status = physics.shape_remove(&c.world, c.original_shapes[node.root]);
		if status != .Ok
		{
			return status;
		}
		c.original_shapes[node.root] = physics.shape_handle_invalid();
	}
	c.cut_count += 1;
	c.current_leaf_count += 1;
	c.pending_head += 1;
	c.latest_cut_parent = index;
	c.latest_cut_children = c.cut_records[job_index].children;
	c.latest_cut_tick = c.tick;
	case_publish_bodies(c);
	c.topology_revision += 1;
	if c.cut_count > 1
	{
		c.phase = .Collapse;
	}
	c.operation = "runtime collapse";
	return .Ok;
}
