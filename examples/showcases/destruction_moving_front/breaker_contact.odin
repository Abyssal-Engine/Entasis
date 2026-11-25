package destruction_moving_front

import core_math "core:math"
import assets "entasis_examples:showcases/destruction_assets"
import collections "entasis:collections"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"

Breaker_Stroke :: struct
{
	contact: Breaker_Contact,
	incoming: physics.Rigid_Pose,
	shape: physics.Shape_Handle,
	entry: f32,
	targeted: collections.Presence_Status,
}

case_breaker_stroke :: proc(c: ^Case, pose: physics.Rigid_Pose, direction, distance: f32) -> (Breaker_Stroke, physics.Status)
{
	hit, swept := case_breaker_sweep(c, pose, direction, distance);
	if swept == .Not_Found
	{
		return {}, .Ok;
	}
	if swept != .Ok
	{
		return {}, swept;
	}
	contact, routed := case_breaker_contact(c, hit);
	if routed == .Not_Found
	{
		return {}, .Ok;
	}
	if routed != .Ok
	{
		return {}, routed;
	}
	target, status := physics.body_get(&c.world, contact.body);
	if status != .Ok
	{
		return {}, status;
	}
	return {contact=contact, incoming=target.pose, shape=target.collidable.shape, entry=hit.sweep.t1, targeted=.Present}, .Ok;
}

case_breaker_child_pose :: proc "contextless" (child: physics.Compound_Child, pose: physics.Rigid_Pose) -> physics.Rigid_Pose
{
	return physics.pose(physics.rigid_pose_transform(child.local_position, pose),
		math.quaternion_concatenate(child.local_orientation, pose.orientation));
}

case_breaker_children :: proc "contextless" (world: ^physics.World, shape: physics.Shape_Handle) -> ([]physics.Compound_Child, physics.Status)
{
	info, status := physics.shape_inspect(world, shape);
	if status != .Ok
	{
		return nil, status;
	}
	switch info.type_id
	{
	case physics.SHAPE_TYPE_COMPOUND:
		compound, route := physics.shape_borrow_typed(world, shape, physics.Compound);
		if route != .Ok
		{
			return nil, route;
		}
		return compound.children.memory[:compound.children.length], .Ok;
	case physics.SHAPE_TYPE_BIG_COMPOUND:
		compound, route := physics.shape_borrow_typed(world, shape, physics.Big_Compound);
		if route != .Ok
		{
			return nil, route;
		}
		return compound.children.memory[:compound.children.length], .Ok;
	case physics.SHAPE_TYPE_CONVEX_HULL:
		return nil, .Ok;
	}
	return nil, .Invalid_Description;
}

case_breaker_surface :: proc "contextless" (world: ^physics.World, shape: physics.Shape_Handle, pose: physics.Rigid_Pose,
	point: physics.Vector3) -> (collections.Presence_Status, physics.Status)
{
	hull, status := physics.shape_borrow_typed(world, shape, physics.Convex_Hull);
	if status != .Ok
	{
		return .Missing, status;
	}
	local: physics.Vector3 = physics.rigid_pose_transform_by_inverse(point, pose);
	residual: f64 = -max(f64);
	scale: f64 = 0;
	for face in 0 ..< int(hull.face_start_indices.length)
	{
		normal, offset := physics.convex_hull_get_face_plane(hull, face);
		x: f64 = f64(normal.x)*f64(local.x);
		y: f64 = f64(normal.y)*f64(local.y);
		z: f64 = f64(normal.z)*f64(local.z);
		residual = max(residual, x+y+z-f64(offset));
		scale = max(scale, abs(x)+abs(y)+abs(z)+abs(f64(offset)));
	}
	// bound the witness reconstruction, inverse pose transform and hull plane evaluation
	scale += abs(f64(point.x))+abs(f64(point.y))+abs(f64(point.z))+
		abs(f64(pose.position.x))+abs(f64(pose.position.y))+abs(f64(pose.position.z));
	error: f64 = 32*f64(core_math.F32_EPSILON)*scale;
	return .Present if abs(residual) <= error else .Missing, .Ok;
}

case_actual_breaker_contact :: proc(c: ^Case, head: physics.Rigid_Pose, target: physics.Body_State,
	member: int) -> (physics.Vector3, physics.Vector3, collections.Presence_Status, physics.Status)
{
	tool, status := physics.shape_borrow_typed(&c.world, c.tool_shape, physics.Compound);
	if status != .Ok
	{
		return {}, {}, .Missing, status;
	}
	nose: physics.Compound_Child = tool.children.memory[BREAKER_HEAD_CHILD];
	nose_pose: physics.Rigid_Pose = case_breaker_child_pose(nose, head);
	shape: physics.Shape_Handle = target.collidable.shape;
	pose: physics.Rigid_Pose = target.pose;
	children, route := case_breaker_children(&c.world, shape);
	if route != .Ok
	{
		return {}, {}, .Missing, route;
	}
	if children != nil
	{
		if member >= len(children)
		{
			return {}, {}, .Missing, .Invalid_Description;
		}
		child: physics.Compound_Child = children[member];
		shape, pose = child.shape_index, case_breaker_child_pose(child, pose);
	}
	manifold, query := physics.collision_query(&c.world, nose.shape_index, nose_pose, shape, pose);
	if query == .Not_Found
	{
		return {}, {}, .Missing, .Ok;
	}
	if query != .Ok
	{
		return {}, {}, .Missing, query;
	}
	if manifold.kind != .Convex || manifold.convex.count <= 0
	{
		return {}, {}, .Missing, .Invalid_Description;
	}
	point: physics.Vector3;
	depth: f32;
	for row in manifold.convex.contacts[:manifold.convex.count]
	{
		point = math.vector3_add(point, row.offset);
		depth += row.depth;
	}
	if depth <= 0
	{
		return {}, {}, .Missing, .Ok;
	}
	inverse_count: f32 = 1/f32(manifold.convex.count);
	point = math.vector3_add(nose_pose.position, math.vector3_scale(point, inverse_count));
	surface, verified := case_breaker_surface(&c.world, shape, pose, point);
	if verified != .Ok || surface == .Missing
	{
		return {}, {}, .Missing, verified;
	}
	normal: physics.Vector3 = manifold.convex.normal;
	nose_point: physics.Vector3 = math.vector3_subtract(point, math.vector3_scale(normal, depth*inverse_count));
	surface, verified = case_breaker_surface(&c.world, nose.shape_index, nose_pose, nose_point);
	return point, normal, surface, verified;
}

case_breaker_pay_stroke :: proc(c: ^Case, stroke: Breaker_Stroke, head, solved: physics.Rigid_Pose, direction: f32,
	backing: ^memory.Backing_Budget) -> physics.Status
{
	if stroke.targeted == .Missing
	{
		case_clear_front_contact(c);
		return .Ok;
	}
	contact: Breaker_Contact = stroke.contact;
	token, view, route := destruction.session_component_from_body(&c.session, contact.body);
	if route == .Stale || (route == .Ok &&
		(token != contact.token || contact.child >= len(view.geometry.members) || view.geometry.members[contact.child] != contact.member))
	{
		case_clear_front_contact(c);
		return .Ok;
	}
	if route != .Ok
	{
		return assets.fracture_session_status(route);
	}
	target, status := physics.body_get(&c.world, contact.body);
	if status != .Ok
	{
		return status;
	}
	if target.collidable.shape != stroke.shape
	{
		case_clear_front_contact(c);
		return .Ok;
	}
	point, normal, surface, actual := case_actual_breaker_contact(c, solved, target, contact.child);
	if actual != .Ok
	{
		return actual;
	}
	if surface == .Missing
	{
		case_clear_front_contact(c);
		return .Ok;
	}
	same: bool = c.obstruction == contact.token && c.obstruction_member == contact.member;
	if !same
	{
		case_clear_front_contact(c);
	}
	head_delta: [3]f64 = cooking.convex_clip_relative64(solved.position, head.position, 1);
	target_delta, target_error := case_breaker_target_motion(point, stroke.incoming, target.pose);
	relative: [3]f64 = head_delta-target_delta;
	axis_error: [3]f64 = case_breaker_position_error(head.position, solved.position);
	head_travel: f64 = f64(direction)*head_delta[0];
	if head_travel < -axis_error[0]
	{
		case_clear_front_contact(c);
		return .Ok;
	}
	relative_travel: f64 = f64(direction)*relative[0];
	relative_error: [3]f64 = axis_error+target_error;
	entry_error: f64 = relative_error[0]+2*f64(core_math.F32_EPSILON)*abs(f64(stroke.entry));
	if head_travel <= axis_error[0] || relative_travel <= relative_error[0] || relative_travel+entry_error < f64(stroke.entry)
	{
		return .Ok;
	}
	approach: f64;
	approach_error: f64;
	normal64: [3]f64 = {f64(normal.x), f64(normal.y), f64(normal.z)};
	for axis in 0 ..< 3
	{
		approach -= normal64[axis]*relative[axis];
		approach_error += abs(normal64[axis])*(relative_error[axis]+2*f64(core_math.F32_EPSILON)*abs(relative[axis]));
	}
	if approach <= approach_error || (same && c.stop == .Obstruction && target.local_inertia.inverse_mass > 0)
	{
		return .Ok;
	}
	if view.geometry.asset.chunks[contact.member].anchor == .World
	{
		return case_breaker_obstruct(c, contact, target.local_inertia.inverse_mass, .Foundation);
	}
	c.contact_count += 1;
	return case_breaker_impact(c, contact, target, view.geometry, point, normal, direction, backing);
}

case_breaker_position_error :: proc "contextless" (from, to: physics.Vector3) -> [3]f64
{
	return 2*f64(core_math.F32_EPSILON)*[3]f64{
		max(abs(f64(to.x)), abs(f64(from.x))),
		max(abs(f64(to.y)), abs(f64(from.y))),
		max(abs(f64(to.z)), abs(f64(from.z))),
	};
}

case_breaker_target_motion :: proc "contextless" (point: physics.Vector3, from, to: physics.Rigid_Pose) -> (delta, error: [3]f64)
{
	delta = cooking.convex_clip_relative64(to.position, from.position, 1);
	error = case_breaker_position_error(from.position, to.position);
	for axis in 0 ..< 3
	{
		if delta[axis] == 0
		{
			error[axis] = 0;
		}
	}
	if from.orientation != to.orientation
	{
		old_rotation: [3][3]f64 = destruction.asset_cut_rotation(from.orientation);
		new_rotation: [3][3]f64 = destruction.asset_cut_rotation(to.orientation);
		// carry the same solved material point through both orientations in the body-centered frame
		relative: [3]f64 = cooking.convex_clip_relative64(point, to.position, 1);
		local: [3]f64 = relative[0]*new_rotation[0]+relative[1]*new_rotation[1]+relative[2]*new_rotation[2];
		for axis in 0 ..< 3
		{
			rotation_delta: [3]f64 = new_rotation[axis]-old_rotation[axis];
			delta[axis] += cooking.convex_clip_dot64(rotation_delta, local);
			error[axis] += 8*f64(core_math.F32_EPSILON)*(abs(local[0])+abs(local[1])+abs(local[2]));
		}
	}
	return;
}
