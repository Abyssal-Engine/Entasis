package destruction_connectivity

import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"

// borrowed graph data for one synchronous read phase
Masonry_Component :: struct
{
	token: destruction.Fracture_Token,
	view: destruction.Session_Component_View,
	body: physics.Body_State,
}

case_masonry_component :: proc(c: ^Case, token: destruction.Fracture_Token) -> (Masonry_Component, physics.Status)
{
	component: Masonry_Component = {token=token};
	session_status: destruction.Session_Status;
	component.view, session_status = destruction.session_component_view(&c.session, token);
	if session_status != .Ok
	{
		return {}, .Invalid_Description;
	}
	status: physics.Status;
	component.body, status = physics.body_get(&c.world, component.view.body);
	return component, status;
}

case_chunk_target :: proc(c: ^Case, chunk: destruction.Chunk_ID, point, normal: physics.Vector3) -> (Target, physics.Status)
{
	index: int = int(chunk);
	if index < 0 || index >= c.member_count
	{
		return {}, .Not_Found;
	}
	component: Masonry_Component;
	status: physics.Status;
	component, status = case_masonry_component(c, c.member_tokens[index]);
	if status != .Ok
	{
		return {}, status;
	}
	return case_describe_chunk(c, &component, chunk, point, normal), .Ok;
}

case_describe_chunk :: proc(c: ^Case, component: ^Masonry_Component, chunk: destruction.Chunk_ID,
	point, normal: physics.Vector3) -> Target
{
	geometry: ^destruction.Session_Geometry = &component.view.geometry;
	role: assets.Bridge_Role = case_member_role(c, chunk);
	names: [assets.Bridge_Role]string = {.Fixed="Protected foundation", .Left_Pier="Left pier stone", .Right_Pier="Right pier stone",
		.Deck="Deck stone", .Arch="Arch stone", .Parapet="Parapet stone", .Plinth="Plinth stone", .Outer_Pier="Outer pier stone",
		.Tower_Shaft="Tower wall stone", .Tower_Battlement="Battlement stone"};
	target: Target = {state=.Loose if component.body.local_inertia.inverse_mass > 0 else .Supported, chunk=chunk,
		token=component.token, body=component.view.body, name=names[role], point=point, normal=normal};
	if role == .Fixed
	{
		target.state = .Fixed;
	}
	for edge in destruction.asset_neighbors(geometry.asset, chunk)
	{
		target.maximum_health += geometry.asset.bonds[int(edge.bond)].strength;
		target.health += component.view.bond_health[int(edge.bond)];
	}
	target.integrity = target.health/target.maximum_health if target.maximum_health > 0 else 0;
	local: destruction.Chunk = geometry.asset.chunks[int(chunk)];
	hull: ^physics.Convex_Hull = &geometry.asset.shape_slots[int(local.shape_slot)].hull;
	for vertex: int = 0; vertex < int(hull.point_count); vertex += 1
	{
		position: physics.Vector3 = physics.rigid_pose_transform(physics.convex_hull_get_point(hull, vertex), local.local_pose);
		position = physics.rigid_pose_transform(math.vector3_subtract(position, geometry.local_center), component.body.pose);
		if vertex == 0
		{
			target.minimum, target.maximum = position, position;
		}
		else
		{
			target.minimum = math.vector3_min(target.minimum, position);
			target.maximum = math.vector3_max(target.maximum, position);
		}
	}
	return target;
}

case_target :: proc(c: ^Case, ray: physics.Ray) -> (Target, physics.Status)
{
	hit: physics.Ray_Hit;
	status: physics.Status;
	hit, status = case_masonry_ray(c, ray);
	if status != .Ok
	{
		return {}, status;
	}
	body: physics.Body_Handle;
	body, status = physics.collidable_body_handle(hit.collidable);
	if status != .Ok
	{
		static_handle: physics.Static_Handle;
		static_handle, status = physics.collidable_static_handle(hit.collidable);
		if status != .Ok
		{
			return {}, status;
		}
		state: physics.Static_State;
		state, status = physics.static_get(&c.world, static_handle);
		if status != .Ok
		{
			return {}, status;
		}
		child: physics.Compound_Child;
		if static_handle == c.floor
		{
			bed, borrow := physics.shape_borrow_typed(&c.world, state.shape, physics.Big_Compound);
			if borrow != .Ok
			{
				return {}, borrow;
			}
			child = bed.children.memory[hit.child_index];
		}
		else
		{
			bank, borrow := physics.shape_borrow_typed(&c.world, state.shape, physics.Compound);
			if borrow != .Ok
			{
				return {}, borrow;
			}
			child = bank.children.memory[hit.child_index];
		}
		orientation: physics.Quaternion = math.quaternion_concatenate(child.local_orientation, state.pose.orientation);
		position: physics.Vector3 = physics.rigid_pose_transform(child.local_position, state.pose);
		bounds: physics.Shape_Bounds;
		bounds, status = physics.shape_bounds(&c.world, child.shape_index, orientation);
		return {state=.Fixed, name="Protected terrain", point=hit.location, normal=hit.normal,
			minimum=math.vector3_add(position, bounds.min), maximum=math.vector3_add(position, bounds.max)}, status;
	}
	component: Masonry_Component;
	session_status: destruction.Session_Status;
	component.token, component.view, session_status = destruction.session_component_from_body(&c.session, body);
	if session_status != .Ok
	{
		return {}, .Not_Found if component.token.object == 0 else .Invalid_Description;
	}
	component.body, status = physics.body_get(&c.world, component.view.body);
	if status != .Ok
	{
		return {}, status;
	}
	members: []destruction.Chunk_ID = component.view.geometry.members;
	if len(members) == 1
	{
		return case_describe_chunk(c, &component, members[0], hit.location, hit.normal), .Ok;
	}
	if hit.child_index < 0 || int(hit.child_index) >= len(members)
	{
		return {}, .Not_Found;
	}
	return case_describe_chunk(c, &component, members[hit.child_index], hit.location, hit.normal), .Ok;
}
