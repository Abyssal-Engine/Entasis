package destruction_precision_breach

import "core:fmt"
import cooking "entasis:cooking"
import assets "entasis_examples:showcases/destruction_assets"
import collections "entasis:collections"
import destruction "entasis:destruction"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"

case_test_opening :: proc(c: ^Case, admitted: ^collections.Presence_Status = nil) -> physics.Status
{
	if c.stop != .Precision_Limit
	{
		c.stop = .None;
	}
	if c.state != .Ready
	{
		return .Invalid_Argument;
	}
	probe: physics.Body_State;
	status: physics.Status;
	probe, status = physics.body_get(&c.world, c.probe_body);
	if status != .Ok
	{
		return status;
	}
	probe.pose = physics.pose(PROBE_ORIGIN);
	probe.velocity = physics.velocity({0, 0, PROBE_SPEED});
	status = physics.body_apply(&c.world, c.probe_body, probe);
	if status == .Ok
	{
		c.stop = .None;
		c.probe_launch_count += 1;
		c.probe_pass_tick = 0;
		if admitted != nil
		{
			admitted^ = .Present;
		}
	}
	return status;
}

case_pick_masonry :: proc "contextless" (user: rawptr, collidable: physics.Collidable_Reference) -> bool
{
	c: ^Case = (^Case)(user);
	if physics.collidable_mobility(collidable) == .Static
	{
		handle, status := physics.collidable_static_handle(collidable);
		return status == .Ok && handle != c.guide[0] && handle != c.guide[1];
	}
	body, status := physics.collidable_body_handle(collidable);
	return status == .Ok && body != c.probe_body;
}

case_hit :: proc(c: ^Case, ray: physics.Ray, admitted: ^collections.Presence_Status = nil,
	backing: ^memory.Backing_Budget = nil) -> physics.Status
{
	if c.state != .Ready
	{
		return .Invalid_Argument;
	}
	c.last_action_chips = 0;
	if c.stop == .Material_Limit
	{
		c.stop = .None;
	}
	hit, status := physics.ray_cast_closest(&c.world, ray, {allow=case_pick_masonry, user_context=c});
	if status != .Ok
	{
		return status;
	}
	body, body_status := physics.collidable_body_handle(hit.collidable);
	if body_status != .Ok
	{
		return .Not_Found;
	}
	_, view, route_status := destruction.session_component_from_body(&c.session, body);
	if route_status != .Ok
	{
		return assets.fracture_session_status(route_status);
	}
	part: int = int(hit.child_index);
	if part == -1 && len(view.geometry.members) == 1
	{
		part = 0;
	}
	if part < 0 || part >= len(view.geometry.members)
	{
		return .Invalid_Description;
	}
	member: destruction.Chunk_ID = view.geometry.members[part];
	if view.geometry.asset.chunks[int(member)].anchor == .World
	{
		return .Not_Found;
	}
	state: physics.Body_State;
	state, status = physics.body_get(&c.world, body);
	if status != .Ok
	{
		return status;
	}
	impact: assets.Fracture_Impact;
	impact, status = assets.fracture_impact(view.geometry, member, state.pose, hit.location, hit.normal,
		ray.direction, 0.99, 0.98, 0.57, incident_depth=1);
	if status != .Ok
	{
		if impact.precision == .Present
		{
			c.stop = .Precision_Limit;
			c.numerical_refusal_count += 1;
		}
		else if status == .Not_Found
		{
			c.no_cut_count += 1;
		}
		return status;
	}
	return case_impact_region(c, view, member, body, state.pose, hit, ray.direction, &impact, admitted, backing);
}

BREACH_CONTACT_OFFSETS :: [8][2]f32{
	{0.15, 0}, {-0.15, 0}, {0, 0.15}, {0, -0.15},
	{0.29, 0.18}, {-0.31, 0.17}, {0.27, -0.22}, {-0.26, -0.24},
};

case_impact_region :: proc(c: ^Case, view: destruction.Session_Component_View, selected: destruction.Chunk_ID,
	body: physics.Body_Handle, frame: physics.Rigid_Pose, hit: physics.Ray_Hit, incident: physics.Vector3, impact: ^assets.Fracture_Impact,
	admitted: ^collections.Presence_Status, backing: ^memory.Backing_Budget) -> physics.Status
{
	geometry: destruction.Session_Geometry = view.geometry;
	component_map: []destruction.Component_ID = view.component_by_chunk;
	pending: [1+len(BREACH_CONTACT_OFFSETS)]destruction.Chunk_ID;
	next: [len(pending)]destruction.Chunk_ID;
	contacts: [len(pending)]Breach_Contact;
	pending[0] = selected;
	contacts[0] = {hit.location, hit.normal};
	count: int = 1;
	face: physics.Vector3 = math.vector3_scale(incident, -1);
	right: physics.Vector3 = assets.fracture_impact_tangent(face, {});
	up: physics.Vector3 = math.vector3_cross(face, right);
	entry: physics.Vector3 = math.vector3_add(hit.location, math.vector3_scale(incident, -0.62));
	filter: physics.Query_Filter = {allow=case_pick_masonry, user_context=c};
	// sample the actual visible contact patch. an untouched child that only
	// crosses the envelope behind the struck surface is not another impact
	for offset in BREACH_CONTACT_OFFSETS
	{
		point: physics.Vector3 = math.vector3_add(entry,
			math.vector3_add(math.vector3_scale(right, offset[0]), math.vector3_scale(up, offset[1])));
		sample, sampled := physics.ray_cast_closest(&c.world, physics.ray(point, incident, 1.26), filter);
		if sampled == .Not_Found
		{
			continue;
		}
		if sampled != .Ok
		{
			return sampled;
		}
		obstacle, mapped := physics.collidable_body_handle(sample.collidable);
		if mapped != .Ok || obstacle != body || sample.child_index < 0 || int(sample.child_index) >= len(geometry.members)
		{
			continue;
		}
		member: destruction.Chunk_ID = geometry.members[int(sample.child_index)];
		if geometry.asset.chunks[int(member)].anchor != .Free ||
			assets.fracture_impact_contains_point(impact, frame, sample.location) == .Missing ||
			assets.fracture_member_reaches_impact(geometry, member, impact) == .Missing
		{
			continue;
		}
		index: int;
		for index < count && pending[index] != member
		{
			index += 1;
		}
		if index == count
		{
			pending[count] = member;
			contacts[count] = {sample.location, sample.normal};
			count += 1;
		}
	}
	refused: collections.Presence_Status;
	completed: collections.Presence_Status;
	for index in 0 ..< count
	{
		member: destruction.Chunk_ID = pending[index];
		outcome, status := case_cut_impact_member(c, &component_map, member, frame, contacts[index].normal, impact,
			pending[index+1:count], next[index+1:count], admitted, backing);
		if outcome == .Complete
		{
			if completed == .Missing
			{
				completed = .Present;
				c.operation_count += 1;
				c.contact_count = 0;
			}
			c.event_tick = c.tick;
			c.contacts[c.contact_count] = contacts[index];
			c.contact_count += 1;
		}
		if status == .Not_Found
		{
			if outcome == .Numerical_Refusal
			{
				refused = .Present;
				c.numerical_refusal_count += 1;
			}
			else
			{
				c.no_cut_count += 1;
			}
			continue;
		}
		if status != .Ok
		{
			return status;
		}
	}
	if completed == .Present
	{
		if refused == .Present
		{
			c.stop = .Mixed_Precision;
		}
		else if c.stop != .Material_Limit
		{
			c.stop = .None;
		}
		return .Ok;
	}
	if refused == .Present
	{
		c.stop = .Precision_Limit;
	}
	return .Not_Found;
}

case_cut_impact_member :: proc(c: ^Case, component_map: ^[]destruction.Component_ID,
	member: destruction.Chunk_ID, frame: physics.Rigid_Pose,
	normal: physics.Vector3, impact: ^assets.Fracture_Impact, pending, next: []destruction.Chunk_ID,
	admitted: ^collections.Presence_Status, backing: ^memory.Backing_Budget) -> (cooking.Cut_Outcome, physics.Status)
{
	token: destruction.Fracture_Token;
	view: destruction.Session_Component_View;
	for candidate in c.tokens[:c.token_count]
	{
		current, route := destruction.session_component_view(&c.session, candidate);
		if route != .Ok
		{
			return .Failed, assets.fracture_session_status(route);
		}
		if raw_data(current.component_by_chunk) == raw_data(component_map^) &&
			int(member) < len(current.component_by_chunk) && current.component_by_chunk[member] == current.component
		{
			token, view = candidate, current;
			break;
		}
	}
	if token == (destruction.Fracture_Token{})
	{
		return .Failed, .Invalid_Description;
	}
	state, status := physics.body_get(&c.world, view.body);
	if status != .Ok
	{
		return .Failed, status;
	}
	local: assets.Fracture_Impact = impact^ if state.pose == frame else assets.fracture_impact_reframe(impact, frame, state.pose);
	status = assets.fracture_impact_prepare_member(&local, view.geometry, member);
	if status != .Ok
	{
		return .Numerical_Refusal, status;
	}
	status = assets.fracture_publication_reserve(&c.live, &c.world, &c.world_pool, &c.session, &c.description,
		local.plane_count + local.site_count, backing);
	if status != .Ok
	{
		return .Failed, status;
	}
	allocation: ^memory.Memory_Status = &backing.allocation if backing != nil else nil;
	_, route := destruction.session_submit_member_fracture(&c.session, token,
		{chunk=member, planes=local.planes[:local.plane_count], interior_sites=local.interior_sites[:local.site_count],
		plane_id=c.session.sequence+1, cohesion_strength_per_area=28}, assets.MEMBER_FRACTURE_LIMITS, allocation,
		minimum_fragment_diameter=assets.FRACTURE_MINIMUM_FRAGMENT_DIAMETER);
	if route != .Ok
	{
		return .Failed, assets.fracture_session_status(route);
	}
	c.member_fracture_count += 1;
	status = assets.fracture_accept(&c.session, admitted, backing);
	if status != .Ok
	{
		return .Failed, status;
	}
	change: destruction.Session_Change = destruction.session_changes(&c.session)[0];
	if change.material_limited == .Present
	{
		c.stop = .Material_Limit;
	}
	outcome: cooking.Cut_Outcome = destruction.session_change_outcome(change);
	transfer_status: physics.Status;
	if outcome == .Complete
	{
		if len(next) > 0
		{
			next_view, view_status := destruction.session_component_view(&c.session, change.children[0]);
			if view_status == .Ok
			{
				component_map^ = next_view.component_by_chunk;
			}
			else
			{
				transfer_status = assets.fracture_session_status(view_status);
			}
		}
		for &id in next
		{
			id = destruction.CHUNK_ID_NONE;
		}
		for parent, id in change.asset_revision.chunk_parents
		{
			for saved, index in pending
			{
				if parent == saved
				{
					if next[index] != destruction.CHUNK_ID_NONE
					{
						transfer_status = .Invalid_Description;
					}
					next[index] = destruction.Chunk_ID(id);
					break;
				}
			}
		}
		for id, index in next
		{
			if id == destruction.CHUNK_ID_NONE
			{
				transfer_status = .Invalid_Description;
			}
			pending[index] = id;
		}
		c.last_action_chips += len(change.fracture_chips);
		c.successful_member_count += 1;
		if state.local_inertia.inverse_mass > 0
		{
			c.loose_recut_count += 1;
		}
		speed: physics.Vector3 = math.vector3_scale(normal, 4.8);
		for chip in change.fracture_chips
		{
			c.last_chip = chip;
			impulse: physics.Status = assets.fracture_chip_impulse(&c.world, &c.session, chip, speed);
			if impulse != .Ok
			{
				transfer_status = impulse;
				break;
			}
		}
	}
	published: physics.Status = case_publish(c, change, member);
	return outcome, transfer_status if published == .Ok else published;
}

case_publish :: proc(c: ^Case, change: destruction.Session_Change, member: destruction.Chunk_ID) -> physics.Status
{
	result: physics.Status = assets.fracture_publication_status(change);
	children: int = len(change.children);
	status: physics.Status = assets.fracture_apply_change(change, &c.live, 0);
	if status == .Ok
	{
		if children > 0
		{
			c.topology_revision += 1;
		}
		status = assets.fracture_session_status(destruction.session_acknowledge_changes(&c.session));
	}
	if status != .Ok || (result != .Ok && (result != .Not_Found || change.publication.state == .Failed))
	{
		label: string = "BREACH_FRACTURE_ERROR";
		if status == .Ok && result == .Not_Found
		{
			label = "BREACH_FRACTURE_PRECISION_LIMIT";
		}
		fmt.eprintfln("%s case_tick=%d actions=%d member_requests=%d loose_recuts=%d sequence=%d operation=%v parent=%v member=%d publication_state=%v publication_status=%v cut_status=%v clip_status=%v cook_status=%v cook_rejection=%v bond_status=%v asset_update_status=%v children=%d cleanup_status=%v",
			label, c.tick, c.operation_count, c.member_fracture_count, c.loose_recut_count, change.sequence, change.operation, change.parent, member,
			change.publication.state, change.publication.status, change.cut_status, change.clip_status, change.cook_status, change.cook_rejection,
			change.bond_status, change.asset_update_status, children, status);
	}
	return result if status == .Ok else status;
}
