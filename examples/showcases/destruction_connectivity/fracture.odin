package destruction_connectivity

import core_math "core:math"
import "core:slice"
import assets "entasis_examples:showcases/destruction_assets"
import destruction "entasis:destruction"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"

DEBRIS_CUT_IMPULSE :: f32(5);

Cut_Contact_Kind :: enum u8
{
	None, Projectile, Debris,
}

Cut_Proposal :: struct
{
	kind: Cut_Contact_Kind,
	member: destruction.Chunk_ID,
	identity: destruction.Session_Shape_Identity,
	point, inward, approach: physics.Vector3,
	material_point, material_normal, material_incident: physics.Vector3,
	impulse: f32,
}

case_propose_cut :: proc(c: ^Case, target: Impact_Target, proposal: Cut_Proposal)
{
	if case_member_role(c, target.chunk) == .Fixed
	{
		return;
	}
	record: Cut_Proposal = proposal;
	record.member = target.chunk;
	geometry: ^destruction.Session_Geometry = &target.component.view.geometry;
	record.identity = geometry.slot_identities[geometry.asset.chunks[int(target.chunk)].shape_slot];
	record.material_point, record.material_normal = target.local_point, target.local_normal;
	record.material_incident = math.quaternion_transform(proposal.approach,
		math.quaternion_conjugate(target.component.body.pose.orientation));
	c.cut_proposals[c.proposal_count] = record;
	c.proposal_count += 1;
}

@(private="file")
case_contact_order :: proc (a, b: Cut_Proposal) -> slice.Ordering
{
	if a.member != b.member
	{
		return .Less if a.member < b.member else .Greater;
	}
	if a.material_point.x != b.material_point.x
	{
		return .Less if a.material_point.x < b.material_point.x else .Greater;
	}
	if a.material_point.y != b.material_point.y
	{
		return .Less if a.material_point.y < b.material_point.y else .Greater;
	}
	if a.material_point.z != b.material_point.z
	{
		return .Less if a.material_point.z < b.material_point.z else .Greater;
	}
	if a.impulse != b.impulse
	{
		return .Less if a.impulse > b.impulse else .Greater;
	}
	if a.kind != b.kind
	{
		return .Less if a.kind < b.kind else .Greater;
	}
	// a vertex can belong to different incident facets at the same point
	for vector, index in ([2]physics.Vector3{a.material_normal, a.material_incident})
	{
		other: physics.Vector3 = b.material_normal if index == 0 else b.material_incident;
		if vector.x != other.x
		{
			return .Less if vector.x < other.x else .Greater;
		}
		if vector.y != other.y
		{
			return .Less if vector.y < other.y else .Greater;
		}
		if vector.z != other.z
		{
			return .Less if vector.z < other.z else .Greater;
		}
	}
	return .Equal;
}

case_merge_contact_regions :: proc(c: ^Case)
{
	slice.sort_by_cmp(c.cut_proposals[:c.proposal_count], case_contact_order);
	written, start: int;
	source: destruction.Chunk_ID = destruction.CHUNK_ID_NONE;
	for record in c.cut_proposals[:c.proposal_count]
	{
		if source != record.member
		{
			start, source = written, record.member;
		}
		merged: int = -1;
		for prior, index in c.cut_proposals[start:written]
		{
			if math.vector3_dot(prior.material_normal, record.material_normal) < 0.94
			{
				continue;
			}
			delta: physics.Vector3 = math.vector3_subtract(prior.material_point, record.material_point);
			radius: f32 = 0.47*clamp(core_math.sqrt(max(prior.impulse, record.impulse)/PROJECTILE_BREAK_IMPULSE), 0.38, 1.3);
			if math.vector3_dot(delta, delta) <= radius*radius
			{
				merged = start+index;
				break;
			}
		}
		if merged < 0
		{
			c.cut_proposals[written] = record;
			written += 1;
		}
		else if record.impulse > c.cut_proposals[merged].impulse
		{
			c.cut_proposals[merged] = record;
		}
	}
	c.proposal_count = written;
}

@(private="file")
case_fracture_contact :: proc(c: ^Case, proposal: Cut_Proposal) -> physics.Status
{
	member: destruction.Chunk_ID = proposal.member;
	token: destruction.Fracture_Token = c.member_tokens[int(member)];
	component, status := case_masonry_component(c, token);
	if status != .Ok
	{
		return status;
	}
	geometry: destruction.Session_Geometry = component.view.geometry;
	chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
	if chunk.anchor != .Free || geometry.slot_identities[chunk.shape_slot] != proposal.identity
	{
		return .Invalid_Description;
	}
	anchor: physics.Vector3 = physics.rigid_pose_transform(math.vector3_subtract(proposal.material_point, geometry.local_center),
		component.body.pose);
	normal: physics.Vector3 = math.quaternion_transform(proposal.material_normal, component.body.pose.orientation);
	incident: physics.Vector3 = math.quaternion_transform(proposal.material_incident, component.body.pose.orientation);
	intensity: f32 = clamp(core_math.sqrt(proposal.impulse/PROJECTILE_BREAK_IMPULSE), 0.38, 1.3);
	hull: ^physics.Convex_Hull = &geometry.asset.shape_slots[chunk.shape_slot].hull;
	chunk_inverse: physics.Quaternion = math.quaternion_conjugate(chunk.local_pose.orientation);
	local_normal: physics.Vector3 = math.quaternion_transform(proposal.material_normal, chunk_inverse);
	tangent: physics.Vector3 = assets.fracture_impact_tangent(local_normal, math.quaternion_transform(proposal.material_incident, chunk_inverse));
	across: physics.Vector3 = math.vector3_cross(local_normal, tangent);
	low, high: [2]f32;
	for index in 0 ..< int(hull.point_count)
	{
		point := physics.convex_hull_get_point(hull, index);
		p: [2]f32 = {math.vector3_dot(tangent, point), math.vector3_dot(across, point)};
		if index == 0
		{
			low, high = p, p;
		}
		else
		{
			for value, axis in p
			{
				low[axis], high[axis] = min(low[axis], value), max(high[axis], value);
			}
		}
	}
	width: f32 = min(0.53*intensity, 0.90*(high[0]-low[0]));
	height: f32 = min(0.47*intensity, 0.88*(high[1]-low[1]));
	impact: assets.Fracture_Impact;
	impact, status = assets.fracture_impact(geometry, member, component.body.pose, anchor, normal, incident,
		width, height, 0.68*intensity);
	if status == .Not_Found
	{
		if impact.precision == .Present
		{
			c.numerical_refusal_count += 1;
		}
		else
		{
			c.no_cut_count += 1;
		}
		return .Ok;
	}
	if status != .Ok
	{
		return status;
	}
	leaves: int = impact.plane_count + impact.site_count;
	degree: int = len(destruction.asset_neighbors(geometry.asset, member));
	// removing one vertex from a connected graph can leave at most one group per neighbor
	new_bonds: int = degree*(leaves-1) + leaves*(leaves-1)/2;
	status = case_reserve_replacement(c, degree + leaves, c.member_count + leaves - 1, c.bond_count + new_bonds);
	if status != .Ok || case_grow_span(c, &c.cut_members, leaves) != .Ok ||
		case_grow_span(c, &c.cut_events, c.cut_event_count + 1) != .Ok
	{
		return .Capacity_Missing if status == .Ok else status;
	}
	c.operation = "bridge material fracture";
	allocation: ^memory.Memory_Status = &c.backing.allocation if c.backing != nil else nil;
	_, submit := destruction.session_submit_member_fracture(&c.session, token,
		{chunk=member, planes=impact.planes[:impact.plane_count], interior_sites=impact.interior_sites[:impact.site_count],
		plane_id=c.session.sequence+1, cohesion_strength_per_area=90}, assets.MEMBER_FRACTURE_LIMITS, allocation,
		minimum_fragment_diameter=assets.FRACTURE_MINIMUM_FRAGMENT_DIAMETER);
	if submit != .Ok
	{
		return assets.fracture_session_status(submit);
	}
	c.admitted_count += 1;
	status = case_commit_request(c);
	if status != .Ok
	{
		return status;
	}
	change: destruction.Session_Change = destruction.session_changes(&c.session)[0];
	outcome := destruction.session_change_outcome(change);
	switch outcome
	{
	case .Complete:
		c.cut_token, c.cut_source = token, member;
		if c.cut_tick != c.tick
		{
			c.cut_event_count = 0;
		}
		c.cut_tick, c.cut_point, c.cut_normal, c.cut_impulse = c.tick, proposal.point,
			math.vector3_scale(proposal.inward, -1), proposal.impulse;
		c.cut_events[c.cut_event_count] = {point=c.cut_point, normal=c.cut_normal, impulse=c.cut_impulse, tick=c.tick};
		c.cut_event_count += 1;
		c.runtime_cut_count += 1;
		c.runtime_bisection_count += len(change.asset_revision.partition.geometry.steps);
		c.zone_fractures[case_member_zone(c, member)] += 1;
		if proposal.kind == .Debris
		{
			c.secondary_cut_count += 1;
		}
		else
		{
			c.shot_damage_count += 1;
			c.last_hit_result = .Fractured;
		}
	case .No_Cut:
		c.no_cut_count += 1;
		if change.material_limited == .Present
		{
			c.last_batch_material_limited = .Present;
		}
	case .Numerical_Refusal: c.numerical_refusal_count += 1;
	case .Failed:
	}
	return case_publish(c, proposal.identity);
}

case_cut_after_contacts :: proc(c: ^Case) -> physics.Status
{
	before: [3]int = {c.runtime_cut_count, c.no_cut_count, c.numerical_refusal_count};
	if c.proposal_count > 0
	{
		c.last_batch_material_limited = .Missing;
	}
	defer
	{
		if c.proposal_count > 0
		{
			c.last_batch_completed = c.runtime_cut_count - before[0];
			c.last_batch_no_cuts = c.no_cut_count - before[1];
			c.last_batch_numerical_refusals = c.numerical_refusal_count - before[2];
		}
	}
	slice.sort_by_cmp(c.cut_proposals[:c.proposal_count], case_contact_order);
	for index in 0 ..< c.proposal_count
	{
		proposal: Cut_Proposal = c.cut_proposals[index];
		c.cut_proposals[index].kind = .None;
		if proposal.kind == .None
		{
			continue;
		}
		status: physics.Status = case_fracture_contact(c, proposal);
		if status != .Ok
		{
			return status;
		}
	}
	return case_commit_impact_damage(c);
}
