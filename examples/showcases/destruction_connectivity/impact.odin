package destruction_connectivity

import "base:intrinsics"
import collections "entasis:collections"
import assets "entasis_examples:showcases/destruction_assets"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"

IMPACT_MINIMUM_SPEED :: f32(2);
MORTAR_MINIMUM_SPEED :: f32(0.75);
MORTAR_MINIMUM_IMPULSE :: f32(64);
MORTAR_IMPULSE_GAIN :: f32(0.05);
IMPACT_DAMAGE_GAIN :: f32(50);
IMPACT_RADIUS :: f32(2);
DEBRIS_BREAK_WORK :: f32(160);
IMPACT_MAXIMUM_DAMAGE :: f32(80);
// five millimeters resolves the authored contact position within the local damage radius
CONTACT_PROJECTION_SETTINGS :: physics.Distance_Query_Settings{0.005, 0.0001, 256};

// these views expire before the snapshot's first Session mutation
Impact_Target :: struct
{
	chunk: destruction.Chunk_ID,
	component: ^Masonry_Component,
	local_point, local_normal: physics.Vector3,
}

Supported_Impact :: struct
{
	point, impulse, torque: physics.Vector3,
	present: collections.Presence_Status,
}

Impact_Surface :: enum u8
{
	Terrain, Masonry,
}

Impact_Root :: struct
{
	first_region, end_region, first_point, end_point: int,
}

case_contact_regions :: proc(c: ^Case) -> physics.Status
{
	if case_grow_span(c, &c.impact_roots, c.contact_count) != .Ok
	{
		return .Capacity_Missing;
	}
	region_count, point_count: int;
	for &event, index in c.contact_events[:c.contact_count]
	{
		root: ^Impact_Root = &c.impact_roots[index];
		root^ = {first_region=region_count, end_region=region_count, first_point=point_count, end_point=point_count};
		availability: destruction.Contact_Damage_Availability = destruction.contact_damage_availability(&event, .Begin_And_Persist);
		if availability == .Invalid_Solver_Data
		{
			return .Invalid_Description;
		}
		if availability != .Eligible
		{
			continue;
		}
		body: physics.Body_Handle = event.contact_data.body_handles[0];
		handles, read := physics.body_constraint_count(&c.world, body);
		if read != .Ok
		{
			return read;
		}
		if region_count == max(int) || case_grow_span(c, &c.impact_regions, region_count+1) != .Ok ||
			case_grow_span(c, &c.impact_handles, handles) != .Ok
		{
			return .Capacity_Missing;
		}
		written, _, status := physics.body_constraints(&c.world, body, c.impact_handles[:handles]);
		if status != .Ok
		{
			return status;
		}
		c.impact_regions[region_count] = event.contact_data;
		region_count += 1;
		for handle in c.impact_handles[:written]
		{
			if handle == event.constraint
			{
				continue;
			}
			data, contact_status := physics.solver_contact_data(&c.world, handle);
			if contact_status == .Not_Found
			{
				continue;
			}
			if contact_status != .Ok
			{
				return contact_status;
			}
			if data.pair_a != event.a || data.pair_b != event.b
			{
				continue;
			}
			if region_count == max(int) || case_grow_span(c, &c.impact_regions, region_count+1) != .Ok
			{
				return .Capacity_Missing;
			}
			c.impact_regions[region_count] = data;
			region_count += 1;
		}
		for &data in c.impact_regions[root.first_region:region_count]
		{
			if int(data.contact_count) > max(int)-point_count
			{
				return .Capacity_Missing;
			}
			point_count += int(data.contact_count);
		}
		root.end_region, root.end_point = region_count, point_count;
	}
	if point_count > max(int)/2 || case_grow_span(c, &c.cut_proposals, 2*point_count) != .Ok ||
		case_grow_span(c, &c.impact_pressure, point_count) != .Ok || case_grow_span(c, &c.shot_loads, point_count) != .Ok
	{
		return .Capacity_Missing;
	}
	return .Ok;
}

case_contact_component :: proc(c: ^Case, handle: physics.Body_Handle) -> (Masonry_Component, physics.Status)
{
	component: Masonry_Component;
	session_status: destruction.Session_Status;
	component.token, component.view, session_status = destruction.session_component_from_body(&c.session, handle);
	if session_status != .Ok
	{
		return {}, .Invalid_Description;
	}
	status: physics.Status;
	component.body, status = physics.body_get(&c.world, component.view.body);
	return component, status;
}

case_impact_target :: proc(c: ^Case, component: ^Masonry_Component, point: physics.Vector3) -> (Impact_Target, physics.Status)
{
	geometry: ^destruction.Session_Geometry = &component.view.geometry;
	body: ^physics.Body_State = &component.body;
	closest: physics.Shape_Distance_Result;
	closest_status: physics.Status;
	c.operation = "masonry contact closest point";
	closest, closest_status = physics.shape_closest_point(&c.world, point, body.collidable.shape, body.pose, CONTACT_PROJECTION_SETTINGS);
	if closest_status != .Ok
	{
		return {}, closest_status;
	}
	child: int = 0 if len(geometry.members) == 1 else int(closest.child_b);
	if child < 0 || child >= len(geometry.members)
	{
		return {}, .Invalid_Description;
	}
	member: destruction.Chunk_ID = geometry.members[child];
	chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
	hull: ^physics.Convex_Hull = &geometry.asset.shape_slots[chunk.shape_slot].hull;
	asset_point: physics.Vector3 = math.vector3_add(geometry.local_center,
		physics.rigid_pose_transform_by_inverse(closest.geometry.point_b, body.pose));
	point_on_hull: physics.Vector3 = physics.rigid_pose_transform_by_inverse(asset_point, chunk.local_pose);
	// a penetrating point against a solid can have distance zero. project that
	// witness to its nearest actual hull plane before constructing the lens
	signed_distance: f32 = -max(f32);
	outward: physics.Vector3;
	for face in 0 ..< int(hull.face_start_indices.length)
	{
		normal, offset := physics.convex_hull_get_face_plane(hull, face);
		distance: f32 = math.vector3_dot(point_on_hull, normal) - offset;
		if distance > signed_distance
		{
			signed_distance, outward = distance, normal;
		}
	}
	point_on_hull = math.vector3_subtract(point_on_hull, math.vector3_scale(outward, signed_distance));
	return {chunk=member, component=component, local_point=physics.rigid_pose_transform(point_on_hull, chunk.local_pose),
		local_normal=math.quaternion_transform(outward, chunk.local_pose.orientation)}, .Ok;
}

case_impact_velocity :: proc(c: ^Case, handle: physics.Body_Handle, offset: physics.Vector3) -> (physics.Vector3, physics.Status)
{
	for motion in c.motions[:c.motion_count]
	{
		if motion.body == handle
		{
			return math.vector3_add(motion.velocity.linear, math.vector3_cross(motion.velocity.angular, offset)), .Ok;
		}
	}
	return {}, .Invalid_Description;
}

@(private="file")
case_mortar_weight :: proc "contextless" (view: ^destruction.Session_Component_View, target: Impact_Target,
	edge: destruction.Adjacency_Entry) -> f32
{
	id: int = int(edge.bond);
	if view.bond_health[id] <= 0 || view.component_by_chunk[int(edge.neighbor)] != view.component
	{
		return 0;
	}
	bond: destruction.Bond = view.geometry.asset.bonds[id];
	distance: f32 = math.vector3_length(math.vector3_subtract(bond.centroid, target.local_point));
	return bond.area*max(0, 1-distance/IMPACT_RADIUS);
}

case_impact_intents :: proc(c: ^Case, target: Impact_Target, amount: f32) -> int
{
	view: ^destruction.Session_Component_View = &target.component.view;
	if amount <= 0 || len(view.geometry.members) == 1
	{
		return 0;
	}
	neighbors := destruction.asset_neighbors(view.geometry.asset, target.chunk);
	total: f32;
	for edge in neighbors
	{
		total += case_mortar_weight(view, target, edge);
	}
	if total <= 0
	{
		return 0;
	}
	// a single contact load is shared by the local joint areas. retain the
	// peak on each joint across the snapshot's manifold observations
	count: int;
	for edge in neighbors
	{
		damage: f32 = amount*(case_mortar_weight(view, target, edge)/total);
		if damage > 0
		{
			id: int = int(edge.bond);
			c.impact_damage[id] = max(c.impact_damage[id], damage);
			count += 1;
		}
	}
	return count;
}

@(private="file")
case_impact_mortar_load :: proc(c: ^Case, target: Impact_Target, closing, impulse: f32) -> f32
{
	load: f32 = IMPACT_DAMAGE_GAIN*max(0, closing-IMPACT_MINIMUM_SPEED);
	if target.component.view.geometry.mass > 4*PROJECTILE_MASS && impulse >= MORTAR_MINIMUM_IMPULSE &&
		(target.component.body.local_inertia.inverse_mass > 0 || case_member_zone(c, target.chunk) != .Center)
	{
		for member in target.component.view.geometry.members
		{
			role: assets.Bridge_Role = case_member_role(c, member);
			if role == .Arch || role == .Deck || role == .Parapet || role == .Tower_Shaft
			{
				// use solver load on a falling structural section, even at its slower closing speed
				load = max(load, IMPACT_DAMAGE_GAIN*(closing-MORTAR_MINIMUM_SPEED)+MORTAR_IMPULSE_GAIN*impulse);
				break;
			}
		}
	}
	return min(IMPACT_MAXIMUM_DAMAGE, load, MORTAR_IMPULSE_GAIN*impulse*max(0, closing));
}

@(private="file")
case_perched_damage :: proc(c: ^Case, component: ^Masonry_Component, offset: physics.Vector3, load: f32) -> (int, physics.Status)
{
	point: physics.Vector3 = math.vector3_add(component.body.pose.position, offset);
	if point.y < assets.BRIDGE_DECK_PROBE.y/2
	{
		return 0, .Ok;
	}
	target, status := case_impact_target(c, component, point);
	if status != .Ok
	{
		return 0, status;
	}
	if case_member_center_payload(c, target.chunk) == .Missing
	{
		return 0, .Ok;
	}
	return case_impact_intents(c, target, load), .Ok;
}

case_stage_reaction :: proc(c: ^Case, target: Impact_Target, point, impulse: physics.Vector3)
{
	if target.component.body.local_inertia.inverse_mass > 0
	{
		return;
	}
	staged: ^Supported_Impact = &c.reactions[int(target.chunk)];
	if staged.present == .Missing
	{
		staged.point, staged.present = point, .Present;
	}
	staged.impulse = math.vector3_add(staged.impulse, impulse);
	staged.torque = math.vector3_add(staged.torque, math.vector3_cross(math.vector3_subtract(point, staged.point), impulse));
}

case_commit_supported_impacts :: proc(c: ^Case, impacts: []Supported_Impact) -> physics.Status
{
	for token, index in c.tokens[:c.token_count]
	{
		body: physics.Body_Handle = c.body_handles[index];
		state, status := physics.body_get(&c.world, body);
		if status != .Ok
		{
			return status;
		}
		if state.local_inertia.inverse_mass == 0
		{
			continue;
		}
		geometry, route := destruction.session_geometry(&c.session, token);
		if route != .Ok
		{
			return assets.fracture_session_status(route);
		}
		linear, angular: physics.Vector3;
		present: collections.Presence_Status;
		for member in geometry.members
		{
			share: Supported_Impact = impacts[int(member)];
			if share.present == .Present
			{
				present = .Present;
				linear = math.vector3_add(linear, share.impulse);
				angular = math.vector3_add(angular, math.vector3_add(share.torque,
					math.vector3_cross(math.vector3_subtract(share.point, state.pose.position), share.impulse)));
			}
		}
		if present == .Present
		{
			status = physics.body_apply_linear_impulse(&c.world, body, linear);
			if status == .Ok
			{
				status = physics.body_apply_angular_impulse(&c.world, body, angular);
			}
			if status != .Ok
			{
				return status;
			}
		}
	}
	return .Ok;
}

case_contact_impacts :: proc(c: ^Case) -> physics.Status
{
	c.operation = "bridge contact snapshot";
	status: physics.Status = case_drain_contacts(c);
	if status != .Ok
	{
		return status;
	}
	status = case_contact_regions(c);
	if status != .Ok
	{
		return status;
	}
	intrinsics.mem_zero(raw_data(c.impact_damage), c.bond_count*size_of(f32));
	intrinsics.mem_zero(raw_data(c.reactions), c.member_count*size_of(Supported_Impact));
	c.proposal_count = 0;
	best: [PROJECTILE_COUNT]Shot_Contact;
	solver_pairs: [PROJECTILE_COUNT]int;
	for root, index in c.impact_roots[:c.contact_count]
	{
		if root.first_region != root.end_region
		{
			shot_index, _ := case_projectile_event(&c.contact_events[index]);
			if shot_index >= 0 && c.projectiles[shot_index].state == .Flight
			{
				solver_pairs[shot_index] += 1;
			}
		}
	}
	for root, index in c.impact_roots[:c.contact_count]
	{
		if root.first_region == root.end_region
		{
			continue;
		}
		event: ^physics.Contact_Event = &c.contact_events[index];
		regions: []physics.Solver_Contact_Data = c.impact_regions[root.first_region:root.end_region];
		shot_index, other := case_projectile_event(event);
		if shot_index < 0
		{
			status = case_masonry_contact_impacts(c, event.kind, regions, c.impact_pressure[root.first_point:root.end_point]);
			if status != .Ok
			{
				return status;
			}
			continue;
		}
		projectile: ^Projectile = &c.projectiles[shot_index];
		if projectile.state != .Flight
		{
			continue;
		}
		reaction: physics.Vector3;
		if solver_pairs[shot_index] == 1
		{
			reaction, status = case_projectile_reaction(c, projectile);
			if status != .Ok
			{
				return status;
			}
		}
		contact: Shot_Contact;
		count: int;
		count, status = case_projectile_contact(c, projectile, other, regions, reaction, &contact,
			c.shot_loads[root.first_point:root.end_point]);
		if status != .Ok
		{
			return status;
		}
		status = case_projectile_loads(c, other, c.shot_loads[root.first_point:root.first_point+count]);
		if status != .Ok
		{
			return status;
		}
		if case_projectile_contact_precedes(contact, best[shot_index]) == .Present
		{
			best[shot_index] = contact;
		}
	}
	for contact, index in best
	{
		if contact.impulse <= 0
		{
			continue;
		}
		status = case_projectile_damage(c, contact);
		if status != .Ok
		{
			return status;
		}
		c.projectiles[index].state = .Spent;
		c.shot_impact_count += 1;
	}
	case_merge_contact_regions(c);
	return .Ok;
}

case_masonry_contact_impacts :: proc(c: ^Case, event_kind: physics.Contact_Event_Kind,
	regions: []physics.Solver_Contact_Data, pressure: []f32) -> physics.Status
{
	primary: ^physics.Solver_Contact_Data = &regions[0];
	bodies: [2]Masonry_Component;
	for handle, index in primary.body_handles[:primary.body_count]
	{
		body_status: physics.Status;
		bodies[index], body_status = case_contact_component(c, handle);
		if body_status != .Ok
		{
			return body_status;
		}
	}
	positive: int;
	masonry_damage: int;
	pressure_total: f32;
	point_index: int;
	intrinsics.mem_zero(raw_data(pressure), len(pressure)*size_of(f32));
	for &data in regions
	{
		for point in data.contacts[:data.contact_count]
		{
			index_in_root: int = point_index;
			point_index += 1;
			if point.normal_impulse <= 0
			{
				continue;
			}
			offsets: [2]physics.Vector3 = {point.offset_a, math.vector3_subtract(point.offset_a, data.offset_b)};
			velocity_a: physics.Vector3;
			velocity_status: physics.Status;
			velocity_a, velocity_status = case_impact_velocity(c, data.body_handles[0], offsets[0]);
			if velocity_status != .Ok
			{
				return velocity_status;
			}
			velocity_b: physics.Vector3;
			if data.body_count == 2
			{
				velocity_b, velocity_status = case_impact_velocity(c, data.body_handles[1], offsets[1]);
				if velocity_status != .Ok
				{
					return velocity_status;
				}
			}
			relative: physics.Vector3 = math.vector3_subtract(velocity_a, velocity_b);
			closing: f32 = -math.vector3_dot(relative, point.normal);
			if closing <= MORTAR_MINIMUM_SPEED
			{
				if event_kind == .Persist && data.body_count == 2 && point.depth > 0
				{
					pressure[index_in_root] = point.normal_impulse;
					pressure_total += point.normal_impulse;
				}
				continue;
			}
			point_damage: int;
			surface: Impact_Surface = .Masonry if data.body_count == 2 else .Terrain;
			for index in 0 ..< int(data.body_count)
			{
				world_point: physics.Vector3 = math.vector3_add(bodies[index].body.pose.position, offsets[index]);
				target, target_status := case_impact_target(c, &bodies[index], world_point);
				if target_status != .Ok
				{
					return target_status;
				}
				if case_member_role(c, target.chunk) == .Fixed
				{
					surface = .Terrain;
					continue;
				}
				side: f32 = 1 if index == 0 else -1;
				inward: physics.Vector3 = math.vector3_scale(point.normal, side);
				case_stage_reaction(c, target, world_point, math.vector3_scale(inward, point.normal_impulse));
				if closing > IMPACT_MINIMUM_SPEED && point.normal_impulse >= DEBRIS_CUT_IMPULSE &&
					0.5*point.normal_impulse*closing >= DEBRIS_BREAK_WORK
				{
					case_propose_cut(c, target, {kind=.Debris, point=world_point, inward=inward,
						approach=math.vector3_scale(relative, -side), impulse=point.normal_impulse});
					point_damage += 1;
				}
				else
				{
					load: f32 = case_impact_mortar_load(c, target, closing, point.normal_impulse);
					point_damage += case_impact_intents(c, target, load);
				}
			}
			positive += point_damage;
			if surface == .Masonry
			{
				masonry_damage += point_damage;
			}
		}
	}
	if pressure_total > MORTAR_MINIMUM_IMPULSE
	{
		active: [2]collections.Presence_Status;
		for handle, index in primary.body_handles[:primary.body_count]
		{
			if bodies[index].body.local_inertia.inverse_mass == 0 || bodies[index].body.pose.position.y < assets.BRIDGE_DECK_PROBE.y/2
			{
				continue;
			}
			awake, activity_status := physics.body_is_active(&c.world, handle);
			if activity_status != .Ok
			{
				return activity_status;
			}
			active[index] = .Present if awake else .Missing;
		}
		// share the root's excess pressure over the actual points of every region
		load_scale: f32 = min(IMPACT_MAXIMUM_DAMAGE, MORTAR_IMPULSE_GAIN*(pressure_total-MORTAR_MINIMUM_IMPULSE))/pressure_total;
		point_index = 0;
		for &data in regions
		{
			for point in data.contacts[:data.contact_count]
			{
				load: f32 = pressure[point_index]*load_scale;
				point_index += 1;
				if load <= 0
				{
					continue;
				}
				offsets: [2]physics.Vector3 = {point.offset_a, math.vector3_subtract(point.offset_a, data.offset_b)};
				for index in 0 ..< int(data.body_count)
				{
					if active[index] == .Missing
					{
						continue;
					}
					count, load_status := case_perched_damage(c, &bodies[index], offsets[index], load);
					if load_status != .Ok
					{
						return load_status;
					}
					positive += count;
					masonry_damage += count;
				}
			}
		}
	}
	if positive > 0
	{
		if masonry_damage > 0
		{
			c.masonry_impact_count += 1;
		}
		if event_kind == .Begin
		{
			c.impact_begin_count += 1;
		}
		else if event_kind == .Persist
		{
			c.impact_persist_count += 1;
		}
	}
	return .Ok;
}

case_commit_impact_damage :: proc(c: ^Case) -> physics.Status
{
	for
	{
		view: destruction.Session_Component_View;
		geometry_status: destruction.Session_Status;
		view, geometry_status = destruction.session_component_view(&c.session, c.root);
		if geometry_status != .Ok
		{
			return .Invalid_Description;
		}
		bonds: []destruction.Bond = view.geometry.asset.bonds;
		first: int = -1;
		for amount, index in c.impact_damage[:len(bonds)]
		{
			if amount > 0
			{
				first = index;
				break;
			}
		}
		if first < 0
		{
			return .Ok;
		}
		first_bond: destruction.Bond = bonds[first];
		token: destruction.Fracture_Token = c.member_tokens[int(first_bond.a)];
		if token != c.member_tokens[int(first_bond.b)]
		{
			c.impact_damage[first] = 0;
			continue;
		}
		commands: []destruction.Session_Damage = c.commands;
		count: int;
		for amount, index in c.impact_damage[:len(bonds)]
		{
			if amount <= 0
			{
				continue;
			}
			bond: destruction.Bond = bonds[index];
			if c.member_tokens[int(bond.a)] == token && c.member_tokens[int(bond.b)] == token
			{
				commands[count] = {bond=destruction.Bond_ID(index), amount=amount};
				count += 1;
			}
		}
		c.operation = "local masonry impact damage";
		status: physics.Status = case_apply_damage(c, token, commands[:count]);
		if status != .Ok
		{
			return status;
		}
		for command in commands[:count]
		{
			c.impact_damage[int(command.bond)] = 0;
		}
		c.impact_count += 1;
	}
}
