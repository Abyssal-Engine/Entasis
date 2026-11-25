package destruction_connectivity

import "core:math"
import collections "entasis:collections"
import destruction "entasis:destruction"
import rigid "entasis:math"
import physics "entasis:physics"
import memory "entasis:memory"
import "base:intrinsics"
import assets "entasis_examples:showcases/destruction_assets"

@(private="file")
Support_Kind :: enum u8
{
	Other, Payload, Left_Pier, Right_Pier, Left_Plinth, Right_Plinth,
}

@(private="file")
Support_Part :: enum u8
{
	Retained, Overhang, Springing,
}

@(private="file")
Support_Footprint :: struct
{
	using footing: Bearing_Footing,
	springing: f32,
	weakest_fraction: f64,
	weakest: destruction.Bond_ID,
	points: int,
}

case_member_center_payload :: proc(c: ^Case, member: destruction.Chunk_ID) -> collections.Presence_Status
{
	role: assets.Bridge_Role = case_member_role(c, member);
	return .Present if case_member_zone(c, member) == .Center && (role == .Arch || role == .Deck || role == .Parapet) else .Missing;
}

case_member_origin_x :: proc(c: ^Case, member: destruction.Chunk_ID) -> f32
{
	return c.current_asset.chunks[int(member)].local_pose.position.x;
}

case_member_in_main_bay :: proc(c: ^Case, member: destruction.Chunk_ID) -> collections.Presence_Status
{
	x: f32 = case_member_origin_x(c, member);
	return .Present if case_member_center_payload(c, member) == .Present && x > c.support_faces[0] && x < c.support_faces[1] else .Missing;
}

Bearing_Footing :: struct
{
	area: f64,
	weighted, lower, upper: [2]f64,
}

case_bearing_patch :: proc(foot: ^Bearing_Footing, joint: destruction.Bond, fraction: f64, points: []physics.Vector3)
{
	for point, index in points
	{
		xz: [2]f64 = {f64(point.x), f64(point.z)};
		for value, axis in xz
		{
			if foot.area == 0 && index == 0
			{
				foot.lower[axis], foot.upper[axis] = value, value;
			}
			else
			{
				foot.lower[axis], foot.upper[axis] = min(foot.lower[axis], value), max(foot.upper[axis], value);
			}
		}
	}
	area: f64 = fraction*f64(joint.area);
	foot.area += area;
	foot.weighted += area*[2]f64{f64(joint.centroid.x), f64(joint.centroid.z)};
}

// longitudinal moments give the vertical reactions. the live XZ polygon
// separately checks whether the patches can support the transverse load
case_bearing_reactions :: proc(left, right: Bearing_Footing, mass, center_x: f64) -> [2]f64
{
	if left.area == 0
	{
		return {0, mass if right.area > 0 else 0};
	}
	if right.area == 0
	{
		return {mass, 0};
	}
	left_x, right_x := left.weighted[0]/left.area, right.weighted[0]/right.area;
	right_load: f64 = mass*clamp((center_x-left_x)/(right_x-left_x), 0, 1);
	return {mass-right_load, right_load};
}

// estimate peak vertical pressure on this single footing. the projected
// rectangular section includes the bending moment of the eccentric load
@(private="file")
case_approach_pressure :: proc(foot: Bearing_Footing, mass: f64, center: [2]f64) -> f64
{
	span: [2]f64 = foot.upper-foot.lower;
	if foot.area <= 0 || span[0] <= 0 || span[1] <= 0
	{
		return math.F64_MAX;
	}
	arm: [2]f64 = (center-foot.weighted/foot.area)/span;
	return (mass/foot.area)*(1 + 6*abs(arm[0]) + 6*abs(arm[1]));
}

case_support_setup :: proc(c: ^Case, interfaces: []destruction.Bond_Interface)
{
	c.support_faces = {-math.F32_MAX, math.F32_MAX};
	for chunk, index in c.asset.chunks
	{
		role: assets.Bridge_Role = case_member_role(c, destruction.Chunk_ID(index));
		if role != .Left_Pier && role != .Right_Pier
		{
			continue;
		}
		hull: ^physics.Convex_Hull = &c.asset.shape_slots[chunk.shape_slot].hull;
		for vertex in 0 ..< int(hull.point_count)
		{
			point: physics.Vector3 = rigid.quaternion_transform(physics.convex_hull_get_point(hull, vertex), chunk.local_pose.orientation);
			x: f32 = chunk.local_pose.position.x+point.x;
			if role == .Left_Pier
			{
				c.support_faces[0] = max(c.support_faces[0], x);
			}
			else
			{
				c.support_faces[1] = min(c.support_faces[1], x);
			}
		}
	}
	// calibrate each fictional pier's load capacity from the intact carried group and base
	mass, weighted: f64;
	approach_mass: [2]f64;
	approach_weighted: [2][2]f64;
	base, approach_feet: [2]Bearing_Footing;
	for chunk, id in c.asset.chunks
	{
		zone: assets.Bridge_Zone = case_member_zone(c, destruction.Chunk_ID(id));
		if chunk.anchor == .Free && (zone == .Left_Approach || zone == .Right_Approach)
		{
			side: int = 0 if zone == .Left_Approach else 1;
			approach_mass[side] += f64(chunk.mass);
			approach_weighted[side] += f64(chunk.mass)*[2]f64{f64(chunk.local_pose.position.x), f64(chunk.local_pose.position.z)};
		}
		if case_member_center_payload(c, destruction.Chunk_ID(id)) == .Present
		{
			mass += f64(chunk.mass);
			weighted += f64(chunk.mass)*f64(chunk.local_pose.position.x);
		}
	}
	for bond, index in c.asset.bonds
	{
		zone: assets.Bridge_Zone = case_member_zone(c, bond.a);
		if (zone == .Left_Approach || zone == .Right_Approach) && zone == case_member_zone(c, bond.b) &&
			c.asset.chunks[int(bond.a)].anchor != c.asset.chunks[int(bond.b)].anchor && abs(bond.normal.y) > 0.99
		{
			case_bearing_patch(&approach_feet[0 if zone == .Left_Approach else 1], bond, 1, interfaces[index].vertices);
		}
		a, b := case_support_kind(c, bond.a), case_support_kind(c, bond.b);
		for side in 0 ..< 2
		{
			pier: Support_Kind = .Left_Pier if side == 0 else .Right_Pier;
			foot: Support_Kind = .Left_Plinth if side == 0 else .Right_Plinth;
			if ((a == pier && b == foot) || (a == foot && b == pier)) && abs(bond.normal.y) > 0.99
			{
				case_bearing_patch(&base[side], bond, 1, interfaces[index].vertices);
			}
		}
	}
	reactions: [2]f64 = case_bearing_reactions(base[0], base[1], mass, weighted/mass);
	for side in 0 ..< 2
	{
		c.bearing_load_per_area[side] = 1.5 * reactions[side] / base[side].area;
		c.approach_load_per_area[side] = 1.25 * case_approach_pressure(approach_feet[side], approach_mass[side], approach_weighted[side]/approach_mass[side]);
	}
}

@(private="file")
case_support_kind :: proc(c: ^Case, member: destruction.Chunk_ID) -> Support_Kind
{
	if case_member_center_payload(c, member) == .Present
	{
		return .Payload;
	}
	if case_member_zone(c, member) != .Center
	{
		return .Other;
	}
	switch case_member_role(c, member)
	{
	case .Left_Pier:
		return .Left_Pier;
	case .Right_Pier:
		return .Right_Pier;
	case .Plinth:
		return .Left_Plinth if case_member_origin_x(c, member) < 0 else .Right_Plinth;
	case .Fixed, .Deck, .Arch, .Parapet, .Outer_Pier, .Tower_Shaft, .Tower_Battlement:
		return .Other;
	}
	return .Other;
}

@(private="file")
Support_Node :: struct
{
	kind: Support_Kind,
	rooted, grouped: collections.Presence_Status,
	path: int,
	part: Support_Part,
}

@(private="file")
case_rooted_plinths :: proc(c: ^Case, view: ^destruction.Session_Component_View, nodes: []Support_Node, queue: []destruction.Chunk_ID)
{
	bearings: [2]destruction.Chunk_ID = assets.BRIDGE_BEARINGS;
	for member in view.geometry.members
	{
		origin: destruction.Chunk_ID = c.member_origins[int(member)];
		if origin != bearings[0] && origin != bearings[1]
		{
			continue;
		}
		kind: Support_Kind = .Left_Plinth if origin == bearings[0] else .Right_Plinth;
		queue[0] = member;
		count: int = 1;
		for cursor: int = 0; cursor < count; cursor += 1
		{
			for edge in destruction.asset_neighbors(view.geometry.asset, queue[cursor])
			{
				n := &nodes[int(edge.neighbor)];
				if n.kind == kind && n.rooted == .Missing && view.bond_health[int(edge.bond)] > 0
				{
					n.rooted = .Present;
					queue[count] = edge.neighbor;
					count += 1;
				}
			}
		}
	}
}

@(private="file")
case_support_footprint :: proc(view: ^destruction.Session_Component_View, group: []destruction.Chunk_ID,
	nodes: []Support_Node, side, path: int, queue: []destruction.Chunk_ID, points: [][2]f64) -> Support_Footprint
{
	pier: Support_Kind = .Left_Pier if side == 0 else .Right_Pier;
	for member, index in group
	{
		queue[index] = member;
	}
	count: int = len(group);
	direction: f32 = -1 if side == 0 else 1;
	footprint: Support_Footprint = {springing=math.F32_MAX, weakest=-1};
	for cursor: int = 0; cursor < count; cursor += 1
	{
		member: destruction.Chunk_ID = queue[cursor];
		for edge in destruction.asset_neighbors(view.geometry.asset, member)
		{
			id, bond_id: int = int(edge.neighbor), int(edge.bond);
			if view.bond_health[bond_id] <= 0 || view.component_by_chunk[id] != view.component
			{
				continue;
			}
			if nodes[id].kind == pier && nodes[id].path != path
			{
				nodes[id].path = path;
				queue[count] = edge.neighbor;
				count += 1;
			}
			if nodes[int(member)].kind == .Payload && nodes[id].kind == pier
			{
				for point in view.interfaces[bond_id].vertices
				{
					footprint.springing = min(footprint.springing, direction*point.x);
				}
			}
			if nodes[int(member)].kind == pier && nodes[id].rooted == .Present && abs(view.geometry.asset.bonds[bond_id].normal.y) > 0.99
			{
				joint: destruction.Bond = view.geometry.asset.bonds[bond_id];
				fraction: f64 = f64(view.bond_health[bond_id])/f64(joint.strength);
				case_bearing_patch(&footprint.footing, joint, fraction, view.interfaces[bond_id].vertices);
				if footprint.weakest < 0 || fraction < footprint.weakest_fraction
				{
					footprint.weakest, footprint.weakest_fraction = edge.bond, fraction;
				}
				for point in view.interfaces[bond_id].vertices
				{
					points[footprint.points] = {f64(point.x), f64(point.z)};
					footprint.points += 1;
				}
			}
		}
	}
	return footprint;
}

@(private="file")
case_support_partition :: proc(c: ^Case, view: ^destruction.Session_Component_View, group: []destruction.Chunk_ID,
	nodes: []Support_Node, center: [2]f64, footprints: [2]Support_Footprint, side: int, commands: []destruction.Session_Damage) -> int
{
	minimum, maximum: f32 = math.F32_MAX, -math.F32_MAX;
	for member in group
	{
		x: f32 = case_member_origin_x(c, member);
		minimum, maximum = min(minimum, x), max(maximum, x);
	}
	direction: f32 = -1 if side == 0 else 1;
	footprint: Support_Footprint = footprints[side];
	edge: f32 = -f32(footprint.upper[0]) if side == 0 else f32(footprint.lower[0]);
	springing: f32 = footprint.springing;
	limit: f32 = math.F32_MAX;
	springing_edge: f32 = -footprints[1-side].springing;
	if footprint.points > 0 && f64(direction)*center[0] < f64(edge)
	{
		inboard: f32 = -maximum if side == 0 else minimum;
		outboard: f32 = -minimum if side == 0 else maximum;
		midspan: f32 = (springing+springing_edge)*.5;
		if springing_edge > -math.F32_MAX && inboard < midspan && outboard > midspan
		{
			limit = midspan;
		}
		else if inboard < springing
		{
			limit = springing;
		}
	}
	for member in group
	{
		projected: f32 = direction*case_member_origin_x(c, member);
		if projected < limit
		{
			nodes[int(member)].part = .Springing if footprint.points > 0 && projected <= springing_edge else .Overhang;
		}
	}
	count: int;
	for bond, id in view.geometry.asset.bonds
	{
		a, b: int = int(bond.a), int(bond.b);
		if view.bond_health[id] > 0 && nodes[a].part != nodes[b].part &&
			view.component_by_chunk[a] == view.component && view.component_by_chunk[b] == view.component
		{
			commands[count] = {bond=destruction.Bond_ID(id), amount=view.bond_health[id]};
			count += 1;
		}
	}
	for member in group
	{
		nodes[int(member)].part = .Retained;
	}
	return count;
}

// each approach stands on its own footing. trace its live material from
// the free side so a detached tower or a neighboring span adds no support
@(private="file")
case_approach_bearing_damage :: proc(c: ^Case, view: ^destruction.Session_Component_View, nodes: []Support_Node,
	group: []destruction.Chunk_ID, points, hull: [][2]f64, commands: []destruction.Session_Damage) -> int
{
	asset: ^destruction.Asset = view.geometry.asset;
	for start in view.geometry.members
	{
		zone: assets.Bridge_Zone = case_member_zone(c, start);
		if (zone != .Left_Approach && zone != .Right_Approach) || nodes[int(start)].grouped == .Present ||
			asset.chunks[int(start)].anchor != .Free
		{
			continue;
		}
		group[0], nodes[int(start)].grouped = start, .Present;
		total: int = 1;
		mass: f64;
		foot: Bearing_Footing;
		weighted: [2]f64;
		point_count, damage_count: int;
		for cursor: int = 0; cursor < total; cursor += 1
		{
			member: destruction.Chunk_ID = group[cursor];
			chunk: destruction.Chunk = asset.chunks[int(member)];
			mass += f64(chunk.mass);
			weighted += f64(chunk.mass)*[2]f64{f64(chunk.local_pose.position.x), f64(chunk.local_pose.position.z)};
			for edge in destruction.asset_neighbors(asset, member)
			{
				id, bond_id: int = int(edge.neighbor), int(edge.bond);
				if view.bond_health[bond_id] <= 0 || case_member_zone(c, edge.neighbor) != zone
				{
					continue;
				}
				if asset.chunks[id].anchor == .Free
				{
					if nodes[id].grouped == .Missing
					{
						group[total], nodes[id].grouped = edge.neighbor, .Present;
						total += 1;
					}
					continue;
				}
				joint: destruction.Bond = asset.bonds[bond_id];
				if abs(joint.normal.y) > 0.99
				{
					case_bearing_patch(&foot, joint, f64(view.bond_health[bond_id])/f64(joint.strength), view.interfaces[bond_id].vertices);
					for vertex in view.interfaces[bond_id].vertices
					{
						points[point_count] = {f64(vertex.x), f64(vertex.z)};
						point_count += 1;
					}
				}
				commands[damage_count] = {bond=edge.bond, amount=view.bond_health[bond_id]};
				damage_count += 1;
			}
		}
		side: int = 0 if zone == .Left_Approach else 1;
		if damage_count > 0 && (case_approach_pressure(foot, mass, weighted/mass) > c.approach_load_per_area[side] ||
			assets.bearing_supports_center(points[:point_count], hull, weighted/mass) == .Missing)
		{
			// the failed footing can no longer counter the moment from the
			// two overhangs. separate their actual springing interfaces at
			// the remaining footing width. the pier's horizontal mortar beds
			// lose compression and its separate courses can tip on contact
			center: [2]f64 = weighted/mass;
			pivot: [2]f64 = foot.weighted/foot.area if foot.area > 0 else center;
			axis: [2]f64 = center-pivot;
			for member in group[:total]
			{
				x: f64 = f64(asset.chunks[int(member)].local_pose.position.x);
				nodes[int(member)].part = .Overhang if x < foot.lower[0] else .Springing if x > foot.upper[0] else .Retained;
			}
			for member in group[:total]
			{
				for edge in destruction.asset_neighbors(asset, member)
				{
					id, bond_id: int = int(edge.neighbor), int(edge.bond);
					if edge.neighbor <= member || asset.chunks[id].anchor != .Free || view.bond_health[bond_id] <= 0 ||
						case_member_zone(c, edge.neighbor) != zone
					{
						continue;
					}
					role_a, role_b := case_member_role(c, member), case_member_role(c, edge.neighbor);
					opened_bed: collections.Presence_Status;
					if role_a == .Outer_Pier && role_b == .Outer_Pier && c.bond_origins[bond_id] != destruction.ASSET_BOND_PARENT_NONE &&
						abs(asset.bonds[bond_id].normal.y) > 0.99
					{
						opened_bed = .Present;
					}
					if role_a == .Outer_Pier && role_b == .Outer_Pier && c.bond_origins[bond_id] != destruction.ASSET_BOND_PARENT_NONE
					{
						a, b := asset.chunks[int(member)].local_pose.position, asset.chunks[id].local_pose.position;
						da := [2]f64{f64(a.x), f64(a.z)}-pivot;
						db := [2]f64{f64(b.x), f64(b.z)}-pivot;
						if (da[0]*axis[0]+da[1]*axis[1])*(db[0]*axis[0]+db[1]*axis[1]) < 0
						{
							opened_bed = .Present;
						}
					}
					if opened_bed == .Present || nodes[int(member)].part != nodes[id].part || (role_a == .Outer_Pier) != (role_b == .Outer_Pier)
					{
						commands[damage_count] = {bond=edge.bond, amount=view.bond_health[bond_id]};
						damage_count += 1;
					}
				}
			}
			return damage_count;
		}
	}
	return 0;
}

@(private="file")
case_support_damage :: proc(c: ^Case, token: destruction.Fracture_Token,
	commands: []destruction.Session_Damage) -> (int, physics.Status)
{
	view, status := destruction.session_component_view(&c.session, token);
	if status != .Ok
	{
		return 0, assets.fracture_session_status(status);
	}
	count: int = len(view.geometry.members);
	node_buffer, node_status := memory.buffer_pool_take(&c.world_pool, Support_Node, len(view.geometry.asset.chunks));
	if node_status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(&c.world_pool, &node_buffer);
	nodes: []Support_Node = node_buffer.memory[:len(view.geometry.asset.chunks)];
	intrinsics.mem_zero(raw_data(nodes), len(nodes)*size_of(Support_Node));
	queue_buffer, queue_status := memory.buffer_pool_take(&c.world_pool, destruction.Chunk_ID, 2*count);
	if queue_status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(&c.world_pool, &queue_buffer);
	group, queue := queue_buffer.memory[:count], queue_buffer.memory[count:2*count];
	capacity: int;
	for patch in view.interfaces
	{
		if len(patch.vertices) > max(int)/3-capacity
		{
			return 0, .Capacity_Missing;
		}
		capacity += len(patch.vertices);
	}
	points_buffer, point_status := memory.buffer_pool_take(&c.world_pool, [2]f64, max(1, 3*capacity));
	if point_status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(&c.world_pool, &points_buffer);
	points, hull := points_buffer.memory[:capacity], points_buffer.memory[capacity:3*capacity];
	for member in view.geometry.members
	{
		nodes[int(member)].kind = case_support_kind(c, member);
	}
	approach_count: int = case_approach_bearing_damage(c, &view, nodes, group, points, hull, commands);
	if approach_count > 0
	{
		return approach_count, .Ok;
	}
	case_rooted_plinths(c, &view, nodes, queue);
	path: int;
	for start in view.geometry.members
	{
		if nodes[int(start)].kind != .Payload || nodes[int(start)].grouped == .Present
		{
			continue;
		}
		group[0], nodes[int(start)].grouped = start, .Present;
		total: int = 1;
		mass: f64;
		center: [2]f64;
		for cursor: int = 0; cursor < total; cursor += 1
		{
			chunk: destruction.Chunk = view.geometry.asset.chunks[int(group[cursor])];
			mass += f64(chunk.mass);
			center += f64(chunk.mass)*[2]f64{f64(chunk.local_pose.position.x), f64(chunk.local_pose.position.z)};
			for edge in destruction.asset_neighbors(view.geometry.asset, group[cursor])
			{
				n := &nodes[int(edge.neighbor)];
				if n.kind == .Payload && n.grouped == .Missing && view.bond_health[int(edge.bond)] > 0
				{
					group[total], n.grouped = edge.neighbor, .Present;
					total += 1;
				}
			}
		}
		center /= mass;
		path += 2;
		footprints: [2]Support_Footprint;
		footprints[0] = case_support_footprint(&view, group[:total], nodes, 0, path, queue, points);
		footprints[1] = case_support_footprint(&view, group[:total], nodes, 1, path+1, queue, points[footprints[0].points:]);
		demand: [2]f64 = case_bearing_reactions(footprints[0].footing, footprints[1].footing, mass, center[0]);
		total_points: int = footprints[0].points+footprints[1].points;
		if assets.bearing_supports_center(points[:total_points], hull, center) == .Missing
		{
			// shed the overhang before testing the load carried by what remains
			side: int = 0 if footprints[0].area >= footprints[1].area else 1;
			damage: int = case_support_partition(c, &view, group[:total], nodes, center, footprints, side, commands);
			if damage > 0
			{
				return damage, .Ok;
			}
		}
		for footprint, side in footprints
		{
			if footprint.weakest >= 0 && c.bearing_load_per_area[side]*footprint.area < demand[side]
			{
				// the overloaded footing yields at a surviving base joint.
				// recompute the current carried group before breaking another
				commands[0] = {bond=footprint.weakest, amount=view.bond_health[int(footprint.weakest)]};
				return 1, .Ok;
			}
		}
	}
	return 0, .Ok;
}

case_support_step :: proc(c: ^Case) -> physics.Status
{
	if c.support_sequence == c.session.sequence
	{
		return .Ok;
	}
	for
	{
		removed: int;
		for token, index in c.tokens[:c.token_count]
		{
			body, status := physics.body_get(&c.world, c.body_handles[index]);
			if status != .Ok
			{
				return status;
			}
			if body.local_inertia.inverse_mass > 0
			{
				continue;
			}
			removed, status = case_support_damage(c, token, c.commands);
			if status != .Ok
			{
				return status;
			}
			if removed > 0
			{
				c.operation = "publish unsupported masonry";
				status = case_apply_damage(c, token, c.commands[:removed]);
				if status != .Ok
				{
					return status;
				}
				break;
			}
		}
		if removed == 0
		{
			c.support_sequence = c.session.sequence;
			return .Ok;
		}
	}
}
