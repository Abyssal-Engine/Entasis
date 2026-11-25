package destruction_assets

import "core:slice"
import collections "entasis:collections"
import destruction "entasis:destruction"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"

Bearing_Role :: enum u8
{
	Other, Foot, Pier, Load, Deck,
}

Deck_Load :: struct
{
	mass, released_mass: f64,
	weighted_center: [3]f64,
}

deck_load_add :: proc "contextless" (load: ^Deck_Load, geometry: destruction.Session_Geometry,
	member: destruction.Chunk_ID, state: physics.Body_State)
{
	chunk: destruction.Chunk = geometry.asset.chunks[member];
	local: physics.Vector3 = math.vector3_subtract(chunk.local_pose.position, geometry.local_center);
	center: physics.Vector3 = physics.rigid_pose_transform(local, state.pose);
	mass: f64 = f64(chunk.mass);
	load.mass += mass;
	load.weighted_center += mass*[3]f64{f64(center.x), f64(center.y), f64(center.z)};
	if state.local_inertia.inverse_mass > 0
	{
		load.released_mass += mass;
	}
}

deck_load_drop :: proc "contextless" (initial, current: Deck_Load) -> (f64, physics.Status)
{
	if initial.mass <= 0 || abs(current.mass-initial.mass) > 0.0001*initial.mass
	{
		return 0, .Invalid_Description;
	}
	return initial.weighted_center.y/initial.mass-current.weighted_center.y/current.mass, .Ok;
}

Bearing_Node :: struct
{
	load_group, path: int,
	patch_area: f32,
}

bearing_turn :: proc "contextless" (a, b, c: [2]f64) -> f64
{
	return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0]);
}

bearing_supports_center :: proc (points, hull: [][2]f64, center: [2]f64) -> collections.Presence_Status
{
	if len(points) < 3
	{
		return .Missing;
	}
	slice.sort_by_cmp(points, proc(a, b: [2]f64) -> slice.Ordering
	{
		if a[0] != b[0]
		{
			return .Less if a[0] < b[0] else .Greater;
		}
		if a[1] != b[1]
		{
			return .Less if a[1] < b[1] else .Greater;
		}
		return .Equal;
	});
	count: int;
	for point in points
	{
		for count >= 2 && bearing_turn(hull[count-2], hull[count-1], point) <= 0
		{
			count -= 1;
		}
		hull[count] = point;
		count += 1;
	}
	lower_end: int = count;
	for index: int = len(points)-2; index >= 0; index -= 1
	{
		point: [2]f64 = points[index];
		for count > lower_end && bearing_turn(hull[count-2], hull[count-1], point) <= 0
		{
			count -= 1;
		}
		hull[count] = point;
		count += 1;
	}
	if count < 4
	{
		return .Missing;
	}
	for index in 0 ..< count-1
	{
		if bearing_turn(hull[index], hull[index+1], center) < 0
		{
			return .Missing;
		}
	}
	return .Present;
}

bearing_gather_group :: proc "contextless" (
	view: ^destruction.Session_Component_View, roles: []Bearing_Role,
	nodes: []Bearing_Node, queue: []destruction.Chunk_ID, first: destruction.Chunk_ID, group: int,
) -> ([2]f64, int)
{
	asset: ^destruction.Asset = view.geometry.asset;
	queue[0] = first;
	nodes[int(first)].load_group = group;
	count: int = 1;
	mass: f64;
	weighted: [2]f64;
	for cursor: int = 0; cursor < count; cursor += 1
	{
		member: destruction.Chunk_ID = queue[cursor];
		chunk: destruction.Chunk = asset.chunks[int(member)];
		mass += f64(chunk.mass);
		weighted += f64(chunk.mass) * [2]f64{f64(chunk.local_pose.position.x), f64(chunk.local_pose.position.z)};
		nodes[int(member)].path = group;
		for edge in destruction.asset_neighbors(asset, member)
		{
			neighbor: int = int(edge.neighbor);
			if (roles[neighbor] == .Load || roles[neighbor] == .Deck) && nodes[neighbor].load_group == 0 &&
				view.component_by_chunk[neighbor] == view.component && view.bond_health[int(edge.bond)] > 0
			{
				nodes[neighbor].load_group = group;
				queue[count] = edge.neighbor;
				count += 1;
			}
		}
	}
	return weighted / mass, count;
}

bearing_gather_patches :: proc "contextless" (
	view: ^destruction.Session_Component_View, roles: []Bearing_Role,
	nodes: []Bearing_Node, queue: []destruction.Chunk_ID, count: int, group: int,
	minimum_area: f32, points: [][2]f64,
) -> int
{
	asset: ^destruction.Asset = view.geometry.asset;
	count: int = count;
	for cursor: int = 0; cursor < count; cursor += 1
	{
		for edge in destruction.asset_neighbors(asset, queue[cursor])
		{
			neighbor, bond_id: int = int(edge.neighbor), int(edge.bond);
			if view.component_by_chunk[neighbor] != view.component || view.bond_health[bond_id] <= 0
			{
				continue;
			}
			if roles[neighbor] == .Pier && nodes[neighbor].path != group
			{
				nodes[neighbor].path = group;
				queue[count] = edge.neighbor;
				count += 1;
			}
			bond: destruction.Bond = asset.bonds[bond_id];
			if roles[neighbor] == .Foot && abs(bond.normal.y) >= 0.9
			{
				if nodes[neighbor].path != group
				{
					nodes[neighbor].path, nodes[neighbor].patch_area = group, 0;
				}
				nodes[neighbor].patch_area += bond.area;
			}
		}
	}
	point_count: int;
	for member in queue[:count]
	{
		for edge in destruction.asset_neighbors(asset, member)
		{
			foot, id: int = int(edge.neighbor), int(edge.bond);
			if roles[foot] != .Foot || nodes[foot].path != group || nodes[foot].patch_area < minimum_area ||
				view.bond_health[id] <= 0 || abs(asset.bonds[id].normal.y) < 0.9
			{
				continue;
			}
			for vertex in view.interfaces[id].vertices
			{
				points[point_count] = {f64(vertex.x), f64(vertex.z)};
				point_count += 1;
			}
		}
	}
	return point_count;
}

// evaluate each connected load group against its actual remaining vertical bearing
fracture_bearing_damage :: proc (
	view: ^destruction.Session_Component_View, roles: []Bearing_Role, minimum_area: f32,
	commands: []destruction.Session_Damage, pool: ^memory.Buffer_Pool,
) -> (int, physics.Status)
{
	asset: ^destruction.Asset = view.geometry.asset;
	if len(commands) < len(asset.bonds)
	{
		return 0, .Capacity_Missing;
	}
	nodes_buffer, node_status := memory.buffer_pool_take(pool, Bearing_Node, len(asset.chunks));
	if node_status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(pool, &nodes_buffer);
	queue_buffer, queue_status := memory.buffer_pool_take(pool, destruction.Chunk_ID, len(view.geometry.members));
	if queue_status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(pool, &queue_buffer);
	point_capacity: int;
	for face in view.interfaces
	{
		if len(face.vertices) > max(int)/3 - point_capacity
		{
			return 0, .Capacity_Missing;
		}
		point_capacity += len(face.vertices);
	}
	point_buffer, point_status := memory.buffer_pool_take(pool, [2]f64, max(1, 3*point_capacity));
	if point_status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(pool, &point_buffer);
	nodes: []Bearing_Node = nodes_buffer.memory[:len(asset.chunks)];
	for &node in nodes
	{
		node = {};
	}
	queue: []destruction.Chunk_ID = queue_buffer.memory[:len(view.geometry.members)];
	points: [][2]f64 = point_buffer.memory[:point_capacity];
	hull: [][2]f64 = point_buffer.memory[point_capacity:3*point_capacity];
	for &command in commands[:len(asset.bonds)]
	{
		command = {};
	}
	group: int;
	for first in view.geometry.members
	{
		if (roles[int(first)] != .Load && roles[int(first)] != .Deck) || nodes[int(first)].load_group != 0
		{
			continue;
		}
		group += 1;
		center, load_count := bearing_gather_group(view, roles, nodes, queue, first, group);
		point_count: int = bearing_gather_patches(view, roles, nodes, queue, load_count, group, minimum_area, points);
		if bearing_supports_center(points[:point_count], hull, center) == .Present
		{
			continue;
		}
		for id in 0 ..< len(asset.bonds)
		{
			bond: destruction.Bond = asset.bonds[id];
			if view.bond_health[id] <= 0
			{
				continue;
			}
			foot: int = int(bond.a) if roles[int(bond.a)] == .Foot else int(bond.b);
			support: Bearing_Node = nodes[foot];
			// seated deck stones and their parapets lose their mortar joints with the bearing
			// fragments of a single stone retain their internal cohesion
			deck_joint: collections.Presence_Status = .Present if nodes[bond.a].load_group == group &&
				nodes[bond.b].load_group == group && (roles[bond.a] == .Deck || roles[bond.b] == .Deck) &&
				view.geometry.authored_chunk_ids[bond.a] != view.geometry.authored_chunk_ids[bond.b] else .Missing;
			// the undercut pier must also leave its deficient base. releasing
			// only the load attachments can leave the bay balanced on it
			if (nodes[int(bond.a)].load_group == group) != (nodes[int(bond.b)].load_group == group) ||
				deck_joint == .Present ||
				(roles[foot] == .Foot && support.path == group && support.patch_area < minimum_area &&
				 abs(bond.normal.y) >= 0.9 && view.component_by_chunk[int(bond.a)] == view.component &&
				 view.component_by_chunk[int(bond.b)] == view.component)
			{
				commands[id] = {bond=destruction.Bond_ID(id), amount=view.bond_health[id]};
			}
		}
	}
	damage_count: int;
	for command in commands[:len(asset.bonds)]
	{
		if command.amount > 0
		{
			commands[damage_count] = command;
			damage_count += 1;
		}
	}
	return damage_count, .Ok;
}
