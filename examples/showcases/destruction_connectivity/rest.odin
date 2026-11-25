// terminal observation of masonry supported by registered terrain or anchors
package destruction_connectivity

import "core:math"
import "core:mem"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"

Bridge_Rest_State :: enum u8
{
	Unsupported,
	Supported,
	Terrain_Penetration,
}

Bridge_Rest_Contact :: enum u8
{
	Supports_Query,
	Supports_Target,
	Deep,
}

Bridge_Rest_Filter :: struct
{
	terrain: []physics.Static_Handle,
	slots: []int,
	query_index: int,
}

Bridge_Rest_Edge :: struct
{
	supported, next: int,
}

bridge_rest_allow :: proc "contextless" (context_value: rawptr, collidable: physics.Collidable_Reference) -> bool
{
	filter: ^Bridge_Rest_Filter = (^Bridge_Rest_Filter)(context_value);
	if physics.collidable_mobility(collidable) == .Static
	{
		static_handle: physics.Static_Handle;
		static_handle, _ = physics.collidable_static_handle(collidable);
		for root in filter.terrain
		{
			if root == static_handle
			{
				return true;
			}
		}
		return false;
	}
	body: physics.Body_Handle;
	body, _ = physics.collidable_body_handle(collidable);
	if int(body.value) >= len(filter.slots)
	{
		return false;
	}
	slot: int = filter.slots[body.value];
	// query each dynamic pair once and include anchored masonry in either order
	return slot != 0 && (slot > filter.query_index + 1 || physics.collidable_mobility(collidable) == .Kinematic);
}

bridge_rest_contact :: proc "contextless" (manifold: ^physics.Manifold_Result) -> bit_set[Bridge_Rest_Contact; u8]
{
	result: bit_set[Bridge_Rest_Contact; u8];
	count: int = int(manifold.convex.count) if manifold.kind == .Convex else int(manifold.nonconvex.count);
	for index in 0 ..< count
	{
		depth, vertical: f32;
		if manifold.kind == .Convex
		{
			depth, vertical = manifold.convex.contacts[index].depth, manifold.convex.normal.y;
		}
		else
		{
			depth, vertical = manifold.nonconvex.contacts[index].depth, manifold.nonconvex.contacts[index].normal.y;
		}
		if depth > CONTACT_PROJECTION_SETTINGS.absolute_tolerance
		{
			return {.Deep};
		}
		if depth < 0
		{
			continue;
		}
		if vertical > 32*math.F32_EPSILON
		{
			result += {.Supports_Query};
		}
		else if vertical < -32*math.F32_EPSILON
		{
			result += {.Supports_Target};
		}
	}
	return result;
}

bridge_rest_add_edge :: proc(c: ^Case, edges: ^[]Bridge_Rest_Edge, edge_count: ^int, heads: []int,
	supporter, supported: int,
) -> physics.Status
{
	status: physics.Status = case_grow_span(c, edges, edge_count^+1);
	if status != .Ok
	{
		return status;
	}
	edges^[edge_count^] = {supported=supported, next=heads[supporter]};
	edge_count^ += 1;
	heads[supporter] = edge_count^;
	return .Ok;
}

// follows upward support edges from the authored terrain and anchored masonry.
// query geometry at the current pose, including sleepers without solver rows
bridge_rest_support :: proc(c: ^Case, bodies: []physics.Body_Handle, support: []Bridge_Rest_State) -> physics.Status
{
	allocator: mem.Allocator = c.contact_allocator;
	slot_count: int;
	for body in bodies
	{
		slot_count = max(slot_count, int(body.value)+1);
	}
	slots, slot_status := make([]int, slot_count, allocator);
	if slot_status != nil
	{
		return .Capacity_Missing;
	}
	defer delete(slots, allocator);
	storage, storage_status := make([]int, 2*len(bodies), allocator);
	if storage_status != nil
	{
		return .Capacity_Missing;
	}
	defer delete(storage, allocator);
	heads: []int = storage[:len(bodies)];
	queue: []int = storage[len(bodies):];
	hits, hit_status := make([]physics.Overlap_Hit, len(bodies)+len(c.static_handles), allocator);
	if hit_status != nil
	{
		return .Capacity_Missing;
	}
	defer delete(hits, allocator);
	edges: []Bridge_Rest_Edge;
	defer delete(edges, allocator);
	edge_count, queued: int;
	for body, index in bodies
	{
		slots[body.value] = index+1;
	}
	filter: Bridge_Rest_Filter = {terrain=c.static_handles[:], slots=slots};
	for body, index in bodies
	{
		state: physics.Body_State;
		status: physics.Status;
		state, status = physics.body_get(&c.world, body);
		if status != .Ok
		{
			return status;
		}
		support[index] = .Unsupported;
		if state.local_inertia.inverse_mass == 0
		{
			support[index] = .Supported;
		}
		else
		{
			filter.query_index = index;
			count: int;
			count, status = physics.overlap_all(&c.world, state.collidable.shape, state.pose, hits,
				{allow=bridge_rest_allow, user_context=&filter});
			if status != .Ok
			{
				return status;
			}
			for &hit in hits[:count]
			{
				contact: bit_set[Bridge_Rest_Contact; u8] = bridge_rest_contact(&hit.manifold);
				if physics.collidable_mobility(hit.collidable) == .Static
				{
					if .Deep in contact
					{
						support[index] = .Terrain_Penetration;
					}
					else if .Supports_Query in contact && support[index] == .Unsupported
					{
						support[index] = .Supported;
					}
					continue;
				}
				target: physics.Body_Handle;
				target, _ = physics.collidable_body_handle(hit.collidable);
				other: int = slots[target.value]-1;
				if .Supports_Query in contact
				{
					status = bridge_rest_add_edge(c, &edges, &edge_count, heads, other, index);
					if status != .Ok
					{
						return status;
					}
				}
				if .Supports_Target in contact
				{
					status = bridge_rest_add_edge(c, &edges, &edge_count, heads, index, other);
					if status != .Ok
					{
						return status;
					}
				}
			}
		}
		if support[index] == .Supported
		{
			queue[queued] = index;
			queued += 1;
		}
	}
	for head: int = 0; head < queued; head += 1
	{
		for index: int = heads[queue[head]]; index != 0; index = edges[index-1].next
		{
			other: int = edges[index-1].supported;
			if support[other] == .Unsupported
			{
				support[other] = .Supported;
				queue[queued] = other;
				queued += 1;
			}
		}
	}
	return .Ok;
}

case_settled_payload :: proc(c: ^Case) -> (int, f32, f32, physics.Status)
{
	support, allocation := make([]Bridge_Rest_State, c.token_count, c.contact_allocator);
	if allocation != nil
	{
		return 0, 0, 0, .Capacity_Missing;
	}
	defer delete(support, c.contact_allocator);
	status: physics.Status = bridge_rest_support(c, c.body_handles[:c.token_count], support);
	if status != .Ok
	{
		return 0, 0, 0, status;
	}
	count: int;
	settled_mass, total_mass: f32;
	for token, index in c.tokens[:c.token_count]
	{
		geometry, geometry_status := destruction.session_geometry(&c.session, token);
		if geometry_status != .Ok
		{
			return 0, 0, 0, .Invalid_Description;
		}
		body_mass: f32;
		for member in geometry.members
		{
			if case_member_center_payload(c, member) == .Present
			{
				body_mass += geometry.asset.chunks[int(member)].mass;
			}
		}
		total_mass += body_mass;
		if body_mass <= 0 || support[index] != .Supported
		{
			continue;
		}
		body: physics.Body_State;
		body, status = physics.body_get(&c.world, c.body_handles[index]);
		if status != .Ok
		{
			return 0, 0, 0, status;
		}
		if body.local_inertia.inverse_mass > 0 && body.pose.position.y < assets.BRIDGE_DECK_PROBE.y/2 &&
			vectors.vector3_length(body.velocity.linear) < 0.35 && vectors.vector3_length(body.velocity.angular) < 0.5
		{
			count += 1;
			settled_mass += body_mass;
		}
	}
	return count, settled_mass, total_mass, .Ok;
}
