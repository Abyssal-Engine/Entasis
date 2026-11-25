package destruction_connectivity

import collections "entasis:collections"
import destruction "entasis:destruction"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"

case_refresh_members :: proc(c: ^Case) -> physics.Status
{
	c.payload_body_count, c.largest_payload_members, c.supported_payload_members = 0, 0, 0;
	c.arch_body_count, c.largest_arch_members = 0, 0;
	anchored_main_bay: int;
	moving, fixed: [assets.FRACTURE_COLLISION_PARENT_BATCH+1]int;
	for _ in 0 ..< PROJECTILE_COUNT
	{
		assets.fracture_rank_collision_size(moving[:], 1);
	}
	for group in assets.BRIDGE_STATICS
	{
		assets.fracture_rank_collision_size(fixed[:], group.count);
	}
	bearings: [2]destruction.Chunk_ID = assets.BRIDGE_BEARINGS;
	for token, index in c.tokens[:c.token_count]
	{
		geometry: destruction.Session_Geometry;
		session_status: destruction.Session_Status;
		geometry, session_status = destruction.session_geometry(&c.session, token);
		if session_status != .Ok
		{
			return .Invalid_Description;
		}
		c.current_asset = geometry.asset;
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&c.world, c.body_handles[index]);
		if status != .Ok
		{
			return status;
		}
		if body.local_inertia.inverse_mass > 0
		{
			assets.fracture_rank_collision_size(moving[:], len(geometry.members));
		}
		else
		{
			assets.fracture_rank_collision_size(fixed[:], len(geometry.members));
		}
		status = physics.collision_property_set_body(&c.properties, c.body_handles[index],
			{layer=0, mask=physics.LAYER_MASK_ALL, material_id=0});
		if status != .Ok
		{
			return status;
		}
		payload, arch: int;
		user: u64 = 3;
		for chunk in geometry.members
		{
			c.member_tokens[int(chunk)], c.member_bodies[int(chunk)] = token, c.body_handles[index];
			role: assets.Bridge_Role = case_member_role(c, chunk);
			if role == .Fixed
			{
				user = 2;
				if c.member_origins[int(chunk)] == bearings[0]
				{
					c.root = token;
				}
			}
			if case_member_zone(c, chunk) == .Center
			{
				if role == .Deck || role == .Arch || role == .Parapet
				{
					payload += 1;
					if body.local_inertia.inverse_mass == 0 && case_member_in_main_bay(c, chunk) == .Present
					{
						anchored_main_bay += 1;
					}
				}
				if role == .Arch
				{
					arch += 1;
				}
			}
		}
		if .Users in c.contact_owners
		{
			status = physics.contact_user_set_body(&c.users, c.body_handles[index], user);
			if status != .Ok
			{
				return status;
			}
		}
		if payload > 0
		{
			c.payload_body_count += 1;
			c.largest_payload_members = max(c.largest_payload_members, payload);
			if body.local_inertia.inverse_mass == 0
			{
				c.supported_payload_members += payload;
			}
		}
		if arch > 0
		{
			c.arch_body_count += 1;
			c.largest_arch_members = max(c.largest_arch_members, arch);
		}
	}
	if anchored_main_bay == 0 && c.released == .Attached
	{
		c.released, c.release_tick = .Released, c.tick;
	}
	c.collision_children_per_worker = assets.fracture_collision_child_bound(moving, fixed, int(c.description.capacity.pending_pairs_per_worker));
	return .Ok;
}

// the contact stays in the original asset frame throughout the batch. follow the
// actual parent-local splits even if only one of two siblings still covers it
@(private="file")
case_contact_leaf :: proc(revision: ^destruction.Asset_Revision, point: physics.Vector3) -> destruction.Chunk_ID
{
	partition: ^destruction.Asset_Partition_Lineage = &revision.partition;
	if len(partition.geometry.steps) == 0
	{
		return partition.source;
	}
	node: i32;
	for partition.geometry.nodes[node].first_child >= 0
	{
		parent := &partition.geometry.nodes[node];
		first: i32 = parent.first_child;
		plane := partition.geometry.steps[partition.geometry.nodes[first].created_by].plane;
		local: physics.Vector3 = physics.rigid_pose_transform_by_inverse(point, parent.local_pose);
		node = first if assets.fracture_plane_coordinate(plane.normal, local) > plane.offset else first+1;
	}
	for chunk, id in revision.asset.chunks
	{
		if revision.chunk_parents[id] == partition.source
		{
			ordinal: i32 = revision.new_leaf_by_slot[chunk.shape_slot];
			if ordinal >= 0 && partition.leaves[ordinal] == node
			{
				return destruction.Chunk_ID(id);
			}
		}
	}
	return destruction.CHUNK_ID_NONE;
}

@(private="file")
case_publish_revision :: proc(c: ^Case, revision: ^destruction.Asset_Revision)
{
	next: ^Bridge_Material_Rows = &c.next_rows;
	source: destruction.Chunk_ID = revision.partition.source;
	for parent, index in revision.chunk_parents
	{
		next.member_origins[index] = c.member_origins[int(parent)];
		share: Supported_Impact = c.reactions[int(parent)];
		chunk: destruction.Chunk = revision.asset.chunks[index];
		if parent == source && share.present == .Present
		{
			fraction: f32 = chunk.mass/revision.source_asset.chunks[int(parent)].mass;
			share.impulse = math.vector3_scale(share.impulse, fraction);
			share.torque = math.vector3_scale(share.torque, fraction);
		}
		next.reactions[index] = share;
	}
	for parent, index in revision.bond_parents
	{
		next.bond_origins[index], next.impact_damage[index] = destruction.ASSET_BOND_PARENT_NONE, 0;
		if parent != destruction.ASSET_BOND_PARENT_NONE
		{
			next.bond_origins[index] = c.bond_origins[int(parent)];
			old: destruction.Bond = revision.source_asset.bonds[int(parent)];
			next.impact_damage[index] = c.impact_damage[int(parent)] * (revision.asset.bonds[index].area / old.area);
		}
	}
	c.rows, c.next_rows = c.next_rows, c.rows;
	c.member_count, c.bond_count = len(revision.asset.chunks), len(revision.asset.bonds);
	c.cut_member_count = len(revision.partition.leaves);
	if len(revision.partition.geometry.steps) == 0
	{
		c.cut_members[0] = source;
	}
	else
	{
		for chunk, id in revision.asset.chunks
		{
			ordinal: i32 = revision.new_leaf_by_slot[chunk.shape_slot];
			if ordinal >= 0
			{
				c.cut_members[ordinal] = destruction.Chunk_ID(id);
			}
		}
	}
	for &proposal in c.cut_proposals[:c.proposal_count]
	{
		if proposal.kind == .None
		{
			continue;
		}
		if proposal.member == source
		{
			proposal.member = case_contact_leaf(revision, proposal.material_point);
		}
		else
		{
			proposal.member = revision.chunk_successors[int(proposal.member)];
		}
		if proposal.member == destruction.CHUNK_ID_NONE
		{
			proposal.kind = .None;
		}
	}
	if c.last_hit.state == .Supported || c.last_hit.state == .Loose
	{
		if c.last_hit.chunk == source
		{
			c.last_hit.chunk = case_contact_leaf(revision, c.last_hit_material_point);
		}
		else
		{
			c.last_hit.chunk = revision.chunk_successors[int(c.last_hit.chunk)];
		}
	}
}

case_publish :: proc(c: ^Case, predecessor: destruction.Session_Shape_Identity) -> physics.Status
{
	changed: collections.Presence_Status;
	result, consumer: physics.Status;
	for change in destruction.session_changes(&c.session)
	{
		if change.operation == .Member_Fracture || change.operation == .Damage
		{
			result = assets.fracture_publication_status(change);
			if result == .Not_Found
			{
				result = .Ok;
			}
		}
		if len(change.children) == 0
		{
			continue;
		}
		if change.asset_revision != nil
		{
			c.cut_predecessor = predecessor;
			if c.publication_consumer != nil
			{
				consumer = c.publication_consumer(c.publication_context, c, change, predecessor);
			}
			case_publish_revision(c, change.asset_revision);
		}
		for token, index in c.tokens[:c.token_count]
		{
			if token == change.parent
			{
				status: physics.Status = physics.collision_property_remove_body(&c.properties, c.body_handles[index]);
				if status != .Ok
				{
					return status;
				}
				status = physics.contact_user_remove_body(&c.users, c.body_handles[index]);
				if status != .Ok
				{
					return status;
				}
				break;
			}
		}
		status: physics.Status = assets.fracture_apply_change(change, &c.live, 0);
		if status != .Ok
		{
			return status;
		}
		changed = .Present;
		c.topology_revision += 1;
	}
	status: physics.Status = assets.fracture_session_status(destruction.session_acknowledge_changes(&c.session));
	if status != .Ok || changed == .Missing
	{
		return result if status == .Ok else status;
	}
	status = case_refresh_members(c);
	if status != .Ok
	{
		return status;
	}
	for &proposal in c.cut_proposals[:c.proposal_count]
	{
		if proposal.kind != .None
		{
			geometry, route := destruction.session_geometry(&c.session, c.member_tokens[int(proposal.member)]);
			if route != .Ok
			{
				return assets.fracture_session_status(route);
			}
			proposal.identity = geometry.slot_identities[geometry.asset.chunks[int(proposal.member)].shape_slot];
		}
	}
	if (c.last_hit.state == .Supported || c.last_hit.state == .Loose) && c.last_hit.chunk >= 0
	{
		c.last_hit, status = case_chunk_target(c, c.last_hit.chunk, c.last_hit.point, c.last_hit.normal);
		if status != .Ok
		{
			return status;
		}
	}
	return consumer if consumer != .Ok else result;
}

case_commit_request :: proc(c: ^Case) -> physics.Status
{
	status := destruction.session_execute(&c.session, .Mailbox);
	if status != .Ok
	{
		return assets.fracture_session_status(status);
	}
	operation := case_operation_backing(c);
	_, status = destruction.session_commit(&c.session, 1, backing=&operation if c.backing != nil else nil);
	return case_operation_result(c, operation, status);
}

case_apply_damage :: proc(c: ^Case, token: destruction.Fracture_Token, commands: []destruction.Session_Damage) -> physics.Status
{
	geometry, route := destruction.session_geometry(&c.session, token);
	if route != .Ok
	{
		return assets.fracture_session_status(route);
	}
	status: physics.Status = case_reserve_replacement(c, min(len(geometry.members), len(commands)+1), c.member_count, c.bond_count);
	if status != .Ok
	{
		return status;
	}
	allocation: ^memory.Memory_Status = &c.backing.allocation if c.backing != nil else nil;
	_, route = destruction.session_submit_damage(&c.session, token, commands, allocation);
	if route != .Ok
	{
		return assets.fracture_session_status(route);
	}
	status = case_commit_request(c);
	if status != .Ok
	{
		return status;
	}
	return case_publish(c, {});
}
