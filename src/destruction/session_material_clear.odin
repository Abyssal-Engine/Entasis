// an idle clear stages compact metadata before removing the selected bodies
package destruction

import "base:intrinsics"
import collections "entasis:collections"
import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"

Session_Material_Clear_State :: enum u8
{
	Idle,
	Prepared,
	Unregister,
}

Session_Material_Clear :: struct
{
	successor: memory.Buffer(Session_Cluster),
	revision: Asset_Revision,
	links: memory.Buffer(i32),
	slot_successors: []i32,
}

session_rubble_eligible :: proc "contextless" (
	session: ^Session, token: Fracture_Token,
) -> (collections.Presence_Status, Session_Status)
{
	object, status := session_resolve(session, token);
	if status != .Ok
	{
		return .Missing, status;
	}
	if object.state != .Live || session.queued != 0 || session.change_count != 0 || session.clear_state != .Idle
	{
		return .Missing, .Busy;
	}
	if object.cluster == nil || object.ownership == .Borrowed
	{
		return .Missing, .Ok;
	}
	if object.cluster.phase != .Idle
	{
		return .Missing, .Busy;
	}
	world := session.description.world;
	activation, world_status := physics.body_activation_state(world, object.body);
	if world_status != .Ok
	{
		return .Missing, .Invalid_World;
	}
	if activation != .Sleeping
	{
		return .Missing, .Ok;
	}
	state, state_status := physics.body_get(world, object.body);
	if state_status != .Ok
	{
		return .Missing, .Invalid_World;
	}
	if state.local_inertia.inverse_mass <= 0
	{
		return .Missing, .Ok;
	}
	view := session_cluster_geometry(object);
	for member in view.members
	{
		if view.asset.chunks[int(member)].anchor != .Free
		{
			return .Missing, .Ok;
		}
	}
	count, constraint_status := commit_parent_constraint_count(world, object.body, .External);
	if constraint_status != .Ok
	{
		return .Missing, .Invalid_World;
	}
	return .Present if count == 0 else .Missing, .Ok;
}

@(private)
session_clear_release_stage :: proc (session: ^Session, source: ^Session_Cluster) -> Session_Status
{
	if source.clear.memory == nil
	{
		return .Ok;
	}
	stage: ^Session_Material_Clear = source.clear.memory;
	if session_cluster_release(session, &stage.successor) != .Ok ||
		(stage.revision.asset.state == .Ready && asset_destroy(&stage.revision.asset) != .Ok) ||
		(stage.links.memory != nil && memory.buffer_pool_return(&session.pool, &stage.links) != .Ok) ||
		memory.buffer_pool_return(&session.pool, &source.clear) != .Ok
	{
		return .Cleanup_Blocked;
	}
	return .Ok;
}

@(private)
session_discard_material_clear :: proc (session: ^Session) -> Session_Status
{
	for cluster: ^Session_Cluster = session.material_clusters.memory; cluster != nil; cluster = cluster.next_material.memory
	{
		if session_clear_release_stage(session, cluster) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	session.clear_state, session.unregister_slot = .Idle, 0;
	return .Ok;
}

@(private)
session_clear_stage_links :: proc (
	session: ^Session, source: ^Session_Cluster, budget: Session_Pool_Budget, allocation: ^memory.Memory_Status,
) -> Session_Status
{
	if source.clear.memory != nil
	{
		return .Ok;
	}
	status: memory.Memory_Status;
	source.clear, status = session_pool_take(session, Session_Material_Clear, 1, budget);
	if status != .Ok
	{
		memory.record_allocator_refusal(status, allocation);
		return .Capacity_Missing;
	}
	stage: ^Session_Material_Clear = source.clear.memory;
	stage^ = {};
	instance: ^Instance = &source.instances[0];
	asset := instance.asset;
	components, chunks, slots, bonds := int(instance.component_count), len(asset.chunks), len(asset.shape_slots), len(asset.bonds);
	count: int = 2 * (components + chunks + slots) + bonds;
	stage.links, status = session_pool_take(session, i32, count, budget);
	if status != .Ok
	{
		memory.record_allocator_refusal(status, allocation);
		return .Capacity_Missing;
	}
	data := stage.links.memory;
	stage.revision.component_successors = ([^]Component_ID)(data)[:components];
	stage.revision.component_parents = ([^]Component_ID)(&data[components])[:components];
	data = &data[2 * components];
	stage.revision.chunk_successors = ([^]Chunk_ID)(data)[:chunks];
	stage.revision.chunk_parents = ([^]Chunk_ID)(&data[chunks])[:chunks];
	data = &data[2 * chunks];
	stage.slot_successors = data[:slots];
	stage.revision.shape_slot_parents = ([^]i32)(&data[slots])[:slots];
	stage.revision.bond_parents = ([^]Bond_ID)(uintptr(data) + uintptr(2 * slots * size_of(i32)))[:bonds];
	stage.revision.source_asset = asset;
	stage.revision.inherited_shape_slots = slots;
	stage.revision.partition.source = CHUNK_ID_NONE;
	for &successor, component in stage.revision.component_successors
	{
		successor = COMPONENT_ID_NONE if source.mapping.entries[component].body == physics.body_handle_invalid() else Component_ID(0);
	}
	return .Ok;
}

// temporary construction spans share the session pool with the two live graphs
@(private)
session_clear_take :: proc (
	session: ^Session, buffer: ^memory.Buffer($T), count: int, budget: Session_Pool_Budget, allocation: ^memory.Memory_Status,
) -> Session_Status
{
	if count == 0
	{
		return .Ok;
	}
	status: memory.Memory_Status;
	buffer^, status = session_pool_take(session, T, count, budget);
	memory.record_allocator_refusal(status, allocation);
	return .Ok if status == .Ok else .Capacity_Missing;
}

@(private)
session_clear_build :: proc (
	session: ^Session, source: ^Session_Cluster, budget: Session_Pool_Budget, allocation: ^memory.Memory_Status,
) -> Session_Status
{
	stage: ^Session_Material_Clear = source.clear.memory;
	revision: ^Asset_Revision = &stage.revision;
	old: ^Asset = revision.source_asset;
	components, chunk_count, slot_count, bond_count: int;
	for &successor, index in revision.component_successors
	{
		if successor != COMPONENT_ID_NONE
		{
			successor = Component_ID(components);
			revision.component_parents[components] = Component_ID(index);
			components += 1;
		}
	}
	revision.component_parents = revision.component_parents[:components];
	if components == 0
	{
		return .Ok;
	}
	for &slot in stage.slot_successors
	{
		slot = -1;
	}
	for chunk, i in old.chunks
	{
		component := source.instances[0].component_by_chunk[i];
		if component == COMPONENT_ID_NONE || revision.component_successors[int(component)] == COMPONENT_ID_NONE
		{
			revision.chunk_successors[i] = CHUNK_ID_NONE;
			continue;
		}
		revision.chunk_successors[i] = Chunk_ID(chunk_count);
		revision.chunk_parents[chunk_count] = Chunk_ID(i);
		stage.slot_successors[int(chunk.shape_slot)] = 0;
		chunk_count += 1;
	}
	revision.chunk_parents = revision.chunk_parents[:chunk_count];
	for &successor, index in stage.slot_successors
	{
		if successor >= 0
		{
			successor = i32(slot_count);
			revision.shape_slot_parents[slot_count] = i32(index);
			slot_count += 1;
		}
	}
	revision.shape_slot_parents = revision.shape_slot_parents[:slot_count];
	for bond, index in old.bonds
	{
		if revision.chunk_successors[int(bond.a)] != CHUNK_ID_NONE && revision.chunk_successors[int(bond.b)] != CHUNK_ID_NONE
		{
			revision.bond_parents[bond_count] = Bond_ID(index);
			bond_count += 1;
		}
	}
	revision.bond_parents = revision.bond_parents[:bond_count];
	chunks: memory.Buffer(Chunk);
	bonds: memory.Buffer(Bond);
	hulls: memory.Buffer(^cooking.Cooked_Hull);
	interfaces: memory.Buffer(Bond_Interface);
	defer
	{
		if chunks.memory != nil
		{
			_ = memory.buffer_pool_return(&session.pool, &chunks);
		}
		if bonds.memory != nil
		{
			_ = memory.buffer_pool_return(&session.pool, &bonds);
		}
		if hulls.memory != nil
		{
			_ = memory.buffer_pool_return(&session.pool, &hulls);
		}
		if interfaces.memory != nil
		{
			_ = memory.buffer_pool_return(&session.pool, &interfaces);
		}
	}
	interface_count := bond_count if source.interfaces.memory != nil else 0;
	if session_clear_take(session, &chunks, chunk_count, budget, allocation) != .Ok ||
		session_clear_take(session, &bonds, bond_count, budget, allocation) != .Ok ||
		session_clear_take(session, &hulls, slot_count, budget, allocation) != .Ok ||
		session_clear_take(session, &interfaces, interface_count, budget, allocation) != .Ok
	{
		return .Capacity_Missing;
	}
	for parent, index in revision.chunk_parents
	{
		chunk := old.chunks[int(parent)];
		if chunk.parent != CHUNK_ID_NONE
		{
			chunk.parent = revision.chunk_successors[int(chunk.parent)];
		}
		chunk.shape_slot = stage.slot_successors[int(chunk.shape_slot)];
		chunks.memory[index] = chunk;
	}
	for parent, index in revision.shape_slot_parents
	{
		hulls.memory[index] = old.shape_slots[int(parent)];
	}
	for parent, index in revision.bond_parents
	{
		bond := old.bonds[int(parent)];
		bond.a, bond.b = revision.chunk_successors[int(bond.a)], revision.chunk_successors[int(bond.b)];
		bonds.memory[index] = bond;
		if interface_count > 0
		{
			interfaces.memory[index] = source.interfaces.memory[int(parent)];
		}
	}
	asset_status: Asset_Status;
	revision.asset, asset_status = asset_create(&session.metadata, {chunks=chunks.memory[:chunk_count],
		bonds=bonds.memory[:bond_count], shape_slots=hulls.memory[:slot_count]}, allocation);
	if asset_status != .Ok
	{
		return .Capacity_Missing if asset_status == .Capacity_Missing else .Invalid_Argument;
	}
	// constructors normalize authored normals. existing canonical records retain
	// their bits while only the endpoint IDs change
	for &bond, index in revision.asset.bonds
	{
		bond = bonds.memory[index];
	}
	status := session_cluster_admit(session, &stage.successor, &revision.asset, allocation, budget);
	if status != .Ok
	{
		return status;
	}
	target: ^Session_Cluster = stage.successor.memory;
	revision_populate_instance(&source.instances[0], &target.instances[0], revision);
	for parent, index in revision.chunk_parents
	{
		target.authored_chunk_ids.memory[index] = source.authored_chunk_ids.memory[int(parent)];
		to, from := &target.surfaces.memory[index], &source.surfaces.memory[int(parent)];
		to.depth = from.depth;
		intrinsics.mem_copy_non_overlapping(raw_data(to.faces), raw_data(from.faces), len(from.faces) * size_of(Session_Face_Kind));
	}
	for parent, index in revision.shape_slot_parents
	{
		target.slot_identities.memory[index] = source.slot_identities.memory[int(parent)];
	}
	if interface_count > 0
	{
		status = session_cluster_set_interfaces(session, target, interfaces.memory[:interface_count], allocation, budget);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

session_prepare_material_clear :: proc (
	session: ^Session, tokens: []Fracture_Token, backing: ^memory.Backing_Budget = nil,
) -> (result: Session_Status)
{
	return session_prepare_material_removal(session, tokens, .Prepared, backing);
}

@(private)
session_prepare_material_removal :: proc (
	session: ^Session, tokens: []Fracture_Token, purpose: Session_Material_Clear_State, backing: ^memory.Backing_Budget,
) -> (result: Session_Status)
{
	if session == nil || session.state != .Ready || session.queued != 0 || session.change_count != 0 ||
		session.cut.state != .Empty || session.clear_state != .Idle
	{
		return .Busy;
	}
	if session.description.revision_storage != .Current_Material
	{
		return .Invalid_Argument;
	}
	budget: Session_Pool_Budget = {starting_bytes=memory.buffer_pool_total_allocated_byte_count(&session.pool), backing=backing};
	allocation := &backing.allocation if backing != nil else nil;
	defer
	{
		if result != .Ok && session_discard_material_clear(session) != .Ok
		{
			result = .Cleanup_Blocked;
		}
	}
	for token in tokens
	{
		object, status := session_resolve(session, token);
		if status != .Ok
		{
			return status;
		}
		if purpose == .Prepared
		{
			eligible, eligible_status := session_rubble_eligible(session, token);
			if eligible_status != .Ok || eligible != .Present
			{
				return .Invalid_Argument if eligible_status == .Ok else eligible_status;
			}
		}
		source := object.cluster;
		status = session_clear_stage_links(session, source, budget, allocation);
		if status != .Ok
		{
			return status;
		}
		next := &source.clear.memory[0].revision.component_successors[int(object.component)];
		if next^ == COMPONENT_ID_NONE
		{
			return .Invalid_Argument;
		}
		next^ = COMPONENT_ID_NONE;
	}
	for source: ^Session_Cluster = session.material_clusters.memory; source != nil; source = source.next_material.memory
	{
		if source.clear.memory != nil
		{
			status := session_clear_build(session, source, budget, allocation);
			if status != .Ok
			{
				return status;
			}
		}
	}
	session.clear_state = purpose;
	return .Ok;
}

session_finish_material_clear :: proc (session: ^Session) -> Session_Status
{
	if session == nil || session.state != .Ready || session.clear_state == .Idle
	{
		return .Busy;
	}
	for source: ^Session_Cluster = session.material_clusters.memory; source != nil; source = source.next_material.memory
	{
		if source.clear.memory == nil
		{
			continue;
		}
		for successor, old in source.clear.memory[0].revision.component_successors
		{
			// survivors can move once selected bodies are gone. a blocked shape
			// keeps its retiring object and source cluster available for retry
			if successor == COMPONENT_ID_NONE && source.mapping.entries[old].body != physics.body_handle_invalid()
			{
				return .Cleanup_Blocked;
			}
		}
	}
	source: ^Session_Cluster = session.material_clusters.memory;
	for source != nil
	{
		next: ^Session_Cluster = source.next_material.memory;
		stage: ^Session_Material_Clear = source.clear.memory;
		if stage != nil
		{
			revision: ^Asset_Revision = &stage.revision;
			target: ^Session_Cluster = stage.successor.memory;
			if target != nil
			{
				for parent, slot in revision.shape_slot_parents
				{
					target.cache.handles[slot], source.cache.handles[int(parent)] = source.cache.handles[int(parent)], {};
					target.holders.memory[slot], source.holders.memory[int(parent)] = source.holders.memory[int(parent)], {};
				}
				target.active_asset, revision.asset = revision.asset, {};
				target.instances[0].asset, target.mass.asset, target.cache.asset = &target.active_asset, &target.active_asset, &target.active_asset;
				for parent, component in revision.component_parents
				{
					old := int(parent);
					index := source.object_indices.memory[old];
					object := session_object_at(session, index);
					target.mapping.entries[component], source.mapping.entries[old] = source.mapping.entries[old], {body=physics.body_handle_invalid()};
					object.cluster, object.component, object.geometry.asset = target, Component_ID(component), &target.active_asset;
					target.object_indices.memory[component], source.object_indices.memory[old] = index, -1;
				}
				session_link_material_cluster(session, &stage.successor);
			}
			if session_clear_release_stage(session, source) != .Ok
			{
				return .Cleanup_Blocked;
			}
			source.clear_reclaim = .Present;
		}
		if source.clear_reclaim == .Present
		{
			source.clear_reclaim = .Missing;
			if session_material_reclaim(session, source) != .Ok
			{
				source.clear_reclaim = .Present;
				return .Cleanup_Blocked;
			}
		}
		source = next;
	}
	session.clear_state, session.unregister_slot = .Idle, 0;
	return .Ok;
}
