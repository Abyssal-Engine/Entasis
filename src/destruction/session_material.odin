// current-material clusters own exactly the generated hulls still in their graph
package destruction

import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"

Session_Hull_Holder :: struct
{
	cooked: cooking.Cooked_Hull,
	worker: ^Fracture_Worker,
	bytes: u64,
}

@(private)
session_cluster_material_admit :: proc (
	session: ^Session, cluster: ^Session_Cluster, asset: ^Asset, allocation: ^memory.Memory_Status, budget: Session_Pool_Budget,
) -> Session_Status
{
	status: memory.Memory_Status;
	cluster.holders, status = session_pool_take(session, memory.Buffer(Session_Hull_Holder), len(asset.shape_slots), budget);
	if status == .Ok
	{
		for &holder in cluster.holders.memory[:int(cluster.holders.length)]
		{
			holder = {};
		}
		cluster.slot_identities, status = session_pool_take(session, Session_Shape_Identity, len(asset.shape_slots), budget);
	}
	if status == .Ok
	{
		cluster.authored_chunk_ids, status = session_pool_take(session, Chunk_ID, len(asset.chunks), budget);
	}
	if status != .Ok
	{
		memory.record_allocator_refusal(status, allocation);
		return .Capacity_Missing;
	}
	for &identity, slot in cluster.slot_identities.memory[:len(asset.shape_slots)]
	{
		identity = {ordinal=i32(slot)};
	}
	for &origin, chunk in cluster.authored_chunk_ids.memory[:len(asset.chunks)]
	{
		origin = Chunk_ID(chunk);
	}
	return .Ok;
}

@(private)
session_link_material_cluster :: proc "contextless" (session: ^Session, storage: ^memory.Buffer(Session_Cluster))
{
	storage.memory[0].next_material = session.material_clusters;
	session.material_clusters, storage^ = storage^, {};
}

@(private)
session_material_prepare_slots :: proc (
	session: ^Session, revision: ^Session_Revision, allocation: ^memory.Memory_Status, budget: Session_Pool_Budget,
) -> Session_Status
{
	asset: ^Asset_Revision = &revision.revision;
	target: ^Session_Cluster = revision.successor.memory;
	source: ^Session_Cluster = revision.source;
	count: int = int(source.instances[0].component_count);
	support: int = int(asset.asset.support_chunk_count);
	chunks: int = len(asset.source_asset.chunks);
	link_count: int = count + support + chunks;
	status: memory.Memory_Status;
	if revision.material_links.memory == nil
	{
		revision.material_links, status = session_pool_take(session, i32, link_count, budget);
		if status != .Ok
		{
			memory.record_allocator_refusal(status, allocation);
			return .Capacity_Missing;
		}
	}
	links := revision.material_links.memory;
	asset.component_successors = ([^]Component_ID)(links)[:count];
	asset.component_parents = ([^]Component_ID)(&links[count])[:count];
	asset.chunk_successors = ([^]Chunk_ID)(&links[count + support])[:chunks];
	for &parent, component in asset.component_parents
	{
		parent = Component_ID(component);
		asset.component_successors[component] = parent;
	}
	for &child, chunk in asset.chunk_successors
	{
		child = Chunk_ID(chunk);
	}
	for parent, chunk in asset.chunk_parents
	{
		target.authored_chunk_ids.memory[chunk] = source.authored_chunk_ids.memory[int(parent)];
	}
	for parent, slot in asset.shape_slot_parents
	{
		if parent >= 0
		{
			target.slot_identities.memory[slot] = source.slot_identities.memory[int(parent)];
		}
		else
		{
			target.holders.memory[slot], status = session_pool_take(session, Session_Hull_Holder, 1, budget);
			if status != .Ok
			{
				memory.record_allocator_refusal(status, allocation);
				return .Capacity_Missing;
			}
			target.holders.memory[slot].memory[0] = {};
			target.slot_identities.memory[slot] = {sequence=revision.sequence, ordinal=asset.new_leaf_by_slot[slot]};
		}
	}
	return .Ok;
}

// ownership of each hull and its existing context reference move together. the
// remaining output and scratch stay charged to the job through its release
@(private)
session_take_cooked_half :: proc (source: ^cooking.Cooked_Hull, job: ^Fracture_Job, holder: ^Session_Hull_Holder)
{
	bytes: u64 = asset_update_hull_bytes(&source.hull);
	holder^ = {cooked=source^, worker=job.worker, bytes=bytes};
	source^ = {};
	job.layout.working_bytes -= bytes;
	job.layout.output_bytes -= bytes;
}

@(private)
session_release_hull_holder :: proc (holder: ^Session_Hull_Holder) -> Session_Status
{
	if holder.cooked.state == .Ready
	{
		if cooking.cooked_hull_destroy(&holder.cooked) != .Ok
		{
			return .Cleanup_Blocked;
		}
		holder.worker.reserved_bytes -= holder.bytes;
		holder^ = {};
	}
	return .Ok;
}

@(private)
session_cluster_release_material :: proc (session: ^Session, cluster: ^Session_Cluster) -> Session_Status
{
	if cluster.active_asset.state == .Ready && asset_destroy(&cluster.active_asset) != .Ok
	{
		return .Cleanup_Blocked;
	}
	for &storage in cluster.holders.memory[:int(cluster.holders.length)]
	{
		if storage.memory != nil && (session_release_hull_holder(storage.memory) != .Ok ||
			memory.buffer_pool_return(&session.pool, &storage) != .Ok)
		{
			return .Cleanup_Blocked;
		}
	}
	if cluster.holders.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.holders) != .Ok ||
		cluster.slot_identities.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.slot_identities) != .Ok ||
		cluster.authored_chunk_ids.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.authored_chunk_ids) != .Ok
	{
		return .Cleanup_Blocked;
	}
	return .Ok;
}

@(private)
session_material_reclaim :: proc (session: ^Session, cluster: ^Session_Cluster) -> Session_Status
{
	for entry, component in cluster.mapping.entries
	{
		if entry.body != physics.body_handle_invalid() || entry.owned_shape != physics.shape_handle_invalid()
		{
			return .Ok;
		}
		slot := cluster.object_indices.memory[component];
		if slot >= 0
		{
			object := session_object_at(session, slot);
			if object.state == .Retiring && object.original_shape != physics.shape_handle_invalid()
			{
				return .Ok;
			}
		}
	}
	link: ^memory.Buffer(Session_Cluster) = &session.material_clusters;
	for link.memory != nil
	{
		if link.memory == cluster
		{
			next := cluster.next_material;
			if session_cluster_release(session, link) != .Ok
			{
				return .Cleanup_Blocked;
			}
			link^ = next;
			return .Ok;
		}
		link = &link.memory[0].next_material;
	}
	return .Ok;
}

@(private)
session_material_ack_revision :: proc (session: ^Session, object: ^Session_Object) -> Session_Status
{
	revision: ^Session_Revision = object.revision.memory;
	if revision.phase == .Active
	{
		source: ^Session_Cluster = revision.source;
		target: ^Session_Cluster = revision.successor.memory;
		asset: ^Asset_Revision = &revision.revision;
		for parent, slot in asset.shape_slot_parents
		{
			if parent >= 0
			{
				target.holders.memory[slot], source.holders.memory[int(parent)] = source.holders.memory[int(parent)], {};
				continue;
			}
			ordinal: int = int(asset.new_leaf_by_slot[slot]);
			job: ^Fracture_Job;
			if object.operation == .Member_Fracture
			{
				node := revision.member.partition.geometry.nodes[int(revision.member.partition.leaves[ordinal])];
				job = revision.member.partition.publications[int(node.created_by)].job;
			}
			else
			{
				job = revision.cuts.memory[ordinal / 2].publication.job;
			}
			holder: ^Session_Hull_Holder = target.holders.memory[slot].memory;
			session_take_cooked_half(asset.asset.shape_slots[slot], job, holder);
			asset.asset.shape_slots[slot] = &holder.cooked;
		}
		target.active_asset, asset.asset = asset.asset, {};
		target.instances[0].asset, target.cache.asset, target.mass.asset = &target.active_asset, &target.active_asset, &target.active_asset;
		for index in target.object_indices.memory[:int(target.instances[0].component_count)]
		{
			if index >= 0
			{
				session_object_at(session, index).geometry.asset = &target.active_asset;
			}
		}
		target.revision_owner, target.phase = nil, .Idle;
		session_link_material_cluster(session, &revision.successor);
		object.cluster = nil;
		revision.phase = .Adopted;
	}
	if revision.source != nil
	{
		if session_material_reclaim(session, revision.source) != .Ok
		{
			return .Cleanup_Blocked;
		}
		revision.source = nil;
	}
	return session_revision_release(session, &object.revision);
}
