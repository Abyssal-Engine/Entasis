package destruction

import cooking "entasis:cooking"
import collections "entasis:collections"
import memory "entasis:memory"
import physics "entasis:physics"

session_remove_object :: proc (session: ^Session, object: ^Session_Object) -> Session_Status
{
	if object.cluster != nil
	{
		return session_cluster_remove_object(session, object);
	}
	if object.state == .Live || object.state == .Queued
	{
		// normal lookup and admission stop at the start of retirement, even if
		// native removal or a shared shape leaves cleanup waiting for its caller
		object.state = .Retiring;
	}
	world: ^physics.World = session.description.world;
	if object.body != physics.body_handle_invalid() && object.state == .Retiring
	{
		if object.parent >= 0 || object.ownership == .Transferred
		{
			if physics.body_awaken(world, object.body) != .Ok
			{
				return .Cleanup_Blocked;
			}
			if object.parent >= 0
			{
				parent: ^Session_Object = session_object_at(session, object.parent);
				if body_map_remove(world, &parent.mapping, object.component) != .Ok
				{
					// the native body may already be gone, but its map still owns a
					// blocked shape. mirror that prefix before any later retry
					if parent.mapping.entries[int(object.component)].body == physics.body_handle_invalid()
					{
						_ = physics.body_property_remove(&session.body_ids, object.body);
						object.body = physics.body_handle_invalid();
					}
					return .Cleanup_Blocked;
				}
			}
			else if physics.body_remove(world, object.body) != .Ok
			{
				return .Cleanup_Blocked;
			}
		}
		_ = physics.body_property_remove(&session.body_ids, object.body);
		object.body = physics.body_handle_invalid();
	}
	else if object.parent >= 0
	{
		parent: ^Session_Object = session_object_at(session, object.parent);
		if body_map_remove(world, &parent.mapping, object.component) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	if object.parent < 0 && object.ownership == .Transferred
	{
		if object.original_shape != physics.shape_handle_invalid()
		{
			if physics.shape_remove(world, object.original_shape) != .Ok
			{
				return .Cleanup_Blocked;
			}
			object.original_shape = physics.shape_handle_invalid();
		}
		if object.owned_geometry.state == .Ready && cooking.cooked_hull_destroy(&object.owned_geometry) != .Ok
		{
			return .Cleanup_Blocked;
		}
		if session_release_hull_holder(&object.owned_half) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	if object.faces.memory != nil && memory.buffer_pool_return(&session.pool, &object.faces) != .Ok
	{
		return .Cleanup_Blocked;
	}
	object.geometry.faces = nil;
	object.state = .Retired;
	return .Ok;
}

// unregister invalidates the stable identity even when its numeric native handle
// is later reused. admitted geometry jobs own independent snapshots and collect
// a stale tombstone. live borrowed roots return to their caller unchanged
session_unregister :: proc (session: ^Session, token: Fracture_Token) -> Session_Status
{
	if session == nil || session.state != .Ready
	{
		return .Busy;
	}
	slot: int = session_identity_slot(session, token);
	if slot < 0
	{
		return .Stale;
	}
	object: ^Session_Object = session_object_at(session, slot);
	// unregister alone may resolve a retirement whose cleanup needs another try
	if object.state != .Live && object.state != .Queued && object.state != .Retiring
	{
		return .Stale;
	}
	if session.cut.state != .Empty || session.change_count != 0
	{
		return .Busy;
	}
	if object.state == .Queued && object.operation == .Hierarchy
	{
		return .Busy;
	}
	if object.cluster != nil && object.cluster.phase != .Idle
	{
		return .Busy;
	}
	switch session.clear_state
	{
	case .Idle:
		if session.description.revision_storage == .Current_Material && object.cluster != nil && object.state == .Live
		{
			selected: [1]Fracture_Token = {token};
			prepared := session_prepare_material_removal(session, selected[:], .Unregister, nil);
			if prepared != .Ok
			{
				return prepared;
			}
			session.unregister_slot = slot;
		}
	case .Prepared:
		cluster := object.cluster;
		if object.state != .Retiring && (cluster == nil || cluster.clear.memory == nil ||
			cluster.clear.memory[0].revision.component_successors[int(object.component)] != COMPONENT_ID_NONE)
		{
			return .Busy;
		}
	case .Unregister:
		if slot != session.unregister_slot
		{
			return .Busy;
		}
	}
	status: Session_Status = session_remove_object(session, object);
	if session.clear_state == .Unregister
	{
		if status == .Ok && object.cluster != nil
		{
			object.cluster.object_indices.memory[int(object.component)] = -1;
			object.cluster = nil;
		}
		finished := session_finish_material_clear(session);
		if finished != .Ok
		{
			object.state = .Retiring;
			return finished;
		}
		if status == .Ok
		{
			session_recycle_retired(session, object);
		}
		return status;
	}
	if status != .Ok
	{
		return status;
	}
	if object.cluster != nil && object.cluster.revision_owner != nil
	{
		status = session_revision_reclaim(session, object.cluster);
		if status != .Ok
		{
			object.state = .Retiring;
			return status;
		}
	}
	if object.parent >= 0
	{
		parent: ^Session_Object = session_object_at(session, object.parent);
		status = session_release_result(session, parent);
		if status != .Ok
		{
			return status;
		}
	}
	if session.description.revision_storage == .Current_Material && object.cluster != nil && object.cluster.clear.memory == nil
	{
		cluster := object.cluster;
		cluster.object_indices.memory[int(object.component)] = -1;
		if session_material_reclaim(session, cluster) != .Ok
		{
			object.state = .Retiring;
			cluster.object_indices.memory[int(object.component)] = object.slot;
			return .Cleanup_Blocked;
		}
		object.cluster = nil;
	}
	session_recycle_retired(session, object);
	return .Ok;
}

// execute is joined, so destruction has no hidden asynchronous wait. blocked
// cleanup retains every owner at its original address for an explicit retry
session_destroy :: proc (session: ^Session) -> Session_Status
{
	if session == nil
	{
		return .Invalid_Argument;
	}
	if session.state == .Empty
	{
		return .Ok;
	}
	if session.state == .Executing
	{
		return .Busy;
	}
	if session.cut.state == .Active
	{
		object: ^Session_Object = session_object_at(session, session.queue.memory[session.committed]);
		status: Session_Status;
		_, status = session_commit_cut(session, object, .Reject_Connected);
		if status != .Ok
		{
			return status;
		}
	}
	else if session.cut.state != .Empty && runtime_cut_discard(session.description.world, &session.cut) != .Ok
	{
		return .Cleanup_Blocked;
	}
	session.state = .Destroying;
	if session_discard_material_clear(session) != .Ok
	{
		return .Cleanup_Blocked;
	}
	// finish every pending successor lease before visiting predecessor owners
	for index: int = 0; index < session.object_capacity; index += 1
	{
		object: ^Session_Object = session_object_at(session, index);
		if object.revision.memory == nil
		{
			continue;
		}
		revision: ^Session_Revision = object.revision.memory;
		if revision.commit.predecessor != nil && revision_commit_cleanup(session.description.world, &revision.commit) != .Ok
		{
			return .Cleanup_Blocked;
		}
		if revision.successor.memory != nil
		{
			target: ^Session_Cluster = revision.successor.memory;
			if target.stage.state != .Empty && shape_stage_discard(session.description.world, &target.stage) != .Ok ||
				target.output.event_count > 0 && replacement_output_release(session.description.world, &target.output) != .Ok
			{
				return .Cleanup_Blocked;
			}
			if target.cache.predecessor != nil && shape_cache_destroy(session.description.world, &target.cache) != .Ok
			{
				return .Cleanup_Blocked;
			}
		}
	}
	for index: int = 0; index < session.object_capacity; index += 1
	{
		object: ^Session_Object = session_object_at(session, index);
		for storage in ([2]^memory.Buffer(Session_Cluster){&object.owned_cluster, &object.expansion})
		{
			if storage.memory == nil
			{
				continue;
			}
			cluster: ^Session_Cluster = storage.memory;
			if cluster.transaction.state != .Empty && replacement_cleanup(session.description.world, &cluster.transaction) != .Ok ||
				cluster.stage.state != .Empty && shape_stage_discard(session.description.world, &cluster.stage) != .Ok ||
				cluster.output.event_count > 0 && replacement_output_release(session.description.world, &cluster.output) != .Ok
			{
				return .Cleanup_Blocked;
			}
			session_hierarchy_unlease(cluster, .Restored);
		}
	}
	for index: int = 0; index < session.used_slots; index += 1
	{
		object: ^Session_Object = session_object_at(session, index);
		if object.output.event_count > 0 && replacement_output_release(session.description.world, &object.output) != .Ok
		{
			return .Cleanup_Blocked;
		}
		if object.state != .Empty && object.state != .Reserved && session_remove_object(session, object) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	// native children have released their geometry copies before cooked owners
	for session.material_clusters.memory != nil
	{
		cluster: ^Session_Cluster = session.material_clusters.memory;
		next := cluster.next_material;
		if session_cluster_release(session, &session.material_clusters) != .Ok
		{
			return .Cleanup_Blocked;
		}
		session.material_clusters = next;
	}
	for index: int = 0; index < session.object_capacity; index += 1
	{
		object: ^Session_Object = session_object_at(session, index);
		if session_cluster_release(session, &object.owned_cluster) != .Ok || session_cluster_release(session, &object.expansion) != .Ok ||
			session_revision_release(session, &object.revision) != .Ok
		{
			return .Cleanup_Blocked;
		}
		if fracture_job_release(&object.job) != .Ok
		{
			return .Cleanup_Blocked;
		}
		if object.faces.memory != nil && memory.buffer_pool_return(&session.pool, &object.faces) != .Ok ||
			object.child_slots.memory != nil && memory.buffer_pool_return(&session.pool, &object.child_slots) != .Ok ||
			object.detached.memory != nil && memory.buffer_pool_return(&session.pool, &object.detached) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	if session.workers.memory != nil
	{
		for index: int = 0; index < session.description.worker_count; index += 1
		{
			worker: ^Fracture_Worker = &session.workers.memory[index].fracture;
			if worker.ctx.state == .Ready && fracture_worker_destroy(worker) != .Ok
			{
				return .Cleanup_Blocked;
			}
		}
		if memory.buffer_pool_return(&session.pool, &session.workers) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	if session.metadata.state == .Ready && cooking.cooking_context_destroy(&session.metadata) != .Ok
	{
		return .Cleanup_Blocked;
	}
	property_status: physics.Status = physics.body_property_destroy(&session.body_ids);
	if property_status != .Ok && property_status != .Disposed
	{
		return .Cleanup_Blocked;
	}
	// object records are no longer touched after their block return begins
	session.object_count, session.object_capacity = 0, 0;
	if session.object_ids.keys.memory != nil && collections.quick_dictionary_dispose(&session.object_ids, &session.pool) != .Ok
	{
		return .Cleanup_Blocked;
	}
	for &block in session.blocks[:session.block_count]
	{
		if block.memory != nil && memory.buffer_pool_return(&session.pool, &block) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	if session.queue.memory != nil && memory.buffer_pool_return(&session.pool, &session.queue) != .Ok ||
		session.changes.memory != nil && memory.buffer_pool_return(&session.pool, &session.changes) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if session.pool.state == .Ready && memory.buffer_pool_dispose(&session.pool) != .Ok
	{
		return .Cleanup_Blocked;
	}
	session^ = {};
	return .Ok;
}
