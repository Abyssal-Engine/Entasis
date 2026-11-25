package destruction

import "core:time"
import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"

session_prepare_children :: proc (
	session: ^Session, object: ^Session_Object, starting_bytes: u64, backing: ^memory.Backing_Budget,
) -> Session_Status
{
	if backing != nil && backing.available != max(u64)
	{
		slots: [memory.BUFFER_POOL_POWER_COUNT]int;
		for ancestry, side in object.job.result.provenance.faces
		{
			child: ^Session_Object = session_object_at(session, object.children[side]);
			if memory.buffer_pool_count_resize_slot(child.faces, len(ancestry), &slots) != .Ok
			{
				return .Capacity_Missing;
			}
		}
		if session_admit_pool_growth(session, slots[:], starting_bytes, backing) != .Ok
		{
			return .Capacity_Missing;
		}
	}
	for ancestry, side in object.job.result.provenance.faces
	{
		child: ^Session_Object = session_object_at(session, object.children[side]);
		status: memory.Memory_Status = memory.buffer_pool_resize(&session.pool, &child.faces, len(ancestry), 0);
		if status != .Ok
		{
			memory.record_allocator_refusal(status, &backing.allocation if backing != nil else nil);
			return .Capacity_Missing;
		}
		for face, index in ancestry
		{
			child.faces.memory[index] = .Fracture if face.source_face < 0 else object.geometry.faces[int(face.source_face)];
		}
	}
	return .Ok;
}

session_commit_cut :: proc (
	session: ^Session, object: ^Session_Object, policy: External_Constraint_Policy,
	starting_bytes: u64 = 0, backing: ^memory.Backing_Budget = nil,
) -> (Runtime_Cut_Status, Session_Status)
{
	world: ^physics.World = session.description.world;
	if session.cut.state == .Empty && object.mapping.state == .Empty
	{
		if session.description.revision_storage == .Current_Material
		{
			routes := session_material_body_routes(session, 2, &backing.allocation if backing != nil else nil);
			if routes != .Ok
			{
				return .Capacity_Missing, routes;
			}
		}
		if session_prepare_children(session, object, starting_bytes, backing) != .Ok
		{
			return .Capacity_Missing, .Capacity_Missing;
		}
		if physics.body_awaken(world, object.body) != .Ok
		{
			return .Stale, .Stale;
		}
		constraints: int;
		if policy == .Detach_And_Report
		{
			status: physics.Status;
			constraints, status = physics.body_constraint_count(world, object.body);
			if status != .Ok
			{
				return .Invalid_World, .Invalid_World;
			}
			if constraints > 0
			{
				if backing != nil && backing.available != max(u64) &&
					session_admit_pool_resize(session, object.detached, constraints, starting_bytes, backing) != .Ok
				{
					return .Capacity_Missing, .Capacity_Missing;
				}
				allocation: memory.Memory_Status = memory.buffer_pool_resize(&session.pool, &object.detached, constraints, 0);
				if allocation != .Ok
				{
					memory.record_allocator_refusal(allocation, &backing.allocation if backing != nil else nil);
					return .Capacity_Missing, .Capacity_Missing;
				}
			}
		}
		object.output = {world=world^, events=object.events[:], fragments=object.fragments[:],
			detached=object.detached.memory[:constraints]};
		source_map: ^Body_Map;
		if object.parent >= 0
		{
			source_map = &session_object_at(session, object.parent).mapping;
		}
		cut_status: Runtime_Cut_Status = runtime_cut_prepare(world, &session.metadata, object.publication, object.token,
			object.body, object.material, &session.cut, source_map, object.component);
		if cut_status != .Ok
		{
			if session.cut.state != .Empty && runtime_cut_discard(world, &session.cut) != .Ok
			{
				return .Cleanup_Blocked, .Cleanup_Blocked;
			}
			return cut_status, .Capacity_Missing if cut_status == .Capacity_Missing else .Invalid_Argument;
		}
	}
	if session.cut.state == .Ready
	{
		cut_status: Runtime_Cut_Status = runtime_cut_commit(world, &session.cut, object.token, &object.output, policy);
		session.last_commit_result = session.cut.commit_result;
		if session.cut.state == .Active
		{
			// physical replacement already happened even if metadata retirement blocks
			_ = physics.body_property_remove(&session.body_ids, object.body);
			object.body = physics.body_handle_invalid();
			object.state = .Retired;
		}
		if cut_status != .Ok
		{
			if session.cut.state == .Active || session.cut.transaction.state == .Faulted
			{
				return cut_status, .Cleanup_Blocked;
			}
			// failed adds can change the native epoch even after complete rollback
			// discard the obsolete stage and rebuild it from current motion on retry
			cause: physics.Status = session.cut.commit_result.cause;
			if runtime_cut_discard(world, &session.cut) != .Ok
			{
				return .Cleanup_Blocked, .Cleanup_Blocked;
			}
			return cut_status, .Capacity_Missing if cause == .Capacity_Missing else .Pending;
		}
	}
	if session.cut.state == .Active
	{
		// successful commit already finished metadata. a retained job marks a
		// blocked finish whose obligations must be retried before moving the map
		if session.cut.publication.job != nil && runtime_cut_finish(&session.cut) != .Ok
		{
			return .Cleanup_Blocked, .Cleanup_Blocked;
		}
		object.lineage = session.cut.lineage;
		cut_status: Runtime_Cut_Status;
		object.mapping, cut_status = runtime_cut_take_bodies(&session.cut, object.entries[:]);
		if cut_status != .Ok
		{
			return cut_status, .Cleanup_Blocked;
		}
	}
	halves: [2]^cooking.Cooked_Cut_Half = {&object.job.result.front, &object.job.result.back};
	for half, side in halves
	{
		child: ^Session_Object = session_object_at(session, object.children[side]);
		_ = session_publish_identity(session, child);
		object.child_tokens[side] = child.token;
		child.body = object.mapping.entries[side].body;
		child.parent, child.component = object.slot, Component_ID(side);
		child.children, child.next = {-1, -1}, -1;
		child.material, child.ownership = object.material, .Transferred;
		child.original_shape = physics.shape_handle_invalid();
		child.geometry = {hull=&half.cooked, mass=half.mass, depth=object.geometry.depth + 1,
			application=object.geometry.application, faces=child.faces.memory[:len(object.job.result.provenance.faces[side])]};
		child.state = .Live;
	}
	// both native deletion obligations must be reachable before routing can fail
	for index in object.children
	{
		child: ^Session_Object = session_object_at(session, index);
		// storage is normally admitted through session_reserve. if a caller grew
		// the World independently, retain the committed map across routing pressure
		if physics.body_property_set(&session.body_ids, child.body, child.token) != .Ok
		{
			return .Cleanup_Blocked, .Cleanup_Blocked;
		}
	}
	if object.job.state == .Published && fracture_job_retire_workspace(&object.job) != .Ok
	{
		return .Cleanup_Blocked, .Cleanup_Blocked;
	}
	return .Ok, .Ok;
}

// a bounded, sequence-ordered prefix. errors retain the current publication and
// every earlier change. retry capacity/cleanup after repair, never recommit a
// source whose physical replacement has already completed. backing reports
// ordinary hull worker/pool refusal and optionally limits new session pool blocks
session_commit :: proc (
	session: ^Session, maximum_requests: int, policy: External_Constraint_Policy = .Reject_Connected,
	backing: ^memory.Backing_Budget = nil,
) -> (int, Session_Status)
{
	if session == nil || session.state != .Ready || maximum_requests < 0
	{
		return 0, .Invalid_Argument;
	}
	started: time.Tick = time.tick_now();
	defer session.commit_ns = i64(time.tick_since(started));
	starting_bytes: u64;
	if backing != nil
	{
		starting_bytes = memory.buffer_pool_total_allocated_byte_count(&session.pool);
	}
	count: int;
	for session.committed < session.queued && count < maximum_requests
	{
		object: ^Session_Object = session_object_at(session, session.queue.memory[session.committed]);
		if object.operation != .Cut
		{
			change: Session_Change;
			status: Session_Status;
			if (object.operation == .Compound_Cut || object.operation == .Member_Fracture)
			{
				change, status = session_commit_compound_cut(session, object, policy, starting_bytes, backing);
			}
			else
			{
				change, status = session_commit_damage(session, object, policy);
			}
			if status != .Ok
			{
				return count, status;
			}
			session.changes.memory[session.change_count] = change;
			session.change_count += 1;
			session.committed += 1;
			count += 1;
			continue;
		}
		if object.publication.sequence == 0
		{
			current: [1]Fracture_Token = {object.token};
			if object.state != .Queued
			{
				current[0] = {};
			}
			publications: [1]Fracture_Publication;
			collection: Fracture_Collection = fracture_jobs_collect(([^]Fracture_Job)(&object.job)[:1], current[:], 0, publications[:], 1);
			if collection.count != 1
			{
				return count, .Pending if collection.status == .Pending else .Cleanup_Blocked;
			}
			object.publication = publications[0];
		}
		if object.publication.state == .Ready && object.state != .Queued &&
			object.mapping.state == .Empty && session.cut.state != .Active
		{
			// unregister may follow collection when preparation failed. a moved
			// map or Active cut instead proves physical replacement already happened
			if fracture_job_release(&object.job) != .Ok
			{
				return count, .Cleanup_Blocked;
			}
			object.publication.state, object.publication.status, object.publication.job = .Stale, .Stale, nil;
		}
		if object.publication.state == .Ready && object.state == .Queued &&
			runtime_cut_publication_status(object.publication, object.token) == .Cancelled
		{
			if session.cut.state != .Empty && runtime_cut_discard(session.description.world, &session.cut) != .Ok ||
				fracture_job_release(&object.job) != .Ok
			{
				return count, .Cleanup_Blocked;
			}
			object.publication.state, object.publication.status, object.publication.job = .Cancelled, .Cancelled, nil;
		}
		change: Session_Change = {sequence=object.publication.sequence, parent=object.publication.token,
			publication=object.publication, cut_status=.No_Cut, clip_status=object.job.clip_status,
			cook_status=object.job.cook_status, cook_rejection=object.job.cook_rejection};
		if object.publication.state == .Ready
		{
			status: Session_Status;
			change.cut_status, status = session_commit_cut(session, object, policy, starting_bytes, backing);
			if status != .Ok
			{
				return count, status;
			}
			change.children = object.child_tokens[:];
			change.output = &object.output;
			change.lineage = object.lineage;
		}
		else
		{
			if object.publication.state == .Failed && object.publication.status == .Cooking_Failed
			{
				memory.record_allocator_refusal(object.job_allocation, &backing.allocation if backing != nil else nil);
			}
			if object.state == .Queued
			{
				object.state = .Live;
			}
		}
		session.changes.memory[session.change_count] = change;
		session.change_count += 1;
		session.committed += 1;
		count += 1;
	}
	return count, .Ok if session.committed == session.queued else .Pending;
}

// acknowledges the entire borrowed change prefix. cleanup failures preserve its
// exact remaining obligations. no consumer may keep a geometry borrow afterward
session_acknowledge_changes :: proc (session: ^Session) -> Session_Status
{
	if session == nil || session.state != .Ready || session.cut.state != .Empty
	{
		return .Busy;
	}
	for change in session.changes.memory[:session.change_count]
	{
		object: ^Session_Object = session_object_at(session, session_identity_slot(session, change.parent));
		session_unlink_completed_work(session, object);
		if change.output != nil && change.output.event_count > 0 && replacement_output_release(session.description.world, change.output) != .Ok
		{
			return .Cleanup_Blocked;
		}
		if object.state == .Retired && object.parent < 0 && object.ownership == .Transferred
		{
			if object.original_shape != physics.shape_handle_invalid()
			{
				if physics.shape_remove(session.description.world, object.original_shape) != .Ok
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
	}
	// release ancestors only after every change consumer has finished
	for change in session.changes.memory[:session.change_count]
	{
		object: ^Session_Object = session_object_at(session, session_identity_slot(session, change.parent));
		if object.parent >= 0 && session_release_result(session, session_object_at(session, object.parent)) != .Ok
		{
			return .Cleanup_Blocked;
		}
		// child ancestry is already copied and acknowledgement ends parent borrows
		if object.state == .Retired
		{
			if object.faces.memory != nil && memory.buffer_pool_return(&session.pool, &object.faces) != .Ok
			{
				return .Cleanup_Blocked;
			}
			object.geometry.faces = nil;
			if object.detached.memory != nil && memory.buffer_pool_return(&session.pool, &object.detached) != .Ok
			{
				return .Cleanup_Blocked;
			}
			if session.description.revision_storage == .Current_Material && object.operation == .Cut &&
				object.job.state == .Retained_Result
			{
				for index, side in object.children
				{
					child := session_object_at(session, index);
					session_take_cooked_half(child.geometry.hull, &object.job, &child.owned_half);
					child.geometry.hull = &child.owned_half.cooked;
					child.parent, child.original_shape = -1, object.mapping.entries[side].owned_shape;
					object.mapping.entries[side] = {body=physics.body_handle_invalid()};
				}
				if fracture_job_release(&object.job) != .Ok
				{
					return .Cleanup_Blocked;
				}
			}
		}
		object.publication = {};
		if (object.operation == .Compound_Cut || object.operation == .Member_Fracture) && object.revision.memory != nil &&
			(object.revision.memory[0].phase == .Active || object.revision.memory[0].phase == .Adopted)
		{
			if session.description.revision_storage == .Current_Material
			{
				if session_material_ack_revision(session, object) != .Ok
				{
					return .Cleanup_Blocked;
				}
			}
			else
			{
				object.revision.memory[0].successor.memory[0].phase = .Idle;
				if session_revision_retire_workspace(session, object.revision.memory) != .Ok
				{
					return .Cleanup_Blocked;
				}
			}
		}
		if object.operation == .Hierarchy
		{
			if change.publication.state == .Cancelled
			{
				if session_cluster_release(session, &object.expansion) != .Ok
				{
					return .Cleanup_Blocked;
				}
			}
			else
			{
				if object.expansion.memory != nil
				{
					object.expansion.memory[0].phase = .Idle;
				}
				if session.description.revision_storage == .Current_Material
				{
					if object.expansion.memory != nil
					{
						session_link_material_cluster(session, &object.expansion);
					}
					if object.cluster != nil
					{
						source := object.cluster;
						source.object_indices.memory[int(object.component)] = -1;
						if session_material_reclaim(session, source) != .Ok
						{
							return .Cleanup_Blocked;
						}
						object.cluster = nil;
					}
				}
			}
		}
		if object.cluster != nil
		{
			object.cluster.phase = .Idle;
			object.cluster.graph_result = {};
		}
		if object.operation == .Hierarchy && object.cluster != nil && object.cluster.revision_owner != nil &&
			session_revision_reclaim(session, object.cluster) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	if session.committed == session.queued
	{
		for index: int = 0; index < session.queued; index += 1
		{
			object: ^Session_Object = session_object_at(session, session.queue.memory[index]);
			if session_release_child_reservations(session, object) != .Ok
			{
				return .Cleanup_Blocked;
			}
			if (object.operation == .Compound_Cut || object.operation == .Member_Fracture) && object.revision.memory != nil && object.revision.memory[0].phase != .Active
			{
				if session_revision_release(session, &object.revision) != .Ok
				{
					return .Cleanup_Blocked;
				}
			}
		}
		completed := session.queue.memory[:session.queued];
		session.queued, session.committed = 0, 0;
		for slot in completed
		{
			session_recycle_retired(session, session_object_at(session, slot));
		}
		for index: int = 0; index < session.description.worker_count; index += 1
		{
			worker: ^Session_Worker = &session.workers.memory[index];
			worker.head, worker.tail, worker.work = -1, -1, 0;
			worker.compound_head, worker.compound_tail = nil, nil;
		}
	}
	// a blocked release keeps acknowledgement pending, so execute cannot follow
	// worker links whose earlier revision storage has already been reclaimed
	session.change_count = 0;
	return .Ok;
}
