// immutable compound member jobs use the session's existing worker lanes
package destruction

import "base:intrinsics"
import "core:slice"
import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"

session_submit_compound_cut :: proc (
	session: ^Session, object: ^Session_Object, plane: cooking.Convex_Clip_Plane,
	plane_id: u64, limits: Fracture_Limits, allocation: ^memory.Memory_Status,
) -> (u64, Session_Status)
{
	if object.state != .Live || object.cluster.phase != .Idle || session.committed != 0 ||
		session.change_count != 0 || session.cut.state != .Empty
	{
		return 0, .Busy;
	}
	parent: physics.Body_State;
	physics_status: physics.Status;
	parent, physics_status = physics.body_get(session.description.world, object.body);
	if physics_status != .Ok
	{
		return 0, .Stale;
	}
	if parent.local_inertia.inverse_mass == 0
	{
		return 0, .Invalid_Argument;
	}
	instance: ^Instance = &object.cluster.instances[0];
	if len(instance.asset.bonds) > int(object.cluster.interfaces.length)
	{
		return 0, .Invalid_Argument;
	}
	count: int = int(instance.components[int(object.component)].count);
	if session.sequence == max(u64) || count > (max(int) - session.object_count) / 2 || session.queued == max(int)
	{
		return 0, .Capacity_Missing;
	}
	backing: memory.Backing_Budget = {available=max(u64)};
	status: Session_Status = session_reserve(session, session.object_count + 2 * count, session.queued + 1, 0,
		&backing if allocation != nil else nil);
	if status != .Ok
	{
		memory.record_allocator_refusal(backing.allocation, allocation);
		return 0, .Capacity_Missing;
	}
	if object.revision.memory != nil && (object.revision.memory[0].phase == .No_Cut || object.revision.memory[0].phase == .Cancelled || object.revision.memory[0].phase == .Failed)
	{
		if session_revision_release(session, &object.revision) != .Ok
		{
			return 0, .Cleanup_Blocked;
		}
	}
	status = session_revision_admit(session, object, allocation);
	if status != .Ok
	{
		_ = session_revision_release(session, &object.revision);
		return 0, status;
	}
	revision: ^Session_Revision = object.revision.memory;
	defer
	{
		if object.state != .Queued
		{
			_ = session_revision_release(session, &object.revision);
		}
	}
	revision.sequence, revision.plane_id = session.sequence + 1, plane_id;
	// public cut planes are body-local. assets retain their authored coordinates
	revision.plane = plane;
	revision.plane.offset += f64(plane.normal.x) * f64(object.geometry.local_center.x) +
		f64(plane.normal.y) * f64(object.geometry.local_center.y) + f64(plane.normal.z) * f64(object.geometry.local_center.z);
	range: Component_Range = instance.components[int(object.component)];
	members: []Chunk_ID = revision.members.memory[:count];
	intrinsics.mem_copy_non_overlapping(raw_data(members),
		raw_data(instance.component_members[int(range.start):int(range.start + range.count)]), count * size_of(Chunk_ID));
	slice.sort(members);
	update_status: Asset_Update_Status;
	revision.view, update_status = asset_cut_view_prepare(instance.asset, object.token, revision.bounds.memory[:len(instance.asset.shape_slots)]);
	if update_status != .Ok
	{
		return 0, .Invalid_Argument;
	}
	_, update_status = asset_cut_select(revision.view, object.token, revision.plane, members, revision.selection.memory[:count]);
	if update_status != .Ok
	{
		return 0, .Invalid_Argument;
	}
	work: [32]u64;
	for lane: int = 0; lane < session.description.worker_count; lane += 1
	{
		work[lane] = session.workers.memory[lane].work;
	}
	for selected in revision.selection.memory[:count]
	{
		if selected.kind != .Split
		{
			continue;
		}
		chunk: Chunk = instance.asset.chunks[int(selected.chunk)];
		if chunk.anchor != .Free
		{
			return 0, .Invalid_Argument;
		}
		lane: int;
		for candidate: int = 1; candidate < session.description.worker_count; candidate += 1
		{
			if work[candidate] < work[lane]
			{
				lane = candidate;
			}
		}
		job: ^Session_Cut_Job = &revision.jobs.memory[revision.job_count];
		request: Fracture_Request = {token=object.token, sequence=revision.sequence, plane_id=plane_id,
			plane=selected.plane, mass=chunk.mass, source_depth=object.geometry.depth};
		job_status: Fracture_Job_Status = fracture_job_prepare(&session.workers.memory[lane].fracture, &job.job,
			instance.asset.shape_slots[int(chunk.shape_slot)], request, limits, allocation);
		if job_status != .Ok
		{
			return 0, .Capacity_Missing if job_status == .Capacity_Missing else .Invalid_Argument;
		}
		job.chunk, job.worker = selected.chunk, lane;
		work[lane] += u64(job.job.snapshot.point_count) + u64(job.job.snapshot.face_vertex_indices.length);
		revision.job_count += 1;
	}
	// no lane sees a node until the complete immutable batch has been admitted
	status = session_reserve_child_slots(session, object, 2 * count, allocation);
	if status != .Ok
	{
		return 0, status;
	}
	for index: int = 0; index < revision.job_count; index += 1
	{
		job: ^Session_Cut_Job = &revision.jobs.memory[index];
		worker: ^Session_Worker = &session.workers.memory[job.worker];
		if worker.compound_tail != nil
		{
			worker.compound_tail.next = job;
		}
		else
		{
			worker.compound_head = job;
		}
		worker.compound_tail = job;
		worker.work = work[job.worker];
	}
	object.cluster.phase = .Admitted;
	object.operation = .Compound_Cut;
	session_enqueue_object(session, object, 0, 0);
	return revision.sequence, .Ok;
}

session_revision_collect :: proc (object: ^Session_Object) -> Session_Status
{
	revision: ^Session_Revision = object.revision.memory;
	if revision.phase != .Prepared
	{
		return revision.status;
	}
	revision.cut_count = 0;
	phase: Session_Revision_Phase = .No_Cut;
	for index: int = 0; index < revision.job_count; index += 1
	{
		item: ^Session_Cut_Job = &revision.jobs.memory[index];
		if item.publication.sequence == 0
		{
			current: [1]Fracture_Token = {object.token};
			publications: [1]Fracture_Publication;
			collection: Fracture_Collection = fracture_jobs_collect(([^]Fracture_Job)(&item.job)[:1], current[:], 0, publications[:], 1);
			if collection.count != 1
			{
				return .Pending if collection.status == .Pending else .Cleanup_Blocked;
			}
			item.publication = publications[0];
		}
		publication: Fracture_Publication = item.publication;
		if publication.state == .Cancelled && phase != .Failed
		{
			phase = .Cancelled;
		}
		if publication.state == .Failed || publication.state == .Stale || publication.state == .Faulted
		{
			phase = .Failed;
		}
		if publication.state != .Ready
		{
			continue;
		}
		revision.cuts.memory[revision.cut_count] = {chunk=item.chunk, publication=publication};
		revision.cut_ids.memory[revision.cut_count] = item.chunk;
		revision.cut_count += 1;
	}
	if phase == .No_Cut && revision.cut_count > 0
	{
		phase = .Collected;
	}
	revision.phase = phase;
	return .Ok;
}

// only the retained publication describes the job completion after collection.
// keep the first numerical refusal as a fallback while checking the whole batch
// for a failure the application cannot treat as a precision limit
session_revision_failed_job_index :: proc "contextless" (revision: ^Session_Revision) -> int
{
	numerical: int = -1;
	for index: int = 0; index < revision.job_count; index += 1
	{
		item: ^Session_Cut_Job = &revision.jobs.memory[index];
		#partial switch item.publication.state
		{
			case .Cancelled, .Stale, .Faulted:
				return index;
			case .Failed:
				outcome: cooking.Cut_Outcome = session_change_outcome({publication=item.publication, cut_status=.Physical_Rejected,
					clip_status=item.job.clip_status, cook_status=item.job.cook_status, cook_rejection=item.job.cook_rejection});
				if outcome != .Numerical_Refusal
				{
					return index;
				}
				if numerical < 0
				{
					numerical = index;
				}
		}
	}
	return numerical;
}
