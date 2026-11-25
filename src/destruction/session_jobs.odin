package destruction

import "base:runtime"
import "core:sync"
import "core:time"
import cooking "entasis:cooking"
import memory "entasis:memory"
import threading "entasis:threading"

// the supplied plane is in the source's current local frame. the immutable job
// snapshot is complete before this returns. one outstanding cut per live source
session_submit_cut :: proc (
	session: ^Session, token: Fracture_Token, plane: cooking.Convex_Clip_Plane,
	plane_id: u64, limits: Fracture_Limits,
	allocation: ^memory.Memory_Status = nil,
) -> (u64, Session_Status)
{
	if allocation != nil
	{
		allocation^ = .Ok;
	}
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve(session, token);
	if status != .Ok
	{
		return 0, status;
	}
	if object.cluster != nil
	{
		return session_submit_compound_cut(session, object, plane, plane_id, limits, allocation);
	}
	if object.state != .Live || session.committed != 0 || session.change_count != 0 || session.cut.state != .Empty ||
		session.clear_state != .Idle
	{
		return 0, .Busy;
	}
	if session.sequence == max(u64) || session.object_count > max(int) - 2 || session.queued == max(int)
	{
		return 0, .Capacity_Missing;
	}
	if session.object_count + 2 > int(session.object_ids.keys.length) || session.object_count + 2 > session.object_capacity ||
		session.queued >= int(session.queue.length) || session.queued >= int(session.changes.length) ||
		u64(session.unpublished_ids) + 2 > max(u64) - session.last_object_id
	{
		backing: memory.Backing_Budget = {available=max(u64)};
		status = session_reserve(session, session.object_count + 2, session.queued + 1, 0,
			&backing if allocation != nil else nil);
		if status != .Ok
		{
			memory.record_allocator_refusal(backing.allocation, allocation);
			return 0, status;
		}
	}
	lane: int;
	for index: int = 1; index < session.description.worker_count; index += 1
	{
		if session.workers.memory[index].work < session.workers.memory[lane].work
		{
			lane = index;
		}
	}
	worker: ^Session_Worker = &session.workers.memory[lane];
	request: Fracture_Request = {token=token, sequence=session.sequence + 1, plane_id=plane_id,
		plane=plane, mass=object.geometry.mass, source_depth=object.geometry.depth};
	job_status: Fracture_Job_Status = fracture_job_prepare(&worker.fracture, &object.job, object.geometry.hull, request, limits, allocation);
	if job_status != .Ok
	{
		return 0, .Capacity_Missing if job_status == .Capacity_Missing else .Invalid_Argument;
	}
	for &child in object.children
	{
		child = session_take_slot(session).slot;
	}
	object.job_allocation = .Ok;
	object.operation = .Cut;
	session_enqueue_object(session, object, lane, u64(object.job.snapshot.point_count) + u64(object.job.snapshot.face_vertex_indices.length));
	return session.sequence, .Ok;
}

session_enqueue_object :: proc "contextless" (session: ^Session, object: ^Session_Object, lane: int, work: u64)
{
	worker: ^Session_Worker = &session.workers.memory[lane];
	object.worker, object.next, object.state = lane, -1, .Queued;
	index: int = object.slot;
	if worker.tail >= 0
	{
		session_object_at(session, worker.tail).next = index;
	}
	else
	{
		worker.head = index;
	}
	worker.tail = index;
	worker.work += work;
	session.queue.memory[session.queued] = index;
	session.queued += 1;
	session.sequence += 1;
}

// cancellation is an idle intent. the low-level atomic remains the sole cancel
// primitive, and execute/commit join before releasing the captured job
session_cancel :: proc (session: ^Session, token: Fracture_Token) -> Session_Status
{
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve(session, token);
	if status != .Ok
	{
		return status;
	}
	if object.state != .Queued
	{
		return .Invalid_Argument;
	}
	if object.operation == .Compound_Cut || object.operation == .Member_Fracture
	{
		revision: ^Session_Revision = object.revision.memory;
		if revision.phase != .Prepared
		{
			return .Busy;
		}
		if object.operation == .Member_Fracture
		{
			revision.member.run = .Cancelled;
		}
		for index: int = 0; index < revision.job_count; index += 1
		{
			fracture_job_request_cancel(&revision.jobs.memory[index].job);
		}
		return .Ok;
	}
	if object.operation == .Hierarchy
	{
		if object.expansion.memory[0].phase != .Partitioned || object.expansion.memory[0].stage.state != .Empty
		{
			return .Busy;
		}
		object.expansion.memory[0].phase = .Cancelled;
		return .Ok;
	}
	if object.operation == .Damage
	{
		if object.cluster.phase != .Admitted
		{
			return .Busy;
		}
		_ = damage_discard(&object.cluster.queue, object.cluster.queue.count);
		object.cluster.phase = .Cancelled;
		return .Ok;
	}
	fracture_job_request_cancel(&object.job);
	return .Ok;
}

session_execute_lane :: proc (session: ^Session, lane: int)
{
	started: time.Tick = time.tick_now();
	worker: ^Session_Worker = &session.workers.memory[lane];
	worker.last_phase_operations = 0;
	index: int = worker.head;
	for index >= 0
	{
		object: ^Session_Object = session_object_at(session, index);
		if object.operation == .Damage
		{
			if object.cluster.status == .Ok && (object.cluster.phase == .Admitted || object.cluster.phase == .Applied)
			{
				worker.last_phase_operations += 1;
			}
			session_cluster_advance(object.cluster);
		}
		else if object.operation == .Member_Fracture
		{
			session_member_fracture_execute(object, worker);
		}
		else if object.operation == .Cut && object.job.state >= .Prepared && object.job.state <= .Clipped
		{
			worker.last_phase_operations += 1;
			_, _ = fracture_job_advance(&object.job, 1, &object.job_allocation);
		}
		index = object.next;
	}
	item: ^Session_Cut_Job = worker.compound_head;
	for item != nil
	{
		if item.job.state >= .Prepared && item.job.state <= .Clipped
		{
			worker.last_phase_operations += 1;
			_, _ = fracture_job_advance(&item.job, 1, &item.allocation);
		}
		item = item.next;
	}
	worker.last_finish = time.tick_now();
	worker.last_phase_ns = i64(time.tick_diff(started, worker.last_finish));
	worker.elapsed_ns += worker.last_phase_ns;
}

// after this phase joins, all lane records are immutable until the next dispatch
// lane 0 finish to return includes callback epilogue and dispatcher boundary work,
// not only OS waiting. tails compare active lanes within this same barrier
session_observe_phase :: proc "contextless" (session: ^Session, returned: time.Tick)
{
	session.owner_join_wait_ns += i64(time.tick_diff(session.workers.memory[0].last_finish, returned));
	maximum: i64;
	sum: f64;
	active: int;
	for index: int = 0; index < session.description.worker_count; index += 1
	{
		worker: ^Session_Worker = &session.workers.memory[index];
		if worker.last_phase_operations == 0
		{
			continue;
		}
		maximum = max(maximum, worker.last_phase_ns);
		sum += f64(worker.last_phase_ns);
		active += 1;
	}
	if active > 0
	{
		session.tail_worker_imbalance_ns += f64(maximum) - sum / f64(active);
	}
}

session_worker_phase :: proc "contextless" (lane: int, boundary: ^threading.Thread_Dispatcher_Boundary)
{
	context = runtime.default_context();
	session: ^Session = (^Session)(boundary.unmanaged_context);
	session_execute_lane(session, lane);
}

session_mailbox_outer :: proc "contextless" (lane: int, boundary: ^threading.Thread_Dispatcher_Boundary)
{
	session: ^Session = (^Session)(boundary.unmanaged_context);
	for phase: int = 0; phase < 4; phase += 1
	{
		session.dispatch_status = boundary.dispatch(boundary, session_worker_phase, session.description.worker_count, session);
		returned: time.Tick = time.tick_now();
		if session.dispatch_status != .Ok
		{
			return;
		}
		session_observe_phase(session, returned);
	}
}

// caller and mailbox dispatch identical four production stages. mailbox retains
// its resident workers across those phases. no World access occurs on workers
session_execute :: proc (session: ^Session, execution: Session_Execution = .Caller) -> Session_Status
{
	if session == nil || session.state != .Ready || session.cut.state != .Empty || session.change_count != 0
	{
		return .Busy;
	}
	if u8(execution) > u8(Session_Execution.Mailbox)
	{
		return .Invalid_Argument;
	}
	count: int = session.description.worker_count;
	boundary: ^threading.Thread_Dispatcher_Boundary;
	if count > 1
	{
		dispatcher: ^threading.Thread_Dispatcher = session.description.dispatcher;
		boundary = &dispatcher.boundary;
		// validate the concrete native owner before the mailbox entry's cast
		if boundary.dispatcher != rawptr(dispatcher) || boundary.dispatch != threading.thread_dispatcher_dispatch_boundary ||
			boundary.worker_pool != threading.thread_dispatcher_worker_pool_boundary || boundary.worker_count != count ||
			dispatcher.background_count + 1 != count || threading.thread_dispatcher_session_pointer(dispatcher) == nil
		{
			return .Invalid_Argument;
		}
		if sync.atomic_load_explicit(&dispatcher.dispatch_state, .Acquire) != u32(threading.Dispatch_State.Idle)
		{
			return .Busy;
		}
	}
	for index: int = 0; index < count; index += 1
	{
		session.workers.memory[index].elapsed_ns = 0;
	}
	session.owner_join_wait_ns, session.tail_worker_imbalance_ns = 0, 0;
	session.state = .Executing;
	defer session.state = .Ready;
	started: time.Tick = time.tick_now();
	defer session.execution_ns = i64(time.tick_since(started));
	session.dispatch_status = .Ok;
	if count == 1
	{
		for phase: int = 0; phase < 4; phase += 1
		{
			session_execute_lane(session, 0);
		}
	}
	else if execution == .Mailbox
	{
		status: threading.Threading_Status = threading.thread_dispatcher_session_entry(boundary, session_mailbox_outer, count, session);
		if status != .Ok
		{
			session.dispatch_status = status;
		}
	}
	else
	{
		for phase: int = 0; phase < 4; phase += 1
		{
			session.dispatch_status = boundary.dispatch(boundary, session_worker_phase, count, session);
			returned: time.Tick = time.tick_now();
			if session.dispatch_status != .Ok
			{
				break;
			}
			session_observe_phase(session, returned);
		}
	}
	return .Ok if session.dispatch_status == .Ok else .Busy;
}
