// optional owner-phase budgets. no worker scheduler or World-step hook
package destruction

import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Admission_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	In_Use,
	Stale,
	Out_Of_Order,
	Pending_Limit,
	Staged_Bytes_Limit,
	Body_Limit,
	Collision_Limit,
	Work_Limit,
	Overflow,
	Commit_Failed,
	Cleanup_Pending,
	Faulted,
}

// pending count/bytes are resident reservations across frames. the other three
// counters bound admitted commit attempts per explicit owner frame, not live World
// bodies, solver pair count, process RSS or wall time. a body cap counts all new
// bodies, not the net increase after removing the parent. zero means no allowance
Admission_Limits :: struct
{
	pending_cuts: u32,
	staged_bytes, created_bodies, collision_units, commit_work: u64,
}

Admission_Cost :: struct
{
	created_bodies, collision_units, commit_work: u64,
}

Admission_State :: enum u8
{
	Empty,
	Ready,
	Executing,
	Faulted,
}

Admission_Slot_State :: enum u8
{
	Empty,
	Pending,
	Executing,
}

Admission_Slot :: struct
{
	token: Fracture_Token,
	sequence, staged_bytes: u64,
	state: Admission_Slot_State,
}

// stable, exclusive caller-backed FIFO. bind once outside work, not each frame.
// each slot represents one whole request. no fragment dropping or bypassing a
// blocked head. immutable costs/geometry may be prepared by existing workers.
// only the idle owner mutates admission. do not copy/rebind a live owner/backing
Fragment_Admission :: struct
{
	slots: []Admission_Slot,
	limits: Admission_Limits,
	used: Admission_Cost,
	staged_bytes: u64,
	generation, last_sequence, frame: u64,
	head, count: int,
	state: Admission_State,
}

Admission_Ticket :: struct
{
	owner: ^Fragment_Admission,
	generation, sequence: u64,
	slot: int,
}

// caller lifecycle outcomes, not inferred from whether a native function returned.
// retry requires any failed native prefix to be cleaned first. published requires
// a complete replacement and transfer/disposal of the request's staging owners.
// cancel requires their disposal. Faulted never refunds an attempted commit
Admission_Outcome :: enum u8
{
	Published,
	Retry,
	Cancelled,
	Faulted,
}

admission_bind :: proc "contextless" (
	admission: ^Fragment_Admission, slots: []Admission_Slot, limits: Admission_Limits,
) -> Admission_Status
{
	if admission == nil || len(slots) == 0 || len(slots) > int(max(i32)) ||
		limits.pending_cuts == 0 || u64(limits.pending_cuts) > u64(len(slots))
	{
		return .Invalid_Argument;
	}
	if admission.state != .Empty
	{
		return .In_Use;
	}
	if admission.generation == max(u64)
	{
		return .Overflow;
	}
	generation: u64 = admission.generation + 1;
	for &slot in slots
	{
		slot = {};
	}
	admission^ = {slots=slots, limits=limits, generation=generation, state=.Ready};
	return .Ok;
}

admission_close :: proc "contextless" (admission: ^Fragment_Admission) -> Admission_Status
{
	if admission == nil || admission.state == .Empty
	{
		return .Invalid_Argument;
	}
	if admission.state != .Ready || admission.count != 0
	{
		return .In_Use;
	}
	generation: u64 = admission.generation;
	admission^ = {generation=generation};
	return .Ok;
}

// frame IDs are strictly increasing, nonzero caller simulation/owner epochs.
// no stepping is performed. a native in-flight prefix blocks reset. pending
// resources remain charged. repeated begin with the same ID cannot refill caps
admission_begin_frame :: proc "contextless" (
	admission: ^Fragment_Admission, frame: u64,
) -> Admission_Status
{
	if admission == nil || admission.state == .Empty || frame == 0
	{
		return .Invalid_Argument;
	}
	if admission.state != .Ready
	{
		return .In_Use;
	}
	if frame <= admission.frame
	{
		return .Out_Of_Order;
	}
	admission.frame = frame;
	admission.used = {};
	return .Ok;
}

// explicit application reconfiguration. cannot hide already consumed work or
// shrink below live reservations. limits are otherwise immutable after binding
admission_set_limits :: proc "contextless" (
	admission: ^Fragment_Admission, limits: Admission_Limits,
) -> Admission_Status
{
	if admission == nil || admission.state == .Empty || limits.pending_cuts == 0 ||
		u64(limits.pending_cuts) > u64(len(admission.slots))
	{
		return .Invalid_Argument;
	}
	if admission.state != .Ready
	{
		return .In_Use;
	}
	if u64(admission.count) > u64(limits.pending_cuts)
	{
		return .Pending_Limit;
	}
	if admission.staged_bytes > limits.staged_bytes
	{
		return .Staged_Bytes_Limit;
	}
	if admission.used.created_bodies > limits.created_bodies
	{
		return .Body_Limit;
	}
	if admission.used.collision_units > limits.collision_units
	{
		return .Collision_Limit;
	}
	if admission.used.commit_work > limits.commit_work
	{
		return .Work_Limit;
	}
	admission.limits = limits;
	return .Ok;
}

// reserve before scheduling/copying a pending cut. staged_bytes is the caller's
// admitted upper bound for that request's simultaneously held job/stage storage.
// use existing layout queries. native retained pools/cache/World overhead are not
// included automatically. this owner does not allocate or measure other owners.
// a failed enqueue does not consume sequence or modify a queue/resource counter
admission_enqueue :: proc "contextless" (
	admission: ^Fragment_Admission, sequence: u64, token: Fracture_Token, staged_bytes: u64,
) -> (Admission_Ticket, Admission_Status)
{
	if admission == nil || admission.state == .Empty || token.generation == 0 || token.revision == 0
	{
		return {}, .Invalid_Argument;
	}
	if admission.state != .Ready
	{
		return {}, .In_Use;
	}
	if sequence <= admission.last_sequence
	{
		return {}, .Out_Of_Order;
	}
	if admission.count == len(admission.slots) || u64(admission.count) >= u64(admission.limits.pending_cuts)
	{
		return {}, .Pending_Limit;
	}
	if staged_bytes > admission.limits.staged_bytes - admission.staged_bytes
	{
		return {}, .Staged_Bytes_Limit;
	}
	tail: int = len(admission.slots) - admission.head;
	index: int;
	if admission.count >= tail
	{
		index = admission.count - tail;
	}
	else
	{
		index = admission.head + admission.count;
	}
	admission.slots[index] = {token=token, sequence=sequence, staged_bytes=staged_bytes, state=.Pending};
	admission.staged_bytes += staged_bytes;
	admission.count += 1;
	admission.last_sequence = sequence;
	return {owner=admission, generation=admission.generation, sequence=sequence, slot=index}, .Ok;
}

// receipt validation only: backing lifetime/address stability belongs to the
// caller. owner address + binding generation + monotonic sequence reject ring
// reuse, rebind and accidental cross-owner receipts without any global scan
admission_ticket_status :: proc "contextless" (
	admission: ^Fragment_Admission, ticket: Admission_Ticket,
) -> Admission_Status
{
	if admission == nil || ticket.owner != admission || admission.state == .Empty ||
		ticket.generation != admission.generation || ticket.slot < 0 || ticket.slot >= len(admission.slots)
	{
		return .Stale;
	}
	slot: Admission_Slot = admission.slots[ticket.slot];
	if slot.state == .Empty || slot.sequence != ticket.sequence
	{
		return .Stale;
	}
	return .Ok;
}

// resize before acquiring more storage, or after releasing storage when shrinking.
// tokens/sequence never change here. a rejected resize leaves all reservations
admission_resize :: proc "contextless" (
	admission: ^Fragment_Admission, ticket: Admission_Ticket, staged_bytes: u64,
) -> Admission_Status
{
	status: Admission_Status = admission_ticket_status(admission, ticket);
	if status != .Ok
	{
		return status;
	}
	if admission.state != .Ready
	{
		return .In_Use;
	}
	slot: ^Admission_Slot = &admission.slots[ticket.slot];
	other_bytes: u64 = admission.staged_bytes - slot.staged_bytes;
	if staged_bytes > admission.limits.staged_bytes - other_bytes
	{
		return .Staged_Bytes_Limit;
	}
	admission.staged_bytes = other_bytes + staged_bytes;
	slot.staged_bytes = staged_bytes;
	return .Ok;
}

// existing immutable asset + complete frozen Split_Plan are trusted producer
// inputs. count collision geometry per participating child, including repeated
// shared hull references: 1 + vertices + faces + face incidences. commit credits
// are body additions + member placements + caller-declared extra native work.
// credits are reproducible work units, not a worst-case bound on contact removal,
// solver pairs, allocation latency or time. extra_work must cover application
// policy work not represented by these counts. actual phase costs need separate measurement
admission_split_cost :: proc "contextless" (
	asset: ^Asset, plan: Split_Plan, workspace: Split_Plan_Workspace, extra_work: u64 = 0,
) -> (Admission_Cost, Admission_Status)
{
	if asset == nil || asset.state != .Ready || plan.piece_count <= 0 || plan.member_count <= 0 ||
		int(plan.member_count) > len(workspace.members) || int(plan.piece_count) > len(workspace.pieces)
	{
		return {}, .Invalid_Argument;
	}
	cost: Admission_Cost = {created_bodies=u64(plan.piece_count)};
	base_work: u64 = u64(plan.member_count) + cost.created_bodies;
	if extra_work > max(u64) - base_work
	{
		return {}, .Overflow;
	}
	cost.commit_work = base_work + extra_work;
	for member in workspace.members[:int(plan.member_count)]
	{
		if member < 0 || int(member) >= len(asset.chunks)
		{
			return {}, .Invalid_Argument;
		}
		chunk: Chunk = asset.chunks[int(member)];
		hull: ^simulation.Convex_Hull = &asset.shape_slots[int(chunk.shape_slot)].hull;
		units: u64 = 1 + u64(hull.point_count) + u64(hull.face_start_indices.length) + u64(hull.face_vertex_indices.length);
		if units > max(u64) - cost.collision_units
		{
			return {}, .Overflow;
		}
		cost.collision_units += units;
	}
	return cost, .Ok;
}

// call immediately before exactly one complete commit through an existing owner.
// on any deferral this is read-only: no damage, cooking, import, World mutation or
// partial debit. on success all credits are charged, even if native commit fails.
// retrying a failed attempt therefore cannot evade per-frame work/body caps
admission_start :: proc "contextless" (
	admission: ^Fragment_Admission, ticket: Admission_Ticket, current: Fracture_Token, cost: Admission_Cost,
) -> Admission_Status
{
	status: Admission_Status = admission_ticket_status(admission, ticket);
	if status != .Ok
	{
		return status;
	}
	if admission.state == .Faulted
	{
		return .Faulted;
	}
	if admission.state != .Ready
	{
		return .In_Use;
	}
	if ticket.slot != admission.head
	{
		return .Out_Of_Order;
	}
	if fracture_token_matches(admission.slots[ticket.slot].token, current) == .Missing
	{
		return .Stale;
	}
	if admission.frame == 0 || cost.created_bodies == 0 || cost.collision_units == 0 || cost.commit_work == 0
	{
		return .Invalid_Argument;
	}
	if cost.created_bodies > admission.limits.created_bodies - admission.used.created_bodies
	{
		return .Body_Limit;
	}
	if cost.collision_units > admission.limits.collision_units - admission.used.collision_units
	{
		return .Collision_Limit;
	}
	if cost.commit_work > admission.limits.commit_work - admission.used.commit_work
	{
		return .Work_Limit;
	}
	admission.used.created_bodies += cost.created_bodies;
	admission.used.collision_units += cost.collision_units;
	admission.used.commit_work += cost.commit_work;
	admission.slots[ticket.slot].state = .Executing;
	admission.state = .Executing;
	return .Ok;
}

// internal FIFO transition with established head/state, shared by finish/cancel.
// O(1) head advance. no modulo division or traversal of untouched pending work
admission_pop :: proc "contextless" (admission: ^Fragment_Admission)
{
	admission.staged_bytes -= admission.slots[admission.head].staged_bytes;
	admission.slots[admission.head] = {};
	admission.head += 1;
	if admission.head == len(admission.slots)
	{
		admission.head = 0;
	}
	admission.count -= 1;
	admission.state = .Ready;
}

admission_finish :: proc "contextless" (
	admission: ^Fragment_Admission, ticket: Admission_Ticket, outcome: Admission_Outcome,
) -> Admission_Status
{
	status: Admission_Status = admission_ticket_status(admission, ticket);
	if status != .Ok
	{
		return status;
	}
	if admission.state != .Executing || ticket.slot != admission.head
	{
		return .In_Use;
	}
	switch outcome
	{
		case .Published, .Cancelled:
			admission_pop(admission);
		case .Retry:
			admission.slots[admission.head].state = .Pending;
			admission.state = .Ready;
		case .Faulted:
			admission.state = .Faulted;
			return .Faulted;
	}
	return .Ok;
}

// cancel a pending head only, after disposing its job/stage owners. a stale
// application token is allowed: cancellation touches no application/World data
admission_cancel :: proc "contextless" (
	admission: ^Fragment_Admission, ticket: Admission_Ticket,
) -> Admission_Status
{
	status: Admission_Status = admission_ticket_status(admission, ticket);
	if status != .Ok
	{
		return status;
	}
	if admission.state != .Ready
	{
		return .In_Use;
	}
	if ticket.slot != admission.head
	{
		return .Out_Of_Order;
	}
	admission_pop(admission);
	return .Ok;
}

Admission_Commit_Result :: struct
{
	status: Admission_Status,
	commit: Commit_Result,
}

// authored split bridge. the existing commit remains the sole mutation owner.
// jobs/runtime cuts/revisions use start -> their existing commit -> finish so
// their extra ownership/token checks are never bypassed by this bridge.
// deferred stage/plan views remain live. before World stepping, discard registered
// staging, keep cooking/plan owners as appropriate, then recapture/replan from the
// existing partition. never replay damage. refresh native epochs before a retry
admission_commit_split :: proc (
	admission: ^Fragment_Admission, ticket: Admission_Ticket, current: Fracture_Token,
	world: ^physics.World, mapping: ^Body_Map, instances: []Instance,
	plan: Split_Plan, workspace: Split_Plan_Workspace, stage: ^Shape_Stage,
	transaction: ^Replacement_Transaction, output: ^Replacement_Output,
	extra_work: u64 = 0, external_policy: External_Constraint_Policy = .Reject_Connected,
) -> Admission_Commit_Result
{
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return {status=.Invalid_Argument};
	}
	if stage == nil || stage.state != .Ready || stage.cache == nil || transaction == nil
	{
		return {status=.Invalid_Argument};
	}
	if transaction.state != .Empty
	{
		return {status=.In_Use};
	}
	cost: Admission_Cost;
	status: Admission_Status;
	cost, status = admission_split_cost(stage.cache.asset, plan, workspace, extra_work);
	if status != .Ok
	{
		return {status=status};
	}
	status = admission_start(admission, ticket, current, cost);
	if status != .Ok
	{
		return {status=status};
	}
	result: Commit_Result = replacement_commit(world, mapping, instances, plan, workspace,
		stage, transaction, output, external_policy);
	if result.status == .Ok
	{
		_ = admission_finish(admission, ticket, .Published);
		return {status=.Ok, commit=result};
	}
	if transaction.state == .Faulted
	{
		_ = admission_finish(admission, ticket, .Faulted);
		return {status=.Faulted, commit=result};
	}
	if transaction.state == .Rolling_Back
	{
		// keep Executing and its byte reservation. complete replacement_cleanup
		// before calling finish(retry/Cancelled). no next frame/commit yet
		return {status=.Cleanup_Pending, commit=result};
	}
	_ = admission_finish(admission, ticket, .Retry);
	return {status=.Commit_Failed, commit=result};
}
