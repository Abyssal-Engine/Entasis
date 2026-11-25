// optional owner-phase contact input. no registration, World mutation or impulse application
package destruction

import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Persistent_Contact_Policy :: enum u8
{
	Begin_Only,
	Begin_And_Persist,
}

Contact_Damage_Availability :: enum u8
{
	Eligible,
	Ended,
	Sustained,
	Solver_Unavailable,
	User_ID_Unavailable,
	Invalid_Solver_Data,
}

Contact_Damage_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Snapshot_Pending,
	Tracker_Changed,
	Read_Failed,
	Step_Exhausted,
	Work_Remaining,
	Capacity_Missing,
	Law_Rejected,
	Invalid_Law_Output,
	Invalid_Solver_Data,
	Queue_Rejected,
}

Contact_Damage_Law_Status :: enum u8
{
	Skip,
	Emit,
	Capacity_Missing,
	Rejected,
}

// count is written commands for Emit, required capacity for Capacity_Missing,
// and zero for Skip/Rejected. an Emit must have at least one command
Contact_Damage_Law_Result :: struct
{
	status: Contact_Damage_Law_Status,
	count: int,
}

// borrowed for the law call only. identity is (adapter lifetime, step_index,
// event_index), not a persistent constraint/body handle or contact feature ID.
// event ordinals apply only within this snapshot. native discovery order can vary.
// event exposes exact per-point normal_impulse for its representative constraint,
// availability flags and caller IDs. a root pair can own several constraints.
// in SI-scaled worlds normal impulse has kg*m/s units. it is accumulated solver
// state, not energy, an all-substep impulse total, or proof of a newly solved hit.
// sleeping pairs can retain it. Begin is tracker lifetime, not impact detection
Contact_Damage_Sample :: struct
{
	step_index: u64,
	event_index: int,
	event: ^physics.Contact_Event,
}

// pure owner-phase gameplay law: read sample and caller data, write only output.
// no World/queue/adapter mutation, allocations, reentry or retained sample pointer.
// map only user IDs whose availability flags are set. the law chooses target
// instances/bonds and calibrated damage, including any persistent-contact model.
// it may distribute to both sides/multiple bonds. retry after capacity/rejection
// may evaluate again. retry after Emit never does. sequence is stamped by adapter.
// multiple commands to the same bond are additive. the law owns that distribution
Contact_Damage_Law :: #type proc "contextless" (
	user: rawptr, sample: Contact_Damage_Sample, output: []Damage_Command,
) -> Contact_Damage_Law_Result;

Contact_Damage_State :: enum u8
{
	Unbound,
	Idle,
	Snapshot,
	Pending_Commands,
}

// caller-owned, stable and noncopyable while bound. own the tracker exclusively:
// do not drain/discard/clear/unbind/rebind it outside this adapter. existing tracker
// setup/capacity growth remain explicit. an idle adapter can be dropped/rebound.
// a pending one must first finish or explicitly cancel its snapshot. finish or cancel each captured snapshot
// before the next step/structural mutation. keep snapshots, scratch, queue/slots,
// user context, tracker/user table and World lifetimes stable and disjoint.
// the command ring may be applied/discarded between emit retries. do not rebind it.
// no allocation here. cold tracker initialization/growth remains the caller's work
Contact_Damage_Adapter :: struct
{
	tracker: ^physics.Contact_Tracker,
	queue: ^Damage_Queue,
	law: Contact_Damage_Law,
	user: rawptr,
	commands: []Damage_Command,
	events: []physics.Contact_Event,
	step_index: u64,
	event_index, pending_count: int,
	policy: Persistent_Contact_Policy,
	state: Contact_Damage_State,
}

Contact_Damage_Result :: struct
{
	status: Contact_Damage_Status,
	read_status: physics.Status,
	queue_status: Damage_Status,
	step_index: u64,
	events_required, commands_required: int,
	processed, enqueued: int,
	ended, sustained, solver_unavailable, user_unavailable, law_skipped: int,
}

// scratch must fit one atomic queue batch. replacing scratch preserves an already
// evaluated pending batch. new backing may overlap old scratch (copy is memmove),
// but may never overlap the queue ring. no implicit growth or capacity fallback
contact_damage_set_workspace :: proc "contextless" (
	adapter: ^Contact_Damage_Adapter, commands: []Damage_Command,
) -> Contact_Damage_Status
{
	if adapter == nil || adapter.state == .Unbound
	{
		return .Invalid_Argument;
	}
	if len(commands) > len(adapter.queue.commands) || len(commands) < adapter.pending_count
	{
		return .Capacity_Missing;
	}
	if len(commands) > 0
	{
		source: uintptr = uintptr(raw_data(commands));
		destination: uintptr = uintptr(raw_data(adapter.queue.commands));
		if (source >= destination && source - destination < uintptr(len(adapter.queue.commands) * size_of(Damage_Command))) ||
			(destination > source && destination - source < uintptr(len(commands) * size_of(Damage_Command)))
		{
			return .Invalid_Argument;
		}
	}
	copy(commands[:adapter.pending_count], adapter.commands[:adapter.pending_count]);
	adapter.commands = commands;
	return .Ok;
}

// bind after the tracker is initialized/bound and the queue is bound. a zero
// workspace is allowed for a skip-only law or to discover its required capacity.
// opt-in only: no tracker exists, scans run or hooks execute unless called
contact_damage_bind :: proc "contextless" (
	tracker: ^physics.Contact_Tracker, queue: ^Damage_Queue,
	commands: []Damage_Command, law: Contact_Damage_Law, user: rawptr = nil,
	policy: Persistent_Contact_Policy = .Begin_Only,
) -> (Contact_Damage_Adapter, Contact_Damage_Status)
{
	if tracker == nil || queue == nil || law == nil || tracker.simulation == nil ||
		len(queue.instances) == 0 || (policy != .Begin_Only && policy != .Begin_And_Persist)
	{
		return {}, .Invalid_Argument;
	}
	adapter: Contact_Damage_Adapter = {
		tracker=tracker, queue=queue, law=law, user=user, policy=policy,
		step_index=tracker.last_step_index, state=.Idle,
	};
	status: Contact_Damage_Status = contact_damage_set_workspace(&adapter, commands);
	if status != .Ok
	{
		return {}, status;
	}
	return adapter, .Ok;
}

// capture only after a successful completed step, before mutation/next stepping.
// native drain owns the step stamp and rejects repeated or missed drains. failure
// leaves this adapter idle. Capacity_Missing can retry unchanged native history.
// successful drain owns the output slice until emitted or explicitly discarded
contact_damage_capture :: proc "contextless" (
	adapter: ^Contact_Damage_Adapter, events: []physics.Contact_Event,
) -> Contact_Damage_Result
{
	if adapter == nil || adapter.state == .Unbound
	{
		return {status=.Invalid_Argument};
	}
	if adapter.state != .Idle
	{
		return {status=.Snapshot_Pending, step_index=adapter.step_index};
	}
	if adapter.tracker.last_step_index != adapter.step_index
	{
		return {status=.Tracker_Changed, step_index=adapter.step_index};
	}
	if adapter.step_index == max(u64)
	{
		return {status=.Step_Exhausted, step_index=adapter.step_index};
	}
	written, required: int;
	status: physics.Status;
	written, required, status = physics.contact_events_drain(adapter.tracker, events);
	if status != .Ok
	{
		return {status=.Read_Failed, read_status=status, events_required=required, step_index=adapter.step_index};
	}
	adapter.step_index = adapter.tracker.last_step_index;
	adapter.events = events[:written];
	adapter.event_index = 0;
	adapter.pending_count = 0;
	if written > 0
	{
		adapter.state = .Snapshot;
	}
	return {events_required=written, step_index=adapter.step_index};
}

// check availability before touching optional data. native solver state can be
// numerically invalid even when an accessor exists: report it, never clamp it or
// turn it into a fabricated impact. no energy or timestep scaling occurs here
contact_damage_availability :: proc "contextless" (
	event: ^physics.Contact_Event, policy: Persistent_Contact_Policy,
) -> Contact_Damage_Availability
{
	if event.kind == .End
	{
		return .Ended;
	}
	if event.kind == .Persist && policy == .Begin_Only
	{
		return .Sustained;
	}
	if .Solver_Data_Available not_in event.flags
	{
		return .Solver_Unavailable;
	}
	if .User_A_Available not_in event.flags && .User_B_Available not_in event.flags
	{
		return .User_ID_Unavailable;
	}
	count: int = int(event.contact_data.contact_count);
	if count < 1 || count > physics.MAXIMUM_SOLVER_CONTACT_COUNT
	{
		return .Invalid_Solver_Data;
	}
	for index: int = 0; index < count; index += 1
	{
		impulse: f32 = event.contact_data.contacts[index].normal_impulse;
		if impulse < 0 || simulation.constraint_finite(impulse) == .Missing
		{
			return .Invalid_Solver_Data;
		}
	}
	return .Eligible;
}

// bounded event-prefix processing. the law cost is caller-bounded. maximum_events
// is not a CPU instruction budget. every accepted Emit is retained until the
// complete batch enqueues or is explicitly discarded. queue failures do not run
// the law again and do not advance that event. earlier enqueues remain committed.
// no body velocity, World or instance health is modified here. apply the existing
// Damage_Queue separately, then connectivity/planning/staging/commit as required
contact_damage_emit :: proc "contextless" (
	adapter: ^Contact_Damage_Adapter, maximum_events: int,
) -> Contact_Damage_Result
{
	if adapter == nil || adapter.state == .Unbound || maximum_events < 0
	{
		return {status=.Invalid_Argument};
	}
	result: Contact_Damage_Result = {step_index=adapter.step_index};
	for adapter.event_index < len(adapter.events) && result.processed < maximum_events
	{
		if adapter.state != .Pending_Commands
		{
			event: ^physics.Contact_Event = &adapter.events[adapter.event_index];
			availability: Contact_Damage_Availability = contact_damage_availability(event, adapter.policy);
			switch availability
			{
				case .Ended: result.ended += 1;
				case .Sustained: result.sustained += 1;
				case .Solver_Unavailable: result.solver_unavailable += 1;
				case .User_ID_Unavailable: result.user_unavailable += 1;
				case .Invalid_Solver_Data:
					result.status = .Invalid_Solver_Data;
					return result;
				case .Eligible:
					law_result: Contact_Damage_Law_Result = adapter.law(adapter.user, {
						step_index=adapter.step_index, event_index=adapter.event_index, event=event,
					}, adapter.commands);
					switch law_result.status
					{
						case .Emit:
							if law_result.count <= 0 || law_result.count > len(adapter.commands)
							{
								result.status = .Invalid_Law_Output;
								return result;
							}
							adapter.pending_count = law_result.count;
							for index: int = 0; index < law_result.count; index += 1
							{
								adapter.commands[index].sequence = adapter.step_index;
							}
							adapter.state = .Pending_Commands;
						case .Skip, .Rejected:
							if law_result.count != 0
							{
								result.status = .Invalid_Law_Output;
								return result;
							}
							if law_result.status == .Rejected
							{
								result.status = .Law_Rejected;
								return result;
							}
							result.law_skipped += 1;
						case .Capacity_Missing:
							if law_result.count <= len(adapter.commands)
							{
								result.status = .Invalid_Law_Output;
								return result;
							}
							result.status = .Capacity_Missing;
							result.commands_required = law_result.count;
							return result;
						case:
							result.status = .Invalid_Law_Output;
							return result;
					}
			}
		}
		if adapter.state == .Pending_Commands
		{
			result.queue_status = damage_enqueue(adapter.queue, adapter.commands[:adapter.pending_count]);
			if result.queue_status != .Ok
			{
				result.status = .Queue_Rejected;
				result.commands_required = adapter.pending_count;
				return result;
			}
			result.enqueued += adapter.pending_count;
			adapter.pending_count = 0;
			adapter.state = .Snapshot;
		}
		adapter.event_index += 1;
		result.processed += 1;
	}
	if adapter.event_index < len(adapter.events)
	{
		result.status = .Work_Remaining;
	}
	else
	{
		adapter.events = nil;
		adapter.event_index = 0;
		adapter.state = .Idle;
	}
	return result;
}

// cancel an unconsumed event prefix, including its pending commands. already
// enqueued commands are not undone. use damage_discard explicitly for those.
// after the whole snapshot is consumed/cancelled its storage may be reused
contact_damage_discard :: proc "contextless" (
	adapter: ^Contact_Damage_Adapter, count: int,
) -> Contact_Damage_Status
{
	if adapter == nil || adapter.state == .Unbound || count < 0 || count > len(adapter.events) - adapter.event_index
	{
		return .Invalid_Argument;
	}
	if count == 0
	{
		return .Ok;
	}
	adapter.pending_count = 0;
	adapter.event_index += count;
	adapter.state = .Snapshot;
	if adapter.event_index == len(adapter.events)
	{
		adapter.events = nil;
		adapter.event_index = 0;
		adapter.state = .Idle;
	}
	return .Ok;
}
