package destruction_benchmark

@(require)
import cooking "entasis:cooking"
@(require)
import destruction "entasis:destruction"
@(require)
import physics "entasis:physics"


when DESTRUCTION_API == "session"
{

	Batch_Native :: struct
	{
		session: destruction.Session,
	}

	batch_native_init :: proc (work: ^Batch_Work, passes: int) -> physics.Status
	{
		session: ^destruction.Session = &work.native.session;
		if destruction.session_init(session, {world=&work.world, dispatcher=&work.dispatcher,
			worker_count=work.workers, allocator=work.allocator, jobs_per_worker=FIXED_GROUPS,
			bytes_per_worker=FIXED_GROUPS << 21}) != .Ok ||
			destruction.session_reserve(session, FIXED_GROUPS * 3 * passes, FIXED_GROUPS, FIXED_GROUPS * 3) != .Ok
		{
			return .Capacity_Missing;
		}
		return .Ok;
	}

	batch_native_reset :: proc (work: ^Batch_Work) -> physics.Status
	{
		for &hull, index in work.hulls
		{
			status: destruction.Session_Status;
			work.tokens[index], status = destruction.session_register(&work.native.session,
				{geometry=&hull, body=work.parents[index], ownership=.Borrowed,
				material=physics.material_default(), application=u64(index)});
			if status != .Ok
			{
				return .Invalid_Description;
			}
		}
		return .Ok;
	}

	batch_native_admit :: proc (work: ^Batch_Work) -> physics.Status
	{
		for token, index in work.tokens
		{
			sequence: u64;
			status: destruction.Session_Status;
			sequence, status = destruction.session_submit_cut(&work.native.session, token,
				BATCH_PLANE, u64(index + 1), BATCH_LIMITS);
			if status != .Ok || sequence != work.sequence + u64(index + 1)
			{
				return .Invalid_Description;
			}
		}
		return .Ok;
	}

	batch_native_execute :: proc (work: ^Batch_Work, execution: Batch_Execution) -> physics.Status
	{
		status: destruction.Session_Status = destruction.session_execute(&work.native.session,
			.Caller if execution == .Caller else .Mailbox);
		return .Ok if status == .Ok else .Invalid_Description;
	}

	batch_native_commit :: proc (work: ^Batch_Work) -> physics.Status
	{
		count: int;
		status: destruction.Session_Status;
		count, status = destruction.session_commit(&work.native.session, FIXED_GROUPS);
		changes: []destruction.Session_Change = destruction.session_changes(&work.native.session);
		// retain the successful publication prefix even when a later commit fails
		for change, index in changes
		{
			if index < FIXED_GROUPS && change.parent == work.tokens[index] &&
				change.publication.state == .Ready && change.cut_status == .Ok
			{
				work.parents[index] = physics.body_handle_invalid();
			}
		}
		if status != .Ok || count != FIXED_GROUPS || len(changes) != FIXED_GROUPS
		{
			return .Invalid_Description;
		}
		for change, index in changes
		{
			if change.sequence != work.sequence + u64(index + 1) || change.parent != work.tokens[index] ||
				change.publication.state != .Ready || change.cut_status != .Ok || len(change.children) != 2 ||
				change.output.event_count != 1 || change.output.fragment_count != 2
			{
				return .Invalid_Description;
			}
			for token, side in change.children
			{
				work.child_tokens[index][side] = token;
				work.children[index][side], status = destruction.session_body(&work.native.session, token);
				if status != .Ok
				{
					return .Invalid_Description;
				}
			}
		}
		work.sequence += FIXED_GROUPS;
		return .Ok;
	}

	batch_native_hull :: proc (work: ^Batch_Work, index, side: int) -> ^cooking.Cooked_Hull
	{
		geometry: destruction.Session_Geometry;
		geometry, _ = destruction.session_geometry(&work.native.session, work.child_tokens[index][side]);
		return geometry.hull;
	}

	batch_native_retire :: proc (work: ^Batch_Work) -> physics.Status
	{
		if destruction.session_acknowledge_changes(&work.native.session) != .Ok
		{
			return .Shape_In_Use;
		}
		for tokens, index in work.child_tokens
		{
			for token in tokens
			{
				if destruction.session_unregister(&work.native.session, token) != .Ok
				{
					return .Shape_In_Use;
				}
			}
			if physics.shape_remove(&work.world, work.shapes[index]) != .Ok
			{
				return .Shape_In_Use;
			}
			work.shapes[index] = physics.shape_handle_invalid();
		}
		return .Ok;
	}

	batch_native_destroy :: proc (work: ^Batch_Work) -> physics.Status
	{
		return .Ok if destruction.session_destroy(&work.native.session) == .Ok else .Shape_In_Use;
	}
}
