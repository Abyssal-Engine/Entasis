package fracture_jobs_boundary_tests

import "base:runtime"
import "core:mem"
import "core:testing"
import "core:thread"
import entasis_c "entasis:bindings/c"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

job_source_open :: proc (owner: ^entasis_c.Entasis_Destruction_Context, asset: ^entasis_c.Entasis_Destruction_Asset) -> entasis_c.Entasis_Status
{
	description: entasis_c.Entasis_Destruction_Context_Description;
	_ = entasis_c.abi_destruction_context_description_init(&description);
	status: entasis_c.Entasis_Status = entasis_c.abi_destruction_context_create(&description, owner, nil);
	if status != 0
	{
		return status;
	}
	limits: entasis_c.Entasis_Destruction_Decode_Limits = {chunks=256, bonds=512, shape_slots=256,
		record_bytes=1048576, live_span_bytes=16777216, work=20000000, hull_points=1024,
		hull_faces=1024, hull_indices=4096, hull_record_bytes=1048576, hull_live_span_bytes=4194304, hull_work=10000000};
	bytes: string = #load("destruction_fixture.entd");
	consumed: u64;
	return entasis_c.abi_destruction_asset_load(owner, 0, ([^]u8)(raw_data(bytes)), u64(len(bytes)), &limits, asset, &consumed, nil);
}

job_source_close :: proc (t: ^testing.T, owner: ^entasis_c.Entasis_Destruction_Context, asset: ^entasis_c.Entasis_Destruction_Asset)
{
	testing.expect_value(t, entasis_c.abi_destruction_asset_destroy(owner, asset, nil), entasis_c.Entasis_Status(0));
	testing.expect_value(t, entasis_c.abi_destruction_context_destroy(owner, nil), entasis_c.Entasis_Status(0));
}

job_request :: proc "contextless" (sequence: u64) -> entasis_c.Entasis_Fracture_Request
{
	request: entasis_c.Entasis_Fracture_Request;
	_ = entasis_c.abi_fracture_request_init(&request);
	request.token = {object=0xfedcba9876543210, generation=65539, revision=65537};
	request.sequence = sequence;
	request.plane_id = 0x1234567812345678;
	request.mass = 8;
	return request;
}

job_expect_outcome :: proc (t: ^testing.T, worker: ^entasis_c.Entasis_Fracture_Worker, job: entasis_c.Entasis_Fracture_Job,
	expected: cooking.Cut_Outcome, rejection: cooking.Cooked_Cut_Rejection_Reason = .None)
{
	outcome: entasis_c.Entasis_Cut_Outcome = max(u32);
	reason: entasis_c.Entasis_Cooked_Cut_Rejection_Reason = max(u32);
	testing.expect_value(t, entasis_c.abi_fracture_job_get_outcome(worker, job, &outcome, &reason, nil), entasis_c.Entasis_Status(0));
	testing.expect_value(t, outcome, u32(expected));
	testing.expect_value(t, reason, u32(rejection));
}

@(test)
fracture_c_matches_independently_executed_native_jobs :: proc (t: ^testing.T)
{
	owner: entasis_c.Entasis_Destruction_Context;
	asset: entasis_c.Entasis_Destruction_Asset;
	if !testing.expect_value(t, job_source_open(&owner, &asset), entasis_c.Entasis_Status(0))
	{
		return;
	}
	defer job_source_close(t, &owner, &asset);
	worker: entasis_c.Entasis_Fracture_Worker;
	description: entasis_c.Entasis_Fracture_Worker_Description;
	_ = entasis_c.abi_fracture_worker_description_init(&description);
	testing.expect_value(t, entasis_c.abi_fracture_worker_create(&description, &worker, nil), entasis_c.Entasis_Status(0));
	defer testing.expect_value(t, entasis_c.abi_fracture_worker_destroy(&worker, nil), entasis_c.Entasis_Status(0));
	direct_worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&direct_worker, context.allocator, 1, 16777216, 128), physics.Status.Ok);
	defer testing.expect_value(t, destruction.fracture_worker_destroy(&direct_worker), physics.Status.Ok);
	source: ^cooking.Cooked_Hull = &entasis_c.abi_destruction_context_get(&owner).assets[0].bundle.hulls[0];
	normals: [6]physics.Vector3 = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 1, 1}, {-2, 1, 0.5}, {0.25, -0.3, 1}};
	sequence: u64 = 0;
	for normal in normals
	{
		for offset in ([3]f64{-0.3, 0, 0.3})
		{
			sequence += 1;
			request: entasis_c.Entasis_Fracture_Request = job_request(sequence);
			request.normal = {normal.x, normal.y, normal.z};
			request.offset = offset;
			job: entasis_c.Entasis_Fracture_Job;
			testing.expect_value(t, entasis_c.abi_fracture_job_submit(&worker, &owner, asset, 0, &request, &job, nil), entasis_c.Entasis_Status(0));
			direct: destruction.Fracture_Job;
			limits: destruction.Fracture_Limits = {points=1024, faces=1024, indices=8192, cut_depth=16, fragments=2,
				output_bytes=8388608, working_bytes=16777216};
			direct_request: destruction.Fracture_Request = {token={object=request.token.object, generation=request.token.generation,
				revision=request.token.revision}, sequence=sequence, plane_id=request.plane_id, mass=8, plane={normal=normal, offset=offset}};
			testing.expect_value(t, destruction.fracture_job_prepare(&direct_worker, &direct, source, direct_request, limits), .Ok);
			native_status: destruction.Fracture_Job_Status;
			operations, direct_operations: u32;
			native_status, direct_operations = destruction.fracture_job_advance(&direct, 4);
			testing.expect_value(t, native_status, .Ok);
			testing.expect_value(t, entasis_c.abi_fracture_job_advance(&worker, job, 4, &operations, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, operations, direct_operations);
			event: entasis_c.Entasis_Fracture_Completion;
			testing.expect_value(t, entasis_c.abi_fracture_collect_next(&worker, &request.token, &event, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, event.state, u32(direct.state));
			testing.expect_value(t, event.front_mass, direct.result.front.mass);
			testing.expect_value(t, event.back_mass, direct.result.back.mass);
			testing.expect_value(t, event.front_volume, direct.result.front.volume);
			testing.expect_value(t, event.back_volume, direct.result.back.volume);
			testing.expect(t, abs(event.front_volume + event.back_volume - 8) < 1e-5);
			job_expect_outcome(t, &worker, job, .Complete);
			for half, index in ([2]^cooking.Cooked_Hull{&direct.result.front.cooked, &direct.result.back.cooked})
			{
				a, b: [4096]u8;
				required: u64;
				count: int;
				status: physics.Status;
				testing.expect_value(t, entasis_c.abi_fracture_job_encode_half(&worker, job, u32(index), raw_data(a[:]), u64(len(a)), &required, nil), entasis_c.Entasis_Status(0));
				count, status = cooking.prepared_hull_encode(half, b[:]);
				testing.expect_value(t, status, .Ok);
				testing.expect_value(t, u64(count), required);
				testing.expect_value(t, a, b);
			}
			if sequence == 1
			{
				testing.expect_value(t, entasis_c.abi_fracture_job_cancel(&worker, job, nil), entasis_c.Entasis_Status(0));
				job_expect_outcome(t, &worker, job, .Complete);
			}
			testing.expect_value(t, entasis_c.abi_fracture_job_release(&worker, &job, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, destruction.fracture_job_release(&direct), .Ok);
		}
	}
}

Job_Allocation_Probe :: struct
{
	requests, fail_at, live: int,
}

@(private)
job_probe_allocate :: proc "c" (user: rawptr, size, alignment: u64) -> rawptr
{
	context = runtime.default_context();
	probe: ^Job_Allocation_Probe = (^Job_Allocation_Probe)(user);
	probe.requests += 1;
	if probe.requests == probe.fail_at
	{
		return nil;
	}
	result, status := mem.alloc(int(size), int(alignment), runtime.heap_allocator());
	if status != nil
	{
		return nil;
	}
	probe.live += 1;
	return result;
}

@(private)
job_probe_deallocate :: proc "c" (user, allocation: rawptr, _: u64, _: u64)
{
	context = runtime.default_context();
	probe: ^Job_Allocation_Probe = (^Job_Allocation_Probe)(user);
	mem.free(allocation, runtime.heap_allocator());
	probe.live -= 1;
}

Job_Outcome_Case :: enum
{
	Allocation_Refusal,
	Stale_Pending,
	Stale_Ready,
	No_Cut,
	Numerical_Refusal,
	Unclassified,
	Cancelled,
	Reused,
}

@(test)
fracture_c_stale_no_cut_and_generation_exhaustion :: proc (t: ^testing.T)
{
	owner: entasis_c.Entasis_Destruction_Context;
	asset: entasis_c.Entasis_Destruction_Asset;
	testing.expect_value(t, job_source_open(&owner, &asset), entasis_c.Entasis_Status(0));
	defer job_source_close(t, &owner, &asset);
	worker: entasis_c.Entasis_Fracture_Worker;
	description: entasis_c.Entasis_Fracture_Worker_Description;
	probe: Job_Allocation_Probe;
	_ = entasis_c.abi_fracture_worker_description_init(&description);
	description.allocator = {struct_size=u32(size_of(entasis_c.Entasis_Allocator)), struct_version=entasis_c.ENTASIS_STRUCT_VERSION,
		user_context=&probe, allocate=job_probe_allocate, deallocate=job_probe_deallocate};
	testing.expect_value(t, entasis_c.abi_fracture_worker_create(&description, &worker, nil), entasis_c.Entasis_Status(0));
	defer if worker.opaque != nil
	{
		testing.expect_value(t, entasis_c.abi_fracture_worker_destroy(&worker, nil), entasis_c.Entasis_Status(0));
	}
	last: entasis_c.Entasis_Fracture_Job;
	for case_kind in Job_Outcome_Case
	{
		job: entasis_c.Entasis_Fracture_Job;
		sequence: u64 = u64(case_kind) + 1;
		request: entasis_c.Entasis_Fracture_Request = job_request(sequence);
		expected: destruction.Fracture_Job_State = .Failed;
		expected_cook: physics.Status = .Ok;
		expected_rejection: cooking.Cooked_Cut_Rejection_Reason;
		expected_outcome: cooking.Cut_Outcome = .Failed;
		switch case_kind
		{
		case .Allocation_Refusal:
			expected_cook = .Capacity_Missing;
		case .Stale_Pending, .Stale_Ready:
			expected = .Stale;
		case .No_Cut:
			request.offset = 3;
			expected, expected_outcome = .No_Cut, .No_Cut;
		case .Numerical_Refusal:
			request.offset = 1.0 - 1.0/256 + 1.0/16777216;
			expected_cook = .Invalid_Description;
			expected_rejection, expected_outcome = .Center_Not_Representable, .Numerical_Refusal;
		case .Unclassified:
			request.mass = 1e-40;
			expected_cook = .Invalid_Description;
		case .Cancelled:
			expected = .Cancelled;
		case .Reused:
			expected, expected_outcome = .Ready, .Complete;
		}
		testing.expect_value(t, entasis_c.abi_fracture_job_submit(&worker, &owner, asset, 0, &request, &job, nil), entasis_c.Entasis_Status(0));
		outcome: entasis_c.Entasis_Cut_Outcome = 99;
		reason: entasis_c.Entasis_Cooked_Cut_Rejection_Reason = 77;
		if case_kind == .Allocation_Refusal
		{
			testing.expect_value(t, entasis_c.abi_fracture_job_get_outcome(&worker, job, &outcome, &reason, nil),
				entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
			testing.expect_value(t, outcome, u32(99));
			testing.expect_value(t, reason, u32(77));
			probe.fail_at = probe.requests + 1;
		}
		if case_kind == .Cancelled
		{
			testing.expect_value(t, entasis_c.abi_fracture_job_cancel(&worker, job, nil), entasis_c.Entasis_Status(0));
		}
		else if case_kind != .Stale_Pending
		{
			operations: u32;
			expected_status: physics.Status = .Invalid_Description if expected == .Failed else .Ok;
			testing.expect_value(t, entasis_c.abi_fracture_job_advance(&worker, job, 4, &operations, nil), entasis_c.Entasis_Status(expected_status));
		}
		probe.fail_at = 0;
		if expected == .Stale
		{
			request.token.revision += 1;
		}
		event: entasis_c.Entasis_Fracture_Completion;
		testing.expect_value(t, entasis_c.abi_fracture_collect_next(&worker, &request.token, &event, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, event.state, u32(expected));
		testing.expect_value(t, event.cook_status, u32(expected_cook));
		job_expect_outcome(t, &worker, job, expected_outcome, expected_rejection);
		if case_kind == .Reused
		{
			testing.expect_value(t, entasis_c.abi_fracture_job_get_outcome(&worker, job, nil, &reason, nil),
				entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
			testing.expect_value(t, entasis_c.abi_fracture_job_get_outcome(&worker, job, &outcome, nil, nil),
				entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
			testing.expect_value(t, outcome, u32(99));
			testing.expect_value(t, reason, u32(77));
		}
		else
		{
			testing.expect_value(t, entasis_c.abi_fracture_worker_get(&worker).native.job_count, 0);
			bytes: [400]u8;
			required: u64 = 987;
			testing.expect(t, entasis_c.abi_fracture_job_encode_half(&worker, job, 0, raw_data(bytes[:]), 400, &required, nil) != 0);
			testing.expect_value(t, required, u64(987));
		}
		last = job;
		testing.expect_value(t, entasis_c.abi_fracture_job_release(&worker, &job, nil), entasis_c.Entasis_Status(0));
		testing.expect(t, entasis_c.abi_fracture_job_cancel(&worker, last, nil) != 0);
		testing.expect_value(t, entasis_c.abi_fracture_job_get_outcome(&worker, last, &outcome, &reason, nil),
			entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		testing.expect_value(t, outcome, u32(99));
		testing.expect_value(t, reason, u32(77));
	}
	resource: ^entasis_c.abi_fracture_worker_resource = entasis_c.abi_fracture_worker_get(&worker);
	resource.serial = max(u64);
	request: entasis_c.Entasis_Fracture_Request = job_request(u64(Job_Outcome_Case.Reused) + 2);
	job: entasis_c.Entasis_Fracture_Job;
	testing.expect_value(t, entasis_c.abi_fracture_job_submit(&worker, &owner, asset, 0, &request, &job, nil), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
	testing.expect_value(t, resource.live, 0);
	testing.expect_value(t, resource.serial, max(u64));
	testing.expect_value(t, job.generation, u64(0));
	testing.expect_value(t, entasis_c.abi_fracture_worker_destroy(&worker, nil), entasis_c.Entasis_Status(0));
	testing.expect_value(t, probe.live, 0);
	outcome: entasis_c.Entasis_Cut_Outcome = 99;
	reason: entasis_c.Entasis_Cooked_Cut_Rejection_Reason = 77;
	testing.expect_value(t, entasis_c.abi_fracture_job_get_outcome(&worker, last, &outcome, &reason, nil),
		entasis_c.Entasis_Status(physics.Status.Disposed));
	testing.expect_value(t, outcome, u32(99));
	testing.expect_value(t, reason, u32(77));
}

job_thread_state :: struct
{
	worker: entasis_c.Entasis_Fracture_Worker,
	source: ^entasis_c.Entasis_Destruction_Context,
	asset: entasis_c.Entasis_Destruction_Asset,
	failures: int,
}

job_thread_run :: proc (data: rawptr)
{
	state: ^job_thread_state = (^job_thread_state)(data);
	for iteration: u64 = 0; iteration < 64; iteration += 1
	{
		request: entasis_c.Entasis_Fracture_Request = job_request(iteration + 1);
		job: entasis_c.Entasis_Fracture_Job;
		operations: u32;
		event: entasis_c.Entasis_Fracture_Completion;
		if entasis_c.abi_fracture_job_submit(&state.worker, state.source, state.asset, 0, &request, &job, nil) != 0 ||
			entasis_c.abi_fracture_job_advance(&state.worker, job, 4, &operations, nil) != 0 ||
			entasis_c.abi_fracture_collect_next(&state.worker, &request.token, &event, nil) != 0 ||
			event.state != u32(destruction.Fracture_Job_State.Ready) ||
			entasis_c.abi_fracture_job_release(&state.worker, &job, nil) != 0
		{
			state.failures += 1;
			if job.generation != 0
			{
				_ = entasis_c.abi_fracture_job_cancel(&state.worker, job, nil);
				_ = entasis_c.abi_fracture_collect_next(&state.worker, &request.token, &event, nil);
				if entasis_c.abi_fracture_job_release(&state.worker, &job, nil) != 0
				{
					state.failures += 1;
				}
			}
			return;
		}
	}
}

@(test)
fracture_c_independent_workers_share_only_immutable_asset :: proc (t: ^testing.T)
{
	owner: entasis_c.Entasis_Destruction_Context;
	asset: entasis_c.Entasis_Destruction_Asset;
	testing.expect_value(t, job_source_open(&owner, &asset), entasis_c.Entasis_Status(0));
	defer job_source_close(t, &owner, &asset);
	states: [4]job_thread_state;
	workers: [4]^thread.Thread;
	description: entasis_c.Entasis_Fracture_Worker_Description;
	_ = entasis_c.abi_fracture_worker_description_init(&description);
	started: int;
	for &state, index in states
	{
		state.source = &owner;
		state.asset = asset;
		if !testing.expect_value(t, entasis_c.abi_fracture_worker_create(&description, &state.worker, nil), entasis_c.Entasis_Status(0))
		{
			break;
		}
		workers[index] = thread.create_and_start_with_data(&state, job_thread_run);
		if !testing.expect(t, workers[index] != nil)
		{
			break;
		}
		started += 1;
	}
	for worker_thread in workers[:started]
	{
		thread.join(worker_thread);
		thread.destroy(worker_thread);
	}
	for state in states[:started]
	{
		testing.expect_value(t, state.failures, 0);
	}
	for &state in states
	{
		if state.worker.opaque != nil
		{
			testing.expect_value(t, entasis_c.abi_fracture_worker_destroy(&state.worker, nil), entasis_c.Entasis_Status(0));
		}
	}
}

job_cancel_execution :: struct
{
	worker: ^entasis_c.Entasis_Fracture_Worker,
	job: entasis_c.Entasis_Fracture_Job,
	status: entasis_c.Entasis_Status,
}

job_cancel_execute :: proc (data: rawptr)
{
	work: ^job_cancel_execution = (^job_cancel_execution)(data);
	operations: u32;
	work.status = entasis_c.abi_fracture_job_advance(work.worker, work.job, 4, &operations, nil);
}

@(test)
fracture_c_cancel_races_only_the_native_atomic_flag :: proc (t: ^testing.T)
{
	owner: entasis_c.Entasis_Destruction_Context;
	asset: entasis_c.Entasis_Destruction_Asset;
	testing.expect_value(t, job_source_open(&owner, &asset), entasis_c.Entasis_Status(0));
	defer job_source_close(t, &owner, &asset);
	worker: entasis_c.Entasis_Fracture_Worker;
	description: entasis_c.Entasis_Fracture_Worker_Description;
	_ = entasis_c.abi_fracture_worker_description_init(&description);
	testing.expect_value(t, entasis_c.abi_fracture_worker_create(&description, &worker, nil), entasis_c.Entasis_Status(0));
	defer testing.expect_value(t, entasis_c.abi_fracture_worker_destroy(&worker, nil), entasis_c.Entasis_Status(0));
	for sequence: u64 = 1; sequence <= 64; sequence += 1
	{
		request: entasis_c.Entasis_Fracture_Request = job_request(sequence);
		job: entasis_c.Entasis_Fracture_Job;
		testing.expect_value(t, entasis_c.abi_fracture_job_submit(&worker, &owner, asset, 0, &request, &job, nil), entasis_c.Entasis_Status(0));
		work: job_cancel_execution = {worker=&worker, job=job};
		execution: ^thread.Thread = thread.create_and_start_with_data(&work, job_cancel_execute);
		testing.expect_value(t, entasis_c.abi_fracture_job_cancel(&worker, job, nil), entasis_c.Entasis_Status(0));
		if !testing.expect(t, execution != nil)
		{
			event: entasis_c.Entasis_Fracture_Completion;
			testing.expect_value(t, entasis_c.abi_fracture_collect_next(&worker, &request.token, &event, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, entasis_c.abi_fracture_job_release(&worker, &job, nil), entasis_c.Entasis_Status(0));
			return;
		}
		thread.join(execution);
		thread.destroy(execution);
		testing.expect(t, work.status == 0 || work.status == entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		event: entasis_c.Entasis_Fracture_Completion;
		testing.expect_value(t, entasis_c.abi_fracture_collect_next(&worker, &request.token, &event, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, event.state, u32(destruction.Fracture_Job_State.Cancelled));
		testing.expect_value(t, entasis_c.abi_fracture_job_release(&worker, &job, nil), entasis_c.Entasis_Status(0));
	}
}
