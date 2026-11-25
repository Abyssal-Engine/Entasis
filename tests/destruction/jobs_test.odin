package destruction_tests

import memory "entasis:memory"

import "base:runtime"
import "core:math"
import "core:mem"
import "core:sync"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

jobs_test_limits :: proc "contextless" () -> destruction.Fracture_Limits
{
	return {points=100000, faces=100000, indices=1000000, cut_depth=8, fragments=2,
		output_bytes=1 << 30, working_bytes=1 << 30};
}

jobs_test_request :: proc "contextless" (sequence: u64 = 100) -> destruction.Fracture_Request
{
	return {token={object=0xfedc_ba98_7654_3210, generation=0x10001, revision=0x20002},
		sequence=sequence, plane_id=0x8899_aabb_ccdd_eeff, plane={normal={1, 0, 0}}, mass=12};
}

jobs_test_check_cube :: proc (t: ^testing.T, job: ^destruction.Fracture_Job, axis: int, offset: f64)
{
	if !testing.expect_value(t, job.result.kind, cooking.Cooked_Cut_Kind.Complete)
	{
		return;
	}
	halves: [2]^cooking.Cooked_Cut_Half = {&job.result.front, &job.result.back};
	for half, side in halves
	{
		length: f64 = 1 - offset;
		center: f64 = (1 + offset) / 2;
		if side == 1
		{
			length = 1 + offset;
			center = (offset - 1) / 2;
		}
		mass: f64 = 6 * length;
		testing.expect(t, abs(half.volume - 4 * length) < 1e-4);
		testing.expect(t, abs(f64(half.mass) - mass) < 1e-4);
		c: physics.Vector3 = half.cooked.center;
		values: [3]f64 = {f64(c.x), f64(c.y), f64(c.z)};
		for component: int = 0; component < 3; component += 1
		{
			expected: f64 = 0;
			if component == axis
			{
				expected = center;
			}
			testing.expect(t, abs(values[component] - expected) < 1e-6);
		}
		diagonal: [3]f64 = {f64(half.inertia.inverse_inertia_tensor.xx), f64(half.inertia.inverse_inertia_tensor.yy), f64(half.inertia.inverse_inertia_tensor.zz)};
		for component: int = 0; component < 3; component += 1
		{
			expected: f64 = 12 / (mass * (length * length + 4));
			if component == axis
			{
				expected = 12 / (mass * 8);
			}
			testing.expect(t, abs(diagonal[component] - expected) < 2e-5);
		}
		testing.expect_value(t, cooking.cooked_hull_validate(&half.cooked), physics.Status.Ok);
	}
	testing.expect_value(t, len(job.result.provenance.cap), 4);
	for faces in job.result.provenance.faces
	{
		testing.expect_value(t, faces[len(faces) - 1].cut_plane_id, job.request.plane_id);
	}
}

@(test)
fracture_job_snapshots_input_and_resumes_at_operation_boundaries :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 1, 1 << 30, 128), physics.Status.Ok);
	defer destruction.fracture_worker_destroy(&worker);
	job: destruction.Fracture_Job;
	testing.expect_value(t, destruction.fracture_job_prepare(&worker, &job, &fixture.hull, jobs_test_request(), jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
	defer destruction.fracture_job_release(&job);
	testing.expect(t, job.snapshot.points.memory != fixture.hull.hull.points.memory);
	testing.expect(t, job.snapshot.face_vertex_indices.memory != fixture.hull.hull.face_vertex_indices.memory);
	asset_test_fixture_destroy(&fixture);
	testing.expect_value(t, destruction.fracture_worker_destroy(&worker), physics.Status.Shape_In_Use);
	status: destruction.Fracture_Job_Status;
	operations: u32;
	status, operations = destruction.fracture_job_advance(&job, 0);
	testing.expect_value(t, status, destruction.Fracture_Job_Status.Pending);
	testing.expect_value(t, operations, u32(0));
	testing.expect_value(t, job.state, destruction.Fracture_Job_State.Prepared);
	states: [4]destruction.Fracture_Job_State = {.Topology, .Classified, .Clipped, .Ready};
	for expected, index in states
	{
		status, operations = destruction.fracture_job_advance(&job, 1);
		want: destruction.Fracture_Job_Status = .Pending;
		if index == 3
		{
			want = .Ok;
		}
		testing.expect_value(t, status, want);
		testing.expect_value(t, operations, u32(1));
		testing.expect_value(t, job.state, expected);
	}
	jobs_test_check_cube(t, &job, 0, 0);
	testing.expect_value(t, worker.ctx.live_assets, 4);
	testing.expect_value(t, worker.job_count, 1);
	status, operations = destruction.fracture_job_advance(&job, 100);
	testing.expect_value(t, status, destruction.Fracture_Job_Status.Invalid_Argument);
	testing.expect_value(t, operations, u32(0));
}

@(test)
cancelled_or_stale_fracture_job_releases_results :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 1, 1 << 30, 128), physics.Status.Ok);
	defer destruction.fracture_worker_destroy(&worker);
	for boundary: u32 = 0; boundary <= 4; boundary += 1
	{
		for reason: int = 0; reason < 4; reason += 1
		{
			jobs: [1]destruction.Fracture_Job;
			job: ^destruction.Fracture_Job = &jobs[0];
			testing.expect_value(t, destruction.fracture_job_prepare(&worker, job, &fixture.hull, jobs_test_request(), jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
			_, _ = destruction.fracture_job_advance(job, boundary);
			current: [1]destruction.Fracture_Token = {job.request.token};
			expected: destruction.Fracture_Job_State = .Stale;
			if reason == 0
			{
				destruction.fracture_job_request_cancel(job);
				expected = .Cancelled;
				if boundary < 4
				{
					status: destruction.Fracture_Job_Status;
					operations: u32;
					status, operations = destruction.fracture_job_advance(job, 0);
					testing.expect_value(t, status, destruction.Fracture_Job_Status.Cancelled);
					testing.expect_value(t, operations, u32(0));
					testing.expect_value(t, worker.ctx.live_assets, 0);
				}
			}
			else if reason == 1
			{
				current[0].object += 1;
			}
			else if reason == 2
			{
				current[0].generation += 1;
			}
			else
			{
				current[0].revision += 1;
			}
			out: [1]destruction.Fracture_Publication;
			collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(jobs[:], current[:], 0, out[:], 1);
			testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Ok);
			testing.expect_value(t, collection.next, 1);
			testing.expect_value(t, collection.count, 1);
			testing.expect_value(t, out[0].state, expected);
			testing.expect_value(t, out[0].job, nil);
			testing.expect_value(t, out[0].token, job.request.token);
			testing.expect_value(t, job.result.kind, cooking.Cooked_Cut_Kind.Rejected);
			testing.expect_value(t, job.storage.memory, nil);
			testing.expect_value(t, worker.ctx.live_assets, 0);
			testing.expect_value(t, worker.job_count, 0);
			testing.expect_value(t, worker.reserved_bytes, u64(0));
			// every terminal outcome permits same-slot reuse after writers join
			testing.expect_value(t, destruction.fracture_job_prepare(&worker, job, &fixture.hull, jobs_test_request(101), jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
			testing.expect_value(t, job.cancel_requested, u32(0));
			testing.expect_value(t, destruction.fracture_job_release(job), destruction.Fracture_Job_Status.Ok);
		}
	}
}

@(test)
fracture_limits_are_admitted_before_storage_or_source_reads :: proc (t: ^testing.T)
{
	limits: destruction.Fracture_Limits = jobs_test_limits();
	layout: destruction.Fracture_Job_Layout;
	status: destruction.Fracture_Job_Status;
	layout, status = destruction.fracture_job_layout(8, 6, 24, 0, limits);
	testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	probe: Asset_Allocation_Probe = {backing=context.allocator};
	worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&worker, {procedure=asset_test_allocator, data=&probe}, 2, layout.working_bytes, 128), physics.Status.Ok);
	defer destruction.fracture_worker_destroy(&worker);
	probe.requests = 0;
	probe.fail_at = 1;
	for variant: int = 0; variant < 14; variant += 1
	{
		job: destruction.Fracture_Job;
		request: destruction.Fracture_Request = jobs_test_request();
		candidate: destruction.Fracture_Limits = limits;
		expected: destruction.Fracture_Job_Status = .Capacity_Missing;
		switch variant
		{
			case 0: candidate.points = layout.points_per_half - 1;
			case 1: candidate.faces = layout.faces_per_half - 1;
			case 2: candidate.indices = layout.indices_per_half - 1;
			case 3: candidate.cut_depth = 0;
			case 4: candidate.fragments = 1;
			case 5: candidate.output_bytes = layout.output_bytes - 1;
			case 6: candidate.working_bytes = layout.working_bytes - 1;
			case 7: request.source_depth = max(u32);
			case 8: request.mass = math.nan_f32();
				expected = .Invalid_Argument;
			case 9: request.plane.normal = {};
				expected = .Invalid_Argument;
			case 10: request.plane.offset = math.inf_f64(1);
				expected = .Invalid_Argument;
			case 11: request.token.generation = 0;
				expected = .Invalid_Argument;
			case 12: request.token.revision = 0;
				expected = .Invalid_Argument;
			case 13: request.plane.normal.z = math.inf_f32(1);
				expected = .Invalid_Argument;
		}
		status = destruction.fracture_job_prepare(&worker, &job, &fixture.hull, request, candidate);
		testing.expectf(t, status == expected, "admission=%d actual=%v", variant, status);
		testing.expect_value(t, job.state, destruction.Fracture_Job_State.Empty);
		testing.expect_value(t, worker.ctx.live_assets, 0);
	}
	testing.expect_value(t, probe.requests, 0);
	for counts in ([4][3]int{{max(int), 6, 24}, {8, max(int), 24}, {8, 6, max(int) - 1}, {1 << 29, 1 << 29, 1 << 29}})
	{
		_, status = destruction.fracture_job_layout(counts[0], counts[1], counts[2], 0, limits);
		testing.expect_value(t, status, destruction.Fracture_Job_Status.Capacity_Missing);
	}
	probe.fail_at = 0;
	jobs: [2]destruction.Fracture_Job;
	limits.points = layout.points_per_half;
	limits.faces = layout.faces_per_half;
	limits.indices = layout.indices_per_half;
	limits.output_bytes = layout.output_bytes;
	limits.working_bytes = layout.working_bytes;
	testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[0], &fixture.hull, jobs_test_request(), limits), destruction.Fracture_Job_Status.Ok);
	probe.requests = 0;
	probe.fail_at = 1;
	testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[1], &fixture.hull, jobs_test_request(101), limits), destruction.Fracture_Job_Status.Capacity_Missing);
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
	status, _ = destruction.fracture_job_advance(&jobs[0], 4);
	testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
	jobs_test_check_cube(t, &jobs[0], 0, 0);
	testing.expect_value(t, destruction.fracture_job_release(&jobs[0]), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[1], &fixture.hull, jobs_test_request(101), limits), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, destruction.fracture_job_release(&jobs[1]), destruction.Fracture_Job_Status.Ok);
}

@(test)
fracture_collection_preserves_sequence_pressure_and_published_lifetimes :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 3, 1 << 30, 128), physics.Status.Ok);
	defer destruction.fracture_worker_destroy(&worker);
	jobs: [3]destruction.Fracture_Job;
	tokens: [3]destruction.Fracture_Token;
	for index: int = 0; index < 3; index += 1
	{
		testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[index], &fixture.hull, jobs_test_request(u64(100 + index)), jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
		tokens[index] = jobs[index].request.token;
	}
	for index: int = 2; index >= 1; index -= 1
	{
		status: destruction.Fracture_Job_Status;
		status, _ = destruction.fracture_job_advance(&jobs[index], 4);
		testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
	}
	out: [3]destruction.Fracture_Publication;
	collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 0, out[:], 3);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Pending);
	testing.expect_value(t, collection.count, 0);
	testing.expect_value(t, worker.ctx.live_assets, 9);
	_, _ = destruction.fracture_job_advance(&jobs[0], 4);
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 0, out[:0], 3);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Capacity_Missing);
	testing.expect_value(t, jobs[0].state, destruction.Fracture_Job_State.Ready);
	testing.expect_value(t, worker.ctx.live_assets, 12);
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 0, out[:1], 3);
	testing.expect_value(t, collection.count, 1);
	testing.expect_value(t, collection.next, 1);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Capacity_Missing);
	testing.expect_value(t, out[0].job, &jobs[0]);
	testing.expect_value(t, jobs[0].state, destruction.Fracture_Job_State.Published);
	testing.expect_value(t, destruction.fracture_worker_destroy(&worker), physics.Status.Shape_In_Use);
	// stale and cancelled ready slots cannot invalidate the earlier publication
	tokens[1].generation += 1;
	destruction.fracture_job_request_cancel(&jobs[2]);
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 1, out[1:], 3);
	testing.expect_value(t, collection.next, 3);
	testing.expect_value(t, collection.count, 2);
	testing.expect_value(t, out[1].state, destruction.Fracture_Job_State.Stale);
	testing.expect_value(t, out[2].state, destruction.Fracture_Job_State.Cancelled);
	for publication, index in out
	{
		testing.expect_value(t, publication.sequence, u64(100 + index));
	}
	jobs_test_check_cube(t, out[0].job, 0, 0);
	testing.expect_value(t, worker.ctx.live_assets, 4);
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 0, out[:], 3);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Already_Consumed);
	testing.expect_value(t, collection.count, 0);
	testing.expect_value(t, destruction.fracture_job_release(&jobs[0]), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, worker.ctx.live_assets, 0);
}

@(test)
fracture_job_no_cut_and_geometry_rejection_are_explicit :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 1, 1 << 30, 128), physics.Status.Ok);
	defer destruction.fracture_worker_destroy(&worker);
	for variant: int = 0; variant < 4; variant += 1
	{
		job: destruction.Fracture_Job;
		request: destruction.Fracture_Request = jobs_test_request();
		if variant < 3
		{
			request.plane.offset = f64(variant + 1);
		}
		saved_index: i32 = fixture.hull.hull.face_vertex_indices.memory[0];
		if variant == 3
		{
			// a malformed input descriptor is copied safely, then rejected by the
			// first producer geometry operation. no worker mutates its snapshot
			fixture.hull.hull.face_vertex_indices.memory[0] = fixture.hull.hull.point_count;
		}
		testing.expect_value(t, destruction.fracture_job_prepare(&worker, &job, &fixture.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
		fixture.hull.hull.face_vertex_indices.memory[0] = saved_index;
		status: destruction.Fracture_Job_Status;
		operations: u32;
		status, operations = destruction.fracture_job_advance(&job, 4);
		if variant == 3
		{
			testing.expect_value(t, status, destruction.Fracture_Job_Status.Geometry_Rejected);
			testing.expect_value(t, job.state, destruction.Fracture_Job_State.Failed);
			testing.expect_value(t, operations, u32(1));
			testing.expect_value(t, worker.ctx.live_assets, 0);
		}
		else
		{
			testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
			testing.expect_value(t, job.state, destruction.Fracture_Job_State.No_Cut);
			testing.expect_value(t, operations, u32(2));
			testing.expect_value(t, worker.ctx.live_assets, 1);
		}
		testing.expect_value(t, destruction.fracture_job_release(&job), destruction.Fracture_Job_Status.Ok);
		testing.expect_value(t, worker.ctx.live_assets, 0);
	}
}

@(test)
fracture_job_allocation_failures_preserve_owners_and_warm_reuse :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	request_count: int = 0;
	prepare_failures, cooking_failures: int;
	for failure: int = 0; failure <= request_count; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		worker: destruction.Fracture_Worker;
		testing.expect_value(t, destruction.fracture_worker_init(&worker, {procedure=asset_test_allocator, data=&probe}, 1, 1 << 30, 128), physics.Status.Ok);
		probe.requests = 0;
		probe.fail_at = failure;
		job: destruction.Fracture_Job;
		allocation: memory.Memory_Status = .Out_Of_Memory;
		if failure == 0
		{
			limits: destruction.Fracture_Limits = jobs_test_limits();
			limits.working_bytes = 1;
			testing.expect_value(t, destruction.fracture_job_prepare(&worker, &job, &fixture.hull,
				jobs_test_request(), limits, &allocation), destruction.Fracture_Job_Status.Capacity_Missing);
			testing.expect_value(t, allocation, memory.Memory_Status.Ok);
			testing.expect_value(t, probe.requests, 0);
		}
		status: destruction.Fracture_Job_Status = destruction.fracture_job_prepare(&worker, &job, &fixture.hull,
			jobs_test_request(), jobs_test_limits(), &allocation);
		if status == .Ok
		{
			testing.expect_value(t, allocation, memory.Memory_Status.Ok);
			status, _ = destruction.fracture_job_advance(&job, 4, &allocation);
		}
		if failure == 0
		{
			request_count = probe.requests;
			testing.expect(t, request_count > 0);
			testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
			testing.expect_value(t, allocation, memory.Memory_Status.Ok);
			jobs_test_check_cube(t, &job, 0, 0);
		}
		else
		{
			testing.expectf(t, status == .Capacity_Missing || status == .Cooking_Failed, "failure=%d status=%v", failure, status);
			testing.expect_value(t, allocation, memory.Memory_Status.Out_Of_Memory);
			if status == .Capacity_Missing
			{
				prepare_failures += 1;
				testing.expect_value(t, job.state, destruction.Fracture_Job_State.Empty);
			}
			else
			{
				cooking_failures += 1;
				testing.expect_value(t, job.state, destruction.Fracture_Job_State.Failed);
				testing.expect_value(t, job.cook_status, physics.Status.Capacity_Missing);
			}
			testing.expect_value(t, worker.ctx.live_assets, 0);
			testing.expect_value(t, worker.job_count, 0);
			testing.expect_value(t, worker.reserved_bytes, u64(0));
		}
		testing.expect_value(t, destruction.fracture_job_release(&job), destruction.Fracture_Job_Status.Ok);
		probe.fail_at = 0;
		testing.expect_value(t, destruction.fracture_job_prepare(&worker, &job, &fixture.hull,
			jobs_test_request(), jobs_test_limits(), &allocation), destruction.Fracture_Job_Status.Ok);
		testing.expect_value(t, allocation, memory.Memory_Status.Ok);
		status, _ = destruction.fracture_job_advance(&job, 4, &allocation);
		testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
		testing.expect_value(t, allocation, memory.Memory_Status.Ok);
		testing.expect_value(t, destruction.fracture_job_release(&job), destruction.Fracture_Job_Status.Ok);
		probe.requests = 0;
		probe.fail_at = 1;
		for cycle: int = 0; cycle < 16; cycle += 1
		{
			testing.expect_value(t, destruction.fracture_job_prepare(&worker, &job, &fixture.hull, jobs_test_request(), jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
			status, _ = destruction.fracture_job_advance(&job, 4);
			testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
			testing.expect_value(t, destruction.fracture_job_release(&job), destruction.Fracture_Job_Status.Ok);
		}
		testing.expect_value(t, probe.requests, 0);
		testing.expect_value(t, destruction.fracture_worker_destroy(&worker), physics.Status.Ok);
		testing.expect_value(t, tracker.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracker.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
	testing.expect(t, prepare_failures > 0);
	testing.expect(t, cooking_failures > 0);
}

Job_Test_Work :: struct
{
	jobs: []destruction.Fracture_Job,
	start, stride: int,
	status: destruction.Fracture_Job_Status,
	operations: u32,
}

jobs_test_run_worker :: proc (data: rawptr)
{
	work: ^Job_Test_Work = (^Job_Test_Work)(data);
	for index: int = len(work.jobs) - 1 - work.start; index >= 0; index -= work.stride
	{
		job: ^destruction.Fracture_Job = &work.jobs[index];
		for
		{
			status: destruction.Fracture_Job_Status;
			operations: u32;
			status, operations = destruction.fracture_job_advance(job, 1);
			work.operations += operations;
			if status == .Ok
			{
				break;
			}
			if status != .Pending
			{
				work.status = status;
				return;
			}
		}
	}
}

@(test)
fracture_jobs_use_disjoint_results_on_one_two_and_four_workers :: proc (t: ^testing.T)
{
	for count in ([3]int{1, 2, 4})
	{
		fixture: Asset_Test_Fixture;
		defer asset_test_fixture_destroy(&fixture);
		if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
		{
			return;
		}
		workers: [4]destruction.Fracture_Worker;
		jobs: [24]destruction.Fracture_Job;
		tokens: [24]destruction.Fracture_Token;
		initialized: int;
		defer
		{
			for &job in jobs
			{
				if job.worker != nil
				{
					testing.expect_value(t, destruction.fracture_job_release(&job), destruction.Fracture_Job_Status.Ok);
				}
			}
			for index: int = 0; index < initialized; index += 1
			{
				testing.expect_value(t, workers[index].ctx.live_assets, 0);
				testing.expect_value(t, destruction.fracture_worker_destroy(&workers[index]), physics.Status.Ok);
			}
		}
		for index: int = 0; index < count; index += 1
		{
			if !testing.expect_value(t, destruction.fracture_worker_init(&workers[index], runtime.heap_allocator(), 24, 1 << 30, 128), physics.Status.Ok)
			{
				return;
			}
			initialized += 1;
		}
		for index: int = 0; index < len(jobs); index += 1
		{
			request: destruction.Fracture_Request = jobs_test_request(u64(index));
			request.token.object = u64(index) + (1 << 40);
			request.token.generation = max(u64);
			request.token.revision = max(u64);
			request.plane.normal = {};
			axis: int = index % 3;
			if axis == 0
			{
				request.plane.normal.x = 1;
			}
			else if axis == 1
			{
				request.plane.normal.y = 1;
			}
			else
			{
				request.plane.normal.z = 1;
			}
			request.plane.offset = f64((index / 3) % 5 - 2) * 0.25;
			assigned: int = (len(jobs) - 1 - index) % count;
			if !testing.expect_value(t, destruction.fracture_job_prepare(&workers[assigned], &jobs[index], &fixture.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok)
			{
				return;
			}
			tokens[index] = request.token;
		}
		asset_test_fixture_destroy(&fixture);
		work: [4]Job_Test_Work;
		threads: [4]^thread.Thread;
		started: int;
		defer
		{
			for index: int = 0; index < started; index += 1
			{
				thread.join(threads[index]);
				thread.destroy(threads[index]);
			}
		}
		for index: int = 0; index < count; index += 1
		{
			work[index] = {jobs=jobs[:], start=index, stride=count};
			threads[index] = thread.create_and_start_with_data(&work[index], jobs_test_run_worker);
			if !testing.expect(t, threads[index] != nil)
			{
				return;
			}
			started += 1;
		}
		total_operations: u32 = 0;
		for index: int = 0; index < count; index += 1
		{
			thread.join(threads[index]);
			thread.destroy(threads[index]);
		}
		started = 0;
		for index: int = 0; index < count; index += 1
		{
			if !testing.expect_value(t, work[index].status, destruction.Fracture_Job_Status.Ok)
			{
				return;
			}
			total_operations += work[index].operations;
		}
		testing.expect_value(t, total_operations, u32(96));
		out: [24]destruction.Fracture_Publication;
		collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 0, out[:], len(jobs));
		if !testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Ok) ||
			!testing.expect_value(t, collection.count, len(jobs))
		{
			return;
		}
		for publication, index in out
		{
			testing.expect_value(t, publication.sequence, u64(index));
			testing.expect_value(t, publication.token, tokens[index]);
			jobs_test_check_cube(t, publication.job, index % 3, f64((index / 3) % 5 - 2) * 0.25);
			testing.expect_value(t, destruction.fracture_job_release(publication.job), destruction.Fracture_Job_Status.Ok);
		}
	}
}

Job_Test_Gate_State :: enum u8
{
	Idle,
	Armed,
	Entered,
}

Job_Test_Gate :: struct
{
	backing: mem.Allocator,
	state: Job_Test_Gate_State,
	entered, resume: sync.One_Shot_Event,
}

jobs_test_gate_allocator :: proc (
	data: rawptr, mode: mem.Allocator_Mode, size, alignment: int,
	old_memory: rawptr, old_size: int, location: runtime.Source_Code_Location,
) -> ([]byte, mem.Allocator_Error)
{
	gate: ^Job_Test_Gate = (^Job_Test_Gate)(data);
	if gate.state == .Armed && (mode == .Alloc || mode == .Alloc_Non_Zeroed || mode == .Resize || mode == .Resize_Non_Zeroed)
	{
		gate.state = .Entered;
		sync.one_shot_event_signal(&gate.entered);
		sync.one_shot_event_wait(&gate.resume);
	}
	return gate.backing.procedure(gate.backing.data, mode, size, alignment, old_memory, old_size, location);
}

jobs_test_run_one :: proc (data: rawptr)
{
	work: ^Job_Test_Work = (^Job_Test_Work)(data);
	work.status, work.operations = destruction.fracture_job_advance(&work.jobs[0], 1);
}

@(test)
fracture_cancellation_during_native_cooking_releases_after_the_boundary :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	gate: Job_Test_Gate = {backing=runtime.heap_allocator()};
	worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&worker, {procedure=jobs_test_gate_allocator, data=&gate}, 1, 1 << 30, 128), physics.Status.Ok);
	defer destruction.fracture_worker_destroy(&worker);
	jobs: [1]destruction.Fracture_Job;
	defer destruction.fracture_job_release(&jobs[0]);
	if !testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[0], &fixture.hull, jobs_test_request(), jobs_test_limits()), destruction.Fracture_Job_Status.Ok)
	{
		return;
	}
	status: destruction.Fracture_Job_Status;
	status, _ = destruction.fracture_job_advance(&jobs[0], 3);
	if !testing.expect_value(t, status, destruction.Fracture_Job_Status.Pending) ||
		!testing.expect_value(t, jobs[0].state, destruction.Fracture_Job_State.Clipped)
	{
		return;
	}
	gate.state = .Armed;
	work: Job_Test_Work = {jobs=jobs[:]};
	worker_thread: ^thread.Thread = thread.create_and_start_with_data(&work, jobs_test_run_one);
	if !testing.expect(t, worker_thread != nil)
	{
		gate.state = .Idle;
		return;
	}
	sync.one_shot_event_wait(&gate.entered);
	destruction.fracture_job_request_cancel(&jobs[0]);
	sync.one_shot_event_signal(&gate.resume);
	thread.join(worker_thread);
	thread.destroy(worker_thread);
	testing.expect_value(t, gate.state, Job_Test_Gate_State.Entered);
	testing.expect_value(t, work.status, destruction.Fracture_Job_Status.Cancelled);
	testing.expect_value(t, work.operations, u32(1));
	testing.expect_value(t, jobs[0].state, destruction.Fracture_Job_State.Cancelled);
	testing.expect_value(t, jobs[0].result.kind, cooking.Cooked_Cut_Kind.Rejected);
	testing.expect_value(t, worker.ctx.live_assets, 0);
	testing.expect_value(t, worker.job_count, 0);
	testing.expect_value(t, worker.reserved_bytes, u64(0));
}

@(test)
fracture_snapshot_preserves_large_vertex_ids_and_real_output_bounds :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 128), physics.Status.Ok);
	point_count: int = 65544;
	points: []physics.Vector3 = make([]physics.Vector3, point_count);
	defer delete(points);
	for index: int = 0; index < 8; index += 1
	{
		points[point_count - 8 + index] = {f32(2 * (index & 1) - 1), f32(2 * ((index >> 1) & 1) - 1), f32(2 * ((index >> 2) & 1) - 1)};
	}
	starts: [6]i32 = {0, 4, 8, 12, 16, 20};
	indices: [24]i32 = {0, 4, 6, 2, 1, 3, 7, 5, 0, 1, 5, 4, 2, 6, 7, 3, 0, 2, 3, 1, 4, 5, 7, 6};
	for &index in indices
	{
		index += i32(point_count - 8);
	}
	source: cooking.Cooked_Hull;
	if !testing.expect_value(t, simulation.convex_hull_create(&source.hull, raw_data(points), point_count,
		raw_data(starts[:]), len(starts), raw_data(indices[:]), len(indices), &ctx.pool), simulation.Physics_Status.Ok)
	{
		_ = cooking.cooking_context_destroy(&ctx);
		return;
	}
	source.state = .Ready;
	source.owner = &ctx;
	ctx.live_assets += 1;
	worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 1, 1 << 30, 128), physics.Status.Ok);
	job: destruction.Fracture_Job;
	testing.expect_value(t, destruction.fracture_job_prepare(&worker, &job, &source, jobs_test_request(), jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	status: destruction.Fracture_Job_Status;
	status, _ = destruction.fracture_job_advance(&job, 4);
	if testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok)
	{
		jobs_test_check_cube(t, &job, 0, 0);
		maximum_id: i32 = 0;
		for ids in job.result.provenance.vertex_ids
		{
			for id in ids
			{
				maximum_id = max(maximum_id, id);
			}
		}
		testing.expect(t, maximum_id >= i32(point_count));
		testing.expect_value(t, job.snapshot.face_vertex_indices.memory[0], i32(65536));
		testing.expect_value(t, job.result.front.cooked.hull.point_count, i32(65544));
		actual_output: u64 = 0;
		halves: [2]^cooking.Cooked_Cut_Half = {&job.result.front, &job.result.back};
		for half in halves
		{
			ids: [4]i32 = {half.cooked.hull.points.id, half.cooked.hull.bounding_planes.id,
				half.cooked.hull.face_start_indices.id, half.cooked.hull.face_vertex_indices.id};
			for id in ids
			{
				actual_output += u64(1) << uint(id >> memory.BUFFER_POOL_ID_POWER_SHIFT);
			}
		}
		actual_output += u64(1) << uint(job.result.storage.id >> memory.BUFFER_POOL_ID_POWER_SHIFT);
		testing.expect(t, actual_output <= job.layout.output_bytes);
	}
	testing.expect_value(t, destruction.fracture_job_release(&job), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, destruction.fracture_worker_destroy(&worker), physics.Status.Ok);
}

@(test)
fracture_native_rejection_does_not_erase_an_earlier_result :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 2, 1 << 30, 128), physics.Status.Ok);
	defer destruction.fracture_worker_destroy(&worker);
	jobs: [3]destruction.Fracture_Job;
	tokens: [3]destruction.Fracture_Token;
	for index: int = 0; index < 2; index += 1
	{
		request: destruction.Fracture_Request = jobs_test_request(u64(index));
		if index == 1
		{
			request.mass = 1e-40;
		}
		testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[index], &fixture.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
		tokens[index] = request.token;
	}
	// slots and outstanding results are bounded even with plenty of byte budget
	testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[2], &fixture.hull, jobs_test_request(2), jobs_test_limits()), destruction.Fracture_Job_Status.Capacity_Missing);
	status: destruction.Fracture_Job_Status;
	status, _ = destruction.fracture_job_advance(&jobs[0], 4);
	testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
	status, _ = destruction.fracture_job_advance(&jobs[1], 4);
	testing.expect_value(t, status, destruction.Fracture_Job_Status.Cooking_Failed);
	testing.expect_value(t, jobs[1].cook_status, physics.Status.Invalid_Description);
	testing.expect_value(t, jobs[1].cook_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect_value(t, worker.ctx.live_assets, 4);
	jobs_test_check_cube(t, &jobs[0], 0, 0);
	out: [2]destruction.Fracture_Publication;
	collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(jobs[:2], tokens[:2], 0, out[:], 2);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, out[0].state, destruction.Fracture_Job_State.Ready);
	testing.expect_value(t, out[1].state, destruction.Fracture_Job_State.Failed);
	testing.expect_value(t, out[1].status, destruction.Fracture_Job_Status.Cooking_Failed);
	testing.expect_value(t, out[1].job, nil);
	jobs_test_check_cube(t, out[0].job, 0, 0);
	testing.expect_value(t, destruction.fracture_job_release(out[0].job), destruction.Fracture_Job_Status.Ok);
}

@(test)
fracture_worker_initialization_failures_are_retryable :: proc (t: ^testing.T)
{
	request_count: int = 0;
	for failure: int = 0; failure <= request_count; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker), fail_at=failure};
		worker: destruction.Fracture_Worker;
		status: physics.Status = destruction.fracture_worker_init(&worker, {procedure=asset_test_allocator, data=&probe}, 2, 1 << 30, 128);
		if failure == 0
		{
			request_count = probe.requests;
			testing.expect_value(t, status, physics.Status.Ok);
		}
		else
		{
			testing.expectf(t, status == .Capacity_Missing, "init_failure=%d status=%v", failure, status);
			testing.expect_value(t, worker.ctx.state, cooking.Cooking_Context_State.Uninitialized);
			testing.expect_value(t, worker.ctx.live_assets, 0);
			testing.expect_value(t, worker.job_count, 0);
			testing.expect_value(t, worker.reserved_bytes, u64(0));
			testing.expect_value(t, tracker.current_memory_allocated, i64(0));
			probe.fail_at = 0;
			testing.expect_value(t, destruction.fracture_worker_init(&worker, {procedure=asset_test_allocator, data=&probe}, 2, 1 << 30, 128), physics.Status.Ok);
		}
		testing.expect_value(t, destruction.fracture_worker_destroy(&worker), physics.Status.Ok);
		testing.expect_value(t, tracker.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracker.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
}

@(test)
fracture_collection_checks_cursors_and_preserves_bounded_prefixes :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 2, 1 << 30, 128), physics.Status.Ok);
	defer destruction.fracture_worker_destroy(&worker);
	jobs: [2]destruction.Fracture_Job;
	tokens: [2]destruction.Fracture_Token;
	for index: int = 0; index < 2; index += 1
	{
		request: destruction.Fracture_Request = jobs_test_request(u64(index));
		request.plane.offset = 2;
		testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[index], &fixture.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
		tokens[index] = request.token;
		status: destruction.Fracture_Job_Status;
		status, _ = destruction.fracture_job_advance(&jobs[index], 4);
		testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
	}
	out: [2]destruction.Fracture_Publication;
	collection: destruction.Fracture_Collection;
	for start in ([2]int{-1, 3})
	{
		collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], start, out[:], 2);
		testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Invalid_Argument);
		testing.expect_value(t, collection.count, 0);
	}
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:1], 0, out[:], 2);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Invalid_Argument);
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 0, out[:], -1);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Invalid_Argument);
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 0, out[:], 0);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Pending);
	testing.expect_value(t, collection.next, 0);
	testing.expect_value(t, collection.count, 0);
	testing.expect_value(t, worker.ctx.live_assets, 2);
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 0, out[:], 1);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Pending);
	testing.expect_value(t, collection.next, 1);
	testing.expect_value(t, collection.count, 1);
	testing.expect_value(t, out[0].state, destruction.Fracture_Job_State.No_Cut);
	testing.expect_value(t, out[0].job, nil);
	testing.expect_value(t, worker.ctx.live_assets, 1);
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 1, out[1:], 1);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, worker.ctx.live_assets, 0);
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 2, out[:0], 0);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Ok);
	// a nonascending later request must not erase an already collected prefix
	for index: int = 0; index < 2; index += 1
	{
		request: destruction.Fracture_Request = jobs_test_request(10);
		request.plane.offset = 2;
		testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[index], &fixture.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
		_, _ = destruction.fracture_job_advance(&jobs[index], 4);
	}
	collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 0, out[:], 2);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Invalid_Argument);
	testing.expect_value(t, collection.count, 1);
	testing.expect_value(t, collection.next, 1);
	testing.expect_value(t, out[0].sequence, u64(10));
	testing.expect_value(t, jobs[1].state, destruction.Fracture_Job_State.No_Cut);
	testing.expect_value(t, worker.ctx.live_assets, 1);
	testing.expect_value(t, destruction.fracture_job_release(&jobs[1]), destruction.Fracture_Job_Status.Ok);
}
