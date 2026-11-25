package destruction_tests

import "core:mem"
import destruction "entasis:destruction"
import "core:testing"
import physics "entasis:physics"
import cooking "entasis:cooking"
import memory "entasis:memory"
import threading "entasis:threading"

@(test)
session_compound_cut_preserves_allocator_diagnostics :: proc(t: ^testing.T)
{
	for execution in ([2]destruction.Session_Execution{.Caller, .Mailbox})
	{
		workers: int = 1 if execution == .Caller else 2;
		dispatcher: threading.Thread_Dispatcher;
		if workers > 1 && !testing.expect_value(t,
			threading.thread_dispatcher_initialize_with_allocator(&dispatcher, workers, context.allocator, 4096), threading.Threading_Status.Ok)
		{
			return;
		}
		defer if workers > 1
		{
			testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
		}
		f: Revision_Lifecycle_Fixture;
		probe: Asset_Allocation_Probe = {backing=context.allocator};
		allocator: mem.Allocator = {procedure=asset_test_allocator, data=&probe};
		defer revision_lifecycle_destroy(t, &f);
		defer probe.fail_at = 0;
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, allocator, workers=workers,
			dispatcher=&dispatcher if workers > 1 else nil), destruction.Session_Status.Ok)
		{
			return;
		}
		body, body_route := destruction.session_body(&f.session, f.root);
		before, body_status := physics.body_get(&f.world, body);
		if !testing.expect_value(t, body_route, destruction.Session_Status.Ok) || !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return;
		}
		plane: cooking.Convex_Clip_Plane = {normal={1, 0, 0}};
		for attempt in 0 ..< 2
		{
			probe.requests, probe.fail_at = 0, 1;
			diagnostic: memory.Memory_Status;
			_, admission := destruction.session_submit_cut(&f.session, f.root, plane, 1, jobs_test_limits(),
				&diagnostic if attempt == 0 else nil);
			probe.fail_at = 0;
			if !testing.expect_value(t, admission, destruction.Session_Status.Capacity_Missing) ||
				!testing.expect(t, probe.requests > 0 && !destruction.session_has_outstanding_requests(&f.session))
			{
				return;
			}
			testing.expect_value(t, diagnostic, memory.Memory_Status.Out_Of_Memory if attempt == 0 else memory.Memory_Status.Ok);
		}
		limits: destruction.Fracture_Limits = jobs_test_limits();
		limits.fragments = 1;
		diagnostic: memory.Memory_Status = .Out_Of_Memory;
		_, admission := destruction.session_submit_cut(&f.session, f.root, plane, 1, limits, &diagnostic);
		if !testing.expect_value(t, admission, destruction.Session_Status.Capacity_Missing) ||
			!testing.expect_value(t, diagnostic, memory.Memory_Status.Ok)
		{
			return;
		}
		_, admission = destruction.session_submit_cut(&f.session, f.root, plane, 2, jobs_test_limits());
		if !testing.expect_value(t, admission, destruction.Session_Status.Ok)
		{
			return;
		}
		worker_pool: ^memory.Buffer_Pool = &f.session.workers.memory[workers-1].fracture.ctx.pool;
		original_allocator: mem.Allocator = worker_pool.allocator;
		worker_probe: Asset_Allocation_Probe = {backing=original_allocator, fail_at=1};
		worker_pool.allocator = {procedure=asset_test_allocator, data=&worker_probe};
		execute: destruction.Session_Status = destruction.session_execute(&f.session, execution);
		worker_pool.allocator = original_allocator;
		if !testing.expect_value(t, execute, destruction.Session_Status.Ok) || !testing.expect(t, worker_probe.requests > 0)
		{
			return;
		}
		if workers == 2
		{
			object: ^destruction.Session_Object = session_test_identity_object(&f.session, f.root);
			revision: ^destruction.Session_Revision = object.revision.memory;
			if !testing.expect_value(t, revision.job_count, 2) ||
				!testing.expect_value(t, revision.jobs.memory[0].job.state, destruction.Fracture_Job_State.Ready)
			{
				return;
			}
		}
		backing: memory.Backing_Budget = {available=max(u64)};
		count, commit := destruction.session_commit(&f.session, 1, backing=&backing);
		if !testing.expect_value(t, commit, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1) ||
			!testing.expect_value(t, backing.allocation, memory.Memory_Status.Out_Of_Memory)
		{
			return;
		}
		changes: []destruction.Session_Change = destruction.session_changes(&f.session);
		if !testing.expect(t, len(changes[0].children) == 0 && changes[0].output == nil) ||
			!testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		for lane in 0 ..< workers
		{
			testing.expect_value(t, f.session.workers.memory[lane].fracture.job_count, 0);
		}
		after, after_status := physics.body_get(&f.world, body);
		testing.expect_value(t, after_status, physics.Status.Ok);
		testing.expect_value(t, after, before);
		_, admission = destruction.session_submit_cut(&f.session, f.root, plane, 3, jobs_test_limits());
		if !testing.expect_value(t, admission, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&f.session, execution), destruction.Session_Status.Ok)
		{
			return;
		}
		metadata_pool: ^memory.Buffer_Pool = &f.session.metadata.pool;
		metadata_allocator: mem.Allocator = metadata_pool.allocator;
		metadata_probe: Asset_Allocation_Probe = {backing=metadata_allocator, fail_at=1};
		metadata_pool.allocator = {procedure=asset_test_allocator, data=&metadata_probe};
		backing.allocation = .Ok;
		count, commit = destruction.session_commit(&f.session, 1, backing=&backing);
		metadata_pool.allocator = metadata_allocator;
		if !testing.expect_value(t, commit, destruction.Session_Status.Capacity_Missing) ||
			!testing.expect(t, metadata_probe.requests > 0 && count == 0 && len(destruction.session_changes(&f.session)) == 0) ||
			!testing.expect_value(t, backing.allocation, memory.Memory_Status.Out_Of_Memory)
		{
			return;
		}
		after, after_status = physics.body_get(&f.world, body);
		testing.expect_value(t, after_status, physics.Status.Ok);
		testing.expect_value(t, after, before);
		count, commit = destruction.session_commit(&f.session, 1);
		if !testing.expect_value(t, commit, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1)
		{
			return;
		}
		changes = destruction.session_changes(&f.session);
		testing.expect_value(t, destruction.session_change_outcome(changes[0]), cooking.Cut_Outcome.Complete);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
	}
}
