package destruction_tests

import "base:runtime"
import "core:math"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import threading "entasis:threading"

session_test_result_digest :: proc (change: destruction.Session_Change) -> u64
{
	digest: u64 = 1469598103934665603;
	job: ^destruction.Fracture_Job = change.publication.job;
	for half, side in ([2]^cooking.Cooked_Cut_Half{&job.result.front, &job.result.back})
	{
		digest = (digest ~ u64(transmute(u32)half.mass)) * 1099511628211;
		for index: int = 0; index < int(half.cooked.hull.point_count); index += 1
		{
			point: physics.Vector3 = simulation.convex_hull_get_point(&half.cooked.hull, index);
			for value in ([3]f32{point.x, point.y, point.z})
			{
				digest = (digest ~ u64(transmute(u32)value)) * 1099511628211;
			}
		}
		for face in job.result.provenance.faces[side]
		{
			digest = (digest ~ u64(u32(face.source_face))) * 1099511628211;
		}
	}
	return digest;
}

session_test_parallel_results :: proc (t: ^testing.T, workers: int, execution: destruction.Session_Execution) -> [8]u64
{
	fixture: Runtime_Cut_Test_Fixture;
	if !testing.expect_value(t, runtime_cut_test_init(t, &fixture), physics.Status.Ok)
	{
		return {};
	}
	defer runtime_cut_test_destroy(t, &fixture);
	dispatcher: threading.Thread_Dispatcher;
	if !testing.expect_value(t, threading.thread_dispatcher_initialize_with_allocator(&dispatcher, workers, context.allocator, 128), threading.Threading_Status.Ok)
	{
		return {};
	}
	defer testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
	session: destruction.Session;
	if !testing.expect_value(t, destruction.session_init(&session, {world=&fixture.world,
		dispatcher=&dispatcher, worker_count=workers, allocator=context.allocator, jobs_per_worker=16, bytes_per_worker=1 << 30}), destruction.Session_Status.Ok)
	{
		return {};
	}
	defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
	testing.expect_value(t, destruction.session_reserve(&session, 24, 8, 64), destruction.Session_Status.Ok);
	for index: int = 0; index < 8; index += 1
	{
		points: [32]physics.Vector3;
		sides: int = 4 + index;
		for side: int = 0; side < sides; side += 1
		{
			angle: f32 = 2 * math.PI * f32(side) / f32(sides);
			points[side * 2] = {math.cos(angle), -1, math.sin(angle)};
			points[side * 2 + 1] = {math.cos(angle), 1, math.sin(angle)};
		}
		hull: cooking.Cooked_Hull;
		status: physics.Status;
		hull, status = cooking.cook_hull(&fixture.source.ctx, points[:sides * 2]);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return {};
		}
		shape: physics.Shape_Handle;
		shape, status = physics.shape_import_convex_hull(&fixture.world, &hull.hull);
		testing.expect_value(t, status, physics.Status.Ok);
		inertia: physics.Body_Inertia;
		inertia, status = simulation.convex_hull_inertia(&hull.hull, 12);
		testing.expect_value(t, status, physics.Status.Ok);
		body: physics.Body_Handle;
		body, status = physics.body_add(&fixture.world, physics.body_dynamic(shape, inertia, physics.pose({f32(index * 5), 4, 0})));
		testing.expect_value(t, status, physics.Status.Ok);
		token: destruction.Fracture_Token;
		register_status: destruction.Session_Status;
		token, register_status = destruction.session_register(&session, {geometry=&hull, body=body,
			ownership=.Transferred, material=physics.material_default()});
		if !testing.expect_value(t, register_status, destruction.Session_Status.Ok)
		{
			_ = physics.body_remove(&fixture.world, body);
			_ = physics.shape_remove(&fixture.world, shape);
			_ = cooking.cooked_hull_destroy(&hull);
			return {};
		}
		submit_status: destruction.Session_Status;
		_, submit_status = destruction.session_submit_cut(&session, token, {normal={1, 0.13, 0.07}, offset=0.11}, u64(index + 1), jobs_test_limits());
		testing.expect_value(t, submit_status, destruction.Session_Status.Ok);
	}
	if !testing.expect_value(t, destruction.session_execute(&session, execution), destruction.Session_Status.Ok)
	{
		return {};
	}
	written: int;
	commit_status: destruction.Session_Status;
	written, commit_status = destruction.session_commit(&session, 8);
	if !testing.expect_value(t, commit_status, destruction.Session_Status.Ok) || !testing.expect_value(t, written, 8)
	{
		return {};
	}
	results: [8]u64;
	for change, index in destruction.session_changes(&session)
	{
		if !testing.expect_value(t, change.publication.state, destruction.Fracture_Job_State.Ready)
		{
			return {};
		}
		testing.expect_value(t, change.sequence, u64(index + 1));
		results[index] = session_test_result_digest(change);
	}
	testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
	return results;
}

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_mailbox_matches_caller_with_skewed_jobs :: proc (t: ^testing.T)
	{
		reference: [8]u64 = session_test_parallel_results(t, 1, .Caller);
		for workers in ([4]int{1, 2, 4, 8})
		{
			caller: [8]u64 = session_test_parallel_results(t, workers, .Caller);
			mailbox: [8]u64 = session_test_parallel_results(t, workers, .Mailbox);
			testing.expect_value(t, caller, reference);
			testing.expect_value(t, mailbox, reference);
		}
	}
}

Session_Test_Busy :: struct
{
	session: ^destruction.Session,
	status: destruction.Session_Status,
}

session_test_busy_worker :: proc "contextless" (lane: int, boundary: ^threading.Thread_Dispatcher_Boundary)
{
	if lane == 0
	{
		context = runtime.default_context();
		busy: ^Session_Test_Busy = (^Session_Test_Busy)(boundary.unmanaged_context);
		busy.status = destruction.session_execute(busy.session, .Mailbox);
	}
}

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_mailbox_busy_and_cancel_join_before_reuse :: proc (t: ^testing.T)
	{
		fixture: Runtime_Cut_Test_Fixture;
		testing.expect_value(t, runtime_cut_test_init(t, &fixture), physics.Status.Ok);
		defer runtime_cut_test_destroy(t, &fixture);
		dispatcher: threading.Thread_Dispatcher;
		testing.expect_value(t, threading.thread_dispatcher_initialize_with_allocator(&dispatcher, 2, context.allocator, 128), threading.Threading_Status.Ok);
		defer testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
		session: destruction.Session;
		testing.expect_value(t, destruction.session_init(&session, {world=&fixture.world, dispatcher=&dispatcher,
			worker_count=2, allocator=context.allocator, jobs_per_worker=8, bytes_per_worker=1 << 30}), destruction.Session_Status.Ok);
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		token: destruction.Fracture_Token = session_test_register(t, &session, &fixture);
		status: destruction.Session_Status;
		_, status = destruction.session_submit_cut(&session, token, {normal={1, 0, 0}}, 1, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		busy: Session_Test_Busy = {session=&session};
		testing.expect_value(t, dispatcher.boundary.dispatch(&dispatcher.boundary, session_test_busy_worker, 2, &busy), threading.Threading_Status.Ok);
		testing.expect_value(t, busy.status, destruction.Session_Status.Busy);
		testing.expect_value(t, destruction.session_cancel(&session, token), destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_execute(&session, .Mailbox), destruction.Session_Status.Ok);
		_, status = destruction.session_commit(&session, 1);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_changes(&session)[0].publication.state, destruction.Fracture_Job_State.Cancelled);
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		_, status = destruction.session_submit_cut(&session, token, {normal={0, 1, 0}}, 2, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_execute(&session, .Mailbox), destruction.Session_Status.Ok);
		_, status = destruction.session_commit(&session, 1);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, destruction.session_changes(&session)[0].publication.state, destruction.Fracture_Job_State.Ready);
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
	}
}
