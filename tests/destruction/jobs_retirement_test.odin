package destruction_tests

import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

@(test)
fracture_retired_workspace_preserves_result_and_budget :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	worker: destruction.Fracture_Worker;
	if !testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 2, 1 << 30, 128), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, destruction.fracture_worker_destroy(&worker), physics.Status.Ok);
	jobs: [2]destruction.Fracture_Job;
	defer for &job in jobs
	{
		testing.expect_value(t, destruction.fracture_job_release(&job), destruction.Fracture_Job_Status.Ok);
	}
	request: destruction.Fracture_Request = jobs_test_request();
	testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[0], &fixture.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
	status: destruction.Fracture_Job_Status;
	operations: u32;
	status, operations = destruction.fracture_job_advance(&jobs[0], 4);
	if !testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, operations, u32(4));
	tokens: [1]destruction.Fracture_Token = {request.token};
	publications: [1]destruction.Fracture_Publication;
	collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(jobs[:1], tokens[:], 0, publications[:], 1);
	testing.expect_value(t, collection.count, 1);
	before: u64 = worker.reserved_bytes;
	testing.expect_value(t, destruction.fracture_job_retire_workspace(&jobs[0]), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, worker.reserved_bytes, jobs[0].layout.output_bytes);
	testing.expect(t, worker.reserved_bytes < before);
	testing.expect(t, jobs[0].storage.memory == nil);
	jobs_test_check_cube(t, &jobs[0], 0, 0);
	testing.expect_value(t, destruction.fracture_job_retire_workspace(&jobs[0]), destruction.Fracture_Job_Status.Invalid_Argument);
	collection = destruction.fracture_jobs_collect(jobs[:1], tokens[:], 0, publications[:], 1);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Already_Consumed);
	testing.expect_value(t, destruction.fracture_worker_destroy(&worker), physics.Status.Shape_In_Use);
	request = jobs_test_request(101);
	request.plane = {normal={0, 1, 0}};
	request.mass = jobs[0].result.front.mass;
	testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[1], &jobs[0].result.front.cooked, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
	status, operations = destruction.fracture_job_advance(&jobs[1], 4);
	testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, cooking.cooked_hull_validate(&jobs[1].result.front.cooked), physics.Status.Ok);
	testing.expect_value(t, destruction.fracture_job_release(&jobs[1]), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, destruction.fracture_job_release(&jobs[0]), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, worker.job_count, 0);
	testing.expect_value(t, worker.reserved_bytes, u64(0));
	testing.expect_value(t, worker.ctx.live_assets, 0);
	// reuse the released record through a second complete scratch/result lifetime
	request = jobs_test_request(102);
	testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[0], &fixture.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
	status, operations = destruction.fracture_job_advance(&jobs[0], 4);
	testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok);
	jobs_test_check_cube(t, &jobs[0], 0, 0);
	testing.expect_value(t, destruction.fracture_job_release(&jobs[0]), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, destruction.fracture_job_release(&jobs[0]), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, worker.job_count, 0);
	testing.expect_value(t, worker.reserved_bytes, u64(0));
	testing.expect_value(t, worker.ctx.live_assets, 0);
}
