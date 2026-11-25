package destruction_tests

import "core:sync"
import "core:testing"
import "core:thread"
import destruction "entasis:destruction"

Revision_Reader_Test :: struct
{
	old: ^destruction.Instance,
	revision: ^destruction.Asset_Revision,
	started: sync.One_Shot_Event,
	release: sync.One_Shot_Event,
	checksum: f64,
}

revision_reader_test_worker :: proc (data: rawptr)
{
	job: ^Revision_Reader_Test = cast(^Revision_Reader_Test)data;
	sync.one_shot_event_signal(&job.started);
	for pass: int = 0; pass < 4096; pass += 1
	{
		for health in job.old.bond_health
		{
			job.checksum += f64(health);
		}
		for child in job.revision.asset.chunks
		{
			job.checksum += f64(child.mass);
		}
	}
	// keep both old/new data borrowed across the owner's structural commit
	sync.one_shot_event_wait(&job.release);
	for child in job.old.asset.chunks
	{
		job.checksum += f64(child.mass);
	}
}

@(test)
revision_old_and_new_immutable_readers_survive_native_adoption :: proc (t: ^testing.T)
{
	f: Revision_Activation_Test;
	revision_activation_test_init(t, &f);
	defer revision_activation_test_destroy(t, &f);
	if !testing.expect_value(t, revision_activation_test_prepare(t, &f), destruction.Staging_Status.Ok)
	{
		return;
	}
	jobs: [4]Revision_Reader_Test;
	workers: [4]^thread.Thread;
	started: int;
	defer
	{
		for index: int = 0; index < started; index += 1
		{
			sync.one_shot_event_signal(&jobs[index].release);
			thread.join(workers[index]);
			thread.destroy(workers[index]);
			testing.expect_value(t, jobs[index].checksum, f64(13 * 4096 + 3));
		}
	}
	for &job, index in jobs
	{
		job.old = &f.instances[0];
		job.revision = &f.revision;
		workers[index] = thread.create_and_start_with_data(&job, revision_reader_test_worker);
		if !testing.expect(t, workers[index] != nil)
		{
			return;
		}
		started += 1;
		sync.one_shot_event_wait(&job.started);
	}
	testing.expect_value(t, revision_activation_test_apply(&f).status, destruction.Commit_Status.Ok);
}
