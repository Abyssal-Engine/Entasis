// joined owner-phase scratch retirement, after every publication consumer finishes
package destruction

import memory "entasis:memory"

// the result and its embedded hull wrappers retain their addresses and cooking
// context. callers must finish runtime activation and revision construction first
// because those consumers read the original snapshot. retained results can supply
// new jobs, but cannot be collected or activated again as the old publication
fracture_job_retire_workspace :: proc (job: ^Fracture_Job) -> Fracture_Job_Status
{
	if job == nil || job.worker == nil || job.state != .Published || job.result.kind != .Complete
	{
		return .Invalid_Argument;
	}
	if memory.buffer_pool_return(&job.worker.ctx.pool, &job.storage) != .Ok
	{
		return .Cleanup_Failed;
	}
	job.snapshot = {};
	job.topology = {};
	job.cut_workspace = {};
	job.halves_workspace = {};
	job.classification = {};
	job.halves = {};
	job.worker.reserved_bytes -= job.layout.working_bytes - job.layout.output_bytes;
	job.layout.working_bytes = job.layout.output_bytes;
	job.state = .Retained_Result;
	return .Ok;
}
