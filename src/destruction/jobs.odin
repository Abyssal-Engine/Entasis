// caller-scheduled convex cuts. no World access, scheduler or shared append
package destruction

import collections "entasis:collections"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:intrinsics"

import "core:math"
import "core:mem"
import "core:sync"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// application identity, not a numeric native Body_Handle. increment generation
// on replacement/reuse and revision on geometry changes. never wrap either.
// the idle consumer supplies the current token again, including at runtime_cut_commit
Fracture_Token :: struct
{
	object, generation, revision: u64,
}

Fracture_Job_State :: enum u8
{
	Empty,
	Prepared,
	Topology,
	Classified,
	Clipped,
	Ready,
	No_Cut,
	Failed,
	Cancelled,
	Stale,
	Published,
	Released,
	Faulted,
	Retained_Result,
}

Fracture_Job_Status :: enum u8
{
	Ok,
	Pending,
	Invalid_Argument,
	Invalid_Source,
	Capacity_Missing,
	Geometry_Rejected,
	Cooking_Failed,
	Cancelled,
	Stale,
	Already_Consumed,
	Cleanup_Failed,
}

// per-half conservative vertex/face/index bounds, including support-only points.
// bytes count rounded live pool spans, not allocator metadata, retained free
// blocks, minimum block granularity, OS RSS or time. supply a bounded allocator
// to worker_init as well when a physical allocation ceiling is required
Fracture_Limits :: struct
{
	points, faces, indices: int,
	cut_depth, fragments: u32,
	output_bytes, working_bytes: u64,
}

// one cut of one immutable source per job. recipes/recursive scheduling are not
// implicit. the application passes source_depth when scheduling descendants
Fracture_Request :: struct
{
	token: Fracture_Token,
	sequence, plane_id: u64,
	plane: cooking.Convex_Clip_Plane,
	mass: f32,
	source_depth: u32,
}

Fracture_Job_Layout :: struct
{
	planes, starts, indices, topology, cut, halves, byte_count: int,
	points_per_half, faces_per_half, indices_per_half: int,
	output_bytes, working_bytes: u64,
}

// stable owner, one executing thread at a time, including prepare/collect/release.
// several queued/results jobs may share it, but their reserved ranges do not.
// the application supplies its own scheduler and synchronization. destroy only
// after every job/publication has been released. no live owner may be copied
Fracture_Worker :: struct
{
	ctx: cooking.Cooking_Context,
	job_limit, job_count: int,
	byte_limit, reserved_bytes: u64,
}

// stable job address from prepare through final release. scratch owns a complete
// copy of source geometry, so the original source/context may then be destroyed.
// only request_cancel can run concurrently with advance. all other access needs
// scheduler completion/join. cancel writers must finish before release/reuse.
// a Ready/published result is borrowed from this job until job_release, never
// shallow-copy its cooked owners or mutate its input/scratch from another thread
Fracture_Job :: struct
{
	request: Fracture_Request,
	layout: Fracture_Job_Layout,
	state: Fracture_Job_State,
	status: Fracture_Job_Status,
	clip_status: cooking.Convex_Clip_Status,
	cook_status: physics.Status,
	cancel_requested: u32,
	worker: ^Fracture_Worker,
	storage: memory.Buffer(u64),
	snapshot: simulation.Convex_Hull,
	topology: cooking.Convex_Clip_Topology,
	cut_workspace: cooking.Convex_Clip_Workspace,
	halves_workspace: cooking.Convex_Clip_Halves_Workspace,
	classification: cooking.Convex_Clip_Result,
	halves: cooking.Convex_Clip_Halves,
	result: cooking.Cooked_Cut,
	cook_rejection: cooking.Cooked_Cut_Rejection_Reason,
}

// each publication is a sequence-ordered record. only Ready has a borrowed job.
// failed/stale/cancelled/no-cut records own nothing. import is an idle consumer
// responsibility and must revalidate token again if the parent has since changed
Fracture_Publication :: struct
{
	sequence: u64,
	token: Fracture_Token,
	state: Fracture_Job_State,
	status: Fracture_Job_Status,
	job: ^Fracture_Job,
}

Fracture_Collection :: struct
{
	next, count: int,
	status: Fracture_Job_Status,
}

fracture_token_matches :: proc "contextless" (a, b: Fracture_Token) -> collections.Presence_Status
{
	if a.object == b.object && a.generation == b.generation && a.revision == b.revision
	{
		return .Present;
	}
	return .Missing;
}

// only called after byte counts are bounded to a native pool span
fracture_span_bytes :: proc (bytes: int) -> u64
{
	power: int;
	power, _ = memory.containing_power_of_two(bytes);
	return u64(1) << uint(power);
}

// count-only preflight before source reads, narrowing, copying or allocation.
// bounds use X <= H/2, V' <= V+X, F' <= F+1, H' <= 2H+V'.
// cook_convex_cut allocates four native buffers per half, metadata and one reusable scratch
// span. include all ten spans, and the snapshot/topology/clipping span below
fracture_job_layout :: proc (
	points, faces, indices: int, source_depth: u32, limits: Fracture_Limits,
) -> (Fracture_Job_Layout, Fracture_Job_Status)
{
	if limits.points < 4 || limits.faces < 4 || limits.indices < 12
	{
		return {}, .Invalid_Argument;
	}
	workspace, clip_status := cooking.convex_split_workspace_layout(points, faces, indices);
	if clip_status == .Invalid_Argument
	{
		return {}, .Invalid_Argument;
	}
	v, f, h: int = workspace.points_per_half, workspace.faces_per_half, workspace.indices_per_half;
	if clip_status != .Ok || source_depth >= limits.cut_depth || limits.fragments < 2 ||
		v > limits.points || f > limits.faces || h > limits.indices
	{
		return {}, .Capacity_Missing;
	}
	span: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	layout: Fracture_Job_Layout;
	layout.points_per_half = v;
	layout.faces_per_half = f;
	layout.indices_per_half = h;
	layout.planes = ((points + 7) / 8) * size_of(wide.Vector3_Wide);
	layout.starts = layout.planes + ((faces + 7) / 8) * size_of(simulation.Hull_Bounding_Plane_Bundle);
	layout.indices = layout.starts + faces * size_of(i32);
	layout.topology = (layout.indices + indices * size_of(i32) + 7) & ~int(7);
	layout.cut = layout.topology + workspace.topology_words * 8;
	layout.halves = layout.cut + workspace.clip_words * 8;
	layout.byte_count = layout.halves + workspace.halves_words * 8;
	point_bytes: int = ((v + 7) / 8) * size_of(wide.Vector3_Wide);
	plane_bytes: int = ((f + 7) / 8) * size_of(simulation.Hull_Bounding_Plane_Bundle);
	metadata: int = 2 * (((v * 4 + 7) & ~int(7)) + f * size_of(cooking.Convex_Clip_Face)) +
		v * size_of(cooking.Convex_Clip_Vertex);
	// match the pooled f64 normalization column and native construction scratch
	scratch: int = (v * (size_of([3]f64) + size_of(physics.Vector3)) + (f + h) * size_of(i32) + 7) & ~int(7);
	if layout.byte_count > span || point_bytes > span || plane_bytes > span ||
		f * 4 > span || h * 4 > span || metadata > span - 7 || scratch > span - 7
	{
		return {}, .Capacity_Missing;
	}
	layout.output_bytes = 2 * (fracture_span_bytes(point_bytes) + fracture_span_bytes(plane_bytes) +
		fracture_span_bytes(f * 4) + fracture_span_bytes(h * 4)) + fracture_span_bytes((metadata + 7) & ~int(7));
	layout.working_bytes = fracture_span_bytes(layout.byte_count) + layout.output_bytes + fracture_span_bytes(scratch);
	if layout.output_bytes > limits.output_bytes || layout.working_bytes > limits.working_bytes
	{
		return {}, .Capacity_Missing;
	}
	return layout, .Ok;
}

fracture_worker_init :: proc (
	worker: ^Fracture_Worker, allocator: mem.Allocator, job_limit: int, byte_limit: u64,
	minimum_block_size: int = 131072,
) -> physics.Status
{
	if worker == nil || worker.ctx.state != .Uninitialized || job_limit <= 0 || byte_limit == 0
	{
		return .Invalid_Argument;
	}
	status: physics.Status = cooking.cooking_context_init_with_allocator(&worker.ctx, allocator, minimum_block_size);
	if status == .Ok
	{
		worker.job_limit = job_limit;
		worker.byte_limit = byte_limit;
	}
	return status;
}

fracture_worker_destroy :: proc (worker: ^Fracture_Worker) -> physics.Status
{
	if worker == nil
	{
		return .Invalid_Argument;
	}
	if worker.job_count != 0
	{
		return .Shape_In_Use;
	}
	return cooking.cooking_context_destroy(&worker.ctx);
}

fracture_job_prepare :: proc (
	worker: ^Fracture_Worker, job: ^Fracture_Job, source: ^cooking.Cooked_Hull,
	request: Fracture_Request, limits: Fracture_Limits,
	allocation: ^memory.Memory_Status = nil,
) -> Fracture_Job_Status
{
	if allocation != nil
	{
		allocation^ = .Ok;
	}
	if worker == nil || job == nil || worker.ctx.state != .Ready ||
		(job.state != .Empty && job.state != .Released) || request.token.generation == 0 || request.token.revision == 0 ||
		!(request.mass > 0 && request.mass <= math.F32_MAX) ||
		!(abs(request.plane.normal.x) <= math.F32_MAX) || !(abs(request.plane.normal.y) <= math.F32_MAX) ||
		!(abs(request.plane.normal.z) <= math.F32_MAX) || !(abs(request.plane.offset) <= math.F64_MAX) ||
		(request.plane.normal.x == 0 && request.plane.normal.y == 0 && request.plane.normal.z == 0)
	{
		return .Invalid_Argument;
	}
	if cooking.cooked_hull_validate(source) != .Ok
	{
		return .Invalid_Source;
	}
	v: int = int(source.hull.point_count);
	f: int = int(source.hull.face_start_indices.length);
	h: int = int(source.hull.face_vertex_indices.length);
	layout: Fracture_Job_Layout;
	status: Fracture_Job_Status;
	layout, status = fracture_job_layout(v, f, h, request.source_depth, limits);
	if status != .Ok
	{
		return status;
	}
	if worker.job_count >= worker.job_limit || layout.working_bytes > worker.byte_limit - worker.reserved_bytes ||
		worker.ctx.live_assets == max(int)
	{
		return .Capacity_Missing;
	}
	if source.hull.points.length < i32((v + 7) / 8) || source.hull.bounding_planes.length < i32((f + 7) / 8)
	{
		return .Invalid_Source;
	}
	storage: memory.Buffer(u64);
	memory_status: memory.Memory_Status;
	storage, memory_status = memory.buffer_pool_take_at_least(&worker.ctx.pool, u64, layout.byte_count / 8);
	if memory_status != .Ok
	{
		memory.record_allocator_refusal(memory_status, allocation);
		return .Capacity_Missing;
	}
	base: [^]byte = cast([^]byte)storage.memory;
	job^ = {request=request, layout=layout, worker=worker, storage=storage, state=.Prepared};
	job.snapshot = {
		point_count=i32(v),
		points={memory=cast([^]wide.Vector3_Wide)base, length=i32((v + 7) / 8), id=memory.BUFFER_CALLER_OWNED_ID},
		bounding_planes={memory=cast([^]simulation.Hull_Bounding_Plane_Bundle)(&base[layout.planes]), length=i32((f + 7) / 8), id=memory.BUFFER_CALLER_OWNED_ID},
		face_start_indices={memory=cast([^]i32)(&base[layout.starts]), length=i32(f), id=memory.BUFFER_CALLER_OWNED_ID},
		face_vertex_indices={memory=cast([^]i32)(&base[layout.indices]), length=i32(h), id=memory.BUFFER_CALLER_OWNED_ID},
	};
	intrinsics.mem_copy_non_overlapping(raw_data(job.snapshot.points.memory[:(v + 7) / 8]), raw_data(source.hull.points.memory[:(v + 7) / 8]), min(len(job.snapshot.points.memory[:(v + 7) / 8]), len(source.hull.points.memory[:(v + 7) / 8])) * size_of((source.hull.points.memory[:(v + 7) / 8])[0]));
	intrinsics.mem_copy_non_overlapping(raw_data(job.snapshot.bounding_planes.memory[:(f + 7) / 8]), raw_data(source.hull.bounding_planes.memory[:(f + 7) / 8]), min(len(job.snapshot.bounding_planes.memory[:(f + 7) / 8]), len(source.hull.bounding_planes.memory[:(f + 7) / 8])) * size_of((source.hull.bounding_planes.memory[:(f + 7) / 8])[0]));
	intrinsics.mem_copy_non_overlapping(raw_data(job.snapshot.face_start_indices.memory[:f]), raw_data(source.hull.face_start_indices.memory[:f]), min(len(job.snapshot.face_start_indices.memory[:f]), len(source.hull.face_start_indices.memory[:f])) * size_of((source.hull.face_start_indices.memory[:f])[0]));
	intrinsics.mem_copy_non_overlapping(raw_data(job.snapshot.face_vertex_indices.memory[:h]), raw_data(source.hull.face_vertex_indices.memory[:h]), min(len(job.snapshot.face_vertex_indices.memory[:h]), len(source.hull.face_vertex_indices.memory[:h])) * size_of((source.hull.face_vertex_indices.memory[:h])[0]));
	// these binds consume exactly the admitted slices. no new geometry or lifetime
	// boundary: their counts/offsets came from the same layout functions above
	job.cut_workspace, _ = cooking.convex_clip_workspace_bind(
		storage.memory[layout.cut / 8:layout.halves / 8], v, h / 2, h / 2);
	job.halves_workspace, _ = cooking.convex_clip_halves_bind(
		storage.memory[layout.halves / 8:layout.byte_count / 8], layout.points_per_half, layout.faces_per_half, layout.indices_per_half);
	worker.ctx.live_assets += 1;
	worker.job_count += 1;
	worker.reserved_bytes += layout.working_bytes;
	return .Ok;
}

// sole concurrent operation. Relaxed is sufficient: this flag publishes no
// geometry or other data. scheduler barriers, not this flag, publish results
fracture_job_request_cancel :: proc "contextless" (job: ^Fracture_Job)
{
	sync.atomic_store_explicit(&job.cancel_requested, u32(1), .Relaxed);
}

// only the owning worker or a joined idle owner calls release. keep exact
// ownership on a failed cleanup rather than forgetting a partially freed pair
fracture_job_release :: proc (job: ^Fracture_Job) -> Fracture_Job_Status
{
	if job == nil
	{
		return .Invalid_Argument;
	}
	if job.worker != nil
	{
		if job.result.kind == .Complete
		{
			if cooking.cooked_cut_destroy(&job.result) != .Ok
			{
				job.state = .Faulted;
				return .Cleanup_Failed;
			}
		}
		if job.storage.memory != nil && memory.buffer_pool_return(&job.worker.ctx.pool, &job.storage) != .Ok
		{
			job.state = .Faulted;
			return .Cleanup_Failed;
		}
		job.worker.ctx.live_assets -= 1;
		job.worker.job_count -= 1;
		job.worker.reserved_bytes -= job.layout.working_bytes;
		job.worker = nil;
	}
	job.snapshot = {};
	job.topology = {};
	job.cut_workspace = {};
	job.halves_workspace = {};
	job.classification = {};
	job.halves = {};
	job.result = {};
	job.state = .Released;
	return .Ok;
}

fracture_job_stop :: proc (job: ^Fracture_Job, state: Fracture_Job_State, status: Fracture_Job_Status) -> Fracture_Job_Status
{
	cleanup: Fracture_Job_Status = fracture_job_release(job);
	if cleanup != .Ok
	{
		return cleanup;
	}
	job.state = state;
	job.status = status;
	return status;
}

// four indivisible operations: topology, classification, closed halves, native
// cooking. a zero budget performs none. pause resumes at the next operation,
// not from the beginning. cancel is observed before and after every operation,
// including after the allocating native kernel, then all owners are released.
// operation counts bound scheduling, not a hard wall-clock deadline
fracture_job_advance :: proc (job: ^Fracture_Job, operation_budget: u32,
	allocation: ^memory.Memory_Status = nil) -> (Fracture_Job_Status, u32)
{
	if allocation != nil
	{
		allocation^ = .Ok;
	}
	if job == nil || job.worker == nil || job.state < .Prepared || job.state > .Clipped
	{
		return .Invalid_Argument, 0;
	}
	operations: u32 = 0;
	for
	{
		if sync.atomic_load_explicit(&job.cancel_requested, .Relaxed) != 0
		{
			return fracture_job_stop(job, .Cancelled, .Cancelled), operations;
		}
		if operations == operation_budget
		{
			return .Pending, operations;
		}
		operations += 1;
		#partial switch job.state
		{
			case .Prepared:
			job.topology, job.clip_status = cooking.convex_clip_topology_prepare(&job.snapshot,
				job.storage.memory[job.layout.topology / 8:job.layout.cut / 8]);
			job.state = .Topology;
			case .Topology:
			job.classification, job.clip_status = cooking.convex_clip_prepare(&job.topology, job.request.plane, &job.cut_workspace);
			job.state = .Classified;
			case .Classified:
			job.halves, job.clip_status = cooking.convex_clip_halves_prepare(&job.classification, job.request.plane_id, &job.halves_workspace);
			job.state = .Clipped;
			case .Clipped:
			job.result, job.cook_status = cooking.cook_convex_cut(&job.worker.ctx, &job.halves, job.request.mass,
				&job.cook_rejection, allocation, &job.clip_status);
			job.state = .Ready;
			case: return .Invalid_Argument, operations;
		}
		if sync.atomic_load_explicit(&job.cancel_requested, .Relaxed) != 0
		{
			return fracture_job_stop(job, .Cancelled, .Cancelled), operations;
		}
		if job.clip_status != .Ok
		{
			return fracture_job_stop(job, .Failed, .Geometry_Rejected), operations;
		}
		if job.cook_status != .Ok
		{
			return fracture_job_stop(job, .Failed, .Cooking_Failed), operations;
		}
		if job.state == .Classified && job.classification.kind != .Split
		{
			job.state = .No_Cut;
			return .Ok, operations;
		}
		if job.state == .Ready
		{
			return .Ok, operations;
		}
	}
}

// idle-after-join collection. jobs are caller-owned ascending sequence slots,
// current_tokens are authoritative snapshots for those same slots. do not
// execute another job on any involved context concurrently with collection.
// return next/count on every exit, consume that prefix exactly once. a pending
// head cannot be overtaken. Ready later slots retain their owners under pressure.
// out must be unused publication storage disjoint from jobs/current_tokens
fracture_jobs_collect :: proc (
	jobs: []Fracture_Job, current_tokens: []Fracture_Token, start: int,
	out: []Fracture_Publication, maximum_jobs: int,
) -> Fracture_Collection
{
	result: Fracture_Collection = {next=start};
	if start < 0 || start > len(jobs) || len(current_tokens) != len(jobs) || maximum_jobs < 0
	{
		result.status = .Invalid_Argument;
		return result;
	}
	for result.next < len(jobs) && result.count < maximum_jobs
	{
		if result.count == len(out)
		{
			result.status = .Capacity_Missing;
			return result;
		}
		job: ^Fracture_Job = &jobs[result.next];
		if result.next > 0 && jobs[result.next - 1].request.sequence >= job.request.sequence
		{
			result.status = .Invalid_Argument;
			return result;
		}
		if job.state == .Empty || job.state == .Published || job.state == .Released || job.state == .Faulted || job.state == .Retained_Result
		{
			result.status = .Already_Consumed;
			return result;
		}
		if fracture_token_matches(job.request.token, current_tokens[result.next]) == .Missing
		{
			result.status = fracture_job_stop(job, .Stale, .Stale);
		}
		else if sync.atomic_load_explicit(&job.cancel_requested, .Relaxed) != 0
		{
			result.status = fracture_job_stop(job, .Cancelled, .Cancelled);
		}
		if result.status == .Cleanup_Failed
		{
			return result;
		}
		if job.state >= .Prepared && job.state <= .Clipped
		{
			result.status = .Pending;
			return result;
		}
		publication: Fracture_Publication = {sequence=job.request.sequence, token=job.request.token, state=job.state, status=job.status};
		if job.state == .Ready
		{
			publication.job = job;
			job.state = .Published;
		}
		else
		{
			result.status = fracture_job_release(job);
			if result.status != .Ok
			{
				return result;
			}
		}
		out[result.count] = publication;
		result.count += 1;
		result.next += 1;
		result.status = .Ok;
	}
	if result.next < len(jobs)
	{
		result.status = .Pending;
	}
	return result;
}
