// this branch compiles against the frozen pre-session engine without Session symbols
package destruction_benchmark

@(require)
import "base:runtime"
@(require)
import cooking "entasis:cooking"
@(require)
import destruction "entasis:destruction"
@(require)
import physics "entasis:physics"
@(require)
import threading "entasis:threading"


when DESTRUCTION_API == "lowlevel"
{

	Batch_Lane :: struct
	{
		worker: destruction.Fracture_Worker,
		weight: u64,
	}
	Batch_Native :: struct
	{
		lanes: []Batch_Lane,
		assignment: [FIXED_GROUPS]int,
		jobs: [FIXED_GROUPS]destruction.Fracture_Job,
		publications: [FIXED_GROUPS]destruction.Fracture_Publication,
		maps: [FIXED_GROUPS]destruction.Body_Map,
		entries: [FIXED_GROUPS][2]destruction.Component_Body,
		cut: destruction.Runtime_Cut,
		metadata: cooking.Cooking_Context,
		output: destruction.Replacement_Output,
		events: [1]destruction.Replacement_Event,
		fragments: [2]destruction.Published_Fragment,
	}

	batch_native_init :: proc (work: ^Batch_Work, passes: int) -> physics.Status
	{
		native: ^Batch_Native = &work.native;
		native.lanes = make([]Batch_Lane, work.workers, work.allocator);
		for &lane in native.lanes
		{
			if destruction.fracture_worker_init(&lane.worker, work.allocator, FIXED_GROUPS, FIXED_GROUPS << 21, 128) != .Ok
			{
				return .Capacity_Missing;
			}
		}
		native.output = {events=native.events[:], fragments=native.fragments[:]};
		return cooking.cooking_context_init_with_allocator(&native.metadata, work.allocator, 128);
	}

	batch_native_reset :: proc (work: ^Batch_Work) -> physics.Status
	{
		for &lane in work.native.lanes
		{
			lane.weight = 0;
		}
		for &token, index in work.tokens
		{
			token = {object=u64(index + 1), generation=1, revision=1};
		}
		return .Ok;
	}

	batch_native_admit :: proc (work: ^Batch_Work) -> physics.Status
	{
		for &job, index in work.native.jobs
		{
			lane: int;
			for candidate in 1 ..< work.workers
			{
				if work.native.lanes[candidate].weight < work.native.lanes[lane].weight
				{
					lane = candidate;
				}
			}
			request: destruction.Fracture_Request = {token=work.tokens[index],
				sequence=work.sequence + u64(index + 1), plane_id=u64(index + 1), mass=4, plane=BATCH_PLANE};
			if destruction.fracture_job_prepare(&work.native.lanes[lane].worker, &job,
				&work.hulls[index], request, BATCH_LIMITS) != .Ok
			{
				return .Invalid_Description;
			}
			work.native.assignment[index] = lane;
			work.native.lanes[lane].weight += u64(job.snapshot.point_count) + u64(job.snapshot.face_vertex_indices.length);
		}
		return .Ok;
	}

	batch_lowlevel_worker :: proc "contextless" (lane: int, boundary: ^threading.Thread_Dispatcher_Boundary)
	{
		context = runtime.default_context();
		work: ^Batch_Work = (^Batch_Work)(boundary.unmanaged_context);
		for &job, index in work.native.jobs
		{
			if work.native.assignment[index] == lane
			{
				_, _ = destruction.fracture_job_advance(&job, 1);
			}
		}
	}

	batch_native_execute :: proc (work: ^Batch_Work, execution: Batch_Execution) -> physics.Status
	{
		if execution != .Caller
		{
			return .Invalid_Argument;
		}
		boundary: ^threading.Thread_Dispatcher_Boundary = &work.dispatcher.boundary;
		for _ in 0 ..< 4
		{
			if boundary.dispatch(boundary, batch_lowlevel_worker, work.workers, work) != .Ok
			{
				return .Invalid_Description;
			}
		}
		return .Ok;
	}

	batch_native_commit :: proc (work: ^Batch_Work) -> physics.Status
	{
		native: ^Batch_Native = &work.native;
		collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(
			native.jobs[:], work.tokens[:], 0, native.publications[:], FIXED_GROUPS);
		if collection.status != .Ok || collection.count != FIXED_GROUPS
		{
			return .Invalid_Description;
		}
		for publication, index in native.publications
		{
			if publication.state != .Ready || publication.sequence != work.sequence + u64(index + 1) ||
				destruction.runtime_cut_prepare(&work.world, &native.metadata, publication, work.tokens[index],
					work.parents[index], physics.material_default(), &native.cut) != .Ok
			{
				return .Invalid_Description;
			}
			commit_status: destruction.Runtime_Cut_Status = destruction.runtime_cut_commit(
				&work.world, &native.cut, work.tokens[index], &native.output);
			if native.cut.state == .Active
			{
				work.parents[index] = physics.body_handle_invalid();
			}
			if commit_status != .Ok
			{
				return .Invalid_Description;
			}
			if native.output.event_count != 1 || native.output.fragment_count != 2
			{
				return .Invalid_Description;
			}
			status: destruction.Runtime_Cut_Status;
			native.maps[index], status = destruction.runtime_cut_take_bodies(&native.cut, native.entries[index][:]);
			if status != .Ok || destruction.replacement_output_release(&work.world, &native.output) != .Ok
			{
				return .Shape_In_Use;
			}
			for entry, side in native.maps[index].entries
			{
				work.children[index][side] = entry.body;
			}
		}
		work.sequence += FIXED_GROUPS;
		return .Ok;
	}

	batch_native_hull :: proc (work: ^Batch_Work, index, side: int) -> ^cooking.Cooked_Hull
	{
		return &work.native.jobs[index].result.front.cooked if side == 0 else &work.native.jobs[index].result.back.cooked;
	}

	batch_native_retire :: proc (work: ^Batch_Work) -> physics.Status
	{
		for &mapping, index in work.native.maps
		{
			for side in 0 ..< 2
			{
				if destruction.body_map_remove(&work.world, &mapping, destruction.Component_ID(side)) != .Ok
				{
					return .Shape_In_Use;
				}
			}
			if destruction.fracture_job_release(&work.native.jobs[index]) != .Ok ||
				physics.shape_remove(&work.world, work.shapes[index]) != .Ok
			{
				return .Shape_In_Use;
			}
			work.shapes[index] = physics.shape_handle_invalid();
		}
		return .Ok;
	}

	batch_native_destroy :: proc (work: ^Batch_Work) -> physics.Status
	{
		native: ^Batch_Native = &work.native;
		if native.cut.state == .Active && destruction.runtime_cut_destroy(&work.world, &native.cut) != .Ok
		{
			return .Shape_In_Use;
		}
		if native.cut.state != .Empty && destruction.runtime_cut_discard(&work.world, &native.cut) != .Ok ||
			native.output.event_count > 0 && destruction.replacement_output_release(&work.world, &native.output) != .Ok
		{
			return .Shape_In_Use;
		}
		for &mapping, index in native.maps
		{
			for side in 0 ..< len(mapping.entries)
			{
				if destruction.body_map_remove(&work.world, &mapping, destruction.Component_ID(side)) != .Ok
				{
					return .Shape_In_Use;
				}
			}
			if destruction.fracture_job_release(&native.jobs[index]) != .Ok
			{
				return .Shape_In_Use;
			}
		}
		for &lane in native.lanes
		{
			if lane.worker.ctx.state == .Ready && destruction.fracture_worker_destroy(&lane.worker) != .Ok
			{
				return .Shape_In_Use;
			}
		}
		delete(native.lanes, work.allocator);
		if native.metadata.state == .Ready && cooking.cooking_context_destroy(&native.metadata) != .Ok
		{
			return .Shape_In_Use;
		}
		return .Ok;
	}
}
