// matched production cuts: setup/reset and validation are outside every timer
package destruction_benchmark

import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"
import "core:time"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import threading "entasis:threading"
import workload "entasis_tools:benchmark/workload"

DESTRUCTION_API :: #config(ENTASIS_DESTRUCTION_API, "session");
#assert(DESTRUCTION_API == "lowlevel" || DESTRUCTION_API == "session");
Batch_Execution :: enum u8
{
	Caller,
	Mailbox,
}
Batch_Stage :: enum u8
{
	Admission,
	Execution,
	Commit,
	Retirement,
}
Batch_Work :: struct
{
	tracker: mem.Tracking_Allocator,
	allocator: mem.Allocator,
	source: cooking.Cooking_Context,
	pool: physics.Buffer_Pool,
	world: physics.World,
	dispatcher: threading.Thread_Dispatcher,
	workers: int,
	hulls: [FIXED_GROUPS]cooking.Cooked_Hull,
	shapes: [FIXED_GROUPS]physics.Shape_Handle,
	parents: [FIXED_GROUPS]physics.Body_Handle,
	before: [FIXED_GROUPS]physics.Body_State,
	children: [FIXED_GROUPS][2]physics.Body_Handle,
	tokens: [FIXED_GROUPS]destruction.Fracture_Token,
	child_tokens: [FIXED_GROUPS][2]destruction.Fracture_Token,
	native: Batch_Native,
	sequence: u64,
}
Batch_Sample :: struct
{
	stage_ns: [Batch_Stage]i64,
	stage_allocations: [Batch_Stage]i64,
	stage_growth: [Batch_Stage]i64,
	setup_ns, validation_ns: i64,
	owner_join_wait_ns: i64,
	tail_worker_imbalance_ns: f64,
	passes, warmups, calls, replacements, bodies: int,
	digest: u64,
	peak_bytes, retained_bytes, final_bytes: i64,
	maximum_mass_error, maximum_center_error, maximum_tensor_error, maximum_motion_error: f64,
}
BATCH_LIMITS :: destruction.Fracture_Limits{points=256, faces=128, indices=2048,
	cut_depth=2, fragments=2, output_bytes=1 << 20, working_bytes=1 << 20};
BATCH_PLANE :: cooking.Convex_Clip_Plane{normal={1, 0, 0}, offset=0.137};

batch_init :: proc (work: ^Batch_Work, workers, passes: int) -> physics.Status
{
	if workers < 1 || workers > 32 || passes < 1 || passes > FIXED_WARMUPS + FIXED_PASSES
	{
		return .Invalid_Argument;
	}
	work.workers = workers;
	for index in 0 ..< FIXED_GROUPS
	{
		work.shapes[index] = physics.shape_handle_invalid();
		work.parents[index] = physics.body_handle_invalid();
	}
	mem.tracking_allocator_init(&work.tracker, context.allocator);
	work.allocator = mem.tracking_allocator(&work.tracker);
	if cooking.cooking_context_init_with_allocator(&work.source, work.allocator, 4096) != .Ok ||
		physics.buffer_pool_init_with_allocator(&work.pool, work.allocator, 4096, 1) != .Ok ||
		threading.thread_dispatcher_initialize(&work.dispatcher, workers) != .Ok
	{
		return .Capacity_Missing;
	}
	description: physics.World_Description = physics.world_description_default();
	description.allocator = work.allocator;
	description.gravity = {};
	description.threading.worker_count = 1;
	description.capacity.bodies = FIXED_GROUPS * 3;
	description.capacity.shapes_per_type = FIXED_GROUPS * 3;
	if physics.world_init_with_pool_and_allocation_scope(&work.world, description, &work.pool, .All_Owned) != .Ok
	{
		return .Capacity_Missing;
	}
	for &hull, index in work.hulls
	{
		cloud: Fixed_Group;
		fixed_geometry_cloud(index, &cloud);
		status: physics.Status;
		hull, status = cooking.cook_hull(&work.source, cloud.points[:cloud.point_count]);
		if status != .Ok
		{
			return status;
		}
	}
	return batch_native_init(work, passes);
}

batch_reset :: proc (work: ^Batch_Work) -> physics.Status
{
	for &hull, index in work.hulls
	{
		status: physics.Status;
		work.shapes[index], status = physics.shape_import_convex_hull(&work.world, &hull.hull);
		if status != .Ok
		{
			return status;
		}
		inertia: physics.Body_Inertia;
		inertia, status = simulation.convex_hull_inertia(&hull.hull, 4);
		if status != .Ok
		{
			return status;
		}
		angle: f64 = 0.015 * f64(index);
		work.before[index] = physics.body_dynamic(work.shapes[index], inertia,
			physics.pose({f32(index % 8) * 4, 7, f32(index / 8) * 4},
				{0, f32(math.sin(angle)), 0, f32(math.cos(angle))}),
			physics.velocity({0.1, -0.2, 0.3}, {0.02, 0.03, -0.015}), physics.body_activity(-1, 255));
		work.parents[index], status = physics.body_add(&work.world, work.before[index]);
		if status != .Ok
		{
			return status;
		}
	}
	return batch_native_reset(work);
}

batch_destroy :: proc (work: ^Batch_Work) -> physics.Status
{
	status: physics.Status = batch_native_destroy(work);
	if status != .Ok
	{
		return status;
	}
	for index in 0 ..< FIXED_GROUPS
	{
		if work.parents[index] != physics.body_handle_invalid() && physics.body_remove(&work.world, work.parents[index]) != .Ok ||
			work.shapes[index] != physics.shape_handle_invalid() && physics.shape_remove(&work.world, work.shapes[index]) != .Ok
		{
			return .Shape_In_Use;
		}
	}
	if work.world != nil && physics.world_destroy(&work.world) != .Ok ||
		work.pool.state == .Ready && physics.buffer_pool_destroy(&work.pool) != .Ok
	{
		return .Shape_In_Use;
	}
	for &hull in work.hulls
	{
		if hull.state == .Ready && cooking.cooked_hull_destroy(&hull) != .Ok
		{
			return .Shape_In_Use;
		}
	}
	if work.source.state == .Ready && cooking.cooking_context_destroy(&work.source) != .Ok
	{
		return .Shape_In_Use;
	}
	if threading.Dispatcher_Lifecycle(work.dispatcher.lifecycle) == .Ready &&
		threading.thread_dispatcher_shutdown(&work.dispatcher) != .Ok
	{
		return .Shape_In_Use;
	}
	return .Ok;
}

batch_pass :: proc (work: ^Batch_Work, execution: Batch_Execution, sample: ^Batch_Sample) -> physics.Status
{
	start: time.Tick = time.tick_now();
	status: physics.Status = batch_reset(work);
	sample.setup_ns += i64(time.tick_since(start));
	if status != .Ok
	{
		return status;
	}
	for stage in Batch_Stage
	{
		before: i64 = work.tracker.total_allocation_count;
		bytes_before: i64 = work.tracker.current_memory_allocated;
		start = time.tick_now();
		switch stage
		{
		case .Admission: status = batch_native_admit(work);
		case .Execution: status = batch_native_execute(work, execution);
		case .Commit: status = batch_native_commit(work);
		case .Retirement: status = batch_native_retire(work);
		}
		sample.stage_ns[stage] += i64(time.tick_since(start));
		when DESTRUCTION_API == "session"
		{
			if stage == .Execution
			{
				sample.owner_join_wait_ns += work.native.session.owner_join_wait_ns;
				sample.tail_worker_imbalance_ns += work.native.session.tail_worker_imbalance_ns;
			}
		}
		sample.stage_allocations[stage] += work.tracker.total_allocation_count - before;
		sample.stage_growth[stage] += max(i64(0), work.tracker.current_memory_allocated - bytes_before);
		if status != .Ok
		{
			fmt.eprintfln("destruction control stage=%v status=%v", stage, status);
			return status;
		}
		if stage == .Commit
		{
			start = time.tick_now();
			status = batch_validate(work, sample);
			sample.validation_ns += i64(time.tick_since(start));
			if status != .Ok
			{
				return status;
			}
		}
	}
	sample.peak_bytes = max(sample.peak_bytes, work.tracker.peak_memory_allocated);
	sample.retained_bytes = work.tracker.current_memory_allocated;
	sample.calls += FIXED_GROUPS;
	sample.replacements += FIXED_GROUPS;
	sample.bodies += FIXED_GROUPS * 2;
	stats: physics.World_Stats;
	stats, status = physics.world_stats(&work.world);
	if status != .Ok || stats.active_bodies != 0 || stats.sleeping_bodies != 0
	{
		return .Invalid_Description;
	}
	return .Ok;
}

batch_run :: proc (workers, warmups, passes: int, execution: Batch_Execution, sample: ^Batch_Sample) -> physics.Status
{
	if workers < 1 || workers > 32 || warmups < 0 || passes < 1 || warmups + passes > FIXED_WARMUPS + FIXED_PASSES
	{
		return .Invalid_Argument;
	}
	work: ^Batch_Work = new(Batch_Work);
	defer free(work);
	status: physics.Status = batch_init(work, workers, warmups + passes);
	if status == .Ok
	{
		for pass in 0 ..< warmups + passes
		{
			if pass == warmups
			{
				sample^ = {};
				work.tracker.peak_memory_allocated = work.tracker.current_memory_allocated;
			}
			status = batch_pass(work, execution, sample);
			if status != .Ok
			{
				break;
			}
		}
	}
	cleanup: physics.Status = batch_destroy(work);
	sample.final_bytes = work.tracker.current_memory_allocated;
	if cleanup == .Ok && (sample.final_bytes != 0 || len(work.tracker.allocation_map) != 0)
	{
		cleanup = .Shape_In_Use;
	}
	mem.tracking_allocator_destroy(&work.tracker);
	sample.warmups, sample.passes = warmups, passes;
	return cleanup if status == .Ok else status;
}

batch_main :: proc (args: workload.Extension_Arguments, scene: Scene, execution: Batch_Execution)
{
	sample: Batch_Sample;
	status: physics.Status = batch_run(args.workers, FIXED_WARMUPS, FIXED_PASSES, execution, &sample);
	if status != .Ok
	{
		fmt.eprintfln("destruction control status=%v api=%s", status, DESTRUCTION_API);
		os.exit(1);
	}
	file: ^os.File;
	state: workload.Extension_CSV_State;
	file, state = workload.extension_csv_open(args.output);
	defer workload.extension_csv_close(file);
	if state == .Empty
	{
		if fmt.fprintln(file, "worker_count,case_status,metric_status,physics_elapsed_ms,domain_elapsed_ms,scene,precision,phase,recipe,warmup_passes,measured_passes,group_count,measured_production_calls,work_digest,quality_status,allocation_requests,backing_growth_bytes,maximum_mass_error,maximum_center_error,maximum_tensor_error,maximum_motion_error,destruction_execution,destruction_api,replacement_count,created_bodies,peak_bytes,retained_bytes,final_bytes,admission_ms,execution_ms,commit_ms,retirement_ms,setup_ms,validation_ms,owner_join_wait_ns,tail_worker_imbalance_ns") <= 0
		{
			fmt.eprintln("destruction control CSV header write failed");
			workload.extension_csv_close(file);
			os.exit(1);
		}
	}
	elapsed, allocations, growth: i64;
	for stage in Batch_Stage
	{
		if scene == .Lifecycle_Fixed || stage == .Execution
		{
			elapsed += sample.stage_ns[stage];
			allocations += sample.stage_allocations[stage];
			growth += sample.stage_growth[stage];
		}
	}
	join_value, tail_value: string = "unavailable", "unavailable";
	join_buffer, tail_buffer: [64]byte;
	if DESTRUCTION_API == "session"
	{
		join_value = fmt.bprintf(join_buffer[:], "%d", sample.owner_join_wait_ns);
		tail_value = fmt.bprintf(tail_buffer[:], "%.12g", sample.tail_worker_imbalance_ns);
	}
	names: [Scene]string = SCENE_NAMES;
	if fmt.fprintfln(file, "%d,ok,ok,%.12g,%.12g,%s,float32,%s,mixed_thin64_x0137,%d,%d,64,%d,%d,pass,%d,%d,%.12g,%.12g,%.12g,%.12g,%s,%s,%d,%d,%d,%d,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%s,%s",
		args.workers, f64(elapsed) / 1e6, f64(elapsed) / 1e6, names[scene],
		"execution" if scene == .Batch_Fixed else "lifecycle", sample.warmups, sample.passes, sample.calls, sample.digest, allocations, growth,
		sample.maximum_mass_error, sample.maximum_center_error, sample.maximum_tensor_error, sample.maximum_motion_error,
		"caller" if execution == .Caller else "mailbox", DESTRUCTION_API, sample.replacements, sample.bodies,
		sample.peak_bytes, sample.retained_bytes, sample.final_bytes,
		f64(sample.stage_ns[.Admission]) / 1e6, f64(sample.stage_ns[.Execution]) / 1e6,
		f64(sample.stage_ns[.Commit]) / 1e6, f64(sample.stage_ns[.Retirement]) / 1e6,
		f64(sample.setup_ns) / 1e6, f64(sample.validation_ns) / 1e6, join_value, tail_value) <= 0
	{
		fmt.eprintln("destruction control CSV row write failed");
		workload.extension_csv_close(file);
		os.exit(1);
	}
	fmt.printfln("destruction control scene=%s api=%s execution=%v production_calls=%d replacements=%d final_bytes=%d",
		names[scene], DESTRUCTION_API, execution, sample.calls, sample.replacements, sample.final_bytes);
}
