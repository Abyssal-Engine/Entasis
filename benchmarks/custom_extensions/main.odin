package custom_extensions

import workload "entasis_tools:benchmark/workload"

import "core:fmt"
import "core:os"
import "core:time"
import physics "entasis:physics"

run_mode :: proc(workers, mode: int) -> Result
{
	// a separate disposable scene warms code, not the measured world's state
	warmup: Owner;
	workload.extension_require(owner_init(&warmup, workers, mode), "custom warmup create");
	for _ in 0..<WARMUP_STEPS
	{
		workload.extension_require(physics.world_step(&warmup.world, DT), "custom warmup step");
	}
	_, warmup_status := validate_owner(&warmup, mode);
	workload.extension_require(warmup_status, "custom warmup validation");
	workload.extension_require(physics.world_destroy(&warmup.world), "custom warmup destroy");
	owner: Owner;
	workload.extension_require(owner_init(&owner, workers, mode), "custom measured create");
	statuses: [MEASURED_STEPS]physics.Status;
	start: time.Tick = time.tick_now();
	for &status in statuses
	{
		status = physics.world_step(&owner.world, DT);
	}
	elapsed: f64 = f64(time.tick_diff(start, time.tick_now())) / 1e6;
	for status in statuses
	{
		workload.extension_require(status, "custom measured step");
	}
	result: Result;
	validation_status: physics.Status;
	result, validation_status = validate_owner(&owner, mode);
	workload.extension_require(validation_status, "custom measured validation");
	result.elapsed = elapsed;
	workload.extension_require(physics.world_destroy(&owner.world), "custom measured destroy");
	if elapsed <= 0
	{
		panic("invalid custom timing");
	}
	return result;
}

main :: proc()
{
	args: workload.Extension_Arguments;
	admission: workload.Admission;
	args, admission = workload.extension_arguments(os.args);
	if admission != .Ok
	{
		fmt.eprintln("usage: custom_extensions --worker-count=<n> --output=<path>");
		os.exit(2);
	}
	results: [5]Result;
	total: f64;
	for &result, mode in results
	{
		result = run_mode(args.workers, mode);
		total += result.elapsed;
	}
	when workload.BENCHMARK_COMPONENTS == "all"
	{
		body_control_results: [5]Body_Control_Result = measure_body_control_components(args.workers);
		joint_break_results: [5]Joint_Break_Component = measure_joint_break_components(args.workers);
		gravity_results: [GRAVITY_NATIVE_COUNT]Gravity_Result = measure_gravity_components(args.workers);
		c_gravity_results: [C_GRAVITY_COUNT]Gravity_Result = measure_c_gravity_components(args.workers);
	}
	file: ^os.File;
	csv_state: workload.Extension_CSV_State;
	file, csv_state = workload.extension_csv_open(args.output);
	if csv_state == .Empty
	{
		if fmt.fprint(file, "worker_count,body_count,measured_steps,case_status,metric_status,physics_elapsed_ms,benchmark_components,precision,velocity_iterations,substeps") <= 0
		{
			panic("CSV header");
		}
		for mode in MODES
		{
			if fmt.fprintf(file, ",%s_ms,%s_active_bodies,%s_constraints,%s_fallback,%s_contacts", mode, mode, mode, mode, mode) <= 0
			{
				panic("CSV header");
			}
		}
		when workload.BENCHMARK_COMPONENTS == "all"
		{
			if fmt.fprint(file, ",bc01_state,bc01_bodies,bc01_measured_steps") <= 0
			{
				panic("CSV header");
			}
			for name in BODY_CONTROL_NAMES
			{
				if fmt.fprintf(file, ",bc01_%s_submission_ms,bc01_%s_step_ms,bc01_%s_submissions,bc01_%s_active_bodies,bc01_%s_constraints,bc01_%s_position_checksum,bc01_%s_velocity_checksum,bc01_%s_world_pool_bytes,bc01_%s_worker_pool_bytes",
					name, name, name, name, name, name, name, name, name) <= 0
				{
					panic("CSV header");
				}
			}
			if fmt.fprint(file, ",bj01_state,bj01_pairs,bj01_measured_steps") <= 0
			{
				panic("CSV header");
			}
			for name in JOINT_BREAK_NAMES
			{
				if fmt.fprintf(file, ",bj01_%s_step_ms,bj01_%s_drain_ms,bj01_%s_rebuild_ms,bj01_%s_watches,bj01_%s_events,bj01_%s_constraints,bj01_%s_maximum_force,bj01_%s_world_pool_bytes,bj01_%s_worker_pool_bytes",
					name, name, name, name, name, name, name, name, name) <= 0
				{
					panic("CSV header");
				}
			}
			if fmt.fprint(file, ",gravity_state,gravity_bodies,gravity_measured_steps,c_gravity_state,c_gravity_bodies,c_gravity_measured_steps") <= 0
			{
				panic("CSV header");
			}
			for name in GRAVITY_NAMES
			{
				if fmt.fprintf(file, ",gravity_%s_step_ms,gravity_%s_active_bodies,gravity_%s_position_checksum,gravity_%s_velocity_checksum,gravity_%s_world_pool_bytes,gravity_%s_worker_pool_bytes", name, name, name, name, name, name) <= 0
				{
					panic("CSV header");
				}
			}
			for name in C_GRAVITY_NAMES
			{
				if fmt.fprintf(file, ",c_gravity_%s_step_ms,c_gravity_%s_active_bodies,c_gravity_%s_position_checksum,c_gravity_%s_velocity_checksum,c_gravity_%s_world_owned_bytes,c_gravity_%s_worker_owned_bytes,c_gravity_%s_visits,c_gravity_%s_tails", name, name, name, name, name, name, name, name) <= 0
				{
					panic("CSV header");
				}
			}
		}
		if fmt.fprintln(file) <= 0
		{
			panic("CSV header");
		}
	}
	if fmt.fprintf(file, "%d,%d,%d,ok,ok,%.9f,%s,%s,1,4", args.workers, BODY_COUNT, MEASURED_STEPS, total, workload.BENCHMARK_COMPONENTS, physics.PRECISION_NAME) <= 0
	{
		panic("CSV row");
	}
	for result in results
	{
		if fmt.fprintf(file, ",%.9f,%d,%d,%d,%d", result.elapsed, result.active_bodies, result.custom_constraints, result.fallback_constraints, result.contact_pairs) <= 0
		{
			panic("CSV row");
		}
	}
	when workload.BENCHMARK_COMPONENTS == "all"
	{
		if fmt.fprintf(file, ",Available,%d,%d", BODY_COUNT, MEASURED_STEPS) <= 0
		{
			panic("CSV row");
		}
		for result in body_control_results
		{
			if fmt.fprintf(file, ",%.9f,%.9f,%d,%d,%d,%.9f,%.9f,%d,%d", result.submission_ms, result.step_ms,
				result.submissions, result.active_bodies, result.active_constraints, result.position_checksum, result.velocity_checksum,
				result.world_pool_bytes, result.worker_pool_bytes) <= 0
			{
				panic("CSV row");
			}
		}
		if fmt.fprintf(file, ",Available,%d,%d", JOINT_BREAK_PAIR_COUNT, MEASURED_STEPS) <= 0
		{
			panic("CSV row");
		}
		for result in joint_break_results
		{
			if fmt.fprintf(file, ",%.9f,%.9f,%.9f,%d,%d,%d,%.9f,%d,%d", result.step_ms, result.drain_ms, result.rebuild_ms,
				result.watches, result.events, result.remaining_constraints, result.maximum_force, result.world_pool_bytes, result.worker_pool_bytes) <= 0
			{
				panic("CSV row");
			}
		}
		if fmt.fprintf(file, ",Available,%d,%d,Available,%d,%d", GRAVITY_BODY_COUNT, GRAVITY_MEASURED_STEPS, GRAVITY_BODY_COUNT, GRAVITY_MEASURED_STEPS) <= 0
		{
			panic("CSV row");
		}
		for result in gravity_results
		{
			if fmt.fprintf(file, ",%.9f,%d,%.9f,%.9f,%d,%d", result.step_ms, result.active_bodies, result.position_checksum, result.velocity_checksum, result.world_pool_bytes, result.worker_pool_bytes) <= 0
			{
				panic("CSV row");
			}
		}
		for result in c_gravity_results
		{
			if fmt.fprintf(file, ",%.9f,%d,%.9f,%.9f,%d,%d,%d,%d", result.step_ms, result.active_bodies, result.position_checksum, result.velocity_checksum, result.world_pool_bytes, result.worker_pool_bytes, result.visits, result.tails) <= 0
			{
				panic("CSV row");
			}
		}
	}
	if fmt.fprintln(file) <= 0
	{
		panic("CSV row");
	}
	workload.extension_csv_close(file);
}
