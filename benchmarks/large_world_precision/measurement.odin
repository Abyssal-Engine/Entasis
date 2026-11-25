package large_world_precision

import workload "entasis_tools:benchmark/workload"

import "core:fmt"
import "core:math"
import "core:time"
import physics "entasis:physics"

step_world :: proc(
	owner: ^Benchmark_Owner,
	step_count: int,
	phase: workload.Step_Phase,
) -> workload.Benchmark_Result
{
	for step_index in 0 ..< step_count
	{
		status := physics.world_step(&owner.world, 1/f32(owner.options.timestep_hz));
		if status != .Ok
		{
			return {
				status=.Step_Failed,
				physics_status=status,
				phase=phase,
				failed_step=step_index+1,
			};
		}
	}
	return {status=.Ok, physics_status=.Ok, phase=phase};
}

export_global_positions :: #force_inline proc(owner: ^Benchmark_Owner) -> workload.Benchmark_Result
{
	checksum: f64;
	for handle, index in owner.bodies
	{
		global, global_status := candidate_body_global_position(owner, handle);
		if global_status != .Ok
		{
			return {status=.Validation_Failed, physics_status=global_status, phase=.Measured};
		}
		owner.exported_global_positions[index] = global;
		checksum += global.x*0.5 + global.y*0.25 + global.z*0.125;
	}
	owner.export_checksum += checksum;
	return {status=.Ok, physics_status=.Ok, phase=.Measured};
}

sort_frame_durations :: proc(values: []i64)
{
	for index in 1 ..< len(values)
	{
		value := values[index];
		cursor := index;
		for cursor > 0 && values[cursor-1] > value
		{
			values[cursor] = values[cursor-1];
			cursor -= 1;
		}
		values[cursor] = value;
	}
}

measure_world :: proc(owner: ^Benchmark_Owner) -> (workload.Benchmark_Result, workload.Benchmark_Sample)
{
	maintenance_interval := precision_case_maintenance_interval(owner.precision_case);
	maintenance_index: int;
	mode := owner.sampling_mode;
	if mode == .Memory
	{
		status := precision_memory_world(&owner.world, &owner.memory.initial);
		if status != .Ok
		{
			return {status=.Validation_Failed, physics_status=status}, {};
		}
		precision_memory_begin(owner.memory);
	}
	whole_start := time.tick_now();
	for step_index in 0 ..< MEASURED_STEPS
	{
		frame_start: time.Tick;
		memory_frame: Memory_Frame;
		if mode == .Instrumented
		{
			frame_start = time.tick_now();
		}
		if maintenance_interval != 0 && (step_index+1) % maintenance_interval == 0
		{
			shift := MAINTENANCE_SHIFT;
			if maintenance_index % 2 != 0
			{
				shift = {-shift.x, -shift.y, -shift.z};
			}
			maintenance_start: time.Tick;
			maintenance_allocations: i64;
			if mode == .Instrumented
			{
				maintenance_start = time.tick_now();
			}
			if mode == .Memory
			{
				maintenance_allocations = owner.memory.tracker.total_allocation_count;
			}
			status := physics.world_shift_origin(&owner.world, &owner.frame, shift);
			if mode == .Instrumented
			{
				owner.maintenance_nanoseconds[step_index] = i64(time.tick_diff(maintenance_start, time.tick_now()));
			}
			if mode == .Memory
			{
				memory_frame.maintenance_allocations = owner.memory.tracker.total_allocation_count-maintenance_allocations;
			}
			if status != .Ok
			{
				return {status=.Step_Failed, physics_status=status, phase=.Measured, failed_step=step_index+1}, {};
			}
			owner.maintenance_count += 1;
			maintenance_index += 1;
		}
		if mode == .Engine_Only
		{
			frame_start = time.tick_now();
		}
		status := physics.world_step(&owner.world, 1/f32(owner.options.timestep_hz));
		if mode == .Engine_Only
		{
			owner.frame_nanoseconds[step_index] = i64(time.tick_diff(frame_start, time.tick_now()));
		}
		if status != .Ok
		{
			return {status=.Step_Failed, physics_status=status, phase=.Measured, failed_step=step_index+1}, {};
		}
		export_result := export_global_positions(owner);
		if export_result.status != .Ok
		{
			return export_result, {};
		}
		if mode == .Instrumented
		{
			owner.frame_nanoseconds[step_index] = i64(time.tick_diff(frame_start, time.tick_now()));
		}
		if mode == .Memory
		{
			memory_status := precision_memory_world(&owner.world, &memory_frame);
			if memory_status != .Ok
			{
				return {status=.Validation_Failed, physics_status=memory_status}, {};
			}
			precision_memory_record(owner.memory, memory_frame);
		}
	}
	whole_end := time.tick_now();
	sample := workload.Benchmark_Sample{elapsed_ms=f64(time.tick_diff(whole_start, whole_end))/1e6};
	if mode == .Instrumented || mode == .Engine_Only
	{
		sampling_summarize(owner, MEASURED_STEPS);
		maintenance_max: i64;
		engine_total: i64;
		for duration, index in owner.frame_nanoseconds
		{
			engine_total += duration;
			maintenance_max = max(maintenance_max, owner.maintenance_nanoseconds[index]);
		}
		owner.maintenance_max_ms = f64(maintenance_max)/1e6;
		if mode == .Engine_Only
		{
			sample.elapsed_ms = f64(engine_total)/1e6;
		}
	}
	if sample.elapsed_ms <= 0 || math.is_nan(sample.elapsed_ms) || math.is_inf(sample.elapsed_ms, 0)
	{
		return {status=.Validation_Failed, phase=.Measured}, {};
	}
	result := benchmark_validate(owner, &sample);
	if result.status == .Ok && (mode == .Instrumented || mode == .Engine_Only)
	{
		for duration, frame_index in owner.frame_nanoseconds
		{
			maintenance_duration := owner.maintenance_nanoseconds[frame_index];
			fmt.printfln("precision_frame candidate=%s case=%s sampling=%s frame=%d elapsed_ms=%.9f maintenance=%d maintenance_elapsed_ms=%.9f",
				PRECISION_CANDIDATE, precision_case_text(owner.precision_case), sampling_mode_text(mode),
				frame_index+1, f64(duration)/1e6,
				1 if maintenance_interval != 0 && (frame_index+1)%maintenance_interval == 0 else 0,
				f64(maintenance_duration)/1e6);
		}
	}
	if mode == .Memory
	{
		precision_memory_emit(owner.memory, size_of(Benchmark_Storage)+size_of(Benchmark_Owner));
	}
	return result, sample;
}

query_local_measure :: proc(owner: ^Benchmark_Owner) -> (workload.Benchmark_Result, workload.Benchmark_Sample)
{
	owner.export_checksum = 0;
	mode := owner.sampling_mode;
	if mode == .Memory
	{
		frame: Memory_Frame;
		status := precision_memory_world(&owner.world, &frame);
		if status != .Ok
		{
			return {status=.Validation_Failed, physics_status=status}, {};
		}
		owner.memory.initial = frame;
		precision_memory_begin(owner.memory);
	}
	whole_start := time.tick_now();
	for pass_index in 0 ..< QUERY_PASS_COUNT
	{
		pass_start: time.Tick;
		if mode == .Instrumented
		{
			pass_start = time.tick_now();
		}
		result := query_local_execute(owner, QUERY_COUNT, .Measured);
		if result.status != .Ok
		{
			result.failed_step = pass_index+1;
			return result, {};
		}
		if mode == .Instrumented
		{
			owner.frame_nanoseconds[pass_index] = i64(time.tick_diff(pass_start, time.tick_now()));
		}
		if mode == .Memory
		{
			frame: Memory_Frame;
			status := precision_memory_world(&owner.world, &frame);
			if status != .Ok
			{
				return {status=.Validation_Failed, physics_status=status}, {};
			}
			precision_memory_record(owner.memory, frame);
		}
	}
	whole_end := time.tick_now();
	sample := workload.Benchmark_Sample{
		elapsed_ms=f64(time.tick_diff(whole_start, whole_end))/1e6,
	};
	if sample.elapsed_ms <= 0 || math.is_nan(sample.elapsed_ms) || math.is_inf(sample.elapsed_ms, 0)
	{
		return {status=.Validation_Failed, phase=.Measured}, {};
	}
	if mode == .Instrumented
	{
		sampling_summarize(owner, QUERY_PASS_COUNT);
	}
	result := benchmark_validate(owner, &sample);
	if result.status == .Ok && mode == .Instrumented
	{
		for duration, pass_index in owner.frame_nanoseconds[:QUERY_PASS_COUNT]
		{
			fmt.printfln("precision_query_pass candidate=%s case=queries-local pass=%d elapsed_ms=%.9f queries_per_family=%d families=4",
				PRECISION_CANDIDATE, pass_index+1, f64(duration)/1e6, QUERY_COUNT);
		}
	}
	if mode == .Memory
	{
		precision_memory_emit(owner.memory, size_of(Benchmark_Storage)+size_of(Benchmark_Owner)+size_of(Query_Local_Storage));
	}
	return result, sample;
}
