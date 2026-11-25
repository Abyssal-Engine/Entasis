package container

import workload "entasis_tools:benchmark/workload"

import container_fixture "entasis_tools:benchmark/fixtures/container"

import "core:fmt"
import "core:os"
import "core:time"
import observation "entasis_tools:physics/observation"
import replay "entasis_tools:physics/replay"
import scene "entasis_tools:physics/scene"
import physics "entasis:physics"
import observations "entasis_tools:benchmark/quality"

measure_world :: proc(owner: ^container_fixture.Benchmark_Owner, q: ^observations.Qualification) -> (container_fixture.Benchmark_Result, container_fixture.Benchmark_Sample)
{
	when workload.RECORDING_ENABLED
	{
		return measure_recorded_world(owner, q);
	}
	else
	{
	if owner.options.verify == .On
	{
		return measure_verified_world(owner, q);
	}
	start := time.tick_now();
	result := step_world(owner, owner.options.steps, .Measured, q);
	end := time.tick_now();
	if result.status != .Ok
	{
		return result, {};
	}
	sample := container_fixture.Benchmark_Sample{elapsed_ms=f64(time.tick_diff(start, end))/1e6};
	if sample.elapsed_ms <= 0 ||
	transmute(u64)sample.elapsed_ms & 0x7ff0_0000_0000_0000 == 0x7ff0_0000_0000_0000
	{
		return {status=.Validation_Failed, phase=.Measured}, {};
	}
	result = container_fixture.benchmark_validate(owner, &sample);
	when HULL_STATE_DUMP
	{
		if result.status == .Ok
		{
			result.status = benchmark_write_final_state(owner, owner.options.output);
		}
	}
	return result, sample;
	}
}

execute_case :: proc(
owner: ^container_fixture.Benchmark_Owner, pool: ^physics.Buffer_Pool, options: workload.Options, q: ^observations.Qualification,
) -> (container_fixture.Benchmark_Result, container_fixture.Benchmark_Sample)
{
	result := container_fixture.benchmark_owner_create(owner, pool, options);
	if result.status != .Ok
	{
		return result, {};
	}
	if container_fixture.benchmark_assess(owner, q, .Warmup_Construction, 0) != .Ok
	{
		return {status=.Validation_Failed}, {};
	}
	result = step_world(owner, options.warmup_steps, .Warmup, q);
	release_status := container_fixture.benchmark_owner_destroy(owner);
	if release_status != .Ok
	{
		if result.release_status == .Ok
		{
			result.release_status = release_status;
		}
		if result.status == .Ok
		{
			result.status = .Release_Failed;
		}
	}
	if result.status != .Ok
	{
		return result, {};
	}
	result = container_fixture.benchmark_owner_create(owner, pool, options);
	if result.status != .Ok
	{
		return result, {};
	}
	if container_fixture.benchmark_assess(owner, q, .Construction, 0) != .Ok
	{
		return {status=.Validation_Failed}, {};
	}
	return measure_world(owner, q);
}

run_benchmark :: proc(options: workload.Options, parameters: string) -> container_fixture.Benchmark_Result
{
	q: observations.Qualification;
	defer observations.qualification_destroy(&q);
	if observations.qualification_create(&q, container_fixture.benchmark_qualification_configuration(options), options.verify) != nil
	{
		return {status=.Allocation_Failed};
	}
	pool: physics.Buffer_Pool;
	pool_status := physics.buffer_pool_init(&pool, container_fixture.POOL_MINIMUM_BLOCK_SIZE);
	if pool_status != .Ok
	{
		return {status=.Allocation_Failed, physics_status=pool_status};
	}
	owner: container_fixture.Benchmark_Owner;
	result, sample := execute_case(&owner, &pool, options, &q);
	if result.status == .Ok
	{
		observations.qualification_complete(&q);
		sample.physical = q.result;
	}
	release_status := container_fixture.benchmark_owner_destroy(&owner);
	pool_status = physics.buffer_pool_destroy(&pool);
	if release_status == .Ok
	{
		release_status = pool_status;
	}
	if release_status != .Ok
	{
		if result.release_status == .Ok
		{
			result.release_status = release_status;
		}
		if result.status == .Ok
		{
			result.status = .Release_Failed;
		}
	}
	if result.status == .Ok
	{
		result.status = workload.write_result(options, parameters, sample);
	}
	if result.status == .Ok && q.result.status == .Fail
	{
		fmt.eprintfln("physical_failed reason=%s phase=%s step=%d body=%d value_m=%.9f", observations.physical_reason_text(q.result.reason),
			observations.assessment_phase_text(q.result.first.phase), q.result.first.step, q.result.first.body, q.result.first.value);
		result.status = .Physical_Failed;
	}
	return result;
}


HULL_STATE_DUMP :: #config(ENTASIS_HULL_STATE_DUMP, false);
step_world :: #force_inline proc(
owner: ^container_fixture.Benchmark_Owner,
step_count: int,
phase: workload.Step_Phase,
q: ^observations.Qualification,
) -> container_fixture.Benchmark_Result
{
	timestep := 1 / f32(owner.options.timestep_hz);
	stage_totals: [len(physics.Profile_Stage)]i64;
	_ = stage_totals;
	_ = fmt.printfln;
	for step_index in 0 ..< step_count
	{
		step_status := physics.world_step(&owner.world, timestep);
		if step_status != .Ok
		{
			return {
				status=.Step_Failed,
				physics_status=step_status,
				phase=phase,
				failed_step=step_index + 1,
			};
		}
		if container_fixture.benchmark_assess(owner, q, .Warmup if phase == .Warmup else .Measured, step_index+1) != .Ok
		{
			return {status=.Validation_Failed, phase=phase, failed_step=step_index+1};
		}
		when container_fixture.HULL_PROFILE
		{
			profile, profile_status := physics.world_profile_snapshot(&owner.world);
			if profile_status != .Ok
			{
				return {status=.Validation_Failed, physics_status=profile_status, phase=phase};
			}
			for stage in physics.Profile_Stage
			{
				stage_totals[stage] += profile.stage_durations_nanoseconds[stage];
			}
			if (step_index + 1) % 30 == 0
			{
				fmt.printfln("profile_progress phase=%v step=%d", phase, step_index + 1);
			}
		}
	}
	when container_fixture.HULL_PROFILE
	{
		for stage in physics.Profile_Stage
		{
			fmt.printfln("profile_stage phase=%v stage=%s total_ms=%.6f", phase,
			physics.profile_stage_text(stage), f64(stage_totals[stage]) / 1e6);
		}
	}
	return {status=.Ok, physics_status=.Ok, phase=phase};
}

// diagnostic export is outside the timed region and excludes all struct padding
benchmark_write_final_state :: proc(owner: ^container_fixture.Benchmark_Owner, output_path: string) -> container_fixture.Case_Status
{
	rows, allocation_error := make([][14]u32, len(owner.bodies));
	if allocation_error != nil
	{
		return .Allocation_Failed;
	}
	defer delete(rows);
	for handle, i in owner.bodies
	{
		body, status := physics.body_get(&owner.world, handle);
		if status != .Ok
		{
			return .Validation_Failed;
		}
		p, q, v, w := body.pose.position, body.pose.orientation, body.velocity.linear, body.velocity.angular;
		rows[i] = {
			u32(handle.value),
			transmute(u32)p.x, transmute(u32)p.y, transmute(u32)p.z,
			transmute(u32)q.x, transmute(u32)q.y, transmute(u32)q.z, transmute(u32)q.w,
			transmute(u32)v.x, transmute(u32)v.y, transmute(u32)v.z,
			transmute(u32)w.x, transmute(u32)w.y, transmute(u32)w.z,
		};
	}
	file, error := os.open(fmt.tprintf("%s.state", output_path), {.Write, .Create, .Trunc}, os.Permissions_Default_File);
	if error != nil || file == nil
	{
		return .Validation_Failed;
	}

	bytes := ([^]u8)(&rows[0])[:len(rows) * size_of(rows[0])];
	written, write_error := os.write(file, bytes);
	close_error := os.close(file);
	if write_error != nil || written != len(bytes) || close_error != nil
	{
		return .Validation_Failed;
	}
	return .Ok;
}

main :: proc()
{
	options, diagnostic := workload.parse_options(.Container, os.args[1:]);
	if len(diagnostic) != 0
	{
		fmt.eprintfln("invalid benchmark option: %s", diagnostic);
		os.exit(2);
	}
	parameter_buffer: [workload.PARAMETER_CAPACITY]byte;
	parameters, status := workload.canonical_parameters(options, parameter_buffer[:]);
	if status != .Ok
	{
		fmt.eprintln("cannot format benchmark parameters");
		os.exit(2);
	}
	result := run_benchmark(options, parameters);
	if result.status != .Ok
	{
		fmt.eprintfln("benchmark_failed status=%v physics_status=%v phase=%v failed_step=%d release_status=%v",
		result.status, result.physics_status, result.phase, result.failed_step, result.release_status);
		os.exit(2);
	}
}

Measured_Observation :: observation.Observation;
Measured_Writer :: replay.Writer;
Recording_Status :: scene.Status;

when workload.RECORDING_ENABLED
{
measure_recorded_world :: proc(owner: ^container_fixture.Benchmark_Owner, q: ^observations.Qualification) -> (container_fixture.Benchmark_Result, container_fixture.Benchmark_Sample)
{
	recording: workload.Recording_Options = owner.options.recording;
	parameter_buffer: [workload.PARAMETER_CAPACITY]u8;
	parameters, admission := workload.canonical_parameters(owner.options, parameter_buffer[:]);
	if admission != .Ok
	{
		return {status=.Validation_Failed}, {};
	}
	settings: string = fmt.tprintf("%s;workers=%d", parameters, owner.options.worker_count);
	o: Measured_Observation = {budget=recording.budget};
	defer observation.observation_destroy(&o);
	w: Measured_Writer;
	defer replay.writer_close(&w);
	status: Recording_Status = observation.observation_create(&o, &owner.world, owner.bodies);
	if status != .Ok
	{
		return {status=.Validation_Failed}, {};
	}
	status = observation.observation_read(&o, &owner.world);
	if status != .Ok
	{
		return {status=.Validation_Failed}, {};
	}
	metadata: scene.Metadata = {scenario="benchmark/container", source="measured benchmark", revision=workload.SOURCE_REVISION,
		compiler=ODIN_VERSION, host=fmt.tprintf("%v", ODIN_OS), configuration=workload.BUILD_CONFIGURATION, components=workload.BENCHMARK_COMPONENTS,
		settings=settings, settings_state=.Available, axis=.Physics, timestep=1/f32(owner.options.timestep_hz)};
	status = replay.writer_open(&w, recording.output, metadata, replay.Compression(recording.compression), recording.budget-observation.observation_bytes(&o));
	if status != .Ok || replay.writer_frame(&w, &o.packet) != .Ok
	{
		return {status=.Validation_Failed}, {};
	}
	elapsed: i64;
	for step_index in 0 ..< owner.options.steps
	{
		start: time.Tick = time.tick_now();
		physics_status: physics.Status;
		physics_status = physics.world_step(&owner.world, 1/f32(owner.options.timestep_hz));
		end: time.Tick = time.tick_now();
		if physics_status != .Ok
		{
			return {status=.Validation_Failed}, {};
		}
		elapsed += i64(time.tick_diff(start, end));
		if container_fixture.benchmark_assess(owner, q, .Measured, step_index+1) != .Ok
		{
			return {status=.Validation_Failed}, {};
		}
		o.budget = recording.budget-replay.writer_bytes(&w);
		status = observation.observation_read(&o, &owner.world);
		o.packet.frame.tick = u64(step_index+1);
		o.packet.frame.phase = .Completed if step_index+1 == owner.options.steps else .Active;
		w.budget = recording.budget-observation.observation_bytes(&o);
		if status != .Ok || replay.writer_frame(&w, &o.packet) != .Ok
		{
			return {status=.Validation_Failed}, {};
		}
	}
	sample: container_fixture.Benchmark_Sample = {elapsed_ms=f64(elapsed)/1e6};
	result: container_fixture.Benchmark_Result = container_fixture.benchmark_validate(owner, &sample);
	if result.status != .Ok || replay.writer_finish(&w, .Completed) != .Ok
	{
		return {status=.Validation_Failed}, {};
	}
	return result, sample;
}
}

measure_verified_world :: proc(owner: ^container_fixture.Benchmark_Owner, q: ^observations.Qualification) -> (container_fixture.Benchmark_Result, container_fixture.Benchmark_Sample)
{
	elapsed: i64;
	for step: int = 1; step <= owner.options.steps; step += 1
	{
		start: time.Tick = time.tick_now();
		status: physics.Status = physics.world_step(&owner.world, 1/f32(owner.options.timestep_hz));
		end: time.Tick = time.tick_now();
		if status != .Ok
		{
			return {status=.Step_Failed, physics_status=status, phase=.Measured, failed_step=step}, {};
		}
		elapsed += i64(time.tick_diff(start, end));
		if container_fixture.benchmark_assess(owner, q, .Measured, step) != .Ok
		{
			return {status=.Validation_Failed}, {};
		}
	}
	sample: container_fixture.Benchmark_Sample = {elapsed_ms=f64(elapsed)/1e6};
	if sample.elapsed_ms <= 0
	{
		return {status=.Validation_Failed}, {};
	}
	return container_fixture.benchmark_validate(owner, &sample), sample;
}
