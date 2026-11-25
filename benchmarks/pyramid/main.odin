package pyramid

import workload "entasis_tools:benchmark/workload"

import pyramid_fixture "entasis_tools:benchmark/fixtures/pyramid"

import "core:fmt"
import "core:os"
import "core:time"
import observation "entasis_tools:physics/observation"
import replay "entasis_tools:physics/replay"
import scene "entasis_tools:physics/scene"
import physics "entasis:physics"
import observations "entasis_tools:benchmark/quality"

measure_world :: proc(owner: ^pyramid_fixture.Benchmark_Owner, q: ^observations.Qualification) -> (pyramid_fixture.Benchmark_Result, pyramid_fixture.Benchmark_Sample)
{
	when workload.RECORDING_ENABLED
	{
		return measure_recorded_world(owner, q);
	}
	else
	{
	durations, allocation_error := make([]i64, owner.options.steps);
	if allocation_error != nil
	{
		return {status=.Allocation_Failed}, {};
	}
	defer delete(durations);
	timestep := 1 / f32(owner.options.timestep_hz);
	launch_step := owner.options.launch_step;
	projectile_count := owner.options.projectile_count;
	for step_index in 0 ..< owner.options.steps
	{
		start := time.tick_now();
		status := physics.Status.Ok;
		if projectile_count > 0 && step_index == launch_step
		{
			status = pyramid_fixture.benchmark_launch_projectiles(owner);
		}
		if status == .Ok
		{
			status = physics.world_step(&owner.world, timestep);
		}
		end := time.tick_now();
		if status != .Ok
		{
			return {status=.Step_Failed, physics_status=status, phase=.Measured, failed_step=step_index + 1}, {};
		}
		durations[step_index] = i64(time.tick_diff(start, end));
		if pyramid_fixture.benchmark_assess(owner, q, .Measured, step_index+1) != .Ok
		{
			return {status=.Validation_Failed}, {};
		}
	}
	sample: pyramid_fixture.Benchmark_Sample;
	for duration in durations
	{
		if duration <= 0
		{
			return {status=.Validation_Failed, phase=.Measured}, {};
		}
		sample.elapsed_ms += f64(duration) / 1_000_000;
	}
	if sample.elapsed_ms <= 0 ||
	transmute(u64)sample.elapsed_ms & 0x7ff0_0000_0000_0000 == 0x7ff0_0000_0000_0000
	{
		return {status=.Validation_Failed, phase=.Measured}, {};
	}
	result := pyramid_fixture.benchmark_validate(owner, &sample);
	return result, sample;
	}
}

execute_case :: proc(
owner: ^pyramid_fixture.Benchmark_Owner, pool: ^physics.Buffer_Pool, options: workload.Options, q: ^observations.Qualification,
) -> (pyramid_fixture.Benchmark_Result, pyramid_fixture.Benchmark_Sample)
{
	result := pyramid_fixture.benchmark_owner_create(owner, pool, options);
	if result.status != .Ok
	{
		return result, {};
	}
	if pyramid_fixture.benchmark_assess(owner, q, .Construction, 0) != .Ok
	{
		return {status=.Validation_Failed}, {};
	}
	return measure_world(owner, q);
}

run_benchmark :: proc(options: workload.Options, parameters: string) -> pyramid_fixture.Benchmark_Result
{
	q: observations.Qualification;
	defer observations.qualification_destroy(&q);
	if observations.qualification_create(&q, pyramid_fixture.benchmark_qualification_configuration(options), options.verify) != nil
	{
		return {status=.Allocation_Failed};
	}
	pool: physics.Buffer_Pool;
	pool_status := physics.buffer_pool_init(&pool, pyramid_fixture.POOL_MINIMUM_BLOCK_SIZE);
	if pool_status != .Ok
	{
		return {status=.Allocation_Failed, physics_status=pool_status};
	}
	owner: pyramid_fixture.Benchmark_Owner;
	result, sample := execute_case(&owner, &pool, options, &q);
	if result.status == .Ok
	{
		observations.qualification_complete(&q);
		sample.physical = q.result;
	}
	release_status := pyramid_fixture.benchmark_owner_destroy(&owner);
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


main :: proc()
{
	options, diagnostic := workload.parse_options(.Pyramid, os.args[1:]);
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
measure_recorded_world :: proc(owner: ^pyramid_fixture.Benchmark_Owner, q: ^observations.Qualification) -> (pyramid_fixture.Benchmark_Result, pyramid_fixture.Benchmark_Sample)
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
	metadata: scene.Metadata = {scenario="benchmark/pyramid", source="measured benchmark", revision=workload.SOURCE_REVISION,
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
		if owner.options.projectile_count > 0 && step_index == owner.options.launch_step
		{
			physics_status = pyramid_fixture.benchmark_launch_projectiles(owner);
		}
		if physics_status == .Ok
		{
			physics_status = physics.world_step(&owner.world, 1/f32(owner.options.timestep_hz));
		}
		end: time.Tick = time.tick_now();
		if physics_status != .Ok
		{
			return {status=.Validation_Failed}, {};
		}
		elapsed += i64(time.tick_diff(start, end));
		if pyramid_fixture.benchmark_assess(owner, q, .Measured, step_index+1) != .Ok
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
	sample: pyramid_fixture.Benchmark_Sample = {elapsed_ms=f64(elapsed)/1e6};
	result: pyramid_fixture.Benchmark_Result = pyramid_fixture.benchmark_validate(owner, &sample);
	if result.status != .Ok || replay.writer_finish(&w, .Completed) != .Ok
	{
		return {status=.Validation_Failed}, {};
	}
	return result, sample;
}
}
