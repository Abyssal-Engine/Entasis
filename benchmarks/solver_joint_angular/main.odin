package solver_joint_angular

import workload "entasis_tools:benchmark/workload"
import fixture "entasis_tools:benchmark/fixtures/solver_joint_angular"

import "core:fmt"
import "core:os"
import "core:time"
import physics "entasis:physics"

execute :: proc(o: fixture.Options) -> int
{
	pool: physics.Buffer_Pool;
	if physics.buffer_pool_init(&pool, 65536, 16) != .Ok
	{
		return 1;
	}
	defer physics.buffer_pool_destroy(&pool);
	owner: fixture.Benchmark_Owner;
	defer fixture.benchmark_owner_destroy(&owner);
	result: workload.Benchmark_Result = fixture.benchmark_owner_create(&owner, &pool, o);
	if result.status != .Ok
	{
		fmt.eprintfln("ANGULAR_FIXTURE_FAILED status=%v physics=%v", result.status, result.physics_status);
		return 1;
	}
	observation: fixture.Observation = {hash=14695981039346656037};
	elapsed: f64;
	for step in 1 ..= o.steps
	{
		start: time.Tick = time.tick_now();
		status: physics.Status = physics.world_step(&owner.world, 1.0 / 60.0);
		elapsed += f64(time.tick_diff(start, time.tick_now()))/1e6;
		if status != .Ok
		{
			fmt.eprintfln("ANGULAR_STEP_FAILED step=%d status=%v", step, status);
			return 1;
		}
		if step == o.steps
		{
			if fixture.observe(&owner, step, &observation) != .Ok
			{
				return 1;
			}
		}
	}
	stats: physics.World_Stats;
	status: physics.Status;
	stats, status = physics.world_stats(&owner.world);
	if status != .Ok
	{
		return 1;
	}
	parameters: [workload.PARAMETER_CAPACITY]u8;
	observation_buffer: [1024]u8;
	csv_options: workload.Options = {worker_count=o.workers, steps=o.steps, body_count=len(owner.bodies), output=o.output};
	sample: workload.Benchmark_Sample = {stats=stats, elapsed_ms=elapsed, invalid_transform_count=observation.invalid};
	if workload.write_result(csv_options, canonical_parameters(o, parameters[:]), sample,
		","+fixture.OBSERVATION_HEADER, fmt.tprintf(",%s", fixture.observation_csv(observation, stats, observation_buffer[:])),
		"native_step_sum", .Absent, shape_count=0, constraint_count=len(owner.edges)) != .Ok
	{
		return 1;
	}
	if observation.invalid > 0 || stats.sleeping_bodies > 0
	{
		return 3;
	}
	return 0;
}

main :: proc()
{
	o: fixture.Options;
	admission: workload.Admission;
	o, admission = workload.parse_solver_angular_options(os.args[1:], .Timing);
	if admission != .Ok
	{
		os.exit(2);
	}
	os.exit(execute(o));
}
