package scene_stability

import workload "entasis_tools:benchmark/workload"
import angular "entasis_tools:benchmark/fixtures/solver_joint_angular"

import "core:fmt"
import "core:os"
import physics "entasis:physics"

run_quality :: proc(arguments: []string) -> int
{
	o: angular.Options;
	admission: workload.Admission;
	o, admission = workload.parse_solver_angular_options(arguments, .Quality);
	if admission != .Ok
	{
		return 2;
	}
	pool: physics.Buffer_Pool;
	if physics.buffer_pool_init(&pool, 65536, 16) != .Ok
	{
		return 1;
	}
	defer physics.buffer_pool_destroy(&pool);
	owner: angular.Benchmark_Owner;
	defer angular.benchmark_owner_destroy(&owner);
	result: workload.Benchmark_Result = angular.benchmark_owner_create(&owner, &pool, o);
	if result.status != .Ok
	{
		fmt.eprintfln("ANGULAR_FIXTURE_FAILED status=%v physics=%v", result.status, result.physics_status);
		return 1;
	}
	observation: angular.Observation = {hash=14695981039346656037};
	file: ^os.File;
	error: os.Error;
	file, error = os.open(o.output, {.Write, .Create, .Excl});
	if error != nil
	{
		return 1;
	}
	fmt.fprintfln(file, "step_index,%s", angular.OBSERVATION_HEADER);
	defer os.close(file);
	for step in 1 ..= o.steps
	{
		status: physics.Status = physics.world_step(&owner.world, 1.0 / 60.0);
		if status != .Ok
		{
			fmt.eprintfln("ANGULAR_STEP_FAILED step=%d status=%v", step, status);
			return 1;
		}
		if angular.observe(&owner, step, &observation) != .Ok
		{
			return 1;
		}
		if step%30 == 0 || step == o.steps
		{
			stats: physics.World_Stats;
			stats, status = physics.world_stats(&owner.world);
			if status != .Ok
			{
				return 1;
			}
			buffer: [1024]u8;
			fmt.fprintfln(file, "%d,%s", step, angular.observation_csv(observation, stats, buffer[:]));
		}
	}
	stats: physics.World_Stats;
	status: physics.Status;
	stats, status = physics.world_stats(&owner.world);
	if status != .Ok || write_angular_snapshot(&owner, o.snapshot) != .Ok
	{
		return 1;
	}
	if observation.invalid > 0 || stats.sleeping_bodies > 0
	{
		return 3;
	}
	return 0;
}

write_angular_snapshot :: proc(owner: ^angular.Benchmark_Owner, path: string) -> workload.Case_Status
{
	file: ^os.File;
	error: os.Error;
	file, error = os.open(path, {.Write, .Create, .Excl});
	if error != nil
	{
		return .Output_Failed;
	}
	defer os.close(file);
	fmt.fprintln(file, "body,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz");
	for body, index in owner.bodies
	{
		state: physics.Body_State;
		status: physics.Status;
		state, status = physics.body_get(&owner.world, body);
		if status != .Ok
		{
			return .Validation_Failed;
		}
		buffer: [1024]u8;
		line: string = fmt.bprintf(buffer[:], "%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", index,
			state.pose.position.x, state.pose.position.y, state.pose.position.z,
			state.pose.orientation.x, state.pose.orientation.y, state.pose.orientation.z, state.pose.orientation.w,
			state.velocity.linear.x, state.velocity.linear.y, state.velocity.linear.z,
			state.velocity.angular.x, state.velocity.angular.y, state.velocity.angular.z);
		written: int;
		written, error = os.write(file, transmute([]u8)line);
		if error != nil || written != len(line)
		{
			return .Output_Failed;
		}
	}
	return .Ok;
}
