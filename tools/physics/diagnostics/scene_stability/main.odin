package scene_stability

import workload "entasis_tools:benchmark/workload"
import command_line "entasis_tools:command_line"

import "base:runtime"
import "core:fmt"
import "core:os"
import physics "entasis:physics"
import container "entasis_tools:benchmark/fixtures/container"
import islands "entasis_tools:benchmark/fixtures/contact_islands"
import pyramid "entasis_tools:benchmark/fixtures/pyramid"
import observations "entasis_tools:benchmark/quality"

main :: proc()
{
	for argument in os.args[1:]
	{
		if argument == "--package=solver_joint_angular"
		{
			os.exit(run_quality(os.args[1:]));
		}
	}
	arguments: [64]string;
	argument_count: int;
	selected_workload: workload.Workload = .Pyramid;
	snapshot_path: string;
	sample_every: int = 60;
	seen: u8;
	for argument in os.args[1:]
	{
		if len(argument) < 3 || argument[:2] != "--"
		{
			os.exit(2);
		}
		key, value: string;
		admission: command_line.Admission;
		key, value, admission = command_line.split_once(argument[2:], '=');
		if admission != .Ok || len(value) == 0
		{
			os.exit(2);
		}
		bit: u8;
		switch key
		{
			case "package":
			bit = 1;
			package_admission: workload.Admission;
			selected_workload, package_admission = workload.workload_from_package(value);
			if package_admission != .Ok
			{
				os.exit(2);
			}
			case "snapshot":
			bit = 2;
			snapshot_path = value;
			case "sample-every":
			bit = 4;
			sample_every, admission = command_line.parse_integer(value);
			if admission != .Ok || sample_every < 1
			{
				os.exit(2);
			}
			case:
			if argument_count == len(arguments)
			{
				os.exit(2);
			}
			arguments[argument_count] = argument;
			argument_count += 1;
		}
		if bit != 0 && seen & bit != 0
		{
			os.exit(2);
		}
		seen |= bit;
	}
	if seen & 3 != 3
	{
		os.exit(2);
	}
	options: workload.Options;
	diagnostic: string;
	options, diagnostic = workload.parse_options(selected_workload, arguments[:argument_count]);
	if len(diagnostic) != 0 || options.shape != .Box || options.warmup_steps != 0 ||
		(selected_workload == .Pyramid && options.projectile_count != 0) || os.exists(options.output) ||
		os.exists(snapshot_path) || options.output == snapshot_path
	{
		fmt.eprintfln("invalid stability options: %s", diagnostic);
		os.exit(2);
	}
	pool: physics.Buffer_Pool;
	if physics.buffer_pool_init(&pool, 65536, 16) != .Ok
	{
		os.exit(1);
	}
	defer physics.buffer_pool_destroy(&pool);
	container_owner: container.Benchmark_Owner;
	island_owner: islands.Benchmark_Owner;
	pyramid_owner: pyramid.Benchmark_Owner;
	defer container.benchmark_owner_destroy(&container_owner);
	defer islands.benchmark_owner_destroy(&island_owner);
	defer pyramid.benchmark_owner_destroy(&pyramid_owner);
	world: ^physics.World;
	bodies: []physics.Body_Handle;
	if selected_workload == .Container
	{
		result: container.Benchmark_Result = container.benchmark_owner_create(&container_owner, &pool, options);
		if result.status != .Ok
		{
			os.exit(1);
		}
		world = &container_owner.world;
		bodies = container_owner.bodies;
	}
	else if selected_workload == .Contact_Islands
	{
		result: islands.Benchmark_Result = islands.benchmark_owner_create(&island_owner, &pool, options);
		if result.status != .Ok
		{
			os.exit(1);
		}
		world = &island_owner.world;
		bodies = island_owner.bodies;
	}
	else
	{
		result: pyramid.Benchmark_Result = pyramid.benchmark_owner_create(&pyramid_owner, &pool, options);
		if result.status != .Ok
		{
			os.exit(1);
		}
		world = &pyramid_owner.world;
		bodies = pyramid_owner.bodies;
	}
	q: observations.Qualification;
	defer observations.qualification_destroy(&q);
	configuration: observations.Fixture_Configuration;
	if selected_workload == .Container
	{
		configuration = container.benchmark_qualification_configuration(options);
	}
	else if selected_workload == .Contact_Islands
	{
		configuration = islands.benchmark_qualification_configuration(options);
	}
	else
	{
		configuration = pyramid.benchmark_qualification_configuration(options);
	}
	if observations.qualification_create(&q, configuration, options.verify) != nil
	{
		os.exit(1);
	}
	initial: []physics.Vector3;
	allocation_error: runtime.Allocator_Error;
	initial, allocation_error = make([]physics.Vector3, len(bodies));
	if allocation_error != nil
	{
		os.exit(1);
	}
	defer delete(initial);
	for body, index in bodies
	{
		state: physics.Body_State;
		status: physics.Status;
		state, status = physics.body_get(world, body);
		if status != .Ok
		{
			os.exit(1);
		}
		initial[index] = state.pose.position;
	}
	file, snapshot: ^os.File;
	file_error: os.Error;
	file, file_error = os.open(options.output, {.Write, .Create, .Excl});
	if file_error != nil
	{
		os.exit(1);
	}
	snapshot, file_error = os.open(snapshot_path, {.Write, .Create, .Excl});
	if file_error != nil
	{
		os.exit(1);
	}
	if write_header(file) != .Ok
	{
		fmt.eprintln("STABILITY_OUTPUT_FAILED stage=header");
		os.exit(1);
	}
	for step: int = 0; step <= options.steps; step += 1
	{
		if step > 0
		{
			status: physics.Status = physics.world_step(world, 1 / f32(options.timestep_hz));
			if status != .Ok
			{
				fmt.eprintfln("STABILITY_STEP_FAILED step=%d status=%v", step, status);
				os.exit(1);
			}
		}
		if q.result.mode == .On
		{
			for body, index in bodies
			{
				status: physics.Status;
				q.current[index], status = physics.body_get(world, body);
				if status != .Ok
				{
					os.exit(1);
				}
			}
			if step == 0
			{
				observations.qualification_bind(&q, .Construction);
			}
			else
			{
				observations.qualification_assess(&q, .Measured, step);
			}
		}
		if step == options.steps
		{
			observations.qualification_complete(&q);
		}
		if step == 0 || step == 1 || step % sample_every == 0 || step == options.steps
		{
			if observe_scene(file, world, bodies, initial, options, step, &q) != .Ok
			{
				fmt.eprintfln("STABILITY_OBSERVATION_FAILED step=%d", step);
				os.exit(1);
			}
		}
	}
	if write_snapshot(snapshot, world, bodies) != .Ok
	{
		os.exit(1);
	}
	file_error = os.close(file);
	snapshot_error: os.Error = os.close(snapshot);
	if file_error != nil || snapshot_error != nil
	{
		fmt.eprintln("OBSERVATION_OUTPUT_FAILED stage=close");
		os.exit(1);
	}
	if q.result.status == .Fail
	{
		fmt.eprintfln("STABILITY_PHYSICAL_FAILED reason=%s phase=%s step=%d body=%d", observations.physical_reason_text(q.result.reason), observations.assessment_phase_text(q.result.first.phase), q.result.first.step, q.result.first.body);
		os.exit(2);
	}
	fmt.println("SCENE_STABILITY_COMPLETED");
}

observe_scene :: proc(file: ^os.File, world: ^physics.World, bodies: []physics.Body_Handle, initial: []physics.Vector3, options: workload.Options, step: int, q: ^observations.Qualification) -> workload.Case_Status
{
	group_count: int = 1;
	group_size: int = len(bodies);
	floor_half_size: [2]f32 = {options.floor_size[0]/2, options.floor_size[2]/2};
	if options.workload == .Container
	{
		floor_half_size = {options.container_size[0]/2, options.container_size[2]/2};
	}
	if options.workload == .Contact_Islands
	{
		group_count = options.island_grid[0] * options.island_grid[1];
		group_size = options.grid[0] * options.grid[1] * options.grid[2];
	}
	stats: physics.World_Stats;
	stats_status: physics.Status;
	stats, stats_status = physics.world_stats(world);
	if stats_status != .Ok
	{
		os.exit(1);
	}
	for group: int = 0; group < group_count; group += 1
	{
		floor_center: physics.Vector3;
		if options.workload == .Contact_Islands
		{
			floor_center.x = islands.island_origin(group % options.island_grid[0], options.island_grid[0], options.island_spacing[0]);
			floor_center.z = islands.island_origin(group / options.island_grid[0], options.island_grid[1], options.island_spacing[1]);
		}
		observation: Observation;
		for index: int = group * group_size; index < (group + 1) * group_size; index += 1
		{
			state: physics.Body_State;
			status: physics.Status;
			if q.result.mode == .On
			{
				state = q.current[index];
				status = .Ok;
			}
			else
			{
				state, status = physics.body_get(world, bodies[index]);
			}
			if status != .Ok
			{
				observation.count += 1;
				observation.invalid += 1;
				observation.initial_sum_y += f64(initial[index].y);
				continue;
			}
			observations.observe_body(&observation, state, initial[index], options.shape_size, floor_center, floor_half_size);
		}
		status: workload.Case_Status = write_observation(file, observation, step, options.timestep_hz, group, group_size, stats.active_bodies + stats.sleeping_bodies, q.result);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}
