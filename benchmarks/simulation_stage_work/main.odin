package simulation_stage_work

import simulation "entasis:internal/simulation"

import workload "entasis_tools:benchmark/workload"

import "core:fmt"
import "core:os"
import "core:slice"
import physics "entasis:physics"

write_result :: proc(run: ^Run) -> int
{
	file: ^os.File;
	error: os.Error;
	file, error = os.open(run.options.output, {.Write, .Append, .Create});
	if error != nil
	{
		return 1;
	}
	defer os.close(file);
	size: i64;
	size, error = os.file_size(file);
	if error != nil
	{
		return 1;
	}
	if size == 0
	{
		fmt.fprintln(file, "case_status,metric_status,worker_count,stage,fixture,motion,bodies,statics,measured_passes,warmup_passes,fixed_elapsed_ms,pass_ms,physics_status,quality_coverage,quality_failures,pair_count,manifold_count,contact_points,pool_capacity_before,pool_capacity_after,worker_pool_capacity_before,worker_pool_capacity_after,precision,benchmark_parameters");
	}
	case_status, metric_status, physics_status: string = "ok", "ok", "pass";
	exit_code: int;
	if run.completed != MEASURED_FRAMES || run.elapsed_ms <= 0 || run.status != .Ok
	{
		case_status = "failed";
		metric_status = "failed";
		exit_code = 3;
	}
	if run.failures != 0 || run.completed != MEASURED_FRAMES
	{
		physics_status = "fail";
		if exit_code == 0
		{
			exit_code = 2;
		}
	}
	mean: f64;
	if run.completed > 0
	{
		mean = run.elapsed_ms/f64(run.completed);
	}
	bodies, statics := len(run.initial), len(run.statics);
	geometry: string = "geometry=unit-axis-boxes";
	region: string = "selected-native-stage";
	if run.options.fixture in BREACH_FIXTURES
	{
		bodies, statics = len(run.breach.input.bodies), len(run.breach.input.statics);
		region = "native-narrow-phase-call";
		geometry = fmt.tprintf("geometry=registered-native-compounds;source-step=%d;active=%d;sleeping=%d;quality=parent-pairs-and-directed-compound-boundaries",
			run.breach.input.source_step, run.breach.awake, run.breach.sleeping);
		breach_print_observations(run);
		if run.completed != 0
		{
			values := run.durations_ms[:run.completed];
			slice.sort(values);
			fmt.printfln("NARROW_PHASE_CALL_MS workers=%d pid=%d count=%d mean=%.9f median=%.9f p95=%.9f max=%.9f",
				run.options.workers, os.get_pid(), len(values), mean, (values[(len(values)-1)/2]+values[len(values)/2])/2,
				values[(95*len(values)+99)/100-1], values[len(values)-1]);
		}
	}
	fmt.fprintfln(file, "%s,%s,%d,%s,%s,%s,%d,%d,%d,%d,%.9f,%.9f,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%s,\"workload=simulation_stage_work;stage=%s;fixture=%s;motion=%s;bodies=%d;statics=%d;region=%s;warmup-passes=%d;measured-passes=%d;timestep-hz=60;history=persistent-prescribed;capacity-window=measured-frame;%s\"",
		case_status, metric_status, run.options.workers, stage_text(run.options.stage), fixture_text(run.options.fixture), motion_text(run.options.motion),
		bodies, statics, MEASURED_FRAMES, WARMUP_FRAMES, run.elapsed_ms, mean,
		physics_status, run.completed, run.failures, run.pair_count, run.manifold_count, run.contact_points,
		run.pool_before, run.pool_after, run.worker_before, run.worker_after, simulation.PRECISION_NAME,
		stage_text(run.options.stage), fixture_text(run.options.fixture), motion_text(run.options.motion), bodies, statics, region, WARMUP_FRAMES, MEASURED_FRAMES, geometry);
	fmt.printfln("STAGE_WORK_COMPLETE stage=%s fixture=%s motion=%s frames=%d/%d quality_failures=%d first_failure=%d status=%v exit_code=%d",
		stage_text(run.options.stage), fixture_text(run.options.fixture), motion_text(run.options.motion), run.completed, MEASURED_FRAMES,
		run.failures, run.first_failure, run.status, exit_code);
	return exit_code;
}

work_run :: proc(o: Options) -> int
{
	run: Run;
	defer run_destroy(&run);
	grid: [3]int = {25, 16, 25};
	groups: [2]int = {1, 1};
	if o.fixture == .Islands
	{
		grid = {5, 8, 5};
		groups = {10, 5};
	}
	run.status = run_create(&run, o, grid, groups);
	if run.status != .Ok
	{
		fmt.eprintfln("STAGE_WORK_CREATE_FAILED status=%v", run.status);
		return 3;
	}
	for _ in 0 ..< WARMUP_FRAMES+MEASURED_FRAMES
	{
		status: physics.Status = run_step(&run);
		if status != .Ok
		{
			run.status = status;
			fmt.eprintfln("STAGE_WORK_STRUCTURAL_FAILURE frame=%d status=%v", run.frame_index, status);
			if run.first_failure == 0
			{
				run.first_failure = run.frame_index+1;
			}
			break;
		}
	}
	return write_result(&run);
}

main :: proc()
{
	o: Options;
	status: workload.Admission;
	o, status = parse_options(os.args[1:]);
	if status != .Ok
	{
		fmt.eprintln("STAGE_WORK_REJECT requires --stage=tree-update|pair-traversal|narrow-phase|collision --fixture=container|islands|breach-seam|breach-rubble --motion=steady|churn --worker-count=N --output=CSV");
		os.exit(2);
	}
	os.exit(work_run(o));
}
