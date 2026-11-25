package destruction_benchmark

import "core:mem"
import "core:fmt"
import "core:testing"
import "core:strings"
import results "entasis_tools:benchmark/results"
import workload "entasis_tools:benchmark/workload"
import physics "entasis:physics"

@(test)
authored_benchmarks_preserve_population_mass_and_phase_counts :: proc (t: ^testing.T)
{
    names: [Scene]string = SCENE_NAMES;
    for workers in ([3]int{1, 2, 4})
    {
        for scene in AUTHORED_SCENES
        {
            observation: Observation = {mode=.Memory};
            mem.tracking_allocator_init(&observation.tracker, context.allocator);
            sample: Sample;
            status: physics.Status = run_scene(scene, workers, 16, &observation, &sample);
            live: i64 = observation.tracker.current_memory_allocated;
            count: int = len(observation.tracker.allocation_map);
            mem.tracking_allocator_destroy(&observation.tracker);
            if status != .Ok || live != 0 || count != 0
            {
                testing.fail_now(t, fmt.tprintf("scene=%s operation=%s status=%v live=%d", names[scene], sample.operation, status, live));
            }
            testing.expect_value(t, sample.final_bodies, fixture_expected_bodies(scene));
            testing.expect_value(t, sample.steps, PRE_STEPS+16+sample.deferred);
            testing.expect_value(t, sample.phase[.Physics].calls, sample.steps);
            testing.expect_value(t, sample.phase[.Geometry].calls, 1);
            testing.expect_value(t, sample.phase[.Setup].calls, 1);
            testing.expect_value(t, sample.phase[.Shutdown].calls, 1);
            testing.expect_value(t, sample.phase[.Damage].allocations, i64(0));
            testing.expect_value(t, sample.phase[.Connectivity].allocations, i64(0));
            if scene == .Undamaged16 || scene == .Undamaged64
            {
                testing.expect_value(t, sample.phase[.Damage].calls, 0);
                testing.expect_value(t, sample.phase[.Connectivity].calls, 0);
                testing.expect_value(t, sample.phase[.Prepare].calls, 0);
                testing.expect_value(t, sample.phase[.Stage].calls, 0);
                testing.expect_value(t, sample.phase[.Commit].calls, 0);
                testing.expect_value(t, sample.replacements, 0);
                testing.expect_value(t, sample.admitted_bytes, u64(0));
            }
            else
            {
                testing.expect_value(t, sample.phase[.Damage].calls, 1);
                testing.expect_value(t, sample.phase[.Connectivity].calls, 1);
                testing.expect_value(t, sample.phase[.Prepare].calls, sample.deferred+1);
                testing.expect_value(t, sample.phase[.Stage].calls, sample.deferred+1);
                testing.expect_value(t, sample.phase[.Commit].calls, 1);
                testing.expect_value(t, sample.replacements, 1);
                testing.expect_value(t, sample.created_bodies, sample.final_bodies);
                testing.expect_value(t, sample.attempt_bodies, u64(sample.created_bodies));
            }
            commands: int;
            #partial switch scene
            {
                case .Undamaged16, .Undamaged64:
                    commands = 0;
                case .Single64:
                    commands = 1;
                case .Fixed64:
                    commands = 56;
                case .Burst64, .Deferred64:
                    commands = 63;
            }
            testing.expect_value(t, sample.damage_commands, commands);
            deferred: int = DEFER_STEPS if scene == .Deferred64 else 0;
            testing.expect_value(t, sample.deferred, deferred);
            physics_sum: i64;
            phases: [Frame_Kind]int;
            for frame in sample.frames[:sample.frame_count]
            {
                physics_sum += frame.physics_ns;
                phases[frame.kind] += 1;
                testing.expect(t, frame.physics_ns > 0);
                if frame.kind == .Deferred
                {
                    testing.expect_value(t, frame.stats.active_bodies+frame.stats.sleeping_bodies, 1);
                    testing.expect_value(t, frame.pending, 1);
                }
                if frame.kind == .After
                {
                    testing.expect_value(t, frame.stats.active_bodies+frame.stats.sleeping_bodies, sample.final_bodies);
                    testing.expect_value(t, frame.pending, 0);
                }
            }
            testing.expect_value(t, physics_sum, sample.phase[.Physics].ns);
            testing.expect_value(t, phases[.Before], PRE_STEPS);
            testing.expect_value(t, phases[.Deferred], deferred);
            testing.expect_value(t, phases[.After], 16);
            testing.expect(t, sample.peak_bytes >= sample.retained_setup && sample.peak_bytes >= sample.retained_fragments);
        }
    }
}

@(test)
benchmark_bounds_reject_before_owning_scene_storage :: proc (t: ^testing.T)
{
    observation: Observation = {mode=.Memory};
    mem.tracking_allocator_init(&observation.tracker, context.allocator);
    defer mem.tracking_allocator_destroy(&observation.tracker);
    sample: Sample;
    testing.expect(t, run_scene(.Burst64, 0, 16, &observation, &sample) != .Ok);
    testing.expect(t, run_scene(.Burst64, 65, 16, &observation, &sample) != .Ok);
    testing.expect(t, run_scene(.Burst64, 1, 0, &observation, &sample) != .Ok);
    testing.expect(t, run_scene(.Burst64, 1, MAX_FRAMES+1, &observation, &sample) != .Ok);
    testing.expect_value(t, observation.tracker.total_allocation_count, i64(0));
}

@(test)
batch_fixed_production_preserves_geometry_and_cleanup :: proc (t: ^testing.T)
{
	when DESTRUCTION_API == "session"
	{
		expected: u64;
		for workers in ([2]int{1, 8})
		{
			for execution in Batch_Execution
			{
				sample: Batch_Sample;
				status: physics.Status = batch_run(workers, 1, 2, execution, &sample);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, sample.calls, 128);
				testing.expect_value(t, sample.replacements, 128);
				testing.expect_value(t, sample.bodies, 256);
				testing.expect_value(t, sample.final_bytes, i64(0));
				for stage in Batch_Stage
				{
					testing.expect_value(t, sample.stage_allocations[stage], i64(0));
					testing.expect_value(t, sample.stage_growth[stage], i64(0));
				}
				testing.expect(t, sample.owner_join_wait_ns >= 0 && sample.owner_join_wait_ns <= sample.stage_ns[.Execution]);
				testing.expect(t, sample.tail_worker_imbalance_ns >= 0 && sample.tail_worker_imbalance_ns <= f64(sample.stage_ns[.Execution]));
				if workers == 1
				{
					testing.expect_value(t, sample.owner_join_wait_ns, i64(0));
					testing.expect_value(t, sample.tail_worker_imbalance_ns, f64(0));
				}
				else
				{
					testing.expect(t, sample.owner_join_wait_ns > 0);
				}
				if expected == 0
				{
					expected = sample.digest;
				}
				testing.expect_value(t, sample.digest, expected);
				fmt.printfln("DESTRUCTION_CONTROL_IDENTITY api=%s workers=%d execution=%v digest=%d calls=%d final_bytes=%d",
					DESTRUCTION_API, workers, execution, sample.digest, sample.calls, sample.final_bytes);
			}
		}
	}
	else
	{
		expected: u64;
		for workers in ([2]int{1, 8})
		{
			sample: Batch_Sample;
			testing.expect_value(t, batch_run(workers, 1, 2, .Caller, &sample), physics.Status.Ok);
			testing.expect_value(t, sample.calls, 128);
			testing.expect_value(t, sample.final_bytes, i64(0));
			if expected == 0
			{
				expected = sample.digest;
			}
			testing.expect_value(t, sample.digest, expected);
			fmt.printfln("DESTRUCTION_CONTROL_IDENTITY api=%s workers=%d execution=Caller digest=%d calls=%d final_bytes=%d",
				DESTRUCTION_API, workers, sample.digest, sample.calls, sample.final_bytes);
		}
	}
}

@(test)
batch_fixed_requires_equal_work_and_explicit_execution :: proc (t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	previous_allocator: mem.Allocator = context.allocator;
	context.allocator = mem.dynamic_arena_allocator(&arena);
	defer context.allocator = previous_allocator;
	valid: [5]string = {"destruction", "--worker-count=8", "--output=sample.csv", "--scene=batch_fixed", "--destruction-execution=mailbox"};
	scenes: bit_set[Scene];
	execution: Batch_Execution;
	admission: workload.Admission;
	_, scenes, execution, admission = batch_arguments(valid[:]);
	when DESTRUCTION_API == "session"
	{
		testing.expect_value(t, admission, workload.Admission.Ok);
		testing.expect_value(t, scenes, bit_set[Scene]{.Batch_Fixed});
		testing.expect_value(t, execution, Batch_Execution.Mailbox);
	}
	else
	{
		testing.expect_value(t, admission, workload.Admission.Invalid);
		testing.expect_value(t, scenes, bit_set[Scene]{});
		testing.expect_value(t, execution, Batch_Execution.Caller);
	}
	for invalid in ([7][]string{
		{"destruction", "--worker-count=8", "--output=x", "--scene=runtime64", "--destruction-execution=caller"},
		{"destruction", "--worker-count=8", "--output=x", "--scene=lifecycle_fixed", "--destruction-execution=caller"},
		{"destruction", "--worker-count=8", "--output=x", "--scene=batch_fixed", "--destruction-execution="},
		{"destruction", "--worker-count=8", "--output=x", "--scene=batch_fixed", "--destruction-execution=unknown"},
		{"destruction", "--worker-count=33", "--output=x", "--scene=batch_fixed"},
		{"destruction", "--worker-count=8", "--output=x", "--destruction-execution=caller", "--destruction-execution=mailbox"},
		{"destruction", "--worker-count=8", "--output=x", "--scene=batch_fixed", "--scene=batch_fixed"},
	})
	{
		invalid_admission: workload.Admission;
		_, _, _, invalid_admission = batch_arguments(invalid);
		testing.expect_value(t, invalid_admission, workload.Admission.Invalid);
	}
	header: []string = strings.split("worker_count,case_status,metric_status,physics_elapsed_ms,domain_elapsed_ms,scene,precision,phase,recipe,warmup_passes,measured_passes,group_count,measured_production_calls,work_digest,quality_status,allocation_requests,backing_growth_bytes,maximum_mass_error,maximum_center_error,maximum_tensor_error,maximum_motion_error,destruction_execution,destruction_api,replacement_count,created_bodies,peak_bytes,retained_bytes,final_bytes,admission_ms,execution_ms,commit_ms,retirement_ms,setup_ms,validation_ms,owner_join_wait_ns,tail_worker_imbalance_ns", ",");
	defer delete(header);
	baseline_row: []string = strings.split("8,ok,ok,100,100,batch_fixed,float32,execution,mixed_thin64_x0137,4,32,64,2048,123456,pass,0,0,0,0,0,0,caller,session,2048,4096,2000,1000,0,10,100,20,30,40,50,1000,2000", ",");
	defer delete(baseline_row);
	candidate_row: []string = make([]string, len(baseline_row));
	defer delete(candidate_row);
	for value, index in baseline_row
	{
		candidate_row[index] = value;
	}
	candidate_row[21] = "mailbox";
	baseline: [6][]string = {header, baseline_row, baseline_row, baseline_row, baseline_row, baseline_row};
	candidate: [6][]string = {header, candidate_row, candidate_row, candidate_row, candidate_row, candidate_row};
	a, b: results.Lane_Summary;
	status: results.Outcome;
	a, status = results.summarize_records(baseline[:], "baseline", 5, 8, "destruction", .Paired);
	testing.expect_value(t, status.status, results.Status.Ok);
	b, status = results.summarize_records(candidate[:], "candidate", 5, 8, "destruction", .Paired);
	testing.expect_value(t, status.status, results.Status.Ok);
	_, status = results.paired_compare_records(baseline[:], candidate[:], a, b, "destruction");
	testing.expect_value(t, status.status, results.Status.Ok);
	for column in ([8]int{12, 13, 21, 22, 23, 27, 34, 35})
	{
		previous: string = candidate_row[column];
		candidate_row[column] = "invalid";
		changed: results.Lane_Summary;
		changed, status = results.summarize_records(candidate[:], "candidate", 5, 8, "destruction", .Paired);
		if status.status == .Ok
		{
			_, status = results.paired_compare_records(baseline[:], candidate[:], a, changed, "destruction");
		}
		testing.expect(t, status.status != .Ok);
		candidate_row[column] = previous;
	}
	candidate_row[13] = "123457";
	b, status = results.summarize_records(candidate[:], "candidate", 5, 8, "destruction", .Paired);
	testing.expect_value(t, status.status, results.Status.Ok);
	_, status = results.paired_compare_records(baseline[:], candidate[:], a, b, "destruction");
	testing.expect_value(t, status.status, results.Status.Invalid_Measurement);
	candidate_row[13] = baseline_row[13];
	for row in ([2][]string{baseline_row, candidate_row})
	{
		row[5], row[7], row[21] = "lifecycle_fixed", "lifecycle", "caller";
	}
	baseline_row[22] = "lowlevel";
	baseline_row[34], baseline_row[35] = "unavailable", "unavailable";
	candidate_row[15] = "32";
	candidate_row[16] = "8192";
	a, status = results.summarize_records(baseline[:], "baseline", 5, 8, "destruction", .Paired);
	testing.expect_value(t, status.status, results.Status.Ok);
	b, status = results.summarize_records(candidate[:], "candidate", 5, 8, "destruction", .Paired);
	testing.expect_value(t, status.status, results.Status.Ok);
	_, status = results.paired_compare_records(baseline[:], candidate[:], a, b, "destruction");
	testing.expect_value(t, status.status, results.Status.Ok);
	baseline_row[34] = "0";
	_, status = results.summarize_records(baseline[:], "baseline", 5, 8, "destruction", .Paired);
	testing.expect_value(t, status.status, results.Status.Invalid_Measurement);
	baseline_row[34] = "unavailable";
	baseline_row[22] = "session";
	baseline_row[34], baseline_row[35] = "1000", "2000";
	a, status = results.summarize_records(baseline[:], "baseline", 5, 8, "destruction", .Paired);
	testing.expect_value(t, status.status, results.Status.Ok);
	_, status = results.paired_compare_records(baseline[:], candidate[:], a, b, "destruction");
	testing.expect_value(t, status.status, results.Status.Ok);
	for column in ([8]int{12, 13, 21, 22, 23, 24, 27, 34})
	{
		previous: string = candidate_row[column];
		candidate_row[column] = "invalid";
		changed: results.Lane_Summary;
		changed, status = results.summarize_records(candidate[:], "candidate", 5, 8, "destruction", .Paired);
		if status.status == .Ok
		{
			_, status = results.paired_compare_records(baseline[:], candidate[:], a, changed, "destruction");
		}
		testing.expect(t, status.status != .Ok);
		candidate_row[column] = previous;
	}
	for invalid in ([2]string{"lowlevel", "unknown"})
	{
		changed: results.Lane_Summary = b;
		changed.domain.api = invalid;
		_, status = results.paired_compare_records(baseline[:], candidate[:], a, changed, "destruction");
		testing.expect_value(t, status.status, results.Status.Invalid_Measurement);
	}
	for invalid in ([2]string{"unknown", ""})
	{
		changed: results.Lane_Summary = a;
		changed.domain.api = invalid;
		_, status = results.paired_compare_records(baseline[:], candidate[:], changed, b, "destruction");
		testing.expect_value(t, status.status, results.Status.Invalid_Measurement);
	}
}
