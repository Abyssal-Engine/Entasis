package destruction_benchmark

import "core:fmt"
import "core:mem"
import "core:testing"
import physics "entasis:physics"

fixed_runtime_control_test :: proc (t: ^testing.T, fixed_scene: Scene)
{
    expected_digest: u64;
    for workers in ([4]int{1, 2, 4, 8})
    {
        sample: Fixed_Sample;
        status: physics.Status = fixed_run(fixed_scene, workers, 0, 1, &sample, .Memory);
        if !testing.expect_value(t, status, physics.Status.Ok)
        {
            return;
        }
        testing.expect_value(t, sample.calls, FIXED_GROUPS);
        if workers == 1
        {
            expected_digest = sample.digest;
        }
        testing.expect_value(t, sample.digest, expected_digest);
    }
}

@(test)
fixed_job_cook_control_preserves_outputs_and_storage :: proc (t: ^testing.T)
{
    fixed_runtime_control_test(t, .Job_Cook_Fixed);
}

@(test)
fixed_prepare_control_preserves_outputs_and_storage :: proc (t: ^testing.T)
{
    fixed_runtime_control_test(t, .Prepare_Fixed);
}

@(test)
runtime_benchmarks_preserve_mass_ownership_and_once_only_phases :: proc (t: ^testing.T)
{
    names: [Scene]string = SCENE_NAMES;
    for workers in ([3]int{1, 2, 4})
    {
        for scene in ([2]Scene{.Runtime64, .Runtime256})
        {
            observation: Observation = {mode=.Memory};
            mem.tracking_allocator_init(&observation.tracker, context.allocator);
            sample: Sample;
            status: physics.Status = run_scene(scene, workers, 32, &observation, &sample);
            live: i64 = observation.tracker.current_memory_allocated;
            allocations: int = len(observation.tracker.allocation_map);
            mem.tracking_allocator_destroy(&observation.tracker);
            if status != .Ok || live != 0 || allocations != 0
            {
                testing.fail_now(t, fmt.tprintf("scene=%s workers=%d op=%s status=%v live=%d allocations=%d", names[scene], workers, sample.operation, status, live, allocations));
            }
            roots: int = 16 if scene == .Runtime64 else 64;
            cuts: int = roots*3;
            testing.expect_value(t, sample.initial_bodies, roots);
            testing.expect_value(t, sample.source_hulls, roots);
            testing.expect_value(t, sample.reserved_child_pairs, 64 * workers);
            testing.expect_value(t, sample.transaction_capacity, 2);
            testing.expect(t, sample.conservation_error >= 0 && sample.conservation_error <= 3e-4);
            testing.expect_value(t, sample.final_bodies, roots*4);
            testing.expect_value(t, sample.material_mass, f64(roots*4));
            testing.expect_value(t, sample.replacements, cuts);
            testing.expect_value(t, sample.cut_count, cuts);
            for record, cut_index in sample.cuts[:sample.cut_count]
            {
                testing.expect_value(t, record.sequence, u64(cut_index+1));
                testing.expect(t, record.result_vertices >= 8 && record.source_vertices >= 4);
            }
            testing.expect_value(t, sample.created_bodies, cuts*2);
            testing.expect_value(t, sample.steps, PRE_STEPS+roots+32);
            testing.expect_value(t, sample.phase[.Damage].calls, 0);
            testing.expect_value(t, sample.phase[.Connectivity].calls, 0);
            testing.expect_value(t, sample.phase[.Stage].calls, 0);
            for phase in ([8]Phase{.Job_Input, .Job_Topology, .Job_Classify, .Job_Clip, .Job_Cook, .Collection, .Prepare, .Commit})
            {
                testing.expect_value(t, sample.phase[phase].calls, cuts);
            }
            testing.expect_value(t, sample.phase[.Collection].allocations, i64(0));
            i: int;
            physics_sum: i64;
            for frame in sample.frames[:sample.frame_count]
            {
                physics_sum += frame.physics_ns;
                if frame.kind == .After
                {
                    testing.expect_value(t, frame.stats.active_bodies+frame.stats.sleeping_bodies, roots*4);
                }
                else if frame.index >= PRE_STEPS
                {
                    // all preceding roots are fully quartered. this root has
                    // only received its first cut when the actual step runs
                    testing.expect_value(t, frame.stats.active_bodies+frame.stats.sleeping_bodies, roots+3*i+1);
                    testing.expect(t, frame.transaction_ns > 0);
                    i += 1;
                }
            }
            testing.expect_value(t, i, roots);
            testing.expect_value(t, physics_sum, sample.phase[.Physics].ns);
            testing.expect(t, sample.peak_bytes >= sample.retained_setup && sample.peak_bytes >= sample.retained_fragments);
        }
    }
}
