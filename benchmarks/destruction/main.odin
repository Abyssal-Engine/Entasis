package destruction_benchmark

import simulation "entasis:internal/simulation"

import workload "entasis_tools:benchmark/workload"

import "core:fmt"
import "core:mem"
import "core:os"
import "core:sort"
import "core:strings"
import physics "entasis:physics"

// optional single-scene selection keeps long qualification cohorts independently
// runnable. the existing two required arguments retain their original parser
destruction_arguments :: proc (args: []string) -> (workload.Extension_Arguments, bit_set[Scene], workload.Admission)
{
    if len(args) < 3 || len(args) > 4
    {
        return {}, {}, .Invalid;
    }
    common: [3]string;
    common[0] = args[0];
    common_count: int = 1;
    selected: bit_set[Scene];
    selection_count: int;
    names: [Scene]string = SCENE_NAMES;
    for arg in args[1:]
    {
        if strings.has_prefix(arg, "--scene=")
        {
            selection_count += 1;
            if selection_count > 1
            {
                return {}, {}, .Invalid;
            }
            name: string = arg[len("--scene="):];
            for scene in Scene
            {
                if names[scene] == name || (name == "all" && fixed_phase(scene) == .None && scene != .Batch_Fixed && scene != .Lifecycle_Fixed)
                {
                    selected += {scene};
                }
            }
            if selected == {}
            {
                return {}, {}, .Invalid;
            }
        }
        else
        {
            if common_count == len(common)
            {
                return {}, {}, .Invalid;
            }
            common[common_count] = arg;
            common_count += 1;
        }
    }
    if common_count != len(common)
    {
        return {}, {}, .Invalid;
    }
    if selection_count == 0
    {
        for scene in Scene
        {
            if fixed_phase(scene) == .None && scene != .Batch_Fixed && scene != .Lifecycle_Fixed
            {
                selected += {scene};
            }
        }
    }
    parsed: workload.Extension_Arguments;
    admission: workload.Admission;
    parsed, admission = workload.extension_arguments(common[:]);
    return parsed, selected, admission;
}

// existing extension CSV protocol: one process row for its worker count. raw
// frame rows are a companion, written only after each scene has stopped
main :: proc ()
{
    args: workload.Extension_Arguments;
    admission: workload.Admission;
    selected_scenes: bit_set[Scene];
    execution: Batch_Execution;
    args, selected_scenes, execution, admission = batch_arguments(os.args);
    if admission != .Ok
    {
        fmt.eprintln("usage: destruction --worker-count=<1..64> --output=<path> [--scene=<name|all>] [--destruction-execution=<caller|mailbox>]");
        os.exit(2);
    }
    selected_name: string = "all";
    selected_names: [Scene]string = SCENE_NAMES;
    for scene in selected_scenes
    {
        if scene == .Batch_Fixed || scene == .Lifecycle_Fixed
        {
            batch_main(args, scene, execution);
            return;
        }
        if fixed_phase(scene) != .None
        {
            fixed_main(args, scene);
            return;
        }
        if card(selected_scenes) == 1
        {
            selected_name = selected_names[scene];
        }
    }
    file: ^os.File;
    state: workload.Extension_CSV_State;
    file, state = workload.extension_csv_open(args.output);
    defer workload.extension_csv_close(file);
    frame_path: string = fmt.tprintf("%s.frames.tsv", args.output);
    frame_file: ^os.File;
    frame_state: workload.Extension_CSV_State;
    frame_file, frame_state = workload.extension_csv_open(frame_path);
    defer workload.extension_csv_close(frame_file);
    if frame_state == .Empty
    {
        fmt.fprintln(frame_file, "worker_count\tscene\tobservation\tphase\tstep_index\tphysics_ns\ttransaction_ns\tactive_bodies\tsleeping_bodies\tactive_pairs\tactive_constraints\tpending\tlive_bytes\tpeak_bytes");
    }
    cut_file: ^os.File;
    cut_state: workload.Extension_CSV_State;
    cut_file, cut_state = workload.extension_csv_open(fmt.tprintf("%s.cuts.tsv", args.output));
    defer workload.extension_csv_close(cut_file);
    if cut_state == .Empty
    {
        fmt.fprint(cut_file, "worker_count\tscene\tobservation\tsequence\troot\tdepth\tsource_vertices\tresult_vertices");
        phase_names: [Phase]string = PHASE_NAMES;
        for phase in Phase
        {
            fmt.fprintf(cut_file, "\t%s_ns", phase_names[phase]);
        }
        fmt.fprintln(cut_file);
    }
    samples: ^[Scene]Sample = new([Scene]Sample);
    defer free(samples);
    memories: ^[Scene]Sample = new([Scene]Sample);
    defer free(memories);
    scene_names: [Scene]string = SCENE_NAMES;
    phase_names: [Phase]string = PHASE_NAMES;
    total_ns: i64;
    scene_count: int;
    for scene in Scene
    {
        if scene not_in selected_scenes
        {
            continue;
        }
        scene_count += 1;
        observation: Observation;
        if run_scene(scene, args.workers, MAX_FRAMES, &observation, &samples[scene]) != .Ok
        {
            fmt.eprintfln("destruction scene=%s timing validation failed operation=%s", scene_names[scene], samples[scene].operation);
            os.exit(1);
        }
        observation.mode = .Memory;
        mem.tracking_allocator_init(&observation.tracker, context.allocator);
        status: physics.Status = run_scene(scene, args.workers, MAX_FRAMES, &observation, &memories[scene]);
        mem.tracking_allocator_destroy(&observation.tracker);
        if status != .Ok || samples[scene].final_bodies != memories[scene].final_bodies ||
            samples[scene].damage_commands != memories[scene].damage_commands || samples[scene].graph_work != memories[scene].graph_work ||
            samples[scene].deferred != memories[scene].deferred ||
            samples[scene].source_hulls != memories[scene].source_hulls || samples[scene].asset_count != memories[scene].asset_count ||
            samples[scene].created_bodies != memories[scene].created_bodies || samples[scene].replacements != memories[scene].replacements
        {
            fmt.eprintfln("destruction scene=%s memory replay failed operation=%s", scene_names[scene], memories[scene].operation);
            os.exit(1);
        }
        total_ns += samples[scene].phase[.Physics].ns;
        for mode in Observation_Mode
        {
            selected: ^Sample = &samples[scene];
            if mode == .Memory
            {
                selected = &memories[scene];
            }
            for cut in selected.cuts[:selected.cut_count]
            {
                mode_name: [Observation_Mode]string = {.Timing="timing", .Memory="memory"};
                fmt.fprintf(cut_file, "%d\t%s\t%s\t%d\t%d\t%d\t%d\t%d", args.workers, scene_names[scene], mode_name[mode],
                    cut.sequence, cut.root, cut.depth, cut.source_vertices, cut.result_vertices);
                for phase in Phase
                {
                    fmt.fprintf(cut_file, "\t%d", cut.phase_ns[phase]);
                }
                if fmt.fprintln(cut_file) <= 0
                {
                    panic("cut output");
                }
            }
            for frame in selected.frames[:selected.frame_count]
            {
                kind: [Frame_Kind]string = {.Before="before", .Deferred="deferred", .After="after"};
                mode_name: [Observation_Mode]string = {.Timing="timing", .Memory="memory"};
                if fmt.fprintfln(frame_file, "%d\t%s\t%s\t%s\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d", args.workers,
                    scene_names[scene], mode_name[mode], kind[frame.kind], frame.index, frame.physics_ns, frame.transaction_ns,
                    frame.stats.active_bodies, frame.stats.sleeping_bodies, frame.stats.active_pairs,
                    frame.stats.active_constraints, frame.pending, frame.live_bytes, frame.peak_bytes) <= 0
                {
                    panic("frame output");
                }
            }
        }
    }
    if state == .Empty
    {
        fmt.fprint(file, "worker_count,case_status,metric_status,physics_elapsed_ms,scene,precision,frames_per_scene,pre_steps,defer_steps");
        for scene in Scene
        {
            if scene not_in selected_scenes
            {
                continue;
            }
            name: string = scene_names[scene];
            for phase in Phase
            {
                fmt.fprintf(file, ",%s_%s_ms,%s_%s_calls,%s_%s_allocations", name, phase_names[phase], name, phase_names[phase], name, phase_names[phase]);
            }
            for suffix in ([28]string{"physics_p50_ns", "physics_p95_ns", "physics_p99_ns", "physics_max_ns", "frame_max_ns",
                "retained_setup_bytes", "retained_fragments_bytes", "peak_bytes", "caller_workspace_bytes", "admitted_bytes",
                "damage_commands", "graph_work", "created_bodies", "deferred", "final_bodies", "material_mass", "attempt_bodies", "attempt_collision_units", "attempt_work",
                "initial_bodies", "asset_count", "source_hulls", "min_vertices", "max_vertices", "thin_hulls",
                "reserved_child_pairs", "transaction_capacity", "conservation_error"})
            {
                fmt.fprintf(file, ",%s_%s", name, suffix);
            }
        }
        fmt.fprint(file, workload.RECORDING_HEADER);
        fmt.fprintln(file);
    }
    fmt.fprintf(file, "%d,ok,ok,%.9f,%s,%s,%d,%d,%d", args.workers, f64(total_ns)/1e6, selected_name, simulation.PRECISION_NAME, MAX_FRAMES, PRE_STEPS, DEFER_STEPS);
    for scene in Scene
    {
        if scene not_in selected_scenes
        {
            continue;
        }
        sample: ^Sample = &samples[scene];
        memory: ^Sample = &memories[scene];
        for phase in Phase
        {
            fmt.fprintf(file, ",%.9f,%d,%d", f64(sample.phase[phase].ns)/1e6, sample.phase[phase].calls, memory.phase[phase].allocations);
        }
        times: [MAX_FRAMES]i64;
        count: int;
        frame_max: i64;
        for frame in sample.frames[:sample.frame_count]
        {
            frame_max = max(frame_max, frame.physics_ns+frame.transaction_ns);
            if frame.kind == .After
            {
                times[count] = frame.physics_ns;
                count += 1;
            }
        }
        sort.quick_sort(times[:count]);
        fmt.fprintf(file, ",%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.9f,%d,%d,%d",
            times[(count*50+99)/100-1], times[(count*95+99)/100-1], times[(count*99+99)/100-1], times[count-1], frame_max,
            memory.retained_setup, memory.retained_fragments, memory.peak_bytes, sample.caller_workspace_bytes, sample.admitted_bytes,
            sample.damage_commands, sample.graph_work, sample.created_bodies, sample.deferred, sample.final_bodies, sample.material_mass, sample.attempt_bodies, sample.attempt_collision, sample.attempt_work);
        fmt.fprintf(file, ",%d,%d,%d,%d,%d,%d,%d,%d,%.12g", sample.initial_bodies, sample.asset_count, sample.source_hulls,
            sample.min_vertices, sample.max_vertices, sample.thin_hulls, sample.reserved_child_pairs, sample.transaction_capacity, sample.conservation_error);
    }
    fmt.fprint(file, workload.recording_columns({mode=.Off}, "native_step_sum"));
    if fmt.fprintln(file) <= 0
    {
        panic("CSV output");
    }
    fmt.printfln("destruction status=ok scenes=%d measured_frames=%d physics_ms=%.6f", scene_count, scene_count*MAX_FRAMES, f64(total_ns)/1e6);
}
