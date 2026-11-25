package destruction_benchmark

import workload "entasis_tools:benchmark/workload"

import "base:runtime"
import "core:fmt"
import "core:mem"
import "core:testing"
import physics "entasis:physics"

@(test)
fixed_geometry_control_preserves_outputs_and_storage :: proc (t: ^testing.T)
{
    expected_digest: u64;
    for workers in ([4]int{1, 2, 4, 8})
    {
        sample: Fixed_Sample;
        testing.expect_value(t, fixed_run(.Geometry_Fixed, workers, 0, 1, &sample, .Memory), physics.Status.Ok);
        testing.expect_value(t, sample.calls, FIXED_GROUPS);
        if workers == 1
        {
            expected_digest = sample.digest;
        }
        testing.expect_value(t, sample.digest, expected_digest);
    }
}

@(test)
representative_scenes_preserve_geometry_conservation_and_complete_bursts :: proc (t: ^testing.T)
{
    names: [Scene]string = SCENE_NAMES;
    for workers in ([3]int{1, 2, 4})
    {
        for scene in REPRESENTATIVE_SCENES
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
                testing.fail_now(t, fmt.tprintf("scene=%s workers=%d operation=%s status=%v live=%d allocations=%d",
                    names[scene], workers, sample.operation, status, live, allocations));
            }
            spec: Representative_Spec = representative_spec(scene);
            testing.expect_value(t, sample.initial_bodies, spec.assets*spec.chunks/spec.group_size);
            testing.expect_value(t, sample.final_bodies, fixture_expected_bodies(scene));
            testing.expect_value(t, sample.material_mass, f64(spec.assets*spec.chunks));
            testing.expect_value(t, sample.asset_count, spec.assets if spec.module == .Prepared else 0);
            testing.expect_value(t, sample.steps, PRE_STEPS+32);
            testing.expect_value(t, sample.phase[.Physics].calls, sample.steps);
            testing.expect_value(t, sample.phase[.Damage].allocations, i64(0));
            testing.expect_value(t, sample.phase[.Connectivity].allocations, i64(0));
            testing.expect_value(t, sample.phase[.Prepare].allocations, i64(0));
            testing.expect(t, sample.peak_bytes >= sample.retained_setup && sample.peak_bytes >= sample.retained_fragments);
            if spec.event == .Burst
            {
                testing.expect_value(t, sample.damage_commands, spec.assets*(spec.chunks-1));
                testing.expect_value(t, sample.replacements, spec.assets);
                testing.expect_value(t, sample.created_bodies, spec.assets*spec.chunks);
                testing.expect_value(t, sample.transaction_capacity, spec.chunks);
                testing.expect(t, sample.conservation_error < 5e-4);
                for phase in ([6]Phase{.Damage, .Connectivity, .Prepare, .Stage, .Commit, .Retire})
                {
                    testing.expect_value(t, sample.phase[phase].calls, spec.assets);
                }
            }
            else
            {
                testing.expect_value(t, sample.damage_commands, 0);
                testing.expect_value(t, sample.created_bodies, 0);
                testing.expect_value(t, sample.transaction_capacity, 0);
                for phase in ([6]Phase{.Damage, .Connectivity, .Prepare, .Stage, .Commit, .Retire})
                {
                    testing.expect_value(t, sample.phase[phase].calls, 0);
                }
            }
            if spec.geometry == .Mixed_Thin
            {
                testing.expect_value(t, sample.source_hulls, 64);
                testing.expect_value(t, sample.min_vertices, 8);
                testing.expect_value(t, sample.max_vertices, 64);
                testing.expect_value(t, sample.thin_hulls, 8);
            }
            for frame in sample.frames[:sample.frame_count]
            {
                expected: int = sample.initial_bodies if frame.kind == .Before else sample.final_bodies;
                testing.expect_value(t, frame.stats.active_bodies+frame.stats.sleeping_bodies, expected);
                if frame.kind == .After && frame.index > 0
                {
                    testing.expect_value(t, frame.transaction_ns, i64(0));
                }
            }
        }
    }
}

@(test)
compound_unused_and_prepared_controls_have_identical_native_evolution :: proc (t: ^testing.T)
{
    // one-worker comparison is an oracle for fixture equality, not a requirement
    // that production multithreaded contact ordering become deterministic
    unused: Representative_Fixture = {allocator=context.allocator, spec=representative_spec(.Compound_Unused), floor=physics.static_handle_invalid()};
    prepared: Representative_Fixture = {allocator=context.allocator, spec=representative_spec(.Compound_Idle), floor=physics.static_handle_invalid()};
    defer representative_destroy(&unused);
    defer representative_destroy(&prepared);
    a, b: Sample;
    testing.expect_value(t, representative_geometry(&unused, &a), physics.Status.Ok);
    testing.expect_value(t, representative_geometry(&prepared, &b), physics.Status.Ok);
    testing.expect_value(t, representative_world(&unused, 1, &a), physics.Status.Ok);
    testing.expect_value(t, representative_world(&prepared, 1, &b), physics.Status.Ok);
    for step: int = 0; step < 128; step += 1
    {
        testing.expect_value(t, physics.world_step(&unused.world, 1.0/60.0), physics.Status.Ok);
        testing.expect_value(t, physics.world_step(&prepared.world, 1.0/60.0), physics.Status.Ok);
        for &asset, index in unused.assets
        {
            for handle, component in asset.parents
            {
                x, y: physics.Body_State;
                sx, sy: physics.Status;
                x, sx = physics.body_get(&unused.world, handle);
                y, sy = physics.body_get(&prepared.world, prepared.assets[index].mapping.entries[component].body);
                testing.expect_value(t, sx, physics.Status.Ok);
                testing.expect_value(t, sy, physics.Status.Ok);
                testing.expect_value(t, x.pose, y.pose);
                testing.expect_value(t, x.velocity, y.velocity);
                testing.expect_value(t, x.local_inertia, y.local_inertia);
            }
        }
    }
    testing.expect_value(t, representative_validate(&unused, 16), physics.Status.Ok);
    testing.expect_value(t, representative_validate(&prepared, 16), physics.Status.Ok);
    testing.expect_value(t, representative_destroy(&unused), physics.Status.Ok);
    testing.expect_value(t, representative_destroy(&prepared), physics.Status.Ok);
}

@(test)
independent_assets_publish_without_mutating_other_asset_state :: proc (t: ^testing.T)
{
    observation: Observation = {mode=.Memory};
    mem.tracking_allocator_init(&observation.tracker, context.allocator);
    defer mem.tracking_allocator_destroy(&observation.tracker);
    f: Representative_Fixture = {allocator=mem.tracking_allocator(&observation.tracker),
        spec=representative_spec(.Independent64), floor=physics.static_handle_invalid()};
    defer representative_destroy(&f);
    sample: Sample;
    testing.expect_value(t, representative_geometry(&f, &sample), physics.Status.Ok);
    testing.expect_value(t, representative_world(&f, 2, &sample), physics.Status.Ok);
    testing.expect_value(t, representative_workspace(&f, &sample), physics.Status.Ok);
    parents: [4]physics.Body_Handle;
    for &asset, index in f.assets
    {
        parents[index] = asset.mapping.entries[0].body;
    }
    testing.expect_value(t, representative_fracture_asset(&f, 2, &observation, &sample), physics.Status.Ok);
    testing.expect_value(t, representative_validate(&f, 19), physics.Status.Ok);
    for &asset, index in f.assets
    {
        if index == 2
        {
            continue;
        }
        testing.expect_value(t, asset.instances[0].component_count, i32(1));
        testing.expect_value(t, asset.mapping.entries[0].body, parents[index]);
        for health in asset.instances[0].bond_health
        {
            testing.expect_value(t, health, f32(1));
        }
    }
    for index in ([3]int{0, 3, 1})
    {
        testing.expect_value(t, representative_fracture_asset(&f, index, &observation, &sample), physics.Status.Ok);
    }
    testing.expect_value(t, representative_validate(&f, 64), physics.Status.Ok);
    for step: int = 0; step < 64; step += 1
    {
        testing.expect_value(t, physics.world_step(&f.world, 1.0/60.0), physics.Status.Ok);
    }
    testing.expect_value(t, representative_validate(&f, 64), physics.Status.Ok);
    testing.expect_value(t, representative_destroy(&f), physics.Status.Ok);
    testing.expect_value(t, observation.tracker.current_memory_allocated, i64(0));
    testing.expect_value(t, len(observation.tracker.allocation_map), 0);
}

@(test)
large_burst_cannot_publish_a_truncated_transaction :: proc (t: ^testing.T)
{
    observation: Observation = {mode=.Memory};
    mem.tracking_allocator_init(&observation.tracker, context.allocator);
    defer mem.tracking_allocator_destroy(&observation.tracker);
    f: Representative_Fixture = {allocator=mem.tracking_allocator(&observation.tracker),
        spec=representative_spec(.Burst256), floor=physics.static_handle_invalid()};
    defer representative_destroy(&f);
    sample: Sample;
    testing.expect_value(t, representative_geometry(&f, &sample), physics.Status.Ok);
    testing.expect_value(t, representative_world(&f, 1, &sample), physics.Status.Ok);
    testing.expect_value(t, representative_workspace(&f, &sample), physics.Status.Ok);
    parent: physics.Body_Handle = f.assets[0].mapping.entries[0].body;
    full_handles: []physics.Body_Handle = f.transaction.handles;
    f.transaction.handles = full_handles[:255];
    status: physics.Status = representative_fracture_asset(&f, 0, &observation, &sample);
    f.transaction.handles = full_handles;
    testing.expect(t, status != .Ok);
    testing.expect_value(t, sample.operation, "representative atomic commit");
    testing.expect_value(t, f.output.event_count, i32(0));
    testing.expect_value(t, f.output.fragment_count, i32(0));
    testing.expect_value(t, f.assets[0].mapping.entries[0].body, parent);
    stats: physics.World_Stats;
    stats, status = physics.world_stats(&f.world);
    testing.expect_value(t, status, physics.Status.Ok);
    testing.expect_value(t, stats.active_bodies+stats.sleeping_bodies, 1);
    testing.expect_value(t, representative_destroy(&f), physics.Status.Ok);
    testing.expect_value(t, observation.tracker.current_memory_allocated, i64(0));
    testing.expect_value(t, len(observation.tracker.allocation_map), 0);
}

@(test)
scene_selection_preserves_required_arguments_and_rejects_invalid_input :: proc (t: ^testing.T)
{
    names: [Scene]string = SCENE_NAMES;
    for scene in Scene
    {
        input: [4]string = {"destruction", "--worker-count=4", "--output=sample.csv", fmt.tprintf("--scene=%s", names[scene])};
        args: workload.Extension_Arguments;
        selected: bit_set[Scene];
        admission: workload.Admission;
        args, selected, admission = destruction_arguments(input[:]);
        testing.expect_value(t, admission, workload.Admission.Ok);
        testing.expect_value(t, args.workers, 4);
        testing.expect_value(t, args.output, "sample.csv");
        testing.expect_value(t, selected, bit_set[Scene]{scene});
    }
    invalid_inputs: [5][4]string = {
        {"destruction", "--worker-count=0", "--output=sample.csv", "--scene=burst256"},
        {"destruction", "--worker-count=65", "--output=sample.csv", "--scene=burst256"},
        {"destruction", "--worker-count=4", "--output=", "--scene=burst256"},
        {"destruction", "--worker-count=4", "--output=sample.csv", "--scene=unknown"},
        {"destruction", "--scene=burst256", "--output=sample.csv", "--scene=mixed64"},
    };
    for &input in invalid_inputs
    {
        args: workload.Extension_Arguments;
        selected: bit_set[Scene];
        admission: workload.Admission;
        args, selected, admission = destruction_arguments(input[:]);
        testing.expect_value(t, admission, workload.Admission.Invalid);
    }
}

Representative_Allocation_Fault :: struct
{
    backing: mem.Allocator,
    requests, fail_at: int,
}

representative_failure_allocator :: proc (
    data: rawptr, mode: mem.Allocator_Mode, size, alignment: int,
    old_memory: rawptr, old_size: int, location: runtime.Source_Code_Location,
) -> ([]byte, mem.Allocator_Error)
{
    fault: ^Representative_Allocation_Fault = (^Representative_Allocation_Fault)(data);
    if mode == .Alloc || mode == .Alloc_Non_Zeroed || mode == .Resize || mode == .Resize_Non_Zeroed
    {
        fault.requests += 1;
        if fault.fail_at > 0 && fault.requests >= fault.fail_at
        {
            return nil, .Out_Of_Memory;
        }
    }
    return fault.backing.procedure(fault.backing.data, mode, size, alignment, old_memory, old_size, location);
}

@(test)
representative_partial_setup_releases_exact_owned_storage :: proc (t: ^testing.T)
{
    for failure in ([12]int{0, 1, 2, 3, 4, 8, 16, 32, 64, 128, 256, 512})
    {
        tracker: mem.Tracking_Allocator;
        mem.tracking_allocator_init(&tracker, context.allocator);
        fault: Representative_Allocation_Fault = {backing=mem.tracking_allocator(&tracker), fail_at=failure};
        f: Representative_Fixture = {allocator={procedure=representative_failure_allocator, data=&fault},
            spec=representative_spec(.Burst256), floor=physics.static_handle_invalid()};
        sample: Sample;
        status: physics.Status = representative_geometry(&f, &sample);
        if status == .Ok
        {
            status = representative_world(&f, 1, &sample);
        }
        if status == .Ok
        {
            status = representative_workspace(&f, &sample);
        }
        if failure > 0 && fault.requests >= failure
        {
            testing.expectf(t, status != .Ok, "failure=%d requests=%d", failure, fault.requests);
        }
        else
        {
            testing.expect_value(t, status, physics.Status.Ok);
        }
        cleanup: physics.Status = representative_destroy(&f);
        testing.expectf(t, cleanup == .Ok, "failure=%d requests=%d status=%v cleanup=%v", failure, fault.requests, status, cleanup);
        testing.expect_value(t, tracker.current_memory_allocated, i64(0));
        testing.expect_value(t, len(tracker.allocation_map), 0);
        mem.tracking_allocator_destroy(&tracker);
    }
}
