package destruction_benchmark

import "core:mem"
import "core:time"
import destruction "entasis:destruction"
import physics "entasis:physics"

representative_step :: proc (f: ^Representative_Fixture, observation: ^Observation, sample: ^Sample,
    kind: Frame_Kind, index: int, transaction_ns: i64 = 0) -> physics.Status
{
    stamp: Stamp = phase_begin(observation);
    before: i64 = sample.phase[.Physics].ns;
    status: physics.Status = physics.world_step(&f.world, 1.0/60.0);
    phase_end(observation, sample, .Physics, stamp);
    if status != .Ok
    {
        return status;
    }
    stats: physics.World_Stats;
    stats, status = physics.world_stats(&f.world);
    if status != .Ok
    {
        return status;
    }
    frame: ^Frame = &sample.frames[sample.frame_count];
    frame^ = {kind=kind, index=index, stats=stats, physics_ns=sample.phase[.Physics].ns-before, transaction_ns=transaction_ns};
    if observation.mode == .Memory
    {
        frame.live_bytes = observation.tracker.current_memory_allocated;
        frame.peak_bytes = observation.tracker.peak_memory_allocated;
    }
    sample.frame_count += 1;
    sample.steps += 1;
    return .Ok;
}

representative_fracture_asset :: proc (f: ^Representative_Fixture, index: int,
    observation: ^Observation, sample: ^Sample) -> physics.Status
{
    a: ^Representative_Asset = &f.assets[index];
    sample.operation = "representative damage";
    stamp: Stamp = phase_begin(observation);
    queue: destruction.Damage_Queue;
    damage_status: destruction.Damage_Status;
    queue, damage_status = destruction.damage_queue_bind(a.instances[:], f.commands);
    if damage_status != .Ok
    {
        return .Invalid_Description;
    }
    for health, bond in a.instances[0].bond_health
    {
        command: [1]destruction.Damage_Command = {{instance=a.id, bond=destruction.Bond_ID(bond), amount=health}};
        if destruction.damage_enqueue(&queue, command[:]) != .Ok
        {
            return .Capacity_Missing;
        }
    }
    damage: destruction.Damage_Result = destruction.damage_apply(&queue, len(a.bonds));
    phase_end(observation, sample, .Damage, stamp);
    if damage.status != .Ok || queue.count != 0
    {
        return .Invalid_Description;
    }
    sample.damage_commands += len(a.bonds);
    sample.operation = "representative connectivity";
    stamp = phase_begin(observation);
    partition: destruction.Connectivity_Result = destruction.connectivity_update(a.instances[:], a.id, &f.graph, 1000000);
    phase_end(observation, sample, .Connectivity, stamp);
    if partition.status != .Ok || partition.published != f.spec.chunks
    {
        return .Invalid_Description;
    }
    sample.graph_work += partition.work;
    sample.operation = "representative physical preparation";
    stamp = phase_begin(observation);
    parent: physics.Body_Handle = a.mapping.entries[0].body;
    if physics.body_awaken(&f.world, parent) != .Ok
    {
        return .Invalid_Argument;
    }
    target: destruction.Staging_Target;
    before: physics.Body_State;
    stage_status: destruction.Staging_Status;
    target, before, stage_status = destruction.staging_target_capture(&f.world, parent);
    if stage_status != .Ok
    {
        return .Invalid_Description;
    }
    plan: destruction.Split_Plan;
    split_status: destruction.Split_Status;
    plan, split_status = destruction.split_plan_prepare(a.instances[:], a.id, a.mass, before,
        f.graph.changes[:partition.published], f.plan);
    phase_end(observation, sample, .Prepare, stamp);
    if split_status != .Ok
    {
        return .Invalid_Description;
    }
    sample.operation = "representative shape staging";
    stamp = phase_begin(observation);
    stage_status = destruction.shape_stage_prepare(&f.world, &a.cache, target, a.instances[:], plan, f.plan, &f.stage);
    phase_end(observation, sample, .Stage, stamp);
    if stage_status != .Ok
    {
        return .Capacity_Missing;
    }
    sample.operation = "representative atomic commit";
    stamp = phase_begin(observation);
    result: destruction.Commit_Result = destruction.replacement_commit(&f.world, &a.mapping, a.instances[:],
        plan, f.plan, &f.stage, &f.transaction, &f.output);
    phase_end(observation, sample, .Commit, stamp);
    if result.status != .Ok || f.output.event_count != 1 || int(f.output.fragment_count) != f.spec.chunks
    {
        return .Invalid_Description;
    }
    sample.replacements += int(f.output.event_count);
    sample.created_bodies += int(f.output.fragment_count);
    // no physics step or second impulse intervenes. compare material, COM,
    // linear and angular momentum at this actual replacement boundary
    expected: [10]f64 = representative_moments(before, before.pose.position);
    actual: [10]f64;
    for fragment in f.output.fragments[:int(f.output.fragment_count)]
    {
        child: physics.Body_State;
        status: physics.Status;
        child, status = physics.body_get(&f.world, fragment.body);
        if status != .Ok || representative_state_validate(child, 1) != .Ok
        {
            return .Invalid_Description;
        }
        moments: [10]f64 = representative_moments(child, before.pose.position);
        for value, axis in moments
        {
            actual[axis] += value;
        }
    }
    for value, axis in actual
    {
        relative: f64 = abs(value-expected[axis])/max(1, max(expected[0], abs(expected[axis])));
        if relative != relative || relative > 5e-4
        {
            sample.operation = "representative conservation";
            return .Invalid_Description;
        }
        sample.conservation_error = max(sample.conservation_error, relative);
    }
    sample.operation = "representative publication release";
    stamp = phase_begin(observation);
    commit_status: destruction.Commit_Status = destruction.replacement_output_release(&f.world, &f.output);
    phase_end(observation, sample, .Retire, stamp);
    if commit_status != .Ok
    {
        return .Shape_In_Use;
    }
    return .Ok;
}

run_representative_scene :: proc (scene: Scene, workers, frame_count: int,
    observation: ^Observation, sample: ^Sample) -> (result: physics.Status)
{
    sample^ = {};
    allocator: mem.Allocator = context.allocator;
    if observation.mode == .Memory
    {
        allocator = mem.tracking_allocator(&observation.tracker);
    }
    f: Representative_Fixture = {allocator=allocator, spec=representative_spec(scene), floor=physics.static_handle_invalid()};
    defer
    {
        cleanup: physics.Status = representative_destroy(&f);
        if cleanup != .Ok
        {
            sample.operation = "representative cleanup blocked";
            result = cleanup;
        }
    }
    sample.caller_workspace_bytes = size_of(Representative_Fixture);
    sample.operation = "representative geometry";
    stamp: Stamp = phase_begin(observation);
    status: physics.Status = representative_geometry(&f, sample);
    phase_end(observation, sample, .Geometry, stamp);
    if status != .Ok
    {
        return status;
    }
    sample.operation = "representative world/setup";
    stamp = phase_begin(observation);
    status = representative_world(&f, workers, sample);
    if status == .Ok && f.spec.event == .Burst
    {
        status = representative_workspace(&f, sample);
    }
    phase_end(observation, sample, .Setup, stamp);
    if status != .Ok
    {
        return status;
    }
    if observation.mode == .Memory
    {
        sample.retained_setup = observation.tracker.current_memory_allocated;
    }
    status = representative_validate(&f, sample.initial_bodies);
    if status != .Ok
    {
        return status;
    }
    for index: int = 0; index < PRE_STEPS; index += 1
    {
        sample.operation = "representative pre-step";
        status = representative_step(&f, observation, sample, .Before, index);
        if status != .Ok
        {
            return status;
        }
    }
    transaction_ns: i64;
    if f.spec.event == .Burst
    {
        begin: time.Tick = time.tick_now();
        for index: int = 0; index < len(f.assets); index += 1
        {
            status = representative_fracture_asset(&f, index, observation, sample);
            if status != .Ok
            {
                return status;
            }
        }
        transaction_ns = i64(time.tick_diff(begin, time.tick_now()));
    }
    if observation.mode == .Memory
    {
        sample.retained_fragments = observation.tracker.current_memory_allocated;
    }
    sample.operation = "representative population/mass";
    status = representative_validate(&f, fixture_expected_bodies(scene));
    if status != .Ok
    {
        return status;
    }
    for index: int = 0; index < frame_count; index += 1
    {
        sample.operation = "representative post-step";
        status = representative_step(&f, observation, sample, .After, index, transaction_ns if index == 0 else 0);
        if status != .Ok
        {
            return status;
        }
    }
    sample.operation = "representative final population/mass/bounds";
    status = representative_validate(&f, fixture_expected_bodies(scene));
    if status != .Ok
    {
        return status;
    }
    sample.final_bodies = fixture_expected_bodies(scene);
    sample.material_mass = f64(f.spec.assets*f.spec.chunks);
    sample.operation = "representative shutdown";
    stamp = phase_begin(observation);
    status = representative_destroy(&f);
    phase_end(observation, sample, .Shutdown, stamp);
    if observation.mode == .Memory
    {
        sample.peak_bytes = observation.tracker.peak_memory_allocated;
        if observation.tracker.current_memory_allocated != 0 || len(observation.tracker.allocation_map) != 0
        {
            return .Shape_In_Use;
        }
    }
    return status;
}
