package destruction_benchmark

import "core:mem"
import "core:time"
import destruction "entasis:destruction"
import physics "entasis:physics"
import app "entasis_examples:api/destruction_prefractured"

Phase :: enum u8
{
    Geometry,
    Setup,
    Damage,
    Connectivity,
    Prepare,
    Stage,
    Admission,
    Commit,
    Retire,
    Physics,
    Shutdown,
    Job_Input,
    Job_Topology,
    Job_Classify,
    Job_Clip,
    Job_Cook,
    Collection,
}
PHASE_NAMES :: [Phase]string{.Geometry="geometry", .Setup="setup", .Damage="damage", .Connectivity="connectivity", .Prepare="prepare", .Stage="stage", .Admission="admission", .Commit="commit", .Retire="retire", .Physics="physics", .Shutdown="shutdown", .Job_Input="job_input", .Job_Topology="job_topology", .Job_Classify="job_classify", .Job_Clip="job_clip", .Job_Cook="job_cook", .Collection="collection"};
Observation_Mode :: enum u8
{
    Timing,
    Memory,
}
Observation :: struct
{
    mode: Observation_Mode,
    tracker: mem.Tracking_Allocator,
}
Phase_Metric :: struct
{
    ns: i64,
    calls: int,
    allocations: i64,
}
Stamp :: struct
{
    tick: time.Tick,
    allocations: i64,
}
Frame_Kind :: enum u8
{
    Before,
    Deferred,
    After,
}
Frame :: struct
{
    kind: Frame_Kind,
    index: int,
    physics_ns, transaction_ns, live_bytes, peak_bytes: i64,
    stats: physics.World_Stats,
    pending: int,
}
Cut_Record :: struct
{
    sequence: u64,
    root, depth, source_vertices, result_vertices: int,
    phase_ns: [Phase]i64,
}
Sample :: struct
{
    cuts: [MAX_RUNTIME_ROOTS*3]Cut_Record,
    cut_count: int,
    operation: string,
    phase: [Phase]Phase_Metric,
    frames: [PRE_STEPS+DEFER_STEPS+MAX_RUNTIME_ROOTS+MAX_FRAMES]Frame,
    frame_count, steps, damage_commands, graph_work, replacements, created_bodies, deferred: int,
    geometry_bytes: int,
    retained_setup, retained_fragments, peak_bytes: i64,
    caller_workspace_bytes, admitted_bytes, attempt_bodies, attempt_collision, attempt_work: u64,
    final_bodies: int,
    initial_bodies, asset_count, source_hulls, min_vertices, max_vertices, thin_hulls: int,
    reserved_child_pairs, transaction_capacity: int,
    conservation_error: f64,
    material_mass: f64,
}

phase_begin :: proc (observation: ^Observation) -> Stamp
{
    stamp: Stamp;
    if observation.mode == .Memory
    {
        stamp.allocations = observation.tracker.total_allocation_count;
    }
    stamp.tick = time.tick_now();
    return stamp;
}
phase_end :: proc (observation: ^Observation, sample: ^Sample, phase: Phase, stamp: Stamp)
{
    elapsed: i64 = i64(time.tick_diff(stamp.tick, time.tick_now()));
    sample.phase[phase].ns += elapsed;
    sample.phase[phase].calls += 1;
    if observation.mode == .Memory
    {
        sample.phase[phase].allocations += observation.tracker.total_allocation_count-stamp.allocations;
    }
}

// caller observes native state only after each joined step, outside its timer
measured_step :: proc (c: ^app.Loaded_Case, observation: ^Observation, sample: ^Sample,
    kind: Frame_Kind, index, pending: int, transaction_ns: i64 = 0) -> physics.Status
{
    stamp: Stamp = phase_begin(observation);
    before: i64 = sample.phase[.Physics].ns;
    status: physics.Status = app.loaded_case_step(c);
    phase_end(observation, sample, .Physics, stamp);
    if status != .Ok
    {
        return status;
    }
    stats: physics.World_Stats;
    stats, status = physics.world_stats(&c.world);
    if status != .Ok
    {
        return status;
    }
    sample.frames[sample.frame_count] = {kind=kind, index=index, pending=pending, stats=stats,
        physics_ns=sample.phase[.Physics].ns-before, transaction_ns=transaction_ns};
    if observation.mode == .Memory
    {
        sample.frames[sample.frame_count].live_bytes = observation.tracker.current_memory_allocated;
        sample.frames[sample.frame_count].peak_bytes = observation.tracker.peak_memory_allocated;
    }
    sample.frame_count += 1;
    sample.steps += 1;
    return .Ok;
}

prepare_stage :: proc (c: ^app.Loaded_Case, count: int,
    observation: ^Observation, sample: ^Sample) -> (destruction.Split_Plan, destruction.Split_Plan_Workspace, physics.Status)
{
    sample.operation = "capture/physical plan";
    stamp: Stamp = phase_begin(observation);
    parent_handle: physics.Body_Handle = c.mapping.entries[0].body;
    if physics.body_awaken(&c.world, parent_handle) != .Ok
    {
        return {}, {}, .Invalid_Argument;
    }
    target: destruction.Staging_Target;
    parent: physics.Body_State;
    stage_status: destruction.Staging_Status;
    target, parent, stage_status = destruction.staging_target_capture(&c.world, parent_handle);
    if stage_status != .Ok
    {
        return {}, {}, .Invalid_Argument;
    }
    workspace: destruction.Split_Plan_Workspace = {children=c.physical_children[:], members=c.plan_members[:], pieces=c.pieces[:]};
    policy: destruction.Anchor_Policy = .Reject_Anchored;
    if parent.local_inertia.inverse_mass == 0
    {
        policy = .Fixed;
    }
    plan: destruction.Split_Plan;
    split_status: destruction.Split_Status;
    plan, split_status = destruction.split_plan_prepare(c.instances[:], c.id, c.mass, parent, c.changes[:count], workspace, policy);
    phase_end(observation, sample, .Prepare, stamp);
    if split_status != .Ok
    {
        return {}, {}, .Invalid_Description;
    }
    stamp = phase_begin(observation);
    sample.operation = "shape staging";
    stage_status = destruction.shape_stage_prepare(&c.world, &c.cache, target, c.instances[:], plan, workspace, &c.stage);
    phase_end(observation, sample, .Stage, stamp);
    if stage_status != .Ok
    {
        return {}, {}, .Capacity_Missing;
    }
    return plan, workspace, .Ok;
}

// one explicit fracture event. undamaged scenes never call this function. the
// deferred case repeats planning/staging only, never damage/graph or geometry cooking
fracture_once :: proc (c: ^app.Loaded_Case, scene: Scene,
    observation: ^Observation, sample: ^Sample) -> (i64, physics.Status)
{
    stamp: Stamp = phase_begin(observation);
    sample.operation = "enqueue/apply damage";
    for health, index in c.instances[0].bond_health
    {
        if (scene == .Single64 && index != 31) || (scene == .Fixed64 && index < 7)
        {
            continue;
        }
        command: [1]destruction.Damage_Command = {{instance=c.id, bond=destruction.Bond_ID(index), amount=health}};
        if destruction.damage_enqueue(&c.queue, command[:]) != .Ok
        {
            return 0, .Capacity_Missing;
        }
        sample.damage_commands += 1;
    }
    damage: destruction.Damage_Result = destruction.damage_apply(&c.queue, 256);
    phase_end(observation, sample, .Damage, stamp);
    if damage.status != .Ok
    {
        return 0, .Invalid_Description;
    }
    stamp = phase_begin(observation);
    sample.operation = "connectivity";
    graph: destruction.Connectivity_Workspace = {chunk_capacity=64, visited=c.visited[:], members=c.graph_members[:], changes=c.changes[:]};
    partition: destruction.Connectivity_Result = destruction.connectivity_update(c.instances[:], c.id, &graph, 100000);
    phase_end(observation, sample, .Connectivity, stamp);
    if partition.status != .Ok || partition.published != fixture_expected_bodies(scene)
    {
        return 0, .Invalid_Description;
    }
    sample.graph_work = partition.work;
    admission: destruction.Fragment_Admission;
    slots: [1]destruction.Admission_Slot;
    token: destruction.Fracture_Token = {object=1, generation=1, revision=1};
    ticket: destruction.Admission_Ticket;
    admission_status: destruction.Admission_Status;
    limits: destruction.Admission_Limits = {pending_cuts=1, staged_bytes=size_of(app.Loaded_Case),
        created_bodies=64, collision_units=100000, commit_work=100000};
    if scene == .Deferred64
    {
        limits.created_bodies = 0;
    }
    stamp = phase_begin(observation);
    sample.operation = "admission bind/enqueue";
    admission_status = destruction.admission_bind(&admission, slots[:], limits);
    if admission_status == .Ok
    {
        ticket, admission_status = destruction.admission_enqueue(&admission, 1, token, size_of(app.Loaded_Case));
    }
    phase_end(observation, sample, .Admission, stamp);
    if admission_status != .Ok
    {
        return 0, .Capacity_Missing;
    }
    sample.admitted_bytes = admission.staged_bytes;
    input_ns: i64 = sample.phase[.Damage].ns+sample.phase[.Connectivity].ns+sample.phase[.Admission].ns;
    // the original body's identity must survive all deferred attempts
    source: physics.Body_Handle = c.mapping.entries[0].body;
    deferred_count: int = DEFER_STEPS if scene == .Deferred64 else 0;
    for attempt: int = 0; attempt <= deferred_count; attempt += 1
    {
        start_total: time.Tick = time.tick_now();
        stamp = phase_begin(observation);
        if destruction.admission_begin_frame(&admission, u64(attempt+1)) != .Ok
        {
            return 0, .Invalid_Argument;
        }
        if attempt == deferred_count
        {
            limits.created_bodies = 64;
            if destruction.admission_set_limits(&admission, limits) != .Ok
            {
                return 0, .Invalid_Argument;
            }
        }
        phase_end(observation, sample, .Admission, stamp);
        plan: destruction.Split_Plan;
        workspace: destruction.Split_Plan_Workspace;
        status: physics.Status;
        plan, workspace, status = prepare_stage(c, partition.published, observation, sample);
        if status != .Ok
        {
            return 0, status;
        }
        stamp = phase_begin(observation);
        cost: destruction.Admission_Cost;
        sample.operation = "admission cost/start";
        cost, admission_status = destruction.admission_split_cost(&c.bundle.asset, plan, workspace);
        if admission_status == .Ok
        {
            admission_status = destruction.admission_start(&admission, ticket, token, cost);
        }
        phase_end(observation, sample, .Admission, stamp);
        if attempt < deferred_count
        {
            if admission_status != .Body_Limit || admission.used.created_bodies != 0 || c.mapping.entries[0].body != source
            {
                return 0, .Invalid_Description;
            }
            stamp = phase_begin(observation);
            stage_status: destruction.Staging_Status = destruction.shape_stage_discard(&c.world, &c.stage);
            phase_end(observation, sample, .Retire, stamp);
            if stage_status != .Ok
            {
                return 0, .Shape_In_Use;
            }
            stats: physics.World_Stats;
            stats, status = physics.world_stats(&c.world);
            if status != .Ok || stats.active_bodies+stats.sleeping_bodies != 1
            {
                return 0, .Invalid_Description;
            }
            sample.deferred += 1;
            transaction_ns: i64 = i64(time.tick_diff(start_total, time.tick_now()))+(input_ns if attempt == 0 else 0);
            status = measured_step(c, observation, sample, .Deferred, attempt, admission.count, transaction_ns);
            if status != .Ok
            {
                return 0, status;
            }
            continue;
        }
        if admission_status != .Ok
        {
            return 0, .Capacity_Missing;
        }
        stamp = phase_begin(observation);
        sample.operation = "replacement commit";
        result: destruction.Commit_Result = destruction.replacement_commit(&c.world, &c.mapping, c.instances[:],
            plan, workspace, &c.stage, &c.transaction, &c.output);
        phase_end(observation, sample, .Commit, stamp);
        if result.status != .Ok
        {
            return 0, .Invalid_Description;
        }
        sample.replacements += int(c.output.event_count);
        sample.created_bodies += int(c.output.fragment_count);
        sample.attempt_bodies += admission.used.created_bodies;
        sample.attempt_collision += admission.used.collision_units;
        sample.attempt_work += admission.used.commit_work;
        stamp = phase_begin(observation);
        admission_status = destruction.admission_finish(&admission, ticket, .Published);
        if admission_status == .Ok
        {
            admission_status = destruction.admission_close(&admission);
        }
        phase_end(observation, sample, .Admission, stamp);
        if admission_status != .Ok
        {
            return 0, .Invalid_Description;
        }
        stamp = phase_begin(observation);
        sample.operation = "publication release";
        commit_status: destruction.Commit_Status = destruction.replacement_output_release(&c.world, &c.output);
        phase_end(observation, sample, .Retire, stamp);
        if commit_status != .Ok
        {
            return 0, .Shape_In_Use;
        }
        // input belongs to its actual first attempt, including a deferred frame
        return i64(time.tick_diff(start_total, time.tick_now()))+(input_ns if attempt == 0 else 0), .Ok;
    }
    return 0, .Invalid_Description;
}

run_scene :: proc (scene: Scene, workers, frame_count: int, observation: ^Observation, sample: ^Sample) -> physics.Status
{
    if workers < 1 || workers > 64 || frame_count <= 0 || frame_count > MAX_FRAMES
    {
        return .Invalid_Argument;
    }
    if scene == .Runtime64 || scene == .Runtime256
    {
        return run_runtime_scene(scene, workers, frame_count, observation, sample);
    }
    if scene in (bit_set[Scene]{.Compound_Unused, .Compound_Idle, .Burst256, .Mixed64, .Independent64})
    {
        return run_representative_scene(scene, workers, frame_count, observation, sample);
    }
    sample^ = {};
    sample.caller_workspace_bytes = size_of(app.Loaded_Case);
    allocator: mem.Allocator = context.allocator;
    if observation.mode == .Memory
    {
        allocator = mem.tracking_allocator(&observation.tracker);
    }
    stamp: Stamp = phase_begin(observation);
    data: []byte;
    status: physics.Status;
    sample.operation = "geometry";
    data, status = fixture_encode(scene, allocator);
    phase_end(observation, sample, .Geometry, stamp);
    if status != .Ok
    {
        return status;
    }
    sample.geometry_bytes = len(data);
    c: app.Loaded_Case;
    stamp = phase_begin(observation);
    sample.operation = "loaded setup";
    status = app.loaded_case_create(&c, data, i32(workers), allocator);
    if status == .Ok
    {
        // all possible unordered pairs of authored leaves plus the floor.
        // native collision scratch is partitioned equally among workers. one
        // parent pair can require this entire bound on one worker. reserve
        // that bound per worker at setup, not after a failed timed step
        n: i32 = i32(len(c.bundle.asset.chunks));
        pair_bound: i32 = n*(n+1)/2;
        status = physics.world_ensure_capacity(&c.world, {
            bodies=2*n+1, statics=1, inactive_body_sets=1, shapes_per_type=n+8,
            constraints=max(32, n*8), initial_constraints_per_type_batch=8,
            minimum_constraints_per_body=4, broad_phase_candidates=pair_bound,
            pairs=pair_bound, collision_child_pairs=pair_bound*i32(workers),
            inactive_pairs=pair_bound, pending_pairs_per_worker=pair_bound,
        });
    }
    delete(data, allocator);
    phase_end(observation, sample, .Setup, stamp);
    if status != .Ok
    {
        _ = app.loaded_case_destroy(&c);
        return status;
    }
    defer app.loaded_case_destroy(&c);
    if observation.mode == .Memory
    {
        sample.retained_setup = observation.tracker.current_memory_allocated;
    }
    for index: int = 0; index < PRE_STEPS; index += 1
    {
        sample.operation = "pre-step";
        status = measured_step(&c, observation, sample, .Before, index, 0);
        if status != .Ok
        {
            return status;
        }
    }
    transaction_ns: i64;
    if scene != .Undamaged16 && scene != .Undamaged64
    {
        transaction_ns, status = fracture_once(&c, scene, observation, sample);
        if status != .Ok
        {
            return status;
        }
    }
    if observation.mode == .Memory
    {
        sample.retained_fragments = observation.tracker.current_memory_allocated;
    }
    sample.operation = "population/mass/bounds validation";
    status = fixture_validate(&c, scene);
    if status != .Ok
    {
        return status;
    }
    for index: int = 0; index < frame_count; index += 1
    {
        sample.operation = "post-step";
        status = measured_step(&c, observation, sample, .After, index, 0, transaction_ns if index == 0 else 0);
        if status != .Ok
        {
            return status;
        }
    }
    sample.operation = "population/mass/bounds validation";
    status = fixture_validate(&c, scene);
    if status != .Ok
    {
        return status;
    }
    sample.final_bodies = fixture_expected_bodies(scene);
    sample.material_mass = f64(len(c.bundle.asset.chunks));
    if observation.mode == .Memory
    {
        sample.peak_bytes = observation.tracker.peak_memory_allocated;
    }
    stamp = phase_begin(observation);
    sample.operation = "shutdown";
    status = app.loaded_case_destroy(&c);
    phase_end(observation, sample, .Shutdown, stamp);
    if observation.mode == .Memory
    {
        sample.peak_bytes = observation.tracker.peak_memory_allocated;
    }
    if observation.mode == .Memory && (observation.tracker.current_memory_allocated != 0 || len(observation.tracker.allocation_map) != 0)
    {
        return .Shape_In_Use;
    }
    return status;
}
