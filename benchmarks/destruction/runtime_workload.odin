package destruction_benchmark

import "core:mem"
import "core:time"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

runtime_measured_step :: proc (f: ^Runtime_Fixture, observation: ^Observation, sample: ^Sample,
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
    frame^ = {kind=kind, index=index, stats=stats, physics_ns=sample.phase[.Physics].ns-before,
        transaction_ns=transaction_ns};
    if observation.mode == .Memory
    {
        frame.live_bytes = observation.tracker.current_memory_allocated;
        frame.peak_bytes = observation.tracker.peak_memory_allocated;
    }
    if kind == .Before && index == 0
    {
        sample.initial_bodies = stats.active_bodies + stats.sleeping_bodies;
    }
    sample.frame_count += 1;
    sample.steps += 1;
    return .Ok;
}

// one actual publication, preparation and replacement. Phase Prepare includes
// physical planning and cold native hull imports, as owned by runtime_cut_prepare.
// splitting that API just for a timer would change the measured implementation
runtime_measured_cut :: proc (f: ^Runtime_Fixture, source: ^cooking.Cooked_Hull,
    root, local_cut: int, mass: f32, parent: physics.Body_Handle,
    source_mapping: ^destruction.Body_Map, component: destruction.Component_ID,
    observation: ^Observation, sample: ^Sample) -> physics.Status
{
    prior: [Phase]Phase_Metric = sample.phase;
    sequence: u64 = u64(root*3+local_cut+1);
    request: destruction.Fracture_Request = {token={object=sequence, generation=1, revision=1},
        sequence=sequence, plane_id=sequence, mass=mass,
        plane={normal={1, 0, 0}, offset=0.137}};
    if local_cut > 0
    {
        request.source_depth = 1;
        request.plane = {normal={0, 1, 0}, offset=0.073};
    }
    limits: destruction.Fracture_Limits = {points=256, faces=128, indices=2048,
        cut_depth=2, fragments=2, output_bytes=1<<20, working_bytes=1<<20};
    job: ^destruction.Fracture_Job = &f.jobs[local_cut];
    stamp: Stamp = phase_begin(observation);
    sample.operation = "job input";
    job_status: destruction.Fracture_Job_Status = destruction.fracture_job_prepare(&f.worker, job, source, request, limits);
    phase_end(observation, sample, .Job_Input, stamp);
    if job_status != .Ok
    {
        return .Invalid_Description;
    }
    phases: [4]Phase = {.Job_Topology, .Job_Classify, .Job_Clip, .Job_Cook};
    phase_names: [Phase]string = PHASE_NAMES;
    for phase, index in phases
    {
        sample.operation = phase_names[phase];
        stamp = phase_begin(observation);
        operations: u32;
        job_status, operations = destruction.fracture_job_advance(job, 1);
        phase_end(observation, sample, phase, stamp);
        if operations != 1 || (index < 3 && job_status != .Pending) || (index == 3 && job_status != .Ok)
        {
            return .Invalid_Description;
        }
    }
    stamp = phase_begin(observation);
    sample.operation = "ordered collection";
    current: [1]destruction.Fracture_Token = {request.token};
    publications: [1]destruction.Fracture_Publication;
    collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(
        f.jobs[local_cut:local_cut+1], current[:], 0, publications[:], 1);
    phase_end(observation, sample, .Collection, stamp);
    if collection.status != .Ok || collection.count != 1 || publications[0].state != .Ready
    {
        return .Invalid_Description;
    }
    stamp = phase_begin(observation);
    sample.operation = "physical prepare and cold import";
    cut_status: destruction.Runtime_Cut_Status = destruction.runtime_cut_prepare(&f.world, &f.metadata,
        publications[0], current[0], parent, physics.material_default(), &f.cut, source_mapping, component);
    phase_end(observation, sample, .Prepare, stamp);
    if cut_status != .Ok
    {
        return .Invalid_Description;
    }
    // independent mass and inherited linear momentum check, before mutation
    before: physics.Body_State;
    status: physics.Status;
    before, status = physics.body_get(&f.world, parent);
    if status != .Ok
    {
        return status;
    }
    stamp = phase_begin(observation);
    sample.operation = "runtime commit";
    cut_status = destruction.runtime_cut_commit(&f.world, &f.cut, current[0], &f.output);
    phase_end(observation, sample, .Commit, stamp);
    if f.cut.state == .Active && local_cut == 0
    {
        f.parents[root] = physics.body_handle_invalid();
    }
    if cut_status != .Ok
    {
        return .Invalid_Description;
    }
    sample.created_bodies += int(f.output.fragment_count);
    sample.replacements += int(f.output.event_count);
    total_mass: f64;
    momentum: [3]f64;
    for entry in f.cut.mapping.entries
    {
        child: physics.Body_State;
        child, status = physics.body_get(&f.world, entry.body);
        if status != .Ok || child.local_inertia.inverse_mass <= 0
        {
            return .Invalid_Description;
        }
        m: f64 = 1/f64(child.local_inertia.inverse_mass);
        total_mass += m;
        momentum[0] += m*f64(child.velocity.linear.x);
        momentum[1] += m*f64(child.velocity.linear.y);
        momentum[2] += m*f64(child.velocity.linear.z);
    }
    parent_mass: f64 = 1/f64(before.local_inertia.inverse_mass);
    velocity: [3]f64 = {f64(before.velocity.linear.x), f64(before.velocity.linear.y), f64(before.velocity.linear.z)};
    sample.conservation_error = max(sample.conservation_error, abs(total_mass-parent_mass)/parent_mass);
    if abs(total_mass-parent_mass) > 2e-4*parent_mass
    {
        return .Invalid_Description;
    }
    for value, axis in momentum
    {
        sample.conservation_error = max(sample.conservation_error,
            abs(value-parent_mass*velocity[axis])/(parent_mass*max(1, abs(velocity[axis]))));
        if abs(value-parent_mass*velocity[axis]) > 3e-4*parent_mass*max(1, abs(velocity[axis]))
        {
            return .Invalid_Description;
        }
    }
    stamp = phase_begin(observation);
    sample.operation = "ownership transfer and retirement";
    f.maps[f.map_count], cut_status = destruction.runtime_cut_take_bodies(&f.cut, f.entries[f.map_count][:]);
    if cut_status == .Ok
    {
        f.map_count += 1;
    }
    commit_status: destruction.Commit_Status = destruction.replacement_output_release(&f.world, &f.output);
    phase_end(observation, sample, .Retire, stamp);
    if cut_status != .Ok || commit_status != .Ok
    {
        return .Shape_In_Use;
    }
    record: ^Cut_Record = &sample.cuts[sample.cut_count];
    record^ = {sequence=sequence, root=root, depth=int(request.source_depth),
        source_vertices=int(job.snapshot.point_count),
        result_vertices=int(job.result.front.cooked.hull.point_count+job.result.back.cooked.hull.point_count)};
    for phase in Phase
    {
        record.phase_ns[phase] = sample.phase[phase].ns-prior[phase].ns;
    }
    sample.cut_count += 1;
    return .Ok;
}

runtime_validate :: proc (f: ^Runtime_Fixture) -> physics.Status
{
    count: int;
    mass: f64;
    for index: int = 0; index < f.map_count; index += 1
    {
        for entry in f.maps[index].entries
        {
            if entry.body == physics.body_handle_invalid()
            {
                continue;
            }
            body: physics.Body_State;
            status: physics.Status;
            body, status = physics.body_get(&f.world, entry.body);
            if status != .Ok || body.collidable.shape != entry.owned_shape || body.local_inertia.inverse_mass <= 0
            {
                return .Invalid_Description;
            }
            count += 1;
            mass += 1/f64(body.local_inertia.inverse_mass);
            values: [13]f32 = {body.pose.position.x, body.pose.position.y, body.pose.position.z,
                body.pose.orientation.x, body.pose.orientation.y, body.pose.orientation.z, body.pose.orientation.w,
                body.velocity.linear.x, body.velocity.linear.y, body.velocity.linear.z,
                body.velocity.angular.x, body.velocity.angular.y, body.velocity.angular.z};
            for value in values
            {
                if transmute(u32)value&0x7f80_0000 == 0x7f80_0000
                {
                    return .Invalid_Description;
                }
            }
            if body.pose.position.y < -0.3 || abs(body.pose.position.x) > 45 || abs(body.pose.position.z) > 45
            {
                return .Invalid_Description;
            }
        }
    }
    stats: physics.World_Stats;
    status: physics.Status;
    stats, status = physics.world_stats(&f.world);
    if status != .Ok || count != f.root_count*4 || stats.active_bodies+stats.sleeping_bodies != count ||
        abs(mass-f64(f.root_count*4)) > 2e-4*f64(f.root_count*4)
    {
        return .Invalid_Description;
    }
    return .Ok;
}

run_runtime_scene :: proc (scene: Scene, workers, frame_count: int, observation: ^Observation, sample: ^Sample) -> physics.Status
{
    sample^ = {};
    allocator: mem.Allocator = context.allocator;
    if observation.mode == .Memory
    {
        allocator = mem.tracking_allocator(&observation.tracker);
    }
    f: Runtime_Fixture;
    sample.caller_workspace_bytes = size_of(Runtime_Fixture);
    count: int = 16 if scene == .Runtime64 else 64;
    sample.operation = "unique source geometry";
    stamp: Stamp = phase_begin(observation);
    status: physics.Status = runtime_fixture_geometry(&f, count, allocator);
    phase_end(observation, sample, .Geometry, stamp);
    if status == .Ok
    {
        sample.operation = "runtime setup";
        stamp = phase_begin(observation);
        status = runtime_fixture_world(&f, i32(workers), allocator);
        phase_end(observation, sample, .Setup, stamp);
    }
    if status != .Ok
    {
        _ = runtime_fixture_destroy(&f);
        return status;
    }
    defer runtime_fixture_destroy(&f);
    sample.source_hulls = f.root_count;
    sample.reserved_child_pairs = 64 * workers;
    sample.transaction_capacity = len(f.fragments);
    if observation.mode == .Memory
    {
        sample.retained_setup = observation.tracker.current_memory_allocated;
    }
    for step: int = 0; step < PRE_STEPS; step += 1
    {
        sample.operation = "runtime pre-step";
        status = runtime_measured_step(&f, observation, sample, .Before, step);
        if status != .Ok
        {
            return status;
        }
    }
    carry_ns: i64;
    for root: int = 0; root < count; root += 1
    {
        start: time.Tick = time.tick_now();
        status = runtime_measured_cut(&f, &f.roots[root], root, 0, 4, f.parents[root], nil, 0, observation, sample);
        if status != .Ok
        {
            return status;
        }
        sample.operation = "runtime stepped recut";
        status = runtime_measured_step(&f, observation, sample, .Before, PRE_STEPS+root,
            carry_ns+i64(time.tick_diff(start, time.tick_now())));
        if status != .Ok
        {
            return status;
        }
        start = time.tick_now();
        source_map: ^destruction.Body_Map = &f.maps[f.map_count-1];
        halves: [2]^cooking.Cooked_Cut_Half = {&f.jobs[0].result.front, &f.jobs[0].result.back};
        for half, side in halves
        {
            status = runtime_measured_cut(&f, &half.cooked, root, side+1, half.mass,
                source_map.entries[side].body, source_map, destruction.Component_ID(side), observation, sample);
            if status != .Ok
            {
                return status;
            }
        }
        stamp = phase_begin(observation);
        sample.operation = "job retirement";
        for &job in f.jobs
        {
            if destruction.fracture_job_release(&job) != .Ok
            {
                return .Shape_In_Use;
            }
        }
        phase_end(observation, sample, .Retire, stamp);
        carry_ns = i64(time.tick_diff(start, time.tick_now()));
    }
    sample.operation = "runtime independent ownership validation";
    status = runtime_validate(&f);
    if status != .Ok
    {
        return status;
    }
    // no job or cooking owner is needed by the imported debris. keep the
    // source owners until timed Shutdown only to make their full cost visible
    if observation.mode == .Memory
    {
        sample.retained_fragments = observation.tracker.current_memory_allocated;
    }
    for step: int = 0; step < frame_count; step += 1
    {
        sample.operation = "runtime aftermath";
        status = runtime_measured_step(&f, observation, sample, .After, step, carry_ns if step == 0 else 0);
        if status != .Ok
        {
            return status;
        }
    }
    sample.operation = "runtime final validation";
    status = runtime_validate(&f);
    if status != .Ok
    {
        return status;
    }
    sample.final_bodies = count*4;
    sample.material_mass = f64(count*4);
    sample.operation = "runtime shutdown";
    stamp = phase_begin(observation);
    status = runtime_fixture_destroy(&f);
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
