package convex_shards

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"

import workload "entasis_tools:benchmark/workload"

import "core:fmt"
import core_math "core:math"
import "core:mem"
import "core:os"
import "core:time"
import simulation "entasis:internal/simulation"

Primitive_State :: enum u8
{
    Overlap,
    Separated,
}
Primitive_Output_Mode :: enum u8
{
    Digest,
    Complete,
}
PRIMITIVE_STATE_NAMES :: [Primitive_State]string{.Overlap="overlap", .Separated="separated"};
PRIMITIVE_SIDES :: [2]int{16, 128};
PRIMITIVE_BATCH_COUNTS :: [3]int{1, 3, 8};
PRIMITIVE_CELL_COUNT :: 24;
PRIMITIVE_PAIR_CAPACITY :: 8;
PRIMITIVE_HASH_SEED :: u64(0xcbf29ce484222325);

Primitive_Cell :: struct
{
    state: Primitive_State,
    sides: int,
    ownership: Ownership,
    pairs: int,
}
Primitive_Group_Result :: struct
{
    parents, contacts, digest: u64,
}
Primitive_Group_Output :: struct
{
    result: Primitive_Group_Result,
    order: [PRIMITIVE_PAIR_CAPACITY]i32,
    manifolds: [PRIMITIVE_PAIR_CAPACITY]simulation.Convex_Contact_Manifold,
    published: u32,
}
Primitive_Sink :: struct
{
    result: ^Primitive_Group_Result,
    complete: ^Primitive_Group_Output,
    group: int,
    pairs: int,
}
Primitive_Worker :: struct
{
    tracker: mem.Tracking_Allocator,
    pool: memory.Buffer_Pool,
    shapes: simulation.Shape_Registry,
    tasks: simulation.Collision_Task_Registry,
    batcher: simulation.Collision_Batcher,
    storage: [PRIMITIVE_PAIR_CAPACITY]simulation.Collision_Batcher_Pair,
    hulls: [PRIMITIVE_PAIR_CAPACITY]simulation.Convex_Hull,
    hull_indices: [PRIMITIVE_PAIR_CAPACITY]simulation.Typed_Index,
    box_index: simulation.Typed_Index,
    owned_hulls: int,
    sink: Primitive_Sink,
    status: simulation.Physics_Status,
}
Primitive_Pool_Observation :: struct
{
    requests: i64,
    backing, capacity: u64,
}
Primitive_Work :: struct
{
    workers: []Primitive_Worker,
    dispatcher: threading.Thread_Dispatcher,
    cell: Primitive_Cell,
    poses_a, poses_b: [8][PRIMITIVE_PAIR_CAPACITY]simulation.Rigid_Pose,
    results: [GROUP_COUNT]Primitive_Group_Result,
    outputs: []Primitive_Group_Output,
    mode: Primitive_Output_Mode,
}
Primitive_Sample :: struct
{
    elapsed_ms: f64,
    parents, contacts, digest: u64,
    validated_parents, validated_contacts: u64,
    before, after: Primitive_Pool_Observation,
    dispatcher_before, dispatcher_after: u64,
}

primitive_cells :: proc() -> [PRIMITIVE_CELL_COUNT]Primitive_Cell
{
    result: [PRIMITIVE_CELL_COUNT]Primitive_Cell;
    index: int;
    for state in Primitive_State
    {
        for sides in PRIMITIVE_SIDES
        {
            for ownership in Ownership
            {
                for pairs in PRIMITIVE_BATCH_COUNTS
                {
                    result[index] = {state=state, sides=sides, ownership=ownership, pairs=pairs};
                    index += 1;
                }
            }
        }
    }
    return result;
}

primitive_metric_name :: proc(cell: Primitive_Cell, storage: []u8) -> string
{
    states: [Primitive_State]string = PRIMITIVE_STATE_NAMES;
    owners: [Ownership]string = OWNERSHIP_NAMES;
    return fmt.bprintf(storage, "box_hull_%s_sides%d_%s_pairs%d", states[cell.state], cell.sides, owners[cell.ownership], cell.pairs);
}

// consume all published fields, including inactive contact tails, in callback order
primitive_completed :: proc "contextless" (user_context: rawptr, pair_id: i32, manifold: ^simulation.Manifold_Result) -> simulation.Physics_Status
{
    sink: ^Primitive_Sink = (^Primitive_Sink)(user_context);
    pair: int = int(pair_id)-sink.group*PRIMITIVE_PAIR_CAPACITY;
    if manifold == nil || manifold.kind != .Convex || pair < 0 || pair >= sink.pairs ||
        sink.result.parents >= u64(sink.pairs) || manifold.convex.count < 0 || manifold.convex.count > 4
    {
        return .Invalid_Description;
    }
    result: simulation.Convex_Contact_Manifold = manifold.convex;
    words: [27]u32 = transmute([27]u32)result;
    digest: u64 = sink.result.digest ~ u64(u32(pair_id));
    for word in words
    {
        digest = (digest ~ u64(word))*0x100000001b3;
    }
    if sink.complete != nil
    {
        bit: u32 = 1<<u32(pair);
        if sink.complete.published & bit != 0
        {
            return .Invalid_Description;
        }
        sink.complete.published |= bit;
        sink.complete.order[int(sink.result.parents)] = pair_id;
        sink.complete.manifolds[pair] = result;
    }
    sink.result.parents += 1;
    sink.result.contacts += u64(result.count);
    sink.result.digest = digest;
    return .Ok;
}

primitive_worker_dispose :: proc(worker: ^Primitive_Worker)
{
    if worker.batcher.state != .Uninitialized
    {
        _ = simulation.collision_batcher_dispose(&worker.batcher);
    }
    if worker.shapes.state == .Allocated
    {
        _ = simulation.shape_registry_dispose(&worker.shapes);
    }
    for index: int = 0; index < worker.owned_hulls; index += 1
    {
        _ = simulation.convex_hull_dispose(&worker.hulls[index], &worker.pool);
    }
    if worker.pool.state == .Ready
    {
        _ = memory.buffer_pool_dispose(&worker.pool);
    }
    mem.tracking_allocator_destroy(&worker.tracker);
}

primitive_work_dispose :: proc(work: ^Primitive_Work)
{
    _ = threading.thread_dispatcher_shutdown(&work.dispatcher);
    for &worker in work.workers
    {
        primitive_worker_dispose(&worker);
    }
    delete(work.workers, context.allocator);
    work.workers = nil;
}

// the immutable prism/box recipe and eight poses match the donor's Box-Hull probe
primitive_work_create :: proc(work: ^Primitive_Work, prototype: ^simulation.Convex_Hull, cell: Primitive_Cell, workers: int) -> simulation.Physics_Status
{
    allocation_error: mem.Allocator_Error;
    work.workers, allocation_error = make([]Primitive_Worker, workers, context.allocator);
    if allocation_error != nil
    {
        return .Capacity_Missing;
    }
    work.cell = cell;
    for &worker in work.workers
    {
        mem.tracking_allocator_init(&worker.tracker, context.allocator, context.allocator);
        if memory.buffer_pool_initialize_with_allocator(&worker.pool, mem.tracking_allocator(&worker.tracker), 65536) != .Ok
        {
            return .Capacity_Missing;
        }
        status: simulation.Physics_Status = simulation.shape_registry_initialize(&worker.shapes, 16, &worker.pool);
        if status != .Ok
        {
            return status;
        }
        status = simulation.collision_task_registry_initialize(&worker.tasks);
        if status != .Ok
        {
            return status;
        }
        for pair: int = 0; pair < PRIMITIVE_PAIR_CAPACITY; pair += 1
        {
            if cell.ownership == .Separate
            {
                status = hull_copy(&worker.hulls[pair], prototype, &worker.pool);
                if status != .Ok
                {
                    return status;
                }
                worker.owned_hulls += 1;
            }
            else
            {
                worker.hulls[pair] = prototype^;
            }
            if pair == 0 || cell.ownership == .Separate
            {
                worker.hull_indices[pair], status = simulation.shape_registry_add(&worker.shapes, simulation.CONVEX_HULL_TYPE_ID, &worker.hulls[pair]);
                if status != .Ok
                {
                    return status;
                }
            }
            else
            {
                worker.hull_indices[pair] = worker.hull_indices[0];
            }
        }
        box: simulation.Box = {0.65, 0.6, 0.7};
        worker.box_index, status = simulation.shape_registry_add(&worker.shapes, simulation.BOX_TYPE_ID, &box);
        if status != .Ok
        {
            return status;
        }
        status = simulation.collision_batcher_initialize(&worker.batcher,
            {memory=&worker.storage[0], length=PRIMITIVE_PAIR_CAPACITY, id=-1},
            &worker.shapes, &worker.tasks, {pair_completed=primitive_completed}, &worker.sink, &worker.pool, PRIMITIVE_PAIR_CAPACITY);
        if status != .Ok
        {
            return status;
        }
    }
    for variant: int = 0; variant < 8; variant += 1
    {
        for pair: int = 0; pair < PRIMITIVE_PAIR_CAPACITY; pair += 1
        {
            angle: f32 = f32(pair+variant)*0.13;
            work.poses_a[variant][pair] = {
                position={f32(pair%5-2)*0.04, 1.42+f32(variant%3)*0.02, f32(pair%7-3)*0.02},
                orientation=math.quaternion_normalize({0.01, core_math.sin(angle*0.5), 0.02, core_math.cos(angle*0.5)}),
            };
            work.poses_b[variant][pair] = {orientation=math.quaternion_normalize({0.015, core_math.sin(angle*0.35), -0.012, core_math.cos(angle*0.35)})};
            if cell.state == .Separated
            {
                work.poses_a[variant][pair].position.y = 5;
            }
        }
    }
    if threading.thread_dispatcher_initialize(&work.dispatcher, workers) != .Ok
    {
        return .Capacity_Missing;
    }
    return .Ok;
}

primitive_collision_worker :: proc "contextless" (worker_index: int, boundary: ^threading.Thread_Dispatcher_Boundary)
{
    work: ^Primitive_Work = (^Primitive_Work)(boundary.unmanaged_context);
    worker: ^Primitive_Worker = &work.workers[worker_index];
    start: int = GROUP_COUNT*worker_index/len(work.workers);
    end: int = GROUP_COUNT*(worker_index+1)/len(work.workers);
    worker.status = .Ok;
    for group: int = start; group < end; group += 1
    {
        result: ^Primitive_Group_Result = &work.results[group];
        result^ = {digest=PRIMITIVE_HASH_SEED};
        worker.sink = {result=result, group=group, pairs=work.cell.pairs};
        if work.mode == .Complete
        {
            worker.sink.complete = &work.outputs[group];
        }
        variant: int = group & 7;
        for pair: int = 0; pair < work.cell.pairs; pair += 1
        {
            worker.status = simulation.collision_batcher_add(&worker.batcher, worker.box_index, worker.hull_indices[pair],
                work.poses_a[variant][pair], work.poses_b[variant][pair], MARGIN, i32(group*PRIMITIVE_PAIR_CAPACITY+pair));
            if worker.status != .Ok
            {
                return;
            }
        }
        worker.status = simulation.collision_batcher_flush(&worker.batcher);
        if worker.status != .Ok
        {
            return;
        }
        if work.mode == .Complete
        {
            work.outputs[group].result = result^;
        }
    }
}

primitive_dispatch :: proc(work: ^Primitive_Work, outputs: []Primitive_Group_Output = nil) -> simulation.Physics_Status
{
    work.mode = .Digest;
    work.outputs = outputs;
    if len(outputs) != 0
    {
        if len(outputs) != GROUP_COUNT
        {
            return .Invalid_Argument;
        }
        work.mode = .Complete;
        for &output in outputs
        {
            output = {};
        }
    }
    boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&work.dispatcher);
    if boundary.dispatch(boundary, primitive_collision_worker, len(work.workers), work) != .Ok
    {
        return .Invalid_Description;
    }
    for &worker in work.workers
    {
        if worker.status != .Ok
        {
            return worker.status;
        }
    }
    return .Ok;
}

primitive_pool_observe :: proc(work: ^Primitive_Work) -> Primitive_Pool_Observation
{
    result: Primitive_Pool_Observation;
    for &worker in work.workers
    {
        result.requests += worker.tracker.total_allocation_count;
        result.backing += memory.buffer_pool_total_allocated_byte_count(&worker.pool);
        for &pool in worker.pool.pools
        {
            result.capacity += u64(pool.block_capacity)+u64(pool.slot_capacity)+u64(pool.next_slot);
        }
    }
    return result;
}

primitive_outputs_validate :: proc(work: ^Primitive_Work, outputs: []Primitive_Group_Output) -> simulation.Physics_Status
{
    for output, group in outputs
    {
        if output.published != (1<<u32(work.cell.pairs))-1 || output.result.parents != u64(work.cell.pairs) ||
            (work.cell.state == .Overlap && output.result.contacts == 0) ||
            (work.cell.state == .Separated && output.result.contacts != 0)
        {
            return .Invalid_Description;
        }
        for pair: int = 0; pair < work.cell.pairs; pair += 1
        {
            if output.order[pair] != i32(group*PRIMITIVE_PAIR_CAPACITY+pair)
            {
                return .Invalid_Description;
            }
            manifold: simulation.Convex_Contact_Manifold = output.manifolds[pair];
            values: [6]f32 = {manifold.offset_b.x, manifold.offset_b.y, manifold.offset_b.z, manifold.normal.x, manifold.normal.y, manifold.normal.z};
            for value in values
            {
                if core_math.is_nan(value) || core_math.is_inf(value)
                {
                    return .Invalid_Description;
                }
            }
            for contact, index in manifold.contacts
            {
                if index >= int(manifold.count)
                {
                    if contact != (simulation.Convex_Contact{})
                    {
                        return .Invalid_Description;
                    }
                }
                else
                {
                    data: [4]f32 = {contact.offset.x, contact.offset.y, contact.offset.z, contact.depth};
                    for value in data
                    {
                        if core_math.is_nan(value) || core_math.is_inf(value)
                        {
                            return .Invalid_Description;
                        }
                    }
                }
            }
        }
    }
    return .Ok;
}

primitive_outputs_compare :: proc(expected, actual: []Primitive_Group_Output) -> simulation.Physics_Status
{
    if len(expected) != GROUP_COUNT || len(actual) != GROUP_COUNT
    {
        return .Invalid_Argument;
    }
    for output, group in actual
    {
        baseline: Primitive_Group_Output = expected[group];
        if output.result != baseline.result || output.order != baseline.order || output.published != baseline.published
        {
            return .Invalid_Description;
        }
        for pair: int = 0; pair < PRIMITIVE_PAIR_CAPACITY; pair += 1
        {
            left: [27]u32 = transmute([27]u32)baseline.manifolds[pair];
            right: [27]u32 = transmute([27]u32)output.manifolds[pair];
            if left != right
            {
                return .Invalid_Description;
            }
        }
    }
    return .Ok;
}

primitive_prototype_create :: proc(pool: ^memory.Buffer_Pool, sides: int, hull: ^simulation.Convex_Hull) -> simulation.Physics_Status
{
    points: [256]math.Vector3;
    for index: int = 0; index < sides; index += 1
    {
        angle: f64 = 2*core_math.PI*f64(index)/f64(sides)+0.19;
        points[index] = {f32(core_math.cos(angle)), -1, f32(core_math.sin(angle))};
        points[index+sides] = {points[index].x, 1, points[index].z};
    }
    center: math.Vector3;
    return simulation.convex_hull_create_from_point_cloud(hull, &center, &points[0], sides*2, pool);
}

primitive_measure :: proc(work: ^Primitive_Work, expected: []Primitive_Group_Output, sample: ^Primitive_Sample) -> simulation.Physics_Status
{
    sample.digest = PRIMITIVE_HASH_SEED;
    for pass: int = -WARMUP_PASSES; pass < MEASURED_PASSES; pass += 1
    {
        before: Primitive_Pool_Observation = primitive_pool_observe(work);
        dispatcher_before: u64 = work.dispatcher.general_allocator_call_count;
        start: time.Tick = time.tick_now();
        status: simulation.Physics_Status = primitive_dispatch(work);
        elapsed: f64 = f64(time.tick_diff(start, time.tick_now()))/1e6;
        if status != .Ok
        {
            return status;
        }
        after: Primitive_Pool_Observation = primitive_pool_observe(work);
        dispatcher_after: u64 = work.dispatcher.general_allocator_call_count;
        if before != after || dispatcher_before != dispatcher_after
        {
            return .Capacity_Missing;
        }
        for result, group in work.results
        {
            if result != expected[group].result
            {
                return .Invalid_Description;
            }
        }
        if pass < 0
        {
            continue;
        }
        if elapsed <= 0
        {
            return .Invalid_Description;
        }
        if pass == 0
        {
            sample.before = before;
            sample.dispatcher_before = dispatcher_before;
        }
        sample.after = after;
        sample.dispatcher_after = dispatcher_after;
        sample.elapsed_ms += elapsed;
        for result in work.results
        {
            sample.parents += result.parents;
            sample.contacts += result.contacts;
            sample.digest = (sample.digest ~ result.digest)*0x100000001b3;
        }
    }
    return .Ok;
}

primitive_main :: proc(args: Arguments)
{
    cells: [PRIMITIVE_CELL_COUNT]Primitive_Cell = primitive_cells();
    samples: [PRIMITIVE_CELL_COUNT]Primitive_Sample;
    reference: []Primitive_Group_Output;
    outputs: []Primitive_Group_Output;
    allocation_error: mem.Allocator_Error;
    reference, allocation_error = make([]Primitive_Group_Output, GROUP_COUNT, context.allocator);
    if allocation_error != nil
    {
        panic("reference allocation");
    }
    defer delete(reference, context.allocator);
    outputs, allocation_error = make([]Primitive_Group_Output, GROUP_COUNT, context.allocator);
    if allocation_error != nil
    {
        panic("output allocation");
    }
    defer delete(outputs, context.allocator);
    pool: memory.Buffer_Pool;
    if memory.buffer_pool_initialize_with_allocator(&pool, context.allocator, 65536) != .Ok
    {
        panic("prototype pool");
    }
    defer memory.buffer_pool_dispose(&pool);
    prototypes: [2]simulation.Convex_Hull;
    for sides, index in PRIMITIVE_SIDES
    {
        require(primitive_prototype_create(&pool, sides, &prototypes[index]), "primitive prototype");
    }
    defer
    {
        for &hull in prototypes
        {
            require(simulation.convex_hull_dispose(&hull, &pool), "prototype teardown");
        }
    }
    total_ms: f64;
    work_digest: u64 = PRIMITIVE_HASH_SEED;
    allocation_requests: i64;
    backing_growth: u64;
    for cell, index in cells
    {
        prototype_index: int = 0 if cell.sides == PRIMITIVE_SIDES[0] else 1;
        baseline: Primitive_Work;
        require(primitive_work_create(&baseline, &prototypes[prototype_index], cell, 1), "reference batcher preparation");
        require(primitive_dispatch(&baseline, reference), "reference complete outputs");
        require(primitive_outputs_validate(&baseline, reference), "reference geometry/tail validation");
        primitive_work_dispose(&baseline);
        work: Primitive_Work;
        require(primitive_work_create(&work, &prototypes[prototype_index], cell, args.common.workers), "worker batcher preparation");
        require(primitive_dispatch(&work, outputs), "worker complete outputs");
        require(primitive_outputs_validate(&work, outputs), "worker geometry/tail validation");
        require(primitive_outputs_compare(reference, outputs), "worker complete-field equivalence");
        for output in outputs
        {
            samples[index].validated_parents += output.result.parents;
            samples[index].validated_contacts += output.result.contacts;
        }
        require(primitive_measure(&work, reference, &samples[index]), "fixed add/flush measurement");
        total_ms += samples[index].elapsed_ms;
        work_digest = (work_digest ~ samples[index].digest)*0x100000001b3;
        allocation_requests += samples[index].after.requests-samples[index].before.requests;
        backing_growth += samples[index].after.backing-samples[index].before.backing;
        primitive_work_dispose(&work);
    }
    file: ^os.File;
    state: workload.Extension_CSV_State;
    file, state = workload.extension_csv_open(args.common.output);
    defer workload.extension_csv_close(file);
    if state == .Empty
    {
        if fmt.fprint(file, "worker_count,case_status,metric_status,physics_elapsed_ms,scene,precision,phase,recipe,domain_elapsed_ms,group_count,warmup_passes,measured_passes,measured_groups,validated_groups,measured_production_calls,work_digest,quality_status,allocation_requests,backing_growth_bytes,benchmark_parameters") <= 0
        {
            panic("CSV header");
        }
        for cell in cells
        {
            storage: [96]u8;
            name: string = primitive_metric_name(cell, storage[:]);
            if fmt.fprintf(file, ",%s_ms,%s_parents,%s_contacts,%s_digest,%s_validated_parents,%s_validated_contacts,%s_requests_before,%s_requests_after,%s_backing_before,%s_backing_after,%s_capacity_before,%s_capacity_after,%s_dispatcher_before,%s_dispatcher_after", name, name, name, name, name, name, name, name, name, name, name, name, name, name) <= 0
            {
                panic("CSV header");
            }
        }
        if fmt.fprintln(file) <= 0
        {
            panic("CSV header");
        }
    }
    if fmt.fprintf(file, "%d,ok,ok,%.9f,%s,float32,box_hull,box_hull24,%.9f,%d,%d,%d,%d,%d,%d,%d,pass,%d,%d,scene=%s;precision=float32;phase=box_hull;recipe=box_hull24;groups=64;warmup-passes=4;measured-passes=32;measured-production-calls=2048", args.common.workers, total_ms, args.scene, total_ms, GROUP_COUNT, WARMUP_PASSES, MEASURED_PASSES, GROUP_COUNT*MEASURED_PASSES, GROUP_COUNT, GROUP_COUNT*MEASURED_PASSES, work_digest, allocation_requests, backing_growth, args.scene) <= 0
    {
        panic("CSV row");
    }
    for sample in samples
    {
        if fmt.fprintf(file, ",%.9f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d", sample.elapsed_ms, sample.parents, sample.contacts, sample.digest,
            sample.validated_parents, sample.validated_contacts, sample.before.requests, sample.after.requests, sample.before.backing, sample.after.backing, sample.before.capacity, sample.after.capacity, sample.dispatcher_before, sample.dispatcher_after) <= 0
        {
            panic("CSV row");
        }
    }
    if fmt.fprintln(file) <= 0
    {
        panic("CSV row");
    }
    fmt.printfln("convex_shards status=ok scene=%s cells=%d measured_groups=%d domain_ms=%.6f", args.scene, PRIMITIVE_CELL_COUNT, GROUP_COUNT*MEASURED_PASSES, total_ms);
}
