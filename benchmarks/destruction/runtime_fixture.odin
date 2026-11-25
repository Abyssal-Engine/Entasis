// native cut ownership fixture. geometry jobs use one explicit owner. the CLI
// worker count configures physics only, not a hidden geometry scheduler
package destruction_benchmark

import "core:math"
import "core:mem"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Runtime_Fixture :: struct
{
    source_context, metadata: cooking.Cooking_Context,
    worker: destruction.Fracture_Worker,
    jobs: [3]destruction.Fracture_Job,
    cut: destruction.Runtime_Cut,
    output: destruction.Replacement_Output,
    events: [1]destruction.Replacement_Event,
    fragments: [2]destruction.Published_Fragment,
    pool: physics.Buffer_Pool,
    world: physics.World,
    roots: [MAX_RUNTIME_ROOTS]cooking.Cooked_Hull,
    parents: [MAX_RUNTIME_ROOTS]physics.Body_Handle,
    shapes: [MAX_RUNTIME_ROOTS]physics.Shape_Handle,
    maps: [MAX_RUNTIME_ROOTS*3]destruction.Body_Map,
    entries: [MAX_RUNTIME_ROOTS*3][2]destruction.Component_Body,
    root_count, map_count: int,
    floor_shape: physics.Shape_Handle,
    floor: physics.Static_Handle,
}

// unique, independently cooked prisms with 8/12/16/24 source vertices and
// different dimensions per root. no shared-hull pointer shortcut is available
runtime_fixture_geometry :: proc (f: ^Runtime_Fixture, count: int, allocator: mem.Allocator) -> physics.Status
{
    f.floor = physics.static_handle_invalid();
    f.floor_shape = physics.shape_handle_invalid();
    for index: int = 0; index < MAX_RUNTIME_ROOTS; index += 1
    {
        f.parents[index] = physics.body_handle_invalid();
        f.shapes[index] = physics.shape_handle_invalid();
    }
    status: physics.Status = cooking.cooking_context_init_with_allocator(&f.source_context, allocator, 4096);
    if status != .Ok
    {
        return status;
    }
    sides: [4]int = {4, 6, 8, 12};
    for index: int = 0; index < count; index += 1
    {
        points: [24]physics.Vector3;
        n: int = sides[index%4];
        radius: f64 = 0.72+0.002*f64(index);
        for vertex: int = 0; vertex < n; vertex += 1
        {
            angle: f64 = 2*math.PI*f64(vertex)/f64(n)+0.19;
            x, z: f32 = f32(radius*math.cos(angle)), f32(radius*math.sin(angle));
            points[2*vertex] = {x, -0.7, z};
            points[2*vertex+1] = {x, 0.7, z};
        }
        f.roots[index], status = cooking.cook_hull(&f.source_context, points[:2*n]);
        if status != .Ok
        {
            return status;
        }
        f.root_count += 1;
        if int(f.roots[index].hull.point_count) != 2*n
        {
            return .Invalid_Description;
        }
    }
    return .Ok;
}

runtime_fixture_world :: proc (f: ^Runtime_Fixture, workers: i32, allocator: mem.Allocator) -> physics.Status
{
    status: physics.Status = cooking.cooking_context_init_with_allocator(&f.metadata, allocator, 4096);
    if status != .Ok
    {
        return status;
    }
    status = destruction.fracture_worker_init(&f.worker, allocator, 3, 1<<24, 4096);
    if status != .Ok
    {
        return status;
    }
    status = physics.buffer_pool_init_with_allocator(&f.pool, allocator, 4096, 1);
    if status != .Ok
    {
        return status;
    }
    n: i32 = i32(f.root_count*4);
    pairs: i32 = n*(n+1)/2;
    description: physics.World_Description = physics.world_description_default();
    description.gravity = {0, -9.81, 0};
    description.threading.worker_count = workers;
    description.allocator = allocator;
    // standalone convex pairs, not compound child cross-products. a bounded
    // final population and its transient parent prefix are admitted before run
    description.capacity = {bodies=n+2, statics=1, inactive_body_sets=1,
        shapes_per_type=n+i32(f.root_count)+8, constraints=max(32, n*8),
        initial_constraints_per_type_batch=8, minimum_constraints_per_body=4,
        broad_phase_candidates=pairs, pairs=pairs, collision_child_pairs=64*workers,
        inactive_pairs=pairs, pending_pairs_per_worker=pairs};
    status = physics.world_init_with_pool_and_allocation_scope(&f.world, description, &f.pool, .All_Owned);
    if status != .Ok
    {
        return status;
    }
    f.floor_shape, status = physics.shape_add(&f.world, physics.box(100, 1, 100));
    if status != .Ok
    {
        return status;
    }
    f.floor, status = physics.static_add(&f.world, physics.static_body(f.floor_shape, physics.pose({0, -0.5, 0})));
    if status != .Ok
    {
        return status;
    }
    for index: int = 0; index < f.root_count; index += 1
    {
        f.shapes[index], status = physics.shape_import_convex_hull(&f.world, &f.roots[index].hull);
        if status != .Ok
        {
            return status;
        }
        inertia: physics.Body_Inertia;
        inertia, status = simulation.convex_hull_inertia(&f.roots[index].hull, 4);
        if status != .Ok
        {
            return status;
        }
        angle: f64 = 0.015*f64(index);
        body: physics.Body_State = physics.body_dynamic(f.shapes[index], inertia,
            physics.pose({(f32(index%8)-3.5)*2.1, 7, (f32(index/8)-3.5)*2.1},
                {0, f32(math.sin(angle)), 0, f32(math.cos(angle))}),
            physics.velocity({0.1, 0, 0}, {0.02, 0.03, -0.015}), physics.body_activity(-1, 255));
        f.parents[index], status = physics.body_add(&f.world, body);
        if status != .Ok
        {
            return status;
        }
    }
    f.output = {events=f.events[:], fragments=f.fragments[:]};
    return .Ok;
}

// every still-live owner is represented even on partial setup/preparation.
// the benchmark reports cleanup failure rather than masking it as successful
runtime_fixture_destroy :: proc (f: ^Runtime_Fixture) -> physics.Status
{
    if f.cut.state == .Active
    {
        if destruction.runtime_cut_destroy(&f.world, &f.cut) != .Ok
        {
            return .Shape_In_Use;
        }
    }
    else if f.cut.state != .Empty
    {
        if destruction.runtime_cut_discard(&f.world, &f.cut) != .Ok
        {
            return .Shape_In_Use;
        }
    }
    if f.output.event_count > 0 && destruction.replacement_output_release(&f.world, &f.output) != .Ok
    {
        return .Shape_In_Use;
    }
    for index: int = 0; index < f.map_count; index += 1
    {
        for side: int = 0; side < 2; side += 1
        {
            entry: destruction.Component_Body = f.maps[index].entries[side];
            if entry.body != physics.body_handle_invalid() && physics.body_awaken(&f.world, entry.body) != .Ok
            {
                return .Invalid_Argument;
            }
            if destruction.body_map_remove(&f.world, &f.maps[index], destruction.Component_ID(side)) != .Ok
            {
                return .Shape_In_Use;
            }
        }
    }
    for index: int = 0; index < f.root_count; index += 1
    {
        if f.parents[index] != physics.body_handle_invalid()
        {
            if physics.body_remove(&f.world, f.parents[index]) != .Ok
            {
                return .Invalid_Argument;
            }
            f.parents[index] = physics.body_handle_invalid();
        }
        if f.shapes[index] != physics.shape_handle_invalid()
        {
            if physics.shape_remove(&f.world, f.shapes[index]) != .Ok
            {
                return .Shape_In_Use;
            }
            f.shapes[index] = physics.shape_handle_invalid();
        }
    }
    if f.floor != physics.static_handle_invalid()
    {
        if physics.static_remove(&f.world, f.floor) != .Ok
        {
            return .Invalid_Argument;
        }
        f.floor = physics.static_handle_invalid();
    }
    if f.floor_shape != physics.shape_handle_invalid()
    {
        if physics.shape_remove(&f.world, f.floor_shape) != .Ok
        {
            return .Shape_In_Use;
        }
        f.floor_shape = physics.shape_handle_invalid();
    }
    if f.world != nil && physics.world_destroy(&f.world) != .Ok
    {
        return .Shape_In_Use;
    }
    if f.pool.state == .Ready && physics.buffer_pool_destroy(&f.pool) != .Ok
    {
        return .Shape_In_Use;
    }
    for &job in f.jobs
    {
        if destruction.fracture_job_release(&job) != .Ok
        {
            return .Shape_In_Use;
        }
    }
    if f.worker.ctx.state == .Ready && destruction.fracture_worker_destroy(&f.worker) != .Ok
    {
        return .Shape_In_Use;
    }
    if f.metadata.state == .Ready && cooking.cooking_context_destroy(&f.metadata) != .Ok
    {
        return .Shape_In_Use;
    }
    for index: int = 0; index < f.root_count; index += 1
    {
        if f.roots[index].state == .Ready && cooking.cooked_hull_destroy(&f.roots[index]) != .Ok
        {
            return .Shape_In_Use;
        }
    }
    if f.source_context.state == .Ready && cooking.cooking_context_destroy(&f.source_context) != .Ok
    {
        return .Shape_In_Use;
    }
    f.map_count = 0;
    f.root_count = 0;
    return .Ok;
}
