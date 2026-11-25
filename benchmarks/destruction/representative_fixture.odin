// exact-sized cold backing stays stable until cleanup.
// all measured mutations use the shipped native destruction and physics owners
package destruction_benchmark

import math "entasis:math"

import core_math "core:math"
import "core:mem"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Representative_Module :: enum u8
{
    Unused,
    Prepared,
}
Representative_Geometry :: enum u8
{
    Cube,
    Mixed_Thin,
}
Representative_Event :: enum u8
{
    None,
    Burst,
}
Representative_Spec :: struct
{
    assets, chunks, group_size: int,
    module: Representative_Module,
    geometry: Representative_Geometry,
    event: Representative_Event,
}
Representative_Asset :: struct
{
    ctx: cooking.Cooking_Context,
    hulls: []cooking.Cooked_Hull,
    slots: []^cooking.Cooked_Hull,
    chunks: []destruction.Chunk,
    bonds: []destruction.Bond,
    asset: destruction.Asset,
    instances: [1]destruction.Instance,
    id: destruction.Instance_ID,
    mass: destruction.Split_Mass_Data,
    mass_children: []physics.Compound_Mass_Child,
    cache: destruction.Shape_Cache,
    hull_handles: []physics.Shape_Handle,
    source_shapes: []physics.Shape_Handle,
    parents: []physics.Body_Handle,
    mapping: destruction.Body_Map,
    entries: []destruction.Component_Body,
}
Representative_Fixture :: struct
{
    allocator: mem.Allocator,
    spec: Representative_Spec,
    assets: []Representative_Asset,
    pool: physics.Buffer_Pool,
    world: physics.World,
    floor: physics.Static_Handle,
    floor_shape: physics.Shape_Handle,
    children: []physics.Compound_Child,
    stage: destruction.Shape_Stage,
    transaction: destruction.Replacement_Transaction,
    output: destruction.Replacement_Output,
    graph: destruction.Connectivity_Workspace,
    graph_backing, plan_backing: []u64,
    plan: destruction.Split_Plan_Workspace,
    commands: []destruction.Damage_Command,
}

representative_spec :: proc "contextless" (scene: Scene) -> Representative_Spec
{
    #partial switch scene
    {
        case .Compound_Unused:
            return {assets=4, chunks=64, group_size=16, module=.Unused};
        case .Compound_Idle:
            return {assets=4, chunks=64, group_size=16, module=.Prepared};
        case .Burst256:
            return {assets=1, chunks=256, group_size=256, module=.Prepared, event=.Burst};
        case .Mixed64:
            return {assets=1, chunks=64, group_size=64, module=.Prepared, geometry=.Mixed_Thin, event=.Burst};
        case .Independent64:
            return {assets=4, chunks=16, group_size=16, module=.Prepared, geometry=.Mixed_Thin, event=.Burst};
    }
    unreachable();
}

// both dormant-module lanes use the same cooked geometry, compound construction,
// mass arithmetic, body order and capacity hints. only metadata preparation differs
representative_position :: proc "contextless" (spec: Representative_Spec, asset, chunk: int) -> physics.Vector3
{
    if spec.event == .None
    {
        group: int = asset*4+chunk/16;
        local: int = chunk%16;
        return {(f32(group%4)-1.5)*4.5+(f32(local%4)-1.5)*1.05,
            6+f32(group/8)*3+f32(local/4%2)*1.05,
            (f32(group/4%2)-0.5)*2.5+(f32(local/8)-0.5)*1.05};
    }
    if spec.geometry == .Cube
    {
        return {(f32(chunk%8)-3.5)*1.05, 6+f32(chunk/8%4)*1.05, (f32(chunk/32)-3.5)*1.05};
    }
    index: int = asset*spec.chunks+chunk;
    return {(f32(index%4)-1.5)*4.2, 6+f32(index/16)*1.7, (f32(index/4%4)-1.5)*2.0};
}

representative_geometry :: proc (f: ^Representative_Fixture, sample: ^Sample) -> physics.Status
{
    error: mem.Allocator_Error;
    f.assets, error = make([]Representative_Asset, f.spec.assets, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    sample.min_vertices = max(int);
    for &a, asset_index in f.assets
    {
        status: physics.Status = cooking.cooking_context_init_with_allocator(&a.ctx, f.allocator, 4096);
        if status != .Ok
        {
            return status;
        }
        count: int = f.spec.chunks if f.spec.geometry == .Mixed_Thin else 1;
        a.hulls, error = make([]cooking.Cooked_Hull, count, f.allocator);
        if error != .None
        {
            return .Capacity_Missing;
        }
        a.slots, error = make([]^cooking.Cooked_Hull, count, f.allocator);
        if error != .None
        {
            return .Capacity_Missing;
        }
        a.chunks, error = make([]destruction.Chunk, f.spec.chunks, f.allocator);
        if error != .None
        {
            return .Capacity_Missing;
        }
        a.mass_children, error = make([]physics.Compound_Mass_Child, f.spec.chunks, f.allocator);
        if error != .None
        {
            return .Capacity_Missing;
        }
        for &hull, index in a.hulls
        {
            points: [64]physics.Vector3;
            point_count: int = 8;
            expected_volume: f64 = 1;
            if f.spec.geometry == .Cube
            {
                for vertex: int = 0; vertex < 8; vertex += 1
                {
                    points[vertex] = {f32(vertex&1)-0.5, f32((vertex>>1)&1)-0.5, f32((vertex>>2)&1)-0.5};
                }
            }
            else
            {
                sides: [8]int = {4, 6, 8, 12, 16, 24, 32, 4};
                n: int = sides[index%8];
                point_count = 2*n;
                rx: f64 = 0.55+0.003*f64(asset_index*f.spec.chunks+index);
                rz: f64 = rx*0.8;
                half_y: f64 = 0.45;
                if index%8 == 7
                {
                    rx = 1.8+0.001*f64(index);
                    rz = 0.06;
                    half_y = 0.06;
                    sample.thin_hulls += 1;
                }
                for vertex: int = 0; vertex < n; vertex += 1
                {
                    angle: f64 = 2*core_math.PI*f64(vertex)/f64(n)+0.19;
                    x, z: f32 = f32(rx*core_math.cos(angle)), f32(rz*core_math.sin(angle));
                    points[2*vertex] = {x, -f32(half_y), z};
                    points[2*vertex+1] = {x, f32(half_y), z};
                }
                expected_volume = f64(n)*rx*rz*core_math.sin(2*core_math.PI/f64(n))*half_y;
            }
            hull, status = cooking.cook_hull(&a.ctx, points[:point_count]);
            if status != .Ok
            {
                return status;
            }
            // the volume oracle integrates exported faces, not the cooker result
            if int(hull.hull.point_count) != point_count ||
                abs(representative_volume(&hull.hull)-expected_volume) > 2e-5*expected_volume
            {
                return .Invalid_Description;
            }
            a.slots[index] = &hull;
            sample.source_hulls += 1;
            sample.min_vertices = min(sample.min_vertices, point_count);
            sample.max_vertices = max(sample.max_vertices, point_count);
        }
        for &chunk, index in a.chunks
        {
            slot: int = index if f.spec.geometry == .Mixed_Thin else 0;
            chunk = {local_pose=physics.pose(representative_position(f.spec, asset_index, index)), mass=1,
                material=physics.material_default(), shape_slot=i32(slot), parent=destruction.CHUNK_ID_NONE, support=.Support};
            inertia: physics.Body_Inertia;
            inertia, status = simulation.convex_hull_inertia(&a.hulls[slot].hull, 1);
            if status != .Ok
            {
                return status;
            }
            a.mass_children[index] = {local_position=chunk.local_pose.position, mass=1,
                inertia_tensor=math.symmetric3x3_invert(inertia.inverse_inertia_tensor)};
        }
    }
    return .Ok;
}

representative_metadata :: proc (f: ^Representative_Fixture, a: ^Representative_Asset) -> physics.Status
{
    error: mem.Allocator_Error;
    groups: int = f.spec.chunks/f.spec.group_size;
    a.bonds, error = make([]destruction.Bond, f.spec.chunks-groups, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    bond: int;
    for chunk, index in a.chunks
    {
        if index%f.spec.group_size == 0
        {
            continue;
        }
        previous: physics.Vector3 = a.chunks[index-1].local_pose.position;
        current: physics.Vector3 = chunk.local_pose.position;
        a.bonds[bond] = {a=destruction.Chunk_ID(index-1), b=destruction.Chunk_ID(index),
            centroid={(previous.x+current.x)*0.5, (previous.y+current.y)*0.5, (previous.z+current.z)*0.5},
            normal={current.x-previous.x, current.y-previous.y, current.z-previous.z}, area=1, strength=1};
        bond += 1;
    }
    asset_status: destruction.Asset_Status;
    a.asset, asset_status = destruction.asset_create(&a.ctx, {chunks=a.chunks, bonds=a.bonds, shape_slots=a.slots});
    if asset_status != .Ok
    {
        return .Invalid_Description;
    }
    instance_status: destruction.Instance_Status;
    a.id, instance_status = destruction.instance_reserve(a.instances[:], 0, &a.ctx, &a.asset);
    if instance_status != .Ok || int(a.instances[0].component_count) != groups
    {
        return .Invalid_Description;
    }
    // prepared tensors are the same immutable column used for native construction.
    // chunk axes are identity and all chunk masses are one in these fixtures
    split_status: destruction.Split_Status;
    a.mass, split_status = destruction.split_mass_prepare(&a.asset, a.mass_children);
    if split_status != .Ok
    {
        return .Invalid_Description;
    }
    a.entries, error = make([]destruction.Component_Body, f.spec.chunks, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    commit_status: destruction.Commit_Status;
    a.mapping, commit_status = destruction.body_map_bind(&f.world, a.instances[:], a.id, a.entries);
    if commit_status != .Ok
    {
        return .Invalid_Description;
    }
    stage_status: destruction.Staging_Status;
    a.cache, stage_status = destruction.shape_cache_bind(&f.world, &a.asset, a.hull_handles);
    if stage_status != .Ok
    {
        return .Invalid_Description;
    }
    return .Ok;
}

representative_world :: proc (f: ^Representative_Fixture, workers: int, sample: ^Sample) -> physics.Status
{
    n: i32 = i32(f.spec.assets*f.spec.chunks);
    pairs: i32 = n*(n+1)/2;
    status: physics.Status = physics.buffer_pool_init_with_allocator(&f.pool, f.allocator, 4096, 1);
    if status != .Ok
    {
        return status;
    }
    description: physics.World_Description = physics.world_description_default();
    description.gravity = {0, -10, 0};
    description.threading.worker_count = i32(workers);
    description.allocator = f.allocator;
    description.capacity = {bodies=2*n+1, statics=1, inactive_body_sets=1, shapes_per_type=n+32,
        constraints=max(32, n*8), initial_constraints_per_type_batch=8, minimum_constraints_per_body=4,
        broad_phase_candidates=pairs, pairs=pairs, collision_child_pairs=pairs*i32(workers),
        inactive_pairs=pairs, pending_pairs_per_worker=pairs};
    sample.reserved_child_pairs = int(description.capacity.collision_child_pairs);
    status = physics.world_init_with_pool_and_allocation_scope(&f.world, description, &f.pool, .All_Owned);
    if status != .Ok
    {
        return status;
    }
    error: mem.Allocator_Error;
    f.children, error = make([]physics.Compound_Child, f.spec.chunks, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    for &a in f.assets
    {
        groups: int = f.spec.chunks/f.spec.group_size;
        a.hull_handles, error = make([]physics.Shape_Handle, len(a.hulls), f.allocator);
        if error != .None
        {
            return .Capacity_Missing;
        }
        a.source_shapes, error = make([]physics.Shape_Handle, groups, f.allocator);
        if error != .None
        {
            return .Capacity_Missing;
        }
        a.parents, error = make([]physics.Body_Handle, groups, f.allocator);
        if error != .None
        {
            return .Capacity_Missing;
        }
        for &parent in a.parents
        {
            parent = physics.body_handle_invalid();
        }
        if f.spec.module == .Prepared
        {
            status = representative_metadata(f, &a);
            if status != .Ok
            {
                return status;
            }
            sample.asset_count += 1;
        }
        for &handle, index in a.hull_handles
        {
            handle, status = physics.shape_import_convex_hull(&f.world, &a.hulls[index].hull);
            if status != .Ok
            {
                return status;
            }
        }
        for group: int = 0; group < groups; group += 1
        {
            start: int = group*f.spec.group_size;
            end: int = start+f.spec.group_size;
            properties: physics.Compound_Mass_Properties;
            properties, status = physics.compound_mass_properties_precomputed(a.mass_children[start:end]);
            if status != .Ok
            {
                return status;
            }
            for chunk, index in a.chunks[start:end]
            {
                f.children[index] = physics.compound_child(a.hull_handles[int(chunk.shape_slot)],
                    physics.pose({chunk.local_pose.position.x-properties.center.x,
                        chunk.local_pose.position.y-properties.center.y, chunk.local_pose.position.z-properties.center.z}));
            }
            a.source_shapes[group], status = physics.shape_import_compound(&f.world, f.children[:f.spec.group_size]);
            if status != .Ok
            {
                return status;
            }
            body: physics.Body_State = physics.body_dynamic(a.source_shapes[group], properties.inertia,
                physics.pose(properties.center), physics.velocity({0.1, 0, 0}, {0.01, 0.02, -0.01}), physics.body_activity(-1, 255));
            a.parents[group], status = physics.body_add(&f.world, body);
            if status != .Ok
            {
                return status;
            }
            if f.spec.module == .Prepared
            {
                if destruction.body_map_attach(&f.world, &a.mapping, a.instances[:], destruction.Component_ID(group), a.parents[group]) != .Ok
                {
                    return .Invalid_Description;
                }
                // the map now owns removal of this body. the original shape stays here
                a.parents[group] = physics.body_handle_invalid();
            }
            sample.initial_bodies += 1;
        }
    }
    f.floor_shape, status = physics.shape_add(&f.world, physics.box(100, 1, 100));
    if status != .Ok
    {
        return status;
    }
    f.floor, status = physics.static_add(&f.world, physics.static_body(f.floor_shape, physics.pose({0, -0.5, 0})));
    return status;
}

// one serial transaction workspace is reused across independently owned assets.
// its actual graph, stage, rollback and output capacities are admitted before timing
representative_workspace :: proc (f: ^Representative_Fixture, sample: ^Sample) -> physics.Status
{
    n: int = f.spec.chunks;
    error: mem.Allocator_Error;
    graph_layout: destruction.Connectivity_Layout;
    graph_status: destruction.Connectivity_Status;
    graph_layout, graph_status = destruction.connectivity_storage_layout(n, n, n);
    if graph_status != .Ok
    {
        return .Capacity_Missing;
    }
    f.graph_backing, error = make([]u64, graph_layout.word_count, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    f.graph, graph_status = destruction.connectivity_workspace_bind(f.graph_backing, n, n, n);
    if graph_status != .Ok
    {
        return .Invalid_Description;
    }
    plan_layout: destruction.Split_Plan_Layout;
    split_status: destruction.Split_Status;
    plan_layout, split_status = destruction.split_plan_storage_layout(n, n);
    if split_status != .Ok
    {
        return .Capacity_Missing;
    }
    f.plan_backing, error = make([]u64, plan_layout.word_count, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    f.plan, split_status = destruction.split_plan_workspace_bind(f.plan_backing, n, n);
    if split_status != .Ok
    {
        return .Invalid_Description;
    }
    f.commands, error = make([]destruction.Damage_Command, n, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    f.stage.bodies, error = make([]physics.Body_State, n, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    f.stage.shapes, error = make([]physics.Shape_Handle, n, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    f.stage.new_slots, error = make([]i32, n, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    f.stage.children = f.children;
    f.transaction.handles, error = make([]physics.Body_Handle, n, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    f.output.events, error = make([]destruction.Replacement_Event, 1, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    f.output.fragments, error = make([]destruction.Published_Fragment, n, f.allocator);
    if error != .None
    {
        return .Capacity_Missing;
    }
    sample.transaction_capacity = n;
    return .Ok;
}

representative_destroy :: proc (f: ^Representative_Fixture) -> physics.Status
{
    if f.transaction.state != .Empty && destruction.replacement_cleanup(&f.world, &f.transaction) != .Ok
    {
        return .Shape_In_Use;
    }
    if f.stage.state != .Empty && destruction.shape_stage_discard(&f.world, &f.stage) != .Ok
    {
        return .Shape_In_Use;
    }
    for &a in f.assets
    {
        if a.mapping.state == .Ready
        {
            for entry, index in a.mapping.entries
            {
                if entry.body != physics.body_handle_invalid() && physics.body_awaken(&f.world, entry.body) != .Ok
                {
                    return .Invalid_Argument;
                }
                if destruction.body_map_remove(&f.world, &a.mapping, destruction.Component_ID(index)) != .Ok
                {
                    return .Shape_In_Use;
                }
            }
        }
        for &parent in a.parents
        {
            if parent != physics.body_handle_invalid()
            {
                if physics.body_remove(&f.world, parent) != .Ok
                {
                    return .Shape_In_Use;
                }
                parent = physics.body_handle_invalid();
            }
        }
    }
    if f.output.event_count > 0 && destruction.replacement_output_release(&f.world, &f.output) != .Ok
    {
        return .Shape_In_Use;
    }
    for &a in f.assets
    {
        for &shape in a.source_shapes
        {
            if shape != physics.shape_handle_invalid()
            {
                if physics.shape_remove(&f.world, shape) != .Ok
                {
                    return .Shape_In_Use;
                }
                shape = physics.shape_handle_invalid();
            }
        }
        if a.cache.state == .Ready
        {
            if destruction.shape_cache_destroy(&f.world, &a.cache) != .Ok
            {
                return .Shape_In_Use;
            }
        }
        else
        {
            for &shape in a.hull_handles
            {
                if shape != physics.shape_handle_invalid()
                {
                    if physics.shape_remove(&f.world, shape) != .Ok
                    {
                        return .Shape_In_Use;
                    }
                    shape = physics.shape_handle_invalid();
                }
            }
        }
    }
    if f.floor != physics.static_handle_invalid()
    {
        if physics.static_remove(&f.world, f.floor) != .Ok
        {
            return .Shape_In_Use;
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
    for &a in f.assets
    {
        if a.instances[0].state == .Live && destruction.instance_release(a.instances[:], a.id) != .Ok
        {
            return .Shape_In_Use;
        }
        if a.asset.state == .Ready && destruction.asset_destroy(&a.asset) != .Ok
        {
            return .Shape_In_Use;
        }
        for &hull in a.hulls
        {
            if hull.state == .Ready && cooking.cooked_hull_destroy(&hull) != .Ok
            {
                return .Shape_In_Use;
            }
        }
        if a.ctx.state == .Ready && cooking.cooking_context_destroy(&a.ctx) != .Ok
        {
            return .Shape_In_Use;
        }
        delete(a.hulls, f.allocator);
        delete(a.slots, f.allocator);
        delete(a.chunks, f.allocator);
        delete(a.bonds, f.allocator);
        delete(a.mass_children, f.allocator);
        delete(a.hull_handles, f.allocator);
        delete(a.source_shapes, f.allocator);
        delete(a.parents, f.allocator);
        delete(a.entries, f.allocator);
    }
    delete(f.assets, f.allocator);
    delete(f.children, f.allocator);
    delete(f.graph_backing, f.allocator);
    delete(f.plan_backing, f.allocator);
    delete(f.commands, f.allocator);
    delete(f.stage.bodies, f.allocator);
    delete(f.stage.shapes, f.allocator);
    delete(f.stage.new_slots, f.allocator);
    delete(f.transaction.handles, f.allocator);
    delete(f.output.events, f.allocator);
    delete(f.output.fragments, f.allocator);
    f^ = {floor=physics.static_handle_invalid()};
    return .Ok;
}
