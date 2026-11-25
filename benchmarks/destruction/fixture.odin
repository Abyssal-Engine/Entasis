// authored performance fixtures, using the shipped loaded-asset lifecycle
package destruction_benchmark

import "core:mem"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import app "entasis_examples:api/destruction_prefractured"

Scene :: enum u8
{
    Undamaged16,
    Undamaged64,
    Single64,
    Burst64,
    Fixed64,
    Deferred64,
    Runtime64,
    Runtime256,
    Compound_Unused,
    Compound_Idle,
    Burst256,
    Mixed64,
    Independent64,
    Geometry_Fixed,
    Job_Cook_Fixed,
    Prepare_Fixed,
    Packing_Geometry_Fixed,
    Packing_Job_Cook_Fixed,
    Inertia_Job_Cook_Fixed,
    Inertia_Prepare_Fixed,
    Batch_Fixed,
    Lifecycle_Fixed,
}
SCENE_NAMES :: [Scene]string{.Undamaged16="undamaged16", .Undamaged64="undamaged64", .Single64="single64", .Burst64="burst64", .Fixed64="fixed64", .Deferred64="deferred64", .Runtime64="runtime64", .Runtime256="runtime256",
    .Compound_Unused="compound_unused", .Compound_Idle="compound_idle",
    .Burst256="burst256", .Mixed64="mixed64", .Independent64="independent64", .Geometry_Fixed="geometry_fixed", .Job_Cook_Fixed="job_cook_fixed", .Prepare_Fixed="prepare_fixed",
    .Packing_Geometry_Fixed="packing_geometry_fixed", .Packing_Job_Cook_Fixed="packing_job_cook_fixed",
    .Inertia_Job_Cook_Fixed="inertia_job_cook_fixed", .Inertia_Prepare_Fixed="inertia_prepare_fixed", .Batch_Fixed="batch_fixed", .Lifecycle_Fixed="lifecycle_fixed"};
REPRESENTATIVE_SCENES :: [5]Scene{.Compound_Unused, .Compound_Idle, .Burst256, .Mixed64, .Independent64};
AUTHORED_SCENES :: [6]Scene{.Undamaged16, .Undamaged64, .Single64, .Burst64, .Fixed64, .Deferred64};
MAX_RUNTIME_ROOTS :: 64;
MAX_FRAMES :: 1024;
PRE_STEPS :: 32;
DEFER_STEPS :: 4;

// producer outside physics timing: one exact cube registration shared by a
// snake-ordered grid of unit-mass chunks. consecutive bonds join neighbors
fixture_encode :: proc (scene: Scene, allocator: mem.Allocator) -> ([]byte, physics.Status)
{
    count: int = 16 if scene == .Undamaged16 else 64;
    ctx: cooking.Cooking_Context;
    status: physics.Status = cooking.cooking_context_init_with_allocator(&ctx, allocator, 4096);
    if status != .Ok
    {
        return nil, status;
    }
    defer cooking.cooking_context_destroy(&ctx);
    points: [8]physics.Vector3;
    for index: int = 0; index < 8; index += 1
    {
        points[index] = {f32(index & 1)-0.5, f32((index>>1)&1)-0.5, f32((index>>2)&1)-0.5};
    }
    hull: cooking.Cooked_Hull;
    hull, status = cooking.cook_hull(&ctx, points[:]);
    if status != .Ok
    {
        return nil, status;
    }
    defer cooking.cooked_hull_destroy(&hull);
    chunks: [64]destruction.Chunk;
    bonds: [63]destruction.Bond;
    for index: int = 0; index < count; index += 1
    {
        row: int = index/8;
        column: int = index%8;
        if row&1 != 0
        {
            column = 7-column;
        }
        chunks[index] = {local_pose=physics.pose({(f32(column)-3.5)*1.05, f32(row)*1.05, 0}),
            mass=1, material=physics.material_default(), parent=destruction.CHUNK_ID_NONE, support=.Support};
        if scene == .Fixed64 && row == 0
        {
            chunks[index].anchor = .World;
        }
        if index > 0
        {
            a: physics.Vector3 = chunks[index-1].local_pose.position;
            z: physics.Vector3 = chunks[index].local_pose.position;
            bonds[index-1] = {a=destruction.Chunk_ID(index-1), b=destruction.Chunk_ID(index),
                centroid={(a.x+z.x)*0.5, (a.y+z.y)*0.5, 0},
                normal={(z.x-a.x)/1.05, (z.y-a.y)/1.05, 0}, area=1, strength=1};
        }
    }
    slots: [1]^cooking.Cooked_Hull = {&hull};
    asset: destruction.Asset;
    asset_status: destruction.Asset_Status;
    asset, asset_status = destruction.asset_create(&ctx, {chunks=chunks[:count], bonds=bonds[:count-1], shape_slots=slots[:]});
    if asset_status != .Ok
    {
        return nil, .Invalid_Description;
    }
    defer destruction.asset_destroy(&asset);
    byte_count: int;
    byte_count, status = destruction.asset_bundle_encoded_size(&asset, nil, 1<<20);
    if status != .Ok
    {
        return nil, status;
    }
    data: []byte;
    allocation_error: mem.Allocator_Error;
    data, allocation_error = make([]byte, byte_count, allocator);
    if allocation_error != .None
    {
        return nil, .Capacity_Missing;
    }
    written: int;
    written, status = destruction.asset_bundle_encode(&asset, nil, 1<<20, data);
    if status != .Ok || written != byte_count
    {
        delete(data, allocator);
        return nil, .Invalid_Description;
    }
    return data, .Ok;
}

fixture_expected_bodies :: proc "contextless" (scene: Scene) -> int
{
    #partial switch scene
    {
        case .Undamaged16, .Undamaged64:
                    return 1;
        case .Single64:
                    return 2;
        case .Fixed64:
                    return 57;
        case .Runtime256, .Burst256:
                    return 256;
        case .Compound_Unused, .Compound_Idle:
                    return 16;
        case .Burst64, .Deferred64, .Runtime64, .Mixed64, .Independent64:
                    return 64;
    }
    unreachable();
}

// independent readback oracle: body population, material mass, finite state and
// anchored locations. not a second production connectivity implementation
fixture_validate :: proc (c: ^app.Loaded_Case, scene: Scene) -> physics.Status
{
    stats: physics.World_Stats;
    status: physics.Status;
    stats, status = physics.world_stats(&c.world);
    if status != .Ok || stats.active_bodies+stats.sleeping_bodies != fixture_expected_bodies(scene)
    {
        return .Invalid_Description;
    }
    mass: f64;
    for entry, component in c.mapping.entries
    {
        if entry.body == physics.body_handle_invalid()
        {
            continue;
        }
        state: physics.Body_State;
        state, status = physics.body_get(&c.world, entry.body);
        if status != .Ok
        {
            return status;
        }
        values: [13]f32 = {state.pose.position.x, state.pose.position.y, state.pose.position.z,
            state.pose.orientation.x, state.pose.orientation.y, state.pose.orientation.z, state.pose.orientation.w,
            state.velocity.linear.x, state.velocity.linear.y, state.velocity.linear.z,
            state.velocity.angular.x, state.velocity.angular.y, state.velocity.angular.z};
        for value in values
        {
            if transmute(u32)value&0x7f80_0000 == 0x7f80_0000
            {
                return .Invalid_Description;
            }
        }
        range: destruction.Component_Range = c.instances[0].components[component];
        component_mass: f64;
        for member in c.instances[0].component_members[int(range.start):int(range.start+range.count)]
        {
            component_mass += f64(c.bundle.asset.chunks[int(member)].mass);
        }
        mass += component_mass;
        if state.local_inertia.inverse_mass > 0
        {
            if abs(1/f64(state.local_inertia.inverse_mass)-component_mass) > 1e-4*component_mass
            {
                return .Invalid_Description;
            }
        }
        else if scene != .Fixed64 || component != 0 || abs(state.pose.position.y-5) > 1e-5
        {
            return .Invalid_Description;
        }
        if state.pose.position.y < -0.25 || abs(state.pose.position.x) > 45 || abs(state.pose.position.z) > 45
        {
            return .Invalid_Description;
        }
    }
    if mass != f64(len(c.bundle.asset.chunks))
    {
        return .Invalid_Description;
    }
    return .Ok;
}
