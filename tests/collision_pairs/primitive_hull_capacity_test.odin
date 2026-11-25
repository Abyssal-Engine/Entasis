package collision_pairs_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:testing"
import simulation "entasis:internal/simulation"

primitive_capacity_prism :: proc(pool: ^memory.Buffer_Pool, sides: int) -> (simulation.Convex_Hull, simulation.Physics_Status)
{
    points: []math.Vector3 = make([]math.Vector3, sides * 2);
    starts: []i32 = make([]i32, sides + 2);
    indices: []i32 = make([]i32, sides * 6);
    defer delete(points);
    defer delete(starts);
    defer delete(indices);
    for index: int = 0; index < sides; index += 1
    {
        angle: f64 = 2 * core_math.PI * f64(index) / f64(sides) + 0.19;
        points[index] = {f32(core_math.cos(angle)), -1, f32(core_math.sin(angle))};
        points[index+sides] = {points[index].x, 1, points[index].z};
        indices[index] = i32(index);
        indices[sides+index] = i32(2*sides-1-index);
        starts[index+2] = i32(2*sides+4*index);
        next: int = (index+1)%sides;
        indices[2*sides+4*index] = i32(index);
        indices[2*sides+4*index+1] = i32(index+sides);
        indices[2*sides+4*index+2] = i32(next+sides);
        indices[2*sides+4*index+3] = i32(next);
    }
    starts[0], starts[1] = 0, i32(sides);
    hull: simulation.Convex_Hull;
    status: simulation.Physics_Status = simulation.convex_hull_create(&hull, &points[0], len(points), &starts[0], len(starts), &indices[0], len(indices), pool);
    return hull, status;
}

@(test)
primitive_hull_manifold_capacity_preserves_admitted_prefix :: proc(t: ^testing.T)
{
    pool: memory.Buffer_Pool;
    testing.expect_value(t, memory.buffer_pool_initialize(&pool, 65536), memory.Memory_Status.Ok);
    defer memory.buffer_pool_dispose(&pool);
    sizes: [9]int = {4, 7, 64, 511, 1022, 1023, 1024, 2048, 2049};
    identity: math.Matrix3x3 = math.matrix3x3_from_quaternion({0, 0, 0, 1});
    pose_a: simulation.Rigid_Pose = {position={0, 1.5, 0}, orientation={0, 0, 0, 1}};
    pose_b: simulation.Rigid_Pose = simulation.rigid_pose_identity();
    for sides in sizes
    {
        hull: simulation.Convex_Hull;
        create_status: simulation.Physics_Status;
        hull, create_status = primitive_capacity_prism(&pool, sides);
        testing.expect_value(t, create_status, simulation.Physics_Status.Ok);
        for size: int = 0; size < 2; size += 1
        {
            radius: f32 = 0.2 + 2 * f32(size);
            box: simulation.Box = {radius, 0.6, radius};
            actual_box: simulation.Convex_Contact_Manifold;
            actual_box_status: simulation.Physics_Status;
            actual_box, actual_box_status = simulation.collision_box_hull_build_manifold(box, &hull, pose_a, pose_b, pose_a.position, {0, 1, 0}, {0, 1, 0}, identity, identity, 1, -0.1);

            if sides <= 2048
            {
                testing.expect_value(t, actual_box_status, simulation.Physics_Status.Ok);
                testing.expect(t, actual_box.count > 0 && actual_box.count <= simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT);
                testing.expect_value(t, actual_box.normal, math.Vector3{0, 1, 0});
                for contact_index: int = 0; contact_index < int(actual_box.count); contact_index += 1
                {
                    contact: simulation.Convex_Contact = actual_box.contacts[contact_index];
                    testing.expect(t, abs(contact.offset.x) <= radius + 1e-5 && abs(contact.offset.z) <= radius + 1e-5);
                    testing.expect(t, abs(contact.depth - 0.1) <= 1e-5);
                }
            }
            else
            {
                testing.expect_value(t, actual_box_status, simulation.Physics_Status.Capacity_Missing);
                testing.expect_value(t, actual_box, simulation.Convex_Contact_Manifold{});
            }
            cylinder: simulation.Cylinder = {radius=radius, half_length=0.6};
            actual_cylinder: simulation.Convex_Contact_Manifold;
            actual_cylinder_status: simulation.Physics_Status;
            actual_cylinder, actual_cylinder_status = simulation.collision_cylinder_hull_build_manifold(cylinder, &hull, pose_a, pose_b, 0.1, {0, 1, 0}, {0, 1, 0}, 1, -0.1);

            if sides <= 1024
            {
                testing.expect_value(t, actual_cylinder_status, simulation.Physics_Status.Ok);
                testing.expect(t, actual_cylinder.count > 0 && actual_cylinder.count <= simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT);
                testing.expect_value(t, actual_cylinder.normal, math.Vector3{0, 1, 0});
                for contact_index: int = 0; contact_index < int(actual_cylinder.count); contact_index += 1
                {
                    contact: simulation.Convex_Contact = actual_cylinder.contacts[contact_index];
                    testing.expect(t, abs(contact.offset.x) <= radius + 1e-5 && abs(contact.offset.z) <= radius + 1e-5);
                    testing.expect(t, abs(contact.depth - 0.1) <= 1e-5);
                }
            }
            else
            {
                testing.expect_value(t, actual_cylinder_status, simulation.Physics_Status.Capacity_Missing);
                testing.expect_value(t, actual_cylinder, simulation.Convex_Contact_Manifold{});
            }
        }
        testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
    }
}

@(test)
primitive_hull_cylinder_cap_admits_only_complete_candidate_prefix :: proc(t: ^testing.T)
{
    pool: memory.Buffer_Pool;
    testing.expect_value(t, memory.buffer_pool_initialize(&pool, 65536), memory.Memory_Status.Ok);
    defer memory.buffer_pool_dispose(&pool);
    hull: simulation.Convex_Hull;
    create_status: simulation.Physics_Status;
    hull, create_status = primitive_capacity_prism(&pool, 1024);
    testing.expect_value(t, create_status, simulation.Physics_Status.Ok);
    defer simulation.convex_hull_dispose(&hull, &pool);
    pose_a: simulation.Rigid_Pose = {position={0, 1.5, 0}, orientation={0, 0, 0, 1}};
    pose_b: simulation.Rigid_Pose = simulation.rigid_pose_identity();
    cylinder: simulation.Cylinder = {radius=0.9999975, half_length=0.6};
    manifold: simulation.Convex_Contact_Manifold;
    status: simulation.Physics_Status;
    manifold, status = simulation.collision_cylinder_hull_build_manifold(cylinder, &hull, pose_a, pose_b, 0.1, {0, 1, 0}, {0, 1, 0}, 1, -0.1);
    testing.expect_value(t, status, simulation.Physics_Status.Capacity_Missing);
    testing.expect_value(t, manifold, simulation.Convex_Contact_Manifold{});
    shapes: simulation.Shape_Registry;
    testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 16, &pool), simulation.Physics_Status.Ok);
    defer simulation.shape_registry_dispose(&shapes);
    scalar: simulation.Convex_Contact_Manifold;
    scalar_status: simulation.Physics_Status;
    scalar, scalar_status = simulation.cylinder_convex_hull_test_source(cylinder, &hull, pose_a, pose_b, 0.1, &shapes);
    testing.expect_value(t, scalar_status, simulation.Physics_Status.Capacity_Missing);
    testing.expect_value(t, scalar, simulation.Convex_Contact_Manifold{});
    cylinders: simulation.Cylinder_Wide;
    wide_value: simulation.Convex_Hull_Wide;
    for lane: int = 0; lane < 8; lane += 1
    {
        testing.expect_value(t, simulation.cylinder_wide_write_slot(&cylinders, lane, cylinder), simulation.Physics_Status.Ok);
        wide_value.hulls[lane] = &hull;
    }
    for active: int = 1; active <= 8; active += 1
    {
        wide_manifold: simulation.Convex_4_Contact_Manifold_Wide;
        wide_status: simulation.Physics_Status;
        wide_manifold, wide_status = simulation.cylinder_convex_hull_test_wide(cylinders, wide_value, wide.F32x8(0.1),
            wide.vector3_wide_broadcast({0, -1.5, 0}), wide.quaternion_wide_broadcast({0, 0, 0, 1}),
            wide.quaternion_wide_broadcast({0, 0, 0, 1}), active);
        testing.expect_value(t, wide_status, simulation.Physics_Status.Capacity_Missing);
        testing.expect_value(t, transmute([216]u32)wide_manifold, [216]u32{});
        // also reject after earlier lanes have already produced valid contacts
        mixed_cylinders: simulation.Cylinder_Wide = cylinders;
        for lane: int = 0; lane < active - 1; lane += 1
        {
            testing.expect_value(t, simulation.cylinder_wide_write_slot(&mixed_cylinders, lane,
                simulation.Cylinder{radius=0.2, half_length=0.6}), simulation.Physics_Status.Ok);
        }
        mixed_manifold: simulation.Convex_4_Contact_Manifold_Wide;
        mixed_status: simulation.Physics_Status;
        mixed_manifold, mixed_status = simulation.cylinder_convex_hull_test_wide(mixed_cylinders, wide_value, wide.F32x8(0.1),
            wide.vector3_wide_broadcast({0, -1.5, 0}), wide.quaternion_wide_broadcast({0, 0, 0, 1}),
            wide.quaternion_wide_broadcast({0, 0, 0, 1}), active);
        testing.expect_value(t, mixed_status, simulation.Physics_Status.Capacity_Missing);
        testing.expect_value(t, transmute([216]u32)mixed_manifold, [216]u32{});
    }
}
