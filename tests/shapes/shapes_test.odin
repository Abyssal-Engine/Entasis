package shapes_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"
import core_math "core:math"
import "core:simd"
import "core:testing"
import simulation "entasis:internal/simulation"

Custom_Shape :: struct
{
	half_extent: f32,
}

custom_bounds :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	_ = orientation;
	_ = registry;
	half_extent := (^Custom_Shape)(shape).half_extent;
	if half_extent <= 0
	{
		return {}, .Invalid_Description;
	}
	extent := math.Vector3{half_extent, half_extent, half_extent};
	return {min=math.vector3_negate(extent), max=extent, maximum_radius=core_math.sqrt(3 * half_extent * half_extent)}, .Ok;
}

custom_inertia :: proc "contextless" (
	shape: rawptr, registry: ^simulation.Shape_Registry, mass: f32,
) -> (simulation.Body_Inertia, simulation.Physics_Status)
{
	_ = registry;
	half_extent := (^Custom_Shape)(shape).half_extent;
	return simulation.box_inertia({half_extent, half_extent, half_extent}, mass);
}

custom_support :: proc "contextless" (
	shape: rawptr, direction: math.Vector3, registry: ^simulation.Shape_Registry,
) -> (math.Vector3, simulation.Physics_Status)
{
	_ = registry;
	half_extent := (^Custom_Shape)(shape).half_extent;
	return simulation.box_support({half_extent, half_extent, half_extent}, direction);
}

custom_ray :: proc "contextless" (
	shape: rawptr, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray, registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	_ = registry;
	half_extent := (^Custom_Shape)(shape).half_extent;
	return simulation.box_ray_test({half_extent, half_extent, half_extent}, pose, ray);
}

@(test)
primitive_shapes_match_pinned_bounds_inertia_support_and_wide_bounds :: proc(t: ^testing.T)
{
	identity := math.quaternion_identity();
	sphere := simulation.Sphere{2};
	sphere_bounds := simulation.sphere_bounds(sphere, identity);
	sphere_inertia, sphere_status := simulation.sphere_inertia(sphere, 2);
	sphere_support, sphere_support_status := simulation.sphere_support(sphere, {1, 0, 0});
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, sphere_support_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, sphere_bounds.min.x, f32(-2));
	testing.expect_value(t, sphere_support.x, f32(2));
	expect_near(t, sphere_inertia.inverse_inertia_tensor.xx, 0.3125, 1e-6);

	capsule := simulation.Capsule{1, 2};
	capsule_bounds := simulation.capsule_bounds(capsule, identity);
	capsule_inertia, capsule_status := simulation.capsule_inertia(capsule, 3);
	capsule_support, capsule_support_status := simulation.capsule_support(capsule, {0, 1, 0});
	testing.expect_value(t, capsule_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, capsule_support_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, capsule_bounds.max.y, f32(3));
	testing.expect_value(t, capsule_support.y, f32(3));
	testing.expect(t, capsule_inertia.inverse_inertia_tensor.xx > 0);

	box := simulation.Box{1, 2, 3};
	box_bounds := simulation.box_bounds(box, identity);
	box_inertia, box_status := simulation.box_inertia(box, 6);
	box_support, box_support_status := simulation.box_support(box, {-1, 1, -1});
	testing.expect_value(t, box_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, box_support_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, box_bounds.max.z, f32(3));
	testing.expect_value(t, box_support, math.Vector3{-1, 2, -3});
	expect_near(t, box_inertia.inverse_inertia_tensor.xx, 0.03846154, 1e-6);

	triangle := simulation.Triangle{{-1, 0, -1}, {1, 0, -1}, {0, 0, 1}};
	triangle_bounds := simulation.triangle_bounds(triangle, identity);
	triangle_inertia, triangle_status := simulation.triangle_inertia(triangle, 2);
	triangle_support, triangle_support_status := simulation.triangle_support(triangle, {0, 0, 1});
	testing.expect_value(t, triangle_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, triangle_support_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, triangle_bounds.min.x, f32(-1));
	testing.expect_value(t, triangle_support.z, f32(1));
	testing.expect(t, triangle_inertia.inverse_inertia_tensor.xx > 0);

	cylinder := simulation.Cylinder{1, 2};
	cylinder_bounds := simulation.cylinder_bounds(cylinder, identity);
	cylinder_inertia, cylinder_status := simulation.cylinder_inertia(cylinder, 4);
	cylinder_support, cylinder_support_status := simulation.cylinder_support(cylinder, {1, 1, 0});
	testing.expect_value(t, cylinder_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, cylinder_support_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, cylinder_bounds.max.y, f32(2));
	testing.expect_value(t, cylinder_support, math.Vector3{1, 2, 0});
	testing.expect(t, cylinder_inertia.inverse_inertia_tensor.yy > 0);
	inside_cylinder_hit, inside_cylinder_status := simulation.cylinder_ray_test(
		cylinder, simulation.rigid_pose_identity(), {direction={0, 1, 0}, maximum_t=10},
	);
	testing.expect_value(t, inside_cylinder_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, inside_cylinder_hit.state, simulation.Reference_State.Present);
	testing.expect_value(t, inside_cylinder_hit.t, f32(0));

	orientation_wide := wide.quaternion_wide_broadcast(identity);
	wide_box := simulation.Box_Wide{wide.F32x8(1), wide.F32x8(2), wide.F32x8(3)};
	wide_min, wide_max := simulation.box_wide_bounds(wide_box, orientation_wide);
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		testing.expect_value(t, simd.extract(wide_min.x, lane), f32(-1));
		testing.expect_value(t, simd.extract(wide_max.y, lane), f32(2));
		testing.expect_value(t, simd.extract(wide_max.z, lane), f32(3));
	}
	wide_triangle := simulation.Triangle_Wide{
		a=wide.vector3_wide_broadcast(triangle.a),
		b=wide.vector3_wide_broadcast(triangle.b),
		c=wide.vector3_wide_broadcast(triangle.c),
	};
	triangle_wide_min, triangle_wide_max := simulation.triangle_wide_bounds(wide_triangle, orientation_wide);
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		testing.expect_value(t, simd.extract(triangle_wide_min.x, lane), f32(-1));
		testing.expect_value(t, simd.extract(triangle_wide_max.z, lane), f32(1));
	}
}

@(test)
registry_executes_all_nine_builtins_custom_dispatch_and_owned_child_lifetimes :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	registry: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&registry, 4, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&registry);

	sphere := simulation.Sphere{1};
	capsule := simulation.Capsule{0.5, 1};
	box := simulation.Box{1, 1, 1};
	triangle := simulation.Triangle{{-1, 0, -1}, {1, 0, -1}, {0, 0, 1}};
	cylinder := simulation.Cylinder{0.75, 1.5};
	sphere_index, sphere_status := simulation.shape_registry_add(&registry, simulation.SPHERE_TYPE_ID, &sphere);
	capsule_index, capsule_status := simulation.shape_registry_add(&registry, simulation.CAPSULE_TYPE_ID, &capsule);
	box_index, box_status := simulation.shape_registry_add(&registry, simulation.BOX_TYPE_ID, &box);
	triangle_index, triangle_status := simulation.shape_registry_add(&registry, simulation.TRIANGLE_TYPE_ID, &triangle);
	cylinder_index, cylinder_status := simulation.shape_registry_add(&registry, simulation.CYLINDER_TYPE_ID, &cylinder);
	primitive_statuses := [5]simulation.Physics_Status{
		sphere_status,
		capsule_status,
		box_status,
		triangle_status,
		cylinder_status,
	};
	for status in primitive_statuses
	{
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
	}

	points, face_starts, face_indices, triangles := cube_data();
	hull: simulation.Convex_Hull;
	testing.expect_value(t, simulation.convex_hull_create(
		&hull, &points[0], len(points), &face_starts[0], len(face_starts), &face_indices[0], len(face_indices), &pool,
	), simulation.Physics_Status.Ok);
	hull_index, hull_status := simulation.shape_registry_add(&registry, simulation.CONVEX_HULL_TYPE_ID, &hull);
	testing.expect_value(t, hull_status, simulation.Physics_Status.Ok);
	wide_hull: simulation.Convex_Hull_Wide;
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		wide_hull.hulls[lane] = &hull;
	}
	wide_hull_min, wide_hull_max, wide_hull_status := simulation.convex_hull_wide_bounds(
		wide_hull, wide.quaternion_wide_broadcast(math.quaternion_identity()),
	);
	testing.expect_value(t, wide_hull_status, simulation.Physics_Status.Ok);
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		testing.expect_value(t, simd.extract(wide_hull_min.x, lane), f32(-1));
		testing.expect_value(t, simd.extract(wide_hull_max.z, lane), f32(1));
	}

	children := [2]simulation.Compound_Child{
		{local_position={-2, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=sphere_index},
		{local_position={2, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=box_index},
	};
	compound: simulation.Compound;
	testing.expect_value(
		t,
		simulation.compound_create(&compound, &children[0], len(children), &pool),
		simulation.Physics_Status.Ok
	);
	compound_index, compound_status := simulation.shape_registry_add(&registry, simulation.COMPOUND_TYPE_ID, &compound);
	testing.expect_value(t, compound_status, simulation.Physics_Status.Ok);
	big_compound: simulation.Big_Compound;
	testing.expect_value(
		t,
		simulation.big_compound_create(&big_compound, &children[0], len(children), &registry, &pool),
		simulation.Physics_Status.Ok
	);
	big_compound_index, big_compound_status := simulation.shape_registry_add(
		&registry,
		simulation.BIG_COMPOUND_TYPE_ID,
		&big_compound
	);
	testing.expect_value(t, big_compound_status, simulation.Physics_Status.Ok);
	mesh: simulation.Mesh;
	testing.expect_value(
		t,
		simulation.mesh_create(&mesh, &triangles[0], len(triangles), {1, 1, 1}, &pool),
		simulation.Physics_Status.Ok
	);
	mesh_index, mesh_status := simulation.shape_registry_add(&registry, simulation.MESH_TYPE_ID, &mesh);
	testing.expect_value(t, mesh_status, simulation.Physics_Status.Ok);

	indices := [9]simulation.Typed_Index{
		sphere_index, capsule_index, box_index, triangle_index, cylinder_index,
		hull_index, compound_index, big_compound_index, mesh_index,
	};
	for index in indices
	{
		bounds, bounds_status := simulation.shape_registry_compute_bounds(&registry, index, math.quaternion_identity());
		inertia, inertia_status := simulation.shape_registry_compute_inertia(&registry, index, 6);
		testing.expect_value(t, bounds_status, simulation.Physics_Status.Ok);
		testing.expect(t, bounds.min.x <= bounds.max.x);
		if index.packed == compound_index.packed || index.packed == big_compound_index.packed
		{
			testing.expect_value(t, inertia_status, simulation.Physics_Status.Invalid_Argument);
		}
		else
		{
			testing.expect_value(t, inertia_status, simulation.Physics_Status.Ok);
			testing.expect(t, inertia.inverse_mass > 0);
		}
		ray := simulation.Tree_Ray{origin={-10, 0, 0}, direction={1, 0, 0}, maximum_t=20};
		if index.packed == triangle_index.packed
		{
			ray = {origin={0, 10, 0}, direction={0, -1, 0}, maximum_t=20};
		}
		hit, ray_status := simulation.shape_registry_ray_test(&registry, index, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, ray_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, hit.state, simulation.Reference_State.Present);
	}
	child_masses := [2]f32{2, 4};
	compound_inertia, compound_inertia_status := simulation.compound_inertia_weighted(
		&compound, &registry, &child_masses[0], len(child_masses),
	);
	big_compound_inertia, big_compound_inertia_status := simulation.big_compound_inertia_weighted(
		&big_compound, &registry, &child_masses[0], len(child_masses),
	);
	testing.expect_value(t, compound_inertia_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, big_compound_inertia_status, simulation.Physics_Status.Ok);
	testing.expect(t, compound_inertia.inverse_mass > 0);
	testing.expect(t, big_compound_inertia.inverse_mass > 0);
	hull_support, hull_support_status := simulation.shape_registry_support(&registry, hull_index, {1, 1, 1});
	testing.expect_value(t, hull_support_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, hull_support, math.Vector3{1, 1, 1});
	hull_inertia, hull_inertia_status := simulation.shape_registry_compute_inertia(&registry, hull_index, 6);
	mesh_inertia, mesh_inertia_status := simulation.shape_registry_compute_inertia(&registry, mesh_index, 6);
	testing.expect_value(t, hull_inertia_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, mesh_inertia_status, simulation.Physics_Status.Ok);
	expect_near(t, hull_inertia.inverse_inertia_tensor.xx, 0.25, 1e-5);
	expect_near(t, mesh_inertia.inverse_inertia_tensor.xx, 0.25, 1e-5);
	testing.expect_value(
		t,
		simulation.shape_registry_remove(&registry, sphere_index),
		simulation.Physics_Status.Shape_In_Use
	);

	registration := simulation.Shape_Type_Registration{
		size=size_of(Custom_Shape),
		alignment=align_of(Custom_Shape),
		batch_type=.Convex,
		bounds=custom_bounds,
		inertia=custom_inertia,
		ray=custom_ray,
		support=custom_support,
		sweep_support=custom_support,
		dispose=simulation.shape_no_dispose,
	};
	custom_type, custom_registration_status := simulation.shape_registry_register_custom(&registry, registration);
	testing.expect_value(t, custom_registration_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, custom_type, i32(simulation.BUILT_IN_SHAPE_TYPE_COUNT));
	custom := Custom_Shape{2};
	custom_index, custom_status := simulation.shape_registry_add(&registry, int(custom_type), &custom);
	testing.expect_value(t, custom_status, simulation.Physics_Status.Ok);
	custom_bounds_result, custom_bounds_status := simulation.shape_registry_compute_bounds(
		&registry,
		custom_index,
		math.quaternion_identity()
	);
	testing.expect_value(t, custom_bounds_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, custom_bounds_result.max, math.Vector3{2, 2, 2});
	testing.expect_value(t, simulation.shape_registry_retain(&registry, custom_index), simulation.Physics_Status.Ok);
	testing.expect_value(
		t,
		simulation.shape_registry_remove(&registry, custom_index),
		simulation.Physics_Status.Shape_In_Use
	);
	testing.expect_value(t, simulation.shape_registry_release(&registry, custom_index), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.shape_registry_remove(&registry, custom_index), simulation.Physics_Status.Ok);
}

@(test)
shape_creation_rejects_degenerate_and_empty_boundaries :: proc(t: ^testing.T)
{
	_, sphere_status := simulation.sphere_inertia({0}, 1);
	_, capsule_status := simulation.capsule_inertia({1, 0}, 1);
	_, box_status := simulation.box_inertia({1, 0, 1}, 1);
	_, triangle_status := simulation.triangle_inertia({{}, {}, {}}, 1);
	_, cylinder_status := simulation.cylinder_inertia({0, 1}, 1);
	statuses := [5]simulation.Physics_Status{sphere_status, capsule_status, box_status, triangle_status, cylinder_status};
	for status in statuses
	{
		testing.expect(t, status != .Ok);
	}
}

@(test)
shape_slots_remain_stable_when_an_unrelated_shape_is_removed_and_reused :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	registry: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&registry, 4, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&registry);
	shapes := [3]simulation.Sphere{{1}, {2}, {3}};
	indices: [3]simulation.Typed_Index;
	for index in 0 ..< len(shapes)
	{
		shape_index, status := simulation.shape_registry_add(&registry, simulation.SPHERE_TYPE_ID, &shapes[index]);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		indices[index] = shape_index;
	}
	testing.expect_value(t, simulation.shape_registry_remove(&registry, indices[1]), simulation.Physics_Status.Ok);
	bounds, bounds_status := simulation.shape_registry_compute_bounds(&registry, indices[2], math.quaternion_identity());
	testing.expect_value(t, bounds_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, bounds.max.x, f32(3));
	replacement := simulation.Sphere{4};
	replacement_index, replacement_status := simulation.shape_registry_add(
		&registry,
		simulation.SPHERE_TYPE_ID,
		&replacement
	);
	testing.expect_value(t, replacement_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.typed_index_index(replacement_index), simulation.typed_index_index(indices[1]));
	bounds, bounds_status = simulation.shape_registry_compute_bounds(&registry, indices[2], math.quaternion_identity());
	testing.expect_value(t, bounds_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, bounds.max.x, f32(3));
}

@(test)
shape_batch_growth_preserves_data_while_pool_expands :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	registry: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&registry, 1, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&registry);
	sphere := simulation.Sphere{3};
	shape_index, add_status := simulation.shape_registry_add(&registry, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, add_status, simulation.Physics_Status.Ok);
	batch := &registry.batches[simulation.SPHERE_TYPE_ID];
	saved_next_index := batch.ids.next_index;
	saved_slot_count := batch.slot_count;
	saved_reference_value := batch.references.memory[0];
	blocked: [32]memory.Buffer(i32);
	blocked_count := 0;
	for blocked_count < len(blocked)
	{
		buffer, status := memory.buffer_pool_take_at_least(&pool, i32, 1024);
		if status != .Ok
		{
			break;
		}
		blocked[blocked_count] = buffer;
		blocked_count += 1;
	}
	testing.expect(t, blocked_count > 0);
	testing.expect_value(
		t, simulation.shape_batch_ensure_capacity(&registry, simulation.SPHERE_TYPE_ID, 1024),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(t, batch.ids.next_index, saved_next_index);
	testing.expect_value(t, batch.slot_count, saved_slot_count);
	testing.expect_value(t, batch.references.memory[0], saved_reference_value);
	bounds, bounds_status := simulation.shape_registry_compute_bounds(&registry, shape_index, math.quaternion_identity());
	testing.expect_value(t, bounds_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, bounds.max.x, f32(3));
	for index in 0 ..< blocked_count
	{
		_ = memory.buffer_pool_return(&pool, &blocked[index]);
	}
	testing.expect_value(t, batch.references.memory[batch.references.length - 1], i32(-1));
}
