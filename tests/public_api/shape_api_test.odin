package public_api_tests

import math "entasis:math"

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
shape_factories_use_full_dimensions_by_default :: proc(t: ^testing.T)
{
	testing.expect_value(t, physics.sphere(2), simulation.Sphere{radius=2});
	segmented_box := physics.box(2, 4, 6);
	testing.expect_value(t, segmented_box, simulation.Box{half_width=1, half_height=2, half_length=3});
	testing.expect_value(
		t, physics.box_half_extents(1, 2, 3),
		simulation.Box{half_width=1, half_height=2, half_length=3},
	);
	testing.expect_value(
		t, physics.capsule(1, 4), simulation.Capsule{radius=1, half_length=2},
	);
	testing.expect_value(
		t, physics.capsule_half_length(1, 2),
		simulation.Capsule{radius=1, half_length=2},
	);
	testing.expect_value(
		t, physics.cylinder(1, 4), simulation.Cylinder{radius=1, half_length=2},
	);
	testing.expect_value(
		t, physics.cylinder_half_length(1, 2),
		simulation.Cylinder{radius=1, half_length=2},
	);
	a, b, c := physics.Vector3{0, 0, 0}, physics.Vector3{1, 0, 0}, physics.Vector3{0, 0, 1};
	testing.expect_value(t, physics.triangle(a, b, c), simulation.Triangle{a=a, b=b, c=c});
}

@(test)
shape_type_ids_are_compile_time_built_in_constants :: proc(t: ^testing.T)
{
	testing.expect_value(t, physics.shape_type_id(physics.Sphere), physics.SHAPE_TYPE_SPHERE);
	testing.expect_value(t, physics.shape_type_id(physics.Capsule), physics.SHAPE_TYPE_CAPSULE);
	testing.expect_value(t, physics.shape_type_id(physics.Box), physics.SHAPE_TYPE_BOX);
	testing.expect_value(t, physics.shape_type_id(physics.Triangle), physics.SHAPE_TYPE_TRIANGLE);
	testing.expect_value(t, physics.shape_type_id(physics.Cylinder), physics.SHAPE_TYPE_CYLINDER);
	testing.expect_value(t, i32(physics.SHAPE_TYPE_SPHERE), i32(simulation.SPHERE_TYPE_ID));
	testing.expect_value(t, i32(physics.SHAPE_TYPE_MESH), i32(simulation.MESH_TYPE_ID));
}

@(test)
shape_validation_rejects_degenerate_public_values :: proc(t: ^testing.T)
{
	testing.expect_value(t, physics.shape_validate(physics.sphere(0)), physics.Status.Invalid_Description);
	testing.expect_value(t, physics.shape_validate(physics.box(-1, 1, 1)), physics.Status.Invalid_Description);
	testing.expect_value(t, physics.shape_validate(physics.capsule(1, 0)), physics.Status.Invalid_Description);
	testing.expect_value(t, physics.shape_validate(physics.cylinder(0, 1)), physics.Status.Invalid_Description);
	degenerate := physics.triangle({0, 0, 0}, {1, 0, 0}, {2, 0, 0});
	testing.expect_value(t, physics.shape_validate(degenerate), physics.Status.Invalid_Description);
}

@(test)
shape_inertia_matches_low_level_built_in_kernels :: proc(t: ^testing.T)
{
	box_shape := physics.box(2, 4, 6);
	facade_box, facade_box_status := physics.shape_inertia(box_shape, 3);
	direct_box, direct_box_status := simulation.box_inertia(box_shape, 3);
	testing.expect_value(t, facade_box_status, direct_box_status);
	testing.expect_value(t, facade_box, direct_box);

	capsule_shape := physics.capsule(0.5, 2);
	facade_capsule, facade_capsule_status := physics.shape_inertia(capsule_shape, 2);
	direct_capsule, direct_capsule_status := simulation.capsule_inertia(capsule_shape, 2);
	testing.expect_value(t, facade_capsule_status, direct_capsule_status);
	testing.expect_value(t, facade_capsule, direct_capsule);

	_, invalid_mass_status := physics.shape_inertia(box_shape, 0);
	testing.expect_value(t, invalid_mass_status, physics.Status.Invalid_Argument);
	_, invalid_shape_status := physics.shape_inertia(physics.sphere(-1), 1);
	testing.expect_value(t, invalid_shape_status, physics.Status.Invalid_Description);
}

@(test)
shape_registration_removal_and_registered_inertia_use_world_registry :: proc(t: ^testing.T)
{
	world: physics.World;
	description := small_world_description();
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	shape_value := physics.box(2, 4, 6);
	handle, add_status := physics.shape_add(&world, shape_value);
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, physics.shape_handle_is_valid(handle));
	testing.expect_value(t, simulation.typed_index_type(handle), i32(simulation.BOX_TYPE_ID));

	direct_inertia, direct_status := physics.shape_inertia(shape_value, 5);
	registered_inertia, registered_status := physics.shape_registered_inertia(&world, handle, 5);
	testing.expect_value(t, registered_status, direct_status);
	testing.expect_value(t, registered_inertia, direct_inertia);

	testing.expect_value(t, physics.shape_remove(&world, handle), physics.Status.Ok);
	testing.expect_value(t, physics.shape_remove(&world, handle), physics.Status.Not_Found);
}

@(test)
shape_registration_validates_and_advanced_typed_add_is_explicit :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, small_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	invalid_handle, invalid_status := physics.shape_add(&world, physics.sphere(0));
	testing.expect_value(t, invalid_status, physics.Status.Invalid_Description);
	testing.expect(t, !physics.shape_handle_is_valid(invalid_handle));

	raw := simulation.Sphere{radius=1};
	handle, status := physics.shape_add_typed(&world, physics.SHAPE_TYPE_SPHERE, &raw);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.shape_remove(&world, handle), physics.Status.Ok);
}

@(test)
shared_shape_cannot_be_removed_while_bodies_reference_it :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, small_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	shape_value := physics.box(1, 1, 1);
	shape_handle, shape_status := physics.shape_add(&world, shape_value);
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return;
	}
	inertia, inertia_status := physics.shape_inertia(shape_value, 1);
	if !testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}

	description := physics.Body_Description{
		pose={orientation=math.quaternion_identity(), position={0, 2, 0}},
		local_inertia=inertia,
		collidable={shape=shape_handle, maximum_speculative_margin=1},
		activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=255},
	};
	for offset in 0 ..< 2
	{
		description.pose.position.x = f32(offset);
		_, body_status := physics.body_add(&world, description);
		testing.expect_value(t, body_status, physics.Status.Ok);
	}
	testing.expect_value(t, physics.shape_remove(&world, shape_handle), physics.Status.Shape_In_Use);
	testing.expect_value(t, physics.world_clear(&world), physics.Status.Ok);
}
