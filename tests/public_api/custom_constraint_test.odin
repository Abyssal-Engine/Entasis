package public_api_tests

import extension_fixtures "entasis_tools:physics/extension_fixtures"

import "core:testing"
import physics "entasis:physics"

Velocity_Target_Constraint :: struct
{
	target_speed: f32,
}

Velocity_Target_Prestep :: extension_fixtures.Velocity_Target_Prestep;
Velocity_Target_Impulses :: extension_fixtures.Velocity_Target_Impulses;
velocity_target_kernel :: extension_fixtures.velocity_target_kernel;

velocity_target_validate :: proc "contextless" (
	type_id: i32, description: rawptr,
) -> physics.Status
{
	if type_id < i32(physics.FIRST_CUSTOM_CONSTRAINT_TYPE_ID) || description == nil
	{
		return .Invalid_Argument;
	}
	value := (^Velocity_Target_Constraint)(description).target_speed;
	if value != value || value < -10000 || value > 10000
	{
		return .Invalid_Description;
	}
	return .Ok;
}

register_velocity_target_constraint :: proc(
	t: ^testing.T, world: ^physics.World,
) -> (physics.Constraint_Type_ID, physics.Status)
{
	type_id, next_status := physics.custom_constraint_next_type_id(world);
	if !testing.expect_value(t, next_status, physics.Status.Ok)
	{
		return {}, next_status;
	}
	access := [4]physics.Body_Access_Mask{
		physics.BODY_ACCESS_NO_POSE, {}, {}, {},
	};
	registration := physics.custom_constraint_registration(
		Velocity_Target_Constraint,
		Velocity_Target_Prestep,
		Velocity_Target_Impulses,
		type_id,
		1,
		access,
		access,
		velocity_target_validate,
		velocity_target_kernel,
	);
	status := physics.custom_constraint_register(world, registration);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return {}, status;
	}
	return type_id, .Ok;
}

custom_constraint_body_description :: proc "contextless" (
	position: physics.Vector3,
	activity: physics.Activity_Description,
) -> physics.Body_Description
{
	return physics.body_shapeless(
		{
			inverse_inertia_tensor={xx=1, yy=1, zz=1},
			inverse_mass=1,
		},
		physics.pose(position),
		physics.velocity(),
		activity,
	);
}

@(test)
custom_constraint_runs_full_and_tail_bundles_and_supports_get_apply :: proc(t: ^testing.T)
{
	description := small_world_description();
	description.gravity = {};
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	type_id, registration_status := register_velocity_target_constraint(t, &world);
	if registration_status != .Ok
	{
		return;
	}

	bodies: [9]physics.Body_Handle;
	constraints: [9]physics.Constraint_Handle;
	for index in 0 ..< len(bodies)
	{
		body, body_status := physics.body_add(
			&world, custom_constraint_body_description({f32(index) * 2, 0, 0}, physics.body_activity_default()),
		);
		if !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return;
		}
		bodies[index] = body;
		target := Velocity_Target_Constraint{target_speed=f32(index + 1)};
		constraint, constraint_status := physics.custom_constraint_add_typed(
			&world, bodies[index:index + 1], type_id, &target,
		);
		if !testing.expect_value(t, constraint_status, physics.Status.Ok)
		{
			return;
		}
		constraints[index] = constraint;
	}
	if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
	{
		return;
	}
	for index in 0 ..< len(bodies)
	{
		state, state_status := physics.body_get(&world, bodies[index]);
		if !testing.expect_value(t, state_status, physics.Status.Ok)
		{
			return;
		}
		testing.expect(t, state.velocity.linear.x > f32(index + 1) - 1e-4);
		testing.expect(t, state.velocity.linear.x < f32(index + 1) + 1e-4);
	}

	stored: Velocity_Target_Constraint;
	testing.expect_value(
		t, physics.custom_constraint_get_typed(
		&world, constraints[8], type_id, &stored,
	), physics.Status.Ok,
	);
	testing.expect_value(t, stored.target_speed, f32(9));
	stored.target_speed = -3;
	testing.expect_value(
		t, physics.custom_constraint_apply_typed(
		&world, constraints[8], type_id, &stored,
	), physics.Status.Ok,
	);
	if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
	{
		return;
	}
	state, state_status := physics.body_get(&world, bodies[8]);
	if !testing.expect_value(t, state_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, state.velocity.linear.x > -3.0001 && state.velocity.linear.x < -2.9999);
}

@(test)
custom_constraint_uses_fallback_batch_and_survives_sleeping_description_storage :: proc(t: ^testing.T)
{
	description := small_world_description();
	description.gravity = {};
	description.solve.fallback_batch_threshold = 1;
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	type_id, registration_status := register_velocity_target_constraint(t, &world);
	if registration_status != .Ok
	{
		return;
	}

	activity := physics.body_activity(10, 1);
	body, body_status := physics.body_add(
		&world, custom_constraint_body_description({}, activity),
	);
	if !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return;
	}
	constraints: [3]physics.Constraint_Handle;
	for index in 0 ..< len(constraints)
	{
		target := Velocity_Target_Constraint{target_speed=0};
		constraint, status := physics.custom_constraint_add_typed(
			&world, []physics.Body_Handle{body}, type_id, &target,
		);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		constraints[index] = constraint;
	}
	for _ in 0 ..< 4
	{
		if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
		{
			return;
		}
	}
	sleeping, sleeping_status := physics.body_is_sleeping(&world, body);
	testing.expect_value(t, sleeping_status, physics.Status.Ok);
	testing.expect(t, sleeping);
	stored: Velocity_Target_Constraint;
	testing.expect_value(
		t, physics.custom_constraint_get_typed(&world, constraints[2], type_id, &stored),
		physics.Status.Ok,
	);
	testing.expect_value(t, stored.target_speed, f32(0));
	stored.target_speed = 2;
	testing.expect_value(
		t, physics.custom_constraint_apply_typed(&world, constraints[2], type_id, &stored),
		physics.Status.Ok,
	);
	testing.expect_value(t, physics.body_awaken(&world, body), physics.Status.Ok);
	if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
	{
		return;
	}
	state, state_status := physics.body_get(&world, body);
	if !testing.expect_value(t, state_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, state.velocity.linear.x > 1.999 && state.velocity.linear.x < 2.001);
}

@(test)
custom_constraint_registration_enforces_public_storage_limits :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	type_id, status := physics.custom_constraint_next_type_id(&world);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	access := [4]physics.Body_Access_Mask{physics.BODY_ACCESS_NO_POSE, {}, {}, {}};
	registration := physics.Custom_Constraint_Registration{
		type_id=type_id,
		body_count=1,
		description_size=physics.MAXIMUM_CUSTOM_DESCRIPTION_BYTES + 4,
		prestep_bundle_size=32,
		impulse_bundle_size=32,
		initial_access=access,
		solve_access=access,
		validate_description=velocity_target_validate,
		kernel=velocity_target_kernel,
		incremental_kernel=velocity_target_kernel,
	};
	testing.expect_value(
		t, physics.custom_constraint_register(&world, registration),
		physics.Status.Invalid_Description,
	);
}
