package public_api_tests

import "core:testing"
import physics "entasis:physics"

constraint_world_description :: proc() -> physics.World_Description
{
	description := small_world_description();
	description.gravity = {};
	description.threading.worker_count = 1;
	return description;
}

constraint_body :: proc(index: int, minimum_quiet_steps: u8 = 255) -> physics.Body_Description
{
	return physics.body_shapeless(
		{
			inverse_inertia_tensor={xx=1, yy=1, zz=1},
			inverse_mass=1,
		},
		physics.pose({f32(index), 0, 0}),
		{},
		physics.body_activity(0.01, minimum_quiet_steps),
	);
}

expect_constraint_mapping :: proc(
	t: ^testing.T,
	$T: typeid,
	expected_body_count: int,
)
{
	testing.expect(
		t, physics.constraint_type_id(T) != physics.CONSTRAINT_TYPE_INVALID,
	);
	testing.expect_value(
		t, physics.constraint_body_count(T), expected_body_count,
	);
}

@(test)
all_builtin_constraint_descriptions_are_publicly_mapped :: proc(t: ^testing.T)
{
	expect_constraint_mapping(t, physics.Angular_Axis_Gear_Motor, 2);
	expect_constraint_mapping(t, physics.Angular_Axis_Motor, 2);
	expect_constraint_mapping(t, physics.Angular_Hinge, 2);
	expect_constraint_mapping(t, physics.Angular_Motor, 2);
	expect_constraint_mapping(t, physics.Angular_Servo, 2);
	expect_constraint_mapping(t, physics.Angular_Swivel_Hinge, 2);
	expect_constraint_mapping(t, physics.Area_Constraint, 3);
	expect_constraint_mapping(t, physics.Ball_Socket, 2);
	expect_constraint_mapping(t, physics.Ball_Socket_Motor, 2);
	expect_constraint_mapping(t, physics.Ball_Socket_Servo, 2);
	expect_constraint_mapping(t, physics.Center_Distance_Constraint, 2);
	expect_constraint_mapping(t, physics.Center_Distance_Limit, 2);
	expect_constraint_mapping(t, physics.Distance_Limit, 2);
	expect_constraint_mapping(t, physics.Distance_Servo, 2);
	expect_constraint_mapping(t, physics.Hinge, 2);
	expect_constraint_mapping(t, physics.Linear_Axis_Limit, 2);
	expect_constraint_mapping(t, physics.Linear_Axis_Motor, 2);
	expect_constraint_mapping(t, physics.Linear_Axis_Servo, 2);
	expect_constraint_mapping(t, physics.One_Body_Angular_Motor, 1);
	expect_constraint_mapping(t, physics.One_Body_Angular_Servo, 1);
	expect_constraint_mapping(t, physics.One_Body_Linear_Motor, 1);
	expect_constraint_mapping(t, physics.One_Body_Linear_Servo, 1);
	expect_constraint_mapping(t, physics.Point_On_Line_Servo, 2);
	expect_constraint_mapping(t, physics.Swing_Limit, 2);
	expect_constraint_mapping(t, physics.Swivel_Hinge, 2);
	expect_constraint_mapping(t, physics.Twist_Limit, 2);
	expect_constraint_mapping(t, physics.Twist_Motor, 2);
	expect_constraint_mapping(t, physics.Twist_Servo, 2);
	expect_constraint_mapping(t, physics.Volume_Constraint, 4);
	expect_constraint_mapping(t, physics.Weld, 2);

	servo := physics.servo_settings(10, 0.5, 100);
	motor := physics.motor_settings(100, 1);
	testing.expect_value(t, servo.maximum_speed, f32(10));
	testing.expect_value(t, servo.base_speed, f32(0.5));
	testing.expect_value(t, servo.maximum_force, f32(100));
	testing.expect_value(t, motor.maximum_force, f32(100));
	testing.expect_value(t, motor.damping, f32(1));
}

@(test)
constraint_add_get_apply_inspect_enumerate_and_remove_round_trip :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, constraint_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	a, a_status := physics.body_add(&world, constraint_body(0));
	b, b_status := physics.body_add(&world, constraint_body(1));
	if !testing.expect_value(t, a_status, physics.Status.Ok) ||
		!testing.expect_value(t, b_status, physics.Status.Ok)
	{
		return;
	}

	view, view_status := physics.active_body_view(&world);
	if !testing.expect_value(t, view_status, physics.Status.Ok)
	{
		return;
	}

	description := physics.Ball_Socket{
		local_offset_a={0.25, 0, 0},
		local_offset_b={-0.25, 0, 0},
		spring_settings=physics.spring_settings(30, 1),
	};
	handle, add_status := physics.constraint_add_2(&world, a, b, description);
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, !physics.body_view_valid(&world, view));

	readback: physics.Ball_Socket;
	testing.expect_value(
		t, physics.constraint_get(&world, handle, &readback), physics.Status.Ok,
	);
	testing.expect_value(t, readback, description);

	info, inspect_status := physics.constraint_inspect(&world, handle);
	testing.expect_value(t, inspect_status, physics.Status.Ok);
	testing.expect_value(t, info.handle, handle);
	testing.expect_value(t, info.type_id, physics.constraint_type_id(physics.Ball_Socket));
	testing.expect_value(t, info.body_count, u8(2));
	testing.expect_value(t, info.state, physics.Constraint_State.Active);
	testing.expect_value(t, info.bodies[0], a);
	testing.expect_value(t, info.bodies[1], b);

	description.local_offset_a.x = 1.25;
	testing.expect_value(
		t, physics.constraint_apply(&world, handle, description), physics.Status.Ok,
	);
	readback = {};
	testing.expect_value(
		t, physics.constraint_get(&world, handle, &readback), physics.Status.Ok,
	);
	testing.expect_value(t, readback, description);

	count, count_status := physics.constraint_count(&world);
	testing.expect_value(t, count_status, physics.Status.Ok);
	testing.expect_value(t, count, 1);
	infos: [1]physics.Constraint_Info;
	written, total, enumerate_status := physics.constraint_enumerate(
		&world, infos[:],
	);
	testing.expect_value(t, enumerate_status, physics.Status.Ok);
	testing.expect_value(t, written, 1);
	testing.expect_value(t, total, 1);
	testing.expect_value(t, infos[0].handle, handle);

	written, total, enumerate_status = physics.constraint_enumerate(
		&world, infos[:0],
	);
	testing.expect_value(t, enumerate_status, physics.Status.Capacity_Missing);
	testing.expect_value(t, written, 0);
	testing.expect_value(t, total, 1);

	testing.expect_value(
		t, physics.constraint_remove(&world, handle), physics.Status.Ok,
	);
	_, missing_status := physics.constraint_inspect(&world, handle);
	testing.expect_value(t, missing_status, physics.Status.Not_Found);
}

@(test)
constraint_helpers_cover_one_three_and_four_body_descriptions :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, constraint_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	bodies: [4]physics.Body_Handle;
	for index in 0 ..< len(bodies)
	{
		handle, status := physics.body_add(&world, constraint_body(index));
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		bodies[index] = handle;
	}

	one, one_status := physics.constraint_add_1(
		&world,
		bodies[0],
		physics.One_Body_Linear_Motor{
			settings=physics.motor_settings(100, 1),
		},
	);
	three, three_status := physics.constraint_add_3(
		&world,
		bodies[0], bodies[1], bodies[2],
		physics.Area_Constraint{
			target_scaled_area=1,
			spring_settings=physics.spring_settings(30, 1),
		},
	);
	four, four_status := physics.constraint_add_4(
		&world,
		bodies[0], bodies[1], bodies[2], bodies[3],
		physics.Volume_Constraint{
			target_scaled_volume=1,
			spring_settings=physics.spring_settings(30, 1),
		},
	);
	testing.expect_value(t, one_status, physics.Status.Ok);
	testing.expect_value(t, three_status, physics.Status.Ok);
	testing.expect_value(t, four_status, physics.Status.Ok);

	one_info, _ := physics.constraint_inspect(&world, one);
	three_info, _ := physics.constraint_inspect(&world, three);
	four_info, _ := physics.constraint_inspect(&world, four);
	testing.expect_value(t, one_info.body_count, u8(1));
	testing.expect_value(t, three_info.body_count, u8(3));
	testing.expect_value(t, four_info.body_count, u8(4));
}

@(test)
constraint_batches_preserve_order_and_prefix_failures :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, constraint_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	bodies: [8]physics.Body_Handle;
	for index in 0 ..< len(bodies)
	{
		handle, status := physics.body_add(&world, constraint_body(index));
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		bodies[index] = handle;
	}

	pairs: [4][2]physics.Body_Handle;
	descriptions: [4]physics.Ball_Socket;
	for index in 0 ..< len(pairs)
	{
		pairs[index] = {bodies[index * 2], bodies[index * 2 + 1]};
		descriptions[index] = {
			local_offset_a={f32(index), 0, 0},
			local_offset_b={-f32(index), 0, 0},
			spring_settings=physics.spring_settings(30, 1),
		};
	}
	handles: [4]physics.Constraint_Handle;
	written, add_status := physics.constraint_add_batch_2(
		&world, pairs[:], descriptions[:], handles[:],
	);
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, written, len(handles));
	for index in 0 ..< len(handles)
	{
		readback: physics.Ball_Socket;
		testing.expect_value(
			t, physics.constraint_get(&world, handles[index], &readback), physics.Status.Ok,
		);
		testing.expect_value(t, readback, descriptions[index]);
		if index > 0
		{
			testing.expect_value(
				t, handles[index].value, handles[index - 1].value + 1,
			);
		}
		descriptions[index].local_offset_a.y = f32(index + 10);
	}
	applied, apply_status := physics.constraint_apply_batch(
		&world, handles[:], descriptions[:],
	);
	testing.expect_value(t, apply_status, physics.Status.Ok);
	testing.expect_value(t, applied, len(handles));
	removed, remove_status := physics.constraint_remove_batch(&world, handles[:]);
	testing.expect_value(t, remove_status, physics.Status.Ok);
	testing.expect_value(t, removed, len(handles));

	failing_descriptions := [3]physics.Ball_Socket{
		{spring_settings=physics.spring_settings(30, 1)},
		{spring_settings={}},
		{spring_settings=physics.spring_settings(30, 1)},
	};
	failing_pairs := [3][2]physics.Body_Handle{
		{bodies[0], bodies[1]},
		{bodies[2], bodies[3]},
		{bodies[4], bodies[5]},
	};
	failing_handles: [3]physics.Constraint_Handle;
	written, add_status = physics.constraint_add_batch_2(
		&world, failing_pairs[:], failing_descriptions[:], failing_handles[:],
	);
	testing.expect_value(t, written, 1);
	testing.expect_value(t, add_status, physics.Status.Invalid_Argument);
	testing.expect(t, physics.constraint_handle_is_valid(failing_handles[0]));
	testing.expect(t, !physics.constraint_handle_is_valid(failing_handles[1]));
	testing.expect(t, !physics.constraint_handle_is_valid(failing_handles[2]));
}

@(test)
constraint_inspection_tracks_sleeping_storage_without_exposing_it :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, constraint_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	a, a_status := physics.body_add(&world, constraint_body(0, 1));
	b, b_status := physics.body_add(&world, constraint_body(1, 1));
	if !testing.expect_value(t, a_status, physics.Status.Ok) ||
		!testing.expect_value(t, b_status, physics.Status.Ok)
	{
		return;
	}
	handle, add_status := physics.constraint_add_2(
		&world,
		a, b,
		physics.Ball_Socket{spring_settings=physics.spring_settings(30, 1)},
	);
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}

	inactive := false;
	for step_index in 0 ..< 512
	{
		_ = step_index;
		if !testing.expect_value(
			t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok,
		)
		{
			return;
		}
		info, inspect_status := physics.constraint_inspect(&world, handle);
		if !testing.expect_value(t, inspect_status, physics.Status.Ok)
		{
			return;
		}
		if info.state == .Inactive
		{
			inactive = true;
			break;
		}
	}
	testing.expect(t, inactive);
	if !inactive
	{
		return;
	}

	readback: physics.Ball_Socket;
	testing.expect_value(
		t, physics.constraint_get(&world, handle, &readback), physics.Status.Ok,
	);
	testing.expect_value(t, readback.spring_settings, physics.spring_settings(30, 1));

	infos: [1]physics.Constraint_Info;
	written, total, enumerate_status := physics.constraint_enumerate(&world, infos[:]);
	testing.expect_value(t, enumerate_status, physics.Status.Ok);
	testing.expect_value(t, written, 1);
	testing.expect_value(t, total, 1);
	testing.expect_value(t, infos[0].state, physics.Constraint_State.Inactive);
}
