package solver_kernel_tests

import math "entasis:math"
import wide "entasis:internal/wide"
import "core:mem"
import "core:simd"
import "core:testing"
import simulation "entasis:internal/simulation"

@(test)
one_body_noncontact_registry_executes_full_and_tail_bundles :: proc(t: ^testing.T)
{
	registry := registry_fixture(t);
	spring, servo, motor := valid_spring(), valid_servo(), valid_motor();
	q := math.quaternion_identity();
	d0 := simulation.One_Body_Angular_Servo{q, spring, servo};
	exercise_description(t, &registry, &d0);
	d1 := simulation.One_Body_Angular_Motor{{1, 2, 3}, motor};
	exercise_description(t, &registry, &d1);
	d2 := simulation.One_Body_Linear_Servo{{0.25, 0.5, 0.75}, {2, 1, -1}, spring, servo};
	exercise_description(t, &registry, &d2);
	d3 := simulation.One_Body_Linear_Motor{{0.25, 0.5, 0.75}, {1, -2, 3}, motor};
	exercise_description(t, &registry, &d3);
}

@(test)
two_body_noncontact_registry_executes_full_and_tail_bundles :: proc(t: ^testing.T)
{
	registry := registry_fixture(t);
	spring, servo, motor := valid_spring(), valid_servo(), valid_motor();
	q := math.quaternion_identity();
	d00 := simulation.Ball_Socket{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, spring};
	exercise_description(t, &registry, &d00);
	d01 := simulation.Angular_Hinge{unit_x(), unit_y(), spring};
	exercise_description(t, &registry, &d01);
	d02 := simulation.Angular_Swivel_Hinge{unit_x(), unit_y(), spring};
	exercise_description(t, &registry, &d02);
	d03 := simulation.Swing_Limit{unit_x(), unit_y(), -0.5, spring};
	exercise_description(t, &registry, &d03);
	d04 := simulation.Twist_Servo{q, q, 0.5, spring, servo};
	exercise_description(t, &registry, &d04);
	d05 := simulation.Twist_Limit{q, q, -1, 1, spring};
	exercise_description(t, &registry, &d05);
	d06 := simulation.Twist_Motor{unit_x(), unit_y(), 2, motor};
	exercise_description(t, &registry, &d06);
	d07 := simulation.Angular_Servo{q, spring, servo};
	exercise_description(t, &registry, &d07);
	d08 := simulation.Angular_Motor{{1, 2, 3}, motor};
	exercise_description(t, &registry, &d08);
	d09 := simulation.Weld{{0.1, 0.2, 0.3}, q, spring};
	exercise_description(t, &registry, &d09);
	d10 := simulation.Distance_Servo{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, 2, servo, spring};
	exercise_description(t, &registry, &d10);
	d11 := simulation.Distance_Limit{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, 0.5, 2, spring};
	exercise_description(t, &registry, &d11);
	d12 := simulation.Center_Distance_Constraint{2, spring};
	exercise_description(t, &registry, &d12);
	d13 := simulation.Point_On_Line_Servo{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, unit_x(), servo, spring};
	exercise_description(t, &registry, &d13);
	d14 := simulation.Linear_Axis_Servo{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, unit_x(), 0.75, servo, spring};
	exercise_description(t, &registry, &d14);
	d15 := simulation.Linear_Axis_Motor{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, unit_x(), 2, motor};
	exercise_description(t, &registry, &d15);
	d16 := simulation.Linear_Axis_Limit{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, unit_x(), -0.5, 2, spring};
	exercise_description(t, &registry, &d16);
	d17 := simulation.Angular_Axis_Motor{unit_x(), 2, motor};
	exercise_description(t, &registry, &d17);
	d18 := simulation.Swivel_Hinge{{0.1, 0.2, 0.3}, unit_x(), {0.4, 0.5, 0.6}, unit_y(), spring};
	exercise_description(t, &registry, &d18);
	d19 := simulation.Hinge{{0.1, 0.2, 0.3}, unit_x(), {0.4, 0.5, 0.6}, unit_y(), spring};
	exercise_description(t, &registry, &d19);
	d20 := simulation.Ball_Socket_Motor{{0.4, 0.5, 0.6}, {1, 2, 3}, motor};
	exercise_description(t, &registry, &d20);
	d21 := simulation.Ball_Socket_Servo{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, spring, servo};
	exercise_description(t, &registry, &d21);
	d22 := simulation.Angular_Axis_Gear_Motor{unit_x(), 2, motor};
	exercise_description(t, &registry, &d22);
	d23 := simulation.Center_Distance_Limit{0.5, 2, spring};
	exercise_description(t, &registry, &d23);
}

@(test)
three_and_four_body_noncontact_registry_executes_full_and_tail_bundles :: proc(t: ^testing.T)
{
	registry := registry_fixture(t);
	area := simulation.Area_Constraint{2, valid_spring()};
	exercise_description(t, &registry, &area);
	volume := simulation.Volume_Constraint{2, valid_spring()};
	exercise_description(t, &registry, &volume);
}

@(test)
convex_contact_registry_executes_full_and_tail_bundles :: proc(t: ^testing.T)
{
	registry := registry_fixture(t);
	c0, c1, c2, c3 := valid_contact(0), valid_contact(1), valid_contact(2), valid_contact(3);
	material := valid_material();
	d0 := simulation.Contact_1_One_Body{c0, unit_y(), material};
	exercise_description(t, &registry, &d0);
	d1 := simulation.Contact_2_One_Body{c0, c1, unit_y(), material};
	exercise_description(t, &registry, &d1);
	d2 := simulation.Contact_3_One_Body{c0, c1, c2, unit_y(), material};
	exercise_description(t, &registry, &d2);
	d3 := simulation.Contact_4_One_Body{c0, c1, c2, c3, unit_y(), material};
	exercise_description(t, &registry, &d3);
	d4 := simulation.Contact_1{c0, {0.5, 0.25, 0.75}, unit_y(), material};
	exercise_description(t, &registry, &d4);
	d5 := simulation.Contact_2{c0, c1, {0.5, 0.25, 0.75}, unit_y(), material};
	exercise_description(t, &registry, &d5);
	d6 := simulation.Contact_3{c0, c1, c2, {0.5, 0.25, 0.75}, unit_y(), material};
	exercise_description(t, &registry, &d6);
	d7 := simulation.Contact_4{c0, c1, c2, c3, {0.5, 0.25, 0.75}, unit_y(), material};
	exercise_description(t, &registry, &d7);
}

@(test)
nonconvex_contact_registry_executes_full_and_tail_bundles :: proc(t: ^testing.T)
{
	registry := registry_fixture(t);
	n0, n1, n2, n3 := valid_nonconvex_contact(0), valid_nonconvex_contact(1), valid_nonconvex_contact(2), valid_nonconvex_contact(3);
	material := valid_material();
	one := simulation.Nonconvex_One_Body_Properties{
		material.friction_coefficient,
		material.spring_settings,
		material.maximum_recovery_velocity,
	};
	two := simulation.Nonconvex_Two_Body_Properties{
		{0.5, 0.25, 0.75},
		material.friction_coefficient,
		material.spring_settings,
		material.maximum_recovery_velocity,
	};
	d0 := simulation.Contact_2_Nonconvex_One_Body{one, n0, n1};
	exercise_description(t, &registry, &d0);
	d1 := simulation.Contact_3_Nonconvex_One_Body{one, n0, n1, n2};
	exercise_description(t, &registry, &d1);
	d2 := simulation.Contact_4_Nonconvex_One_Body{one, n0, n1, n2, n3};
	exercise_description(t, &registry, &d2);
	d3 := simulation.Contact_2_Nonconvex{two, n0, n1};
	exercise_description(t, &registry, &d3);
	d4 := simulation.Contact_3_Nonconvex{two, n0, n1, n2};
	exercise_description(t, &registry, &d4);
	d5 := simulation.Contact_4_Nonconvex{two, n0, n1, n2, n3};
	exercise_description(t, &registry, &d5);
}

@(test)
warmstart_solve_impulses_access_masks_and_allocations_remain_stable :: proc(t: ^testing.T)
{
	registry := registry_fixture(t);
	for type_id in 0 ..< simulation.CONSTRAINT_TYPE_ID_CAPACITY
	{
		record := &registry.records[type_id];
		if record.registration == .Missing
		{
			continue;
		}
		for body_index in 0 ..< int(record.body_count)
		{
			testing.expect_value(
				t,
				record.initial_access[body_index],
				expected_constraint_access(type_id, body_index, .Warmstart)
			);
			testing.expect_value(
				t,
				record.solve_access[body_index],
				expected_constraint_access(type_id, body_index, .Solve)
			);
		}
	}
	c0, c1, c2, c3 := valid_contact(0), valid_contact(1), valid_contact(2), valid_contact(3);
	description := simulation.Contact_4{c0, c1, c2, c3, {0.5, 0.25, 0.75}, unit_y(), valid_material()};
	result: Kernel_Run_Result;
	record := kernel_initialize(t, &registry, &description, wide.PRODUCTION_LANE_COUNT, &result);
	mask := lane_mask(wide.PRODUCTION_LANE_COUNT);
	record.prestep_warmstart_solve(
		&result.prestep.bytes[0],
		&result.bodies,
		1.0 / 60.0,
		60,
		&result.impulses.bytes[0],
		mask,
		.Prestep
	);
	record.prestep_warmstart_solve(
		&result.prestep.bytes[0],
		&result.bodies,
		1.0 / 60.0,
		60,
		&result.impulses.bytes[0],
		mask,
		.Warmstart
	);
	before_eight := ([^]wide.F32x8)(&result.impulses.bytes[0])[2];
	for _ in 0 ..< 8
	{
		record.prestep_warmstart_solve(
			&result.prestep.bytes[0],
			&result.bodies,
			1.0 / 60.0,
			60,
			&result.impulses.bytes[0],
			mask,
			.Solve
		);
	}
	after_eight := ([^]wide.F32x8)(&result.impulses.bytes[0])[2];
	testing.expect(t, simd.extract(before_eight, 0) > 0);
	testing.expect(t, simd.extract(after_eight, 0) >= 0);
	tracker := (^mem.Tracking_Allocator)(context.allocator.data);
	before_allocations := tracker.total_allocation_count;
	for _ in 0 ..< 1024
	{
		record.prestep_warmstart_solve(
			&result.prestep.bytes[0],
			&result.bodies,
			1.0 / 60.0,
			60,
			&result.impulses.bytes[0],
			mask,
			.Solve
		);
	}
	testing.expect_value(t, tracker.total_allocation_count, before_allocations);
	verify_kernel_result(t, record, &result, wide.PRODUCTION_LANE_COUNT);
}
