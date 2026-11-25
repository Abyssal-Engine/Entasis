package solver_kernel_tests

import math "entasis:math"
import wide "entasis:internal/wide"
import core_math "core:math"
import "core:testing"
import simulation "entasis:internal/simulation"

// compare the physical J^T lambda with the original registered warmstart's
// velocity delta under each body's actual anisotropic inverse inertia. all
// masks, orientations, lever arms and original scalar impulse lanes are kept
reaction_exercise_description :: proc (
	t: ^testing.T, registry: ^simulation.Constraint_Type_Registry, description: ^$T,
)
{
	for lane_count in ([3]int{1, 5, 8})
	{
		source: Kernel_Run_Result;
		record: ^simulation.Constraint_Type_Record = kernel_initialize(t, registry, description, lane_count, &source);
		testing.expect_value(t, simulation.constraint_builtin_reaction_support(record.type_id), simulation.Reference_State.Present);
		for body in 0 ..< int(record.body_count)
		{
			source.bodies[body].inverse_inertia.yx = wide.F32x8(0.125);
			source.bodies[body].inverse_inertia.zx = wide.F32x8(-0.0625);
			source.bodies[body].inverse_inertia.zy = wide.F32x8(0.1);
			for lane in 0 ..< 8
			{
				wide.quaternion_wide_write_slot(&source.bodies[body].orientation, lane,
					math.quaternion_from_axis_angle({0, 0, 1}, 0.13*f32(body+lane+1)));
			}
		}
		physical: [4]simulation.Constraint_Kernel_Body_Wide = source.bodies;
		original: [4]simulation.Constraint_Kernel_Body_Wide = source.bodies;
		for index in 0 ..< int(record.body_count)
		{
			physical[index].linear_velocity = {};
			physical[index].angular_velocity = {};
			physical[index].inverse_mass = wide.F32x8(1);
			physical[index].inverse_inertia = {xx=wide.F32x8(1), yy=wide.F32x8(1), zz=wide.F32x8(1)};
		}
		saved_prestep: Kernel_Prestep_Storage = source.prestep;
		saved_impulses: Kernel_Impulse_Storage = source.impulses;
		mask: wide.I32x8 = lane_mask(lane_count);
		simulation.constraint_builtin_reaction_kernel(record.type_id, &source.prestep, &source.impulses, &physical, mask);
		record.prestep_warmstart_solve(&source.prestep, &original, 1.0/64, 64, &source.impulses, mask, .Warmstart);
		testing.expect_value(t, bytes_match(&saved_prestep, &source.prestep, int(record.prestep_bundle_size)), simulation.Reference_State.Present);
		testing.expect_value(t, bytes_match(&saved_impulses, &source.impulses, int(record.impulse_bundle_size)), simulation.Reference_State.Present);
		for body in 0 ..< int(record.body_count)
		{
			expected_linear: wide.Vector3_Wide = wide.vector3_wide_scale(physical[body].linear_velocity, source.bodies[body].inverse_mass);
			expected_angular: wide.Vector3_Wide = wide.symmetric3x3_wide_transform(physical[body].angular_velocity, source.bodies[body].inverse_inertia);
			actual_linear: wide.Vector3_Wide = wide.vector3_wide_subtract(original[body].linear_velocity, source.bodies[body].linear_velocity);
			actual_angular: wide.Vector3_Wide = wide.vector3_wide_subtract(original[body].angular_velocity, source.bodies[body].angular_velocity);
			for lane in 0 ..< 8
			{
				e_linear: math.Vector3 = wide.vector3_wide_read_slot(expected_linear, lane);
				e_angular: math.Vector3 = wide.vector3_wide_read_slot(expected_angular, lane);
				a_linear: math.Vector3 = wide.vector3_wide_read_slot(actual_linear, lane);
				a_angular: math.Vector3 = wide.vector3_wide_read_slot(actual_angular, lane);
				testing.expect(t, abs(e_linear.x-a_linear.x) < 0.00002 && abs(e_linear.y-a_linear.y) < 0.00002 && abs(e_linear.z-a_linear.z) < 0.00002);
				testing.expect(t, abs(e_angular.x-a_angular.x) < 0.00002 && abs(e_angular.y-a_angular.y) < 0.00002 && abs(e_angular.z-a_angular.z) < 0.00002);
				if lane >= lane_count
				{
					testing.expect_value(t, wide.vector3_wide_read_slot(physical[body].linear_velocity, lane), math.Vector3{});
					testing.expect_value(t, wide.vector3_wide_read_slot(physical[body].angular_velocity, lane), math.Vector3{});
				}
			}
		}
	}
}

@(test)
one_body_noncontact_reaction_matches_original_jacobians :: proc(t: ^testing.T)
{
	registry: simulation.Constraint_Type_Registry = registry_fixture(t);
	spring: simulation.Spring_Settings = valid_spring();
	servo: simulation.Servo_Settings = valid_servo();
	motor: simulation.Motor_Settings = valid_motor();
	q: math.Quaternion = math.quaternion_identity();
	d0: simulation.One_Body_Angular_Servo = simulation.One_Body_Angular_Servo{q, spring, servo};
	reaction_exercise_description(t, &registry, &d0);
	d1: simulation.One_Body_Angular_Motor = simulation.One_Body_Angular_Motor{{1, 2, 3}, motor};
	reaction_exercise_description(t, &registry, &d1);
	d2: simulation.One_Body_Linear_Servo = simulation.One_Body_Linear_Servo{{0.25, 0.5, 0.75}, {2, 1, -1}, spring, servo};
	reaction_exercise_description(t, &registry, &d2);
	d3: simulation.One_Body_Linear_Motor = simulation.One_Body_Linear_Motor{{0.25, 0.5, 0.75}, {1, -2, 3}, motor};
	reaction_exercise_description(t, &registry, &d3);
}

@(test)
two_body_noncontact_reaction_matches_original_jacobians :: proc(t: ^testing.T)
{
	registry: simulation.Constraint_Type_Registry = registry_fixture(t);
	spring: simulation.Spring_Settings = valid_spring();
	servo: simulation.Servo_Settings = valid_servo();
	motor: simulation.Motor_Settings = valid_motor();
	q: math.Quaternion = math.quaternion_identity();
	d00: simulation.Ball_Socket = simulation.Ball_Socket{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, spring};
	reaction_exercise_description(t, &registry, &d00);
	d01: simulation.Angular_Hinge = simulation.Angular_Hinge{unit_x(), unit_y(), spring};
	reaction_exercise_description(t, &registry, &d01);
	d02: simulation.Angular_Swivel_Hinge = simulation.Angular_Swivel_Hinge{unit_x(), unit_y(), spring};
	reaction_exercise_description(t, &registry, &d02);
	d03: simulation.Swing_Limit = simulation.Swing_Limit{unit_x(), unit_y(), -0.5, spring};
	reaction_exercise_description(t, &registry, &d03);
	d04: simulation.Twist_Servo = simulation.Twist_Servo{q, q, 0.5, spring, servo};
	reaction_exercise_description(t, &registry, &d04);
	d05: simulation.Twist_Limit = simulation.Twist_Limit{q, q, -1, 1, spring};
	reaction_exercise_description(t, &registry, &d05);
	d06: simulation.Twist_Motor = simulation.Twist_Motor{unit_x(), unit_y(), 2, motor};
	reaction_exercise_description(t, &registry, &d06);
	d07: simulation.Angular_Servo = simulation.Angular_Servo{q, spring, servo};
	reaction_exercise_description(t, &registry, &d07);
	d08: simulation.Angular_Motor = simulation.Angular_Motor{{1, 2, 3}, motor};
	reaction_exercise_description(t, &registry, &d08);
	d09: simulation.Weld = simulation.Weld{{0.1, 0.2, 0.3}, q, spring};
	reaction_exercise_description(t, &registry, &d09);
	d10: simulation.Distance_Servo = simulation.Distance_Servo{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, 2, servo, spring};
	reaction_exercise_description(t, &registry, &d10);
	d11: simulation.Distance_Limit = simulation.Distance_Limit{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, 0.5, 2, spring};
	reaction_exercise_description(t, &registry, &d11);
	d12: simulation.Center_Distance_Constraint = simulation.Center_Distance_Constraint{2, spring};
	reaction_exercise_description(t, &registry, &d12);
	d13: simulation.Point_On_Line_Servo = simulation.Point_On_Line_Servo{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, unit_x(), servo, spring};
	reaction_exercise_description(t, &registry, &d13);
	d14: simulation.Linear_Axis_Servo = simulation.Linear_Axis_Servo{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, unit_x(), 0.75, servo, spring};
	reaction_exercise_description(t, &registry, &d14);
	d15: simulation.Linear_Axis_Motor = simulation.Linear_Axis_Motor{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, unit_x(), 2, motor};
	reaction_exercise_description(t, &registry, &d15);
	d16: simulation.Linear_Axis_Limit = simulation.Linear_Axis_Limit{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, unit_x(), -0.5, 2, spring};
	reaction_exercise_description(t, &registry, &d16);
	d17: simulation.Angular_Axis_Motor = simulation.Angular_Axis_Motor{unit_x(), 2, motor};
	reaction_exercise_description(t, &registry, &d17);
	d18: simulation.Swivel_Hinge = simulation.Swivel_Hinge{{0.1, 0.2, 0.3}, unit_x(), {0.4, 0.5, 0.6}, unit_y(), spring};
	reaction_exercise_description(t, &registry, &d18);
	d19: simulation.Hinge = simulation.Hinge{{0.1, 0.2, 0.3}, unit_x(), {0.4, 0.5, 0.6}, unit_y(), spring};
	reaction_exercise_description(t, &registry, &d19);
	d20: simulation.Ball_Socket_Motor = simulation.Ball_Socket_Motor{{0.4, 0.5, 0.6}, {1, 2, 3}, motor};
	reaction_exercise_description(t, &registry, &d20);
	d21: simulation.Ball_Socket_Servo = simulation.Ball_Socket_Servo{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, spring, servo};
	reaction_exercise_description(t, &registry, &d21);
	d22: simulation.Angular_Axis_Gear_Motor = simulation.Angular_Axis_Gear_Motor{unit_x(), 2, motor};
	reaction_exercise_description(t, &registry, &d22);
	d23: simulation.Center_Distance_Limit = simulation.Center_Distance_Limit{0.5, 2, spring};
	reaction_exercise_description(t, &registry, &d23);
}

@(test)
three_and_four_body_noncontact_reaction_matches_original_jacobians :: proc(t: ^testing.T)
{
	registry: simulation.Constraint_Type_Registry = registry_fixture(t);
	area: simulation.Area_Constraint = simulation.Area_Constraint{2, valid_spring()};
	reaction_exercise_description(t, &registry, &area);
	volume: simulation.Volume_Constraint = simulation.Volume_Constraint{2, valid_spring()};
	reaction_exercise_description(t, &registry, &volume);
}

reaction_unit_bodies :: proc "contextless" () -> [4]simulation.Constraint_Kernel_Body_Wide
{
	result: [4]simulation.Constraint_Kernel_Body_Wide;
	for &body in result
	{
		body.orientation = wide.quaternion_wide_broadcast(math.quaternion_identity());
		body.inverse_mass = wide.F32x8(1);
		body.inverse_inertia = {xx=wide.F32x8(1), yy=wide.F32x8(1), zz=wide.F32x8(1)};
	}
	return result;
}

reaction_expect_vector :: proc(t: ^testing.T, actual, expected: math.Vector3, tolerance: f32 = 0.00005)
{
	if abs(actual.x-expected.x) >= tolerance || abs(actual.y-expected.y) >= tolerance || abs(actual.z-expected.z) >= tolerance
	{
		testing.expect_value(t, actual, expected);
	}
}

@(test)
reaction_analytic_off_center_and_rotated_anchors :: proc(t: ^testing.T)
{
	bodies: [4]simulation.Constraint_Kernel_Body_Wide = reaction_unit_bodies();
	bodies[0].orientation = wide.quaternion_wide_broadcast({z=0.7071067811865475, w=0.7071067811865475});
	prestep: simulation.One_Body_Linear_Motor_Prestep = {local_offset=wide.vector3_wide_broadcast({1, 0, 0})};
	impulse: wide.Vector3_Wide = wide.vector3_wide_broadcast({0, 0, 2});
	simulation.constraint_builtin_reaction_kernel(simulation.ONE_BODY_LINEAR_MOTOR_TYPE_ID, &prestep, &impulse, &bodies, lane_mask(1));
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[0].linear_velocity, 0), {0, 0, 2});
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[0].angular_velocity, 0), {2, 0, 0});
	bodies = reaction_unit_bodies();
	ball: simulation.Ball_Socket_Prestep = {local_offset_a=wide.vector3_wide_broadcast({1, 0, 0}), local_offset_b=wide.vector3_wide_broadcast({0, 1, 0})};
	impulse = wide.vector3_wide_broadcast({0, 2, 3});
	simulation.constraint_builtin_reaction_kernel(simulation.BALL_SOCKET_TYPE_ID, &ball, &impulse, &bodies, lane_mask(1));
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[0].linear_velocity, 0), {0, 2, 3});
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[1].linear_velocity, 0), {0, -2, -3});
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[0].angular_velocity, 0), {0, -3, 2});
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[1].angular_velocity, 0), {-3, 0, 0});
}

@(test)
reaction_area_volume_use_normalized_multibody_jacobians :: proc(t: ^testing.T)
{
	// avx rsqrt normalization intentionally retains the original approximate
	// Jacobian scaling. the independent exact formula uses its error bound
	bodies: [4]simulation.Constraint_Kernel_Body_Wide = reaction_unit_bodies();
	bodies[1].position = wide.vector3_wide_broadcast({2, 0, 0});
	bodies[2].position = wide.vector3_wide_broadcast({0, 3, 0});
	area: simulation.Area_Constraint_Prestep;
	impulse: wide.F32x8 = wide.F32x8(2);
	simulation.constraint_builtin_reaction_kernel(simulation.AREA_CONSTRAINT_TYPE_ID, &area, &impulse, &bodies, lane_mask(1));
	scale: f32 = f32(2/core_math.sqrt(26.0));
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[0].linear_velocity, 0), {-3*scale, -2*scale, 0}, 0.0005);
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[1].linear_velocity, 0), {3*scale, 0, 0}, 0.0005);
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[2].linear_velocity, 0), {0, 2*scale, 0}, 0.0005);
	bodies = reaction_unit_bodies();
	bodies[1].position = wide.vector3_wide_broadcast({2, 0, 0});
	bodies[2].position = wide.vector3_wide_broadcast({0, 3, 0});
	bodies[3].position = wide.vector3_wide_broadcast({0, 0, 4});
	volume: simulation.Volume_Constraint_Prestep;
	simulation.constraint_builtin_reaction_kernel(simulation.VOLUME_CONSTRAINT_TYPE_ID, &volume, &impulse, &bodies, lane_mask(1));
	scale = f32(2/core_math.sqrt(488.0));
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[0].linear_velocity, 0), {-12*scale, -8*scale, -6*scale}, 0.0005);
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[1].linear_velocity, 0), {12*scale, 0, 0}, 0.0005);
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[2].linear_velocity, 0), {0, 8*scale, 0}, 0.0005);
	reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[3].linear_velocity, 0), {0, 0, 6*scale}, 0.0005);
}

@(test)
reaction_axis_lock_all_selections_and_rotated_reference :: proc(t: ^testing.T)
{
	for axes in 1 ..< 64
	{
		bodies: [4]simulation.Constraint_Kernel_Body_Wide = reaction_unit_bodies();
		prestep: simulation.Body_Axis_Lock_Prestep;
		prestep.orientation = wide.quaternion_wide_broadcast({z=0.7071067811865475, w=0.7071067811865475});
		impulses: simulation.Body_Axis_Lock_Impulses;
		expected_linear, expected_angular: math.Vector3;
		for axis in 0 ..< 3
		{
			value: f32 = f32(axis+1);
			if axes & (1<<u32(axis)) != 0
			{
				prestep.linear[axis] = wide.F32x8(1);
				switch axis
				{
					case 0:
					expected_linear.x=value;
					case 1:
					expected_linear.y=value;
					case 2:
					expected_linear.z=value;
				}
			}
			if axes & (1<<u32(axis+3)) != 0
			{
				prestep.angular[axis] = wide.F32x8(1);
				switch axis
				{
					case 0:
					expected_angular.y=value;
					case 1:
					expected_angular.x=-value;
					case 2:
					expected_angular.z=value;
				}
			}
			impulses.linear[axis] = wide.F32x8(value);
			impulses.angular[axis] = wide.F32x8(value);
		}
		simulation.constraint_builtin_reaction_kernel(simulation.BODY_AXIS_LOCK_TYPE_ID, &prestep, &impulses, &bodies, lane_mask(5));
		for lane in 0 ..< 8
		{
			linear, angular: math.Vector3 = expected_linear, expected_angular;
			if lane>=5
			{
				linear={};
				angular={};
			}
			reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[0].linear_velocity, lane), linear);
			reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[0].angular_velocity, lane), angular);
		}
	}
}
