package solver_kernel_tests

import math "entasis:math"
import wide "entasis:internal/wide"
import core_math "core:math"
import "core:simd"
import "core:testing"
import simulation "entasis:internal/simulation"

KERNEL_PRESTEP_STORAGE_BYTES :: 2048;

KERNEL_IMPULSE_STORAGE_BYTES :: 512;

Kernel_Prestep_Storage :: struct #align(32)
{
	bytes: [KERNEL_PRESTEP_STORAGE_BYTES]u8,
}

Kernel_Impulse_Storage :: struct #align(32)
{
	bytes: [KERNEL_IMPULSE_STORAGE_BYTES]u8,
}

Kernel_Run_Result :: struct
{
	prestep:           Kernel_Prestep_Storage,
	warmstarted_impulses: Kernel_Impulse_Storage,
	impulses:          Kernel_Impulse_Storage,
	warmstarted_bodies: [4]simulation.Constraint_Kernel_Body_Wide,
	bodies:            [4]simulation.Constraint_Kernel_Body_Wide,
}

Kernel_Source_Oracle :: struct
{
	source:             string,
	root_first_line:    i32,
	root_last_line:     i32,
	prestep:           [3]f32,
	warmstart_velocity: [3]f32,
	solve_velocity:    [3]f32,
	solve_impulse:     [3]f32,
}

// expected values were calculated from the corresponding BEPUphysics2 kernel formulas.
// keep them independent from the Odin implementation under test
KERNEL_SOURCE_ORACLES := [simulation.CONSTRAINT_TYPE_ID_CAPACITY]Kernel_Source_Oracle{
	{
		"BepuPhysics/Constraints/Contact/ContactConvexTypes.cs:Contact1OneBodyFunctions",
		292,
		333,
		{173.149994, 173.149994, 173.149994},
		{0.246812493, 0.60362494, 0.960437477},
		{0.482626736, 0.708396554, 0.934166491},
		{0.381209671, 0.40096572, 0.420721799},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactConvexTypes.cs:Contact2OneBodyFunctions",
		441,
		488,
		{254.25, 254.25, 254.25},
		{0.307593763, 0.72518754, 1.14278126},
		{1.55631685, 1.652518604, 1.874966568},
		{1.3176235, 1.214556629, 1.212486718},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactConvexTypes.cs:Contact3OneBodyFunctions",
		602,
		653,
		{345, 345, 345},
		{0.394375026, 0.898750007, 1.40312493},
		{2.93974972, 3.041505873, 3.143262558},
		{2.50446749, 2.367880696, 2.231294287},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactConvexTypes.cs:Contact4OneBodyFunctions",
		773,
		828,
		{449.799988, 449.799988, 449.799988},
		{0.513156295, 1.13631248, 1.75946867},
		{4.37176991, 4.46572399, 4.559677345},
		{3.72214031, 3.54941845, 3.376696850},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactConvexTypes.cs:Contact1Functions",
		941,
		984,
		{238.5, 238.5, 238.5},
		{0.952074885, 1.66414976, 2.37622476},
		{0.281458706, 1.08610773, 1.92115951},
		{0.210232943, 0.194573283, 0.178990424},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactConvexTypes.cs:Contact2Functions",
		1103,
		1152,
		{325.600006, 325.600006, 325.600006},
		{0.854325056, 1.46864986, 2.08297539},
		{-0.639803648, 0.167347491, 0.974499345},
		{0.688773155, 0.665949583, 0.64312607},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactConvexTypes.cs:Contact3Functions",
		1277,
		1330,
		{422.350006, 422.350006, 422.350006},
		{0.725624919, 1.21124959, 1.6968751},
		{-1.87524211, -1.05720377, -0.239165902},
		{1.41645098, 1.38303554, 1.34962022},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactConvexTypes.cs:Contact4Functions",
		1461,
		1518,
		{533.150024, 533.150024, 533.150024},
		{0.561025083, 0.882049799, 1.20307505},
		{-3.21430159, -2.3720293, -1.52975702},
		{2.27233434, 2.22450089, 2.17666745},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactNonconvexCommon.cs:ContactNonconvexOneBodyFunctions<Contact2NonconvexOneBodyPrestepData,Contact2NonconvexAccumulatedImpulses>",
		171,
		242,
		{84.3499985, 84.3499985, 84.3499985},
		{0.246687487, 0.603374958, 0.960062444},
		{0.645713151, 0.897336483, 1.14896059},
		{1.66938114, 1.73692322, 1.80446565},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactNonconvexCommon.cs:ContactNonconvexOneBodyFunctions<Contact3NonconvexOneBodyPrestepData,Contact3NonconvexAccumulatedImpulses>",
		171,
		242,
		{140.799988, 140.799988, 140.799988},
		{0.386062503, 0.88212502, 1.37818742},
		{0.27999258, 0.512960672, 0.752284408},
		{3.7512126, 3.98171329, 4.17182064},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactNonconvexCommon.cs:ContactNonconvexOneBodyFunctions<Contact4NonconvexOneBodyPrestepData,Contact4NonconvexAccumulatedImpulses>",
		171,
		242,
		{229.100006, 229.100006, 229.100006},
		{0.666437507, 1.44287491, 2.21931219},
		{2.48896837, 2.61161947, 2.71281743},
		{9.53945255, 9.45845795, 9.32607841},
	},
	{}, {}, {}, {},
	{
		"BepuPhysics/Constraints/Contact/ContactNonconvexCommon.cs:ContactNonconvexTwoBodyFunctions<Contact2NonconvexPrestepData,Contact2NonconvexAccumulatedImpulses>",
		243,
		300,
		{103.949989, 103.949989, 103.949989},
		{1.04537487, 1.85074997, 2.65612507},
		{0.543745279, 1.37459791, 2.19565916},
		{0.754507422, 0.697908282, 0.637392879},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactNonconvexCommon.cs:ContactNonconvexTwoBodyFunctions<Contact3NonconvexPrestepData,Contact3NonconvexAccumulatedImpulses>",
		243,
		300,
		{168.049988, 168.049988, 168.049988},
		{0.678337514, 1.1166749, 1.55501258},
		{-0.75489974, 0.212281525, 1.16504669},
		{2.05742741, 2.23733759, 2.24634314},
	},
	{
		"BepuPhysics/Constraints/Contact/ContactNonconvexCommon.cs:ContactNonconvexTwoBodyFunctions<Contact4NonconvexPrestepData,Contact4NonconvexAccumulatedImpulses>",
		243,
		300,
		{265.649994, 265.649994, 265.649994},
		{0.498193622, 0.756387353, 1.01458073},
		{-1.75503063, -0.709426284, 0.338141561},
		{5.85731125, 5.73361588, 5.60117197},
	},
	{}, {}, {}, {},
	{
		"BepuPhysics/Constraints/BallSocket.cs:BallSocketFunctions",
		66,
		96,
		{108.599998, 108.599998, 108.599998},
		{0.967124939, 1.69424999, 2.42137504},
		{-15.638052, -14.8413401, -14.0446215},
		{4.59881449, 4.6065526, 4.61429024},
	},
	{
		"BepuPhysics/Constraints/AngularHinge.cs:AngularHingeFunctions",
		71,
		224,
		{105.5, 105.5, 105.5},
		{1.09949994, 1.95899999, 2.81850004},
		{-8.4217186, -7.59171486, -6.76171589},
		{-1.86112094, -1.86112082, -1.86112082},
	},
	{
		"BepuPhysics/Constraints/AngularSwivelHinge.cs:AngularSwivelHingeFunctions",
		71,
		149,
		{105.5, 105.5, 105.5},
		{1.04449987, 1.84899998, 2.65349984},
		{1.05772293, 1.88772297, 2.71772289},
		{0.00120363128, 0.00120363105, 0.00120363105},
	},
	{
		"BepuPhysics/Constraints/SwingLimit.cs:SwingLimitFunctions",
		92,
		170,
		{116, 116, 116},
		{1.04449987, 1.84899998, 2.65349984},
		{1.06999993, 1.89999986, 2.73000002},
		{0, 0, 0},
	},
	{
		"BepuPhysics/Constraints/TwistServo.cs:TwistServoFunctions",
		86,
		223,
		{14464.5, 14464.5, 14464.5},
		{1.04449987, 1.84899998, 2.65349984},
		{4.07512283, 4.90512276, 5.73512268},
		{-0.294619828, -0.294619858, -0.294619828},
	},
	{
		"BepuPhysics/Constraints/TwistLimit.cs:TwistLimitFunctions",
		86,
		138,
		{168.5, 168.5, 168.5},
		{1.04449987, 1.84899998, 2.65349984},
		{1.06999993, 1.89999986, 2.73000002},
		{0, 0, 0},
	},
	{
		"BepuPhysics/Constraints/TwistMotor.cs:TwistMotorFunctions",
		77,
		127,
		{6200, 6200, 6200},
		{1.04242289, 1.84484577, 2.6472683},
		{-1.13362038, -0.303620696, 0.526379526},
		{0.199768573, 0.199768573, 0.199768573},
	},
	{
		"BepuPhysics/Constraints/AngularServo.cs:AngularServoFunctions",
		69,
		139,
		{9254.5, 9254.5, 9254.5},
		{0.932999969, 1.62599981, 2.31900024},
		{1.09088969, 1.9208895, 2.75088978},
		{-0.00112721371, -0.0011272179, -0.00112721743},
	},
	{
		"BepuPhysics/Constraints/AngularMotor.cs:AngularMotorFunctions",
		61,
		95,
		{3114, 3114, 3114},
		{0.932999969, 1.62599981, 2.31900024},
		{-3.62897778, -2.79897833, -1.96897817},
		{1.16984439, 1.16984439, 1.16984439},
	},
	{
		"BepuPhysics/Constraints/Weld.cs:WeldFunctions",
		83,
		221,
		{121.900002, 121.900002, 121.900002},
		{0.677124977, 1.11424983, 1.55137503},
		{-7.19396925, -6.39423656, -5.59449959},
		{5.25963593, 5.28021908, 5.30080223},
	},
	{
		"BepuPhysics/Constraints/VolumeConstraint.cs:VolumeConstraintFunctions",
		76,
		187,
		{31.5, 31.5, 31.5},
		{7.84374714, 10.727354, 13.6108303},
		{6.00354767, 8.83689117, 11.6706324},
		{-0.191226184, -0.194607809, -0.197940335},
	},
	{
		"BepuPhysics/Constraints/DistanceServo.cs:DistanceServoFunctions",
		107,
		227,
		{10383.0996, 10383.0996, 10383.0996},
		{1.04191828, 1.84381557, 2.64569283},
		{3.08578134, 3.88803577, 4.69013786},
		{-0.179456547, -0.176920995, -0.174374864},
	},
	{
		"BepuPhysics/Constraints/DistanceLimit.cs:DistanceLimitFunctions",
		103,
		182,
		{156.100006, 156.100006, 156.100006},
		{1.04191828, 1.84381557, 2.64569283},
		{1.07000005, 1.89999986, 2.73000002},
		{0, 0, 0},
	},
	{
		"BepuPhysics/Constraints/CenterDistanceConstraint.cs:CenterDistanceConstraintFunctions",
		69,
		134,
		{31.5, 31.5, 31.5},
		{1.04348087, 1.84693575, 2.65039086},
		{7.73448563, 8.53844547, 9.34220791},
		{-0.628073454, -0.625511348, -0.622937918},
	},
	{
		"BepuPhysics/Constraints/AreaConstraint.cs:AreaConstraintFunctions",
		76,
		198,
		{31.5, 31.5, 31.5},
		{3.42190719, 5.13362312, 6.84514046},
		{6.37024498, 7.99686575, 9.62456512},
		{0.438451231, 0.430785269, 0.423244238},
	},
	{
		"BepuPhysics/Constraints/PointOnLineServo.cs:PointOnLineServoFunctions",
		82,
		194,
		{12455.0996, 12455.0996, 12455.0996},
		{1.15085006, 2.06170011, 2.97254992},
		{-0.96342802, -0.148582697, 0.666263938},
		{-0.103468418, -0.105045587, -0.106622726},
	},
	{
		"BepuPhysics/Constraints/LinearAxisServo.cs:LinearAxisServoFunctions",
		89,
		249,
		{13502.0996, 13502.0996, 13502.0996},
		{1.04013121, 1.84003758, 2.63971877},
		{-0.886288881, -0.060213089, 0.76581955},
		{0.163740411, 0.163453251, 0.163171798},
	},
	{
		"BepuPhysics/Constraints/LinearAxisMotor.cs:LinearAxisMotorFunctions",
		82,
		111,
		{8526.09961, 8526.09961, 8526.09961},
		{1.04013121, 1.84003758, 2.63971877},
		{1.96110821, 2.78942466, 3.61765337},
		{-0.0745853186, -0.0741650388, -0.0737406909},
	},
	{
		"BepuPhysics/Constraints/LinearAxisLimit.cs:LinearAxisLimitFunctions",
		90,
		152,
		{202.600006, 202.600006, 202.600006},
		{1.04013121, 1.84003758, 2.63971877},
		{1.06999993, 1.89999986, 2.73000002},
		{0, 0, 0},
	},
	{
		"BepuPhysics/Constraints/AngularAxisMotor.cs:AngularAxisMotorFunctions",
		69,
		107,
		{3879, 3879, 3879},
		{1.05250001, 1.86499977, 2.67750001},
		{-0.48555544, 0.344443858, 1.17444396},
		{0.222222224, 0.222222224, 0.222222224},
	},
	{
		"BepuPhysics/Constraints/OneBodyAngularServo.cs:OneBodyAngularServoFunctions",
		69,
		110,
		{9254.5, 9254.5, 9254.5},
		{0.263750017, 0.637499988, 1.01125002},
		{0.141318709, 0.352837324, 0.564355969},
		{-0.00746251969, -0.0248750579, -0.042287603},
	},
	{
		"BepuPhysics/Constraints/OneBodyAngularMotor.cs:OneBodyAngularMotorFunctions",
		61,
		94,
		{3114, 3114, 3114},
		{0.263750017, 0.637499988, 1.01125002},
		{7.76095295, 7.97476244, 8.18857193},
		{2.42142868, 2.40476179, 2.38809538},
	},
	{
		"BepuPhysics/Constraints/OneBodyLinearServo.cs:OneBodyLinearServoFunctions",
		77,
		147,
		{11340, 11340, 11340},
		{0.189999998, 0.49000001, 0.789999962},
		{-5.30190182, -5.07235813, -4.84281349},
		{-4.61013794, -4.64091587, -4.67169523},
	},
	{
		"BepuPhysics/Constraints/OneBodyLinearMotor.cs:OneBodyLinearMotorFunctions",
		67,
		101,
		{5425.5, 5425.5, 5425.5},
		{0.189999998, 0.49000001, 0.789999962},
		{1.93181574, 2.1818614, 2.43190718},
		{1.40476155, 1.39285696, 1.38095224},
	},
	{
		"BepuPhysics/Constraints/SwivelHinge.cs:SwivelHingeFunctions",
		83,
		215,
		{212.100006, 212.100006, 212.100006},
		{0.865124941, 1.49025011, 2.11537504},
		{-16.9646683, -16.159132, -15.3535957},
		{5.10100985, 5.10540915, 5.10980892},
	},
	{
		"BepuPhysics/Constraints/Hinge.cs:HingeFunctions",
		89,
		223,
		{212.100006, 212.100006, 212.100006},
		{1.00862503, 1.77725005, 2.54587483},
		{-24.9738274, -24.1668205, -23.3598118},
		{-4.69907808, -4.68813038, -4.67718315},
	},
	{}, {}, {}, {},
	{
		"BepuPhysics/Constraints/BallSocketMotor.cs:BallSocketMotorFunctions",
		68,
		98,
		{5445.2002, 5445.2002, 5445.2002},
		{0.970156193, 1.7003876, 2.43069386},
		{5.16416025, 5.97938156, 6.79455376},
		{-1.21213031, -1.2089721, -1.20579994},
	},
	{
		"BepuPhysics/Constraints/BallSocketServo.cs:BallSocketServoFunctions",
		75,
		108,
		{11338.5996, 11338.5996, 11338.5996},
		{0.967124939, 1.69424999, 2.42137504},
		{-15.6380558, -14.8413401, -14.0446205},
		{4.59881496, 4.6065526, 4.61429071},
	},
	{
		"BepuPhysics/Constraints/AngularAxisGearMotor.cs:AngularAxisGearMotorFunctions; Entasis incremental-impulse correction",
		70,
		115,
		{3879, 3879, 3879},
		{1.0625, 1.88499975, 2.70749998},
		{1.07, 1.9, 2.73},
		{0, 0, 0},
	},
	{
		"BepuPhysics/Constraints/CenterDistanceLimit.cs:CenterDistanceLimitFunctions",
		78,
		133,
		{48, 48, 48},
		{1.04347253, 1.84693575, 2.65039086},
		{1.07000005, 1.89999986, 2.73000002},
		{0, 0, 0},
	},
	{}, {}, {}, {}, {}, {}, {}, {},
};

valid_spring :: proc() -> simulation.Spring_Settings
{
	return {angular_frequency=12.5, twice_damping_ratio=1.5};
}

valid_servo :: proc() -> simulation.Servo_Settings
{
	return {maximum_speed=25, base_speed=0.5, maximum_force=1000};
}

valid_motor :: proc() -> simulation.Motor_Settings
{
	return {maximum_force=750, damping=20};
}

unit_x :: proc() -> math.Vector3
{
	return {1, 0, 0};
}

unit_y :: proc() -> math.Vector3
{
	return {0, 1, 0};
}

unit_z :: proc() -> math.Vector3
{
	return {0, 0, 1};
}

valid_material :: proc() -> simulation.Contact_Material_Properties
{
	return {friction_coefficient=0.7, spring_settings=valid_spring(), maximum_recovery_velocity=3};
}

valid_contact :: proc(index: int) -> simulation.Constraint_Contact_Data
{
	return {
		offset_a={0.2 * f32(index + 1), 0.1 * f32(index), 0.15 * f32(index + 1)},
		penetration_depth=0.1 * f32(index + 1),
	};
}

valid_nonconvex_contact :: proc(index: int) -> simulation.Nonconvex_Constraint_Contact_Data
{
	normals := [4]math.Vector3{unit_y(), unit_x(), unit_z(), unit_y()};
	return {
		offset_a={0.2 * f32(index + 1), 0.1 * f32(index), 0.15 * f32(index + 1)},
		normal=normals[index],
		penetration_depth=0.1 * f32(index + 1),
	};
}

lane_mask :: proc "contextless" (lane_count: int) -> wide.I32x8
{
	result := wide.I32x8(0);
	for lane in 0 ..< lane_count
	{
		result = simd.replace(result, lane, -1);
	}
	return result;
}

kernel_bodies :: proc "contextless" () -> [4]simulation.Constraint_Kernel_Body_Wide
{
	bodies: [4]simulation.Constraint_Kernel_Body_Wide;
	base_positions := [4]math.Vector3{{0, 0, 0}, {1, 0.75, 0.25}, {0.25, 1.5, 0.5}, {0.5, 0.25, 2}};
	for body_index in 0 ..< 4
	{
		bodies[body_index].inverse_mass = wide.F32x8(1 + 0.1 * f32(body_index));
		bodies[body_index].inverse_inertia.xx = wide.F32x8(1 + 0.1 * f32(body_index));
		bodies[body_index].inverse_inertia.yy = wide.F32x8(1.25 + 0.1 * f32(body_index));
		bodies[body_index].inverse_inertia.zz = wide.F32x8(1.5 + 0.1 * f32(body_index));
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			position := base_positions[body_index];
			position.x += 0.01 * f32(lane);
			position.y += 0.005 * f32(lane * body_index);
			wide.vector3_wide_write_slot(&bodies[body_index].position, lane, position);
			wide.quaternion_wide_write_slot(&bodies[body_index].orientation, lane, math.quaternion_identity());
			wide.vector3_wide_write_slot(&bodies[body_index].linear_velocity, lane, {
					0.05 * f32(body_index + 1), -0.02 * f32(lane + 1), 0.03 * f32(body_index + lane + 1),
			});
			wide.vector3_wide_write_slot(&bodies[body_index].angular_velocity, lane, {
					-0.04 * f32(body_index + 1), 0.025 * f32(lane + 1), 0.015 * f32(body_index + lane + 1),
			});
		}
	}
	return bodies;
}

bytes_match :: proc "contextless" (a, b: rawptr, count: int) -> simulation.Reference_State
{
	left := ([^]u8)(a);
	right := ([^]u8)(b);
	for index in 0 ..< count
	{
		if left[index] != right[index]
		{
			return .Missing;
		}
	}
	return .Present;
}

f32_is_finite :: proc "contextless" (value: f32) -> simulation.Reference_State
{
	if transmute(u32)value & 0x7f80_0000 != 0x7f80_0000
	{
		return .Present;
	}
	return .Missing;
}

body_velocity_is_finite :: proc "contextless" (
	body: ^simulation.Constraint_Kernel_Body_Wide, lane: int,
) -> simulation.Reference_State
{
	linear := wide.vector3_wide_read_slot(body.linear_velocity, lane);
	angular := wide.vector3_wide_read_slot(body.angular_velocity, lane);
	if f32_is_finite(linear.x) == .Present &&
	f32_is_finite(linear.y) == .Present &&
	f32_is_finite(linear.z) == .Present &&
	f32_is_finite(angular.x) == .Present &&
	f32_is_finite(angular.y) == .Present &&
	f32_is_finite(angular.z) == .Present
	{
		return .Present;
	}
	return .Missing;
}

kernel_initialize :: proc(
	t: ^testing.T, registry: ^simulation.Constraint_Type_Registry, description: ^$T, lane_count: int,
	result: ^Kernel_Run_Result,
) -> ^simulation.Constraint_Type_Record
{
	type_id := simulation.constraint_description_type_id(T);
	record, status := simulation.constraint_type_registry_lookup(registry, type_id);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, record.description_size, i32(size_of(T)));
	testing.expect(t, int(record.prestep_bundle_size) <= KERNEL_PRESTEP_STORAGE_BYTES);
	testing.expect(t, int(record.impulse_bundle_size) <= KERNEL_IMPULSE_STORAGE_BYTES);
	result^ = {};
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		record.apply_description(
			description, &result.prestep.bytes[0], int(type_id), size_of(T), int(record.prestep_bundle_size), lane,
		);
		readback: T;
		testing.expect_value(t, record.build_description(
				&result.prestep.bytes[0], &readback, int(type_id), size_of(T), int(record.prestep_bundle_size), lane,
			), simulation.Physics_Status.Ok);
		testing.expect_value(t, bytes_match(description, &readback, size_of(T)), simulation.Reference_State.Present);
	}
	impulse_fields := int(record.impulse_bundle_size) / size_of(wide.F32x8);
	impulse_vectors := ([^]wide.F32x8)(&result.impulses.bytes[0]);
	for field in 0 ..< impulse_fields
	{
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			impulse_vectors[field] = simd.replace(impulse_vectors[field], lane, 0.0025 * f32((field + 1) * (lane + 1)));
		}
	}
	result.bodies = kernel_bodies();
	return record;
}

kernel_run :: proc(
	t: ^testing.T, registry: ^simulation.Constraint_Type_Registry, description: ^$T, lane_count: int,
) -> Kernel_Run_Result
{
	result: Kernel_Run_Result;
	record := kernel_initialize(t, registry, description, lane_count, &result);
	mask := lane_mask(lane_count);
	record.prestep_warmstart_solve(
		&result.prestep.bytes[0],
		&result.bodies,
		1.0 / 64.0,
		64,
		&result.impulses.bytes[0],
		mask,
		.Prestep
	);
	record.prestep_warmstart_solve(
		&result.prestep.bytes[0],
		&result.bodies,
		1.0 / 64.0,
		64,
		&result.impulses.bytes[0],
		mask,
		.Warmstart
	);
	result.warmstarted_bodies = result.bodies;
	result.warmstarted_impulses = result.impulses;
	record.prestep_warmstart_solve(
		&result.prestep.bytes[0],
		&result.bodies,
		1.0 / 64.0,
		64,
		&result.impulses.bytes[0],
		mask,
		.Solve
	);
	return result;
}

kernel_results_match :: proc "contextless" (
	a, b: ^Kernel_Run_Result, record: ^simulation.Constraint_Type_Record,
) -> simulation.Reference_State
{
	if bytes_match(&a.prestep.bytes[0], &b.prestep.bytes[0], int(record.prestep_bundle_size)) == .Missing
	{
		return .Missing;
	}
	if bytes_match(&a.impulses.bytes[0], &b.impulses.bytes[0], int(record.impulse_bundle_size)) == .Missing
	{
		return .Missing;
	}
	if bytes_match(&a.warmstarted_bodies, &b.warmstarted_bodies, size_of(a.warmstarted_bodies)) == .Missing
	{
		return .Missing;
	}
	return bytes_match(&a.bodies, &b.bodies, size_of(a.bodies));
}

numeric_bundle_signature :: proc "contextless" (data: rawptr, size, lane: int) -> f32
{
	vectors := ([^]wide.F32x8)(data);
	result: f32;
	for field in 0 ..< size / size_of(wide.F32x8)
	{
		result += simd.extract(vectors[field], lane) * f32(field + 1);
	}
	return result;
}

velocity_signature :: proc "contextless" (bodies: ^[4]simulation.Constraint_Kernel_Body_Wide, body_count, lane: int) -> f32
{
	result: f32;
	weight: f32 = 1;
	for body_index in 0 ..< body_count
	{
		linear := wide.vector3_wide_read_slot(bodies[body_index].linear_velocity, lane);
		angular := wide.vector3_wide_read_slot(bodies[body_index].angular_velocity, lane);
		values := [6]f32{linear.x, linear.y, linear.z, angular.x, angular.y, angular.z};
		for value in values
		{
			result += value * weight;
			weight += 1;
		}
	}
	return result;
}

source_oracle_tolerance :: proc "contextless" (type_id: i32, expected, absolute_tolerance: f32) -> f32
{
	switch type_id
	{
		case simulation.VOLUME_CONSTRAINT_TYPE_ID,
		simulation.CENTER_DISTANCE_CONSTRAINT_TYPE_ID,
		simulation.AREA_CONSTRAINT_TYPE_ID,
		simulation.CENTER_DISTANCE_LIMIT_TYPE_ID:
		// these kernels retain the approximate reciprocal operations used by the reference formulas.
		// hardware approximation results may vary slightly across CPU and compiler targets
		return max(absolute_tolerance, core_math.abs(expected) * 0.0005);
	}
	return absolute_tolerance;
}

expect_source_value :: proc(
	t: ^testing.T, type_id: i32, lane: int, oracle: ^Kernel_Source_Oracle,
	operation: string, actual, expected, absolute_tolerance: f32,
)
{
	tolerance := source_oracle_tolerance(type_id, expected, absolute_tolerance);
	testing.expectf(
		t, core_math.abs(actual - expected) <= tolerance,
		"type %d lane %d %s signature from %s:%d-%d expected %.9g, got %.9g (tolerance %.9g)",
		type_id, lane, operation, oracle.source, oracle.root_first_line, oracle.root_last_line,
		expected, actual, tolerance,
	);
}

verify_source_oracle :: proc(
	t: ^testing.T, type_id: i32, record: ^simulation.Constraint_Type_Record, result: ^Kernel_Run_Result,
)
{
	oracle := &KERNEL_SOURCE_ORACLES[type_id];
	testing.expectf(t, len(oracle.source) > 0, "type %d must name its reference function", type_id);
	testing.expectf(
		t, oracle.root_first_line > 0 && oracle.root_last_line >= oracle.root_first_line,
		"type %d must provide an ordered reference span", type_id,
	);
	for lane in 0 ..< 3
	{
		prestep_size: int = int(record.prestep_bundle_size);
		when simulation.PRECISION_MODE == .Double_Coordinates
		{
			if type_id == simulation.ONE_BODY_LINEAR_SERVO_TYPE_ID
			{
				// appended target words carry opaque f64 bits, the source oracle covers the float prefix
				prestep_size = size_of(simulation.One_Body_Linear_Servo_Prestep);
			}
		}
		prestep := numeric_bundle_signature(&result.prestep.bytes[0], prestep_size, lane);
		warmstart := velocity_signature(&result.warmstarted_bodies, int(record.body_count), lane);
		solve := velocity_signature(&result.bodies, int(record.body_count), lane);
		impulse := numeric_bundle_signature(&result.impulses.bytes[0], int(record.impulse_bundle_size), lane);
		expect_source_value(t, type_id, lane, oracle, "prestep", prestep, oracle.prestep[lane], 0.02);
		expect_source_value(
			t,
			type_id,
			lane,
			oracle,
			"warmstart velocity",
			warmstart,
			oracle.warmstart_velocity[lane],
			0.0002
		);
		if type_id >= simulation.CONTACT_2_ONE_BODY_TYPE_ID && type_id <= simulation.CONTACT_4_TYPE_ID && type_id != simulation.CONTACT_1_TYPE_ID
		{
			// coupled normal solves use the independent complementarity and body-wrench oracles
			contact_normal_result_matches_body_wrench(t, record, result, lane);
		}
		else
		{
			expect_source_value(t, type_id, lane, oracle, "solve velocity", solve, oracle.solve_velocity[lane], 0.0002);
			expect_source_value(t, type_id, lane, oracle, "solve impulse", impulse, oracle.solve_impulse[lane], 0.0002);
		}
	}
}

velocity_changed :: proc "contextless" (
	before, after: ^[4]simulation.Constraint_Kernel_Body_Wide, body_count, lane: int,
) -> simulation.Reference_State
{
	for body_index in 0 ..< body_count
	{
		if wide.vector3_wide_read_slot(
			before[body_index].linear_velocity,
			lane
		) != wide.vector3_wide_read_slot(after[body_index].linear_velocity, lane) ||
		wide.vector3_wide_read_slot(
			before[body_index].angular_velocity,
			lane
		) != wide.vector3_wide_read_slot(after[body_index].angular_velocity, lane)
		{
			return .Present;
		}
	}
	return .Missing;
}

verify_kernel_result :: proc(
	t: ^testing.T, record: ^simulation.Constraint_Type_Record, result: ^Kernel_Run_Result, lane_count: int,
)
{
	baseline := kernel_bodies();
	impulse_vectors := ([^]wide.F32x8)(&result.impulses.bytes[0]);
	warmstarted_impulse_vectors := ([^]wide.F32x8)(&result.warmstarted_impulses.bytes[0]);
	impulse_fields := int(record.impulse_bundle_size) / size_of(wide.F32x8);
	for field in 0 ..< impulse_fields
	{
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			value := simd.extract(impulse_vectors[field], lane);
			testing.expect_value(t, f32_is_finite(value), simulation.Reference_State.Present);
			if lane >= lane_count
			{
				testing.expect_value(t, value, f32(0));
			}
		}
	}
	for lane in 0 ..< lane_count
	{
		testing.expect_value(
			t,
			velocity_changed(&baseline, &result.warmstarted_bodies, int(record.body_count), lane),
			simulation.Reference_State.Present
		);
		solve_changed := velocity_changed(&result.warmstarted_bodies, &result.bodies, int(record.body_count), lane);
		for field in 0 ..< impulse_fields
		{
			if simd.extract(warmstarted_impulse_vectors[field], lane) != simd.extract(impulse_vectors[field], lane)
			{
				solve_changed = .Present;
				break;
			}
		}
		testing.expectf(
			t, solve_changed == .Present,
			"type %d lane %d solve must produce an observable velocity or impulse result", record.type_id, lane,
		);
		for body_index in 0 ..< int(record.body_count)
		{
			testing.expect_value(
				t,
				body_velocity_is_finite(&result.warmstarted_bodies[body_index], lane),
				simulation.Reference_State.Present
			);
			testing.expect_value(
				t,
				body_velocity_is_finite(&result.bodies[body_index], lane),
				simulation.Reference_State.Present
			);
		}
	}
	for lane in lane_count ..< wide.PRODUCTION_LANE_COUNT
	{
		for body_index in 0 ..< int(record.body_count)
		{
			testing.expect_value(
				t,
				wide.vector3_wide_read_slot(result.bodies[body_index].linear_velocity, lane),
				wide.vector3_wide_read_slot(baseline[body_index].linear_velocity, lane)
			);
			testing.expect_value(
				t,
				wide.vector3_wide_read_slot(result.bodies[body_index].angular_velocity, lane),
				wide.vector3_wide_read_slot(baseline[body_index].angular_velocity, lane)
			);
		}
	}
}

exercise_description :: proc(t: ^testing.T, registry: ^simulation.Constraint_Type_Registry, description: ^$T)
{
	type_id := simulation.constraint_description_type_id(T);
	record, status := simulation.constraint_type_registry_lookup(registry, type_id);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	full0 := kernel_run(t, registry, description, wide.PRODUCTION_LANE_COUNT);
	verify_source_oracle(t, type_id, record, &full0);
	full1 := kernel_run(t, registry, description, wide.PRODUCTION_LANE_COUNT);
	testing.expect_value(t, kernel_results_match(&full0, &full1, record), simulation.Reference_State.Present);
	verify_kernel_result(t, record, &full0, wide.PRODUCTION_LANE_COUNT);
	tail0 := kernel_run(t, registry, description, 3);
	verify_source_oracle(t, type_id, record, &tail0);
	tail1 := kernel_run(t, registry, description, 3);
	testing.expect_value(t, kernel_results_match(&tail0, &tail1, record), simulation.Reference_State.Present);
	verify_kernel_result(t, record, &tail0, 3);
}

registry_fixture :: proc(t: ^testing.T) -> simulation.Constraint_Type_Registry
{
	registry: simulation.Constraint_Type_Registry;
	testing.expect_value(t, simulation.constraint_type_registry_initialize(&registry), simulation.Physics_Status.Ok);
	testing.expect_value(t, registry.registered_count, i32(simulation.BUILT_IN_CONSTRAINT_TYPE_COUNT));
	return registry;
}

expected_constraint_access :: proc "contextless" (
	type_id, body_index: int, phase: simulation.Constraint_Kernel_Phase,
) -> simulation.Body_Access_Mask
{
	switch type_id
	{
		case 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 16, 17:
		return simulation.BODY_ACCESS_NO_POSE;
		case simulation.BALL_SOCKET_TYPE_ID, simulation.BALL_SOCKET_SERVO_TYPE_ID:
		if phase == .Warmstart
		{
			return simulation.BODY_ACCESS_NO_POSITION;
		}
		return simulation.BODY_ACCESS_ALL;
		case simulation.ANGULAR_HINGE_TYPE_ID, simulation.ANGULAR_AXIS_MOTOR_TYPE_ID:
		if phase == .Warmstart && body_index == 1
		{
			return simulation.BODY_ACCESS_ONLY_ANGULAR_WITHOUT_POSE;
		}
		return simulation.BODY_ACCESS_ONLY_ANGULAR;
		case simulation.ANGULAR_SWIVEL_HINGE_TYPE_ID, simulation.SWING_LIMIT_TYPE_ID,
		simulation.TWIST_SERVO_TYPE_ID, simulation.TWIST_LIMIT_TYPE_ID, simulation.TWIST_MOTOR_TYPE_ID:
		return simulation.BODY_ACCESS_ONLY_ANGULAR;
		case simulation.ANGULAR_SERVO_TYPE_ID:
		if phase == .Warmstart
		{
			return simulation.BODY_ACCESS_ONLY_ANGULAR_WITHOUT_POSE;
		}
		return simulation.BODY_ACCESS_ONLY_ANGULAR;
		case simulation.ANGULAR_MOTOR_TYPE_ID:
		if phase == .Warmstart || body_index == 1
		{
			return simulation.BODY_ACCESS_ONLY_ANGULAR_WITHOUT_POSE;
		}
		return simulation.BODY_ACCESS_ONLY_ANGULAR;
		case simulation.WELD_TYPE_ID:
		if phase == .Solve
		{
			return simulation.BODY_ACCESS_ALL;
		}
		if body_index == 0
		{
			return simulation.BODY_ACCESS_NO_POSITION;
		}
		return simulation.BODY_ACCESS_NO_POSE;
		case simulation.VOLUME_CONSTRAINT_TYPE_ID, simulation.CENTER_DISTANCE_CONSTRAINT_TYPE_ID,
		simulation.AREA_CONSTRAINT_TYPE_ID, simulation.CENTER_DISTANCE_LIMIT_TYPE_ID:
		return simulation.BODY_ACCESS_ONLY_LINEAR;
		case simulation.DISTANCE_SERVO_TYPE_ID, simulation.DISTANCE_LIMIT_TYPE_ID,
		simulation.POINT_ON_LINE_SERVO_TYPE_ID, simulation.LINEAR_AXIS_SERVO_TYPE_ID,
		simulation.LINEAR_AXIS_MOTOR_TYPE_ID, simulation.LINEAR_AXIS_LIMIT_TYPE_ID,
		simulation.ONE_BODY_LINEAR_SERVO_TYPE_ID:
		return simulation.BODY_ACCESS_ALL;
		case simulation.ONE_BODY_ANGULAR_SERVO_TYPE_ID:
		return simulation.BODY_ACCESS_ONLY_ANGULAR;
		case simulation.ONE_BODY_ANGULAR_MOTOR_TYPE_ID:
		if phase == .Warmstart
		{
			return simulation.BODY_ACCESS_ONLY_ANGULAR_WITHOUT_POSE;
		}
		return simulation.BODY_ACCESS_ONLY_ANGULAR;
		case simulation.ONE_BODY_LINEAR_MOTOR_TYPE_ID:
		return simulation.BODY_ACCESS_NO_POSITION;
		case simulation.SWIVEL_HINGE_TYPE_ID, simulation.HINGE_TYPE_ID:
		if phase == .Warmstart
		{
			return simulation.BODY_ACCESS_NO_POSITION;
		}
		return simulation.BODY_ACCESS_ALL;
		case simulation.BALL_SOCKET_MOTOR_TYPE_ID:
		if phase == .Solve || body_index == 1
		{
			return simulation.BODY_ACCESS_ALL;
		}
		return simulation.BODY_ACCESS_NO_ORIENTATION;
		case simulation.ANGULAR_AXIS_GEAR_MOTOR_TYPE_ID:
		if body_index == 0
		{
			return simulation.BODY_ACCESS_ONLY_ANGULAR;
		}
		return simulation.BODY_ACCESS_ONLY_ANGULAR_WITHOUT_POSE;
		case:
		return {};
	}
}

#assert(size_of(simulation.Contact_4_Nonconvex_Prestep) <= KERNEL_PRESTEP_STORAGE_BYTES);

#assert(size_of(simulation.Contact_4_Accumulated_Impulses) <= KERNEL_IMPULSE_STORAGE_BYTES);
