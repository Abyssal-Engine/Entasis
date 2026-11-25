package solver_kernel_tests

import wide "entasis:internal/wide"
import "core:simd"
import "core:testing"
import simulation "entasis:internal/simulation"

@(test)
restitution_capture_masks_match_scalar_oracle :: proc (t: ^testing.T)
{
	// these 4,096 lanes include exact threshold/tangency boundaries, separated
	// contacts, disabled coefficients and incomplete bundles. no timing is involved
	for sample in 0 ..< 512
	{
		velocity, depth, coefficient, threshold: wide.F32x8;
		eligible: wide.I32x8;
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			index: int = sample * wide.PRODUCTION_LANE_COUNT + lane;
			velocity = simd.replace(velocity, lane, f32(index % 17 - 8) * 0.5);
			depth = simd.replace(depth, lane, f32(index % 3 - 1) * 0.125);
			coefficient = simd.replace(coefficient, lane, f32(index % 5) * 0.25);
			threshold = simd.replace(threshold, lane, f32(index % 4) * 0.5);
			if index % 7 != 0
			{
				eligible = simd.replace(eligible, lane, -1);
			}
		}
		target: simulation.Restitution_Target_Wide = simulation.restitution_capture_target(
			velocity, depth, coefficient, threshold, eligible,
		);
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			v: f32 = simd.extract(velocity, lane);
			e: f32 = simd.extract(coefficient, lane);
			expected_mask: i32 = 0;
			expected_target: f32 = 0;
			if simd.extract(eligible, lane) != 0 && e > 0 &&
			simd.extract(depth, lane) >= 0 && v < -simd.extract(threshold, lane)
			{
				expected_mask = -1;
				expected_target = -e * v;
			}
			testing.expect_value(t, simd.extract(target.active_mask, lane), expected_mask);
			testing.expect_value(t, simd.extract(target.velocity, lane), expected_target);
		}
	}
}

@(test)
restitution_capture_contact_velocity_and_reversed_pair :: proc (t: ^testing.T)
{
	bodies: [2]simulation.Constraint_Contact_Body_Wide;
	bodies[0].linear_velocity.y = wide.F32x8(-3);
	bodies[0].angular_velocity.z = wide.F32x8(-2);
	bodies[1].linear_velocity.y = wide.F32x8(1);
	bodies[1].angular_velocity.z = wide.F32x8(3);
	normal: wide.Vector3_Wide = {y=wide.F32x8(1)};
	offset_a: wide.Vector3_Wide = {x=wide.F32x8(2)};
	offset_b: wide.Vector3_Wide = {x=wide.F32x8(1)};
	// dot(vA + wA x rA - vB - wB x rB, n) = -3 -4 -1 -3 = -11
	target: simulation.Restitution_Target_Wide = simulation.restitution_capture_normal(
		&bodies[0], normal, offset_a, offset_b, wide.F32x8(0),
		wide.F32x8(0.5), wide.F32x8(1), wide.I32x8(-1), 2,
	);
	testing.expect_value(t, target.velocity, wide.F32x8(5.5));
	testing.expect_value(t, target.active_mask, wide.I32x8(-1));
	reversed: [2]simulation.Constraint_Contact_Body_Wide = {bodies[1], bodies[0]};
	other: simulation.Restitution_Target_Wide = simulation.restitution_capture_normal(
		&reversed[0], {y=wide.F32x8(-1)}, offset_b, offset_a,
		wide.F32x8(0), wide.F32x8(0.5), wide.F32x8(1), wide.I32x8(-1), 2,
	);
	testing.expect_value(t, other, target);
	one: simulation.Restitution_Target_Wide = simulation.restitution_capture_normal(
		&bodies[0], normal, offset_a, {}, wide.F32x8(0),
		wide.F32x8(0.5), wide.F32x8(1), wide.I32x8(-1), 1,
	);
	testing.expect_value(t, one.velocity, wide.F32x8(3.5));
}

restitution_test_normal_impacts :: proc (t: ^testing.T, $body_count: int)
{
	for coefficient in ([3]f32{0, 0.5, 1})
	{
		for lane_count in ([3]int{1, 5, 8})
		{
			bodies: [2]simulation.Constraint_Contact_Body_Wide;
			bodies[0].inverse_mass = wide.F32x8(1);
			bodies[0].linear_velocity.y = wide.F32x8(-4);
			when body_count == 2
			{
				bodies[1].inverse_mass = wide.F32x8(0.5);
				bodies[1].linear_velocity.y = wide.F32x8(2);
			}
			normal: wide.Vector3_Wide = {y=wide.F32x8(1)};
			mask: wide.I32x8 = lane_mask(lane_count);
			target: simulation.Restitution_Target_Wide = simulation.restitution_capture_normal(
				&bodies[0], normal, {}, {}, wide.F32x8(0),
				wide.F32x8(coefficient), wide.F32x8(1), mask, body_count,
			);
			mass, bias, softness: wide.F32x8;
			// a deliberately soft normal must not attenuate an enabled impact.
			// e=0 follows the ordinary rigid-contact control used by this oracle
			scale: wide.F32x8 = wide.F32x8(0.5);
			soft: wide.F32x8 = wide.F32x8(0.5);
			if coefficient == 0
			{
				scale = wide.F32x8(1);
				soft = wide.F32x8(0);
			}
			mass, bias, softness = simulation.restitution_prepare_normal(
				&bodies[0], normal, {}, {}, wide.F32x8(0), wide.F32x8(10),
				scale, wide.F32x8(2), soft, 60, &target, body_count,
			);
			impulse: wide.F32x8;
			for lane in 0 ..< lane_count
			{
				impulse = simd.replace(impulse, lane, 1);
			}
			// capture precedes this retained warmstart impulse. recomputing the
			// target after warmstart would violate the analytic result below
			simulation.constraint_contact_penetration_apply(
				&bodies[0], normal, {}, {}, impulse, mask, body_count,
			);
			for _ in 0 ..< 16
			{
				simulation.constraint_contact_penetration_solve_cached(
					&bodies[0], normal, {}, {}, softness, &impulse, mask, body_count, &mass, &bias,
				);
				for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
				{
					if lane < lane_count
					{
						velocity: f32 = simd.extract(bodies[0].linear_velocity.y, lane);
						expected: f32 = coefficient * 4;
						when body_count == 2
						{
							velocity -= simd.extract(bodies[1].linear_velocity.y, lane);
							expected = coefficient * 6;
						}
						testing.expect(t, abs(velocity - expected) < 0.00001);
					}
					else
					{
						testing.expect_value(t, simd.extract(bodies[0].linear_velocity.y, lane), f32(-4));
						testing.expect_value(t, simd.extract(impulse, lane), f32(0));
					}
				}
			}
		}
	}
}

@(test)
restitution_normal_response_preserves_impact_ratio :: proc (t: ^testing.T)
{
	restitution_test_normal_impacts(t, 1);
	restitution_test_normal_impacts(t, 2);
}

@(test)
restitution_zero_target_preserves_compliance_and_speculation :: proc (t: ^testing.T)
{
	bodies: [2]simulation.Constraint_Contact_Body_Wide;
	bodies[0].inverse_mass = wide.F32x8(1);
	bodies[0].linear_velocity.y = wide.F32x8(-4);
	bodies[1].inverse_mass = wide.F32x8(0.5);
	normal: wide.Vector3_Wide = {y=wide.F32x8(1)};
	depth: wide.F32x8 = {-0.5, -0.125, 0, 0.1, 0.5, 0, -0.25, 1};
	target: simulation.Restitution_Target_Wide;
	mass, bias, softness: wide.F32x8;
	mass, bias, softness = simulation.restitution_prepare_normal(
		&bodies[0], normal, {}, {}, depth, wide.F32x8(10), wide.F32x8(0.5),
		wide.F32x8(2), wide.F32x8(0.5), 60, &target, 2,
	);
	old_mass, old_bias: wide.F32x8;
	old_mass, old_bias = simulation.constraint_contact_penetration_prepare_solve(
		&bodies[0], {}, {}, depth, wide.F32x8(10), wide.F32x8(0.5), wide.F32x8(2), 60, 2,
	);
	testing.expect_value(t, mass, old_mass);
	testing.expect_value(t, bias, old_bias);
	testing.expect_value(t, softness, wide.F32x8(0.5));
	testing.expect(t, simd.extract(bias, 0) < 0);
	// penetration recovery wins over a smaller impact target, rather than adding
	target.velocity = wide.F32x8(0.5);
	target.active_mask = wide.I32x8(-1);
	mass, bias, softness = simulation.restitution_prepare_normal(
		&bodies[0], normal, {}, {}, wide.F32x8(1), wide.F32x8(10), wide.F32x8(0.5),
		wide.F32x8(2), wide.F32x8(0.5), 60, &target, 2,
	);
	testing.expect_value(t, bias, wide.F32x8(2));
	testing.expect_value(t, softness, wide.F32x8(0));
}

restitution_test_selected_contact_kernel :: proc (
	t: ^testing.T, $body_count, $contact_count: int, $kind: simulation.Contact_Constraint_Kind,
)
{
	for coefficient in ([2]f32{0.5, 1})
	{
		for count in ([3]int{1, 5, 8})
		{
			bodies: [2]simulation.Constraint_Kernel_Body_Wide;
			bodies[0].inverse_mass = wide.F32x8(1);
			bodies[0].inverse_inertia.xx = wide.F32x8(1);
			bodies[0].inverse_inertia.yy = wide.F32x8(1);
			bodies[0].inverse_inertia.zz = wide.F32x8(1);
			bodies[0].linear_velocity.y = wide.F32x8(-4);
			when body_count == 2
			{
				bodies[1].inverse_mass = wide.F32x8(1);
				bodies[1].inverse_inertia = bodies[0].inverse_inertia;
			}
			prestep: [40]wide.F32x8;
			impulses: [12]wide.F32x8;
			targets: [4]simulation.Restitution_Target_Wide;
			mask: wide.I32x8 = lane_mask(count);
			normal: wide.Vector3_Wide = {y=wide.F32x8(1)};
			material: ^simulation.Contact_Material_Wide;
			when kind == .Convex
			{
				normal_index: int = contact_count * 4 + (body_count - 1) * 3;
				prestep[normal_index + 1] = wide.F32x8(1);
				material = (^simulation.Contact_Material_Wide)(&prestep[normal_index + 3]);
			}
			else
			{
				material = (^simulation.Contact_Material_Wide)(&prestep[0]);
				for index in 0 ..< contact_count
				{
					prestep[4 + (body_count - 1) * 3 + index * 7 + 5] = wide.F32x8(1);
				}
			}
			material.spring_settings = {angular_frequency=wide.F32x8(30), twice_damping_ratio=wide.F32x8(2)};
			for index in 0 ..< contact_count
			{
				targets[index] = simulation.restitution_capture_normal(
					&bodies[0], normal, {}, {}, wide.F32x8(0), wide.F32x8(coefficient),
					wide.F32x8(1), mask, body_count,
				);
			}
			for _ in 0 ..< 8
			{
				when kind == .Convex
				{
					simulation.constraint_contact_convex_kernel_response(
						&prestep[0], &bodies[0], 1.0/60.0, 60, &impulses[0], mask, .Solve,
						body_count, contact_count, &targets[0], .Restitution, .Serial,
					);
				}
				else
				{
					simulation.constraint_contact_nonconvex_kernel_response(
						&prestep[0], &bodies[0], 1.0/60.0, 60, &impulses[0], mask, .Solve,
						body_count, contact_count, &targets[0], .Restitution,
					);
				}
				for lane in 0 ..< count
				{
					velocity: f32 = simd.extract(bodies[0].linear_velocity.y, lane);
					when body_count == 2
					{
						velocity -= simd.extract(bodies[1].linear_velocity.y, lane);
					}
					testing.expect(t, abs(velocity - 4 * coefficient) < 0.0001);
				}
			}
		}
	}
}

@(test)
restitution_selected_contact_families :: proc (t: ^testing.T)
{
	restitution_test_selected_contact_kernel(t, 1, 1, .Convex);
	restitution_test_selected_contact_kernel(t, 1, 2, .Convex);
	restitution_test_selected_contact_kernel(t, 1, 3, .Convex);
	restitution_test_selected_contact_kernel(t, 1, 4, .Convex);
	restitution_test_selected_contact_kernel(t, 2, 1, .Convex);
	restitution_test_selected_contact_kernel(t, 2, 2, .Convex);
	restitution_test_selected_contact_kernel(t, 2, 3, .Convex);
	restitution_test_selected_contact_kernel(t, 2, 4, .Convex);
	restitution_test_selected_contact_kernel(t, 1, 2, .Nonconvex);
	restitution_test_selected_contact_kernel(t, 1, 3, .Nonconvex);
	restitution_test_selected_contact_kernel(t, 1, 4, .Nonconvex);
	restitution_test_selected_contact_kernel(t, 2, 2, .Nonconvex);
	restitution_test_selected_contact_kernel(t, 2, 3, .Nonconvex);
	restitution_test_selected_contact_kernel(t, 2, 4, .Nonconvex);
}

restitution_test_cached_contact_response :: proc (
	t: ^testing.T, $body_count, $contact_count: int,
)
{
	for coefficient in ([3]f32{0, 0.5, 1})
	{
		for count in ([3]int{1, 5, 8})
		{
			for target_mode in 0 ..< 3
			{
				bodies: [2]simulation.Constraint_Kernel_Body_Wide;
				bodies[0].inverse_mass = wide.F32x8(1);
				bodies[0].inverse_inertia.xx = wide.F32x8(1);
				bodies[0].inverse_inertia.yy = wide.F32x8(1);
				bodies[0].inverse_inertia.zz = wide.F32x8(1);
				bodies[0].linear_velocity = {x=wide.F32x8(0.75), y=wide.F32x8(-4)};
				bodies[0].angular_velocity.z = wide.F32x8(0.2);
				when body_count == 2
				{
					bodies[1].inverse_mass = wide.F32x8(0.5);
					bodies[1].inverse_inertia = bodies[0].inverse_inertia;
					bodies[1].linear_velocity.y = wide.F32x8(0.5);
				}
				prestep: [40]wide.F32x8;
				contacts: [^]simulation.Convex_Contact_Wide = ([^]simulation.Convex_Contact_Wide)(&prestep[0]);
				normal_index: int = contact_count*4 + (body_count-1)*3;
				prestep[normal_index+1] = wide.F32x8(1);
				material: ^simulation.Contact_Material_Wide = (^simulation.Contact_Material_Wide)(&prestep[normal_index+3]);
				material.spring_settings = {angular_frequency=wide.F32x8(30), twice_damping_ratio=wide.F32x8(2)};
				material.maximum_recovery_velocity = wide.F32x8(2);
				material.friction_coefficient = wide.F32x8(0.3);
				mask: wide.I32x8 = lane_mask(count);
				targets: [4]simulation.Restitution_Target_Wide;
				for contact_index in 0 ..< contact_count
				{
					contacts[contact_index].offset_a.x = wide.F32x8(f32(contact_index)*0.15);
					contacts[contact_index].depth = wide.F32x8(0.01);
					eligible: wide.I32x8 = mask;
					for lane in 0 ..< count
					{
						if target_mode == 1 && (lane+contact_index)%2 == 0
						{
							eligible = simd.replace(eligible, lane, 0);
						}
						if target_mode == 2 && (lane+contact_index)%2 == 0
						{
							contacts[contact_index].depth = simd.replace(contacts[contact_index].depth, lane, -0.02);
						}
					}
					targets[contact_index] = simulation.restitution_capture_normal(
						&bodies[0], {y=wide.F32x8(1)}, contacts[contact_index].offset_a,
						contacts[contact_index].offset_a, contacts[contact_index].depth,
						wide.F32x8(coefficient), wide.F32x8(1), eligible, body_count,
					);
				}
				cached_bodies: [2]simulation.Constraint_Kernel_Body_Wide = bodies;
				impulses, cached_impulses: [12]wide.F32x8;
				// a retained normal impulse exercises capture-before-warmstart
				for lane in 0 ..< count
				{
					impulses[2] = simd.replace(impulses[2], lane, 0.25);
				}
				cached_impulses = impulses;
				when contact_count == 4
				{
					data: simulation.Contact_4_Solve_Data;
					simulation.constraint_contact_convex_warmstart_cached(&prestep[0], &cached_bodies[0], &cached_impulses[0], mask, body_count, &data);
					simulation.constraint_contact_convex_prepare_solve_response(&prestep[0], &cached_bodies[0], 1.0/60, 60, body_count, contact_count, &data, &targets[0], .Restitution);
					simulation.constraint_contact_convex_kernel(&prestep[0], &bodies[0], 1.0/60, 60, &impulses[0], mask, .Warmstart, body_count, contact_count);
					for _ in 0 ..< 8
					{
						simulation.constraint_contact_convex_solve_cached_response(&prestep[0], &cached_bodies[0], &cached_impulses[0], mask, body_count, contact_count, &data, 60, &targets[0], .Restitution);
						simulation.constraint_contact_convex_kernel_response(&prestep[0], &bodies[0], 1.0/60, 60, &impulses[0], mask, .Solve, body_count, contact_count, &targets[0], .Restitution, .Serial);
						restitution_expect_cached_state(t, &bodies, &cached_bodies, &impulses, &cached_impulses, body_count, contact_count+3);
					}
				}
				else
				{
					data: simulation.Contact_Convex_Solve_Data(contact_count);
					simulation.constraint_contact_convex_kernel(&prestep[0], &bodies[0], 1.0/60, 60, &impulses[0], mask, .Warmstart, body_count, contact_count);
					simulation.constraint_contact_convex_kernel(&prestep[0], &cached_bodies[0], 1.0/60, 60, &cached_impulses[0], mask, .Warmstart, body_count, contact_count);
					simulation.constraint_contact_convex_prepare_solve_response(&prestep[0], &cached_bodies[0], 1.0/60, 60, body_count, contact_count, &data, &targets[0], .Restitution);
					for _ in 0 ..< 8
					{
						simulation.constraint_contact_convex_solve_cached_response(&prestep[0], &cached_bodies[0], &cached_impulses[0], mask, body_count, contact_count, &data, 60, &targets[0], .Restitution);
						simulation.constraint_contact_convex_kernel_response(&prestep[0], &bodies[0], 1.0/60, 60, &impulses[0], mask, .Solve, body_count, contact_count, &targets[0], .Restitution, .Serial);
						restitution_expect_cached_state(t, &bodies, &cached_bodies, &impulses, &cached_impulses, body_count, contact_count+3);
					}
				}
			}
		}
	}
}

restitution_expect_cached_state :: proc (
	t: ^testing.T, expected, actual: ^[2]simulation.Constraint_Kernel_Body_Wide,
	expected_impulses, actual_impulses: ^[12]wide.F32x8, body_count, impulse_count: int,
)
{
	for body_index in 0 ..< body_count
	{
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			a: ^simulation.Constraint_Kernel_Body_Wide = &expected[body_index];
			b: ^simulation.Constraint_Kernel_Body_Wide = &actual[body_index];
			for difference in ([6]f32{
					simd.extract(a.linear_velocity.x, lane)-simd.extract(b.linear_velocity.x, lane), simd.extract(a.linear_velocity.y, lane)-simd.extract(b.linear_velocity.y, lane),
					simd.extract(a.linear_velocity.z, lane)-simd.extract(b.linear_velocity.z, lane), simd.extract(a.angular_velocity.x, lane)-simd.extract(b.angular_velocity.x, lane),
					simd.extract(a.angular_velocity.y, lane)-simd.extract(b.angular_velocity.y, lane), simd.extract(a.angular_velocity.z, lane)-simd.extract(b.angular_velocity.z, lane),
			})
			{
				testing.expect(t, abs(difference) < 0.0001);
			}
		}
	}
	for index in 0 ..< impulse_count
	{
		for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
		{
			testing.expect(t, abs((simd.extract(expected_impulses[index], lane)-simd.extract(actual_impulses[index], lane))) < 0.0001);
		}
	}
}

@(test)
restitution_cached_convex_families_match_uncached :: proc (t: ^testing.T)
{
	restitution_test_cached_contact_response(t, 1, 1);
	restitution_test_cached_contact_response(t, 1, 2);
	restitution_test_cached_contact_response(t, 1, 3);
	restitution_test_cached_contact_response(t, 1, 4);
	restitution_test_cached_contact_response(t, 2, 1);
	restitution_test_cached_contact_response(t, 2, 2);
	restitution_test_cached_contact_response(t, 2, 3);
	restitution_test_cached_contact_response(t, 2, 4);
}

restitution_test_cached_work_range :: proc (t: ^testing.T, $body_count, $contact_count: int)
{
	BODY_COUNT :: 48;
	PRESTEP_VECTORS :: contact_count*4+(body_count-1)*3+7;
	IMPULSE_VECTORS :: contact_count+3;
	state_storage: struct #align(64)
	{
		values: [BODY_COUNT]simulation.Body_Dynamics,
	};
	states: ^[BODY_COUNT]simulation.Body_Dynamics = &state_storage.values;
	for index in 0 ..< BODY_COUNT
	{
		states[index].inertia.world.inverse_mass = 1;
		states[index].motion.pose.orientation.w = 1;
		if index < 24
		{
			states[index].motion.velocity.linear.y = -4;
		}
	}
	sets: [1]simulation.Body_Set;
	sets[0].dynamics_state = {memory=&states[0], length=BODY_COUNT};
	sets[0].count = BODY_COUNT;
	bodies: simulation.Bodies = {sets={memory=&sets[0], length=1}};
	solver: simulation.Solver = {bodies=&bodies};
	job: simulation.Solver_Substep_Job = {solver=&solver, dt=1.0/60, inverse_dt=60, phase=.First};
	prestep: [3*PRESTEP_VECTORS]wide.F32x8;
	impulses: [3*IMPULSE_VECTORS]wide.F32x8;
	references: [3*body_count]wide.I32x8;
	for bundle in 0 ..< 3
	{
		for body in 0 ..< body_count
		{
			for lane in 0 ..< 8
			{
				references[bundle*body_count+body] = simd.replace(references[bundle*body_count+body], lane, i32(body*24+bundle*8+lane));
			}
		}
		normal_index: int = bundle*PRESTEP_VECTORS+contact_count*4+(body_count-1)*3;
		prestep[normal_index+1] = wide.F32x8(1);
		material: ^simulation.Contact_Material_Wide = (^simulation.Contact_Material_Wide)(&prestep[normal_index+3]);
		material.spring_settings = {angular_frequency=wide.F32x8(30), twice_damping_ratio=wide.F32x8(2)};
	}
	type_batch: simulation.Type_Batch = {
		body_count=i32(body_count), count=17,
		prestep_bundle_size=i32(PRESTEP_VECTORS*size_of(wide.F32x8)),
		impulse_bundle_size=i32(IMPULSE_VECTORS*size_of(wide.F32x8)),
		body_references={memory=([^]u8)(&references[0]), length=size_of(references)},
		prestep_data={memory=([^]u8)(&prestep[0]), length=size_of(prestep)},
		accumulated_impulses={memory=([^]u8)(&impulses[0]), length=size_of(impulses)},
	};
	// a nonzero start proves targets are relative to this work range, not the
	// complete type batch. bundle zero and inactive tail bodies must stay untouched
	block: simulation.Solver_Work_Block = {start_bundle=1, end_bundle=3};
	targets: [2*contact_count]simulation.Restitution_Target_Wide;
	for bundle in 0 ..< 2
	{
		mask: wide.I32x8 = lane_mask(8 if bundle == 0 else 1);
		for contact in 0 ..< contact_count
		{
			targets[bundle*contact_count+contact] = {velocity=wide.F32x8(2 if bundle == 0 else 4), active_mask=mask};
		}
	}
	when contact_count == 4
	{
		data: [2]simulation.Contact_4_Solve_Data;
		testing.expect_value(t, simulation.solver_execute_convex_contact_work_block_stage_cached_response(
				&job, &type_batch, &block, 0, .Warmstart, body_count, contact_count, .Never, &data[0], &targets[0], .Restitution), simulation.Physics_Status.Ok);
		for _ in 0 ..< 8
		{
			testing.expect_value(t, simulation.solver_execute_convex_contact_work_block_stage_cached_response(
					&job, &type_batch, &block, 0, .Solve, body_count, contact_count, .Never, &data[0], &targets[0], .Restitution), simulation.Physics_Status.Ok);
		}
	}
	else
	{
		data: [2]simulation.Contact_Convex_Solve_Data(contact_count);
		testing.expect_value(t, simulation.solver_execute_convex_contact_work_block_stage_cached_response(
				&job, &type_batch, &block, 0, .Warmstart, body_count, contact_count, .Never, &data[0], &targets[0], .Restitution), simulation.Physics_Status.Ok);
		for _ in 0 ..< 8
		{
			testing.expect_value(t, simulation.solver_execute_convex_contact_work_block_stage_cached_response(
					&job, &type_batch, &block, 0, .Solve, body_count, contact_count, .Never, &data[0], &targets[0], .Restitution), simulation.Physics_Status.Ok);
		}
	}
	for index in 0 ..< 24
	{
		velocity: f32 = states[index].motion.velocity.linear.y;
		when body_count == 2
		{
			velocity -= states[index+24].motion.velocity.linear.y;
		}
		if index >= 8 && index < 17
		{
			expected: f32 = 2 if index < 16 else 4;
			testing.expect(t, abs(velocity-expected) < 0.0001);
		}
		else
		{
			testing.expect_value(t, velocity, f32(-4));
		}
	}
}

@(test)
restitution_cached_work_ranges_and_tail_preservation :: proc (t: ^testing.T)
{
	restitution_test_cached_work_range(t, 1, 1);
	restitution_test_cached_work_range(t, 1, 2);
	restitution_test_cached_work_range(t, 1, 3);
	restitution_test_cached_work_range(t, 1, 4);
	restitution_test_cached_work_range(t, 2, 1);
	restitution_test_cached_work_range(t, 2, 2);
	restitution_test_cached_work_range(t, 2, 3);
	restitution_test_cached_work_range(t, 2, 4);
}
