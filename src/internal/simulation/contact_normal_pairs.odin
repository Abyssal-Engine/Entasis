package simulation

import wide "entasis:internal/wide"

import "core:simd"

Contact_Normal_Pair_Mode :: enum u8
{
	Serial,
	Parallel,
}

contact_normal_lcp2_scaled :: #force_inline proc "contextless" (
	a00, a01, a11, b0, b1: wide.F32x8,
	active_mask: wide.I32x8,
	$pair_mode: Contact_Normal_Pair_Mode,
) -> (x0, x1: wide.F32x8, accepted_mask: wide.I32x8)
{
	zero: wide.F32x8 = wide.F32x8(0);
	one: wide.F32x8 = wide.F32x8(1);
	limit: wide.F32x8 = wide.F32x8(3.4e38);
	magnitude_mask: wide.I32x8 = wide.I32x8(0x7fffffff);
	magnitude_a01: wide.F32x8 = transmute(wide.F32x8)(transmute(wide.I32x8)a01 & magnitude_mask);
	magnitude_b0: wide.F32x8 = transmute(wide.F32x8)(transmute(wide.I32x8)b0 & magnitude_mask);
	magnitude_b1: wide.F32x8 = transmute(wide.F32x8)(transmute(wide.I32x8)b1 & magnitude_mask);
	valid_mask: wide.I32x8 = active_mask & transmute(wide.I32x8)simd.lanes_gt(a00, zero) &
		transmute(wide.I32x8)simd.lanes_gt(a11, zero) &
		transmute(wide.I32x8)simd.lanes_lt(a00, limit) &
		transmute(wide.I32x8)simd.lanes_lt(a11, limit) &
		transmute(wide.I32x8)simd.lanes_lt(magnitude_a01, limit) &
		transmute(wide.I32x8)simd.lanes_lt(magnitude_b0, limit) &
		transmute(wide.I32x8)simd.lanes_lt(magnitude_b1, limit);

	// scale rows by their diagonal. avoid forming a00*a11, which can
	// overflow even when the physical solution is small and finite
	inverse_diagonal0: wide.F32x8 = simd.div(one, wide.wide_select_f32(valid_mask, a00, one));
	inverse_diagonal1: wide.F32x8 = simd.div(one, wide.wide_select_f32(valid_mask, a11, one));
	c01: wide.F32x8 = simd.mul(wide.wide_select_f32(valid_mask, a01, zero), inverse_diagonal0);
	c10: wide.F32x8 = simd.mul(wide.wide_select_f32(valid_mask, a01, zero), inverse_diagonal1);
	q0: wide.F32x8 = simd.mul(wide.wide_select_f32(valid_mask, b0, zero), inverse_diagonal0);
	q1: wide.F32x8 = simd.mul(wide.wide_select_f32(valid_mask, b1, zero), inverse_diagonal1);

	determinant: wide.F32x8 = simd.sub(one, simd.mul(c01, c10));
	valid_mask &= transmute(wide.I32x8)simd.lanes_gt(determinant, wide.F32x8(1e-5));
	both0, both1: wide.F32x8;
	both_active_mask: wide.I32x8;
	when pair_mode == .Serial
	{
		inverse_determinant: wide.F32x8 = simd.div(one, wide.wide_select_f32(valid_mask, determinant, one));

		both0 = simd.mul(simd.sub(simd.mul(c01, q1), q0), inverse_determinant);
		both1 = simd.mul(simd.sub(simd.mul(c10, q0), q1), inverse_determinant);
		both_active_mask = valid_mask & transmute(wide.I32x8)simd.lanes_ge(both0, zero) &
			transmute(wide.I32x8)simd.lanes_ge(both1, zero) &
			transmute(wide.I32x8)simd.lanes_lt(both0, limit) &
			transmute(wide.I32x8)simd.lanes_lt(both1, limit);
	}
	else
	{
		numerator0: wide.F32x8 = simd.sub(simd.mul(c01, q1), q0);
		numerator1: wide.F32x8 = simd.sub(simd.mul(c10, q0), q1);
		both_candidate_mask: wide.I32x8 = valid_mask & transmute(wide.I32x8)simd.lanes_ge(numerator0, zero) &
			transmute(wide.I32x8)simd.lanes_ge(numerator1, zero);
		// an admitted determinant is at most one, so scaling cannot make a negative numerator admissible
		if solver_mask_has_lanes(both_candidate_mask) == .Present
		{
			inverse_determinant: wide.F32x8 = simd.div(one, wide.wide_select_f32(valid_mask, determinant, one));
			both0 = simd.mul(numerator0, inverse_determinant);
			both1 = simd.mul(numerator1, inverse_determinant);
			both_active_mask = valid_mask & transmute(wide.I32x8)simd.lanes_ge(both0, zero) &
				transmute(wide.I32x8)simd.lanes_ge(both1, zero) &
				transmute(wide.I32x8)simd.lanes_lt(both0, limit) &
				transmute(wide.I32x8)simd.lanes_lt(both1, limit);
		}
	}

	if solver_mask_has_lanes(active_mask & ~both_active_mask) == .Missing
	{
		x0 = wide.wide_select_f32(both_active_mask, both0, zero);
		x1 = wide.wide_select_f32(both_active_mask, both1, zero);
		accepted_mask = both_active_mask;
		return;
	}

	only0: wide.F32x8 = simd.neg(q0);
	only0_mask: wide.I32x8 = valid_mask & ~both_active_mask & transmute(wide.I32x8)simd.lanes_ge(only0, zero) &
		transmute(wide.I32x8)simd.lanes_ge(simd.add(simd.mul(c10, only0), q1), zero) &
		transmute(wide.I32x8)simd.lanes_lt(only0, limit);

	only1: wide.F32x8 = simd.neg(q1);
	only1_mask: wide.I32x8 = valid_mask & ~(both_active_mask | only0_mask) & transmute(wide.I32x8)simd.lanes_ge(only1, zero) &
		transmute(wide.I32x8)simd.lanes_ge(simd.add(simd.mul(c01, only1), q0), zero) &
		transmute(wide.I32x8)simd.lanes_lt(only1, limit);

	zero_impulse_mask: wide.I32x8 = valid_mask & transmute(wide.I32x8)simd.lanes_ge(q0, zero) &
		transmute(wide.I32x8)simd.lanes_ge(q1, zero);

	accepted_mask = both_active_mask | only0_mask | only1_mask | zero_impulse_mask;
	x0 = wide.wide_select_f32(both_active_mask, both0, wide.wide_select_f32(only0_mask, only0, zero));
	x1 = wide.wide_select_f32(both_active_mask, both1, wide.wide_select_f32(only1_mask, only1, zero));
	return;
}

contact_normal_pair_solve_fast :: #force_inline proc "contextless" (
	bodies: [^]$Body,
	normal, offset_b: wide.Vector3_Wide,
	contact0, contact1: Convex_Contact_Wide,
	position_error_to_velocity, effective_mass_scale, maximum_recovery_velocity, softness: wide.F32x8,
	inverse_dt: f32,
	accumulated0, accumulated1: ^wide.F32x8,
	active_mask: wide.I32x8,
	$body_count: int,
	$pair_mode: Contact_Normal_Pair_Mode,
)
{
	eligible_mask: wide.I32x8 = active_mask;
	angular_jacobian_a0: wide.Vector3_Wide = wide.vector3_wide_cross(contact0.offset_a, normal);
	angular_jacobian_a1: wide.Vector3_Wide = wide.vector3_wide_cross(contact1.offset_a, normal);
	angular_response_a0: wide.Vector3_Wide = wide.symmetric3x3_wide_transform(angular_jacobian_a0, bodies[0].inverse_inertia);
	angular_response_a1: wide.Vector3_Wide = wide.symmetric3x3_wide_transform(angular_jacobian_a1, bodies[0].inverse_inertia);
	angular_response_b0, angular_response_b1: wide.Vector3_Wide;
	_ = angular_response_b0;
	_ = angular_response_b1;
	w00: wide.F32x8 = simd.add(bodies[0].inverse_mass, wide.vector3_wide_dot(angular_response_a0, angular_jacobian_a0));
	w11: wide.F32x8 = simd.add(bodies[0].inverse_mass, wide.vector3_wide_dot(angular_response_a1, angular_jacobian_a1));
	w01: wide.F32x8 = simd.add(bodies[0].inverse_mass, wide.vector3_wide_dot(angular_response_a0, angular_jacobian_a1));
	linear_normal_velocity: wide.F32x8 = wide.vector3_wide_dot(bodies[0].linear_velocity, normal);
	normal_velocity0: wide.F32x8 = simd.add(
		linear_normal_velocity,
		wide.vector3_wide_dot(bodies[0].angular_velocity, angular_jacobian_a0),
	);
	normal_velocity1: wide.F32x8 = simd.add(
		linear_normal_velocity,
		wide.vector3_wide_dot(bodies[0].angular_velocity, angular_jacobian_a1),
	);
	when body_count == 2
	{
		angular_jacobian_b0: wide.Vector3_Wide = wide.vector3_wide_cross(
			normal, wide.vector3_wide_subtract(contact0.offset_a, offset_b),
		);
		angular_jacobian_b1: wide.Vector3_Wide = wide.vector3_wide_cross(
			normal, wide.vector3_wide_subtract(contact1.offset_a, offset_b),
		);
		angular_response_b0 = wide.symmetric3x3_wide_transform(angular_jacobian_b0, bodies[1].inverse_inertia);
		angular_response_b1 = wide.symmetric3x3_wide_transform(angular_jacobian_b1, bodies[1].inverse_inertia);
		w00 = simd.add(w00, simd.add(bodies[1].inverse_mass, wide.vector3_wide_dot(angular_response_b0, angular_jacobian_b0)));
		w11 = simd.add(w11, simd.add(bodies[1].inverse_mass, wide.vector3_wide_dot(angular_response_b1, angular_jacobian_b1)));
		w01 = simd.add(w01, simd.add(bodies[1].inverse_mass, wide.vector3_wide_dot(angular_response_b0, angular_jacobian_b1)));
		linear_normal_velocity_b: wide.F32x8 = wide.vector3_wide_dot(bodies[1].linear_velocity, normal);
		normal_velocity0 = simd.add(
			simd.sub(normal_velocity0, linear_normal_velocity_b),
			wide.vector3_wide_dot(bodies[1].angular_velocity, angular_jacobian_b0),
		);
		normal_velocity1 = simd.add(
			simd.sub(normal_velocity1, linear_normal_velocity_b),
			wide.vector3_wide_dot(bodies[1].angular_velocity, angular_jacobian_b1),
		);
	}

	bias0: wide.F32x8 = contact_response_bias(contact0.depth, position_error_to_velocity, maximum_recovery_velocity, inverse_dt);
	bias1: wide.F32x8 = contact_response_bias(contact1.depth, position_error_to_velocity, maximum_recovery_velocity, inverse_dt);
	previous_impulse0: wide.F32x8 = accumulated0^;
	previous_impulse1: wide.F32x8 = accumulated1^;
	// a = w + diag(softness * w_ii / effective_mass_scale)
	// existing velocity includes w*old, but not the compliance contribution
	diagonal_scale: wide.F32x8 = simd.add(wide.F32x8(1), simd.div(softness, effective_mass_scale));
	b0: wide.F32x8 = simd.sub(
		simd.sub(normal_velocity0, bias0),
		simd.add(simd.mul(w00, previous_impulse0), simd.mul(w01, previous_impulse1)),
	);
	b1: wide.F32x8 = simd.sub(
		simd.sub(normal_velocity1, bias1),
		simd.add(simd.mul(w01, previous_impulse0), simd.mul(w11, previous_impulse1)),
	);
	next_impulse0, next_impulse1: wide.F32x8;
	accepted_mask: wide.I32x8;
	next_impulse0, next_impulse1, accepted_mask = contact_normal_lcp2_scaled(
		simd.mul(w00, diagonal_scale), w01, simd.mul(w11, diagonal_scale), b0, b1, eligible_mask, pair_mode,
	);
	impulse_delta0: wide.F32x8 = constraint_kernel_mask_scalar(simd.sub(next_impulse0, previous_impulse0), accepted_mask);
	impulse_delta1: wide.F32x8 = constraint_kernel_mask_scalar(simd.sub(next_impulse1, previous_impulse1), accepted_mask);
	linear_impulse: wide.Vector3_Wide = wide.vector3_wide_scale(normal, simd.add(impulse_delta0, impulse_delta1));

	proposed_body_a: Body = bodies[0];
	proposed_body_b: Body;
	_ = proposed_body_b;
	contact_apply_velocity_change(
		&proposed_body_a, linear_impulse,
		wide.vector3_wide_add(
			wide.vector3_wide_scale(angular_response_a0, impulse_delta0),
			wide.vector3_wide_scale(angular_response_a1, impulse_delta1),
		),
		accepted_mask,
	);
	nonfinite_mask: wide.I32x8 = constraint_kernel_velocity_nonfinite_mask(
		proposed_body_a.linear_velocity, proposed_body_a.angular_velocity,
	);
	when body_count == 2
	{
		proposed_body_b = bodies[1];
		contact_apply_velocity_change(
			&proposed_body_b, wide.vector3_wide_negate(linear_impulse),
			wide.vector3_wide_add(
				wide.vector3_wide_scale(angular_response_b0, impulse_delta0),
				wide.vector3_wide_scale(angular_response_b1, impulse_delta1),
			),
			accepted_mask,
		);
		nonfinite_mask |= constraint_kernel_velocity_nonfinite_mask(
			proposed_body_b.linear_velocity, proposed_body_b.angular_velocity,
		);
	}

	// commit neither body until the complete proposal for both bodies is finite
	accepted_mask &= ~nonfinite_mask;
	bodies[0].linear_velocity = constraint_kernel_select_vector3(
		accepted_mask, proposed_body_a.linear_velocity, bodies[0].linear_velocity,
	);
	bodies[0].angular_velocity = constraint_kernel_select_vector3(
		accepted_mask, proposed_body_a.angular_velocity, bodies[0].angular_velocity,
	);
	when body_count == 2
	{
		bodies[1].linear_velocity = constraint_kernel_select_vector3(
			accepted_mask, proposed_body_b.linear_velocity, bodies[1].linear_velocity,
		);
		bodies[1].angular_velocity = constraint_kernel_select_vector3(
			accepted_mask, proposed_body_b.angular_velocity, bodies[1].angular_velocity,
		);
	}
	accumulated0^ = constraint_kernel_mask_scalar(wide.wide_select_f32(accepted_mask, next_impulse0, previous_impulse0), active_mask);
	accumulated1^ = constraint_kernel_mask_scalar(wide.wide_select_f32(accepted_mask, next_impulse1, previous_impulse1), active_mask);

	fallback_mask: wide.I32x8 = active_mask & ~accepted_mask;
	if solver_mask_has_lanes(fallback_mask) == .Present
	{
		fallback_impulse0, fallback_impulse1: wide.F32x8 = previous_impulse0, previous_impulse1;
		constraint_contact_penetration_solve(
			bodies, normal, contact0.offset_a, wide.vector3_wide_subtract(contact0.offset_a, offset_b), contact0.depth,
			position_error_to_velocity, effective_mass_scale, maximum_recovery_velocity, softness,
			0, inverse_dt, &fallback_impulse0, fallback_mask, body_count,
		);
		constraint_contact_penetration_solve(
			bodies, normal, contact1.offset_a, wide.vector3_wide_subtract(contact1.offset_a, offset_b), contact1.depth,
			position_error_to_velocity, effective_mass_scale, maximum_recovery_velocity, softness,
			0, inverse_dt, &fallback_impulse1, fallback_mask, body_count,
		);
		accumulated0^ = wide.wide_select_f32(fallback_mask, fallback_impulse0, accumulated0^);
		accumulated1^ = wide.wide_select_f32(fallback_mask, fallback_impulse1, accumulated1^);
	}
}
