package solver_kernel_tests

import wide "entasis:internal/wide"
import "core:simd"
import "core:testing"
import simulation "entasis:internal/simulation"

@(test)
gear_solver_applies_only_incremental_impulses :: proc(t: ^testing.T)
{
	for ratio in ([2]f32{1, 2})
	{
		bodies: [4]simulation.Constraint_Kernel_Body_Wide;
		for i in 0..<2
		{
			bodies[i].orientation.w=wide.F32x8(1);
			bodies[i].inverse_mass=wide.F32x8(1);
			bodies[i].inverse_inertia={xx=wide.F32x8(1), yy=wide.F32x8(1), zz=wide.F32x8(1)};
		}
		bodies[0].angular_velocity.x=wide.F32x8(1);
		bodies[1].angular_velocity.x=wide.F32x8(-1);
		prestep:simulation.Angular_Axis_Gear_Motor_Prestep={local_axis_a={x=wide.F32x8(1)}, velocity_scale=wide.F32x8(ratio), settings={maximum_force=wide.F32x8(1000), damping=wide.F32x8(1e30)}};
		impulses:wide.F32x8;
		expected_impulse:f32=(-1-ratio)/(1+ratio*ratio);
		for iteration in 0..<8
		{
			simulation.angular_axis_gear_motor_kernel(&prestep, &bodies, 0.25, 4, &impulses, wide.I32x8(-1), .Solve);
			testing.expectf(t, abs(simd.extract(bodies[0].angular_velocity.x, 0)-(1+ratio*expected_impulse))<1e-5, "ratio=%v iteration=%v A=%v", ratio, iteration, simd.extract(bodies[0].angular_velocity.x, 0));
			testing.expectf(t, abs(simd.extract(bodies[1].angular_velocity.x, 0)-(-1-expected_impulse))<1e-5, "ratio=%v iteration=%v B=%v", ratio, iteration, simd.extract(bodies[1].angular_velocity.x, 0));
			testing.expectf(t, abs(simd.extract(impulses, 0)-expected_impulse)<1e-5, "ratio=%v iteration=%v lambda=%v", ratio, iteration, simd.extract(impulses, 0));
		}
	}
}

@(test)
gear_zero_force_removes_previous_warmstart_reaction :: proc(t: ^testing.T)
{
	bodies: [4]simulation.Constraint_Kernel_Body_Wide = reaction_unit_bodies();
	prestep: simulation.Angular_Axis_Gear_Motor_Prestep = {
		local_axis_a={x=wide.F32x8(1)}, velocity_scale=wide.F32x8(2),
		settings={maximum_force={}, damping=wide.F32x8(1e30)},
	};
	impulses: wide.F32x8 = wide.F32x8(0.25);
	simulation.angular_axis_gear_motor_kernel(&prestep, &bodies, 0.25, 4, &impulses, lane_mask(5), .Warmstart);
	simulation.angular_axis_gear_motor_kernel(&prestep, &bodies, 0.25, 4, &impulses, lane_mask(5), .Solve);
	for lane in 0 ..< 5
	{
		testing.expect_value(t, simd.extract(impulses, lane), f32(0));
		reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[0].angular_velocity, lane), {});
		reaction_expect_vector(t, wide.vector3_wide_read_slot(bodies[1].angular_velocity, lane), {});
	}
}
