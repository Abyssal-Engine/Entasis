package precision_callbacks_tests

import math "entasis:math"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
global_planetary_gravity_has_independent_one_axis_oracle :: proc(t: ^testing.T)
{
	for origin in ([4]f64{0, 1e3, 1e6, 1e9})
	{
		policy: physics.Global_Planetary_Gravity_Policy = physics.planetary_gravity_policy_global({origin + 0.125, -origin + 0.25, origin - 0.125}, 32);
		testing.expect_value(t, physics.planetary_gravity_global_initialize(&policy, nil), physics.Status.Ok);
		testing.expect_value(t, physics.planetary_gravity_global_prepare(&policy, 0.015625), physics.Status.Ok);
		for axis in 0 ..< 3
		{
			positions: physics.Global_Position_Bundle;
			radii: [8]f64 = {0, 0.001953125, -0.001953125, 0.5, 1, 2.001953125, -3.001953125, 6.4e6};
			for lane in 0 ..< 8
			{
				positions[lane] = policy.center;
				switch axis
				{
					case 0: positions[lane].x += radii[lane];
					case 1: positions[lane].y += radii[lane];
					case 2: positions[lane].z += radii[lane];
				}
			}
			velocity: simulation.Body_Velocity_Wide;
			physics.planetary_gravity_global_velocity(&policy, {}, &positions, {}, {}, wide.I32x8(-1), 0, wide.F32x8(0.015625), &velocity);
			for lane in 0 ..< 8
			{
				r: f64 = radii[lane];
				expected: f64 = -0.5 * r;
				if abs(r) > 1
				{
					expected = -0.5 / (r * r);
					if r < 0
					{
						expected = -expected;
					}
				}
				actual: math.Vector3 = wide.vector3_wide_read_slot(velocity.linear, lane);
				components: [3]f32 = {actual.x, actual.y, actual.z};
				testing.expectf(t, abs(f64(components[axis]) - expected) <= max(1e-20, abs(expected) * 1e-6),
					"origin %v axis %v radius %v actual %v expected %v", origin, axis, r, components[axis], expected);
				for other in 0 ..< 3
				{
					if other != axis
					{
						testing.expect_value(t, components[other], f32(0));
					}
				}
			}
		}
	}
}

@(test)
global_planetary_gravity_masks_and_extreme_finite_coordinates :: proc(t: ^testing.T)
{
	limit: f64 = f64(f32(core_math.F32_MAX));
	policy: physics.Global_Planetary_Gravity_Policy = physics.planetary_gravity_policy_global({-limit, -limit, -limit}, 1);
	testing.expect_value(t, physics.planetary_gravity_global_initialize(&policy, nil), physics.Status.Ok);
	testing.expect_value(t, physics.planetary_gravity_global_prepare(&policy, 1), physics.Status.Ok);
	for bits in 0 ..< 256
	{
		positions: physics.Global_Position_Bundle;
		masks: [8]i32;
		for lane in 0 ..< 8
		{
			positions[lane] = {core_math.nan_f64(), core_math.nan_f64(), core_math.nan_f64()};
			if bits & (1 << uint(lane)) != 0
			{
				positions[lane] = {limit, limit, limit};
				masks[lane] = -1;
			}
		}
		velocity: simulation.Body_Velocity_Wide = {linear=wide.vector3_wide_broadcast({1, 2, 3}), angular=wide.vector3_wide_broadcast({4, 5, 6})};
		prior: simulation.Body_Velocity_Wide = velocity;
		physics.planetary_gravity_global_velocity(&policy, {}, &positions, {}, {}, transmute(wide.I32x8)masks, 0, wide.F32x8(1), &velocity);
		for lane in 0 ..< 8
		{
			testing.expect_value(t, wide.vector3_wide_read_slot(velocity.linear, lane), wide.vector3_wide_read_slot(prior.linear, lane));
			testing.expect_value(t, wide.vector3_wide_read_slot(velocity.angular, lane), wide.vector3_wide_read_slot(prior.angular, lane));
		}
	}
}

@(test)
global_planetary_steps_match_near_world_across_workers_and_origin_shift :: proc(t: ^testing.T)
{
	for workers in ([2]i32{1, 4})
	{
		for substeps in ([2]i32{1, 4})
		{
			policies: [2]physics.Global_Planetary_Gravity_Policy;
			scenes: [2]Scene;
			bodies: [2][17]physics.Body_Handle;
			for variant in 0 ..< 2
			{
				origin: f64 = f64(variant) * 1e9;
				policies[variant] = physics.planetary_gravity_policy_global({origin + 0.125, -origin + 0.25, origin - 0.125}, 1, 0.02, 0.01);
				callbacks: physics.Pose_Callbacks = physics.pose_policy_planetary_global(&policies[variant]);
				callbacks.allow_substeps_for_unconstrained = .Enabled;
				scene_initialize(t, &scenes[variant], substeps=substeps, workers=workers, callbacks=callbacks);
				for index in 0 ..< 17
				{
					bodies[variant][index] = add_body(t, &scenes[variant], {origin + 2.126953125 + f64(index) / 8, -origin + 0.25, origin - 0.125}, {});
				}
			}
			for frame in 0 ..< 128
			{
				if frame == 64
				{
					testing.expect_value(t, simulation.simulation_translate_origin(scenes[1].simulation, {1e9, -1e9, 1e9}), physics.Status.Ok);
					policies[1].center.x -= 1e9;
					policies[1].center.y += 1e9;
					policies[1].center.z -= 1e9;
				}
				for variant in 0 ..< 2
				{
					testing.expect_value(t, physics.world_step(&scenes[variant].world, 0.00390625), physics.Status.Ok);
				}
				for index in 0 ..< 17
				{
					a, b: physics.Global_Pose;
					va, vb: physics.Body_Description;
					status: physics.Status;
					a, status = physics.body_get_global_pose(&scenes[0].world, bodies[0][index]);
					testing.expect_value(t, status, physics.Status.Ok);
					b, status = physics.body_get_global_pose(&scenes[1].world, bodies[1][index]);
					testing.expect_value(t, status, physics.Status.Ok);
					va, status = physics.body_get(&scenes[0].world, bodies[0][index]);
					testing.expect_value(t, status, physics.Status.Ok);
					vb, status = physics.body_get(&scenes[1].world, bodies[1][index]);
					testing.expect_value(t, status, physics.Status.Ok);
					testing.expect(t, abs((a.position.x - policies[0].center.x) - (b.position.x - policies[1].center.x)) < 1e-4);
					testing.expect(t, abs(va.velocity.linear.x - vb.velocity.linear.x) < 1e-5);
					testing.expect_value(t, a.position.y - policies[0].center.y, b.position.y - policies[1].center.y);
					testing.expect_value(t, a.position.z - policies[0].center.z, b.position.z - policies[1].center.z);
				}
			}
			for variant in 0 ..< 2
			{
				scene_dispose(t, &scenes[variant]);
			}
		}
	}
}
