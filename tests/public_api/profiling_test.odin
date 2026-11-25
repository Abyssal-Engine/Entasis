package public_api_tests

import "core:testing"
import physics "entasis:physics"

@(test)
profiling_is_opt_in_and_returns_existing_stage_snapshot :: proc(t: ^testing.T)
{
	description := small_world_description();
	testing.expect_value(t, description.profiling, false);
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	enabled, enabled_status := physics.world_profile_enabled(&world);
	testing.expect_value(t, enabled_status, physics.Status.Ok);
	testing.expect_value(t, enabled, false);
	_, snapshot_status := physics.world_profile_snapshot(&world);
	testing.expect_value(t, snapshot_status, physics.Status.Invalid_Description);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);

	description.profiling = true;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok);
	snapshot, status := physics.world_profile_snapshot(&world);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, snapshot.step_index, u64(1));
	testing.expect(t, snapshot.trace_count > 0);
	testing.expect(t, snapshot.stage_counts[physics.Profile_Stage.Timestep] > 0);
	testing.expect(t, snapshot.stage_durations_nanoseconds[physics.Profile_Stage.Timestep] > 0);
	testing.expect_value(t, physics.profile_stage_text(.Timestep), "timestep");
}

@(test)
world_stats_reports_pointer_free_storage_counts :: proc(t: ^testing.T)
{
	world: physics.World;
	description := small_world_description();
	description.gravity = {};
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	shape, shape_status := physics.shape_add(&world, physics.sphere(0.5));
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return;
	}
	_, static_status := physics.static_add(
		&world,
		physics.static_body(shape, physics.pose({0, -2, 0})),
		.None,
	);
	if !testing.expect_value(t, static_status, physics.Status.Ok)
	{
		return;
	}
	inertia, inertia_status := physics.shape_registered_inertia(&world, shape, 1);
	if !testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}
	a, a_status := physics.body_add(
		&world,
		physics.body_dynamic(shape, inertia, physics.pose({-1, 0, 0}), {}, physics.body_activity(-1, 255)),
	);
	b, b_status := physics.body_add(
		&world,
		physics.body_dynamic(shape, inertia, physics.pose({1, 0, 0}), {}, physics.body_activity(-1, 255)),
	);
	if !testing.expect_value(t, a_status, physics.Status.Ok) ||
		!testing.expect_value(t, b_status, physics.Status.Ok)
	{
		return;
	}
	_, constraint_status := physics.constraint_add_2(
		&world,
		a,
		b,
		physics.Center_Distance_Constraint{
			target_distance=2,
			spring_settings=physics.spring_settings(30, 1),
		},
	);
	if !testing.expect_value(t, constraint_status, physics.Status.Ok)
	{
		return;
	}

	stats, status := physics.world_stats(&world);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, stats.step_index, u64(0));
	testing.expect_value(t, stats.active_bodies, 2);
	testing.expect_value(t, stats.sleeping_bodies, 0);
	testing.expect_value(t, stats.statics, 1);
	testing.expect_value(t, stats.active_constraints, 1);
	testing.expect_value(t, stats.sleeping_constraints, 0);
	testing.expect_value(t, stats.registered_shapes, 1);
	testing.expect(t, stats.registered_shape_types >= 5);
}
