package public_api_tests


import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

view_world_description :: proc() -> physics.World_Description
{
	description := physics.world_description_default();
	description.gravity = {};
	description.capacity = {
		bodies=8,
		statics=4,
		inactive_body_sets=4,
		shapes_per_type=4,
		constraints=16,
		initial_constraints_per_type_batch=4,
		minimum_constraints_per_body=4,
		broad_phase_candidates=32,
		pairs=32,
		collision_child_pairs=32,
		inactive_pairs=16,
		pending_pairs_per_worker=8,
	};
	return description;
}

view_body_description :: proc(position: physics.Vector3, sleep_threshold: f32 = -1) -> physics.Body_Description
{
	return physics.body_shapeless(
		physics.Body_Inertia{
			inverse_inertia_tensor={xx=1, yy=1, zz=1},
			inverse_mass=1,
		},
		physics.pose(position),
		{},
		physics.body_activity(sleep_threshold, 1),
	);
}

view_low_level_simulation :: proc "contextless" (world: physics.World) -> ^simulation.Simulation
{
	return (^simulation.Simulation)(rawptr(world));
}

@(test)
direct_views_match_dense_low_level_storage_without_copy :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, view_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	first, first_status := physics.body_add(
		&world, view_body_description({1, 2, 3}),
	);
	if !testing.expect_value(t, first_status, physics.Status.Ok)
	{
		return;
	}
	second, second_status := physics.body_add(
		&world, view_body_description({4, 5, 6}),
	);
	if !testing.expect_value(t, second_status, physics.Status.Ok)
	{
		return;
	}

	box_shape, shape_status := physics.shape_add(&world, physics.box(2, 2, 2));
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return;
	}
	static_handle, static_status := physics.static_add(
		&world, physics.static_body(box_shape, physics.pose({0, -1, 0})), .None,
	);
	if !testing.expect_value(t, static_status, physics.Status.Ok)
	{
		return;
	}

	body_view, body_status := physics.active_body_view(&world);
	if !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return;
	}
	static_values, static_view_status := physics.static_view(&world);
	if !testing.expect_value(t, static_view_status, physics.Status.Ok)
	{
		return;
	}

	simulation_value := view_low_level_simulation(world);
	active := &simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
	testing.expect(t, body_view.handles == active.index_to_handle.memory);
	testing.expect(t, body_view.dynamics == active.dynamics_state.memory);
	testing.expect(t, body_view.collidables == active.collidables.memory);
	testing.expect(t, body_view.activity == active.activity.memory);
	testing.expect_value(t, body_view.count, active.count);
	testing.expect(t, physics.body_view_valid(&world, body_view));

	testing.expect(t, static_values.handles == simulation_value.statics.index_to_handle.memory);
	testing.expect(t, static_values.records == simulation_value.statics.statics.memory);
	testing.expect_value(t, static_values.count, simulation_value.statics.count);
	testing.expect(t, physics.static_view_valid(&world, static_values));

	first_row, first_row_ok := physics.active_body_row(body_view, 0);
	if !testing.expect(t, first_row_ok)
	{
		return;
	}
	testing.expect_value(t, first_row.handle, first);
	testing.expect(t, first_row.dynamics == &body_view.dynamics[0]);
	testing.expect(t, first_row.collidable == &body_view.collidables[0]);
	testing.expect(t, first_row.activity == &body_view.activity[0]);
	_, invalid_body_row := physics.active_body_row(body_view, body_view.count);
	testing.expect(t, !invalid_body_row);

	second_index := 0;
	for index in 0 ..< body_view.count
	{
		if body_view.handles[index] == second
		{
			second_index = index;
			break;
		}
	}
	body_view.dynamics[second_index].motion.velocity = physics.velocity(
		{7, 8, 9}, {1, 2, 3},
	);
	body_view.activity[second_index].sleep_threshold = 0.25;
	second_state, get_status := physics.body_get(&world, second);
	if !testing.expect_value(t, get_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(
		t, second_state.velocity, physics.velocity({7, 8, 9}, {1, 2, 3}),
	);
	testing.expect_value(t, second_state.activity.sleep_threshold, f32(0.25));
	testing.expect(t, physics.body_view_valid(&world, body_view));

	static_row, static_row_ok := physics.static_view_row(static_values, 0);
	if !testing.expect(t, static_row_ok)
	{
		return;
	}
	testing.expect_value(t, static_row.handle, static_handle);
	testing.expect(t, static_row.record == &static_values.records[0]);
	_, invalid_static_row := physics.static_view_row(static_values, static_values.count);
	testing.expect(t, !invalid_static_row);
}

@(test)
view_epoch_invalidates_all_views_at_facade_mutation_boundaries :: proc(t: ^testing.T)
{
	world: physics.World;
	description := view_world_description();
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	first, first_status := physics.body_add(&world, view_body_description({0, 1, 0}));
	if !testing.expect_value(t, first_status, physics.Status.Ok)
	{
		return;
	}
	shape, shape_status := physics.shape_add(&world, physics.box(1, 1, 1));
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return;
	}
	ground, ground_status := physics.static_add(
		&world, physics.static_body(shape, physics.pose({0, -1, 0})), .None,
	);
	if !testing.expect_value(t, ground_status, physics.Status.Ok)
	{
		return;
	}

	body_view, _ := physics.active_body_view(&world);
	static_values, _ := physics.static_view(&world);
	_, add_status := physics.body_add(&world, view_body_description({1, 1, 0}));
	testing.expect_value(t, add_status, physics.Status.Ok);
	testing.expect(t, !physics.body_view_valid(&world, body_view));
	testing.expect(t, !physics.static_view_valid(&world, static_values));

	body_view, _ = physics.active_body_view(&world);
	static_values, _ = physics.static_view(&world);
	state, get_status := physics.body_get(&world, first);
	if !testing.expect_value(t, get_status, physics.Status.Ok)
	{
		return;
	}
	state.velocity = physics.velocity({2, 0, 0});
	testing.expect_value(t, physics.body_apply(&world, first, state), physics.Status.Ok);
	testing.expect(t, !physics.body_view_valid(&world, body_view));
	testing.expect(t, !physics.static_view_valid(&world, static_values));

	body_view, _ = physics.active_body_view(&world);
	static_values, _ = physics.static_view(&world);
	static_state, static_get_status := physics.static_get(&world, ground);
	if !testing.expect_value(t, static_get_status, physics.Status.Ok)
	{
		return;
	}
	static_state.pose = physics.pose({0, -2, 0});
	testing.expect_value(
		t, physics.static_apply(&world, ground, static_state, .None), physics.Status.Ok,
	);
	testing.expect(t, !physics.body_view_valid(&world, body_view));
	testing.expect(t, !physics.static_view_valid(&world, static_values));

	body_view, _ = physics.active_body_view(&world);
	static_values, _ = physics.static_view(&world);
	grown := description.capacity;
	grown.bodies = 32;
	grown.statics = 16;
	testing.expect_value(t, physics.world_ensure_capacity(&world, grown), physics.Status.Ok);
	testing.expect(t, !physics.body_view_valid(&world, body_view));
	testing.expect(t, !physics.static_view_valid(&world, static_values));

	body_view, _ = physics.active_body_view(&world);
	static_values, _ = physics.static_view(&world);
	testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok);
	testing.expect(t, !physics.body_view_valid(&world, body_view));
	testing.expect(t, !physics.static_view_valid(&world, static_values));

	body_view, _ = physics.active_body_view(&world);
	static_values, _ = physics.static_view(&world);
	testing.expect_value(t, physics.body_remove(&world, first), physics.Status.Ok);
	testing.expect(t, !physics.body_view_valid(&world, body_view));
	testing.expect(t, !physics.static_view_valid(&world, static_values));

	body_view, _ = physics.active_body_view(&world);
	static_values, _ = physics.static_view(&world);
	testing.expect_value(t, physics.static_remove(&world, ground, .None), physics.Status.Ok);
	testing.expect(t, !physics.body_view_valid(&world, body_view));
	testing.expect(t, !physics.static_view_valid(&world, static_values));

	body_view, _ = physics.active_body_view(&world);
	static_values, _ = physics.static_view(&world);
	testing.expect_value(t, physics.world_clear(&world), physics.Status.Ok);
	testing.expect(t, !physics.body_view_valid(&world, body_view));
	testing.expect(t, !physics.static_view_valid(&world, static_values));
}

@(test)
active_view_excludes_sleeping_bodies_and_reacquires_after_awakening :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, view_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	handle, add_status := physics.body_add(
		&world, view_body_description({}, 100),
	);
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}
	before_sleep, before_status := physics.active_body_view(&world);
	if !testing.expect_value(t, before_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, before_sleep.count, 1);

	for _ in 0 ..< 4
	{
		if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
		{
			return;
		}
	}
	testing.expect(t, !physics.body_view_valid(&world, before_sleep));
	sleeping_view, sleeping_status := physics.active_body_view(&world);
	if !testing.expect_value(t, sleeping_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, sleeping_view.count, 0);

	testing.expect_value(
		t, physics.body_set_velocity(&world, handle, physics.velocity({1, 0, 0})),
		physics.Status.Ok,
	);
	testing.expect(t, !physics.body_view_valid(&world, sleeping_view));
	awake_view, awake_status := physics.active_body_view(&world);
	if !testing.expect_value(t, awake_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, awake_view.count, 1);
	testing.expect_value(t, awake_view.handles[0], handle);
}

@(test)
disposed_or_stepping_world_rejects_direct_view_acquisition :: proc(t: ^testing.T)
{
	world: physics.World;
	_, disposed_body := physics.active_body_view(&world);
	_, disposed_static := physics.static_view(&world);
	testing.expect_value(t, disposed_body, physics.Status.Disposed);
	testing.expect_value(t, disposed_static, physics.Status.Disposed);

	if !testing.expect_value(
		t, physics.world_init(&world, view_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	idle_view, idle_status := physics.active_body_view(&world);
	if !testing.expect_value(t, idle_status, physics.Status.Ok)
	{
		return;
	}
	simulation_value := view_low_level_simulation(world);
	simulation_value.state = .Stepping;
	_, stepping_body := physics.active_body_view(&world);
	_, stepping_static := physics.static_view(&world);
	testing.expect_value(t, stepping_body, physics.Status.Invalid_Argument);
	testing.expect_value(t, stepping_static, physics.Status.Invalid_Argument);
	simulation_value.state = .Ready;
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	testing.expect(t, !physics.body_view_valid(&world, idle_view));
}

when simulation.PRECISION_MODE == .Double_Coordinates
{
	Direct_Position_Stage :: enum u8
	{
		Step,
		Predict,
		Sleep,
		Collision,
		Solve,
		Optimize,
	}

	direct_position_stage :: proc(world: ^physics.World, simulation_value: ^simulation.Simulation, stage: Direct_Position_Stage) -> physics.Status
	{
		switch stage
		{
			case .Step:
				return physics.world_step(world, 1.0 / 60);
			case .Predict:
				return simulation.simulation_predict_bounding_boxes(simulation_value, 1.0 / 60);
			case .Sleep:
				return simulation.simulation_sleep(simulation_value);
			case .Collision:
				return simulation.simulation_collision_detection(simulation_value, 1.0 / 60);
			case .Solve:
				return simulation.simulation_solve(simulation_value, 1.0 / 60);
			case .Optimize:
				return simulation.simulation_incrementally_optimize_data_structures(simulation_value);
		}
		return .Invalid_Argument;
	}

	@(test)
	direct_motion_positions_publish_at_stage_boundary :: proc(t: ^testing.T)
	{
		for stage in Direct_Position_Stage
		{
			world: physics.World;
			testing.expect_value(t, physics.world_init(&world, view_world_description()), physics.Status.Ok);
			shape: physics.Shape_Handle;
			status: physics.Status;
			shape, status = physics.shape_add(&world, physics.sphere(0.5));
			testing.expect_value(t, status, physics.Status.Ok);
			handles: [3]physics.Body_Handle;
			positions: [3]physics.Global_Position = {{1e9 + 0.002, 0, 0}, {1e9 + 2.002, 0, 0}, {1e9 + 4.002, 0, 0}};
			for index in 0 ..< len(handles)
			{
				description: physics.Body_Description = view_body_description({});
				if index == 0
				{
					description.collidable = physics.collidable(shape);
				}
				handles[index], status = physics.body_add_global(&world, description, positions[index]);
				testing.expect_value(t, status, physics.Status.Ok);
			}
			simulation_value: ^simulation.Simulation = view_low_level_simulation(world);
			active: ^simulation.Body_Set = &simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
			active.dynamics_state.memory[0].motion.pose.position = {32, 0, 0};
			active.dynamics_state.memory[1].motion.pose.position = {f32(transmute(f32)u32(0x7fc00000)), 0, 0};
			testing.expect_value(t, direct_position_stage(&world, simulation_value, stage), physics.Status.Invalid_Argument);
			for index in 0 ..< len(handles)
			{
				pose: physics.Global_Pose;
				pose, status = physics.body_get_global_pose(&world, handles[index]);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, pose.position, positions[index]);
			}
			testing.expect(t, active.dynamics_state.memory[1].motion.pose.position.x != active.dynamics_state.memory[1].motion.pose.position.x);
			active.dynamics_state.memory[1].motion.pose.position = {64, 0, 0};
			testing.expect_value(t, direct_position_stage(&world, simulation_value, stage), physics.Status.Ok);
			positions[0] = {32, 0, 0};
			positions[1] = {64, 0, 0};
			for index in 0 ..< len(handles)
			{
				pose: physics.Global_Pose;
				pose, status = physics.body_get_global_pose(&world, handles[index]);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, pose.position, positions[index]);
			}
			testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		}
	}
}
