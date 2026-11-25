package public_api_tests

import math "entasis:math"

import core_math "core:math"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

body_static_world_description :: proc() -> physics.World_Description
{
	description := small_world_description();
	description.gravity = {};
	return description;
}

@(test)
body_and_static_factories_match_low_level_descriptions :: proc(t: ^testing.T)
{
	shape, shape_status := simulation.typed_index_create(simulation.BOX_TYPE_ID, 7);
	if !testing.expect_value(t, shape_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	body_pose := physics.pose({1, 2, 3});
	body_velocity := physics.velocity({4, 5, 6}, {7, 8, 9});
	activity := physics.body_activity(0.25, 12);
	inertia := physics.Body_Inertia{
		inverse_inertia_tensor={xx=1, yy=2, zz=3},
		inverse_mass=0.5,
	};
	body_collidable := physics.collidable(shape);

	testing.expect_value(
		t, body_pose,
		simulation.Rigid_Pose{orientation=math.quaternion_identity(), position={1, 2, 3}},
	);
	testing.expect_value(
		t, body_velocity,
		simulation.Body_Velocity{linear={4, 5, 6}, angular={7, 8, 9}},
	);
	testing.expect_value(
		t, activity,
		simulation.Body_Activity_Description{
			sleep_threshold=0.25,
			minimum_timestep_count_under_threshold=12,
		},
	);
	testing.expect_value(
		t, body_collidable,
		simulation.Collidable_Description{
			shape=shape,
			continuity={mode=.Passive},
			minimum_speculative_margin=0,
			maximum_speculative_margin=f32(core_math.F32_MAX),
		},
	);

	dynamic_description := physics.body_dynamic(shape, inertia, body_pose, body_velocity, activity);
	testing.expect_value(
		t, dynamic_description,
		simulation.Body_Description{
			pose=body_pose,
			velocity=body_velocity,
			local_inertia=inertia,
			collidable=body_collidable,
			activity=activity,
		},
	);

	kinematic_description := physics.body_kinematic(shape, body_pose, body_velocity, activity);
	testing.expect_value(
		t, kinematic_description,
		simulation.Body_Description{
			pose=body_pose,
			velocity=body_velocity,
			local_inertia={},
			collidable=body_collidable,
			activity=activity,
		},
	);

	shapeless := physics.body_shapeless(inertia, body_pose, body_velocity, activity);
	testing.expect_value(
		t, shapeless,
		simulation.Body_Description{
			pose=body_pose,
			velocity=body_velocity,
			local_inertia=inertia,
			collidable={},
			activity=activity,
		},
	);

	static_description := physics.static_body(shape, body_pose);
	testing.expect_value(
		t, static_description,
		simulation.Static_Description{pose=body_pose, shape=shape, continuity={}},
	);
}

@(test)
body_creation_snapshots_mutation_and_removal_use_qualified_paths :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, body_static_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	box_a := physics.box(1, 2, 3);
	shape_a, shape_a_status := physics.shape_add(&world, box_a);
	if !testing.expect_value(t, shape_a_status, physics.Status.Ok)
	{
		return;
	}
	box_b := physics.box(2, 2, 2);
	shape_b, shape_b_status := physics.shape_add(&world, box_b);
	if !testing.expect_value(t, shape_b_status, physics.Status.Ok)
	{
		return;
	}
	inertia, inertia_status := physics.shape_inertia(box_a, 2);
	if !testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}

	description := physics.body_dynamic(
		shape_a,
		inertia,
		physics.pose({0, 3, 0}),
		physics.velocity({1, 0, 0}),
		physics.body_activity(-1, 255),
	);
	handle, add_status := physics.body_add(&world, description);
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}

	state, get_status := physics.body_get(&world, handle);
	testing.expect_value(t, get_status, physics.Status.Ok);
	testing.expect_value(t, state, description);

	updated_velocity := physics.velocity({2, 3, 4}, {5, 6, 7});
	testing.expect_value(
		t, physics.body_set_velocity(&world, handle, updated_velocity), physics.Status.Ok,
	);
	state, get_status = physics.body_get(&world, handle);
	testing.expect_value(t, get_status, physics.Status.Ok);
	testing.expect_value(t, state.velocity, updated_velocity);

	updated_pose := physics.pose({4, 5, 6}, {0, 0, 0, 1});
	testing.expect_value(t, physics.body_set_pose(&world, handle, updated_pose), physics.Status.Ok);
	updated_activity := physics.body_activity(0.5, 7);
	testing.expect_value(
		t, physics.body_set_activity(&world, handle, updated_activity), physics.Status.Ok,
	);
	testing.expect_value(t, physics.body_set_shape(&world, handle, shape_b), physics.Status.Ok);
	state, get_status = physics.body_get(&world, handle);
	testing.expect_value(t, get_status, physics.Status.Ok);
	testing.expect_value(t, state.pose, updated_pose);
	testing.expect_value(t, state.activity, updated_activity);
	testing.expect_value(t, state.collidable.shape, shape_b);

	// the old shape is released when the body changes shape. the new one remains
	// referenced until body removal
	testing.expect_value(t, physics.shape_remove(&world, shape_a), physics.Status.Ok);
	testing.expect_value(t, physics.shape_remove(&world, shape_b), physics.Status.Shape_In_Use);

	state.velocity = physics.velocity({-1, -2, -3});
	testing.expect_value(t, physics.body_apply(&world, handle, state), physics.Status.Ok);
	state, get_status = physics.body_get(&world, handle);
	testing.expect_value(t, get_status, physics.Status.Ok);
	testing.expect_value(t, state.velocity.linear, physics.Vector3{-1, -2, -3});

	testing.expect_value(t, physics.body_remove(&world, handle), physics.Status.Ok);
	_, removed_status := physics.body_get(&world, handle);
	testing.expect_value(t, removed_status, physics.Status.Not_Found);
	testing.expect_value(t, physics.body_remove(&world, handle), physics.Status.Not_Found);
	testing.expect_value(t, physics.shape_remove(&world, shape_b), physics.Status.Ok);
}

@(test)
numeric_body_handle_reuse_preserves_generation_contract :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, body_static_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	inertia := physics.Body_Inertia{
		inverse_inertia_tensor={xx=1, yy=1, zz=1},
		inverse_mass=1,
	};
	first, first_status := physics.body_add(
		&world,
		physics.body_shapeless(inertia, physics.pose({1, 0, 0}), {}, physics.body_activity(-1, 255)),
	);
	if !testing.expect_value(t, first_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.body_remove(&world, first), physics.Status.Ok);
	_, stale_status := physics.body_get(&world, first);
	testing.expect_value(t, stale_status, physics.Status.Not_Found);

	second, second_status := physics.body_add(
		&world,
		physics.body_shapeless(inertia, physics.pose({2, 0, 0}), {}, physics.body_activity(-1, 255)),
	);
	if !testing.expect_value(t, second_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, second, first);
	state, reused_status := physics.body_get(&world, first);
	testing.expect_value(t, reused_status, physics.Status.Ok);
	testing.expect_value(t, state.pose.position, physics.Vector3{2, 0, 0});
}

@(test)
static_creation_mutation_and_removal_use_explicit_awakening_policy :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, body_static_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	shape_a, shape_a_status := physics.shape_add(&world, physics.box(4, 1, 4));
	if !testing.expect_value(t, shape_a_status, physics.Status.Ok)
	{
		return;
	}
	shape_b, shape_b_status := physics.shape_add(&world, physics.sphere(1));
	if !testing.expect_value(t, shape_b_status, physics.Status.Ok)
	{
		return;
	}

	description := physics.static_body(shape_a, physics.pose({0, -0.5, 0}));
	handle, add_status := physics.static_add(&world, description, .None);
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}
	state, get_status := physics.static_get(&world, handle);
	testing.expect_value(t, get_status, physics.Status.Ok);
	testing.expect_value(t, state, description);

	updated_pose := physics.pose({1, 2, 3});
	testing.expect_value(
		t, physics.static_set_pose(&world, handle, updated_pose, .None), physics.Status.Ok,
	);
	testing.expect_value(
		t, physics.static_set_shape(&world, handle, shape_b, .Overlaps), physics.Status.Ok,
	);
	continuity := physics.Continuous_Detection{mode=.Passive};
	testing.expect_value(
		t, physics.static_set_continuity(&world, handle, continuity, .None), physics.Status.Ok,
	);
	state, get_status = physics.static_get(&world, handle);
	testing.expect_value(t, get_status, physics.Status.Ok);
	testing.expect_value(t, state.pose, updated_pose);
	testing.expect_value(t, state.shape, shape_b);
	testing.expect_value(t, state.continuity, continuity);

	testing.expect_value(t, physics.shape_remove(&world, shape_a), physics.Status.Ok);
	testing.expect_value(t, physics.shape_remove(&world, shape_b), physics.Status.Shape_In_Use);

	state.pose = physics.pose({4, 5, 6});
	testing.expect_value(
		t, physics.static_apply(&world, handle, state, .Overlaps), physics.Status.Ok,
	);
	testing.expect_value(t, physics.static_remove(&world, handle, .None), physics.Status.Ok);
	_, removed_status := physics.static_get(&world, handle);
	testing.expect_value(t, removed_status, physics.Status.Not_Found);
	testing.expect_value(t, physics.shape_remove(&world, shape_b), physics.Status.Ok);

	invalid_policy := physics.Awakening_Policy(255);
	_, invalid_add := physics.static_add(&world, description, invalid_policy);
	testing.expect_value(t, invalid_add, physics.Status.Invalid_Argument);
}

@(test)
body_snapshot_and_mutation_remain_valid_after_sleep_transition :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, body_static_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	inertia := physics.Body_Inertia{
		inverse_inertia_tensor={xx=1, yy=1, zz=1},
		inverse_mass=1,
	};
	description := physics.body_shapeless(
		inertia,
		physics.pose({0, 0, 0}),
		{},
		physics.body_activity(100, 1),
	);
	handle, add_status := physics.body_add(&world, description);
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}

	// the timestep may move the body into an inactive set. handle-based snapshots
	// and complete body mutations must still resolve it
	for _ in 0 ..< 4
	{
		if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
		{
			return;
		}
	}
	state, get_status := physics.body_get(&world, handle);
	if !testing.expect_value(t, get_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, state.pose.position, physics.Vector3{});

	testing.expect_value(
		t,
		physics.body_set_velocity(&world, handle, physics.velocity({1, 0, 0})),
		physics.Status.Ok,
	);
	if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
	{
		return;
	}
	state, get_status = physics.body_get(&world, handle);
	if !testing.expect_value(t, get_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, state.pose.position.x > 0);
}

@(test)
disposed_world_rejects_body_and_static_lifecycle_calls :: proc(t: ^testing.T)
{
	world: physics.World;
	body_description := physics.body_shapeless(
		physics.Body_Inertia{inverse_mass=1},
		physics.pose(),
	);
	static_description := physics.static_body(
		physics.shape_handle_invalid(),
		physics.pose(),
	);

	_, body_add_status := physics.body_add(&world, body_description);
	testing.expect_value(t, body_add_status, physics.Status.Disposed);
	_, body_get_status := physics.body_get(&world, physics.body_handle_invalid());
	testing.expect_value(t, body_get_status, physics.Status.Disposed);
	testing.expect_value(
		t,
		physics.body_apply(&world, physics.body_handle_invalid(), body_description),
		physics.Status.Disposed,
	);
	testing.expect_value(
		t,
		physics.body_remove(&world, physics.body_handle_invalid()),
		physics.Status.Disposed,
	);

	_, static_add_status := physics.static_add(&world, static_description, .None);
	testing.expect_value(t, static_add_status, physics.Status.Disposed);
	_, static_get_status := physics.static_get(&world, physics.static_handle_invalid());
	testing.expect_value(t, static_get_status, physics.Status.Disposed);
	testing.expect_value(
		t,
		physics.static_apply(
		&world,
		physics.static_handle_invalid(),
		static_description,
		.None,
	),
		physics.Status.Disposed,
	);
	testing.expect_value(
		t,
		physics.static_remove(&world, physics.static_handle_invalid(), .None),
		physics.Status.Disposed,
	);
}

@(test)
body_mobility_changes_retire_live_contact_cache :: proc(t: ^testing.T)
{
	for counterpart in ([3]simulation.Body_Mobility{.Static, .Kinematic, .Dynamic})
	{
		for hold_steps in 0 ..< 2
		{
			world: physics.World;
			if !testing.expect_value(t, physics.world_init(&world, body_static_world_description()), physics.Status.Ok)
			{
				return;
			}
			defer physics.world_destroy(&world);
			shape, shaped := physics.shape_add(&world, physics.sphere(1));
			if !testing.expect_value(t, shaped, physics.Status.Ok)
			{
				return;
			}
			inertia: physics.Body_Inertia = {inverse_mass=1};
			activity: physics.Activity_Description = physics.body_activity(-1, 255);
			driven, added := physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose(), activity=activity));
			if !testing.expect_value(t, added, physics.Status.Ok)
			{
				return;
			}
			obstacle_pose: physics.Rigid_Pose = physics.pose({1.5, 0, 0});
			switch counterpart
			{
			case .Static: _, added = physics.static_add(&world, physics.static_body(shape, obstacle_pose), .None);
			case .Kinematic: _, added = physics.body_add(&world, physics.body_kinematic(shape, obstacle_pose, activity=activity));
			case .Dynamic: _, added = physics.body_add(&world, physics.body_dynamic(shape, inertia, obstacle_pose, activity=activity));
			}
			survivor, survivor_status := physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({10, 0, 0}), activity=activity));
			fixed, fixed_status := physics.static_add(&world, physics.static_body(shape, physics.pose({11.5, 0, 0})), .None);
			servo: physics.One_Body_Linear_Servo = {spring_settings=physics.spring_settings(60, 1), servo_settings=physics.servo_settings(3, 0, 5000)};
			drive, driving := physics.constraint_add_1(&world, driven, servo);
			if !testing.expect_value(t, added, physics.Status.Ok) || !testing.expect_value(t, survivor_status, physics.Status.Ok) ||
				!testing.expect_value(t, fixed_status, physics.Status.Ok) || !testing.expect_value(t, driving, physics.Status.Ok) ||
				!testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok)
			{
				return;
			}
			data, borrowed := physics.world_borrow_simulation(&world);
			if !testing.expect_value(t, borrowed, physics.Status.Ok)
			{
				return;
			}
			cache: ^simulation.Pair_Cache = &data.narrow_phase.pair_cache;
			if !testing.expect_value(t, cache.mapping.count, 2)
			{
				return;
			}
			moving_ref, _ := simulation.collidable_reference_body(.Dynamic, survivor);
			fixed_ref, _ := simulation.collidable_reference_static(fixed);
			surviving_pair: simulation.Collidable_Pair = simulation.collidable_pair_create(moving_ref, fixed_ref);
			index: int = simulation.pair_cache_index_of(cache, surviving_pair);
			if !testing.expect(t, index >= 0)
			{
				return;
			}
			unrelated: physics.Constraint_Handle = cache.mapping.values.memory[index].constraint_handle;
			contact: physics.Constraint_Handle = cache.mapping.values.memory[1-index].constraint_handle;
			held, read := physics.body_get(&world, driven);
			held.local_inertia, held.velocity = {}, {};
			if !testing.expect_value(t, read, physics.Status.Ok) || !testing.expect_value(t, physics.body_apply(&world, driven, held), physics.Status.Ok)
			{
				return;
			}
			still_dynamic: bool = counterpart == .Dynamic;
			testing.expect_value(t, cache.mapping.count, 2 if still_dynamic else 1);
			testing.expect_value(t, simulation.solver_reference_state(&data.solver, drive), simulation.Reference_State.Missing);
			testing.expect_value(t, simulation.solver_reference_state(&data.solver, contact),
				simulation.Reference_State.Present if still_dynamic else .Missing);
			if hold_steps == 1
			{
				testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok);
				stationary, got := physics.body_get(&world, driven);
				testing.expect_value(t, got, physics.Status.Ok);
				testing.expect_value(t, stationary.pose, held.pose);
				testing.expect_value(t, stationary.velocity, held.velocity);
			}
			held.local_inertia = inertia;
			if !testing.expect_value(t, physics.body_apply(&world, driven, held), physics.Status.Ok)
			{
				return;
			}
			drive, driving = physics.constraint_add_1(&world, driven, servo);
			if !testing.expect_value(t, driving, physics.Status.Ok) || !testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok)
			{
				return;
			}
			testing.expect_value(t, physics.constraint_get(&world, drive, &servo), physics.Status.Ok);
			index = simulation.pair_cache_index_of(cache, surviving_pair);
			if testing.expect(t, index >= 0)
			{
				testing.expect_value(t, cache.mapping.values.memory[index].constraint_handle, unrelated);
			}
			testing.expect_value(t, cache.mapping.count, 2);
			if counterpart == .Static && hold_steps == 1
			{
				body_contact_shape_mutations(t, &world, driven, drive, fixed, unrelated, cache);
			}
		}
	}
}

body_contact_shape_mutations :: proc(t: ^testing.T, world: ^physics.World, body: physics.Body_Handle, drive: physics.Constraint_Handle,
	fixed: physics.Static_Handle, unrelated: physics.Constraint_Handle, cache: ^simulation.Pair_Cache)
{
	replacement, shaped := physics.shape_add(world, physics.sphere(1.1));
	if !testing.expect_value(t, shaped, physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_shape(world, body, replacement), physics.Status.Ok) ||
		!testing.expect_value(t, cache.mapping.count, 1)
	{
		return;
	}
	testing.expect_value(t, cache.mapping.values.memory[0].constraint_handle, unrelated);
	servo: physics.One_Body_Linear_Servo;
	testing.expect_value(t, physics.constraint_get(world, drive, &servo), physics.Status.Ok);
	if !testing.expect_value(t, physics.world_step(world, 1.0/60), physics.Status.Ok) ||
		!testing.expect_value(t, cache.mapping.count, 2) ||
		!testing.expect_value(t, physics.static_set_shape(world, fixed, replacement, .None), physics.Status.Ok) ||
		!testing.expect_value(t, cache.mapping.count, 1)
	{
		return;
	}
	body_contact: physics.Constraint_Handle = cache.mapping.values.memory[0].constraint_handle;
	if !testing.expect_value(t, physics.world_step(world, 1.0/60), physics.Status.Ok) ||
		!testing.expect_value(t, cache.mapping.count, 2) ||
		!testing.expect_value(t, physics.static_remove(world, fixed, .None), physics.Status.Ok) ||
		!testing.expect_value(t, cache.mapping.count, 1)
	{
		return;
	}
	testing.expect_value(t, cache.mapping.values.memory[0].constraint_handle, body_contact);
	testing.expect_value(t, physics.static_remove(world, physics.static_handle_invalid(), .None), physics.Status.Not_Found);
	reused, added := physics.static_add(world, physics.static_body(replacement, physics.pose({40, 0, 0})), .None);
	testing.expect_value(t, added, physics.Status.Ok);
	testing.expect_value(t, reused, fixed);
	testing.expect_value(t, physics.world_step(world, 1.0/60), physics.Status.Ok);
	testing.expect_value(t, cache.mapping.count, 1);
	testing.expect_value(t, physics.constraint_get(world, drive, &servo), physics.Status.Ok);
}

when simulation.PRECISION_MODE == .Double_Coordinates
{
	@(test)
	legacy_bounds_enclose_high_positions :: proc(t: ^testing.T)
	{
		world: physics.World;
		testing.expect_value(t, physics.world_init(&world, body_static_world_description()), physics.Status.Ok);
		defer physics.world_destroy(&world);
		shape: physics.Shape_Handle;
		status: physics.Status;
		shape, status = physics.shape_add(&world, physics.sphere(0.5));
		testing.expect_value(t, status, physics.Status.Ok);
		position: physics.Global_Position = {1e9 + 0.002, -1e9 - 0.002, 1e9 + 0.002};
		body: physics.Body_Handle;
		body, status = physics.body_add_global(&world, physics.body_kinematic(shape, physics.pose()), position);
		testing.expect_value(t, status, physics.Status.Ok);
		fixed: physics.Static_Handle;
		fixed, status = physics.static_add_global(&world, physics.static_body(shape, physics.pose()), position, .None);
		testing.expect_value(t, status, physics.Status.Ok);
		for kind in 0 ..< 2
		{
			bounds: physics.Bounding_Box;
			if kind == 0
			{
				bounds, status = physics.body_bounds(&world, body);
			}
			else
			{
				bounds, status = physics.static_bounds(&world, fixed);
			}
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect(t, f64(bounds.min.x) <= position.x - 0.5 && f64(bounds.max.x) >= position.x + 0.5);
			testing.expect(t, f64(bounds.min.y) <= position.y - 0.5 && f64(bounds.max.y) >= position.y + 0.5);
			testing.expect(t, f64(bounds.min.z) <= position.z - 0.5 && f64(bounds.max.z) >= position.z + 0.5);
		}
		// a borrowed simulation can contain a finite high envelope that the legacy
		// output cannot enclose, the export boundary must reject that conversion
		simulation_value: ^simulation.Simulation;
		simulation_value, status = physics.world_borrow_simulation(&world);
		testing.expect_value(t, status, physics.Status.Ok);
		for kind in 0 ..< 2
		{
			tree: ^simulation.Tree = &simulation_value.broad_phase.active_tree;
			if kind == 1
			{
				tree = &simulation_value.broad_phase.static_tree;
			}
			bounds: simulation.Global_Bounds;
			bounds, status = simulation.tree_get_leaf_bounds(tree, 0);
			testing.expect_value(t, status, physics.Status.Ok);
			bounds.max.x = f64(max(f32)) * 2;
			testing.expect_value(t, simulation.tree_update_bounds(tree, 0, bounds), simulation.Physics_Status.Ok);
			legacy: physics.Bounding_Box;
			if kind == 0
			{
				legacy, status = physics.body_bounds(&world, body);
			}
			else
			{
				legacy, status = physics.static_bounds(&world, fixed);
			}
			testing.expect_value(t, status, physics.Status.Invalid_Argument);
			testing.expect_value(t, legacy, physics.Bounding_Box{});
		}
	}
}
