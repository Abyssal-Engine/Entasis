package public_api_tests

import "core:math"
import "core:testing"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Parity_Stage_Counts :: struct
{
	counts: [4]int,
}

parity_stage_completed :: proc "contextless" (
	user_context: rawptr,
	stage: physics.Timestep_Completion_Stage,
	dt: f32,
	dispatcher: ^physics.Dispatcher,
) -> physics.Status
{
	_, _ = dt, dispatcher;
	if user_context == nil
	{
		return .Invalid_Argument;
	}
	counts := (^Parity_Stage_Counts)(user_context);
	counts.counts[int(stage)] += 1;
	return .Ok;
}

@(test)
parity_world_interop_resize_and_stage_callbacks :: proc(t: ^testing.T)
{
	world: physics.World;
	counts: Parity_Stage_Counts;
	description := small_world_description();
	description.timestep_callbacks = physics.timestep_callbacks(
		parity_stage_completed, &counts,
	);
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	simulation_value, simulation_status := physics.world_borrow_simulation(&world);
	pool, pool_status := physics.world_borrow_pool(&world);
	_, dispatcher_status := physics.world_borrow_dispatcher(&world);
	testing.expect_value(t, simulation_status, physics.Status.Ok);
	testing.expect(t, simulation_value != nil);
	testing.expect_value(t, pool_status, physics.Status.Ok);
	testing.expect(t, pool != nil);
	testing.expect_value(t, dispatcher_status, physics.Status.Ok);

	hints := description.capacity;
	hints.bodies = 32;
	hints.statics = 16;
	testing.expect_value(t, physics.world_resize(&world, hints), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok);
	for count in counts.counts
	{
		testing.expect_value(t, count, 1);
	}
}

@(test)
parity_body_impulses_bounds_and_direct_bound_update :: proc(t: ^testing.T)
{
	world: physics.World;
	description := small_world_description();
	description.gravity = {};
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	shape_value := physics.sphere(1);
	shape, shape_status := physics.shape_add(&world, shape_value);
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return;
	}
	inertia, inertia_status := physics.shape_inertia(shape_value, 1);
	if !testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}
	body, body_status := physics.body_add(
		&world,
		physics.body_dynamic(shape, inertia, physics.pose(), {}, physics.body_activity(-1, 255)),
	);
	if !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return;
	}

	testing.expect_value(
		t, physics.body_apply_linear_impulse(&world, body, {2, 0, 0}), physics.Status.Ok,
	);
	testing.expect_value(
		t, physics.body_apply_angular_impulse(&world, body, {0, 1, 0}), physics.Status.Ok,
	);
	testing.expect_value(
		t, physics.body_apply_impulse(&world, body, {1, 0, 0}, {0, 1, 0}), physics.Status.Ok,
	);
	state, state_status := physics.body_get(&world, body);
	if !testing.expect_value(t, state_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, state.velocity.linear.x, f32(3));
	testing.expect(t, state.velocity.angular.z != 0);
	point_velocity, point_status := physics.body_velocity_at_offset(&world, body, {1, 0, 0});
	testing.expect_value(t, point_status, physics.Status.Ok);
	testing.expect(t, point_velocity.x >= 3);

	bounds, bounds_status := physics.body_bounds(&world, body);
	if !testing.expect_value(t, bounds_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, bounds.min.x < -0.9 && bounds.max.x > 0.9);

	view, view_status := physics.active_body_view(&world);
	if !testing.expect_value(t, view_status, physics.Status.Ok)
	{
		return;
	}
	row, row_valid := physics.active_body_row(view, 0);
	if !testing.expect(t, row_valid)
	{
		return;
	}
	row.dynamics.motion.pose.position.x = 10;
	testing.expect_value(t, physics.body_update_bounds(&world, body), physics.Status.Ok);
	moved, moved_status := physics.body_bounds(&world, body);
	testing.expect_value(t, moved_status, physics.Status.Ok);
	testing.expect(t, moved.min.x > 8.9 && moved.max.x > 10.9);
}

@(test)
parity_connectivity_and_accumulated_impulses :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(
		t, physics.world_init(&world, constraint_world_description()), physics.Status.Ok,
	)
	{
		return;
	}
	defer physics.world_destroy(&world);

	a, a_status := physics.body_add(&world, constraint_body(0));
	b, b_status := physics.body_add(&world, constraint_body(1));
	if !testing.expect_value(t, a_status, physics.Status.Ok) ||
		!testing.expect_value(t, b_status, physics.Status.Ok)
	{
		return;
	}
	constraint, constraint_status := physics.constraint_add_2(
		&world, a, b,
		physics.Center_Distance_Constraint{
			target_distance=0,
			spring_settings=physics.spring_settings(30, 1),
		},
	);
	if !testing.expect_value(t, constraint_status, physics.Status.Ok)
	{
		return;
	}

	count, count_status := physics.body_constraint_count(&world, a);
	testing.expect_value(t, count_status, physics.Status.Ok);
	testing.expect_value(t, count, 1);
	constraints: [1]physics.Constraint_Handle;
	written, required, list_status := physics.body_constraints(&world, a, constraints[:]);
	testing.expect_value(t, list_status, physics.Status.Ok);
	testing.expect_value(t, written, 1);
	testing.expect_value(t, required, 1);
	testing.expect_value(t, constraints[0], constraint);
	connected: [1]physics.Body_Handle;
	written, required, list_status = physics.body_connected_bodies(&world, a, connected[:]);
	testing.expect_value(t, list_status, physics.Status.Ok);
	testing.expect_value(t, written, 1);
	testing.expect_value(t, required, 1);
	testing.expect_value(t, connected[0], b);

	if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
	{
		return;
	}
	impulses: [8]f32;
	impulse_count, impulse_required, impulse_status := physics.constraint_accumulated_impulses(
		&world, constraint, impulses[:],
	);
	testing.expect_value(t, impulse_status, physics.Status.Ok);
	testing.expect(t, impulse_count > 0 && impulse_required == impulse_count);
	magnitude, magnitude_status := physics.constraint_accumulated_impulse_magnitude(&world, constraint);
	testing.expect_value(t, magnitude_status, physics.Status.Ok);
	testing.expect(t, magnitude > 0);
	testing.expect_value(t, physics.world_scale_accumulated_impulses(&world, 0.5), physics.Status.Ok);
	scaled, scaled_status := physics.constraint_accumulated_impulse_magnitude(&world, constraint);
	testing.expect_value(t, scaled_status, physics.Status.Ok);
	testing.expect(t, scaled > 0 && scaled < magnitude);
}

@(test)
parity_shape_inspection_compound_mass_and_recursive_removal :: proc(t: ^testing.T)
{
	world: physics.World;
	description := small_world_description();
	description.gravity = {};
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	sphere_value := physics.sphere(0.5);
	box_value := physics.box(1, 1, 1);
	sphere_shape, sphere_status := physics.shape_add(&world, sphere_value);
	box_shape, box_status := physics.shape_add(&world, box_value);
	if !testing.expect_value(t, sphere_status, physics.Status.Ok) ||
		!testing.expect_value(t, box_status, physics.Status.Ok)
	{
		return;
	}
	children := [3]physics.Compound_Child{
		physics.compound_child(sphere_shape, physics.pose({-1, 0, 0})),
		physics.compound_child(box_shape, physics.pose()),
		physics.compound_child(sphere_shape, physics.pose({1, 0, 0})),
	};
	masses := [3]f32{1, 2, 1};
	result, build_status := physics.compound_build_dynamic(
		&world, physics.compound_builder(children[:], masses[:]), true,
	);
	if !testing.expect_value(t, build_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, physics.shape_handle_is_valid(result.shape));
	testing.expect(t, result.inertia.inverse_mass > 0);
	info, info_status := physics.shape_inspect(&world, result.shape);
	testing.expect_value(t, info_status, physics.Status.Ok);
	testing.expect_value(t, info.type_id, physics.SHAPE_TYPE_COMPOUND);
	borrowed, borrow_status := physics.shape_borrow_typed(&world, result.shape, physics.Compound);
	testing.expect_value(t, borrow_status, physics.Status.Ok);
	testing.expect(t, borrowed != nil && borrowed.children.length == 3);
	_, bounds_status := physics.shape_bounds(&world, result.shape);
	testing.expect_value(t, bounds_status, physics.Status.Ok);

	scratch: [8]physics.Shape_Handle;
	removed, required, remove_status := physics.shape_remove_recursive(
		&world, result.shape, scratch[:],
	);
	testing.expect_value(t, remove_status, physics.Status.Ok);
	testing.expect(t, required >= 4);
	testing.expect_value(t, removed, 3);
}

parity_count_collision_children :: proc "contextless" (
	user_context: rawptr, _worker: int, _a, _b: physics.Collidable_Reference, child_a, child_b: int,
) -> physics.Collision_Testing_State
{
	counts: ^[2]int = (^[2]int)(user_context);
	counts^[max(child_a, child_b)] += 1;
	return .Allow;
}

parity_expect_collision_child_bound :: proc (
	t: ^testing.T, world: ^physics.World, a, b: ^physics.Body_State, dt: f32, maximum, expected: u64,
	expected_status: physics.Status, view: physics.Active_Body_View,
)
{
	testing.expect(t, physics.body_view_valid(world, view));
	count: u64;
	status: physics.Status;
	count, status = physics.collision_child_pair_bound(world, a, b, dt, maximum);
	testing.expect(t, physics.body_view_valid(world, view));
	testing.expect_value(t, status, expected_status);
	testing.expect_value(t, count, expected);
}

parity_check_motion_bounds :: proc (t: ^testing.T, world: ^physics.World, body: physics.Body_State, view: physics.Active_Body_View)
{
	moving: physics.Body_State = body;
	moving.pose.position = {2, 3, 4};
	moving.velocity = physics.velocity({2, 0, 0}, {0, 0, 1});
	moving.collidable.minimum_speculative_margin, moving.collidable.maximum_speculative_margin = 0.125, 0.25;
	testing.expect(t, physics.body_view_valid(world, view));
	still: physics.Bounding_Box;
	status: physics.Status;
	still, status = physics.body_motion_bounds(world, &moving, 0);
	testing.expect(t, physics.body_view_valid(world, view));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, still, physics.Bounding_Box{min={1.375, 2.375, 3.375}, max={2.625, 3.625, 4.625}});

	rotating: physics.Bounding_Box;
	testing.expect(t, physics.body_view_valid(world, view));
	rotating, status = physics.body_motion_bounds(world, &moving, 0.25);
	testing.expect(t, physics.body_view_valid(world, view));
	testing.expect_value(t, status, physics.Status.Ok);
	moving.velocity.angular = {};
	translated: physics.Bounding_Box;
	testing.expect(t, physics.body_view_valid(world, view));
	translated, status = physics.body_motion_bounds(world, &moving, 0.25);
	testing.expect(t, physics.body_view_valid(world, view));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, translated, physics.Bounding_Box{min={1.25, 2.25, 3.25}, max={3.25, 3.75, 4.75}});
	testing.expect(t, rotating.min.x < translated.min.x && rotating.max.x > translated.max.x);
	testing.expect(t, rotating.min.y < translated.min.y && rotating.max.y > translated.max.y);
	testing.expect(t, rotating.min.z < translated.min.z && rotating.max.z > translated.max.z);

	for invalid_dt in ([3]f32{-1, math.nan_f32(), math.inf_f32(1)})
	{
		testing.expect(t, physics.body_view_valid(world, view));
		bounds: physics.Bounding_Box;
		bounds, status = physics.body_motion_bounds(world, &moving, invalid_dt);
		testing.expect(t, physics.body_view_valid(world, view));
		testing.expect_value(t, status, physics.Status.Invalid_Argument);
		testing.expect_value(t, bounds, physics.Bounding_Box{});
	}
}

parity_check_child_pair_bounds :: proc (t: ^testing.T)
{
	for admitted_count in ([3]u64{0, 2, 1})
	{
		visits: [2]int;
		description: physics.World_Description = small_world_description();
		description.gravity = {};
		description.threading.worker_count = 1;
		description.solve.substeps = 1;
		narrow: physics.Narrow_Callbacks = simulation.narrow_phase_default_callbacks();
		narrow.allow_child, narrow.user_context = parity_count_collision_children, &visits;
		pose_policy: physics.Uniform_Gravity_Policy = physics.uniform_gravity_policy({}, 0, 0);
		if !testing.expect_value(t, physics.world_description_set_callbacks(&description, narrow,
			physics.pose_policy_uniform(&pose_policy)), physics.Status.Ok)
		{
			return;
		}
		world: physics.World;
		if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
		{
			return;
		}
		defer physics.world_destroy(&world);

		box, target, nested: physics.Shape_Handle;
		status: physics.Status;
		box, status = physics.shape_add(&world, physics.box(1, 1, 1));
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		target = box;
		target_pose: physics.Rigid_Pose = physics.pose({5, 0, 0});
		if admitted_count > 0
		{
			children: [2]physics.Compound_Child = {
				physics.compound_child(box, physics.pose({2, 0, 0})),
				physics.compound_child(box, physics.pose({10, 0, 0})),
			};
			target_pose = physics.pose({3, 0, 0});
			if admitted_count == 2
			{
				target, status = physics.shape_import_compound(&world, children[:]);
				if !testing.expect_value(t, status, physics.Status.Ok)
				{
					return;
				}
				hierarchy: [1]physics.Compound_Child = {physics.compound_child(target, physics.pose())};
				nested, status = physics.shape_import_compound(&world, hierarchy[:]);
			}
			else
			{
				target, status = physics.shape_import_big_compound(&world, children[:]);
			}
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
		}
		inertia: physics.Body_Inertia;
		inertia, status = physics.shape_inertia(physics.box(1, 1, 1), 1);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		a, b: physics.Body_Handle;
		a, status = physics.body_add(&world, physics.body_dynamic(box, inertia, physics.pose({5.75, 0, 0})));
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		b, status = physics.body_add(&world, physics.body_kinematic(target, target_pose));
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		native: ^physics.Simulation;
		native, status = physics.world_borrow_simulation(&world);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		capacity_before: i32 = native.allocation_sizes.collision_child_pairs;
		states: [2]physics.Body_State;
		states[0], status = physics.body_get(&world, a);
		testing.expect_value(t, status, physics.Status.Ok);
		states[1], status = physics.body_get(&world, b);
		testing.expect_value(t, status, physics.Status.Ok);
		view: physics.Active_Body_View;
		view, status = physics.active_body_view(&world);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}

		dt: f32 = 1.0 / 60.0;
		expected: u64 = admitted_count;
		expected_status: physics.Status = .Ok;
		short_status: physics.Status = .Capacity_Missing;
		if physics.PRECISION_MODE == .Double_Coordinates && admitted_count == 1
		{
			expected, expected_status, short_status = 0, .Invalid_Argument, .Invalid_Argument;
		}
		parity_expect_collision_child_bound(t, &world, &states[0], &states[1], dt, admitted_count, expected, expected_status, view);
		parity_expect_collision_child_bound(t, &world, &states[1], &states[0], dt, admitted_count, expected, expected_status, view);
		if admitted_count > 0
		{
			parity_expect_collision_child_bound(t, &world, &states[0], &states[1], dt, admitted_count - 1, 0, short_status, view);
			parity_expect_collision_child_bound(t, &world, &states[1], &states[0], dt, admitted_count - 1, 0, short_status, view);
		}
		if admitted_count != 1
		{
			continuous: physics.Body_State = states[0];
			continuous.collidable.continuity = physics.ccd_continuous();
			parity_expect_collision_child_bound(t, &world, &continuous, &states[1], dt, admitted_count, admitted_count, .Ok, view);
		}
		if admitted_count == 2
		{
			hierarchy: physics.Body_State = states[1];
			hierarchy.collidable.shape = nested;
			parity_expect_collision_child_bound(t, &world, &states[0], &hierarchy, dt, max(u64), 0, .Invalid_Argument, view);
		}
		if admitted_count == 0
		{
			parity_check_motion_bounds(t, &world, states[0], view);
			parity_expect_collision_child_bound(t, &world, &states[0], &states[1], math.nan_f32(), max(u64), 0, .Invalid_Argument, view);
		}
		for body, index in ([2]physics.Body_Handle{a, b})
		{
			after: physics.Body_State;
			after, status = physics.body_get(&world, body);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, after, states[index]);
		}
		testing.expect_value(t, native.allocation_sizes.collision_child_pairs, capacity_before);
		testing.expect_value(t, visits, [2]int{});
		testing.expect_value(t, physics.world_step(&world, dt), physics.Status.Ok);
		testing.expect_value(t, visits[0]+visits[1], int(admitted_count));
	}
}

@(test)
parity_child_pair_bound_rejects_unbounded_tree_pairs :: proc (t: ^testing.T)
{
	trial_count: int = 3;
	when physics.PRECISION_MODE == .Double_Coordinates
	{
		trial_count = 1;
	}
	for trial in 0 ..< trial_count
	{
		// each trial has fresh child storage, including after the one-slot failure
		world: physics.World;
		description: physics.World_Description = small_world_description();
		description.gravity = {};
		description.threading.worker_count = 1;
		description.solve.substeps = 1;
		description.capacity.collision_child_pairs = 2 if trial == 2 else 1;
		visits: [2]int;
		narrow: physics.Narrow_Callbacks = simulation.narrow_phase_default_callbacks();
		narrow.allow_child, narrow.user_context = parity_count_collision_children, &visits;
		pose_policy: physics.Uniform_Gravity_Policy = physics.uniform_gravity_policy({}, 0, 0);
		if !testing.expect_value(t, physics.world_description_set_callbacks(&description, narrow,
			physics.pose_policy_uniform(&pose_policy)), physics.Status.Ok) ||
			!testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);

		shape: physics.Box = physics.box(0.5, 0.5, 0.5);
		box: physics.Shape_Handle;
		inertia: physics.Body_Inertia;
		status: physics.Status;
		box, status = physics.shape_add(&world, shape);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		inertia, status = physics.shape_inertia(shape, 1);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		children: [2]physics.Compound_Child = {
			physics.compound_child(box, physics.pose({4, 0, 0})),
			physics.compound_child(box, physics.pose({12, 0, 0})),
		};
		dt: f32 = 1;
		velocity: physics.Body_Velocity = physics.velocity({10, 0, 0});
		when physics.PRECISION_MODE == .Double_Coordinates
		{
			children[0].local_position.x = 2;
			dt, velocity = 1.0 / 60.0, {};
		}
		tree: physics.Shape_Handle;
		tree, status = physics.shape_import_big_compound(&world, children[:]);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}

		moving: physics.Body_Description = physics.body_dynamic(box, inertia, physics.pose(), velocity);
		continuity: physics.Continuous_Detection = physics.ccd_passive() if trial == 0 else physics.ccd_continuous();
		moving.collidable = physics.collidable(box, continuity, 0, 0.01);
		handles: [2]physics.Body_Handle;
		handles[0], status = physics.body_add(&world, moving);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		handles[1], status = physics.body_add(&world, physics.body_kinematic(tree, physics.pose()));
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		when physics.PRECISION_MODE == .Double_Coordinates
		{
			if !testing.expect_value(t, physics.body_set_global_pose(&world, handles[0],
				{orientation={w=1}, position={100000002, 0, 0}}), physics.Status.Ok) ||
				!testing.expect_value(t, physics.body_set_global_pose(&world, handles[1],
					{orientation={w=1}, position={100000000, 0, 0}}), physics.Status.Ok)
			{
				return;
			}
		}

		mesh: physics.Shape_Handle;
		if trial == 0
		{
			cook: cooking.Cooking_Context;
			if !testing.expect_value(t, cooking.cooking_context_init(&cook), physics.Status.Ok)
			{
				return;
			}
			defer cooking.cooking_context_destroy(&cook);
			triangles: [1]physics.Triangle = {physics.triangle({4, 0, 0}, {4, 1, 0}, {4, 0, 1})};
			cooked: cooking.Cooked_Mesh;
			cooked, status = cooking.cook_mesh(&cook, triangles[:]);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			defer testing.expect_value(t, cooking.cooked_mesh_destroy(&cooked), physics.Status.Ok);
			mesh, status = cooking.cooked_mesh_import(&world, &cooked);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
		}

		native: ^physics.Simulation;
		native, status = physics.world_borrow_simulation(&world);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		capacity: i32 = native.allocation_sizes.collision_child_pairs;
		testing.expect_value(t, capacity, description.capacity.collision_child_pairs);
		states: [2]physics.Body_State;
		for handle, index in handles
		{
			states[index], status = physics.body_get(&world, handle);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
		}
		view: physics.Active_Body_View;
		view, status = physics.active_body_view(&world);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		when physics.PRECISION_MODE == .Double_Coordinates
		{
			for state in states
			{
				testing.expect_value(t, state.pose.position.x, f32(100000000));
			}
			parity_expect_collision_child_bound(t, &world, &states[0], &states[1], dt, 0, 0, .Invalid_Argument, view);
			parity_expect_collision_child_bound(t, &world, &states[1], &states[0], dt, 0, 0, .Invalid_Argument, view);
			mesh_state: physics.Body_State = states[1];
			mesh_state.collidable.shape = mesh;
			parity_expect_collision_child_bound(t, &world, &states[0], &mesh_state, dt, 1, 0, .Invalid_Argument, view);
		}
		else
		{
			expected: u64 = 1 if trial == 0 else 0;
			expected_status: physics.Status = .Ok if trial == 0 else .Invalid_Argument;
			parity_expect_collision_child_bound(t, &world, &states[0], &states[1], dt, 1, expected, expected_status, view);
			parity_expect_collision_child_bound(t, &world, &states[1], &states[0], dt, 1, expected, expected_status, view);
			if trial == 0
			{
				// changing a supplied snapshot tests admission without changing the World
				for target in ([2]physics.Shape_Handle{tree, mesh})
				{
					for endpoint in 0 ..< len(states)
					{
						query: [2]physics.Body_State = states;
						query[1].collidable.shape = target;
						query[endpoint].collidable.continuity = physics.ccd_continuous();
						parity_expect_collision_child_bound(t, &world, &query[0], &query[1], dt, 1, 0, .Invalid_Argument, view);
						parity_expect_collision_child_bound(t, &world, &query[1], &query[0], dt, 1, 0, .Invalid_Argument, view);
					}
				}
			}
		}
		for handle, index in handles
		{
			after: physics.Body_State;
			after, status = physics.body_get(&world, handle);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, after, states[index]);
		}
		testing.expect_value(t, native.allocation_sizes.collision_child_pairs, capacity);
		testing.expect_value(t, visits, [2]int{});
		step_status: physics.Status = physics.world_step(&world, dt);
		switch trial
		{
		case 0:
			testing.expect_value(t, step_status, physics.Status.Ok);
			testing.expect_value(t, visits, [2]int{1, 0});
		case 1:
			testing.expect_value(t, step_status, physics.Status.Capacity_Missing);
			testing.expect_value(t, visits, [2]int{2, 0});
		case 2:
			testing.expect_value(t, step_status, physics.Status.Ok);
			testing.expect_value(t, visits, [2]int{2, 1});
		}
	}
}

@(test)
parity_sweep_collectors_and_direct_collision_queries :: proc(t: ^testing.T)
{
	world: physics.World;
	description := small_world_description();
	description.gravity = {};
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	sphere_shape, sphere_status := physics.shape_add(&world, physics.sphere(0.5));
	box_shape, box_status := physics.shape_add(&world, physics.box(4, 1, 4));
	if !testing.expect_value(t, sphere_status, physics.Status.Ok) ||
		!testing.expect_value(t, box_status, physics.Status.Ok)
	{
		return;
	}
	_, static_status := physics.static_add(
		&world, physics.static_body(box_shape, physics.pose({0, 0, 0})), .None,
	);
	if !testing.expect_value(t, static_status, physics.Status.Ok)
	{
		return;
	}

	found, any_status := physics.sweep_any(
		&world, sphere_shape, physics.pose({0, 3, 0}), physics.velocity({0, -5, 0}), 1,
	);
	testing.expect_value(t, any_status, physics.Status.Ok);
	testing.expect(t, found);
	hits: [8]physics.Sweep_Hit;
	hit_count, all_status := physics.sweep_all(
		&world, sphere_shape, physics.pose({0, 3, 0}), physics.velocity({0, -5, 0}), 1,
		hits[:],
	);
	testing.expect_value(t, all_status, physics.Status.Ok);
	testing.expect(t, hit_count >= 1);

	other_sphere, other_status := physics.shape_add(&world, physics.sphere(0.75));
	if !testing.expect_value(t, other_status, physics.Status.Ok)
	{
		return;
	}
	manifold, collision_status := physics.collision_query(
		&world,
		sphere_shape, physics.pose(),
		other_sphere, physics.pose({0.9, 0, 0}),
	);
	testing.expect_value(t, collision_status, physics.Status.Ok);
	_, contact_state := simulation.manifold_deepest_contact(&manifold);
	testing.expect_value(t, contact_state, simulation.Reference_State.Present);
	parity_check_child_pair_bounds(t);
}

@(test)
motor_settings_preserve_softness_semantics :: proc(t: ^testing.T)
{
	settings := physics.motor_settings(5000, 1e-4);
	testing.expect(t, settings.damping > 9999 && settings.damping < 10001);
	raw := physics.motor_settings_damping(5000, 1e-4);
	testing.expect_value(t, raw.damping, f32(1e-4));

	world: physics.World;
	description := constraint_world_description();
	description.gravity = {};
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	a, a_status := physics.body_add(&world, constraint_body(0));
	b, b_status := physics.body_add(&world, constraint_body(0));
	if !testing.expect_value(t, a_status, physics.Status.Ok) ||
		!testing.expect_value(t, b_status, physics.Status.Ok)
	{
		return;
	}
	_, add_status := physics.constraint_add_2(
		&world, a, b,
		physics.Angular_Axis_Motor{
			local_axis_a={0, 0, 1},
			target_velocity=10,
			settings=physics.motor_settings(1000, 1e-4),
		},
	);
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}
	for _ in 0 ..< 10
	{
		if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
		{
			return;
		}
	}
	a_state, _ := physics.body_get(&world, a);
	b_state, _ := physics.body_get(&world, b);
	relative := a_state.velocity.angular.z - b_state.velocity.angular.z;
	testing.expect(t, relative > 5);
}
