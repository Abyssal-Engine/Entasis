package collision_batching_tests

import math "entasis:math"
import "core:testing"
import cooking "entasis:cooking"
import simulation "entasis:internal/simulation"
import physics "entasis:physics"

Ordinary_Compound_Contact_Row :: struct
{
	count: i8,
	normal: math.Vector3,
	points: [simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT]simulation.Collision_Child_Contact_Payload,
}

ordinary_compound_collect_raw :: proc(t: ^testing.T, narrow: ^simulation.Narrow_Phase,
	a, b: ^physics.Body_State, pair: simulation.Broad_Phase_Pair, dt, margin: f32,
	pruning: simulation.Reference_State, expected_details: int,
) -> (result: [5]Ordinary_Compound_Contact_Row, status: physics.Status)
{
	status = .Invalid_Description;
	if !testing.expect_value(t, simulation.narrow_phase_prepare_batchers(narrow, 1), physics.Status.Ok)
	{
		return;
	}
	narrow.candidates.memory[0] = pair;
	batcher := &narrow.batchers[0];
	if pruning == .Missing
	{
		// this path omits only the built-in pass-through completion. the
		// detailed native task still gathers and publishes every child row
		batcher.procedures.child_pair_completed = nil;
	}
	queued := simulation.collision_batcher_add(batcher, a.collidable.shape, b.collidable.shape,
		a.pose, b.pose, margin, 0, a.velocity, b.velocity, dt, max(f32));
	if !testing.expect_value(t, queued, physics.Status.Ok) ||
		!testing.expect_value(t, simulation.collision_batcher_expand_compound_pair(batcher, 0), physics.Status.Ok) ||
		!testing.expect_value(t, batcher.child_count, len(result)) ||
		!testing.expect_value(t, batcher.subpair_count, expected_details)
	{
		return;
	}
	for task_index in 0 ..< batcher.tasks.task_count
	{
		if batcher.subtask_heads[task_index] >= 0 &&
			!testing.expect_value(t, simulation.collision_batcher_execute_subtask_batches(batcher,
				&batcher.tasks.tasks[task_index], batcher.subtask_heads[task_index]), physics.Status.Ok)
		{
			return;
		}
	}
	for &row, index in result
	{
		record := simulation.collision_child_storage_header(batcher.children, index);
		if !testing.expect_value(t, record.completed, simulation.Reference_State.Present)
		{
			return;
		}
		row.count = record.contact_count;
		if row.count > 0
		{
			row.normal = record.normal;
			for point in 0 ..< int(row.count)
			{
				row.points[point] = simulation.collision_child_storage_read_contact(batcher.children, index, point);
			}
		}
	}
	status = .Ok;
	return;
}

@(test)
ordinary_compound_bounds_preserve_speculative_contacts :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, physics.world_description_default()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	native, native_status := physics.world_borrow_simulation(&world);
	if !testing.expect_value(t, native_status, physics.Status.Ok)
	{
		return;
	}
	for variant in 0 ..< 4
	{
		far := variant == 1;
		nonunit := variant == 2;
		underflow := variant == 3;
		radius: f32 = 0.00005 if nonunit else (1e-32 if underflow else 0.25);
		shape: physics.Sphere = physics.sphere(radius);
		ball, ball_status := physics.shape_add(&world, shape);
		inertia, inertia_status := physics.shape_inertia(physics.sphere(0.25), 1);
		if !testing.expect_value(t, ball_status, physics.Status.Ok) ||
			!testing.expect_value(t, inertia_status, physics.Status.Ok)
		{
			return;
		}
		leaf: physics.Shape_Handle = ball;
		if nonunit
		{
			box, status := physics.shape_add(&world, physics.box(2, 0.1, 0.1));
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			leaf = box;
		}
		inexact: physics.Quaternion = {0, 0, 0.70678854, 0.70678854};
		children: [5]physics.Compound_Child;
		for &child, index in children
		{
			placement: f32 = 2+f32(index)*16 if far else f32(index)*4;
			local_pose: physics.Rigid_Pose = physics.pose({placement, 0, 0}, inexact if nonunit && index == 0 else {0, 0, 0, 1});
			child = physics.compound_child(leaf, local_pose);
		}
		root, root_status := physics.shape_import_compound(&world, children[:]);
		if !testing.expect_value(t, root_status, physics.Status.Ok)
		{
			return;
		}
		turn: math.Quaternion = math.quaternion_from_axis_angle({0, 0, 1}, 0.18) if variant == 0 else {0, 0, 0, 1};
		root_pose: physics.Rigid_Pose = physics.pose({67108864, 0, 0} if far else {}, turn);
		ball_pose: physics.Rigid_Pose = physics.pose(root_pose.position if far else {0.572, 0, 0});
		if nonunit
		{
			ball_pose.position = {0, 1.0001, 0};
		}
		if underflow
		{
			ball_pose.position = {1e-26, 0, 0};
		}
		linear: physics.Vector3 = {-0.01, 0.02, 0} if variant == 0 else {};
		angular: physics.Vector3 = {0, 0, 0.05} if variant == 0 else {};
		dynamic_desc: physics.Body_Description = physics.body_dynamic(ball, inertia, ball_pose, physics.velocity(linear));
		root_desc: physics.Body_Description = physics.body_kinematic(root, root_pose, physics.velocity({}, angular));
		moving, moving_status := physics.body_add(&world, dynamic_desc);
		fixture, fixture_status := physics.body_add(&world, root_desc);
		if !testing.expect_value(t, moving_status, physics.Status.Ok) ||
			!testing.expect_value(t, fixture_status, physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.body_remove(&world, moving), physics.Status.Ok);
		defer testing.expect_value(t, physics.body_remove(&world, fixture), physics.Status.Ok);
		ball_state, ball_read := physics.body_get(&world, moving);
		root_state, root_read := physics.body_get(&world, fixture);
		if !testing.expect_value(t, ball_read, physics.Status.Ok) ||
			!testing.expect_value(t, root_read, physics.Status.Ok)
		{
			return;
		}
		dt :: f32(1.0/60);
		margin: f32 = 0 if nonunit || underflow else 0.08;
		expected_depth: f32 = 0.5 if far else -0.072;
		if nonunit
		{
			direct, direct_status := physics.collision_query(&world, ball, ball_pose, leaf, physics.pose({}, inexact));
			if !testing.expect_value(t, direct_status, physics.Status.Ok) ||
				!testing.expect(t, direct.convex.count == 1 && direct.convex.contacts[0].depth > 0.0005)
			{
				return;
			}
			expected_depth = direct.convex.contacts[0].depth;
		}
		if underflow
		{
			direct, direct_status := physics.collision_query(&world, ball, ball_pose, leaf, physics.pose());
			if !testing.expect_value(t, direct_status, physics.Status.Ok) ||
				!testing.expect(t, direct.convex.count == 1 && direct.convex.contacts[0].depth > 0)
			{
				return;
			}
			expected_depth = direct.convex.contacts[0].depth;
		}
		narrow := &native.narrow_phase;
		moving_ref, _ := simulation.collidable_reference_body(.Dynamic, moving);
		fixture_ref, _ := simulation.collidable_reference_body(.Kinematic, fixture);
		for order in 0 ..< 2
		{
			a, b := &ball_state, &root_state;
			reference_a, reference_b := moving_ref, fixture_ref;
			if order == 1
			{
				a, b = b, a;
				reference_a, reference_b = reference_b, reference_a;
			}
			slots, slot_status := physics.collision_child_pair_bound(&world, a, b, dt, u64(len(children)));
			if !testing.expect_value(t, slot_status, physics.Status.Ok) ||
				!testing.expect_value(t, slots, u64(len(children)))
			{
				return;
			}
			rows, collected := ordinary_compound_collect_raw(t, narrow, a, b, {a=reference_a, b=reference_b}, dt, margin, .Present, 1);
			if collected != .Ok
			{
				return;
			}
			for row, index in rows
			{
				testing.expect_value(t, row.count, i8(1) if index == 0 else i8(0));
			}
			point: simulation.Collision_Child_Contact_Payload = rows[0].points[0];
			testing.expectf(t, abs(point.depth-expected_depth) <= abs(expected_depth)*0.0001,
				"variant=%d order=%d leaf depth=%g expected=%g", variant, order, point.depth, expected_depth);
		}
	}
	ordinary_compound_hull_lanes(t, &world, &native.narrow_phase);
}

ordinary_compound_hull_lanes :: proc(t: ^testing.T, world: ^physics.World, narrow: ^simulation.Narrow_Phase)
{
	cooker: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init(&cooker), physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooking_context_destroy(&cooker);
	hull, hull_status := boundary_box_hull(world, &cooker, {0.25, 0.25, 0.25});
	box_shape: physics.Box = physics.box(0.5, 0.5, 0.5);
	box, box_status := physics.shape_add(world, box_shape);
	inertia, inertia_status := physics.shape_inertia(box_shape, 1);
	if !testing.expect_value(t, hull_status, physics.Status.Ok) ||
		!testing.expect_value(t, box_status, physics.Status.Ok) ||
		!testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}
	children: [5]physics.Compound_Child;
	for displacement, index in ([5]f32{-0.2, 4, 0.25, 8, 12})
	{
		children[index] = physics.compound_child(hull, physics.pose({displacement, 0, 0}));
	}
	root, root_status := physics.shape_import_compound(world, children[:]);
	if !testing.expect_value(t, root_status, physics.Status.Ok)
	{
		return;
	}
	turn: physics.Quaternion = math.quaternion_from_axis_angle({0, 0, 1}, 0.21);
	a: physics.Body_State = physics.body_dynamic(box, inertia, physics.pose({0, 0.15, 0}, turn));
	b: physics.Body_State = physics.body_kinematic(root, physics.pose());
	body_a, status_a := physics.body_add(world, a);
	body_b, status_b := physics.body_add(world, b);
	if !testing.expect_value(t, status_a, physics.Status.Ok) ||
		!testing.expect_value(t, status_b, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.body_remove(world, body_a), physics.Status.Ok);
	defer testing.expect_value(t, physics.body_remove(world, body_b), physics.Status.Ok);
	reference_a, _ := simulation.collidable_reference_body(.Dynamic, body_a);
	reference_b, _ := simulation.collidable_reference_body(.Kinematic, body_b);
	dt :: f32(1.0/60);
	original, original_status := ordinary_compound_collect_raw(t, narrow, &a, &b, {a=reference_a, b=reference_b}, dt, 0.04, .Missing, 5);
	pruned, pruned_status := ordinary_compound_collect_raw(t, narrow, &a, &b, {a=reference_a, b=reference_b}, dt, 0.04, .Present, 2);
	if original_status == .Ok && pruned_status == .Ok
	{
		testing.expect(t, original[0].count > 0 && original[2].count > 0);
		for row in original
		{
			for index in 0 ..< int(row.count)
			{
				testing.expect(t, abs(row.points[index].depth) <= max(f32));
			}
		}
		testing.expect_value(t, pruned, original);
	}
}
