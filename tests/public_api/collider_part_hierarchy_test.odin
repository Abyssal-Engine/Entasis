package public_api_tests

import math "entasis:math"

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
triggers_mixed_nested_admission_and_queries :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if mixed_test_scene(t, &s) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	inner: physics.Shape_Handle;
	st: physics.Status;
	inner, st = physics.shape_import_compound(&s.world, []physics.Compound_Child{physics.compound_child(s.shape, physics.pose())});
	testing.expect_value(t, st, physics.Status.Ok);
	outer: physics.Shape_Handle;
	outer, st=physics.shape_import_compound(&s.world, []physics.Compound_Child{physics.compound_child(inner, physics.pose()), physics.compound_child(s.shape, physics.pose({3, 0, 0}))});
	if !testing.expect_value(t, st, physics.Status.Ok)
	{
		return;
	}
	point: physics.Shape_Distance_Result;
	point_status: physics.Status;
	point, point_status = physics.shape_closest_point(&s.world, {0, 3, 0}, outer, physics.pose());
	testing.expect_value(t, point_status, physics.Status.Ok);
	testing.expect(t, abs(point.geometry.distance-2) < 1e-4);
	testing.expect_value(t, point.child_b, i32(0));
	distance: physics.Shape_Distance_Result;
	distance_status: physics.Status;
	distance, distance_status = physics.shape_distance(&s.world, s.shape, physics.pose({0, 4, 0}), outer, physics.pose());
	testing.expect_value(t, distance_status, physics.Status.Ok);
	testing.expect(t, abs(distance.geometry.distance-2) < 1e-4);
	result: physics.Manifold_Result;
	collision_status: physics.Status;
	result, collision_status = physics.collision_query(&s.world, s.shape, physics.pose({0, 1, 0}), outer, physics.pose());
	testing.expect_value(t, collision_status, physics.Status.Ok);
	testing.expect(t, result.nonconvex.count > 0);
	_, st=physics.collider_part_get(&s.world, s.sensor_ref, 1);
	testing.expect_value(t, st, physics.Status.Ok);
}

@(test)
triggers_nested_parts_preserve_response_filter_and_top_identity :: proc(t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		for outer_type in ([2]physics.Shape_Type_ID{physics.SHAPE_TYPE_COMPOUND, physics.SHAPE_TYPE_BIG_COMPOUND})
		{
			s: Trigger_Test_Scene;
			if mixed_test_scene(t, &s, workers) != .Ok
			{
				return;
			}
			defer physics.world_destroy(&s.world);
			inner: physics.Shape_Handle;
			status: physics.Status;
			inner, status = physics.shape_import_big_compound(&s.world, []physics.Compound_Child{
					physics.compound_child(s.shape, physics.pose()), physics.compound_child(s.shape, physics.pose({0, 0.2, 0}))});
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			children: [2]physics.Compound_Child = {physics.compound_child(inner, physics.pose()), physics.compound_child(inner, physics.pose({3, 0, 0}))};
			outer: physics.Shape_Handle;
			if outer_type == physics.SHAPE_TYPE_BIG_COMPOUND
			{
				outer, status = physics.shape_import_big_compound(&s.world, children[:]);
			}
			else
			{
				outer, status = physics.shape_import_compound(&s.world, children[:]);
			}
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			testing.expect_value(t, physics.static_apply(&s.world, s.sensor, physics.static_body(outer, physics.pose()), .None), physics.Status.Ok);
			_, status = physics.collider_part_set(&s.world, s.sensor_ref, 1, {role=.Trigger, user_id=91, options={.Stay}});
			testing.expect_value(t, status, physics.Status.Ok);
			sim: ^physics.Simulation;
			sim, _ = physics.world_borrow_simulation(&s.world);
			parent: [8]physics.Trigger_Event;
			parts: [8]physics.Collider_Part_Event;
			for position in ([3]math.Vector3{{3.5, 0, 0}, {3.4, 0, 0}, {0.5, 0, 0}})
			{
				testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose(position)), physics.Status.Ok);
				testing.expect_value(t, physics.body_set_velocity(&s.world, s.body, {}), physics.Status.Ok);
				if !testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok)
				{
					return;
				}
				n: int;
				st: physics.Status;
				n, _, st = physics.trigger_events_drain(&s.world, parent[:]);
				testing.expect_value(t, st, physics.Status.Ok);
				testing.expect_value(t, n, 1);
				m: int;
				pst: physics.Status;
				m, _, pst = physics.trigger_part_events_drain(&s.world, parts[:]);
				testing.expect_value(t, pst, physics.Status.Ok);
				testing.expect_value(t, m, 1);
				if m > 0
				{
					part: physics.Collider_Part_Endpoint = parts[0].pair.a;
					if part.reference.packed != s.sensor_ref.packed
					{
						part = parts[0].pair.b;
					}
					testing.expect_value(t, part.child_index, i32(1));
					testing.expect_value(t, part.user_id, u64(91));
				}
				body: physics.Body_State;
				body, _ = physics.body_get(&s.world, s.body);
				if position.x > 3
				{
					testing.expect_value(t, body.velocity.linear, math.Vector3{});
					testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 0);
				}
				else
				{
					testing.expect(t, body.velocity.linear.x > 0);
					testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 1);
				}
			}
		}
	}
}

@(test)
triggers_nested_mesh_child_queries_and_reduced_events :: proc(t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		s: Trigger_Test_Scene;
		if mixed_test_scene(t, &s, workers, .Kinematic) != .Ok
		{
			return;
		}
		defer physics.world_destroy(&s.world);
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&s.world);
		triangles: [2]simulation.Triangle = {{{-4, 0, -4}, {-4, 0, 4}, {4, 0, 4}}, {{-4, 0, -4}, {4, 0, 4}, {4, 0, -4}}};
		mesh: simulation.Mesh;
		testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], 2, {1, 1, 1}, sim.pool), physics.Status.Ok);
		mesh_shape: physics.Shape_Handle;
		status: physics.Status;
		mesh_shape, status = physics.shape_import_mesh(&s.world, &mesh);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, simulation.mesh_dispose(&mesh, sim.pool), physics.Status.Ok);
		inner: physics.Shape_Handle;
		status2: physics.Status;
		inner, status2 = physics.shape_import_big_compound(&s.world, []physics.Compound_Child{physics.compound_child(mesh_shape, physics.pose())});
		if !testing.expect_value(t, status2, physics.Status.Ok)
		{
			return;
		}
		outer: physics.Shape_Handle;
		status3: physics.Status;
		outer, status3 = physics.shape_import_compound(&s.world, []physics.Compound_Child{physics.compound_child(s.shape, physics.pose({20, 0, 0})), physics.compound_child(inner, physics.pose())});
		if !testing.expect_value(t, status3, physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, physics.static_apply(&s.world, s.sensor, physics.static_body(outer, physics.pose()), .None), physics.Status.Ok);
		_, status = physics.collider_part_set(&s.world, s.sensor_ref, 1, {role=.Trigger, options={.Stay}});
		testing.expect_value(t, status, physics.Status.Ok);
		point: physics.Shape_Distance_Result;
		point_status: physics.Status;
		point, point_status = physics.shape_closest_point(&s.world, {0, -3, 0}, outer, physics.pose());
		testing.expect_value(t, point_status, physics.Status.Ok);
		testing.expect(t, abs(point.geometry.distance-3) < 1e-4);
		testing.expect_value(t, point.child_b, i32(1));
		filter: physics.Query_Filter = {include=physics.COLLIDABLE_STATIC};
		sweep: physics.Sweep_Hit;
		sweep_status: physics.Status;
		sweep, sweep_status = physics.sweep_closest(&s.world, s.shape, physics.pose({0, -3, 0}), physics.velocity({0, 1, 0}), 5, filter);
		testing.expect_value(t, sweep_status, physics.Status.Ok);
		testing.expect(t, abs(sweep.sweep.t1-2) < 0.02);
		testing.expect_value(t, sweep.sweep.child_b, i32(1));
		testing.expect_value(t, physics.distance_query_reserve(&s.world), physics.Status.Ok);
		correction: physics.Shape_Correction_Result;
		correction_status: physics.Status;
		correction, correction_status = physics.shape_depenetrate(&s.world, s.shape, physics.pose({0, -0.5, 0}), outer, physics.pose());
		testing.expect_value(t, correction_status, physics.Status.Ok);
		testing.expect(t, correction.translation.y < -0.45);
		parent: [8]physics.Trigger_Event;
		parts: [8]physics.Collider_Part_Event;
		for position in ([4]math.Vector3{{0, -0.5, 0}, {1, -0.5, 0}, {8, -0.5, 0}, {0, -0.5, 0}})
		{
			testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose(position)), physics.Status.Ok);
			if !testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok)
			{
				return;
			}
			n: int;
			st: physics.Status;
			n, _, st = physics.trigger_events_drain(&s.world, parent[:]);
			testing.expect_value(t, st, physics.Status.Ok);
			testing.expect_value(t, n, 1);
			m: int;
			pst: physics.Status;
			m, _, pst = physics.trigger_part_events_drain(&s.world, parts[:]);
			testing.expect_value(t, pst, physics.Status.Ok);
			testing.expect_value(t, m, 1);
			if m > 0
			{
				testing.expect_value(t, parts[0].pair.a.child_index, i32(1));
			}
			testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 0);
		}
	}
}

@(test)
triggers_nested_shared_dag_remove_clear_and_depth_bound :: proc(t: ^testing.T)
{
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer physics.world_destroy(&world);
	sphere: physics.Shape_Handle;
	sphere, _ = physics.shape_add(&world, physics.sphere(1));
	inner: physics.Shape_Handle;
	st: physics.Status;
	inner, st = physics.shape_import_compound(&world, []physics.Compound_Child{physics.compound_child(sphere, physics.pose())});
	testing.expect_value(t, st, physics.Status.Ok);
	a: physics.Shape_Handle;
	sta: physics.Status;
	a, sta = physics.shape_import_compound(&world, []physics.Compound_Child{physics.compound_child(inner, physics.pose())});
	b: physics.Shape_Handle;
	stb: physics.Status;
	b, stb = physics.shape_import_big_compound(&world, []physics.Compound_Child{physics.compound_child(inner, physics.pose())});
	testing.expect_value(t, sta, physics.Status.Ok);
	testing.expect_value(t, stb, physics.Status.Ok);
	root: physics.Shape_Handle;
	str: physics.Status;
	root, str = physics.shape_import_compound(&world, []physics.Compound_Child{physics.compound_child(a, physics.pose()), physics.compound_child(b, physics.pose())});
	testing.expect_value(t, str, physics.Status.Ok);
	scratch: [32]physics.Shape_Handle;
	removed: int;
	status: physics.Status;
	removed, _, status = physics.shape_remove_recursive(&world, root, scratch[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, removed, 5);
	sphere, _ = physics.shape_add(&world, physics.sphere(1));
	last: physics.Shape_Handle = sphere;
	for _ in 0..=simulation.MAXIMUM_COMPOUND_HIERARCHY_DEPTH
	{
		last, status = physics.shape_import_compound(&world, []physics.Compound_Child{physics.compound_child(last, physics.pose())});
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
	}
	_, status = physics.shape_import_compound(&world, []physics.Compound_Child{physics.compound_child(last, physics.pose())});
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, physics.world_clear(&world), physics.Status.Ok);
}

@(test)
triggers_nested_dense_chunks_and_part_capacity_retry :: proc(t: ^testing.T)
{
	triggers_test_dense_chunks_and_part_capacity_retry(t, .Nested);
}

@(test)
triggers_nested_allocation_failure_retains_children_and_warmed_queries :: proc(t: ^testing.T)
{
	for failure in 0..=24
	{
		tracker: allocation_test_tracker;
		description: physics.World_Description = small_world_description();
		description.gravity = {};
		description.threading.worker_count = 2;
		description.allocator = allocation_test_allocator(&tracker);
		world: physics.World;
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		shape: physics.Shape_Handle;
		shape, _ = physics.shape_add(&world, physics.sphere(1));
		inner: physics.Shape_Handle;
		inner_status: physics.Status;
		inner, inner_status = physics.shape_import_big_compound(&world, []physics.Compound_Child{physics.compound_child(shape, physics.pose())});
		if !testing.expect_value(t, inner_status, physics.Status.Ok)
		{
			return;
		}
		before: physics.Shape_Info;
		_, before, _ = physics.shape_borrow_raw(&world, inner);
		if failure > 0
		{
			tracker.fail_from = tracker.requests+failure;
		}
		outer: physics.Shape_Handle;
		status: physics.Status;
		outer, status = physics.shape_import_compound(&world, []physics.Compound_Child{physics.compound_child(inner, physics.pose()), physics.compound_child(inner, physics.pose({3, 0, 0}))});
		if status != .Ok
		{
			testing.expect_value(t, status, physics.Status.Capacity_Missing);
			after: physics.Shape_Info;
			_, after, _ = physics.shape_borrow_raw(&world, inner);
			testing.expect_value(t, after.reference_count, before.reference_count);
		}
		else if failure == 0
		{
			stat: physics.Static_Handle;
			static_status: physics.Status;
			stat, static_status = physics.static_add(&world, physics.static_body(outer, physics.pose()), .None);
			testing.expect_value(t, static_status, physics.Status.Ok);
			body: physics.Body_Handle;
			body, _ = physics.body_add(&world, physics.body_kinematic(shape, physics.pose({3.5, 0, 0}), {}, physics.body_activity(-1, 255)));
			testing.expect(t, body != physics.body_handle_invalid());
			testing.expect_value(t, physics.world_enable_triggers(&world, {pair_capacity=16, candidates_per_worker=32, child_capacity=256}), physics.Status.Ok);
			testing.expect_value(t, physics.collider_parts_reserve(&world, {instance_capacity=8, part_capacity=16, pair_capacity=16, observations_per_worker=64, event_subscription=.Enabled}), physics.Status.Ok);
			reference: physics.Collidable_Reference;
			reference, _ = physics.static_collidable_reference(&world, stat);
			_, status = physics.collider_part_set(&world, reference, 1, {role=.Trigger, options={.Stay}});
			testing.expect_value(t, status, physics.Status.Ok);
			query: physics.Query_Context;
			testing.expect_value(t, physics.query_context_init(&query, &world), physics.Status.Ok);
			parent: [4]physics.Trigger_Event;
			parts: [4]physics.Collider_Part_Event;
			for _ in 0..<3
			{
				testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
				_, _, _ = physics.trigger_events_drain(&world, parent[:]);
				_, _, _ = physics.trigger_part_events_drain(&world, parts[:]);
				_, status = physics.collision_query_with_context(&query, shape, physics.pose({3.5, 0, 0}), outer, physics.pose());
				testing.expect_value(t, status, physics.Status.Ok);
			}
			requests: int = tracker.requests;
			tracker.fail_from = requests+1;
			for _ in 0..<100
			{
				testing.expect_value(t, physics.trigger_mark_filters_dirty(&world), physics.Status.Ok);
				testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
				_, _, _ = physics.trigger_events_drain(&world, parent[:]);
				_, _, _ = physics.trigger_part_events_drain(&world, parts[:]);
				_, status = physics.collision_query_with_context(&query, shape, physics.pose({3.5, 0, 0}), outer, physics.pose());
				testing.expect_value(t, status, physics.Status.Ok);
			}
			testing.expect_value(t, tracker.requests, requests);
			testing.expect_value(t, physics.query_context_destroy(&query), physics.Status.Ok);
		}
		tracker.fail_from = tracker.requests+1;
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		allocation_test_empty(t, &tracker);
	}
}

@(test)
triggers_nested_missing_child_route_preserves_history :: proc(t: ^testing.T)
{
	triggers_test_missing_child_route_preserves_history(t, .Nested);
}

@(test)
triggers_nested_custom_routes_filters_and_failed_sample :: proc(t: ^testing.T)
{
	triggers_test_filters_custom_routes_and_failed_sample(t, .Nested);
}

@(test)
triggers_hierarchy_sweep_matches_flat_angular_reference :: proc(t: ^testing.T)
{
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer physics.world_destroy(&world);
	sphere: physics.Shape_Handle;
	sphere, _ = physics.shape_add(&world, physics.sphere(0.5));
	inner: physics.Shape_Handle;
	inner_status: physics.Status;
	inner, inner_status = physics.shape_import_compound(&world, []physics.Compound_Child{physics.compound_child(sphere, physics.pose({1, 0, 0}))});
	testing.expect_value(t, inner_status, physics.Status.Ok);
	nested: physics.Shape_Handle;
	ns: physics.Status;
	nested, ns = physics.shape_import_big_compound(&world, []physics.Compound_Child{physics.compound_child(inner, physics.pose({2, 0, 0}))});
	flat: physics.Shape_Handle;
	fs: physics.Status;
	flat, fs = physics.shape_import_big_compound(&world, []physics.Compound_Child{physics.compound_child(sphere, physics.pose({3, 0, 0}))});
	testing.expect_value(t, ns, physics.Status.Ok);
	testing.expect_value(t, fs, physics.Status.Ok);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&world);
	for offset in ([2]math.Vector3{{}, {100, -200, 30}})
	{
		for omega in ([3]f32{-1, 0, 1})
		{
			for order in ([2]simulation.Sweep_Task_Route_Order{.Expected, .Flipped})
			{
				pose_a: physics.Rigid_Pose = physics.pose(offset);
				pose_b: physics.Rigid_Pose = physics.pose(math.vector3_add(offset, {3, 2, 0}));
				va: physics.Body_Velocity = physics.velocity({0, 1, 0}, {0, 0, omega});
				vb: physics.Body_Velocity = physics.velocity({0, -0.25, 0}, {0, 0, 0.2});
				base: simulation.Sweep_Result;
				base_status: simulation.Physics_Status;
				base, base_status = simulation.sweep_task_registry_test(&sim.sweep_tasks,
					sphere if order == .Flipped else flat, flat if order == .Flipped else sphere,
					pose_b if order == .Flipped else pose_a, pose_a if order == .Flipped else pose_b,
					vb if order == .Flipped else va, va if order == .Flipped else vb, 2, 0.00001, 0.00001, 128,
					&sim.shapes, &sim.collision_tasks, pool=sim.pool);
				result: simulation.Sweep_Result;
				status: simulation.Physics_Status;
				result, status = simulation.sweep_task_registry_test(&sim.sweep_tasks,
					sphere if order == .Flipped else nested, nested if order == .Flipped else sphere,
					pose_b if order == .Flipped else pose_a, pose_a if order == .Flipped else pose_b,
					vb if order == .Flipped else va, va if order == .Flipped else vb, 2, 0.00001, 0.00001, 128,
					&sim.shapes, &sim.collision_tasks, pool=sim.pool);
				testing.expect_value(t, base_status, physics.Status.Ok);
				testing.expect_value(t, status, base_status);
				testing.expect_value(t, result.state, base.state);
				if result.state == .Hit
				{
					testing.expect(t, abs(result.t1-base.t1)<0.0001);
					testing.expect(t, math.vector3_distance(result.normal, base.normal)<0.001);
					testing.expect_value(t, result.child_a, base.child_a);
					testing.expect_value(t, result.child_b, base.child_b);
				}
			}
		}
	}
}
