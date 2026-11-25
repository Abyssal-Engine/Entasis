package collision_batching_tests

import core_math "core:math"
import "core:math/linalg"
import "core:testing"
import cooking "entasis:cooking"
import sim "entasis:internal/simulation"
import wide "entasis:internal/wide"
import math "entasis:math"
import physics "entasis:physics"

boundary_box_hull :: proc(world: ^physics.World, cooker: ^cooking.Cooking_Context,
	half: physics.Vector3,
) -> (physics.Shape_Handle, physics.Status)
{
	points: [8]physics.Vector3;
	for index in 0 ..< len(points)
	{
		points[index] = {
			half.x if index & 1 != 0 else -half.x,
			half.y if index & 2 != 0 else -half.y,
			half.z if index & 4 != 0 else -half.z,
		};
	}
	cooked, status := cooking.cook_hull(cooker, points[:]);
	if status != .Ok
	{
		return {}, status;
	}
	defer cooking.cooked_hull_destroy(&cooked);
	return physics.shape_import_convex_hull(world, &cooked.hull);
}

boundary_pair_query :: proc(world: ^physics.World, query: ^physics.Query_Context,
	probe, solid: physics.Shape_Handle, probe_pose, solid_pose: physics.Rigid_Pose, order: sim.Collision_Task_Route_Order,
) -> (physics.Manifold_Result, physics.Status)
{
	a, b := probe, solid;
	pose_a, pose_b := probe_pose, solid_pose;
	if order == .Flipped
	{
		a, b = b, a;
		pose_a, pose_b = pose_b, pose_a;
	}
	if query == nil
	{
		return physics.collision_query(world, a, pose_a, b, pose_b);
	}
	return physics.collision_query_with_context(query, a, pose_a, b, pose_b);
}

boundary_expect_direction :: proc(t: ^testing.T, manifold: physics.Manifold_Result,
	expected_normal: physics.Vector3, expected_depth, tolerance: f32,
)
{
	deepest: f32 = -max(f32);
	if manifold.kind == .Convex
	{
		testing.expect(t, manifold.convex.count > 0);
		testing.expectf(t, math.vector3_dot(manifold.convex.normal, expected_normal) > 0.99,
			"normal %v is not aligned with %v", manifold.convex.normal, expected_normal);
		for index in 0 ..< manifold.convex.count
		{
			contact := manifold.convex.contacts[index];
			deepest = max(deepest, contact.depth);
			testing.expectf(t, contact.depth <= expected_depth+tolerance, "contact %v exceeds %g", contact, expected_depth);
		}
	}
	else
	{
		testing.expect(t, manifold.nonconvex.count > 0);
		for index in 0 ..< manifold.nonconvex.count
		{
			contact := manifold.nonconvex.contacts[index];
			deepest = max(deepest, contact.depth);
			testing.expectf(t, math.vector3_dot(contact.normal, expected_normal) > 0.99 && contact.depth <= expected_depth+tolerance,
				"contact %v expected normal %v maximum depth %g", contact, expected_normal, expected_depth);
		}
	}
	testing.expectf(t, abs(deepest-expected_depth) <= tolerance, "deepest contact %g expected %g", deepest, expected_depth);
}

@(test)
compound_boundary_preserves_exterior_patches :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, physics.world_description_default()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	cooker: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init(&cooker), physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooking_context_destroy(&cooker);
	boundary_expect_finite_sphere_hulls(t, &world, &cooker);
	half, half_status := boundary_box_hull(&world, &cooker, {0.5, 0.2, 1});
	short, short_status := boundary_box_hull(&world, &cooker, {0.5, 0.2, 0.5});
	hull_probe, hull_status := boundary_box_hull(&world, &cooker, {0.02, 0.05, 0.1});
	slab, slab_status := physics.shape_add(&world, physics.box(2, 0.4, 2));
	if !testing.expect_value(t, half_status, physics.Status.Ok) ||
		!testing.expect_value(t, short_status, physics.Status.Ok) ||
		!testing.expect_value(t, hull_status, physics.Status.Ok) ||
		!testing.expect_value(t, slab_status, physics.Status.Ok)
	{
		return;
	}
	children: [2]physics.Compound_Child = {
		physics.compound_child(half, physics.pose({-0.5, 0, 0})),
		physics.compound_child(half, physics.pose({0.5, 0, 0})),
	};
	divided, divided_status := physics.shape_import_compound(&world, children[:]);
	big, big_status := physics.shape_import_big_compound(&world, children[:]);
	children[1] = physics.compound_child(short, physics.pose({0.5, 0, -0.5}));
	partial, partial_status := physics.shape_import_compound(&world, children[:]);
	if !testing.expect_value(t, divided_status, physics.Status.Ok) ||
		!testing.expect_value(t, big_status, physics.Status.Ok) ||
		!testing.expect_value(t, partial_status, physics.Status.Ok)
	{
		return;
	}

	ball, ball_status := physics.shape_add(&world, physics.sphere(0.05));
	capsule, capsule_status := physics.shape_add(&world, physics.capsule(0.02, 0.06));
	cylinder, cylinder_status := physics.shape_add(&world, physics.cylinder(0.02, 0.1));
	box, box_status := physics.shape_add(&world, physics.box(0.04, 0.1, 0.2));
	if !testing.expect_value(t, ball_status, physics.Status.Ok) ||
		!testing.expect_value(t, capsule_status, physics.Status.Ok) ||
		!testing.expect_value(t, cylinder_status, physics.Status.Ok) ||
		!testing.expect_value(t, box_status, physics.Status.Ok)
	{
		return;
	}
	probes: [5]physics.Shape_Handle = {ball, capsule, cylinder, box, hull_probe};
	for order in sim.Collision_Task_Route_Order
	{
		direction: f32 = -1 if order == .Flipped else 1;
		for probe, probe_index in probes
		{
			for support, support_index in ([3]physics.Shape_Handle{slab, divided, big})
			{
				manifold, status := boundary_pair_query(&world, nil, probe, support,
					physics.pose({0, 0.19, 0}), physics.pose(), order);
				if testing.expectf(t, status == .Ok, "slab probe=%d support=%d order=%v status=%v",
					probe_index, support_index, order, status)
				{
					boundary_expect_direction(t, manifold, {0, direction, 0}, 0.06, 0.0002);
				}
			}
		}
		manifold, status := boundary_pair_query(&world, nil, hull_probe, partial,
			physics.pose({0.015, 0, 0.5}), physics.pose(), order);
		if testing.expectf(t, status == .Ok, "exposed partial wall order=%v status=%v", order, status)
		{
			boundary_expect_direction(t, manifold, {direction, 0, 0}, 0.005, 0.0002);
		}
		// the probe crosses the end of the covering sibling at z=0
		pose: physics.Rigid_Pose = physics.pose({0.015, 0, 0.04});
		patch, patch_status := boundary_pair_query(&world, nil, box, partial, pose, physics.pose(), order);
		if !testing.expectf(t, patch_status == .Ok, "concave exposed corner order=%v status=%v", order, patch_status) ||
			!testing.expect_value(t, patch.kind, sim.Manifold_Kind.Nonconvex)
		{
			continue;
		}
		sides: [2]int;
		for row in patch.nonconvex.contacts[:patch.nonconvex.count]
		{
			anchor := math.vector3_add(row.offset, physics.Vector3{} if order == .Flipped else pose.position);
			if direction*row.normal.x > 0.99
			{
				sides[0] += 1;
				testing.expectf(t, anchor.z >= -0.0002 && anchor.z <= 0.1402 && abs(row.depth-0.005) < 0.0002,
					"partial x face hit the covered side: anchor=%v contact=%v", anchor, row);
			}
			else if direction*row.normal.z > 0.99
			{
				sides[1] += 1;
				testing.expectf(t, anchor.x >= -0.0002 && anchor.x <= 0.0352 && abs(row.depth-0.06) < 0.0002,
					"partial z face hit the covered side: anchor=%v contact=%v", anchor, row);
			}
			else
			{
				testing.expectf(t, direction*row.normal.z > 0.99, "concave corner returned a buried normal: %v", row);
			}
		}
		testing.expectf(t, sides[0] > 0 && sides[1] > 0, "concave corner exposed patches=%v manifold=%v", sides, patch);
	}
	boundary_moving_speculative_seam(t, &world, half, slab, divided);
	boundary_acute_prism_seam(t, &world, &cooker);
	boundary_hull_closure_edges(t, &world, &cooker);
	boundary_expect_breach_finite_patch(t, &world, &cooker);
	boundary_finite_sections(t, &world, &cooker);
	boundary_expect_bridge_opposed_rank(t, &world, &cooker);
	boundary_nested_producers(t, &world, nil);
}

@(test)
compound_boundary_curved_recovery_respects_incumbent :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, physics.world_description_default()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	cooker: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init(&cooker), physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooking_context_destroy(&cooker);
	sphere, sphere_status := physics.shape_add(&world, physics.sphere(0.25));
	cube, cube_status := boundary_box_hull(&world, &cooker, {1, 1, 1});
	native, borrow_status := physics.world_borrow_simulation(&world);
	if !testing.expect_value(t, sphere_status, physics.Status.Ok) ||
		!testing.expect_value(t, cube_status, physics.Status.Ok) ||
		!testing.expect_value(t, borrow_status, physics.Status.Ok)
	{
		return;
	}
	poses := [2]physics.Rigid_Pose{physics.pose({1, 0, 0}), physics.pose({})};
	registry := sim.simulation_shape_registry(native);
	roots: [2]sim.Compound_Boundary_Root;
	for shape, i in ([2]physics.Shape_Handle{sphere, cube})
	{
		data, _, resolved := sim.shape_registry_resolve(registry, shape);
		if !testing.expect_value(t, resolved, physics.Status.Ok)
		{
			return;
		}
		roots[i] = {data, int(sim.typed_index_type(shape)), poses[i]};
	}
	exit_distance :: f64(0.25);
	inside := f64(core_math.nextafter_f32(f32(exit_distance), 0));
	outside := f64(core_math.nextafter_f32(f32(exit_distance), 1));
	for order in sim.Collision_Task_Route_Order
	{
		first := 0 if order == .Expected else 1;
		pair := sim.Compound_Boundary_Pair{a=roots[first], b=roots[1-first], origin=roots[first].pose.position,
			shapes=registry, tasks=&native.collision_tasks};
		a := sim.boundary_record_leaf(&pair, pair.a, 0, nil);
		b := sim.boundary_record_leaf(&pair, pair.b, 0, nil);
		direction := [3]f64{1, 0, 0} if order == .Expected else [3]f64{-1, 0, 0};
		for frontier in ([2]f64{0, 0.0625})
		{
			for incumbent in ([6]f64{0.125, inside, exit_distance, outside, 0.5, core_math.F64_MAX})
			{
				exit, initial, status := sim.boundary_extension(&pair, a, b, direction, frontier, .Exit, incumbent);
				expected := min(incumbent, exit_distance);
				testing.expectf(t, status == .Ok && initial == .Positive && exit == expected,
					"order=%v frontier=%g incumbent=%g exit=%g expected=%g relation=%v status=%v",
					order, frontier, incumbent, exit, expected, initial, status);
			}
		}
		relations := [3]sim.Boundary_Relation{.Positive, .Touching, .Separated};
		for frontier, i in ([3]f64{inside, exit_distance, outside})
		{
			point, relation, status := sim.boundary_extension(&pair, a, b, direction, frontier, .Relation, 0.5);
			testing.expectf(t, status == .Ok && relation == relations[i] && point == frontier,
				"order=%v frontier=%g relation=%v expected=%v status=%v", order, frontier, relation, relations[i], status);
		}
		separated := sim.boundary_translated(a, direction*0.5);
		exit, relation, status := sim.boundary_extension(&pair, separated, b, -direction, 0, .Exit, 0.5);
		testing.expectf(t, status == .Ok && relation == .Separated && exit == 0,
			"order=%v separated frontier exit=%g relation=%v status=%v", order, exit, relation, status);
	}
	boundary_expect_prepared_sphere_blockers(t, &world, native, sphere, cube);
}

boundary_expect_prepared_sphere_blockers :: proc(t: ^testing.T, world: ^physics.World, native: ^sim.Simulation,
	sphere, cube: physics.Shape_Handle,
)
{
	children := [2]physics.Compound_Child{
		physics.compound_child(cube, physics.pose()), physics.compound_child(cube, physics.pose({0.25, 0, 0})),
	};
	compound, added := physics.shape_import_compound(world, children[:]);
	if !testing.expect_value(t, added, physics.Status.Ok)
	{
		return;
	}
	registry := sim.simulation_shape_registry(native);
	roots: [2]sim.Compound_Boundary_Root;
	for shape, i in ([2]physics.Shape_Handle{sphere, compound})
	{
		data, _, status := sim.shape_registry_resolve(registry, shape);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		roots[i] = {data, int(sim.typed_index_type(shape)), physics.pose({1, 0, 0}) if i == 0 else physics.pose()};
	}
	for order in sim.Collision_Task_Route_Order
	{
		first := 0 if order == .Expected else 1;
		pair := sim.Compound_Boundary_Pair{a=roots[first], b=roots[1-first], origin=roots[first].pose.position,
			shapes=registry, tasks=&native.collision_tasks};
		ball: [1]sim.Boundary_Resolved_Leaf;
		hulls: [2]sim.Boundary_Resolved_Leaf;
		if !testing.expect_value(t, sim.boundary_resolve_leaves(&pair, roots[0], ball[:]), physics.Status.Ok) ||
			!testing.expect_value(t, sim.boundary_resolve_leaves(&pair, roots[1], hulls[:]), physics.Status.Ok)
		{
			return;
		}
		pair.leaves_a, pair.leaves_b = ball[:], hulls[:];
		if order == .Flipped
		{
			pair.leaves_a, pair.leaves_b = hulls[:], ball[:];
		}
		uncached := pair;
		entries: [2]sim.Boundary_Active_Pair;
		geometry := sim.Boundary_Geometry{active=entries[:]};
		pair.geometry = &geometry;
		if !testing.expect_value(t, sim.boundary_prepare_active(&pair), physics.Status.Ok) ||
			!testing.expect(t, geometry.active_state == .Ready && len(geometry.active) == 2 && geometry.active_all_positive == .Present)
		{
			return;
		}
		direction := [3]f64{1, 0, 0} if order == .Expected else [3]f64{-1, 0, 0};
		testing.expect_value(t, sim.boundary_incumbent_blocked(&pair, direction, 0.375), sim.Reference_State.Present);
		testing.expect_value(t, sim.boundary_incumbent_blocked(&pair, direction, 0.5), sim.Reference_State.Missing);
		prepared, original := sim.Boundary_Recovery{exit=0.75}, sim.Boundary_Recovery{exit=0.75};
		if testing.expect_value(t, sim.boundary_try_direction(&pair, direction, &prepared), physics.Status.Ok) &&
			testing.expect_value(t, sim.boundary_try_direction(&uncached, direction, &original), physics.Status.Ok)
		{
			testing.expectf(t, prepared.exit == 0.5 && prepared.exit == original.exit && prepared.direction == original.direction &&
				prepared.manifold.count > 0 && prepared.manifold == original.manifold,
				"order=%v prepared exit=%g manifold=%v uncached exit=%g manifold=%v", order, prepared.exit, prepared.manifold, original.exit, original.manifold);
		}
		if order == .Expected
		{
			pair.fixed_b = &hulls[0].leaf;
		}
		else
		{
			pair.fixed_a = &hulls[0].leaf;
		}
		testing.expect_value(t, sim.boundary_incumbent_blocked(&pair, direction, 0.375), sim.Reference_State.Missing);
	}
}

boundary_expect_sphere_relation :: proc(t: ^testing.T, native: ^sim.Simulation, shapes: [2]physics.Shape_Handle,
	poses: [2]physics.Rigid_Pose, exit_direction: [3]f64, expected: sim.Boundary_Relation, check_exit: bool = false,
)
{
	registry := sim.simulation_shape_registry(native);
	roots: [2]sim.Compound_Boundary_Root;
	for shape, i in shapes
	{
		data, _, status := sim.shape_registry_resolve(registry, shape);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		roots[i] = {data, int(sim.typed_index_type(shape)), poses[i]};
	}
	for order in sim.Collision_Task_Route_Order
	{
		first := 0 if order == .Expected else 1;
		pair := sim.Compound_Boundary_Pair{a=roots[first], b=roots[1-first], origin=roots[first].pose.position,
			shapes=registry, tasks=&native.collision_tasks};
		a := sim.boundary_record_leaf(&pair, pair.a, 0, nil);
		b := sim.boundary_record_leaf(&pair, pair.b, 0, nil);
		direction := exit_direction if order == .Expected else -exit_direction;
		_, relation, status := sim.boundary_extension(&pair, a, b, direction, 0, .Relation);
		testing.expectf(t, status == .Ok && relation == expected,
			"finite sphere/hull pose=%v order=%v relation=%v status=%v expected=%v", poses[0], order, relation, status, expected);
		if check_exit
		{
			inward := sim.boundary_translated(a, -0.0001*direction);
			exit, initial, exit_status := sim.boundary_extension(&pair, inward, b, direction, 0, .Exit);
			_, before, before_status := sim.boundary_extension(&pair, inward, b, direction, exit-1e-7, .Relation);
			_, after, after_status := sim.boundary_extension(&pair, inward, b, direction, exit+1e-7, .Relation);
			testing.expectf(t, exit_status == .Ok && before_status == .Ok && after_status == .Ok &&
				initial == .Positive && exit > 0 && before == .Positive && after == .Separated,
				"finite sphere/hull pose=%v order=%v exit=%g before=%v after=%v", poses[0], order, exit, before, after);
		}
	}
}

boundary_bank_hulls :: proc(t: ^testing.T, world: ^physics.World) -> (shapes: [2]physics.Shape_Handle, ok: bool)
{
	// recorded local geometry of the two adjacent Bridge bank leaves. preserve
	// the original Float32 vertices and face rings through shape import
	points: [2][3][8]f32 = {
		{{-2.9362359, -2.9362359, 5.8637643, -2.9362359, -2.9362359, 5.8637643, -2.9362359, -2.9362359},
		 {0.982503, 0.44673932, 0.72318995, -0.72576725, -0.72576725, -0.72576725, 0.982503, 0.982503},
		 {-0.5787705, 0.7332717, -0.093449965, -0.5787705, 0.7332717, -0.093449965, -0.5787705, -0.5787705}},
		{{2.8887458, -5.9112544, 2.8887458, 2.8887458, -5.9112544, 2.8887458, 2.8887458, 2.8887458},
		 {0.82269824, 0.54624754, 0.49751246, -0.626259, -0.626259, -0.626259, 0.82269824, 0.82269824},
		 {-0.73560464, 0.09111703, 0.6927043, -0.73560464, 0.09111703, 0.6927043, -0.73560464, -0.73560464}},
	};
	planes: [2][4][8]f32 = {
		{{0.00643154, 0.0935338, 0.05506638, -1, 0, 0, 0, 0},
		 {0.92577016, 0, 0, 0, -1, 0, 0, 0},
		 {0.37803206, 0.9956161, -0.9984827, 0, 0, 0, 0, 0},
		 {0.67189366, 0.4554198, 0.41620445, 2.9362359, 0.72576725, -max(f32), -max(f32), -max(f32)}},
		{{0, 1, -0.09353379, -0.009775439, -0.06820301, 0, 0, 0},
		 {-1, 0, 0, 0.9750021, 0, 0, 0, 0},
		 {0, 0, -0.9956161, 0.22198056, 0.9976715, 0, 0, 0},
		 {0.626259, 2.8887458, 0.46218446, 0.6106038, 0.4940702, -max(f32), -max(f32), -max(f32)}},
	};
	starts: [2][5]i32 = {{0, 3, 7, 11, 15}, {0, 3, 7, 11, 14}};
	indices: [2][18]i32 = {
		{0, 1, 2, 1, 4, 5, 2, 2, 5, 3, 0, 3, 4, 1, 0, 4, 3, 5},
		{4, 3, 5, 2, 5, 3, 0, 3, 4, 1, 0, 0, 1, 2, 4, 5, 2, 1},
	};
	for i in 0..<2
	{
		vertices := transmute(wide.Vector3_Wide)points[i];
		face_planes := transmute(sim.Hull_Bounding_Plane_Bundle)planes[i];
		hull := sim.Convex_Hull{points={memory=&vertices, length=1},
			bounding_planes={memory=&face_planes, length=1},
			face_start_indices={memory=&starts[i][0], length=5},
			face_vertex_indices={memory=&indices[i][0], length=18}, point_count=6};
		shape, status := physics.shape_import_convex_hull(world, &hull);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		shapes[i] = shape;
	}
	ok = true;
	return;
}

boundary_expect_finite_sphere_hulls :: proc(t: ^testing.T, world: ^physics.World, cooker: ^cooking.Cooking_Context)
{
	radius: f32 = 0.28;
	sphere, sphere_status := physics.shape_add(world, physics.sphere(radius));
	cube, cube_status := boundary_box_hull(world, cooker, {1, 1, 1});
	native, status := physics.world_borrow_simulation(world);
	if !testing.expect_value(t, sphere_status, physics.Status.Ok) ||
		!testing.expect_value(t, cube_status, physics.Status.Ok) ||
		!testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	halfspace := physics.pose({0, -1, 0});
	levels := [3]f32{core_math.nextafter_f32(radius, 0), radius, core_math.nextafter_f32(radius, 1)};
	features := [4]physics.Vector3{{0, 0, 0}, {1, 0, 0}, {1, 0, 1}, {1.1, 0, 1}};
	relations := [3]sim.Boundary_Relation{.Positive, .Touching, .Separated};
	for position, feature in features
	{
		for level, i in levels
		{
			point := position;
			point.y = level;
			expected := relations[i] if feature < 3 else .Separated;
			boundary_expect_sphere_relation(t, native, {sphere, cube}, {physics.pose(point), halfspace}, {0, 1, 0}, expected);
		}
	}
	boundary_expect_sphere_relation(t, native, {sphere, cube}, {halfspace, halfspace}, {0, 1, 0}, .Positive);
	boundary_expect_sphere_hull_face_order(t, world, cooker, native);

	bank_leaves, imported := boundary_bank_hulls(t, world);
	if !imported
	{
		return;
	}
	bank_poses := [2]physics.Rigid_Pose{physics.pose({-5.8637643, -0.4742328, -7.3599596}), physics.pose({-2.8887458, -0.573741, -6.717805})};
	children := [2]physics.Compound_Child{physics.compound_child(bank_leaves[0], bank_poses[0]), physics.compound_child(bank_leaves[1], bank_poses[1])};
	bank, bank_status := physics.shape_import_compound(world, children[:]);
	large_bank, large_status := physics.shape_import_big_compound(world, children[:]);
	if !testing.expect_value(t, bank_status, physics.Status.Ok) || !testing.expect_value(t, large_status, physics.Status.Ok)
	{
		return;
	}
	centers := [2]physics.Vector3{{-8.628769, 0.23626769, -6.5348725}, {-7.099042, 0.25015682, -6.6185274}};
	directions := [2][3]f64{{0.007143724, 0.9230172, 0.38469243}, {0.03089262, 0.80170405, 0.59692246}};
	for center, i in centers
	{
		probe := physics.pose(center);
		boundary_expect_sphere_relation(t, native, {sphere, bank_leaves[0]}, {probe, bank_poses[0]},
			linalg.normalize(directions[i]), .Positive if i == 0 else .Separated, true);
		boundary_expect_sphere_relation(t, native, {sphere, bank_leaves[1]}, {probe, bank_poses[1]},
			linalg.normalize(directions[i]), .Positive);
		for shape in ([2]physics.Shape_Handle{bank, large_bank})
		{
			for order in sim.Collision_Task_Route_Order
			{
				manifold, query_status := boundary_pair_query(world, nil, sphere, shape, probe, physics.pose(), order);
				if testing.expect_value(t, query_status, physics.Status.Ok) && testing.expect_value(t, manifold.kind, sim.Manifold_Kind.Nonconvex)
				{
					deepest: f32;
					for row in manifold.nonconvex.contacts[:manifold.nonconvex.count]
					{
						deepest = max(deepest, row.depth);
					}
					testing.expectf(t, deepest > 0.001, "bank fixture=%d order=%v depth=%g", i, order, deepest);
				}
			}
		}
	}
}

boundary_expect_sphere_hull_face_order :: proc(t: ^testing.T, world: ^physics.World, cooker: ^cooking.Cooking_Context,
	native: ^sim.Simulation,
)
{
	sphere, sphere_status := physics.shape_add(world, physics.sphere(0.25));
	if !testing.expect_value(t, sphere_status, physics.Status.Ok)
	{
		return;
	}
	points, starts, indices := cube_hull_data();
	for &point in points
	{
		point.x *= 0.7;
		point.z *= 0.7;
	}
	with_midpoint: [9]physics.Vector3;
	copy(with_midpoint[:8], points[:]);
	with_midpoint[8] = {points[3].x, points[3].y, 0};
	reordered: [24]i32;
	for start, face in starts
	{
		source := starts[len(starts)-1-face];
		copy(reordered[start:start+4], indices[source:source+4]);
	}
	// the top face's unnormalized area has two Float32 factors of 0.7.
	// its square rounds in Float64, leaving an unresolved exact tangency.
	// the side face's area has only one such factor and certifies touching
	centers := [8]physics.Vector3{
		{0.125, core_math.nextafter_f32(1.25, 1), 0}, {0.125, 1.25, 0},
		{0.125, core_math.nextafter_f32(1.25, 2), 0}, {f32(0.7)+0.25, 0, 0},
		{f32(0.7)+0.1875, 1.1875, 0},
		{f32(0.7)+0.125, 1.125, 0.7}, {f32(0.7)+0.0625, 1.125, 0.7}, {f32(0.7)+0.375, 0, 0},
	};
	// the fifth center misses an edge despite reaching both incident planes.
	// two subsequent centers strictly cover the same vertex before the final miss
	expected := [8]sim.Boundary_Relation{.Positive, .Unresolved, .Separated, .Touching, .Separated, .Positive, .Positive, .Separated};
	registry := sim.simulation_shape_registry(native);
	for rings in ([2][24]i32{indices, reordered})
	{
		// subdivide both incident rings. the first top triangle is collinear,
		// while the rest of its fan still defines the top face
		face_starts: [6]i32;
		face_indices: [26]i32;
		count: int;
		for start, face in starts
		{
			face_starts[face] = i32(count);
			for j in 0..<4
			{
				a, b := rings[int(start)+j], rings[int(start)+(j+1)%4];
				face_indices[count] = a;
				count += 1;
				if (a == 3 && b == 7) || (a == 7 && b == 3)
				{
					face_indices[count] = 8;
					count += 1;
				}
			}
		}
		hull, status := boundary_captured_hull(world, cooker, with_midpoint[:], face_starts[:], face_indices[:count]);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		children := [2]physics.Compound_Child{
			physics.compound_child(hull, physics.pose()), physics.compound_child(hull, physics.pose({0.125, 0, 0})),
		};
		compound, added := physics.shape_import_compound(world, children[:]);
		if !testing.expect_value(t, added, physics.Status.Ok)
		{
			return;
		}
		roots: [2]sim.Compound_Boundary_Root;
		for shape, i in ([2]physics.Shape_Handle{sphere, compound})
		{
			data, _, s := sim.shape_registry_resolve(registry, shape);
			if !testing.expect_value(t, s, physics.Status.Ok)
			{
				return;
			}
			roots[i] = {data, int(sim.typed_index_type(shape)), physics.pose()};
		}
		for rotation in ([2]physics.Quaternion{{w=1}, {x=0.5, y=0.5, z=0.5, w=0.5}})
		{
			roots[1].pose.orientation = rotation;
			boundary_expect_sphere_hull_frames(t, native, roots, centers[:], expected[:]);
		}
		// both oblique misses stay within the world-axis bounds. the collinear
		// triangle has uncertain squared normal after rotation, so both full
		// classifications remain unresolved even when a regular face excludes overlap
		roots[1].pose.orientation = math.quaternion_from_axis_angle({0, 0, 1}, 0.75);
		oblique := [3]physics.Vector3{centers[7], {0.125, 1.375, 0}, centers[5]};
		oblique_expected := [3]sim.Boundary_Relation{.Unresolved, .Unresolved, .Positive};
		boundary_expect_sphere_hull_frames(t, native, roots, oblique[:], oblique_expected[:]);
	}
}

boundary_expect_sphere_hull_frames :: proc(t: ^testing.T, native: ^sim.Simulation, roots: [2]sim.Compound_Boundary_Root,
	centers: []physics.Vector3, expected: []sim.Boundary_Relation,
)
{
	registry := sim.simulation_shape_registry(native);
	frame_bytes :: 14*size_of(sim.Boundary_Finite_Triangle)+2*size_of(sim.Boundary_Finite_Hull);
	entry_bytes :: size_of(sim.Boundary_Active_Pair);
	for order in sim.Collision_Task_Route_Order
	{
		first := 0 if order == .Expected else 1;
		pair := sim.Compound_Boundary_Pair{a=roots[first], b=roots[1-first], shapes=registry, tasks=&native.collision_tasks};
		ball: [1]sim.Boundary_Resolved_Leaf;
		hulls: [2]sim.Boundary_Resolved_Leaf;
		if !testing.expect_value(t, sim.boundary_resolve_leaves(&pair, roots[0], ball[:]), physics.Status.Ok) ||
			!testing.expect_value(t, sim.boundary_resolve_leaves(&pair, roots[1], hulls[:]), physics.Status.Ok)
		{
			return;
		}
		pair.leaves_a, pair.leaves_b = ball[:], hulls[:];
		if order == .Flipped
		{
			pair.leaves_a, pair.leaves_b = hulls[:], ball[:];
		}
		entries: [2+(frame_bytes+entry_bytes-1)/entry_bytes]sim.Boundary_Active_Pair;
		for available in ([2]int{len(entries)-1, len(entries)})
		{
			geometry := sim.Boundary_Geometry{active=entries[:available]};
			pair.geometry = &geometry;
			if !testing.expect_value(t, sim.boundary_prepare_active(&pair), physics.Status.Ok) ||
				!testing.expect_value(t, len(geometry.active), 2) ||
				!testing.expect_value(t, len(geometry.finite_hulls), 1 if available == len(entries) else 0)
			{
				return;
			}
			for center, i in centers
			{
				motion := sim.boundary_f64(math.quaternion_transform(center, roots[1].pose.orientation));
				a := sim.boundary_translated(pair.leaves_a[0].leaf, motion if order == .Expected else -motion);
				b := pair.leaves_b[0].leaf;
				uncached := sim.boundary_sphere_hull_relation(a, b);
				positive := sim.boundary_sphere_hull_endpoint_positive(a, b, &geometry);
				actual := sim.boundary_sphere_hull_relation(a, b, &geometry);
				testing.expectf(t, actual == uncached && actual == expected[i] && (positive == .Present) == (uncached == .Positive),
					"order=%v rotation=%v center=%v scratch=%d relation=%v positive=%v uncached=%v expected=%v",
					order, roots[1].pose.orientation, center, available, actual, positive, uncached, expected[i]);
			}
		}
	}
}

boundary_captured_hull :: proc(world: ^physics.World, cooker: ^cooking.Cooking_Context,
	points: []physics.Vector3, starts, indices: []i32,
) -> (physics.Shape_Handle, physics.Status)
{
	hull: sim.Convex_Hull;
	status := sim.convex_hull_create(&hull, raw_data(points), len(points), raw_data(starts), len(starts),
		raw_data(indices), len(indices), &cooker.pool);
	if status != .Ok
	{
		return {}, status;
	}
	defer sim.convex_hull_dispose(&hull, &cooker.pool);
	return physics.shape_import_convex_hull(world, &hull);
}

boundary_breach_finite_patch_fixture :: proc(t: ^testing.T, world: ^physics.World, cooker: ^cooking.Cooking_Context,
) -> (shapes: [2]physics.Shape_Handle, poses: [2]physics.Rigid_Pose, ok: bool)
{
	// recorded Breach hulls from the first Same Area false whole-wall exit.
	// child 4 produces the anchors, and children 24 and 27 bound their exposure
	leaf_points := [12]physics.Vector3{
		{0.7917279, 1.1332042, -0.32251325},
		{0.7917279, 1.1332042, 0.29748675},
		{-0.13820866, 1.1332042, 0.29748675},
		{-1.3496749, -0.34159565, 0.29748675},
		{-1.5900775, -0.7335955, 0.24634716},
		{0.7917279, -1.1449707, -0.32251325},
		{0.7917279, -0.43537793, 0.29748675},
		{-1.484803, -0.664472, 0.29748675},
		{0.37313357, 1.1332042, -0.32251325},
		{-0.4260635, 1.1332042, 0.10466876},
		{-1.4150538, -0.34159562, 0.25369304},
		{-0.80110514, -1.3052622, -0.32251325},
	};
	leaf_starts := [8]i32{0, 4, 9, 13, 18, 22, 26, 31};
	leaf_indices := [36]i32{
		8, 0, 5, 11, 2, 1, 0, 8, 9, 0, 1, 6, 5, 6, 1, 2, 3, 7,
		3, 2, 9, 10, 7, 3, 10, 4, 4, 11, 5, 6, 7, 4, 10, 9, 8, 11,
	};
	leaf, leaf_status := boundary_captured_hull(world, cooker, leaf_points[:], leaf_starts[:], leaf_indices[:]);
	if !testing.expect_value(t, leaf_status, physics.Status.Ok)
	{
		return;
	}
	edge_points := [6]physics.Vector3{
		{0.18798089, 0.26880366, 0.022598207},
		{-0.022235513, 0.0128929615, 0.022598207},
		{0.08211523, 0.015847147, 0.022598207},
		{0.1824674, 0.26880366, 0.018905014},
		{-0.15460855, -0.095260635, -0.0065606833},
		{-0.14764091, -0.26240745, -0.053297132},
	};
	edge_starts := [5]i32{0, 3, 7, 11, 15};
	edge_indices := [18]i32{
		0, 1, 2, 1, 0, 3, 4, 3, 0, 2, 5, 1, 4, 5, 2, 3, 5, 4,
	};
	edge, edge_status := boundary_captured_hull(world, cooker, edge_points[:], edge_starts[:], edge_indices[:]);
	if !testing.expect_value(t, edge_status, physics.Status.Ok)
	{
		return;
	}
	cover_points := [4]physics.Vector3{
		{0.0038762987, -0.04917133, 0.0072897077},
		{0.2574639, 0.259538, 0.0072897077},
		{-0.13284366, -0.053041875, 0.0072897077},
		{-0.12849654, -0.15732476, -0.021869153},
	};
	cover_starts := [4]i32{0, 3, 6, 9};
	cover_indices := [12]i32{
		2, 0, 1, 1, 0, 3, 3, 0, 2, 1, 3, 2,
	};
	cover, cover_status := boundary_captured_hull(world, cooker, cover_points[:], cover_starts[:], cover_indices[:]);
	if !testing.expect_value(t, cover_status, physics.Status.Ok)
	{
		return;
	}
	fragment_points := [25]physics.Vector3{
		{-0.59078443, -0.48135138, -0.31706125},
		{-0.30701724, -0.6513802, -0.03342463},
		{-0.27688262, -0.15687437, 0.28425598},
		{-0.20216444, -0.12085427, 0.30293876},
		{-0.14761871, 0.5417949, -0.31706125},
		{-0.63069683, -0.38632715, -0.31706125},
		{-0.50458527, 0.13622092, -0.31706125},
		{-0.3882518, 0.29530185, -0.29654166},
		{-0.36892065, 0.33320653, -0.31706125},
		{-0.3998231, 0.29938352, -0.31706125},
		{0.25841808, 0.5524404, -0.31706125},
		{-0.14193648, -0.68133205, 0.093634516},
		{-0.06314767, -0.5350401, 0.24886318},
		{0.047096394, -0.33829635, 0.30293876},
		{0.07516697, -0.6425779, 0.21773599},
		{0.32524294, -0.33042204, 0.30293876},
		{0.32959005, -0.4347049, 0.2737799},
		{0.71348006, -0.019500315, 0.30293876},
		{0.71388346, -0.019642726, 0.3028128},
		{0.25931755, 0.2175021, 0.30293876},
		{0.030253818, 0.6722102, -0.31706125},
		{0.31591246, 0.6921094, -0.31706125},
		{0.5216541, 0.5870358, -0.15976979},
		{0.35473576, 0.22414902, 0.30293876},
		{0.5283079, 0.5820212, -0.15255356},
	};
	fragment_starts := [17]i32{0, 9, 15, 24, 28, 32, 36, 41, 45, 49, 52, 55, 58, 61, 66, 70, 74};
	fragment_indices := [80]i32{
		10, 0, 5, 6, 9, 8, 4, 20, 21, 3, 13, 15, 17, 23, 19, 0, 10, 22,
		24, 18, 16, 14, 11, 1, 5, 0, 1, 2, 2, 1, 11, 12, 13, 3, 2, 12,
		2, 3, 19, 20, 4, 2, 4, 8, 7, 2, 7, 9, 6, 2, 6, 5, 7, 8,
		9, 10, 21, 22, 11, 14, 12, 12, 14, 16, 15, 13, 17, 15, 16, 18, 23, 17,
		18, 24, 19, 23, 24, 22, 21, 20,
	};
	fragment, fragment_status := boundary_captured_hull(world, cooker, fragment_points[:], fragment_starts[:], fragment_indices[:]);
	if !testing.expect_value(t, fragment_status, physics.Status.Ok)
	{
		return;
	}
	poses = {physics.pose({-0.0010443926, 2.2246614, 0.49227598}),
		physics.pose({-0.21485727, 2.751311, 0.007192073}, {0.0024811695, 0.0005506158, 0.0026875988, 0.9999932})};
	children: [3]physics.Compound_Child;
	leaf_center := physics.Vector3{1.808272, 3.0267956, 0.01251325};
	children[0] = physics.compound_child(leaf, physics.pose(math.vector3_subtract(leaf_center, poses[0].position)));
	edge_center := physics.Vector3{0.27061617, 2.4163961, 0.28740183};
	children[1] = physics.compound_child(edge, physics.pose(math.vector3_subtract(edge_center, poses[0].position)));
	cover_center := physics.Vector3{0.24450421, 2.4784606, 0.30271032};
	children[2] = physics.compound_child(cover, physics.pose(math.vector3_subtract(cover_center, poses[0].position)));
	wall, wall_status := physics.shape_import_compound(world, children[:]);
	if !testing.expect_value(t, wall_status, physics.Status.Ok)
	{
		return;
	}
	return {wall, fragment}, poses, true;
}

boundary_expect_breach_finite_patch :: proc(t: ^testing.T, world: ^physics.World, cooker: ^cooking.Cooking_Context)
{
	shapes, captured, imported := boundary_breach_finite_patch_fixture(t, world, cooker);
	native, status := physics.world_borrow_simulation(world);
	if !imported || !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	registry := sim.simulation_shape_registry(native);
	wall, _, ws := sim.shape_registry_resolve(registry, shapes[0]);
	fragment, _, fs := sim.shape_registry_resolve(registry, shapes[1]);
	if !testing.expect_value(t, ws, physics.Status.Ok) || !testing.expect_value(t, fs, physics.Status.Ok)
	{
		return;
	}
	normal := physics.Vector3{0.5075423, -0.40930578, -0.7582015};
	rows := [4]sim.Collision_Child_Contact_Payload{
		{offset={0.45452398, 0.46053863, -0.18570384}, depth=0.0014225906, feature_id=3331},
		{offset={0.3942625, 0.46053863, -0.22606969}, depth=0.0014008286, feature_id=1802},
		{offset={0.47694176, 0.5838314, -0.23852807}, depth=0.00045495637, feature_id=1801},
		{offset={0.49997014, 0.50977445, -0.1823535}, depth=0.0010493537, feature_id=1028},
	};
	for rotation in ([2]physics.Quaternion{{w=1}, {y=1}})
	{
		poses := captured;
		for &pose in poses
		{
			pose.position = math.quaternion_transform(pose.position, rotation);
			pose.orientation = math.quaternion_concatenate(pose.orientation, rotation);
		}
		for order in sim.Collision_Task_Route_Order
		{
			first := 0 if order == .Expected else 1;
			roots := [2]sim.Compound_Boundary_Root{{wall, sim.COMPOUND_TYPE_ID, poses[0]}, {fragment, sim.CONVEX_HULL_TYPE_ID, poses[1]}};
			pair := sim.Compound_Boundary_Pair{a=roots[first], b=roots[1-first], origin=roots[first].pose.position,
				shapes=registry, tasks=&native.collision_tasks};
			offset := math.vector3_subtract(poses[1].position, poses[0].position);
			record := sim.Collision_Batcher_Child_Scratch{manifold={header={contact_count=4, completed=.Present}}};
			record.manifold.header.normal = math.quaternion_transform(normal, rotation);
			for row, i in rows
			{
				record.manifold.contacts[i] = row;
				record.manifold.contacts[i].offset = math.quaternion_transform(row.offset, rotation);
			}
			keys: [4]u16;
			patches: sim.Compound_Boundary_Contacts;
			origins: [4]sim.Collision_Reduction_Candidate_Reference;
			groups := sim.Boundary_Group_Records{children={combined={memory=&record, length=1}, length=1, format=.Combined},
				flags={memory=&keys[0], length=4}, offset_b=offset, patches=&patches, patch_origins=&origins,
				flipped=.Present if order == .Flipped else .Missing};
			sim.boundary_group_write(&groups, 0, 0, {.Checked, .Positive});
			sim.boundary_group_write(&groups, 0, 1, {.Exterior, .Raw});
			sim.boundary_group_write(&groups, 0, 2, {.Exterior, .Raw});
			sim.boundary_group_write(&groups, 0, 3, {.Checked, .Positive});
			a, b, leaf_status := sim.boundary_group_leaves(&pair, &groups, 0, 3);
			if !testing.expect_value(t, leaf_status, physics.Status.Ok)
			{
				continue;
			}
			shallow := sim.boundary_group_row(&groups, 0, 1);
			coincident := [2]sim.Contact{shallow, shallow};
			source_ids := [2]i32{1, 0};
			testing.expect_value(t, sim.boundary_selected_source(coincident[:], source_ids[:], shallow), i32(0));
			clear, shallow_status := sim.boundary_contact_clears(&pair, a, b, shallow, .Missing);
			testing.expect_value(t, shallow_status, physics.Status.Ok);
			testing.expect_value(t, clear, sim.Reference_State.Missing);
			coverage, test_status := sim.boundary_contact_group(&pair, &groups, 0, 3, order, .Coverage);
			testing.expectf(t, test_status == .Ok && coverage == .Present,
				"Breach finite face coverage order=%v rotation=%v coverage=%v status=%v", order, rotation, coverage, test_status);
			projected, projected_status := sim.boundary_group_offer(&pair, &groups, a, b, 0, 0, 1, {.Exterior, .Projected}, .Missing);
			testing.expectf(t, projected_status == .Ok && projected == .Missing,
				"projected shallow row covered the deeper seed order=%v rotation=%v", order, rotation);
			record.manifold.header.producer = .Projected;
			unresolved, unresolved_status := sim.boundary_group_offer(&pair, &groups, a, b, 0, 0, 1, {.Exterior, .Raw}, .Missing);
			testing.expectf(t, unresolved_status == .Ok && unresolved == .Missing,
				"raw shallow row certified an unidentified seed order=%v rotation=%v", order, rotation);
		}
	}
}

boundary_expect_breach_finite_patch_queries :: proc(t: ^testing.T, world: ^physics.World, query: ^physics.Query_Context)
{
	cooker: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init(&cooker), physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooking_context_destroy(&cooker);
	shapes, initial, imported := boundary_breach_finite_patch_fixture(t, world, &cooker);
	if !imported
	{
		return;
	}
	for rotation in ([2]physics.Quaternion{{w=1}, {y=1}})
	{
		poses := initial;
		for &pose in poses
		{
			pose.position = math.quaternion_transform(pose.position, rotation);
			pose.orientation = math.quaternion_concatenate(pose.orientation, rotation);
		}
		for order in sim.Collision_Task_Route_Order
		{
			world_rows, world_status := boundary_pair_query(world, nil, shapes[0], shapes[1], poses[0], poses[1], order);
			query_rows, query_status := boundary_pair_query(world, query, shapes[0], shapes[1], poses[0], poses[1], order);
			if testing.expect_value(t, world_status, physics.Status.Ok) && testing.expect_value(t, query_status, physics.Status.Ok) &&
				testing.expect_value(t, world_rows.kind, sim.Manifold_Kind.Nonconvex) &&
				testing.expect_value(t, query_rows.kind, sim.Manifold_Kind.Nonconvex)
			{
				testing.expect_value(t, query_rows.nonconvex, world_rows.nonconvex);
				deepest: f32;
				for row in world_rows.nonconvex.contacts[:world_rows.nonconvex.count]
				{
					deepest = max(deepest, row.depth);
				}
				testing.expectf(t, deepest > 0.0001 && deepest < 0.02,
					"Breach finite patch deepest contact %g order=%v rotation=%v", deepest, order, rotation);
			}
		}
	}
}

boundary_expect_bridge_opposed_rank :: proc(t: ^testing.T, world: ^physics.World, cooker: ^cooking.Cooking_Context)
{
	// Bridge pier child 22 and its released chip at the first post-publication
	// reduction. the ordinary input includes 44 actual finite contact rows
	pier_points := [12]physics.Vector3{
		{-0.083048105, 0.38357577, -0.58212173},
		{-0.049316823, 0.41730705, -0.615853},
		{-0.083048105, -0.31410888, 0.4572951},
		{-0.083048105, 0.38357577, -0.57282984},
		{-0.044335186, 0.4222887, -0.6108714},
		{-0.083048105, -0.3067172, 0.4618819},
		{-0.083048105, 0.33715162, -0.58212173},
		{-0.083048105, -0.31410888, 0.31031695},
		{-0.03577137, 0.40376166, -0.6293984},
		{-0.046988636, -0.35016835, 0.3932909},
		{0.07332155, 0.44659695, -0.5865631},
		{0.23043182, -0.05961351, 0.25333342},
	};
	pier_starts := [8]i32{0, 3, 7, 11, 17, 21, 25, 30};
	pier_indices := [36]i32{
		9, 2, 7, 6, 0, 1, 8, 4, 1, 0, 3, 7, 2, 5, 3, 0, 6, 8,
		1, 4, 10, 5, 2, 9, 11, 3, 5, 11, 10, 4, 6, 8, 10, 11, 9, 7,
	};
	pier, pier_status := boundary_captured_hull(world, cooker, pier_points[:], pier_starts[:], pier_indices[:]);
	if !testing.expect_value(t, pier_status, physics.Status.Ok)
	{
		return;
	}
	pier_pose := physics.pose({-6.0669518, 0.86821103, -0.9593333});
	chip_points := [18]physics.Vector3{
		{-0.17530331, -0.037782546, 0.4486825},
		{0.19675604, 0.25549698, 0.20116295},
		{0.38621673, -0.08425659, -0.32280988},
		{0.100296065, -0.20886186, 0.024363562},
		{-0.05930545, -0.34637994, -0.24230093},
		{0.067066416, -0.34637994, -0.2669741},
		{0.38621673, 0.26083112, -0.15381232},
		{-0.25434774, 0.21689923, 0.026118472},
		{-0.35717627, 0.1414219, 0.033843696},
		{-0.4040014, 0.061148174, 0.01928109},
		{-0.374874, -0.21476036, -0.10000289},
		{0.38621673, -0.09421836, -0.32974297},
		{0.0423598, 0.35492554, -0.027588338},
		{0.1989317, 0.35773525, -0.08351128},
		{0.34191796, -0.26333714, -0.38022},
		{-0.085438006, -0.34637994, -0.25726905},
		{0.12654576, -0.34637994, -0.33448184},
		{0.38621673, 0.27232254, -0.18537012},
	};
	chip_starts := [15]i32{0, 4, 8, 11, 15, 18, 23, 26, 29, 33, 36, 40, 44, 47, 51};
	chip_indices := [62]i32{
		17, 6, 2, 11, 16, 5, 4, 15, 3, 1, 0, 0, 1, 12, 7, 8, 0, 7,
		11, 2, 1, 3, 14, 0, 8, 9, 1, 2, 6, 0, 4, 5, 3, 0, 9, 10,
		0, 10, 15, 4, 3, 5, 16, 14, 1, 13, 12, 1, 6, 17, 13, 7, 12, 13,
		17, 11, 14, 16, 15, 10, 9, 8,
	};
	chip, chip_status := boundary_captured_hull(world, cooker, chip_points[:], chip_starts[:], chip_indices[:]);
	if !testing.expect_value(t, chip_status, physics.Status.Ok)
	{
		return;
	}
	chip_pose := physics.pose({-5.6612167, 0.84638, -1.1546822});
	candidates := [44]sim.Contact{
		{offset={-5.537948, -2.3534765, -1.4884418}, depth=5.9604645e-08, normal={-0, -1, -0}, feature_id=256},
		{offset={-5.643952, -2.3534768, -1.449831}, depth=5.9604645e-08, normal={-0, -1, -0}, feature_id=7696},
		{offset={-5.5676484, -2.3534768, -1.4547324}, depth=5.9604645e-08, normal={-0, -1, -0}, feature_id=5125},
		{offset={-5.5641985, -2.2159586, -1.1295965}, depth=3.7669162e-07, normal={0.7002579, -0.3764147, 0.60658944}, feature_id=768},
		{offset={-5.701999, -2.130418, -0.9174344}, depth=3.4112318e-07, normal={0.7002579, -0.3764147, 0.60658956}, feature_id=3},
		{offset={-5.515987, -1.9838693, -1.0412309}, depth=3.4507883e-07, normal={0.7002579, -0.3764147, 0.60658956}, feature_id=257},
		{offset={-5.2782774, -1.9179709, -1.4114873}, depth=1.7881393e-07, normal={1, -0, -0}, feature_id=7697},
		{offset={-5.322576, -2.270434, -1.5341799}, depth=2.4218397e-07, normal={0.7797847, -0.3576246, 0.5138488}, feature_id=1796},
		{offset={-5.3004355, -2.1859086, -1.5089515}, depth=2.1314682e-07, normal={0.7797847, -0.35762456, 0.5138487}, feature_id=523},
		{offset={-5.443323, -2.2432106, -1.331995}, depth=1.9584279e-07, normal={0.7797847, -0.35762456, 0.5138487}, feature_id=2574},
		{offset={-6.045087, -1.9058188, -1.1273987}, depth=-3.6445581e-07, normal={-0.7837064, 0.36612615, 0.5017528}, feature_id=2313},
		{offset={-5.5974274, -2.3534765, -1.420934}, depth=1.8515544e-07, normal={0.081574656, -0.90486395, 0.41781202}, feature_id=2306},
		{offset={-5.7237997, -2.3534765, -1.3962609}, depth=2.3181613e-07, normal={0.081574656, -0.90486395, 0.41781202}, feature_id=2305},
		{offset={-5.7817965, -2.1991837, -1.0507817}, depth=1.3964781e-07, normal={0.08157467, -0.9048639, 0.41781205}, feature_id=3332},
		{offset={-5.6606054, -2.3534768, -1.4085989}, depth=1.01935285e-07, normal={0.08157467, -0.9048639, 0.41781205}, feature_id=2053},
		{offset={-5.580813, -2.284718, -1.2752662}, depth=6.929264e-08, normal={0.08157467, -0.9048639, 0.41781205}, feature_id=3843},
		{offset={-6.0684958, -1.9459486, -1.1346787}, depth=-1.2608453e-07, normal={-0.87472826, -0.26714858, 0.40432924}, feature_id=2561},
		{offset={-5.9542203, -1.9953821, -0.92011666}, depth=-1.9576224e-07, normal={-0.8747282, -0.26714873, 0.4043292}, feature_id=777},
		{offset={-6.0539317, -2.0839045, -1.1943215}, depth=-2.0548045e-07, normal={-0.8747282, -0.26714873, 0.4043292}, feature_id=2314},
		{offset={-5.7499323, -2.3534765, -1.4112289}, depth=6.6126944e-08, normal={-0.21124028, -0.90518713, 0.36880043}, feature_id=2818},
		{offset={-6.039368, -2.221857, -1.2539628}, depth=8.5217344e-08, normal={-0.21124028, -0.90518713, 0.36880043}, feature_id=2817},
		{offset={-5.9396157, -2.1333973, -0.97971064}, depth=8.001604e-08, normal={-0.21124023, -0.90518713, 0.36880046}, feature_id=266},
		{offset={-5.894669, -2.2876582, -1.3325855}, depth=6.173333e-08, normal={-0.21124023, -0.90518713, 0.36880046}, feature_id=3599},
		{offset={-5.4302497, -2.3119507, -1.5113134}, depth=-2.4560212e-08, normal={0.40093338, -0.84526044, 0.35325226}, feature_id=4622},
		{offset={-5.400873, -1.5075169, -1.2374711}, depth=-0.15589947, normal={0.41494262, 0.90984756, -0}, feature_id=4867},
		{offset={-5.5449657, -1.7018665, -1.0672163}, depth=1.2296057e-07, normal={-0.27544206, 0.79969156, 0.53350264}, feature_id=6156},
		{offset={-5.770462, -1.7211722, -1.1546996}, depth=1.089492e-07, normal={-0.27544206, 0.79969156, 0.53350264}, feature_id=7687},
		{offset={-6.0216703, -1.865675, -1.1201162}, depth=1.05080154e-07, normal={-0.48099953, 0.70819914, 0.51681095}, feature_id=5632},
		{offset={-5.918842, -1.7901977, -1.1278415}, depth=1.2946533e-07, normal={-0.48099953, 0.70819914, 0.51681095}, feature_id=5634},
		{offset={-5.9702816, -1.827955, -1.1239768}, depth=1.1309069e-07, normal={-0.48099947, 0.7081991, 0.51681095}, feature_id=6408},
		{offset={-5.930822, -1.9551904, -0.9128975}, depth=1.0337075e-07, normal={-0.48099947, 0.7081991, 0.51681095}, feature_id=7680},
		{offset={-5.8793383, -1.9174786, -0.91665864}, depth=1.1706175e-07, normal={-0.48099947, 0.7081991, 0.51681095}, feature_id=4359},
		{offset={-5.278278, -2.0913532, -1.4767699}, depth=4.3213367e-07, normal={0.8612868, -0.22347839, 0.45633584}, feature_id=6145},
		{offset={-5.3729744, -1.9215358, -1.2148749}, depth=4.7630834e-07, normal={0.8612868, -0.2234785, 0.4563358}, feature_id=6914},
		{offset={-5.2782774, -1.9186993, -1.3922169}, depth=4.794072e-07, normal={0.8612868, -0.2234785, 0.4563358}, feature_id=7174},
		{offset={-5.5438495, -1.6507664, -1.2095094}, depth=1.245955e-07, normal={0.10353274, 0.9358351, 0.33688816}, feature_id=6156},
		{offset={-5.2782774, -1.7347744, -1.33933}, depth=1.3488379e-07, normal={0.5236259, 0.8005258, 0.29150355}, feature_id=5895},
		{offset={-5.4655623, -1.6493616, -1.2374712}, depth=3.0953025e-08, normal={0.5236259, 0.8005258, 0.29150355}, feature_id=6659},
		{offset={-5.46665, -1.7004622, -1.0951855}, depth=2.4485433e-07, normal={0.5236261, 0.8005258, 0.29150334}, feature_id=5633},
		{offset={-5.2782774, -1.7405115, -1.3235741}, depth=3.7662085e-07, normal={0.5236261, 0.8005258, 0.29150334}, feature_id=3345},
		{offset={-5.3719087, -1.692073, -1.2884066}, depth=3.322004e-07, normal={0.5236261, 0.8005258, 0.29150334}, feature_id=1549},
		{offset={-6.153278, -1.800479, -1.3732513}, depth=-0.2885152, normal={-0.37150136, 0.37109312, -0.8510445}, feature_id=6665},
		{offset={-6.0904546, -1.8004792, -1.2751257}, depth=-0.18166718, normal={-0.37150136, 0.37109312, -0.8510445}, feature_id=6664},
		{offset={-6.0684953, -1.9459486, -1.1346787}, depth=-2.7919574e-08, normal={-0.87472826, -0.26714858, 0.40432924}, feature_id=777},
	};
	native, status := physics.world_borrow_simulation(world);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	registry := sim.simulation_shape_registry(native);
	pier_data, _, ps := sim.shape_registry_resolve(registry, pier);
	chip_data, _, cs := sim.shape_registry_resolve(registry, chip);
	if !testing.expect_value(t, ps, physics.Status.Ok) || !testing.expect_value(t, cs, physics.Status.Ok)
	{
		return;
	}
	origin := physics.Vector3{0.0032773018, 2.8534768, -0.0007222851};
	closure_normal := physics.Vector3{-0.48099947, 0.7081991, 0.51681095};
	incoming := physics.velocity({0, 0, 12.083807}, {19.7028, 14.42412, -2.4429512});
	for rotation in ([2]physics.Quaternion{{w=1}, {y=1}})
	{
		poses := [2]physics.Rigid_Pose{pier_pose, chip_pose};
		for &pose in poses
		{
			pose.position = math.quaternion_transform(pose.position, rotation);
			pose.orientation = rotation;
		}
		center := math.quaternion_transform(origin, rotation);
		n := math.quaternion_transform(closure_normal, rotation);
		delta := math.vector3_subtract(poses[1].position, center);
		for order in sim.Collision_Task_Route_Order
		{
			first := 0 if order == .Expected else 1;
			roots := [2]sim.Compound_Boundary_Root{{pier_data, sim.CONVEX_HULL_TYPE_ID, poses[0]}, {chip_data, sim.CONVEX_HULL_TYPE_ID, poses[1]}};
			pair := sim.Compound_Boundary_Pair{a=roots[first], b=roots[1-first],
				origin=center if first == 0 else poses[1].position, shapes=registry, tasks=&native.collision_tasks};
			a := sim.boundary_record_leaf(&pair, pair.a, 0, nil);
			b := sim.boundary_record_leaf(&pair, pair.b, 0, nil);
			direction := sim.boundary_f64(n) if first == 0 else -sim.boundary_f64(n);
			closure, found := sim.boundary_hull_closure(&pair, a, b, direction);
			if !testing.expect_value(t, found, sim.Reference_State.Present)
			{
				continue;
			}
			velocity := physics.velocity(math.quaternion_transform(incoming.linear, rotation),
				math.quaternion_transform(incoming.angular, rotation));
			motion := sim.Collision_Reduction_Motion{dt=1.0/60, b=velocity};
			result := sim.Nonconvex_Contact_Manifold{offset_b=delta};
			if first != 0
			{
				motion.a, motion.b = motion.b, motion.a;
				result.offset_b = math.vector3_negate(delta);
			}
			transformed: [len(candidates)]sim.Contact;
			keys: [len(candidates)]u16;
			for original, i in candidates
			{
				row := original;
				row.offset = math.quaternion_transform(row.offset, rotation);
				row.normal = math.quaternion_transform(row.normal, rotation);
				if first != 0
				{
					row.offset = math.vector3_subtract(row.offset, delta);
					row.normal = math.vector3_negate(row.normal);
				}
				transformed[i], keys[i] = row, u16(i);
			}
			references := sim.Collision_Reduction_Candidate_Storage{memory=&keys[0], length=len(keys)};
			ordinary := result;
			testing.expect_value(t, sim.collision_reduction_rank_contacts(transformed[:], references, len(keys), &ordinary), physics.Status.Ok);
			for &key, i in keys
			{
				key = u16(i);
			}
			testing.expect_value(t, sim.collision_reduction_rank_hull_closure(transformed[:], references, &result, &closure, &motion), physics.Status.Ok);
			opposed: int;
			for row in ordinary.contacts[:ordinary.count]
			{
				reach := math.vector3_length(row.offset)+math.vector3_length(result.offset_b)+abs(row.depth);
				if row.depth < -16*core_math.F32_EPSILON*reach ||
					linalg.dot(closure.n, sim.boundary_f64(row.normal)) >= -32*f64(core_math.F32_EPSILON)
				{
					continue;
				}
				kept := false;
				for actual in result.contacts[:result.count]
				{
					kept = kept || actual == row;
				}
				opposed += 1;
				testing.expectf(t, kept, "Bridge opposed touching row lost order=%v rotation=%v row=%v", order, rotation, row);
			}
			testing.expectf(t, opposed >= 1, "Bridge ordinary rank did not exercise opposed contacts order=%v rotation=%v", order, rotation);
			if rotation.w == 1 && order == .Expected
			{
				testing.expect_value(t, opposed, 2);
				testing.expect_value(t, result.contacts, ordinary.contacts);
			}
		}
	}
}

boundary_hull_closure_edges :: proc(t: ^testing.T, world: ^physics.World, cooker: ^cooking.Cooking_Context)
{
	plate, plate_status := boundary_box_hull(world, cooker, {1, 0.25, 1});
	corner, corner_status := boundary_box_hull(world, cooker, {0.25, 0.75, 0.25});
	if !testing.expect_value(t, plate_status, physics.Status.Ok) || !testing.expect_value(t, corner_status, physics.Status.Ok)
	{
		return;
	}
	// each corner meets a tall sibling. the exposed incident edges
	// still span the broad top face between those corners
	children: [5]physics.Compound_Child = {
		physics.compound_child(plate, physics.pose({0, -0.25, 0})),
		physics.compound_child(corner, physics.pose({-1.25, 0, -1.25})),
		physics.compound_child(corner, physics.pose({1.25, 0, -1.25})),
		physics.compound_child(corner, physics.pose({1.25, 0, 1.25})),
		physics.compound_child(corner, physics.pose({-1.25, 0, 1.25})),
	};
	compound, status := physics.shape_import_compound(world, children[:]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	pose := physics.pose({0, core_math.nextafter_f32(0.25, 0), 0});
	inertia, inertia_status := physics.shape_inertia(physics.box(2, 0.5, 2), 1);
	moving, moving_status := physics.body_add(world, physics.body_dynamic(plate, inertia, pose));
	support, support_status := physics.body_add(world, physics.body_kinematic(compound, physics.pose()));
	native, borrowed := physics.world_borrow_simulation(world);
	if !testing.expect_value(t, inertia_status, physics.Status.Ok) ||
		!testing.expect_value(t, moving_status, physics.Status.Ok) ||
		!testing.expect_value(t, support_status, physics.Status.Ok) ||
		!testing.expect_value(t, borrowed, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.body_remove(world, support), physics.Status.Ok);
	defer testing.expect_value(t, physics.body_remove(world, moving), physics.Status.Ok);
	moving_ref, _ := sim.collidable_reference_body(.Dynamic, moving);
	support_ref, _ := sim.collidable_reference_body(.Kinematic, support);
	narrow := &native.narrow_phase;
	for order in sim.Collision_Task_Route_Order
	{
		manifold, query := boundary_pair_query(world, nil, plate, compound, pose, physics.pose(), order);
		if !testing.expect_value(t, query, physics.Status.Ok) || !testing.expect_value(t, manifold.kind, sim.Manifold_Kind.Nonconvex)
		{
			continue;
		}
		boundary_expect_plate_support(t, &manifold.nonconvex, order);
		if !testing.expect_value(t, sim.narrow_phase_prepare_batchers(narrow, 1), physics.Status.Ok)
		{
			return;
		}
		first := 0 if order == .Expected else 1;
		shapes := [2]physics.Shape_Handle{plate, compound};
		poses := [2]physics.Rigid_Pose{pose, physics.pose()};
		narrow.candidates.memory[0] = {moving_ref, support_ref} if first == 0 else {support_ref, moving_ref};
		narrow.continuations.memory[0] = {kind=.Discrete};
		narrow.state = .Stepping;
		batcher := &narrow.batchers[0];
		queued := sim.collision_batcher_add(batcher, shapes[first], shapes[1-first], poses[first], poses[1-first],
			0, 0, {}, {}, 1.0/60, max(f32));
		flushed := sim.collision_batcher_flush(batcher) if queued == .Ok else queued;
		narrow.state = .Ready;
		answer := &narrow.results.memory[0];
		if testing.expect_value(t, flushed, physics.Status.Ok) &&
			testing.expect_value(t, answer.state, sim.Narrow_Phase_Result_State.Accepted) &&
			testing.expect_value(t, answer.manifold.kind, sim.Manifold_Kind.Nonconvex)
		{
			boundary_expect_plate_support(t, &answer.manifold.nonconvex, order);
		}
	}
}

boundary_finite_sections :: proc(t: ^testing.T, world: ^physics.World, cooker: ^cooking.Cooking_Context)
{
	plate, plate_status := boundary_box_hull(world, cooker, {1, 0.25, 1});
	strip, strip_status := boundary_box_hull(world, cooker, {0.25, 0.75, 1.25});
	if !testing.expect_value(t, plate_status, physics.Status.Ok) ||
		!testing.expect_value(t, strip_status, physics.Status.Ok)
	{
		return;
	}
	children := [2]physics.Compound_Child{
		physics.compound_child(plate, physics.pose({0, -0.25, 0})),
		physics.compound_child(strip, physics.pose({0, 0.25, 0})),
	};
	compound, imported := physics.shape_import_compound(world, children[:]);
	native, borrowed := physics.world_borrow_simulation(world);
	if !testing.expect_value(t, imported, physics.Status.Ok) ||
		!testing.expect_value(t, borrowed, physics.Status.Ok)
	{
		return;
	}
	shapes := sim.simulation_shape_registry(native);
	surface, _, surface_status := sim.shape_registry_resolve(shapes, compound);
	incident, _, incident_status := sim.shape_registry_resolve(shapes, plate);
	if !testing.expect_value(t, surface_status, physics.Status.Ok) ||
		!testing.expect_value(t, incident_status, physics.Status.Ok)
	{
		return;
	}
	for rotation in ([2]physics.Quaternion{{w=1}, {x=0.5, y=0.5, z=0.5, w=0.5}})
	{
		origin := physics.Vector3{3, 4, 5};
		direction := math.quaternion_transform({0, 1, 0}, rotation);
		poses := [2]physics.Rigid_Pose{
			{position=math.vector3_add(origin, math.vector3_scale(direction, 0.245)), orientation=rotation},
			{position=origin, orientation=rotation},
		};
		roots := [2]sim.Compound_Boundary_Root{{incident, sim.CONVEX_HULL_TYPE_ID, poses[0]},
			{surface, sim.COMPOUND_TYPE_ID, poses[1]}};
		for order in sim.Collision_Task_Route_Order
		{
			first := 0 if order == .Expected else 1;
			pair := sim.Compound_Boundary_Pair{a=roots[first], b=roots[1-first], origin=roots[first].pose.position,
				shapes=shapes, tasks=&native.collision_tasks, pool=native.pool, margin=0.02, polyhedral=.Present};
			a, sa := sim.boundary_region_leaf_at(&pair, pair.a, 0);
			b, sb := sim.boundary_region_leaf_at(&pair, pair.b, 0);
			if !testing.expect_value(t, sa, physics.Status.Ok) || !testing.expect_value(t, sb, physics.Status.Ok)
			{
				continue;
			}
			n := sim.boundary_f64(direction);
			if order == .Flipped
			{
				n = -n;
			}
			closure, joined := sim.boundary_hull_closure(&pair, a, b, n);
			testing.expect_value(t, joined, sim.Reference_State.Missing);
			manifold, native_status := sim.boundary_native(&pair, a, b, pair.margin);
			if !testing.expect_value(t, native_status, physics.Status.Ok) ||
				!testing.expectf(t, manifold.count == 4, "native plate corners missing order=%v", order)
			{
				continue;
			}
			record := sim.Collision_Batcher_Child_Scratch{manifold={
				offset_a=sim.boundary_f32(a.center),
				header={contact_count=i8(manifold.count), normal=manifold.normal, completed=.Present},
			}};
			for row, i in manifold.contacts[:manifold.count]
			{
				record.manifold.contacts[i] = {row.offset, row.depth, row.feature_id};
				anchor := a.center+sim.boundary_f64(row.offset);
				pa, fa := sim.boundary_witness(a, anchor, -n);
				pb, fb := sim.boundary_witness(b, anchor, n);
				ea, exposure_a := sim.boundary_exposed(&pair, pair.a, a, b, pa, -n);
				eb, exposure_b := sim.boundary_exposed(&pair, pair.b, b, a, pb, n);
				testing.expectf(t, fa == .Present && fb == .Present &&
					ea == .Present && eb == .Present && exposure_a == .Ok && exposure_b == .Ok,
					"native corner must survive its sibling section order=%v row=%v", order, row);
			}
			keys: [64]u16;
			sources: [64]sim.Collision_Mesh_Reduction_Source;
			results: [64]sim.Collision_Mesh_Reduction_Result;
			nodes: [64]sim.Collision_Mesh_Reduction_Node;
			reduction := sim.Collision_Mesh_Reduction_Workspace{sources=sources[:], results=results[:], nodes=nodes[:]};
			records := sim.Collision_Batcher_Child_Storage{combined={memory=&record, length=1}, length=1, format=.Combined};
			complete := sim.Contact_Region_Output{pool=native.pool};
			defer sim.collision_region_output_dispose(&complete);
			result := sim.Nonconvex_Contact_Manifold{offset_b=math.vector3_subtract(pair.b.pose.position, pair.a.pose.position)};
			status := sim.collision_boundary_finish(&pair, .Present, records, {memory=&keys[0], length=len(keys)}, nil, {},
				&reduction, .Missing, &result, regions=&complete);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				continue;
			}
			sides: [2]int;
			first_points, spans: [2]physics.Vector3;
			areas: [2]f32;
			for row in complete.rows.memory[:complete.count]
			{
				if row.point.key.kind != .Clipped && row.point.key.kind != .Interior_Section
				{
					continue;
				}
				center := math.quaternion_transform(row.contact.offset, math.quaternion_conjugate(rotation));
				testing.expectf(t, abs(center.x) >= 0.2499, "contact in covered strip order=%v point=%v", order, center);
				testing.expectf(t, abs(row.contact.depth-0.005) < 0.00001, "invalid material column order=%v row=%v", order, row);
				testing.expect_value(t, row.contact.normal, manifold.normal);
				side := 0 if center.x < 0 else 1;
				if sides[side] == 0
				{
					first_points[side] = center;
				}
				delta := math.vector3_subtract(center, first_points[side]);
				areas[side] = max(areas[side], math.vector3_length(math.vector3_cross(spans[side], delta)));
				if math.vector3_length_squared(delta) > math.vector3_length_squared(spans[side])
				{
					spans[side] = delta;
				}
				sides[side] += 1;
			}
			testing.expectf(t, areas[0] > 0.5 && areas[1] > 0.5,
				"disconnected face support lost order=%v rotation=%v sides=%v areas=%v", order, rotation, sides, areas);

			// the two facing surfaces now lie beyond the other leaf's
			// opposite side. the overlap cannot support this directed column
			moving := &pair.a if order == .Expected else &pair.b;
			moving.pose.position = math.vector3_subtract(moving.pose.position, math.vector3_scale(direction, 0.5));
			pair.origin = pair.a.pose.position;
			a, sa = sim.boundary_region_leaf_at(&pair, pair.a, 0);
			b, sb = sim.boundary_region_leaf_at(&pair, pair.b, 0);
			if testing.expect_value(t, sa, physics.Status.Ok) && testing.expect_value(t, sb, physics.Status.Ok)
			{
				workspace := sim.Boundary_Patch_Workspace{pool=native.pool};
				defer sim.boundary_patch_reset(&workspace);
				buffer: [sim.MAXIMUM_MANIFOLD_CONTACT_COUNT]sim.Contact;
				patches := sim.Compound_Boundary_Contacts{values=buffer[:]};
				origins: [sim.MAXIMUM_MANIFOLD_CONTACT_COUNT]sim.Collision_Reduction_Candidate_Reference;
				complete.count = 0;
				found, rejected_status := sim.boundary_patch_native_axis(&pair, a, b, n, .Present, .Missing, &closure,
					&workspace, &patches, &origins, {}, &complete);
				testing.expect_value(t, rejected_status, physics.Status.Ok);
				testing.expect_value(t, found, sim.Reference_State.Missing);
				testing.expect_value(t, complete.count, 0);
			}
		}
	}
}

boundary_expect_plate_support :: proc(t: ^testing.T, manifold: ^sim.Nonconvex_Contact_Manifold, order: sim.Collision_Task_Route_Order)
{
	up: f32 = -1 if order == .Flipped else 1;
	contacts: [sim.MAXIMUM_MANIFOLD_CONTACT_COUNT]sim.Contact;
	count: int;
	for row in manifold.contacts[:manifold.count]
	{
		if up*row.normal.y > 0.99999 && row.depth > 0 && row.depth < 0.000001
		{
			contacts[count] = row;
			count += 1;
		}
	}
	if testing.expectf(t, count >= 3, "order=%v lacks broad top-face support: %v", order, manifold^)
	{
		a := math.vector3_subtract(contacts[1].offset, contacts[0].offset);
		b := math.vector3_subtract(contacts[2].offset, contacts[0].offset);
		testing.expectf(t, math.vector3_length(math.vector3_cross(a, b)) > 0.25,
			"order=%v plate supports have insufficient area: %v", order, contacts[:count]);
	}
}

boundary_acute_prism_seam :: proc(t: ^testing.T, world: ^physics.World, cooker: ^cooking.Cooking_Context)
{
	// the diagonal divides a 2 m by 0.125 m strip into prisms with a 3.58 degree tip
	corners: [4]physics.Vector3 = {{-1, 0, -0.0625}, {1, 0, -0.0625}, {1, 0, 0.0625}, {-1, 0, 0.0625}};
	prisms: [2]physics.Compound_Child;
	for triangle, index in ([2][3]int{{0, 1, 2}, {0, 2, 3}})
	{
		vertices: [6]physics.Vector3;
		for k in 0 ..< len(vertices)
		{
			vertices[k] = corners[triangle[k%3]];
			vertices[k].y = -0.2 if k < 3 else 0.2;
		}
		cooked, status := cooking.cook_hull(cooker, vertices[:]);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		defer cooking.cooked_hull_destroy(&cooked);
		shape, imported := cooking.cooked_hull_import(world, &cooked);
		if !testing.expect_value(t, imported, physics.Status.Ok)
		{
			return;
		}
		prisms[index] = physics.compound_child(shape, physics.pose(cooked.center));
	}
	compound, imported := physics.shape_import_compound(world, prisms[:]);
	monolith, added := physics.shape_add(world, physics.box(2, 0.4, 0.125));
	ball, ball_status := physics.shape_add(world, physics.sphere(0.02));
	if !testing.expect_value(t, imported, physics.Status.Ok) || !testing.expect_value(t, added, physics.Status.Ok) ||
		!testing.expect_value(t, ball_status, physics.Status.Ok)
	{
		return;
	}
	for shape, shape_index in ([2]physics.Shape_Handle{monolith, compound})
	{
		for order in sim.Collision_Task_Route_Order
		{
			manifold, status := boundary_pair_query(world, nil, ball, shape, physics.pose({0.8, 0.198, 0.05}), physics.pose(), order);
			if testing.expectf(t, status == .Ok, "acute prism support=%d order=%v status=%v", shape_index, order, status)
			{
				boundary_expect_direction(t, manifold, {0, -1 if order == .Flipped else 1, 0}, 0.022, 0.0003);
			}
		}
	}
}

boundary_moving_speculative_seam :: proc(t: ^testing.T, world: ^physics.World, half, slab, divided: physics.Shape_Handle)
{
	ball_geometry := physics.sphere(0.04);
	ball, added := physics.shape_add(world, ball_geometry);
	inertia, measured := physics.shape_inertia(ball_geometry, 1);
	if !testing.expect_value(t, added, physics.Status.Ok) || !testing.expect_value(t, measured, physics.Status.Ok)
	{
		return;
	}
	pose := physics.pose({0.03, 0.254, 0});
	margin :: f32(0.04);
	// the left child edge is diagonal to this sphere. the joined roof is flat
	isolated, raw := physics.collision_query(world, ball, pose, half, physics.pose({-0.5, 0, 0}), margin);
	if !testing.expectf(t, raw == .Ok, "isolated speculative edge status=%v", raw) ||
		!testing.expectf(t, isolated.convex.normal.x > 0.25 && isolated.convex.contacts[0].depth < -0.015,
			"isolated negative edge contact=%v", isolated)
	{
		return;
	}
	_, public_status := physics.collision_query(world, ball, pose, divided, physics.pose(), margin);
	testing.expect_value(t, public_status, physics.Status.Invalid_Argument);
	velocity := physics.velocity({-0.12, -0.42, 0.05});
	moving, moving_status := physics.body_add(world, physics.body_dynamic(ball, inertia, pose, velocity));
	if !testing.expect_value(t, moving_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.body_remove(world, moving), physics.Status.Ok);
	moving_ref, _ := sim.collidable_reference_body(.Dynamic, moving);
	native, borrowed := physics.world_borrow_simulation(world);
	if !testing.expect_value(t, borrowed, physics.Status.Ok)
	{
		return;
	}
	narrow := &native.narrow_phase;
	for solid, solid_index in ([2]physics.Shape_Handle{slab, divided})
	{
		support, support_status := physics.body_add(world, physics.body_kinematic(solid, physics.pose()));
		if !testing.expect_value(t, support_status, physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.body_remove(world, support), physics.Status.Ok);
		fixed, _ := sim.collidable_reference_body(.Kinematic, support);
		for order in sim.Collision_Task_Route_Order
		{
			shapes: [2]physics.Shape_Handle = {ball, solid};
			poses: [2]physics.Rigid_Pose = {pose, physics.pose()};
			velocities: [2]physics.Body_Velocity = {velocity, {}};
			first: int = 1 if order == .Flipped else 0;
			second: int = 1-first;
			if !testing.expect_value(t, sim.narrow_phase_prepare_batchers(narrow, 1), physics.Status.Ok)
			{
				return;
			}
			narrow.candidates.memory[0] = {fixed, moving_ref} if order == .Flipped else {moving_ref, fixed};
			narrow.continuations.memory[0] = {kind=.Discrete};
			narrow.state = .Stepping;
			batcher := &narrow.batchers[0];
			queued := sim.collision_batcher_add(batcher, shapes[first], shapes[second], poses[first], poses[second],
				margin, 0, velocities[first], velocities[second], 1.0/60, max(f32));
			flushed := sim.collision_batcher_flush(batcher) if queued == .Ok else queued;
			narrow.state = .Ready;
			if !testing.expectf(t, flushed == .Ok, "moving speculative slab support=%d order=%v queued=%v flushed=%v",
				solid_index, order, queued, flushed) ||
				!testing.expect_value(t, narrow.results.memory[0].state, sim.Narrow_Phase_Result_State.Accepted)
			{
				return;
			}
			result := &narrow.results.memory[0].manifold;
			manifold: physics.Manifold_Result = {kind=result.kind};
			if result.kind == .Convex
			{
				manifold.convex = result.convex;
			}
			else
			{
				manifold.nonconvex = result.nonconvex;
			}
			boundary_expect_direction(t, manifold, {0, -1 if order == .Flipped else 1, 0}, -0.014, 0.0002);
		}
	}
}

@(test)
compound_boundary_recovers_contained_solid_contacts :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, physics.world_description_default()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	boundary_expect_complete_recovery_interval_blocks(t, &world);
	large, large_status := physics.shape_add(&world, physics.sphere(0.5));
	small, small_status := physics.shape_add(&world, physics.sphere(0.1));
	if !testing.expect_value(t, large_status, physics.Status.Ok) ||
		!testing.expect_value(t, small_status, physics.Status.Ok)
	{
		return;
	}
	children: [2]physics.Compound_Child = {
		physics.compound_child(large, physics.pose({-0.4, 0, 0})),
		physics.compound_child(large, physics.pose({0.4, 0, 0})),
	};
	root, root_status := physics.shape_import_compound(&world, children[:]);
	if !testing.expect_value(t, root_status, physics.Status.Ok)
	{
		return;
	}
	for order in sim.Collision_Task_Route_Order
	{
		manifold, status := boundary_pair_query(&world, nil, small, root, physics.pose(), physics.pose(), order);
		if !testing.expect_value(t, status, physics.Status.Ok) ||
			!testing.expect(t, manifold.kind == .Nonconvex)
		{
			continue;
		}
		testing.expect(t, manifold.nonconvex.count > 0);
		for contact in manifold.nonconvex.contacts[:manifold.nonconvex.count]
		{
			// the circular exit has |nx| = 2/3, and projects its 0.447 m travel to 1/3 m
			testing.expectf(t, abs(abs(contact.normal.x)-2.0/3) < 0.003 &&
				abs(contact.depth-1.0/3) < 0.003, "curved union contact %v", contact);
			if order == .Flipped
			{
				testing.expectf(t, math.vector3_length(math.vector3_subtract(contact.offset,
					math.vector3_scale(contact.normal, 0.1))) < 0.0003, "probe boundary witness=%v", contact);
			}
			else
			{
				patches: int;
				for child in children
				{
					delta := math.vector3_subtract(contact.offset, child.local_position);
					testing.expectf(t, math.vector3_length(delta) >= 0.4997, "witness lies inside a covering sibling: %v", contact);
					if math.vector3_length(math.vector3_subtract(delta, math.vector3_scale(contact.normal, 0.5))) < 0.0003
					{
						patches += 1;
					}
				}
				testing.expect_value(t, patches, 1);
			}
		}
		_, separated := boundary_pair_query(&world, nil, small, root,
			physics.pose({0, 0.44723, 0}), physics.pose(), order);
		testing.expect_value(t, separated, physics.Status.Not_Found);
	}
	boundary_curved_exterior_patches(t, &world, small);
	boundary_independent_exterior_contact(t, &world);

	plate, plate_status := physics.shape_add(&world, physics.box(1, 0.5, 1));
	half_plate, half_status := physics.shape_add(&world, physics.box(0.5, 0.5, 1));
	probe, probe_status := physics.shape_add(&world, physics.box(0.125, 0.125, 0.125));
	if !testing.expect_value(t, plate_status, physics.Status.Ok) ||
		!testing.expect_value(t, half_status, physics.Status.Ok) ||
		!testing.expect_value(t, probe_status, physics.Status.Ok)
	{
		return;
	}
	for opening in ([3]f32{0.109375, 0.125, 0.140625})
	{
		// the lower layer contains a seam. its first upward exit must fit the finite probe
		layers_data: [3]physics.Compound_Child = {
			physics.compound_child(half_plate, physics.pose({-0.25, 0, 0})),
			physics.compound_child(half_plate, physics.pose({0.25, 0, 0})),
			physics.compound_child(plate, physics.pose({0, 0.5+opening, 0})),
		};
		layers, added := physics.shape_import_compound(&world, layers_data[:]);
		if !testing.expect_value(t, added, physics.Status.Ok)
		{
			return;
		}
		for frame in ([2]physics.Rigid_Pose{physics.pose(), physics.pose({3, -2, 4}, {0.5, 0.5, 0.5, 0.5})})
		{
			probe_pose := physics.pose(physics.rigid_pose_transform({0, 0.24, 0}, frame), frame.orientation);
			for order in sim.Collision_Task_Route_Order
			{
				manifold, status := boundary_pair_query(&world, nil, probe, layers, probe_pose, frame, order);
				if testing.expect_value(t, status, physics.Status.Ok)
				{
					up: f32 = -1 if order == .Flipped else 1;
					depth: f32 = 0.0725;
					if opening < 0.125
					{
						up = -up;
						depth = 0.5525;
					}
					boundary_expect_direction(t, manifold, math.quaternion_transform({0, up, 0}, frame.orientation), depth, 0.0003);
				}
			}
		}
	}
}

boundary_expect_complete_recovery_interval_blocks :: proc(t: ^testing.T, world: ^physics.World)
{
	sphere, status := physics.shape_add(world, physics.sphere(0.5));
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	children: [65]physics.Compound_Child;
	for &child, i in children[:len(children)-1]
	{
		child = physics.compound_child(sphere, physics.pose({0.75*f32(i), 0, 0}));
	}
	last :: 0.75*63;
	expected := [3]f64{last+2.875, last+1, last+1};
	terminals := [3]f32{last+1.875, last+2, last+2.125};
	for terminal, i in terminals
	{
		children[len(children)-1] = physics.compound_child(sphere, physics.pose({terminal, 0, 0}));
		solid, shape_status := physics.shape_import_big_compound(world, children[:]);
		native, borrow_status := physics.world_borrow_simulation(world);
		if !testing.expect_value(t, shape_status, physics.Status.Ok) || !testing.expect_value(t, borrow_status, physics.Status.Ok)
		{
			return;
		}
		registry := sim.simulation_shape_registry(native);
		probe_data, _, probe_status := sim.shape_registry_resolve(registry, sphere);
		solid_data, _, solid_status := sim.shape_registry_resolve(registry, solid);
		if !testing.expect_value(t, probe_status, physics.Status.Ok) || !testing.expect_value(t, solid_status, physics.Status.Ok)
		{
			return;
		}
		probe := sim.Compound_Boundary_Root{probe_data, sim.SPHERE_TYPE_ID, physics.pose()};
		other := sim.Compound_Boundary_Root{solid_data, sim.BIG_COMPOUND_TYPE_ID, physics.pose()};
		for order in sim.Collision_Task_Route_Order
		{
			pair := sim.Compound_Boundary_Pair{a=probe, b=other, shapes=registry, tasks=&native.collision_tasks};
			direction := [3]f64{1, 0, 0};
			if order == .Flipped
			{
				pair.a, pair.b = pair.b, pair.a;
				direction = -direction;
			}
			exit, relation, exit_status := sim.boundary_component_exit(&pair, direction, max(f64));
			testing.expectf(t, exit_status == .Ok && relation == .Separated && exit == expected[i],
				"multi-block interval terminal=%g order=%v expected=%g exit=%g relation=%v status=%v",
				terminal, order, expected[i], exit, relation, exit_status);
		}
	}
}

boundary_independent_exterior_contact :: proc(t: ^testing.T, world: ^physics.World)
{
	// a wide probe overlaps a joined seam on the left and a separate pad on the right
	// the pad's shallow exterior contact opposes the left seam's upward recovery
	probe, probe_status := physics.shape_add(world, physics.box(3, 0.1875, 0.75));
	lower, lower_status := physics.shape_add(world, physics.box(1, 0.5, 1));
	upper, upper_status := physics.shape_add(world, physics.box(1, 0.140625, 1));
	pad, pad_status := physics.shape_add(world, physics.box(0.7, 0.0234375, 1));
	if !testing.expect_value(t, probe_status, physics.Status.Ok) ||
		!testing.expect_value(t, lower_status, physics.Status.Ok) ||
		!testing.expect_value(t, upper_status, physics.Status.Ok) ||
		!testing.expect_value(t, pad_status, physics.Status.Ok)
	{
		return;
	}
	children: [3]physics.Compound_Child = {
		physics.compound_child(lower, physics.pose({-0.875, -0.25, 0})),
		physics.compound_child(upper, physics.pose({-0.875, 0.0703125, 0})),
		physics.compound_child(pad, physics.pose({0.875, 0.09765625, 0})),
	};
	solid, solid_status := physics.shape_import_compound(world, children[:]);
	if !testing.expect_value(t, solid_status, physics.Status.Ok)
	{
		return;
	}
	for order in sim.Collision_Task_Route_Order
	{
		manifold, status := boundary_pair_query(world, nil, probe, solid, physics.pose(), physics.pose(), order);
		if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect_value(t, manifold.kind, sim.Manifold_Kind.Nonconvex)
		{
			return;
		}
		up: f32 = -1 if order == .Flipped else 1;
		recovery, pad_contact: sim.Reference_State;
		for row in manifold.nonconvex.contacts[:manifold.nonconvex.count]
		{
			if row.offset.x < -0.3 && up*row.normal.y > 0.99 && abs(row.depth-0.234375) < 0.0003
			{
				recovery = .Present;
			}
			if row.offset.x > 0.5 && up*row.normal.y < -0.99 && abs(row.depth-0.0078125) < 0.0003
			{
				pad_contact = .Present;
			}
		}
		testing.expectf(t, recovery == .Present && pad_contact == .Present, "order=%v expected distinct seam and pad contacts: %v", order, manifold.nonconvex);
	}
}

Boundary_Nested_Result :: struct
{
	manifold: sim.Manifold_Result,
	regions: sim.Contact_Region_Output,
}

boundary_nested_pair_completed :: proc "contextless" (user: rawptr, _: i32, manifold: ^sim.Manifold_Result) -> physics.Status
{
	(^Boundary_Nested_Result)(user).manifold = manifold^;
	return .Ok;
}

boundary_nested_regions_completed :: proc "contextless" (user: rawptr, _: i32, _: ^sim.Nonconvex_Contact_Manifold,
	regions: ^sim.Contact_Region_Output,
) -> physics.Status
{
	(^Boundary_Nested_Result)(user).regions = regions^;
	regions^ = {pool=regions.pool};
	return .Ok;
}

boundary_nested_producers :: proc(t: ^testing.T, world: ^physics.World, query: ^physics.Query_Context)
{
	probe, probe_status := physics.shape_add(world, physics.box(3, 0.1875, 0.75));
	thick, thick_status := physics.shape_add(world, physics.box(1, 0.5, 1));
	upper, upper_status := physics.shape_add(world, physics.box(1, 0.140625, 1));
	right_cap, cap_status := physics.shape_add(world, physics.box(1, 0.0703125, 1));
	pad, pad_status := physics.shape_add(world, physics.box(0.35, 0.0234375, 1));
	if !testing.expect_value(t, probe_status, physics.Status.Ok) || !testing.expect_value(t, thick_status, physics.Status.Ok) ||
		!testing.expect_value(t, upper_status, physics.Status.Ok) || !testing.expect_value(t, cap_status, physics.Status.Ok) ||
		!testing.expect_value(t, pad_status, physics.Status.Ok)
	{
		return;
	}
	// the right branch must pass the pad top at y=0.109375 to exit its seam.
	// the independent left cap at y=0.140625 requires another 0.03125 m of travel.
	// three distant leaves precede both contacts in descriptor order
	children := [8]physics.Compound_Child{
		physics.compound_child(thick, physics.pose({-10, 0, 0})),
		physics.compound_child(thick, physics.pose({10, 0, 0})),
		physics.compound_child(thick, physics.pose({12, 0, 0})),
		physics.compound_child(right_cap, physics.pose({0.875, 0.03515625, 0})),
		physics.compound_child(thick, physics.pose({0.875, -0.25, 0})),
		physics.compound_child(pad, physics.pose({0, 0.09765625, 0})),
		physics.compound_child(thick, physics.pose({-0.875, -0.25, 0})),
		physics.compound_child(upper, physics.pose({-0.875, 0.0703125, 0})),
	};
	flat, flat_status := physics.shape_import_big_compound(world, children[:]);
	far, far_status := physics.shape_import_big_compound(world, children[:2]);
	branch_shift := physics.Vector3{0.125, 0.25, -0.125};
	for &child in children[2:6]
	{
		child.local_position = math.vector3_subtract(child.local_position, branch_shift);
	}
	right, right_status := physics.shape_import_big_compound(world, children[2:6]);
	if !testing.expect_value(t, flat_status, physics.Status.Ok) || !testing.expect_value(t, far_status, physics.Status.Ok) ||
		!testing.expect_value(t, right_status, physics.Status.Ok)
	{
		return;
	}
	branches := [4]physics.Compound_Child{physics.compound_child(far, physics.pose()),
		physics.compound_child(right, physics.pose(branch_shift)), children[6], children[7]};
	nested, nested_status := physics.shape_import_compound(world, branches[:]);
	native, borrow_status := physics.world_borrow_simulation(world);
	if !testing.expect_value(t, nested_status, physics.Status.Ok) || !testing.expect_value(t, borrow_status, physics.Status.Ok)
	{
		return;
	}
	capture: Boundary_Nested_Result;
	batcher: sim.Collision_Batcher;
	storage: [1]sim.Collision_Batcher_Pair;
	if query == nil
	{
		status := sim.collision_batcher_initialize(&batcher, {memory=&storage[0], length=1, id=-1},
			sim.simulation_shape_registry(native), &native.collision_tasks,
			{pair_completed=boundary_nested_pair_completed, regions_completed=boundary_nested_regions_completed},
			&capture, native.pool, 64);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
	}
	defer if query == nil
	{
		testing.expect_value(t, sim.collision_batcher_dispose(&batcher), physics.Status.Ok);
	}
	for frame in ([2]physics.Rigid_Pose{physics.pose(), physics.pose({3, -2, 4}, {0.5, 0.5, 0.5, 0.5})})
	{
		for order in sim.Collision_Task_Route_Order
		{
			for solid in ([3]physics.Shape_Handle{right, flat, nested})
			{
				solid_pose := frame;
				if solid == right
				{
					solid_pose.position = physics.rigid_pose_transform(branch_shift, frame);
				}
				root_shift := math.vector3_subtract(solid_pose.position, frame.position) if order == .Flipped else physics.Vector3{};
				inverse := math.quaternion_conjugate(frame.orientation);
				root: sim.Manifold_Result;
				if query != nil
				{
					ordinary, world_status := boundary_pair_query(world, nil, probe, solid, frame, solid_pose, order);
					private, query_status := boundary_pair_query(world, query, probe, solid, frame, solid_pose, order);
					if !testing.expect_value(t, world_status, physics.Status.Ok) || !testing.expect_value(t, query_status, physics.Status.Ok)
					{
						continue;
					}
					testing.expect_value(t, private.nonconvex, ordinary.nonconvex);
					root = ordinary;
				}
				else
				{
					a, b := probe, solid;
					pose_a, pose_b := frame, solid_pose;
					if order == .Flipped
					{
						a, b = b, a;
						pose_a, pose_b = pose_b, pose_a;
					}
					if !testing.expect_value(t, sim.collision_batcher_add(&batcher, a, b, pose_a, pose_b, 0, 0), physics.Status.Ok) ||
						!testing.expect_value(t, sim.collision_batcher_flush(&batcher), physics.Status.Ok)
					{
						return;
					}
					defer sim.collision_region_output_dispose(&capture.regions);
					root = capture.manifold;
					counts: [3]int;
					for row in capture.regions.rows.memory[:capture.regions.count]
					{
						leaf, finite := row.key.leaf_b, row.key.leaf_a;
						if order == .Flipped
						{
							leaf, finite = finite, leaf;
						}
						anchor := math.quaternion_transform(math.vector3_add(root_shift, row.contact.offset), inverse);
						x := anchor.x;
						expected := 7 if x < -0.3 else 3 if x > 0.3 else 5;
						if solid == right
						{
							expected -= 2;
						}
						testing.expectf(t, finite == 0 && leaf == expected,
							"regional leaf=%d probe=%d x=%g expected=%d shape=%v order=%v", leaf, finite, x, expected, solid, order);
						pa := sim.boundary_rotate(inverse, sim.boundary_f64(root_shift)+row.point.pa);
						pb := sim.boundary_rotate(inverse, sim.boundary_f64(root_shift)+row.point.pb);
						solid_point, probe_point := pb, pa;
						if order == .Flipped
						{
							solid_point, probe_point = pa, pb;
						}
						up := math.quaternion_transform(row.contact.normal, inverse).y;
						if order == .Flipped
						{
							up = -up;
						}
						surface_height := 0.140625 if x < -0.3 else 0.0703125 if x > 0.3 else 0.109375 if up > 0 else 0.0859375;
						probe_height := -0.09375 if up > 0 else 0.09375;
						testing.expectf(t, abs(solid_point.y-surface_height) <= 0.00001 && abs(probe_point.y-probe_height) <= 0.00001 &&
							abs(solid_point.x-f64(x)) <= 0.00001 && abs(probe_point.x-f64(x)) <= 0.00001 &&
							abs(solid_point.z-f64(anchor.z)) <= 0.00001 && abs(probe_point.z-f64(anchor.z)) <= 0.00001,
							"paired witnesses solid=%v probe=%v offset x=%g leaf=%d shape=%v order=%v", solid_point, probe_point, x, leaf, solid, order);
						if x < -0.3 && row.point.key.kind == .Recovered
						{
							counts[0] += 1;
						}
						if abs(x) <= 0.3 && up > 0.99 && row.point.key.kind == .Recovered &&
							sim.collision_region_projection_index(&root.nonconvex, row.contact) < int(root.nonconvex.count)
						{
							counts[1] += 1;
						}
						if abs(x) <= 0.3 && row.point.key.kind == .Native
						{
							counts[2] += 1;
						}
					}
					testing.expectf(t, (solid == right || counts[0] > 0) && (solid == flat || counts[1] > 0) && counts[2] > 0,
						"independent recovery, projected pad recovery, native pad counts=%v shape=%v order=%v", counts, solid, order);
				}
				if !testing.expect_value(t, root.kind, sim.Manifold_Kind.Nonconvex)
				{
					continue;
				}
				recovered: [2]sim.Reference_State;
				for row in root.nonconvex.contacts[:root.nonconvex.count]
				{
					anchor := math.quaternion_transform(math.vector3_add(root_shift, row.offset), inverse);
					x := anchor.x;
					up := math.quaternion_transform(row.normal, inverse).y;
					if order == .Flipped
					{
						up = -up;
					}
					if x < -0.3 && up > 0.99 && abs(row.depth-0.234375) < 0.0003
					{
						testing.expectf(t, abs(anchor.y-(0.140625 if order == .Expected else -0.09375)) < 0.00001 && abs(abs(anchor.z)-0.375) < 0.00001,
							"left projected offset=%v order=%v", anchor, order);
						recovered[0] = .Present;
					}
					if abs(x) <= 0.3 && up > 0.99 && abs(row.depth-0.203125) < 0.0003
					{
						testing.expectf(t, abs(anchor.y-(0.109375 if order == .Expected else -0.09375)) < 0.00001 && abs(abs(anchor.z)-0.375) < 0.00001,
							"pad recovery offset=%v order=%v", anchor, order);
						recovered[1] = .Present;
					}
				}
				testing.expectf(t, (solid == right || recovered[0] == .Present) && (solid == flat || recovered[1] == .Present),
					"independent seam recoveries=%v shape=%v order=%v frame=%v manifold=%v", recovered, solid, order, frame, root.nonconvex);
			}
		}
	}
}

boundary_curved_exterior_patches :: proc(t: ^testing.T, world: ^physics.World, probe: physics.Shape_Handle)
{
	sphere, sphere_status := physics.shape_add(world, physics.sphere(0.25));
	cylinder, cylinder_status := physics.shape_add(world, physics.cylinder(0.5, 0.5));
	if !testing.expect_value(t, sphere_status, physics.Status.Ok) || !testing.expect_value(t, cylinder_status, physics.Status.Ok)
	{
		return;
	}
	for offset in ([2]f32{0.25, 0.265625})
	{
		// the two struck spheres are tangent, or separated by 0.03125 m
		halves: [2]physics.Compound_Child = {
			physics.compound_child(sphere, physics.pose({-offset, 0, 0})), physics.compound_child(sphere, physics.pose({offset, 0, 0})),
		};
		solid, added := physics.shape_import_compound(world, halves[:]);
		if !testing.expect_value(t, added, physics.Status.Ok)
		{
			return;
		}
		pose := physics.pose({0, 0.125, 0});
		for order in sim.Collision_Task_Route_Order
		{
			manifold, status := boundary_pair_query(world, nil, probe, solid, pose, physics.pose(), order);
			if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect_value(t, manifold.kind, sim.Manifold_Kind.Nonconvex)
			{
				return;
			}
			patches: [2]sim.Reference_State;
			for row in manifold.nonconvex.contacts[:manifold.nonconvex.count]
			{
				outward := math.vector3_scale(row.normal, -1 if order == .Flipped else 1);
				child: int = 0 if outward.x > 0 else 1;
				delta := math.vector3_subtract(pose.position, halves[child].local_position);
				expected := math.vector3_normalize(delta);
				valid := math.vector3_dot(outward, expected) > 0.9999 && abs(row.depth-(0.35-math.vector3_length(delta))) < 0.0002;
				if valid
				{
					patches[child] = .Present;
				}
				testing.expectf(t, valid, "curved patch on child %d has contact %v", child, row);
			}
			testing.expect_value(t, patches, [2]sim.Reference_State{.Present, .Present});
		}
	}

	halves: [2]physics.Compound_Child = {
		physics.compound_child(cylinder, physics.pose({0, -0.25, 0})), physics.compound_child(cylinder, physics.pose({0, 0.25, 0})),
	};
	tower, added := physics.shape_import_compound(world, halves[:]);
	if !testing.expect_value(t, added, physics.Status.Ok)
	{
		return;
	}
	for height in ([2]f32{0.03, 0.54})
	{
		// the cap seam lies inside the barrel at y=0. only y=0.5 has an exterior rim
		probe_pose := physics.pose({0.54, height, 0});
		rim := physics.Vector3{0.5, min(height, f32(0.5)), 0};
		delta := math.vector3_subtract(probe_pose.position, rim);
		for order in sim.Collision_Task_Route_Order
		{
			manifold, status := boundary_pair_query(world, nil, probe, tower, probe_pose, physics.pose(), order);
			if testing.expect_value(t, status, physics.Status.Ok)
			{
				normal := math.vector3_scale(math.vector3_normalize(delta), -1 if order == .Flipped else 1);
				boundary_expect_direction(t, manifold, normal, 0.1-math.vector3_length(delta), 0.0003);
			}
		}
	}
}

@(test)
compound_boundary_matches_world_and_query_context :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, physics.world_description_default()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	query: physics.Query_Context;
	if !testing.expect_value(t, physics.query_context_init(&query, &world), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.query_context_destroy(&query), physics.Status.Ok);
	boundary_expect_breach_finite_patch_queries(t, &world, &query);
	boundary_nested_producers(t, &world, &query);

	unit, unit_status := physics.shape_add(&world, physics.box(1, 0.4, 2));
	chip_geometry: physics.Box = physics.box(0.04, 0.1, 0.2);
	chip, chip_status := physics.shape_add(&world, chip_geometry);
	round, round_status := physics.shape_add(&world, physics.sphere(0.25));
	if !testing.expect_value(t, unit_status, physics.Status.Ok) ||
		!testing.expect_value(t, chip_status, physics.Status.Ok) ||
		!testing.expect_value(t, round_status, physics.Status.Ok)
	{
		return;
	}
	children: [2]physics.Compound_Child = {
		physics.compound_child(unit, physics.pose({-0.5, 0, 0})),
		physics.compound_child(unit, physics.pose({0.5, 0, 0})),
	};
	parts, parts_status := physics.shape_import_big_compound(&world, children[:]);
	branches: [1]physics.Compound_Child = {physics.compound_child(parts, physics.pose())};
	nested, nested_status := physics.shape_import_compound(&world, branches[:]);
	if !testing.expect_value(t, parts_status, physics.Status.Ok) ||
		!testing.expect_value(t, nested_status, physics.Status.Ok)
	{
		return;
	}
	for frame in ([2]physics.Rigid_Pose{physics.pose(), physics.pose({4, 2, 6},
		math.quaternion_from_axis_angle({0, 0, 1}, 0.58))})
	{
		probe_pose: physics.Rigid_Pose = physics.pose(
			physics.rigid_pose_transform({0, 0.19, 0}, frame), frame.orientation);
		for order in sim.Collision_Task_Route_Order
		{
			n: physics.Vector3 = math.quaternion_transform({0, -1 if order == .Flipped else 1, 0}, frame.orientation);
			ordinary, status := boundary_pair_query(&world, nil, chip, nested, probe_pose, frame, order);
			private, private_status := boundary_pair_query(&world, &query, chip, nested, probe_pose, frame, order);
			if testing.expect_value(t, status, physics.Status.Ok) &&
				testing.expect_value(t, private_status, physics.Status.Ok)
			{
				boundary_expect_direction(t, ordinary, n, 0.06, 0.0004);
				boundary_expect_direction(t, private, n, 0.06, 0.0004);
			}
		}
	}

	// compose the nested leaf exactly as collision does before comparing at a
	// translation that rounds away the descriptor's child offset
	branches[0] = physics.compound_child(round, physics.pose({2, 0, 0}));
	far_inner, far_status := physics.shape_import_big_compound(&world, branches[:]);
	branches[0] = physics.compound_child(far_inner, physics.pose());
	far_outer, outer_status := physics.shape_import_compound(&world, branches[:]);
	if !testing.expect_value(t, far_status, physics.Status.Ok) ||
		!testing.expect_value(t, outer_status, physics.Status.Ok)
	{
		return;
	}
	far: physics.Rigid_Pose = physics.pose({67108864, 0, 0});
	resolved: physics.Rigid_Pose = physics.pose(physics.rigid_pose_transform({2, 0, 0}, far));
	direct, direct_status := physics.collision_query(&world, round, far, round, resolved);
	combined, combined_status := physics.collision_query_with_context(&query, round, far, far_outer, far);
	if testing.expect_value(t, direct_status, physics.Status.Ok) &&
		testing.expect_value(t, combined_status, physics.Status.Ok)
	{
		boundary_expect_direction(t, combined, direct.convex.normal, 0.5, 0.0001);
	}
	boundary_far_curved_siblings(t, &world, &query, far);

	inertia, inertia_status := physics.shape_inertia(chip_geometry, 0.005);
	wall, wall_status := physics.body_add(&world, physics.body_kinematic(nested, physics.pose()));
	body, body_status := physics.body_add(&world, physics.body_dynamic(chip, inertia, physics.pose({0, 0.19, 0})));
	if !testing.expect_value(t, inertia_status, physics.Status.Ok) ||
		!testing.expect_value(t, wall_status, physics.Status.Ok) ||
		!testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return;
	}
	for tick in 0 ..< 180
	{
		if !testing.expectf(t, physics.world_step(&world, 1.0/60) == .Ok, "World step %d", tick)
		{
			return;
		}
	}
	state, state_status := physics.body_get(&world, body);
	_, wall_read := physics.body_get(&world, wall);
	testing.expect_value(t, state_status, physics.Status.Ok);
	testing.expect_value(t, wall_read, physics.Status.Ok);
	local_up := math.quaternion_transform({0, 1, 0}, math.quaternion_conjugate(state.pose.orientation));
	bottom := state.pose.position.y - abs(local_up.x)*0.02 - abs(local_up.y)*0.05 - abs(local_up.z)*0.1;
	testing.expectf(t, bottom >= 0.195 && abs(state.pose.position.x) < 0.01,
		"probe did not settle on the slab exterior: %v", state.pose);
}

boundary_far_curved_siblings :: proc(t: ^testing.T, world: ^physics.World, query: ^physics.Query_Context,
	far: physics.Rigid_Pose,
)
{
	large, large_status := physics.shape_add(world, physics.sphere(0.5));
	small, small_status := physics.shape_add(world, physics.sphere(0.1));
	if !testing.expect_value(t, large_status, physics.Status.Ok) || !testing.expect_value(t, small_status, physics.Status.Ok)
	{
		return;
	}
	children: [2]physics.Compound_Child = {
		physics.compound_child(large, physics.pose({2, -0.4, 0})), physics.compound_child(large, physics.pose({2, 0.4, 0})),
	};
	inner, inner_status := physics.shape_import_big_compound(world, children[:]);
	if !testing.expect_value(t, inner_status, physics.Status.Ok)
	{
		return;
	}
	branch: [1]physics.Compound_Child = {physics.compound_child(inner, physics.pose())};
	outer, outer_status := physics.shape_import_compound(world, branch[:]);
	if !testing.expect_value(t, outer_status, physics.Status.Ok)
	{
		return;
	}
	for order in sim.Collision_Task_Route_Order
	{
		for child in children
		{
			resolved := physics.pose(physics.rigid_pose_transform(child.local_position, far));
			testing.expect_value(t, resolved.position.x, far.position.x);
			axis := math.vector3_normalize(math.vector3_subtract(far.position, resolved.position));
			direct, direct_status := boundary_pair_query(world, query, small, large, far, resolved, order);
			if !testing.expect_value(t, direct_status, physics.Status.Ok)
			{
				return;
			}
			boundary_expect_direction(t, direct, math.vector3_scale(axis, -1 if order == .Flipped else 1), 0.2, 0.0002);
		}
		// both individual 0.2 m rows are buried. the enclosing spherical pair exits on its crease
		manifold, status := boundary_pair_query(world, query, small, outer, far, far, order);
		if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect_value(t, manifold.kind, sim.Manifold_Kind.Nonconvex) ||
			!testing.expect(t, manifold.nonconvex.count > 0)
		{
			return;
		}
		for row in manifold.nonconvex.contacts[:manifold.nonconvex.count]
		{
			testing.expectf(t, abs(abs(row.normal.y)-2.0/3) < 0.003 && abs(row.depth-1.0/3) < 0.003,
				"resolved spherical crease returned %v", row);
		}
	}
}

Boundary_Child_Policy :: struct
{
	calls: int,
	empty: int,
}

boundary_filter_child :: proc "contextless" (user: rawptr, _, _: physics.Collidable_Reference,
	child_a, child_b: i32,
) -> bool
{
	policy := (^Boundary_Child_Policy)(user);
	policy.calls += 1;
	return child_a == 0 && child_b == 0;
}

boundary_synthesize_child :: proc "contextless" (user: rawptr, _: int, _, _: physics.Collidable_Reference,
	child_a, child_b: int, manifold: ^physics.Convex_Contact_Manifold,
) -> physics.Collision_Testing_State
{
	policy := (^physics.Layer_Material_Policy)(user);
	trace := (^Boundary_Child_Policy)(policy.user_context);
	trace.calls += 1;
	trace.empty += 1 if manifold.count == 0 else 0;
	slot: int = max(child_a, child_b);
	manifold.count, manifold.normal = 1, {0, 0, 1};
	manifold.contacts[0] = {offset={0.125*f32(slot), 0, 0}, depth=0.0125, feature_id=79+i32(slot)};
	return .Allow;
}

boundary_copied_layer_completion :: proc(t: ^testing.T, policy: ^physics.Layer_Material_Policy)
{
	callbacks := physics.narrow_policy_layers_materials(policy);
	callbacks.configure_child = boundary_synthesize_child;
	pose_policy := physics.uniform_gravity_policy({}, 0, 0);
	desc := physics.world_description_default();
	if !testing.expect_value(t, physics.world_description_set_callbacks(&desc, callbacks, physics.pose_policy_uniform(&pose_policy)), physics.Status.Ok)
	{
		return;
	}
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, desc), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	tile, tile_status := physics.shape_add(&world, physics.box(1, 0.4, 2));
	sphere := physics.sphere(0.05);
	probe, probe_status := physics.shape_add(&world, sphere);
	inertia, inertia_status := physics.shape_inertia(sphere, 1);
	if !testing.expect_value(t, tile_status, physics.Status.Ok) || !testing.expect_value(t, probe_status, physics.Status.Ok) ||
		!testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}
	tiles: [3]physics.Compound_Child = {
		physics.compound_child(tile, physics.pose({-0.5, 0, 0})), physics.compound_child(tile, physics.pose({0.5, 0, 0})),
		physics.compound_child(tile, physics.pose({4, 0, 0})),
	};
	floor, added := physics.shape_import_compound(&world, tiles[:]);
	if !testing.expect_value(t, added, physics.Status.Ok)
	{
		return;
	}
	ground, ground_status := physics.body_add(&world, physics.body_kinematic(floor, physics.pose()));
	ball, ball_status := physics.body_add(&world, physics.body_dynamic(probe, inertia, physics.pose({0, 0.19, 0})));
	trace := (^Boundary_Child_Policy)(policy.user_context);
	trace^ = {};
	if !testing.expect_value(t, ground_status, physics.Status.Ok) || !testing.expect_value(t, ball_status, physics.Status.Ok) ||
		!testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, trace.calls, 3);
	testing.expect_value(t, trace.empty, 1);
	handles: [4]physics.Constraint_Handle;
	written, _, observed := physics.body_constraints(&world, ball, handles[:]);
	if !testing.expect_value(t, observed, physics.Status.Ok) || !testing.expect_value(t, written, 1)
	{
		return;
	}
	data, status := physics.solver_contact_data(&world, handles[0]);
	if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect_value(t, data.contact_count, u8(3))
	{
		return;
	}
	a, _ := physics.collidable_body_handle(data.pair_a);
	found: [3]sim.Reference_State;
	for row in data.contacts[:data.contact_count]
	{
		// the continuation flips the sphere-first child normal when the floor is parent A
		testing.expect_value(t, row.normal, physics.Vector3{0, 0, -1 if a == ground else 1});
		for index in 0 ..< len(found)
		{
			ia, ib: int = 0, index;
			if a == ground
			{
				ia, ib = index, 0;
			}
			if row.feature_id == sim.collision_child_feature_id(ia, ib, 79+i32(index))
			{
				found[index] = .Present;
			}
		}
	}
	testing.expect_value(t, found, [3]sim.Reference_State{.Present, .Present, .Present});
}

Boundary_Custom_Calls :: struct
{
	bounds, support, tasks: int,
}

Boundary_Custom_Leaf :: struct
{
	radius: f32,
	calls: ^Boundary_Custom_Calls,
}

boundary_custom_bounds :: proc "contextless" (shape: rawptr, rotation: math.Quaternion, registry: ^sim.Shape_Registry) -> (sim.Shape_Bounds, physics.Status)
{
	(^Boundary_Custom_Leaf)(shape).calls.bounds += 1;
	return custom_wide_shape_bounds(shape, rotation, registry);
}

boundary_custom_unavailable_support :: proc "contextless" (shape: rawptr, _: math.Vector3, _: ^sim.Shape_Registry) -> (math.Vector3, physics.Status)
{
	(^Boundary_Custom_Leaf)(shape).calls.support += 1;
	return {}, .Invalid_Argument;
}

boundary_custom_empty_pair :: proc "contextless" (_: rawptr, shape: rawptr, _, _: physics.Rigid_Pose,
	_: f32, _: ^sim.Shape_Registry) -> (sim.Convex_Contact_Manifold, physics.Status)
{
	(^Boundary_Custom_Leaf)(shape).calls.tasks += 1;
	return {}, .Ok;
}

boundary_custom_empty_batch :: proc "contextless" (bundle: ^sim.Collision_Convex_Wide_Bundle, _: ^sim.Shape_Registry) -> (sim.Collision_Wide_Manifold_Result, physics.Status)
{
	for i in 0 ..< bundle.count
	{
		(^Boundary_Custom_Leaf)(bundle.shape_b[i]).calls.tasks += 1;
	}
	return {kind=.One_Contact}, .Ok;
}

boundary_mixed_custom_sibling :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, physics.world_description_default()), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	calls: Boundary_Custom_Calls;
	custom_type, registered := physics.custom_shape_register(&world, physics.custom_shape_registration(Boundary_Custom_Leaf, .Convex,
		boundary_custom_bounds, custom_wide_shape_inertia, custom_wide_shape_ray, boundary_custom_unavailable_support));
	if !testing.expect_value(t, registered, physics.Status.Ok)
	{
		return;
	}
	_, bound := physics.collision_task_register(&world, physics.collision_task_convex(physics.SHAPE_TYPE_SPHERE, custom_type,
		8, .Standard, boundary_custom_empty_pair, boundary_custom_empty_batch));
	extension, extension_status := physics.custom_shape_add(&world, custom_type, &Boundary_Custom_Leaf{0.05, &calls});
	tile, tile_status := physics.shape_add(&world, physics.box(1, 0.4, 2));
	ball, ball_status := physics.shape_add(&world, physics.sphere(0.05));
	if !testing.expect_value(t, bound, physics.Status.Ok) || !testing.expect_value(t, extension_status, physics.Status.Ok) ||
		!testing.expect_value(t, tile_status, physics.Status.Ok) || !testing.expect_value(t, ball_status, physics.Status.Ok)
	{
		return;
	}
	children: [3]physics.Compound_Child = {
		physics.compound_child(tile, physics.pose({-0.5, 0, 0})), physics.compound_child(tile, physics.pose({0.5, 0, 0})),
		physics.compound_child(extension, physics.pose({4, 0, 0})),
	};
	flat, flat_status := physics.shape_import_compound(&world, children[:]);
	seam, seam_status := physics.shape_import_compound(&world, children[:2]);
	if !testing.expect_value(t, flat_status, physics.Status.Ok) || !testing.expect_value(t, seam_status, physics.Status.Ok)
	{
		return;
	}
	children[1] = physics.compound_child(seam, physics.pose());
	nested, nested_status := physics.shape_import_compound(&world, children[1:]);
	if !testing.expect_value(t, nested_status, physics.Status.Ok)
	{
		return;
	}
	for root in ([2]physics.Shape_Handle{flat, nested})
	{
		for order in sim.Collision_Task_Route_Order
		{
			calls = {};
			manifold, status := boundary_pair_query(&world, nil, ball, root, physics.pose({0, 0.19, 0}), physics.pose(), order);
			if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect_value(t, manifold.kind, sim.Manifold_Kind.Nonconvex)
			{
				return;
			}
			opposed: [2]int;
			for row in manifold.nonconvex.contacts[:manifold.nonconvex.count]
			{
				opposed[0] += 1 if row.normal.x < -0.99 else 0;
				opposed[1] += 1 if row.normal.x > 0.99 else 0;
			}
			testing.expectf(t, opposed[0] > 0 && opposed[1] > 0, "mixed parent lost original native seam contacts: %v", manifold);
			testing.expect_value(t, calls, Boundary_Custom_Calls{tasks=1});
		}
	}
}

@(test)
compound_boundary_preserves_custom_policy_and_storage :: proc(t: ^testing.T)
{
	boundary_mixed_custom_sibling(t);
	properties: physics.Collision_Property_Table;
	if !testing.expect_value(t, physics.collision_property_init(&properties, 4, 0), physics.Status.Ok)
	{
		return;
	}
	defer physics.collision_property_destroy(&properties);
	policy: physics.Layer_Material_Policy = physics.layer_material_policy(&properties, nil, {});
	filter: Boundary_Child_Policy;
	policy.user_context = &filter;
	pose_policy := physics.uniform_gravity_policy({}, 0, 0);
	desc: physics.World_Description = physics.world_description_default();
	if !testing.expect_value(t, physics.world_description_set_callbacks(&desc,
		physics.narrow_policy_layers_materials(&policy), physics.pose_policy_uniform(&pose_policy)), physics.Status.Ok)
	{
		return;
	}
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, desc), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	slab, slab_status := physics.shape_add(&world, physics.box(1, 0.4, 2));
	probe_shape: physics.Box = physics.box(0.04, 0.1, 0.2);
	probe, probe_status := physics.shape_add(&world, probe_shape);
	inertia, inertia_status := physics.shape_inertia(probe_shape, 0.005);
	if !testing.expect_value(t, slab_status, physics.Status.Ok) ||
		!testing.expect_value(t, probe_status, physics.Status.Ok) ||
		!testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}
	children: [2]physics.Compound_Child = {
		physics.compound_child(slab, physics.pose({-0.5, 0, 0})),
		physics.compound_child(slab, physics.pose({0.5, 0, 0})),
	};
	root, root_status := physics.shape_import_compound(&world, children[:]);
	if !testing.expect_value(t, root_status, physics.Status.Ok)
	{
		return;
	}
	_, ground_status := physics.body_add(&world, physics.body_kinematic(root, physics.pose()));
	initial: physics.Rigid_Pose = physics.pose({0, 0.19, 0});
	probe_body, dynamic_status := physics.body_add(&world, physics.body_dynamic(probe, inertia, initial));
	if !testing.expect_value(t, ground_status, physics.Status.Ok) ||
		!testing.expect_value(t, dynamic_status, physics.Status.Ok)
	{
		return;
	}
	for filter_state in ([3]sim.Reference_State{.Missing, .Present, .Missing})
	{
		policy.child_filter = boundary_filter_child if filter_state == .Present else nil;
		filter.calls = 0;
		if !testing.expect_value(t, physics.body_set_pose(&world, probe_body, initial), physics.Status.Ok) ||
			!testing.expect_value(t, physics.body_set_velocity(&world, probe_body, {}), physics.Status.Ok) ||
			!testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, filter.calls, 2 if filter_state == .Present else 0);
		handles: [4]physics.Constraint_Handle;
		written, _, observed := physics.body_constraints(&world, probe_body, handles[:]);
		if !testing.expect_value(t, observed, physics.Status.Ok) || !testing.expect(t, written > 0)
		{
			return;
		}
		for handle in handles[:written]
		{
			data, status := physics.solver_contact_data(&world, handle);
			if testing.expect_value(t, status, physics.Status.Ok)
			{
				for contact in data.contacts[:data.contact_count]
				{
					testing.expectf(t, abs(contact.normal.x) > 0.99 if filter_state == .Present else abs(contact.normal.y) > 0.99,
						"child filter %v produced contact %v", filter_state, contact);
				}
			}
		}
	}
	boundary_copied_layer_completion(t, &policy);
}
