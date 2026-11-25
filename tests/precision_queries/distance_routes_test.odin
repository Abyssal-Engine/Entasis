package precision_queries_tests

import math "entasis:math"

import "core:testing"
import physics "entasis:physics"

// compare the existing kernel result in the same translation-only frame, not
// a far absolute-float call that has already lost the displacement
distance_expect_local :: proc(t: ^testing.T, high: physics.Global_Shape_Distance_Result, local: physics.Shape_Distance_Result, origin: physics.Global_Position)
{
	testing.expect_value(t, high.geometry.state, local.geometry.state);
	testing.expect_value(t, high.geometry.distance, local.geometry.distance);
	testing.expect_value(t, high.geometry.depth, local.geometry.depth);
	testing.expect_value(t, high.geometry.normal, local.geometry.normal);
	testing.expect_value(t, high.geometry.iterations, local.geometry.iterations);
	testing.expect_value(t, high.child_a, local.child_a);
	testing.expect_value(t, high.child_b, local.child_b);
	expect_position(t, high.geometry.point_a, {
		origin.x + f64(local.geometry.point_a.x), origin.y + f64(local.geometry.point_a.y), origin.z + f64(local.geometry.point_a.z),
	}, 0);
	expect_position(t, high.geometry.point_b, {
		origin.x + f64(local.geometry.point_b.x), origin.y + f64(local.geometry.point_b.y), origin.z + f64(local.geometry.point_b.z),
	}, 0);
}

@(test)
global_distance_all_shape_routes_match_local_kernel :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	queries: [3]physics.Shape_Handle = {add_shape(t, &scene, .Sphere), add_shape(t, &scene, .Box), add_shape(t, &scene, .Hull)};
	cases: int;
	for kind in Shape_Kind
	{
		target: physics.Shape_Handle = add_shape(t, &scene, kind);
		rotation: math.Quaternion = math.quaternion_from_axis_angle({0, 0, 1}, 0.25);
		local_b: physics.Rigid_Pose = {position={3.25, 4.5, 0.125}, orientation=rotation};
		local_a: physics.Rigid_Pose = {orientation=math.quaternion_identity()};
		point_reference: physics.Shape_Distance_Result;
		status: physics.Status;
		point_reference, status = physics.shape_closest_point_with_context(&scene.query, {}, target, local_b);
		testing.expect_value(t, status, physics.Status.Ok);
		for shape in queries
		{
			local: physics.Shape_Distance_Result;
			local, status = physics.shape_distance_with_context(&scene.query, shape, local_a, target, local_b);
			testing.expect_value(t, status, physics.Status.Ok);
			for magnitude in ([4]f64{0, 1e4, 1e6, 1e9})
			{
				origin: physics.Global_Position = {magnitude + 0.125, -magnitude - 0.25, magnitude + 0.375};
				a: physics.Global_Pose = {position=origin, orientation=local_a.orientation};
				b: physics.Global_Pose = {position={origin.x + 3.25, origin.y + 4.5, origin.z + 0.125}, orientation=rotation};
				result: physics.Global_Shape_Distance_Result;
				result, status = physics.shape_distance_global_with_context(&scene.query, shape, a, target, b);
				testing.expect_value(t, status, physics.Status.Ok);
				distance_expect_local(t, result, local, origin);
				result, status = physics.shape_closest_point_global_with_context(&scene.query, origin, target, b);
				testing.expect_value(t, status, physics.Status.Ok);
				distance_expect_local(t, result, point_reference, origin);
				cases += 1;
			}
		}
	}
	testing.expect_value(t, cases, 108);
}

@(test)
global_distance_nested_union_leaf_identity_and_symmetry :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	leaf: physics.Shape_Handle = add_shape(t, &scene, .Big_Compound);
	children: [2]physics.Compound_Child = {
		physics.compound_child(leaf, physics.pose({-4, 0, 0})), physics.compound_child(leaf, physics.pose({4, 0, 0})),
	};
	nested: physics.Shape_Handle;
	status: physics.Status;
	nested, status = physics.shape_import_compound(&scene.world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	sphere: physics.Shape_Handle = add_shape(t, &scene, .Sphere);
	for target in ([2]physics.Shape_Handle{leaf, nested})
	{
		for magnitude in ([4]f64{0, 1e4, 1e6, 1e9})
		{
			a: physics.Global_Pose = {position={magnitude + 8.125, -magnitude - 0.25, magnitude + 0.375}, orientation=math.quaternion_identity()};
			b: physics.Global_Pose = a;
			b.position.x -= 8;
			local, reverse_local: physics.Shape_Distance_Result;
			local, status = physics.shape_distance_with_context(&scene.query, sphere, physics.pose(), target, physics.pose({-8, 0, 0}));
			testing.expect_value(t, status, physics.Status.Ok);
			reverse_local, status = physics.shape_distance_with_context(&scene.query, target, physics.pose(), sphere, physics.pose({8, 0, 0}));
			testing.expect_value(t, status, physics.Status.Ok);
			result, reverse: physics.Global_Shape_Distance_Result;
			result, status = physics.shape_distance_global_with_context(&scene.query, sphere, a, target, b);
			testing.expect_value(t, status, physics.Status.Ok);
			reverse, status = physics.shape_distance_global_with_context(&scene.query, target, b, sphere, a);
			testing.expect_value(t, status, physics.Status.Ok);
			distance_expect_local(t, result, local, a.position);
			distance_expect_local(t, reverse, reverse_local, b.position);
			testing.expect_value(t, result.geometry.distance, reverse.geometry.distance);
			expect_position(t, result.geometry.point_a, reverse.geometry.point_b, 0);
			expect_position(t, result.geometry.point_b, reverse.geometry.point_a, 0);
			testing.expect_value(t, result.child_b, reverse.child_a);
			testing.expect(t, result.child_b >= 0);
		}
	}
}

@(test)
global_distance_compound_correction_requeries_and_mesh_sidedness :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	testing.expect_value(t, physics.distance_query_reserve_with_context(&scene.query), physics.Status.Ok);
	x_wall, y_wall: physics.Shape_Handle;
	status: physics.Status;
	x_wall, status = physics.shape_add(&scene.world, physics.box(2, 8, 8));
	testing.expect_value(t, status, physics.Status.Ok);
	y_wall, status = physics.shape_add(&scene.world, physics.box(8, 2, 8));
	testing.expect_value(t, status, physics.Status.Ok);
	children: [2]physics.Compound_Child = {physics.compound_child(x_wall, physics.pose({-1, 0, 0})), physics.compound_child(y_wall, physics.pose({0, -1, 0}))};
	targets: [2]physics.Shape_Handle;
	targets[0], status = physics.shape_import_compound(&scene.world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	targets[1], status = physics.shape_import_big_compound(&scene.world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	box: physics.Shape_Handle = add_shape(t, &scene, .Box);
	for target in targets
	{
		for magnitude in ([4]f64{0, 1e4, 1e6, 1e9})
		{
			pose: physics.Global_Pose = {position={magnitude + 0.125, -magnitude - 0.25, magnitude + 0.375}, orientation=math.quaternion_identity()};
			correction: physics.Shape_Correction_Result;
			correction, status = physics.shape_depenetrate_global_with_context(&scene.query, box, pose, target, pose);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect(t, correction.iterations >= 2);
			testing.expect(t, abs(correction.translation.x - 0.5) < 1e-5 && abs(correction.translation.y - 0.5) < 1e-5);
			moved: physics.Global_Pose = pose;
			moved.position.x += f64(correction.translation.x);
			moved.position.y += f64(correction.translation.y);
			moved.position.z += f64(correction.translation.z);
			for child in children
			{
				obstacle: physics.Global_Pose = pose;
				obstacle.position.x += f64(child.local_position.x);
				obstacle.position.y += f64(child.local_position.y);
				result: physics.Global_Shape_Distance_Result;
				result, status = physics.shape_penetration_global_with_context(&scene.query, box, moved, child.shape_index, obstacle);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect(t, result.geometry.state != .Penetrating);
			}
			correction, status = physics.shape_depenetrate_global_with_context(&scene.query, box, pose, target, pose, {1e-5, 1e-5, 1});
			testing.expect_value(t, status, physics.Status.No_Convergence);
			testing.expect_value(t, correction, physics.Shape_Correction_Result{});
		}
	}
	mesh: physics.Shape_Handle = add_shape(t, &scene, .Mesh);
	sphere: physics.Shape_Handle = add_shape(t, &scene, .Sphere);
	for sign in ([2]f32{-1, 1})
	{
		near_a: physics.Rigid_Pose = physics.pose({-0.25, sign*0.25, -0.25});
		local: physics.Shape_Correction_Result;
		local, status = physics.shape_depenetrate_with_context(&scene.query, sphere, near_a, mesh, physics.pose());
		testing.expect_value(t, status, physics.Status.Ok);
		for magnitude in ([4]f64{0, 1e4, 1e6, 1e9})
		{
			b: physics.Global_Pose = {position={magnitude, -magnitude, magnitude}, orientation=math.quaternion_identity()};
			a: physics.Global_Pose = b;
			a.position = {b.position.x - 0.25, b.position.y + f64(sign)*0.25, b.position.z - 0.25};
			result: physics.Shape_Correction_Result;
			result, status = physics.shape_depenetrate_global_with_context(&scene.query, sphere, a, mesh, b);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, result, local);
		}
	}
}
