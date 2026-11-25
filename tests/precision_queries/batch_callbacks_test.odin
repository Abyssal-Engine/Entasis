package precision_queries_tests

import math "entasis:math"

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Batch_Callback_State :: struct
{
	query: ^physics.Query_Context,
	events: [16]int,
	count, errors: int,
}
Batch_Custom_Sphere :: struct
{
	radius: f32,
	state: ^Batch_Callback_State,
}

batch_custom_bounds :: proc "contextless" (shape: rawptr, orientation: math.Quaternion, _shapes: ^simulation.Shape_Registry) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	return simulation.sphere_bounds({(^Batch_Custom_Sphere)(shape).radius}, orientation), .Ok;
}
batch_custom_inertia :: proc "contextless" (shape: rawptr, _shapes: ^simulation.Shape_Registry, mass: f32) -> (simulation.Body_Inertia, simulation.Physics_Status)
{
	return simulation.sphere_inertia({(^Batch_Custom_Sphere)(shape).radius}, mass);
}
batch_custom_support :: proc "contextless" (shape: rawptr, direction: math.Vector3, _shapes: ^simulation.Shape_Registry) -> (math.Vector3, simulation.Physics_Status)
{
	return simulation.sphere_support({(^Batch_Custom_Sphere)(shape).radius}, direction);
}
batch_custom_ray :: proc "contextless" (shape: rawptr, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray, _shapes: ^simulation.Shape_Registry) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	value: ^Batch_Custom_Sphere = (^Batch_Custom_Sphere)(shape);
	state: ^Batch_Callback_State = value.state;
	label: int = int(ray.origin.y * 32 + 0.5);
	if state.count < len(state.events)
	{
		state.events[state.count] = label;
	}
	state.count += 1;
	queries: [1]physics.Global_Query;
	results: [1]physics.Global_Query_Result = {{count=77}};
	if physics.query_batch_global_with_context(state.query, queries[:], results[:]) != .Invalid_Argument || results[0].count != 77
	{
		state.errors += 1;
	}
	distance_queries: [1]physics.Global_Distance_Query;
	distance_results: [1]physics.Global_Distance_Query_Result = {{status=.No_Convergence}};
	if physics.distance_query_batch_global_with_context(state.query, distance_queries[:], distance_results[:]) != .Invalid_Argument ||
		distance_results[0].status != .No_Convergence
	{
		state.errors += 1;
	}
	if label == 3
	{
		return {}, .Invalid_Description;
	}
	return simulation.sphere_ray_test({value.radius}, pose, ray);
}

@(test)
global_spatial_batch_callback_order_reentry_and_error_continuation :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	state: Batch_Callback_State = {query=&scene.query};
	registration: physics.Custom_Shape_Registration = physics.custom_shape_registration(Batch_Custom_Sphere, .Convex,
		batch_custom_bounds, batch_custom_inertia, batch_custom_ray, batch_custom_support);
	type_id: physics.Shape_Type_ID;
	status: physics.Status;
	type_id, status = physics.custom_shape_register(&scene.world, registration);
	testing.expect_value(t, status, physics.Status.Ok);
	value: Batch_Custom_Sphere = {radius=0.5, state=&state};
	shape: physics.Shape_Handle;
	shape, status = physics.custom_shape_add(&scene.world, type_id, &value);
	testing.expect_value(t, status, physics.Status.Ok);
	_ = add_static(t, &scene, shape, {1e9 + 0.125, 0, 0});
	queries: [8]physics.Global_Query;
	for &query, index in queries
	{
		query = {kind=.Ray_Any if index % 2 == 0 else .Ray_Closest,
			ray_data={segment={start={1e9 - 2, f64(index) / 32, 0}, end={1e9 + 2, f64(index) / 32, 0}}}};
	}
	queries[1].kind = .Ray_All;
	queries[1].ray_data.output = {-1, 1};
	results: [8]physics.Global_Query_Result;
	stack: [128]i32;
	testing.expect_value(t, physics.query_batch_global_with_context(&scene.query, queries[:], results[:], {traversal_stack=stack[:]}), physics.Status.Invalid_Argument);
	testing.expect_value(t, state.count, 7);
	for label, index in ([7]int{0, 2, 3, 4, 5, 6, 7})
	{
		testing.expect_value(t, state.events[index], label);
	}
	for result, index in results
	{
		if index == 1 || index == 3
		{
			testing.expect_value(t, result.status, physics.Status.Invalid_Argument if index == 1 else physics.Status.Invalid_Description);
			testing.expect_value(t, result.count, i32(0));
			testing.expect_value(t, result.hit, physics.Query_Hit_State.Miss);
		}
		else
		{
			testing.expect_value(t, result.status, physics.Status.Ok);
			testing.expect_value(t, result.hit, physics.Query_Hit_State.Hit);
		}
	}
	testing.expect_value(t, state.errors, 0);
	// single-query admission also prevents callbacks from entering either batch
	_, status = physics.ray_cast_global_closest_with_context(&scene.query, queries[0].ray_data.segment, stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, state.errors, 0);
}

@(test)
global_spatial_batch_preserves_each_mobility_filter :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	shape: physics.Shape_Handle = add_shape(t, &scene, .Sphere);
	origin: physics.Global_Position = {1e9 + 0.125, -1e9, 1e9};
	_ = add_body(t, &scene, shape, origin);
	_ = add_body(t, &scene, shape, origin, .Kinematic);
	_ = add_static(t, &scene, shape, origin);
	stack: [128]i32;
	rays: [16]physics.Global_Ray_Hit;
	sweeps: [16]physics.Global_Sweep_Hit;
	overlaps: [16]physics.Overlap_Hit;
	volumes: [16]physics.Volume_Hit;
	scratch: physics.Global_Query_Scratch = {rays[:], sweeps[:], overlaps[:], volumes[:], stack[:]};
	for mobility in simulation.Body_Mobility
	{
		queries: [9]physics.Global_Query = batch_spatial_inputs(shape, origin);
		for &query in queries
		{
			switch query.kind
			{
			case .Ray_Any, .Ray_Closest, .Ray_All:
				query.ray_data.filter.include = {mobility};
			case .Sweep_Any, .Sweep_Closest, .Sweep_All:
				query.sweep_data.filter.include = {mobility};
			case .Overlap_Any, .Overlap_All:
				query.overlap_data.filter.include = {mobility};
			case .Volume_All:
				query.volume_data.filter.include = {mobility};
			}
		}
		results: [9]physics.Global_Query_Result;
		testing.expect_value(t, physics.query_batch_global_with_context(&scene.query, queries[:], results[:], scratch), physics.Status.Ok);
		for result in results
		{
			testing.expect_value(t, result.status, physics.Status.Ok);
			testing.expect_value(t, result.count, i32(1));
			testing.expect_value(t, result.hit, physics.Query_Hit_State.Hit);
		}
		testing.expect_value(t, simulation.collidable_reference_mobility(rays[1].collidable), mobility);
		testing.expect_value(t, simulation.collidable_reference_mobility(sweeps[1].collidable), mobility);
		testing.expect_value(t, simulation.collidable_reference_mobility(overlaps[1].collidable), mobility);
		testing.expect_value(t, simulation.collidable_reference_mobility(volumes[1].collidable), mobility);
		testing.expect_value(t, simulation.collidable_reference_mobility(results[1].ray_hit.collidable), mobility);
		testing.expect_value(t, simulation.collidable_reference_mobility(results[4].sweep_hit.collidable), mobility);
	}
}
