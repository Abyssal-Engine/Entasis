package precision_queries_tests

import math "entasis:math"
import memory "entasis:memory"

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Callback_Mode :: enum u8
{
	Normal,
	Fail,
}
Custom_State :: struct
{
	query: ^physics.Query_Context,
	calls, errors: int,
	mode: Callback_Mode,
}
Custom_Sphere :: struct
{
	radius: f32,
	state: ^Custom_State,
}

custom_bounds :: proc "contextless" (shape: rawptr, orientation: math.Quaternion, _registry: ^simulation.Shape_Registry) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	return simulation.sphere_bounds({(^Custom_Sphere)(shape).radius}, orientation), .Ok;
}
custom_inertia :: proc "contextless" (shape: rawptr, _registry: ^simulation.Shape_Registry, mass: f32) -> (simulation.Body_Inertia, simulation.Physics_Status)
{
	return simulation.sphere_inertia({(^Custom_Sphere)(shape).radius}, mass);
}
custom_support :: proc "contextless" (shape: rawptr, direction: math.Vector3, _registry: ^simulation.Shape_Registry) -> (math.Vector3, simulation.Physics_Status)
{
	return simulation.sphere_support({(^Custom_Sphere)(shape).radius}, direction);
}
custom_ray :: proc "contextless" (shape: rawptr, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray, _registry: ^simulation.Shape_Registry) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	value: ^Custom_Sphere = (^Custom_Sphere)(shape);
	state: ^Custom_State = value.state;
	state.calls += 1;
	if pose.position != {} || math.vector3_length(ray.origin) > 2 || ray.maximum_t > 2
	{
		state.errors += 1;
	}
	// the callback is read-only. a nested execution of its own context must
	// be rejected before touching any caller-owned traversal/result storage
	stack: [128]i32;
	_, status := physics.ray_cast_global_any_with_context(state.query, {start={-1, 0, 0}, end={1, 0, 0}}, stack[:]);
	if status != .Invalid_Argument
	{
		state.errors += 1;
	}
	if state.mode == .Fail
	{
		return {}, .Invalid_Description;
	}
	return simulation.sphere_ray_test({value.radius}, pose, ray);
}

@(test)
global_custom_local_frame_reentrancy_and_errors :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	state: Custom_State = {query=&scene.query};
	registration: physics.Custom_Shape_Registration = physics.custom_shape_registration(
		Custom_Sphere, .Convex, custom_bounds, custom_inertia, custom_ray, custom_support);
	type_id: physics.Shape_Type_ID;
	status: physics.Status;
	type_id, status = physics.custom_shape_register(&scene.world, registration);
	testing.expect_value(t, status, physics.Status.Ok);
	value: Custom_Sphere = {radius=0.5, state=&state};
	shape: simulation.Typed_Index;
	shape, status = physics.custom_shape_add(&scene.world, type_id, &value);
	testing.expect_value(t, status, physics.Status.Ok);
	_ = add_static(t, &scene, shape, {1e9 + 0.125, 0, 0});
	segment: simulation.World_Precision_Segment = {start={-1e9, 0, 0}, end={2e9, 0, 0}};
	stack: [128]i32;
	hit: physics.Global_Ray_Hit;
	hit, status = physics.ray_cast_global_closest_with_context(&scene.query, segment, stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, hit.location.x, 1e9 - 0.375);
	testing.expect_value(t, state.calls, 1);
	testing.expect_value(t, state.errors, 0);
	state.mode = .Fail;
	hit, status = physics.ray_cast_global_closest_with_context(&scene.query, segment, stack[:]);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, hit.child_index, i32(-1));
	testing.expect_value(t, hit.location, physics.Global_Position{});
	state.mode = .Normal;
	_, status = physics.ray_cast_global_closest_with_context(&scene.query, segment, stack[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, state.errors, 0);
}

Filter_State :: struct
{
	targets, children: int,
	rejected: i32,
	accepted_child: i32,
}
allow_target :: proc "contextless" (user: rawptr, target: i32) -> simulation.Query_Filter_Result
{
	state: ^Filter_State = (^Filter_State)(user);
	state.targets += 1;
	return .Reject if target == state.rejected else .Allow;
}
allow_child :: proc "contextless" (user: rawptr, _target, child: i32) -> simulation.Query_Filter_Result
{
	state: ^Filter_State = (^Filter_State)(user);
	state.children += 1;
	return .Allow if child == state.accepted_child else .Reject;
}

@(test)
global_query_filters_preserve_mobility_and_child_identity :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	shape: simulation.Typed_Index = add_shape(t, &scene, .Box);
	_ = add_body(t, &scene, shape, {1e9 - 4, 0, 0});
	_ = add_body(t, &scene, shape, {1e9, 0, 0}, .Kinematic);
	_ = add_static(t, &scene, shape, {1e9 + 4, 0, 0});
	segment: simulation.World_Precision_Segment = {start={1e9 - 8, 0, 0}, end={1e9 + 8, 0, 0}};
	stack: [128]i32;
	hits: [16]physics.Global_Ray_Hit;
	for mobility in simulation.Body_Mobility
	{
		count, status := physics.ray_cast_global_all_with_context(&scene.query, segment, hits[:], stack[:], {include={mobility}});
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, 1);
		testing.expect_value(t, simulation.collidable_reference_mobility(hits[0].collidable), mobility);
	}
	compound: simulation.Typed_Index = add_shape(t, &scene, .Big_Compound);
	handle: simulation.Static_Handle = add_static(t, &scene, compound, {1e9, 4, 0});
	segment = {start={1e9 - 4, 4, 0}, end={1e9 + 4, 4, 0}};
	low_hits: [16]simulation.Global_Ray_Query_Hit;
	state: Filter_State = {rejected=-1, accepted_child=1};
	count, status := simulation.simulation_global_ray_query(scene.simulation, segment, .All, low_hits[:], stack[:], &scene.pool,
		{allow_target=allow_target, allow_child=allow_child}, &state);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, count, 1);
	testing.expect_value(t, low_hits[0].child_index, i32(1));
	testing.expect(t, state.children >= 2);
	ref, _ := simulation.collidable_reference_create(.Static, int(handle.value));
	state = {rejected=i32(ref.packed), accepted_child=1};
	count, status = simulation.simulation_global_ray_query(scene.simulation, segment, .All, low_hits[:], stack[:], &scene.pool,
		{allow_target=allow_target, allow_child=allow_child}, &state);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, count, 0);
	// rejecting the parent must prevent traversal of all its children
	testing.expect_value(t, state.children, 0);
}

// the explicit streaming byte occupies padding so collectors retain their
// storage size and callback offset
Original_Ray_Collector :: struct
{
	hits: memory.Buffer(simulation.Ray_Query_Hit),
	count: int,
	mode: simulation.Query_Collection_Mode,
	callbacks: simulation.Ray_Query_Callbacks,
}
#assert(size_of(Original_Ray_Collector) == size_of(simulation.Ray_Query_Collector));
#assert(offset_of(Original_Ray_Collector, callbacks) == offset_of(simulation.Ray_Query_Collector, callbacks));

stream_report :: proc "contextless" (user: rawptr, _ray: simulation.Tree_Ray, _hit: ^simulation.Ray_Query_Hit, maximum_t: ^f32) -> simulation.Physics_Status
{
	(^int)(user)^ += 1;
	maximum_t^ = min(maximum_t^, 1);
	return .Ok;
}

@(test)
global_stream_delivery_is_explicit_and_preserves_stored_contract :: proc(t: ^testing.T)
{
	calls: int;
	collector: simulation.Ray_Query_Collector = {mode=.All, callbacks={hit=stream_report, user_context=&calls}};
	maximum: f32 = 2;
	testing.expect_value(t, simulation.ray_query_collector_report(&collector, {}, {}, &maximum), simulation.Physics_Status.Invalid_Argument);
	testing.expect_value(t, calls, 0);
	testing.expect_value(t, maximum, f32(2));
	collector.delivery = .Callback;
	testing.expect_value(t, simulation.ray_query_collector_report(&collector, {}, {}, &maximum), simulation.Physics_Status.Ok);
	testing.expect_value(t, calls, 1);
	testing.expect_value(t, maximum, f32(1));
	storage: simulation.Ray_Query_Hit;
	testing.expect_value(t, simulation.ray_query_collector_initialize(&collector, {memory=&storage, length=1, id=-1}, .All,
		{hit=stream_report, user_context=&calls}), simulation.Physics_Status.Ok);
	testing.expect_value(t, collector.delivery, simulation.Ray_Query_Delivery.Stored);
	testing.expect_value(t, simulation.ray_query_collector_report(&collector, {}, {t=0.5}, &maximum), simulation.Physics_Status.Ok);
	testing.expect_value(t, collector.count, 1);
	testing.expect_value(t, storage.t, f32(0.5));
	testing.expect_value(t, simulation.ray_query_collector_report(&collector, {}, {t=0.25}, &maximum), simulation.Physics_Status.Capacity_Missing);
	testing.expect_value(t, calls, 2);
	testing.expect_value(t, storage.t, f32(0.5));
}
