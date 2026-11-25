package public_api_tests

import math "entasis:math"

import "core:testing"
import "base:runtime"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Origin_Bounds_Execution :: enum u8
{
	Setup,
	Shift,
}

Origin_Bounds_State :: struct
{
	// existing contextual callbacks receive this leading sphere state
	sphere: Contextual_Shape_State,
	world: ^physics.World,
	frame: ^physics.Origin_Frame,
	query: ^physics.Query_Context,
	execution: Origin_Bounds_Execution,
	calls: int,
	fail_at: int,
	nested_shift: physics.Status,
	nested_stage: physics.Status,
	nested_query: physics.Status,
}

origin_shift_bounds_callback :: proc "contextless" (
	user_context, shape: rawptr, orientation: ^math.Quaternion,
	access: physics.Shape_Access, result: ^simulation.Shape_Bounds,
) -> physics.Status
{
	state: ^Origin_Bounds_State = (^Origin_Bounds_State)(user_context);
	if state.execution == .Shift
	{
		context = runtime.default_context();
		state.calls += 1;
		state.nested_shift = physics.world_shift_origin(state.world, state.frame, {1, 0, 0});
		state.nested_stage = physics.world_stage_predict_bounds(state.world, 1.0 / 60.0);
		_, state.nested_query = physics.ray_cast_closest_with_context(state.query, physics.ray({}, {1, 0, 0}, 100));
		if state.calls == state.fail_at
		{
			return .Capacity_Missing;
		}
	}
	return contextual_shape_bounds_test(&state.sphere, shape, orientation, access, result);
}

@(test)
origin_shift_custom_bounds_are_preflighted_once :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	frame: physics.Origin_Frame = {origin={x=1e9}};
	query: physics.Query_Context;
	if !testing.expect_value(t, physics.query_context_init(&query, &world), physics.Status.Ok)
	{
		return;
	}
	defer physics.query_context_destroy(&query);
	state: Origin_Bounds_State = {
		sphere={scale=1}, world=&world, frame=&frame, query=&query,
	};
	registration: physics.Contextual_Custom_Shape_Registration = contextual_sphere_registration(&state.sphere);
	registration.user_context = &state;
	registration.bounds = origin_shift_bounds_callback;
	type_id: physics.Shape_Type_ID;
	status: physics.Status;
	type_id, status = physics.custom_shape_register_contextual(&world, registration);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	shape: physics.Shape_Handle;
	shape, status = physics.custom_shape_add(&world, type_id, &Custom_Sphere{1});
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	handles: [2]physics.Body_Handle;
	for &handle, index in handles
	{
		handle, status = physics.body_add(&world, physics.body_kinematic(shape, physics.pose({f32(index) * 4, 3, 0})));
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
	}
	poses: [2]physics.Body_State;
	bounds: [2]physics.Bounding_Box;
	for handle, index in handles
	{
		poses[index], status = physics.body_get(&world, handle);
		testing.expect_value(t, status, physics.Status.Ok);
		bounds[index], status = physics.body_bounds(&world, handle);
		testing.expect_value(t, status, physics.Status.Ok);
	}
	view: physics.Active_Body_View;
	view, status = physics.active_body_view(&world);
	testing.expect_value(t, status, physics.Status.Ok);
	original_frame: physics.Origin_Frame = frame;
	state.execution = .Shift;
	state.fail_at = 2;
	testing.expect_value(t, physics.world_shift_origin(&world, &frame, {256, 0, 0}), physics.Status.Capacity_Missing);
	testing.expect_value(t, state.calls, 2);
	testing.expect_value(t, state.nested_shift, physics.Status.Invalid_Argument);
	testing.expect_value(t, state.nested_stage, physics.Status.Invalid_Argument);
	testing.expect_value(t, state.nested_query, physics.Status.Invalid_Argument);
	testing.expect_value(t, frame, original_frame);
	testing.expect(t, physics.body_view_valid(&world, view));
	for handle, index in handles
	{
		actual_pose: physics.Body_State;
		actual_pose, status = physics.body_get(&world, handle);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, actual_pose, poses[index]);
		actual_bounds: physics.Bounding_Box;
		actual_bounds, status = physics.body_bounds(&world, handle);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, actual_bounds, bounds[index]);
	}
	state.calls = 0;
	testing.expect_value(t, physics.world_shift_origin(&world, &frame, {}), physics.Status.Ok);
	testing.expect_value(t, state.calls, 0);
	testing.expect_value(t, frame, original_frame);
	testing.expect(t, physics.body_view_valid(&world, view));
	state.fail_at = 0;
	testing.expect_value(t, physics.world_shift_origin(&world, &frame, {256, 0, 0}), physics.Status.Ok);
	testing.expect_value(t, state.calls, 2);
	testing.expect_value(t, frame.origin.x, original_frame.origin.x + 256);
	testing.expect(t, !physics.body_view_valid(&world, view));
	for handle, index in handles
	{
		actual_pose: physics.Body_State;
		actual_pose, status = physics.body_get(&world, handle);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, actual_pose.pose.position.x, poses[index].pose.position.x - 256);
	}
}
