package main

import "core:fmt"
import physics "entasis:physics"

main :: proc()
{
	frame: physics.Origin_Frame;
	status: physics.Status;
	frame, status = physics.origin_frame_at({1e9, -1e9, 5e8});
	if status != .Ok
	{
		panic("precision operation");
	}
	application: physics.Global_Position = {1e9 + 0.002, -1e9 + 2, 5e8};
	local: physics.Vector3;
	local, status = physics.origin_frame_to_local(frame, application);
	if status != .Ok
	{
		panic("precision operation");
	}
	world: physics.World;
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	description.threading.worker_count = 1;
	status = physics.world_init(&world, description);
	if status != .Ok
	{
		panic("world initialization");
	}
	defer physics.world_destroy(&world);
	shape: physics.Shape_Handle;
	shape, status = physics.shape_add(&world, physics.sphere(0.5));
	if status != .Ok
	{
		panic("precision operation");
	}
	body: physics.Body_Handle;
	body, status = physics.body_add(&world, physics.body_kinematic(shape, physics.pose(local), {}, physics.body_activity(-1, 255)));
	if status != .Ok
	{
		panic("precision operation");
	}
	query: physics.Query_Context;
	status = physics.query_context_init(&query, &world);
	if status != .Ok
	{
		panic("query initialization");
	}
	defer physics.query_context_destroy(&query);
	status = physics.world_shift_origin(&world, &frame, {256, 0, 0});
	if status != .Ok
	{
		panic("origin shift");
	}
	state: physics.Body_State;
	state, status = physics.body_get(&world, body);
	if status != .Ok
	{
		panic("precision operation");
	}
	global: physics.Global_Position;
	global, status = physics.origin_frame_to_global(frame, state.pose.position);
	if status != .Ok
	{
		panic("precision operation");
	}
	hit: physics.Ray_Hit;
	hit, status = physics.ray_cast_closest_with_context(&query, physics.ray({state.pose.position.x - 2, state.pose.position.y, state.pose.position.z}, {1, 0, 0}, 4));
	if status != .Ok
	{
		panic("precision operation");
	}
	handle: physics.Body_Handle;
	handle, status = physics.collidable_body_handle(hit.collidable);
	if status != .Ok
	{
		panic("precision operation");
	}
	fmt.printf("ORIGIN_PRECISION_VALUES x=%.9f y=%.9f origin=%.9f handle=%d\n", global.x, global.y, frame.origin.x, handle.value);
	fmt.println("ORIGIN_PRECISION_OK");
}
