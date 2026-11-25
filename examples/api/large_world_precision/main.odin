package large_world_precision

import "core:fmt"
import physics "entasis:physics"

// the application owns the frame and shifts only between completed operations
main :: proc()
{
	world: physics.World;
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	description.capacity = {bodies=8, statics=4, inactive_body_sets=4, shapes_per_type=4,
		constraints=16, initial_constraints_per_type_batch=4, minimum_constraints_per_body=4,
		broad_phase_candidates=32, pairs=32, inactive_pairs=16, pending_pairs_per_worker=8};
	if physics.world_init(&world, description) != .Ok
	{
		panic("world initialization failed");
	}
	defer physics.world_destroy(&world);
	shape: physics.Shape_Handle;
	status: physics.Status;
	shape, status = physics.shape_add(&world, physics.sphere(0.5));
	if status != .Ok
	{
		panic("shape creation failed");
	}
	application: physics.Global_Position = {1e9 + 0.002, -1e9, 1e9};
	frame: physics.Origin_Frame;
	body: physics.Body_Handle;
	shift: physics.Vector3;
	when physics.PRECISION_MODE == .Double_Coordinates
	{
		body, status = physics.body_add_global(&world, physics.body_kinematic(shape, physics.pose()), application);
		shift = {1e9, -1e9, 1e9};
	}
	else
	{
		frame, status = physics.origin_frame_at({1e9, -1e9, 1e9});
		if status != .Ok
		{
			panic("frame creation failed");
		}
		local: physics.Vector3;
		local, status = physics.origin_frame_to_local(frame, application);
		if status != .Ok
		{
			panic("frame conversion failed");
		}
		body, status = physics.body_add(&world, physics.body_kinematic(shape, physics.pose(local)));
		shift = {128, 0, 0};
	}
	if status != .Ok
	{
		panic("body creation failed");
	}
	when physics.PRECISION_MODE == .Double_Coordinates
	{
		query: physics.Query_Context;
		if physics.query_context_init(&query, &world) != .Ok
		{
			panic("query context creation failed");
		}
		stack: [64]i32;
		hit: physics.Global_Ray_Hit;
		hit, status = physics.ray_cast_global_closest_with_context(&query,
			{start={application.x - 2, application.y, application.z},
			 end={application.x + 2, application.y, application.z}}, stack[:]);
		if status != .Ok || abs(hit.location.x - (application.x - 0.5)) > 0.001
		{
			panic("high-coordinate query changed local geometry");
		}
		references: [1]physics.Collidable_Reference = {hit.collidable};
		exported: [1]physics.Global_Pose;
		completed: int;
		completed, status = physics.world_export_global_poses(&world, references[:], exported[:]);
		if status != .Ok || completed != 1 || exported[0].position != application
		{
			panic("ordered high pose export changed the authored position");
		}
		if physics.query_context_destroy(&query) != .Ok
		{
			panic("query context release failed");
		}
	}
	if physics.world_shift_origin(&world, &frame, shift) != .Ok
	{
		panic("origin shift failed");
	}
	if physics.world_step(&world, 1.0 / 60) != .Ok
	{
		panic("world step failed");
	}
	position: physics.Global_Position;
	when physics.PRECISION_MODE == .Double_Coordinates
	{
		pose: physics.Global_Pose;
		pose, status = physics.body_get_global_pose(&world, body);
		position = {frame.origin.x + pose.position.x, frame.origin.y + pose.position.y, frame.origin.z + pose.position.z};
	}
	else
	{
		state: physics.Body_State;
		state, status = physics.body_get(&world, body);
		if status == .Ok
		{
			position, status = physics.origin_frame_to_global(frame, state.pose.position);
		}
	}
	if status != .Ok || abs(position.x - application.x) > 0.001 ||
		abs(position.y - application.y) > 0.001 || abs(position.z - application.z) > 0.001
	{
		panic("application position changed during maintenance");
	}
	fmt.printf("LARGE_WORLD_PRECISION_OK precision=%s application_position=%v origin=%v\n",
		physics.PRECISION_NAME, position, frame.origin);
}
