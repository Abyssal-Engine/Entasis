package main

import "core:fmt"
import physics "entasis:physics"

main :: proc()
{
	world: physics.World;
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	description.threading.worker_count = 1;
	if physics.world_init(&world, description) != .Ok
	{
		panic("world initialization");
	}
	defer physics.world_destroy(&world);
	shape: physics.Shape_Handle;
	status: physics.Status;
	shape, status = physics.shape_add(&world, physics.sphere(0.5));
	if status != .Ok
	{
		panic("precision operation");
	}
	positions: [2]physics.Global_Position = {{1e9 + 0.002, 3, 0}, {1e9 + 0.004, 3, 0}};
	bodies: [2]physics.Body_Handle;
	for index in 0 ..< len(bodies)
	{
		bodies[index], status = physics.body_add_global(&world, physics.body_kinematic(shape, physics.pose(), {}, physics.body_activity(-1, 255)), positions[index]);
		if status != .Ok
		{
			panic("precision operation");
		}
	}
	first: physics.Global_Pose;
	second: physics.Global_Pose;
	first, status = physics.body_get_global_pose(&world, bodies[0]);
	if status != .Ok
	{
		panic("precision operation");
	}
	second, status = physics.body_get_global_pose(&world, bodies[1]);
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
	stack: [128]i32;
	hit: physics.Global_Ray_Hit;
	hit, status = physics.ray_cast_global_closest_with_context(&query, {{positions[0].x - 2, 3, 0}, {positions[0].x + 2, 3, 0}}, stack[:]);
	if status != .Ok
	{
		panic("precision operation");
	}
	distance: physics.Global_Shape_Distance_Result;
	distance, status = physics.shape_distance_global_with_context(&query, shape, {position=positions[0], orientation={w=1}},
		shape, {position={positions[0].x + 2.002, 3, 0}, orientation={w=1}});
	if status != .Ok
	{
		panic("precision operation");
	}
	fmt.printf("GLOBAL_PRECISION_VALUES body=%.9f gap=%.9f hit=%.9f a=%.9f b=%.9f distance=%.9f\n", first.position.x, second.position.x - first.position.x,
		hit.location.x, distance.geometry.point_a.x, distance.geometry.point_b.x, f64(distance.geometry.distance));
	fmt.println("GLOBAL_PRECISION_OK");
}
