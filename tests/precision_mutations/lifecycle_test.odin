package precision_mutations_tests

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
precision_property_mutation_survives_growth_compaction_rebase_and_handle_reuse :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene, 4);
	bodies: [65]physics.Body_Handle;
	statics: [65]physics.Static_Handle;
	positions: [65]physics.Global_Position;
	for index in 0 ..< len(bodies)
	{
		positions[index] = {1e9 + f64(index) * 4 + 0.001953125, -1e9 + 0.125, 1e9};
		bodies[index] = add_body(t, &scene, positions[index], scene.sphere);
		statics[index] = add_static(t, &scene, positions[index]);
	}
	// removing the first dense slot compacts a different handle into it
	testing.expect_value(t, physics.body_remove(&scene.world, bodies[0]), physics.Status.Ok);
	testing.expect_value(t, physics.static_remove(&scene.world, statics[0], .None), physics.Status.Ok);
	for index in 1 ..< len(bodies)
	{
		if index % 2 == 0
		{
			sleep_body(t, &scene, bodies[index]);
		}
		testing.expect_value(t, physics.body_set_activity(&scene.world, bodies[index], physics.body_activity(-1, 255)), physics.Status.Ok);
		testing.expect_value(t, physics.static_set_shape(&scene.world, statics[index], scene.box, .None), physics.Status.Ok);
		expect_body_position(t, &scene, bodies[index], positions[index]);
		expect_static_position(t, &scene, statics[index], positions[index]);
	}
	reused_position: physics.Global_Position = {1e9 + 1024.001953125, -1e9 + 0.375, 1e9};
	reused_body: physics.Body_Handle = add_body(t, &scene, reused_position, scene.box);
	reused_static: physics.Static_Handle = add_static(t, &scene, reused_position);
	testing.expect_value(t, reused_body, bodies[0]);
	testing.expect_value(t, reused_static, statics[0]);
	testing.expect_value(t, simulation.simulation_translate_origin(scene.simulation, {1e9, -1e9, 1e9}), simulation.Physics_Status.Ok);
	for index in 1 ..< len(bodies)
	{
		positions[index] = {positions[index].x - 1e9, positions[index].y + 1e9, positions[index].z - 1e9};
		testing.expect_value(t, physics.body_set_inertia(&scene.world, bodies[index], body_description(scene.box).local_inertia), physics.Status.Ok);
		testing.expect_value(t, physics.static_set_continuity(&scene.world, statics[index], {mode=.Passive}, .None), physics.Status.Ok);
		expect_body_position(t, &scene, bodies[index], positions[index]);
		expect_static_position(t, &scene, statics[index], positions[index]);
	}
	reused_position = {reused_position.x - 1e9, reused_position.y + 1e9, reused_position.z - 1e9};
	testing.expect_value(t, physics.body_set_shape(&scene.world, reused_body, scene.sphere), physics.Status.Ok);
	testing.expect_value(t, physics.static_set_shape(&scene.world, reused_static, scene.box, .None), physics.Status.Ok);
	expect_body_position(t, &scene, reused_body, reused_position);
	expect_static_position(t, &scene, reused_static, reused_position);
	scene_dispose(t, &scene);
}

@(test)
precision_mutation_lifetime_and_busy_world_rejection :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	position: physics.Global_Position = {1e9 + 0.125, -1e9, 1e9};
	body: physics.Body_Handle = add_body(t, &scene, position, scene.sphere);
	fixed: physics.Static_Handle = add_static(t, &scene, position);
	testing.expect_value(t, physics.world_enable_body_control(&scene.world), physics.Status.Ok);
	scene.simulation.state = .Stepping;
	testing.expect(t, physics.body_set_global_pose(&scene.world, body, {{}, {w=1}}) != .Ok);
	testing.expect(t, physics.static_set_global_pose(&scene.world, fixed, {{}, {w=1}}) != .Ok);
	testing.expect(t, physics.body_set_velocity(&scene.world, body, {}) != .Ok);
	testing.expect(t, physics.static_set_continuity(&scene.world, fixed, {}, .None) != .Ok);
	testing.expect(t, physics.body_add_force_at_global_position(&scene.world, body, {1, 0, 0}, position) != .Ok);
	scene.simulation.state = .Ready;
	expect_body_position(t, &scene, body, position);
	expect_static_position(t, &scene, fixed, position);
	testing.expect_value(t, physics.body_remove(&scene.world, body), physics.Status.Ok);
	testing.expect_value(t, physics.static_remove(&scene.world, fixed, .None), physics.Status.Ok);
	testing.expect(t, physics.body_set_global_pose(&scene.world, body, {position, {w=1}}) != .Ok);
	testing.expect(t, physics.static_set_global_pose(&scene.world, fixed, {position, {w=1}}) != .Ok);
	scene_dispose(t, &scene);
	testing.expect_value(t, physics.body_apply_global(&scene.world, body, body_description({}), position), physics.Status.Disposed);
	testing.expect_value(t, physics.static_apply_global(&scene.world, fixed, physics.static_body({}, physics.pose()), position), physics.Status.Disposed);
	_, status := physics.body_get_global_kinematic_target(&scene.world, body);
	testing.expect_value(t, status, physics.Status.Disposed);
}
