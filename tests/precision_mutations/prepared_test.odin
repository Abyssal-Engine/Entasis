package precision_mutations_tests

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
precision_prepared_mutations_control_and_trigger_recovery_allocate_nothing :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene, 32, 4);
	position: physics.Global_Position = {1e9 + 0.125, -1e9 + 0.25, 1e9};
	body: physics.Body_Handle = add_body(t, &scene, position, scene.sphere);
	fixed: physics.Static_Handle = add_static(t, &scene, position);
	kinematic: physics.Body_Handle;
	kinematic, _ = physics.body_add_global(&scene.world, physics.body_kinematic({}, physics.pose(), {}, physics.body_activity(-1, 255)), position);
	testing.expect_value(t, physics.world_enable_body_control(&scene.world), physics.Status.Ok);
	testing.expect_value(t, physics.world_enable_triggers(&scene.world, {pair_capacity=32, candidates_per_worker=64, child_capacity=128}), physics.Status.Ok);
	reference: physics.Collidable_Reference;
	reference, _ = simulation.collidable_reference_static(fixed);
	testing.expect_value(t, physics.trigger_set(&scene.world, reference, {stay=.Enabled}), physics.Status.Ok);
	allocations, bytes: i64;
	for iteration in 0 ..< 1028
	{
		if iteration == 4
		{
			allocations = scene.tracker.total_allocation_count;
			bytes = scene.tracker.current_memory_allocated;
		}
		updated: physics.Global_Position = {position.x + f64(iteration % 2) * 0.001953125, position.y, position.z};
		testing.expect_value(t, physics.body_set_global_pose(&scene.world, body, {updated, {w=1}}), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_velocity(&scene.world, body, {}), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_shape(&scene.world, body, scene.box if iteration % 2 == 0 else scene.sphere), physics.Status.Ok);
		testing.expect_value(t, physics.static_set_global_pose(&scene.world, fixed, {position, {w=1}}, .None), physics.Status.Ok);
		testing.expect_value(t, physics.static_set_continuity(&scene.world, fixed, {}, .None), physics.Status.Ok);
		testing.expect_value(t, physics.body_add_force_at_global_position(&scene.world, body, {1, 0, 0}, {updated.x, updated.y + 0.001953125, updated.z}), physics.Status.Ok);
		testing.expect_value(t, physics.body_clear_inputs(&scene.world, body), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_global_kinematic_target(&scene.world, kinematic, {updated, {w=1}}), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&scene.world, 0.125), physics.Status.Ok);
		expect_body_position(t, &scene, body, updated);
		expect_body_position(t, &scene, kinematic, updated);
		// an output-capacity error must preserve the event for a later drain
		count, required: int;
		status: physics.Status;
		count, required, status = physics.trigger_events_drain(&scene.world, nil);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, count, 0);
		testing.expect_value(t, required, 1);
		expect_trigger_event(t, &scene, 1, .Enter if iteration == 0 else .Stay);
	}
	testing.expect_value(t, scene.tracker.total_allocation_count, allocations);
	testing.expect_value(t, scene.tracker.current_memory_allocated, bytes);
	scene_dispose(t, &scene);
}
