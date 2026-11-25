package narrowphase_integration_tests

import math "entasis:math"
import memory "entasis:memory"

import "core:testing"
import "core:mem"
import simulation "entasis:internal/simulation"

@(test)
hull_direct_route_preserves_contacts_and_custom_task_guards :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	test_pool_prepare(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	simulation_value := new(simulation.Simulation);
	defer mem.free(simulation_value);
	description := test_simulation_description(&pool, simulation.narrow_phase_default_callbacks());
	description.use_default_narrow = .Present;
	created := simulation.simulation_create(simulation_value, &description);
	testing.expect_value(t, created.status, simulation.Physics_Status.Ok);
	if created.status != .Ok
	{
		return;
	}
	defer simulation.simulation_destroy(simulation_value);
	narrow := &simulation_value.narrow_phase;
	testing.expect_value(t, simulation.narrow_phase_bind_default_stored_completion(narrow, {
		friction_coefficient=1,
		spring_settings=simulation.spring_settings_create(30, 1),
		maximum_recovery_velocity=2,
	}), simulation.Physics_Status.Ok);
	points := [8]math.Vector3{
		{-0.4, -0.5, -0.5}, {0.5, -0.5, -0.5}, {-0.5, 0.45, -0.5}, {0.5, 0.5, -0.5},
		{-0.5, -0.5, 0.5}, {0.5, -0.5, 0.4}, {-0.5, 0.5, 0.5}, {0.5, 0.5, 0.5},
	};
	hull: simulation.Convex_Hull;
	center: math.Vector3;
	testing.expect_value(t, simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], 8, &pool), simulation.Physics_Status.Ok);
	shape, shape_status := simulation.shape_registry_add(&simulation_value.shapes, simulation.CONVEX_HULL_TYPE_ID, &hull);
	testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	body := test_body_description(shape, {0, 0.9, 0});
	body.activity.sleep_threshold = -1;
	_, body_status := simulation.simulation_add_body(simulation_value, &body);
	testing.expect_value(t, body_status, simulation.Physics_Status.Ok);
	_, static_status := simulation.simulation_add_static(simulation_value, &simulation.Static_Description{
		pose={orientation=math.quaternion_identity()}, shape=shape,
	});
	testing.expect_value(t, static_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.narrow_phase_collision_route_state(narrow, 1), simulation.Narrow_Phase_Collision_Route.Hull_Direct);
	testing.expect_value(t, narrow.pair_cache.mapping.count, 1);
	for _ in 0 ..< 8
	{
		testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0), simulation.Physics_Status.Ok);
	}
	route_index := simulation.collision_task_matrix_index(simulation.CONVEX_HULL_TYPE_ID, simulation.CONVEX_HULL_TYPE_ID);
	task_id := simulation_value.collision_tasks.routes[route_index].task_id;
	task := &simulation_value.collision_tasks.tasks[task_id];
	original_into := task.convex_wide_test_into;
	task.convex_wide_test_into = nil;
	testing.expect_value(t, simulation.narrow_phase_collision_route_state(narrow, 1), simulation.Narrow_Phase_Collision_Route.Predecessor);
	task.convex_wide_test_into = original_into;
	testing.expect_value(t, simulation.narrow_phase_collision_route_state(narrow, 1), simulation.Narrow_Phase_Collision_Route.Hull_Direct);
	narrow.stored_completion_state = .Missing;
	testing.expect_value(t, simulation.narrow_phase_collision_route_state(narrow, 1), simulation.Narrow_Phase_Collision_Route.Predecessor);
	narrow.stored_completion_state = .Present;
	box := simulation.Box{0.5, 0.5, 0.5};
	box_shape, box_status := simulation.shape_registry_add(&simulation_value.shapes, simulation.BOX_TYPE_ID, &box);
	testing.expect_value(t, box_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.narrow_phase_collision_route_state(narrow, 1), simulation.Narrow_Phase_Collision_Route.Predecessor);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.shape_registry_remove(&simulation_value.shapes, box_shape), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.narrow_phase_collision_route_state(narrow, 1), simulation.Narrow_Phase_Collision_Route.Hull_Direct);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0), simulation.Physics_Status.Ok);
}
