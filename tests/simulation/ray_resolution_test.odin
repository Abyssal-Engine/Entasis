package simulation_tests

import math "entasis:math"
import memory "entasis:memory"

import "core:testing"
import simulation "entasis:internal/simulation"

resolution_reference_ray :: proc "contextless" (
	simulation_value: ^simulation.Simulation, ray: simulation.Tree_Ray,
	collector: ^simulation.Ray_Query_Collector, pool: ^memory.Buffer_Pool,
) -> simulation.Physics_Status
{
	shapes := simulation.simulation_shape_registry(simulation_value);
	active_context, static_context: simulation.Simulation_Query_Target_Context;
	maximum_t, status := simulation.query_ray_resolved(
		shapes, &simulation_value.broad_phase.active_tree,
		simulation.simulation_query_resolver(&active_context, simulation_value, simulation_value.broad_phase.active_leaves),
		ray, collector, pool,
	);
	if status != .Ok
	{
		return status;
	}
	bounded := ray;
	bounded.maximum_t = maximum_t;
	_, status = simulation.query_ray_resolved(
		shapes, &simulation_value.broad_phase.static_tree,
		simulation.simulation_query_resolver(&static_context, simulation_value, simulation_value.broad_phase.static_leaves),
		bounded, collector, pool,
	);
	return status;
}

resolution_filter_even :: proc "contextless" (
	user_context: rawptr, target_id: i32,
) -> simulation.Query_Filter_Result
{
	_ = user_context;
	if target_id & 1 != 0
	{
		return .Reject;
	}
	return .Allow;
}

resolution_clip_ray :: proc "contextless" (
	user_context: rawptr, ray: simulation.Tree_Ray,
	hit: ^simulation.Ray_Query_Hit, maximum_t: ^f32,
) -> simulation.Physics_Status
{
	_, _ = user_context, ray;
	maximum_t^ = min(maximum_t^, hit.t);
	return .Ok;
}

@(test)
simulation_direct_ray_resolution_matches_generic_after_sleep_and_handle_reuse :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer free_simulation(t, simulation_value);
	description := small_description(&pool);
	description.default_pose_context.gravity = {};
	testing.expect_value(t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok);
	defer simulation.simulation_destroy(simulation_value);
	simulation_value.sleeper.tested_fraction_per_frame = 1;
	simulation_value.sleeper.target_slept_fraction = 1;
	simulation_value.sleeper.target_traversed_fraction = 1;
	sphere := simulation.Sphere{0.5};
	box := simulation.Box{0.7, 0.5, 0.6};
	capsule := simulation.Capsule{0.4, 0.3};
	cylinder := simulation.Cylinder{0.5, 0.6};
	indices: [4]simulation.Typed_Index;
	statuses: [4]simulation.Physics_Status;
	indices[0], statuses[0] = simulation.shape_registry_add(&simulation_value.shapes, simulation.SPHERE_TYPE_ID, &sphere);
	indices[1], statuses[1] = simulation.shape_registry_add(&simulation_value.shapes, simulation.BOX_TYPE_ID, &box);
	indices[2], statuses[2] = simulation.shape_registry_add(&simulation_value.shapes, simulation.CAPSULE_TYPE_ID, &capsule);
	indices[3], statuses[3] = simulation.shape_registry_add(&simulation_value.shapes, simulation.CYLINDER_TYPE_ID, &cylinder);
	for status in statuses
	{
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
	}
	bodies: [12]simulation.Body_Handle;
	statics: [12]simulation.Static_Handle;
	poses: [12]simulation.Rigid_Pose;
	for index in 0 ..< len(poses)
	{
		poses[index] = {
			position={f32(index % 4) * 3, f32(index / 4) * 3, 0},
			orientation=math.quaternion_from_axis_angle({0.36, 0.48, 0.8}, 0.17 * f32(index)),
		};
		if index % 3 == 0
		{
			static_description := simulation.Static_Description{pose=poses[index], shape=indices[index % 4]};
			status: simulation.Physics_Status;
			statics[index], status = simulation.simulation_add_static(simulation_value, &static_description);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
		}
		else
		{
			body := dynamic_body(indices[index % 4]);
			body.pose = poses[index];
			body.velocity = {};
			body.activity.sleep_threshold = -1;
			if index % 3 == 2
			{
				body.local_inertia = {};
			}
			if index == 1
			{
				body.activity = {sleep_threshold=1, minimum_timestep_count_under_threshold=1};
			}
			status: simulation.Physics_Status;
			bodies[index], status = simulation.simulation_add_body(simulation_value, &body);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
		}
	}
	directions := [6]math.Vector3{
		{1, 0.37, 0.21}, {-0.81, 0.46, -0.35}, {0.42, -0.73, 0.54},
		{-0.58, -0.31, 0.75}, {1, 0, 0}, {0, 0, 1},
	};
	for phase in 0 ..< 3
	{
		for pose in poses
		{
			for direction in directions
			{
				ray := simulation.Tree_Ray{
					origin=math.vector3_subtract(pose.position, math.vector3_scale(direction, 4)),
					direction=direction, maximum_t=30,
				};
				for mode in 0 ..< 4
				{
					actual_hits, reference_hits: [16]simulation.Ray_Query_Hit;
					actual := simulation.Ray_Query_Collector{hits={memory=&actual_hits[0], length=16, id=-1}, mode=.All};
					if mode == 0
					{
						actual.mode = .Earliest;
					}
					else if mode == 2
					{
						actual.callbacks.hit = resolution_clip_ray;
					}
					else if mode == 3
					{
						actual.callbacks.filter.allow_target = resolution_filter_even;
					}
					reference := actual;
					reference.hits.memory = &reference_hits[0];
					actual_status := simulation.simulation_ray_query(simulation_value, ray, &actual, &pool);
					reference_status := resolution_reference_ray(simulation_value, ray, &reference, &pool);
					testing.expect_value(t, actual_status, reference_status);
					testing.expect_value(t, actual_status, simulation.Physics_Status.Ok);
					testing.expect_value(t, actual.count, reference.count);
					for index in 0 ..< min(actual.count, reference.count)
					{
						testing.expect_value(t, actual_hits[index], reference_hits[index]);
					}
				}
			}
		}
		if phase == 0
		{
			for _ in 0 ..< 3
			{
				testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0), simulation.Physics_Status.Ok);
			}
			location, status := simulation.bodies_resolve(&simulation_value.bodies, bodies[1]);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			testing.expect(t, location.set_index > 0);
		}
		else if phase == 1
		{
			testing.expect_value(t, simulation.simulation_remove_body(simulation_value, bodies[5]), simulation.Physics_Status.Ok);
			body := dynamic_body(indices[2]);
			body.pose = poses[5];
			body.velocity = {};
			_, status := simulation.simulation_add_body(simulation_value, &body);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			testing.expect_value(t, simulation.simulation_remove_static_without_awakening_bodies(simulation_value, statics[0]), simulation.Physics_Status.Ok);
			static_description := simulation.Static_Description{shape=indices[3], pose=poses[0]};
			_, status = simulation.simulation_add_static(simulation_value, &static_description);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
		}
	}
}
