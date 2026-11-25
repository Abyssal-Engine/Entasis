package precision_broadphase_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"

import core_math "core:math"
import "core:mem"
import "core:testing"
import simulation "entasis:internal/simulation"

@(test)
precision_tree_insertion_and_refit_use_authoritative_centers :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	offsets: [5]f64 = {0, 10000, 1000000, 1000000000, -1000000000};
	bodies: [50]simulation.Body_Handle;
	statics: [50]simulation.Static_Handle;
	for offset, group in offsets
	{
		for shape, index in scene.shapes
		{
			position: simulation.Global_Position = {offset + 32.001953125, -offset - 16.00390625, offset + f64(index) / 512};
			bodies[group * 10 + index] = add_body(t, &scene, shape, position);
			statics[group * 10 + index] = add_static(t, &scene, shape, position);
			local: simulation.Shape_Bounds = local_bounds(t, &scene, shape, math.quaternion_identity());
			expect_enclosure(t, body_bounds(t, &scene, bodies[group * 10 + index]), position, math.Bounding_Box{min=local.min, max=local.max});
			expect_enclosure(t, static_bounds(t, &scene, statics[group * 10 + index]), position, math.Bounding_Box{min=local.min, max=local.max});
		}
	}
	for frame in 0 ..< 4
	{
		for body, index in bodies
		{
			position: simulation.Global_Position;
			position, _ = simulation.bodies_get_global_position(&scene.simulation.bodies, body);
			position.x += f64(frame + 1) / 512;
			position.y -= f64(frame + 1) / 256;
			testing.expect_value(t, simulation.bodies_set_global_position(&scene.simulation.bodies, body, position), simulation.Physics_Status.Ok);
			testing.expect_value(t, simulation.statics_set_global_position(&scene.simulation.statics, statics[index], position), simulation.Physics_Status.Ok);
		}
		testing.expect_value(t, simulation.broad_phase_update(&scene.simulation.broad_phase), simulation.Physics_Status.Ok);
		for body, index in bodies
		{
			expect_body_geometry(t, &scene, body);
			position: simulation.Global_Position;
			position, _ = simulation.statics_get_global_position(&scene.simulation.statics, statics[index]);
			local: simulation.Shape_Bounds = local_bounds(t, &scene, scene.shapes[index % 10], math.quaternion_identity());
			expect_enclosure(t, static_bounds(t, &scene, statics[index]), position, math.Bounding_Box{min=local.min, max=local.max});
		}
	}
}

@(test)
precision_description_replacement_and_finite_tree_admission :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	position: simulation.Global_Position = {1e9 + 32.001953125, -1e9 - 0.001953125, 1e9};
	body: simulation.Body_Handle = add_body(t, &scene, scene.shapes[0], position);
	static: simulation.Static_Handle = add_static(t, &scene, scene.shapes[0], position);
	testing.expect_value(t, simulation.simulation_set_static_shape_without_awakening_bodies(scene.simulation, static, scene.shapes[2]), simulation.Physics_Status.Ok);
	actual_position: simulation.Global_Position;
	actual_position, _ = simulation.statics_get_global_position(&scene.simulation.statics, static);
	testing.expect_value(t, actual_position, position);
	local: simulation.Shape_Bounds = local_bounds(t, &scene, scene.shapes[2], math.quaternion_identity());
	expect_enclosure(t, static_bounds(t, &scene, static), position, math.Bounding_Box{min=local.min, max=local.max});

	body_before: simulation.Body_Description;
	body_before, _ = simulation.bodies_get_description(&scene.simulation.bodies, body);
	body_leaf_before: simulation.Global_Bounds = body_bounds(t, &scene, body);
	body_bad: simulation.Body_Description = body_before;
	body_bad.pose.position.x = core_math.F32_MAX;
	testing.expect_value(t, simulation.simulation_apply_body_description(scene.simulation, body, &body_bad), simulation.Physics_Status.Invalid_Argument);
	actual_position, _ = simulation.bodies_get_global_position(&scene.simulation.bodies, body);
	testing.expect_value(t, actual_position, position);
	testing.expect_value(t, body_bounds(t, &scene, body), body_leaf_before);

	static_before: simulation.Static_Description;
	static_before, _ = simulation.statics_get_description(&scene.simulation.statics, static);
	static_leaf_before: simulation.Global_Bounds = static_bounds(t, &scene, static);
	static_bad: simulation.Static_Description = static_before;
	static_bad.pose.position.x = core_math.F32_MAX;
	testing.expect_value(t, simulation.simulation_apply_static_description_without_awakening_bodies(scene.simulation, static, &static_bad), simulation.Physics_Status.Invalid_Argument);
	actual_position, _ = simulation.statics_get_global_position(&scene.simulation.statics, static);
	testing.expect_value(t, actual_position, position);
	testing.expect_value(t, static_bounds(t, &scene, static), static_leaf_before);

	body_count: int = scene.simulation.bodies.sets.memory[0].count;
	static_count: int = scene.simulation.statics.count;
	status: simulation.Physics_Status;
	_, status = simulation.simulation_add_body(scene.simulation, &body_bad);
	testing.expect_value(t, status, simulation.Physics_Status.Invalid_Argument);
	_, status = simulation.simulation_add_static_without_awakening_bodies(scene.simulation, &static_bad);
	testing.expect_value(t, status, simulation.Physics_Status.Invalid_Argument);
	testing.expect_value(t, scene.simulation.bodies.sets.memory[0].count, body_count);
	testing.expect_value(t, scene.simulation.statics.count, static_count);
	testing.expect_value(t, scene.simulation.broad_phase.active_tree.leaf_count, 1);
	testing.expect_value(t, scene.simulation.broad_phase.static_tree.leaf_count, 1);

	body_next: simulation.Body_Description = body_before;
	body_next.pose.position = {1e9, -1e9, 1e9};
	body_next.collidable.shape = scene.shapes[6];
	testing.expect_value(t, simulation.simulation_apply_body_description(scene.simulation, body, &body_next), simulation.Physics_Status.Ok);
	expect_body_geometry(t, &scene, body);
	actual_position, _ = simulation.bodies_get_global_position(&scene.simulation.bodies, body);
	testing.expect_value(t, actual_position, simulation.Global_Position{1e9, -1e9, 1e9});
	body_next.collidable.shape = {};
	testing.expect_value(t, simulation.simulation_apply_body_description(scene.simulation, body, &body_next), simulation.Physics_Status.Ok);
	testing.expect_value(t, scene.simulation.broad_phase.active_tree.leaf_count, 0);
	body_next.collidable.shape = scene.shapes[2];
	testing.expect_value(t, simulation.simulation_apply_body_description(scene.simulation, body, &body_next), simulation.Physics_Status.Ok);
	expect_body_geometry(t, &scene, body);
}

@(test)
precision_sleep_wake_compaction_and_membership_preserve_bounds :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, 4, 65536), threading.Threading_Status.Ok);
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
	handles: [19]simulation.Body_Handle;
	for index in 0 ..< len(handles)
	{
		handles[index] = add_body(t, &scene, scene.shapes[index % 10], {1e9 + f64(index) / 64, -1e9 - 32.001953125, 1e9});
	}
	for index in 0 ..< 10
	{
		before: simulation.Global_Bounds = body_bounds(t, &scene, handles[index]);
		sleep_body(t, &scene, handles[index], boundary);
		testing.expect_value(t, body_bounds(t, &scene, handles[index]), before);
		expect_body_geometry(t, &scene, handles[index]);
	}
	testing.expect_value(t, simulation.bodies_ensure_capacity(&scene.simulation.bodies, 512, 256, 4), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.broad_phase_update(&scene.simulation.broad_phase, boundary), simulation.Physics_Status.Ok);
	for index in 0 ..< 10
	{
		expect_body_geometry(t, &scene, handles[index]);
		testing.expect_value(t, simulation.island_awakener_awaken_body(&scene.simulation.awakener, handles[index], boundary), simulation.Physics_Status.Ok);
		expect_body_geometry(t, &scene, handles[index]);
	}
	testing.expect_value(t, simulation.simulation_remove_body(scene.simulation, handles[5]), simulation.Physics_Status.Ok);
	for handle, index in handles
	{
		if index != 5
		{
			expect_body_geometry(t, &scene, handle);
		}
	}
	reused: simulation.Body_Handle = add_body(t, &scene, scene.shapes[2], {-1e9 - 32.001953125, 1e9 + 0.001953125, -1e9});
	testing.expect_value(t, reused, handles[5]);
	expect_body_geometry(t, &scene, reused);
}

@(test)
precision_origin_shift_keeps_predicted_envelopes_and_rejects_overflow :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	position: simulation.Global_Position = {1e9 + 32.001953125, -1e9 - 16.00390625, 1e9 + 0.001953125};
	handles: [10]simulation.Body_Handle;
	before: [10]simulation.Global_Bounds;
	for shape, index in scene.shapes
	{
		handles[index] = add_body(t, &scene, shape, position);
		scene.simulation.bodies.sets.memory[0].dynamics_state.memory[index].motion.velocity.linear = {8, -4, 2};
		scene.simulation.bodies.sets.memory[0].collidables.memory[index].continuity.mode = .Passive;
	}
	static: simulation.Static_Handle = add_static(t, &scene, scene.shapes[6], position);
	testing.expect_value(t, simulation.broad_phase_predict_bounds(&scene.simulation.broad_phase, 0.125), simulation.Physics_Status.Ok);
	for handle, index in handles
	{
		before[index] = body_bounds(t, &scene, handle);
	}
	delta: math.Vector3 = {1e9, -1e9, 1e9};
	testing.expect_value(t, simulation.simulation_translate_origin(scene.simulation, delta), simulation.Physics_Status.Ok);
	for handle, index in handles
	{
		actual: simulation.Global_Bounds = body_bounds(t, &scene, handle);
		expect_enclosure(t, actual, {-f64(delta.x), -f64(delta.y), -f64(delta.z)}, before[index]);
		expect_body_geometry(t, &scene, handle);
	}
	shifted: simulation.Global_Position = {position.x - f64(delta.x), position.y - f64(delta.y), position.z - f64(delta.z)};
	local: simulation.Shape_Bounds = local_bounds(t, &scene, scene.shapes[6], math.quaternion_identity());
	expect_enclosure(t, static_bounds(t, &scene, static), shifted, math.Bounding_Box{min=local.min, max=local.max});
	testing.expect_value(t, simulation.broad_phase_update_bounds(&scene.simulation.broad_phase), simulation.Physics_Status.Ok);
	for handle in handles
	{
		expect_body_geometry(t, &scene, handle);
	}
	// at +F32_MAX the center remains representable, but any positive extent
	// leaves the finite tree domain. reject before publishing high positions
	before_body: simulation.Global_Bounds = body_bounds(t, &scene, handles[0]);
	before_static: simulation.Global_Bounds = static_bounds(t, &scene, static);
	testing.expect_value(t, simulation.simulation_translate_origin(scene.simulation, {-core_math.F32_MAX, 0, 0}), simulation.Physics_Status.Invalid_Argument);
	actual_position: simulation.Global_Position;
	actual_position, _ = simulation.bodies_get_global_position(&scene.simulation.bodies, handles[0]);
	testing.expect_value(t, actual_position, shifted);
	testing.expect_value(t, body_bounds(t, &scene, handles[0]), before_body);
	testing.expect_value(t, static_bounds(t, &scene, static), before_static);
}

pair_index :: proc "contextless" (pairs: []simulation.Broad_Phase_Pair, a, b: simulation.Collidable_Reference) -> int
{
	for pair, index in pairs
	{
		if (pair.a == a && pair.b == b) || (pair.a == b && pair.b == a)
		{
			return index;
		}
	}
	return -1;
}

@(test)
precision_actual_broadphase_pairs_enclose_double_geometry :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	handles: [32]simulation.Body_Handle;
	statics: [16]simulation.Static_Handle;
	positions: [48]simulation.Global_Position;
	references: [48]simulation.Collidable_Reference;
	for index in 0 ..< len(positions)
	{
		// dyadic integer-grid geometry gives an independent overlap oracle
		position: simulation.Global_Position = {1e9 + f64(index / 2) / 2 + f64(index % 2) / 32, -1e9 + 0.001953125, 1e9};
		positions[index] = position;
		if index < len(handles)
		{
			handles[index] = add_body(t, &scene, scene.shapes[2], position);
			references[index], _ = simulation.collidable_reference_body(.Dynamic, handles[index]);
		}
		else
		{
			position.x -= 8;
			positions[index] = position;
			statics[index - len(handles)] = add_static(t, &scene, scene.shapes[2], position);
			references[index], _ = simulation.collidable_reference_static(statics[index - len(handles)]);
		}
	}
	pair_memory: [2048]simulation.Broad_Phase_Pair;
	output: memory.Buffer(simulation.Broad_Phase_Pair) = {memory=&pair_memory[0], length=len(pair_memory)};
	for _ in 0 ..< 4
	{
		testing.expect_value(t, simulation.broad_phase_update(&scene.simulation.broad_phase), simulation.Physics_Status.Ok);
		count: int;
		status: simulation.Physics_Status;
		count, status = simulation.broad_phase_find_pairs(&scene.simulation.broad_phase, output);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		required: int;
		for a in 0 ..< len(handles)
		{
			for b in a + 1 ..< len(positions)
			{
				if abs(positions[a].x - positions[b].x) <= 0.125 &&
					abs(positions[a].y - positions[b].y) <= 0.25 && abs(positions[a].z - positions[b].z) <= 0.5
				{
					required += 1;
					testing.expect(t, pair_index(pair_memory[:count], references[a], references[b]) >= 0);
				}
			}
		}
		testing.expect(t, required > 0);
		testing.expect(t, count >= required);
	}
}

@(test)
precision_static_removal_and_shape_change_awaken_high_position_islands :: proc(t: ^testing.T)
{
	for mode in 0 ..< 3
	{
		scene: Scene;
		scene_initialize(t, &scene);
		position: simulation.Global_Position = {1e9 + 32.001953125, -1e9 - 16.00390625, 1e9};
		body: simulation.Body_Handle = add_body(t, &scene, scene.shapes[2], position);
		static: simulation.Static_Handle = add_static(t, &scene, scene.shapes[6], position);
		if mode == 2
		{
			testing.expect_value(t, simulation.trigger_system_enable(scene.simulation,
				{pair_capacity=16, candidates_per_worker=32, child_capacity=64},
				mem.tracking_allocator(&scene.tracker), .Legacy), simulation.Physics_Status.Ok);
			testing.expect_value(t, simulation.mixed_colliders_initialize(scene.simulation.triggers, {instance_capacity=4, part_capacity=8}), simulation.Physics_Status.Ok);
			// keep one actual solid child, with the other excluded as a trigger
			reference: simulation.Collidable_Reference;
			reference, _ = simulation.collidable_reference_static(static);
			status: simulation.Physics_Status;
			_, status = simulation.mixed_colliders_part_set(scene.simulation.triggers.mixed, reference, 0, {role=.Trigger});
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
		}
		sleep_body(t, &scene, body);
		testing.expect_value(t, scene.simulation.bodies.sets.memory[0].count, 0);
		if mode == 0
		{
			testing.expect_value(t, simulation.simulation_remove_static(scene.simulation, static), simulation.Physics_Status.Ok);
		}
		else
		{
			testing.expect_value(t, simulation.simulation_set_static_shape(scene.simulation, static, scene.shapes[2]), simulation.Physics_Status.Ok);
			actual_position: simulation.Global_Position;
			actual_position, _ = simulation.statics_get_global_position(&scene.simulation.statics, static);
			testing.expect_value(t, actual_position, position);
		}
		testing.expect_value(t, scene.simulation.bodies.sets.memory[0].count, 1);
		expect_body_geometry(t, &scene, body);
		scene_dispose(t, &scene);
	}
}
