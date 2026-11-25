package simulation_threading_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"
import wide "entasis:internal/wide"
import "core:simd"
import "core:sync"
import "core:testing"
import simulation "entasis:internal/simulation"

Prediction_Callback_Record :: struct
{
	visits: [10][81]u32,
	invalid_payload: [10]u32,
	invalid_worker: i32,
	body_count: int,
	worker_count: int,
}

prediction_test_integrate_velocity :: proc "contextless" (
	user_context: rawptr, body_indices: wide.I32x8,
	position: wide.Vector3_Wide, orientation: wide.Quaternion_Wide, inertia: simulation.Body_Inertia_Wide,
	integration_mask: wide.I32x8, worker_index: int, dt: wide.F32x8, velocity: ^simulation.Body_Velocity_Wide,
)
{
	_, _, _, _ = position, orientation, inertia, dt;
	record: ^Prediction_Callback_Record = (^Prediction_Callback_Record)(user_context);
	if worker_index < 0 || worker_index >= record.worker_count
	{
		sync.atomic_add_explicit(&record.invalid_worker, i32(1), .Relaxed);
		return;
	}
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		index: int = int(simd.extract(body_indices, lane));
		if simd.extract(integration_mask, lane) == 0
		{
			if index != -1
			{
				record.invalid_payload[worker_index] += 1;
			}
			continue;
		}
		if index < 0 || index >= record.body_count
		{
			record.invalid_payload[worker_index] += 1;
			continue;
		}
		record.visits[worker_index][index] += 1;
		linear: math.Vector3 = wide.vector3_wide_read_slot(velocity.linear, lane);
		wide.vector3_wide_write_slot(&velocity.linear, lane, {linear.x + 2, linear.y - 1, linear.z + 0.5});
	}
}

prediction_compare_serial_and_parallel :: proc(
	t: ^testing.T, pool: ^memory.Buffer_Pool, simulation_value: ^simulation.Simulation,
	dispatcher_three, dispatcher_ten: ^threading.Thread_Dispatcher, count: int,
)
{
	original_callbacks: simulation.Pose_Integrator_Callbacks = simulation_value.integrator.callbacks;
	defer
	{
		simulation_value.integrator.callbacks.integrate_velocity = original_callbacks.integrate_velocity;
		simulation_value.integrator.callbacks.user_context = original_callbacks.user_context;
	}
	record: Prediction_Callback_Record;
	simulation_value.integrator.callbacks.integrate_velocity = prediction_test_integrate_velocity;
	simulation_value.integrator.callbacks.user_context = &record;
	reference: [81]simulation.Tree_Bounds;
	reference_margins: [81]f32;
	main_blocks: int = pool_block_count(pool);
	worker_blocks: int = worker_pool_block_count(dispatcher_three) + worker_pool_block_count(dispatcher_ten);
	general_allocations: u64 = dispatcher_three.general_allocator_call_count + dispatcher_ten.general_allocator_call_count;
	for iteration in 0 ..< 3
	{
		selected: ^threading.Thread_Dispatcher_Boundary;
		workers: int = 1;
		if iteration == 1
		{
			selected = threading.thread_dispatcher_boundary(dispatcher_three);
			workers = 3;
		}
		else if iteration == 2
		{
			selected = threading.thread_dispatcher_boundary(dispatcher_ten);
			workers = 10;
		}
		record = {body_count=count, worker_count=workers};
		testing.expect_value(t, simulation.broad_phase_predict_bounds(
			&simulation_value.broad_phase, 0.125, &simulation_value.integrator, selected,
		), simulation.Physics_Status.Ok);
		active: ^simulation.Body_Set = &simulation_value.bodies.sets.memory[0];
		for index in 0 ..< count
		{
			visits: u32;
			for worker_index in 0 ..< workers
			{
				visits += record.visits[worker_index][index];
			}
			testing.expect_value(t, visits, u32(1));
			testing.expect_value(t, active.dynamics_state.memory[index].motion.velocity, simulation.Body_Velocity{linear={8 + f32(index) * 0.125, -4, 2}});
			collidable: ^simulation.Collidable = &active.collidables.memory[index];
			if iteration == 0
			{
				reference_margins[index] = collidable.speculative_margin;
			}
			else
			{
				testing.expect_value(t, collidable.speculative_margin, reference_margins[index]);
			}
			if index % 13 == 0
			{
				continue;
			}
			leaf: simulation.Tree_Leaf = simulation_value.broad_phase.active_tree.leaves.memory[collidable.broad_phase_index];
			child: ^simulation.Tree_Node_Child = simulation.tree_child(
				&simulation_value.broad_phase.active_tree.nodes.memory[simulation.tree_leaf_node_index(leaf)], simulation.tree_leaf_child_index(leaf),
			);
			bounds: simulation.Tree_Bounds = {min=child.min, max=child.max};
			if iteration == 0
			{
				reference[index] = bounds;
			}
			else
			{
				testing.expect_value(t, bounds, reference[index]);
			}
		}
		testing.expect_value(t, record.invalid_payload, [10]u32{});
		testing.expect_value(t, record.invalid_worker, i32(0));
		testing.expect_value(t, pool_block_count(pool), main_blocks);
		testing.expect_value(t, worker_pool_block_count(dispatcher_three) + worker_pool_block_count(dispatcher_ten), worker_blocks);
		testing.expect_value(t, dispatcher_three.general_allocator_call_count + dispatcher_ten.general_allocator_call_count, general_allocations);
	}
}

@(test)
parallel_prediction_matches_serial_with_holes_callbacks_and_uneven_ranges :: proc(t: ^testing.T)
{
	dispatcher_three, dispatcher_ten: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher_three, 3), threading.Threading_Status.Ok);
	defer threading.thread_dispatcher_shutdown(&dispatcher_three);
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher_ten, 10), threading.Threading_Status.Ok);
	defer threading.thread_dispatcher_shutdown(&dispatcher_ten);
	counts: [17]int = {0, 1, 7, 8, 9, 15, 16, 17, 25, 26, 27, 28, 29, 30, 31, 32, 81};
	for count in counts
	{
		pool: memory.Buffer_Pool;
		prepare_pool(t, &pool);
		storage: memory.Buffer(simulation.Simulation);
		memory_status: memory.Memory_Status;
		storage, memory_status = memory.buffer_pool_take_at_least(&pool, simulation.Simulation, 1);
		testing.expect_value(t, memory_status, memory.Memory_Status.Ok);
		simulation_value: ^simulation.Simulation = &storage.memory[0];
		simulation_value^ = {};
		description: simulation.Simulation_Create_Description = simulation.simulation_create_description_default(&pool);
		description.allocation_sizes = {
			bodies=81, statics=1, inactive_body_sets=1, shapes_per_type=2,
			constraints=128, constraint_batches=8, initial_constraints_per_type_batch=16,
			minimum_constraints_per_body=4, broad_phase_candidates=256, pairs=256,
			inactive_pairs=1, pending_pairs_per_worker=32, workers=10,
		};
		description.default_pose_context = {};
		testing.expect_value(t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok);
		sphere: simulation.Sphere = {0.25};
		box: simulation.Box = {0.25, 0.5, 0.75};
		shapes: [2]simulation.Typed_Index;
		status: simulation.Physics_Status;
		shapes[0], status = simulation.shape_registry_add(&simulation_value.shapes, simulation.SPHERE_TYPE_ID, &sphere);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		shapes[1], status = simulation.shape_registry_add(&simulation_value.shapes, simulation.BOX_TYPE_ID, &box);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		for index in 0 ..< count
		{
			body: simulation.Body_Description = {
				pose={position={f32(index) * 2, -f32(index), f32(index) * 0.5}, orientation={0.5, 0.5, 0.5, 0.5}},
				velocity={linear={8 + f32(index) * 0.125, -4, 2}},
				local_inertia={inverse_inertia_tensor={1, 0, 1, 0, 0, 1}, inverse_mass=1},
				collidable={shape=shapes[index % 2], minimum_speculative_margin=0.0625, maximum_speculative_margin=0.0625},
				activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=255},
			};
			if index % 13 == 0
			{
				body.collidable.shape = {};
			}
			if index & 1 != 0
			{
				body.pose.orientation = {0, 0, 1, 0};
			}
			_, status = simulation.simulation_add_body(simulation_value, &body);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
		}
		prediction_compare_serial_and_parallel(t, &pool, simulation_value, &dispatcher_three, &dispatcher_ten, count);
		testing.expect_value(t, simulation.simulation_destroy(simulation_value), simulation.Physics_Status.Ok);
		testing.expect_value(t, memory.buffer_pool_return(&pool, &storage), memory.Memory_Status.Ok);
		testing.expect_value(t, memory.buffer_pool_dispose(&pool), memory.Memory_Status.Ok);
	}
}
