package simulation_threading_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"
import wide "entasis:internal/wide"
import "core:mem"
import "core:simd"
import "core:testing"
import simulation "entasis:internal/simulation"

Parallel_Callback_State :: struct
{
	overlap_calls:     [64]i32,
	integration_calls: [64]i32,
	payload_invalid:   [64]i32,
}

parallel_initialize :: proc "contextless" (
	user_context: rawptr, simulation_value: ^simulation.Simulation,
) -> simulation.Physics_Status
{
	_ = simulation_value;
	if user_context == nil
	{
		return .Invalid_Argument;
	}
	return .Ok;
}

parallel_prepare :: proc "contextless" (user_context: rawptr, dt: f32) -> simulation.Physics_Status
{
	if user_context == nil || dt <= 0
	{
		return .Invalid_Argument;
	}
	return .Ok;
}

parallel_integrate_velocity :: proc "contextless" (
	user_context: rawptr, body_indices: wide.I32x8,
	position: wide.Vector3_Wide, orientation: wide.Quaternion_Wide, inertia: simulation.Body_Inertia_Wide,
	integration_mask: wide.I32x8, worker_index: int, dt: wide.F32x8, velocity: ^simulation.Body_Velocity_Wide,
)
{
	_, _, _, _ = position, orientation, inertia, velocity;
	state := (^Parallel_Callback_State)(user_context);
	if worker_index < 0 || worker_index >= len(state.integration_calls)
	{
		return;
	}
	state.integration_calls[worker_index] += 1;
	for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
	{
		index := simd.extract(body_indices, lane);
		mask := simd.extract(integration_mask, lane);
		lane_dt := simd.extract(dt, lane);
		if (mask == 0 && index != -1) || (mask != 0 && (index < 0 || lane_dt <= 0))
		{
			state.payload_invalid[worker_index] += 1;
		}
	}
}

parallel_dispose :: proc "contextless" (user_context: rawptr)
{
	_ = user_context;
}

parallel_allow :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: simulation.Collidable_Reference, speculative_margin: ^f32,
) -> simulation.Collision_Testing_State
{
	_, _, _ = a, b, speculative_margin;
	state := (^Parallel_Callback_State)(user_context);
	if worker_index >= 0 && worker_index < len(state.overlap_calls)
	{
		state.overlap_calls[worker_index] += 1;
	}
	return .Allow;
}

parallel_allow_child :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: simulation.Collidable_Reference, child_a, child_b: int,
) -> simulation.Collision_Testing_State
{
	_, _, _, _, _, _ = user_context, worker_index, a, b, child_a, child_b;
	return .Allow;
}

parallel_configure :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: simulation.Collidable_Reference,
	manifold: ^simulation.Manifold_Result, material: ^simulation.Contact_Material_Properties,
) -> simulation.Collision_Testing_State
{
	_, _, _, _, _ = user_context, worker_index, a, b, manifold;
	material^ = {
		friction_coefficient=0.5,
		spring_settings={angular_frequency=30, twice_damping_ratio=2},
		maximum_recovery_velocity=2,
	};
	return .Allow;
}

parallel_configure_child :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: simulation.Collidable_Reference,
	child_a, child_b: int, manifold: ^simulation.Convex_Contact_Manifold,
) -> simulation.Collision_Testing_State
{
	_, _, _, _, _, _, _ = user_context, worker_index, a, b, child_a, child_b, manifold;
	return .Allow;
}

@(test)
repeated_parallel_timesteps_use_only_startup_storage :: proc(t: ^testing.T)
{
	worker_counts: [4]int = {1, 2, 3, 24};
	for worker_count in worker_counts
	{
		parallel_timesteps_startup_storage_case(t, worker_count);
	}
}

parallel_timesteps_startup_storage_case :: proc(t: ^testing.T, worker_count: int)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, worker_count, 65536), threading.Threading_Status.Ok);
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	memory_value, allocation_error := mem.alloc(size_of(simulation.Simulation), align_of(simulation.Simulation));
	if !testing.expect(t, allocation_error == nil && memory_value != nil)
	{
		return;
	}
	defer testing.expect_value(t, mem.free(memory_value), mem.Allocator_Error.None);
	simulation_value := (^simulation.Simulation)(memory_value);
	simulation_value^ = {};
	description := simulation.simulation_create_description_default(&pool);
	description.allocation_sizes = {
		bodies=32, statics=16, inactive_body_sets=8, shapes_per_type=8,
		constraints=128, constraint_batches=8, initial_constraints_per_type_batch=16,
		minimum_constraints_per_body=8, broad_phase_candidates=256, pairs=256,
		inactive_pairs=128, pending_pairs_per_worker=128, workers=i32(worker_count),
	};
	description.default_pose_context.gravity = {};
	callback_state: Parallel_Callback_State;
	description.narrow_callbacks = {
		initialize=parallel_initialize,
		allow=parallel_allow,
		allow_child=parallel_allow_child,
		configure=parallel_configure,
		configure_child=parallel_configure_child,
		dispose=parallel_dispose,
		user_context=&callback_state,
	};
	description.use_default_narrow = .Missing;
	description.pose_callbacks = {
		initialize=parallel_initialize,
		prepare_for_integration=parallel_prepare,
		integrate_velocity=parallel_integrate_velocity,
		dispose=parallel_dispose,
		angular_mode=.Nonconserving,
		allow_substeps_for_unconstrained=.Enabled,
		integrate_kinematic_velocity=.Disabled,
		user_context=&callback_state,
	};
	description.use_default_pose = .Missing;
	if !testing.expect_value(t, simulation.simulation_create(simulation_value, &description).status, simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.simulation_destroy(simulation_value);
	sphere := simulation.Sphere{radius=0.25};
	shape, shape_status := simulation.shape_registry_add(&simulation_value.shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	handles: [24]simulation.Body_Handle;
	for index in 0 ..< len(handles)
	{
		body_description := simulation.Body_Description{
			pose={orientation=math.quaternion_identity(), position={f32(index / 2) * 2, f32(index & 1) * 0.3, 0}},
			local_inertia={inverse_inertia_tensor={1, 0, 1, 0, 0, 1}, inverse_mass=1},
			collidable={shape=shape, maximum_speculative_margin=0.1},
			activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=255},
		};
		status: simulation.Physics_Status;
		handles[index], status = simulation.simulation_add_body(simulation_value, &body_description);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
	}
	constraint_bodies := [4]simulation.Body_Handle{handles[0], {}, {}, {}};
	linear_motor := simulation.One_Body_Linear_Motor{settings={maximum_force=10, damping=1}};
	for index in 0 ..< 16
	{
		constraint_bodies[0] = handles[index];
		_, status := simulation.simulation_add_constraint(simulation_value, &constraint_bodies, &linear_motor);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
	}
	sleeper_description := simulation.Body_Description{
		pose={orientation=math.quaternion_identity(), position={-1, 50, 0}},
		local_inertia={inverse_inertia_tensor={1, 0, 1, 0, 0, 1}, inverse_mass=1},
		collidable={shape=shape, maximum_speculative_margin=0.1},
		activity={sleep_threshold=1, minimum_timestep_count_under_threshold=1},
	};
	sleeper_a, sleeper_a_status := simulation.simulation_add_body(simulation_value, &sleeper_description);
	testing.expect_value(t, sleeper_a_status, simulation.Physics_Status.Ok);
	sleeper_description.pose.position = {1, 50, 0};
	sleeper_b, sleeper_b_status := simulation.simulation_add_body(simulation_value, &sleeper_description);
	testing.expect_value(t, sleeper_b_status, simulation.Physics_Status.Ok);
	sleeper_handles := [4]simulation.Body_Handle{sleeper_a, sleeper_b, {}, {}};
	sleeper_constraint := simulation.Ball_Socket{
		local_offset_a={1, 0, 0}, local_offset_b={-1, 0, 0},
		spring_settings={angular_frequency=10, twice_damping_ratio=2},
	};
	for _ in 0 ..< 2
	{
		_, sleeper_constraint_status := simulation.simulation_add_constraint(
			simulation_value, &sleeper_handles, &sleeper_constraint,
		);
		testing.expect_value(t, sleeper_constraint_status, simulation.Physics_Status.Ok);
	}
	intruder_description := simulation.Body_Description{
		pose={orientation=math.quaternion_identity(), position={-1, 60, 0}},
		local_inertia={inverse_inertia_tensor={1, 0, 1, 0, 0, 1}, inverse_mass=1},
		collidable={shape=shape, maximum_speculative_margin=0.1},
		activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=255},
	};
	intruder, intruder_status := simulation.simulation_add_body(simulation_value, &intruder_description);
	testing.expect_value(t, intruder_status, simulation.Physics_Status.Ok);
	batch := &simulation_value.solver.active_set.batches.memory[0];
	type_batch := &batch.type_batches.memory[batch.type_id_to_batch_index[simulation.ONE_BODY_LINEAR_MOTOR_TYPE_ID]];
	testing.expect_value(t, type_batch.count, i32(16));
	main_blocks := 0;
	worker_blocks := 0;
	general_allocations := u64(0);
	boundary := threading.thread_dispatcher_boundary(&dispatcher);
	simulation_value.sleeper.tested_fraction_per_frame = 1;
	simulation_value.sleeper.target_slept_fraction = 1;
	simulation_value.sleeper.target_traversed_fraction = 1;
	// this fixture verifies allocation-free dispatch after startup checks.
	// the contact cache can otherwise grow when the intruder creates contacts.
	// reserve its existing constraint budget: at most one block per constraint,
	// thirteen coefficient vectors plus one alignment vector per block
	testing.expect_value(t, simulation.physics_ensure_buffer_capacity(
		&pool, &simulation_value.solver.contact_coefficient_offsets,
		int(description.allocation_sizes.constraints), 0,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.physics_ensure_buffer_capacity(
		&pool, &simulation_value.solver.contact_coefficients,
		int(description.allocation_sizes.constraints) * 14, 0,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.simulation_timestep(simulation_value, 1.0 / 120.0, boundary), simulation.Physics_Status.Ok);
	for step_index in 0 ..< 16
	{
		testing.expect_value(
			t,
			simulation.simulation_timestep(simulation_value, 1.0 / 120.0, boundary),
			simulation.Physics_Status.Ok
		);
		if step_index == 0
		{
			main_blocks = pool_block_count(&pool);
			worker_blocks = worker_pool_block_count(&dispatcher);
			general_allocations = dispatcher.general_allocator_call_count;
		}
		else
		{
			testing.expect_value(t, pool_block_count(&pool), main_blocks);
			testing.expect_value(t, worker_pool_block_count(&dispatcher), worker_blocks);
			testing.expect_value(t, dispatcher.general_allocator_call_count, general_allocations);
		}
		if step_index == 0
		{
			location, resolve_status := simulation.bodies_resolve(&simulation_value.bodies, sleeper_a);
			testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
			testing.expect(t, location.set_index > 0);
			intruder_description.pose.position = {-1, 50, 0};
			testing.expect_value(
				t, simulation.simulation_apply_body_description(simulation_value, intruder, &intruder_description),
				simulation.Physics_Status.Ok,
			);
		}
		else if step_index == 1
		{
			location, resolve_status := simulation.bodies_resolve(&simulation_value.bodies, sleeper_a);
			testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
			testing.expect_value(t, location.set_index, i32(simulation.BODIES_ACTIVE_SET_INDEX));
			intruder_description.pose.position = {-1, 60, 0};
			testing.expect_value(
				t, simulation.simulation_apply_body_description(simulation_value, intruder, &intruder_description),
				simulation.Physics_Status.Ok,
			);
			for sleeper in sleeper_handles[:2]
			{
				reset_description, reset_status := simulation.bodies_get_description(&simulation_value.bodies, sleeper);
				testing.expect_value(t, reset_status, simulation.Physics_Status.Ok);
				reset_description.velocity = {};
				testing.expect_value(
					t, simulation.simulation_apply_body_description(simulation_value, sleeper, &reset_description),
					simulation.Physics_Status.Ok,
				);
			}
		}
		else if step_index == 3
		{
			location, resolve_status := simulation.bodies_resolve(&simulation_value.bodies, sleeper_a);
			testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
			testing.expect(t, location.set_index > 0);
		}
	}
	integration_call_count: i32;
	overlap_call_count: i32;
	for worker_index in 0 ..< worker_count
	{
		overlap_call_count += callback_state.overlap_calls[worker_index];
		testing.expect_value(t, callback_state.payload_invalid[worker_index], i32(0));
		integration_call_count += callback_state.integration_calls[worker_index];
	}
	testing.expect(t, integration_call_count > 0);
	testing.expect(t, overlap_call_count > 0);
	for worker_index in worker_count ..< len(callback_state.overlap_calls)
	{
		testing.expect_value(t, callback_state.overlap_calls[worker_index], i32(0));
		testing.expect_value(t, callback_state.integration_calls[worker_index], i32(0));
		testing.expect_value(t, callback_state.payload_invalid[worker_index], i32(0));
	}
}
