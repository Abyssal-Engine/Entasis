package public_api_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

small_world_description :: proc() -> physics.World_Description
{
	description := physics.world_description_default();
	description.capacity = {
		bodies=4,
		statics=4,
		inactive_body_sets=2,
		shapes_per_type=2,
		constraints=16,
		initial_constraints_per_type_batch=4,
		minimum_constraints_per_body=4,
		broad_phase_candidates=16,
		pairs=16,
		collision_child_pairs=0,
		inactive_pairs=8,
		pending_pairs_per_worker=8,
	};
	description.solve = {
		velocity_iterations=4,
		substeps=1,
		fallback_batch_threshold=8,
	};
	return description;
}

lifecycle_body_description :: proc() -> physics.Body_Description
{
	return {
		pose={orientation=math.quaternion_identity(), position={0, 1, 0}},
		local_inertia={inverse_inertia_tensor={xx=1, yy=1, zz=1}, inverse_mass=1},
		activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=255},
	};
}

@(test)
world_defaults_map_to_qualified_low_level_defaults :: proc(t: ^testing.T)
{
	description := physics.world_description_default();
	low_capacity := simulation.simulation_allocation_sizes_default();
	low_solve := simulation.solve_description_default();
	testing.expect_value(t, description.gravity, physics.Vector3{0, -9.81, 0});
	testing.expect_value(t, description.damping, physics.Damping{linear=0.01, angular=0.01});
	testing.expect_value(t, description.capacity.bodies, low_capacity.bodies);
	testing.expect_value(t, description.capacity.statics, low_capacity.statics);
	testing.expect_value(t, description.capacity.constraints, low_capacity.constraints);
	testing.expect_value(t, description.capacity.pairs, low_capacity.pairs);
	testing.expect_value(t, low_solve.velocity_iteration_count, i32(1));
	testing.expect_value(t, low_solve.substep_count, i32(4));
	testing.expect_value(t, physics.solve_description_substeps(2).velocity_iterations, i32(1));
	testing.expect_value(t, description.solve.velocity_iterations, low_solve.velocity_iteration_count);
	testing.expect_value(t, description.solve.substeps, low_solve.substep_count);
	testing.expect_value(t, description.solve.fallback_batch_threshold, low_solve.fallback_batch_threshold);
	testing.expect_value(t, description.threading.worker_count, i32(1));
	testing.expect_value(t, description.threading.external_dispatcher, (^physics.Dispatcher)(nil));
	testing.expect(t, description.allocator.procedure != nil);
}

@(test)
owned_world_can_clear_grow_destroy_and_reinitialize :: proc(t: ^testing.T)
{
	world: physics.World;
	for iteration in 0 ..< 2
	{
		description := small_world_description();
		description.gravity = {0, -10, 0};
		description.damping = {linear=0.02, angular=0.03};
		status := physics.world_init(&world, description);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		first_body, body_status := physics.body_add(&world, lifecycle_body_description());
		testing.expect_value(t, body_status, physics.Status.Ok);
		testing.expect(t, physics.body_handle_is_valid(first_body));
		grown := description.capacity;
		grown.bodies = 32;
		grown.statics = 16;
		grown.constraints = 64;
		grown.pairs = 64;
		grown.broad_phase_candidates = 64;
		grown.collision_child_pairs = 0;
		testing.expect_value(t, physics.world_ensure_capacity(&world, grown), physics.Status.Ok);
		for _ in 0 ..< 20
		{
			_, add_status := physics.body_add(&world, lifecycle_body_description());
			testing.expect_value(t, add_status, physics.Status.Ok);
		}
		testing.expect_value(t, physics.world_clear(&world), physics.Status.Ok);
		after_clear, after_clear_status := physics.body_add(&world, lifecycle_body_description());
		testing.expect_value(t, after_clear_status, physics.Status.Ok);
		testing.expect_value(t, after_clear, first_body);
		testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok);
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Disposed);
		_ = iteration;
	}
}

@(test)
external_pool_and_dispatcher_remain_caller_owned :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(
		t, memory.buffer_pool_initialize(&pool, 4096, 4), memory.Memory_Status.Ok,
	)
	{
		return;
	}
	dispatcher_owner: threading.Thread_Dispatcher;
	if !testing.expect_value(
		t, threading.thread_dispatcher_initialize(&dispatcher_owner, 2, 4096), threading.Threading_Status.Ok,
	)
	{
		_ = memory.buffer_pool_dispose(&pool);
		return;
	}
	world: physics.World;
	description := small_world_description();
	description.threading.external_dispatcher = threading.thread_dispatcher_boundary(&dispatcher_owner);
	description.threading.worker_count = 1;
	status := physics.world_init_with_pool(&world, description, &pool);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		_ = threading.thread_dispatcher_shutdown(&dispatcher_owner);
		_ = memory.buffer_pool_dispose(&pool);
		return;
	}
	testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	// these succeed only if world_destroy left externally owned resources intact
	testing.expect_value(
		t, threading.thread_dispatcher_shutdown(&dispatcher_owner), threading.Threading_Status.Ok,
	);
	testing.expect_value(t, memory.buffer_pool_dispose(&pool), memory.Memory_Status.Ok);
}

@(test)
failed_initialization_does_not_poison_world :: proc(t: ^testing.T)
{
	world: physics.World;
	uninitialized_pool: memory.Buffer_Pool;
	description := small_world_description();
	testing.expect_value(
		t,
		physics.world_init_with_pool(&world, description, &uninitialized_pool),
		physics.Status.Invalid_Argument,
	);
	description.damping.linear = 2;
	testing.expect_value(
		t, physics.world_init(&world, description), physics.Status.Invalid_Description,
	);
	description = small_world_description();
	testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
}

@(test)
owned_dispatcher_is_used_by_default_step :: proc(t: ^testing.T)
{
	world: physics.World;
	description := small_world_description();
	description.threading.worker_count = 2;
	description.threading.worker_pool_block_size = 4096;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
}

// regression: moving the grown maintenance workspace used to leave its task
// procedure table pointing into the constructor's expired stack storage
@(test)
world_grown_threaded_maintenance_rebinds_its_task_table :: proc(t: ^testing.T)
{
	for scope in ([2]physics.Allocation_Scope{.Legacy, .All_Owned})
	{
		for workers in ([2]i32{2, 4})
		{
			world: physics.World;
			description := physics.world_description_default();
			description.threading.worker_count = workers;
			description.capacity.bodies = 128;
			description.capacity.constraints = 128;
			description.capacity.initial_constraints_per_type_batch = 128;
			if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, scope), physics.Status.Ok)
			{
				return;
			}
			defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
			value := physics.box(1, 1, 1);
			shape, shape_status := physics.shape_add(&world, value);
			inertia, inertia_status := physics.shape_inertia(value, 1);
			testing.expect_value(t, shape_status, physics.Status.Ok);
			testing.expect_value(t, inertia_status, physics.Status.Ok);
			motor := physics.One_Body_Linear_Motor{target_velocity={1, 0, 0}, settings={maximum_force=10, damping=1}};
			for i in 0..<2048
			{
				body, status := physics.body_add(&world, physics.body_dynamic(shape, inertia,
						physics.pose({f32(i%32)*2, 2, f32(i/32)*2}), {}, physics.body_activity(-1, 255)));
				if !testing.expect_value(t, status, physics.Status.Ok)
				{
					return;
				}
				_, status = physics.constraint_add(&world, []physics.Body_Handle{body}, motor);
				if !testing.expect_value(t, status, physics.Status.Ok)
				{
					return;
				}
			}
			if !testing.expect_value(t, physics.world_step(&world, 1.0/60.0), physics.Status.Ok)
			{
				return;
			}
			simulation_value, status := physics.world_borrow_simulation(&world);
			testing.expect_value(t, status, physics.Status.Ok);
			workspace := &simulation_value.broad_phase.maintenance_workspace;
			testing.expect(t, workspace.task_stack.procedures.memory == &workspace.task_procedures[0]);
			testing.expect_value(t, simulation.broad_phase_resize(&simulation_value.broad_phase, 2048,
					int(description.capacity.statics), int(description.capacity.broad_phase_candidates)), simulation.Physics_Status.Ok);
			testing.expect(t, workspace.task_stack.procedures.memory == &workspace.task_procedures[0]);
			testing.expect_value(t, physics.world_step(&world, 1.0/60.0), physics.Status.Ok);
		}
	}
}
