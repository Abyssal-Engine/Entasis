package release_parity_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"

import "core:mem"
import "core:testing"
import simulation "entasis:internal/simulation"

prepare_pool :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool) -> memory.Memory_Status
{
	status: memory.Memory_Status = memory.buffer_pool_initialize(pool, 4096, 2);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return status;
	}
	for power in 0 ..= 22
	{
		status = memory.buffer_pool_ensure_capacity_for_power(pool, 1 << 20, power);
		if !testing.expect_value(t, status, memory.Memory_Status.Ok)
		{
			return status;
		}
	}
	return .Ok;
}

allocate_simulation :: proc(t: ^testing.T) -> ^simulation.Simulation
{
	memory_value, allocation_error := mem.alloc(
		size_of(simulation.Simulation), align_of(simulation.Simulation),
	);
	if !testing.expect(t, allocation_error == nil && memory_value != nil)
	{
		return nil;
	}
	simulation_value := (^simulation.Simulation)(memory_value);
	simulation_value^ = {};
	return simulation_value;
}

release_simulation :: proc(t: ^testing.T, simulation_value: ^simulation.Simulation)
{
	if simulation_value == nil
	{
		return;
	}
	if simulation_value.state == .Ready
	{
		testing.expect_value(
			t, simulation.simulation_destroy(simulation_value), simulation.Physics_Status.Ok,
		);
	}
	testing.expect_value(t, mem.free(simulation_value), mem.Allocator_Error.None);
}

small_default_description :: proc(
	pool: ^memory.Buffer_Pool,
) -> simulation.Simulation_Create_Description
{
	description := simulation.simulation_create_description_default(pool);
	description.allocation_sizes = {
		bodies=32,
		statics=16,
		inactive_body_sets=4,
		shapes_per_type=4,
		constraints=64,
		constraint_batches=1,
		initial_constraints_per_type_batch=8,
		minimum_constraints_per_body=8,
		broad_phase_candidates=64,
		pairs=64,
		collision_child_pairs=64,
		inactive_pairs=32,
		pending_pairs_per_worker=32,
		workers=1,
	};
	return description;
}

dynamic_body :: proc(position: math.Vector3 = {}) -> simulation.Body_Description
{
	return {
		pose={position=position, orientation=math.quaternion_identity()},
		local_inertia={
			inverse_inertia_tensor={xx=1, yy=1, zz=1},
			inverse_mass=1,
		},
		activity={sleep_threshold=-1, minimum_timestep_count_under_threshold=255},
	};
}

@(test)
default_fallback_threshold_is_not_clamped_by_allocation_hint :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if prepare_pool(t, &pool) != .Ok
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer release_simulation(t, simulation_value);
	description := small_default_description(&pool);
	if !testing.expect_value(
		t, simulation.simulation_create(simulation_value, &description).status,
		simulation.Physics_Status.Ok,
	)
	{
		return;
	}

	testing.expect_value(
		t, simulation_value.solver.fallback_batch_threshold,
		i32(simulation.DEFAULT_FALLBACK_BATCH_THRESHOLD),
	);
	testing.expect_value(
		t, simulation_value.solver.fallback_batch_index,
		i32(simulation.DEFAULT_FALLBACK_BATCH_THRESHOLD),
	);
	testing.expect_value(
		t, simulation_value.allocation_sizes.constraint_batches,
		i32(simulation.DEFAULT_FALLBACK_BATCH_THRESHOLD + 1),
	);
	testing.expect(
		t, int(simulation_value.solver.active_set.batches.length) >=
		simulation.DEFAULT_FALLBACK_BATCH_THRESHOLD + 1,
	);

	center_description := dynamic_body();
	center, center_status := simulation.simulation_add_body(
		simulation_value, &center_description,
	);
	if !testing.expect_value(t, center_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	constraint_description := simulation.Ball_Socket{
		spring_settings=simulation.spring_settings_create(30, 1),
	};
	for constraint_index in 0 ..< 9
	{
		partner_description := dynamic_body({f32(constraint_index + 1), 0, 0});
		partner, partner_status := simulation.simulation_add_body(
			simulation_value, &partner_description,
		);
		if !testing.expect_value(t, partner_status, simulation.Physics_Status.Ok)
		{
			return;
		}
		handles := [4]simulation.Body_Handle{center, partner, {}, {}};
		constraint, constraint_status := simulation.simulation_add_constraint(
			simulation_value, &handles, &constraint_description,
		);
		if !testing.expect_value(
			t, constraint_status, simulation.Physics_Status.Ok,
		)
		{
			return;
		}
		location := simulation_value.solver.handle_to_constraint.memory[constraint.value];
		testing.expect_value(t, location.batch_index, i32(constraint_index));
	}
	testing.expect_value(
		t, simulation_value.solver.sequential_batch.constraint_count, i32(0),
	);
}

@(test)
default_simulation_grows_for_later_multithreaded_dispatcher :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if prepare_pool(t, &pool) != .Ok
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer release_simulation(t, simulation_value);
	description := small_default_description(&pool);
	if !testing.expect_value(
		t, simulation.simulation_create(simulation_value, &description).status,
		simulation.Physics_Status.Ok,
	)
	{
		return;
	}

	dispatcher: threading.Thread_Dispatcher;
	if !testing.expect_value(
		t, threading.thread_dispatcher_initialize(&dispatcher, 4, 65536),
		threading.Threading_Status.Ok,
	)
	{
		return;
	}
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	boundary := threading.thread_dispatcher_boundary(&dispatcher);
	for _ in 0 ..< 2
	{
		if !testing.expect_value(
			t, simulation.simulation_timestep(simulation_value, 1.0 / 60.0, boundary),
			simulation.Physics_Status.Ok,
		)
		{
			return;
		}
	}
	testing.expect_value(t, simulation_value.allocation_sizes.workers, i32(4));
	testing.expect(t, simulation_value.broad_phase.query_workspace.worker_count >= 4);
	testing.expect(t, simulation_value.broad_phase.maintenance_workspace.worker_count >= 4);
	testing.expect(t, simulation_value.narrow_phase.active_worker_count >= 4);
	testing.expect(t, simulation_value.sleeper.worker_count >= 4);
}

@(test)
ensure_and_resize_use_logical_allocation_sizes :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if prepare_pool(t, &pool) != .Ok
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);
	simulation_value := allocate_simulation(t);
	if simulation_value == nil
	{
		return;
	}
	defer release_simulation(t, simulation_value);
	description := small_default_description(&pool);
	if !testing.expect_value(
		t, simulation.simulation_create(simulation_value, &description).status,
		simulation.Physics_Status.Ok,
	)
	{
		return;
	}

	own_sizes := simulation_value.allocation_sizes;
	testing.expect_value(
		t, simulation.simulation_ensure_capacity(simulation_value, own_sizes),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, simulation.simulation_resize(simulation_value, own_sizes),
		simulation.Physics_Status.Ok,
	);

	legacy_hint := own_sizes;
	legacy_hint.constraint_batches = 1;
	testing.expect_value(
		t, simulation.simulation_ensure_capacity(simulation_value, legacy_hint),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, simulation.simulation_resize(simulation_value, legacy_hint),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, simulation_value.solver.fallback_batch_index,
		i32(simulation.DEFAULT_FALLBACK_BATCH_THRESHOLD),
	);
	testing.expect_value(
		t, simulation_value.allocation_sizes.constraint_batches,
		i32(simulation.DEFAULT_FALLBACK_BATCH_THRESHOLD + 1),
	);
}
