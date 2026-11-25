package narrowphase_integration_tests

import math "entasis:math"
import memory "entasis:memory"
import "core:testing"
import sim "entasis:internal/simulation"

Box_Sphere_Allow_Trace :: struct
{
	pairs:    [64]sim.Broad_Phase_Pair,
	workers:  [64]int,
	count:    int,
	rejected: sim.Collidable_Reference,
}

box_sphere_oracle_allow :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: sim.Collidable_Reference,
	speculative_margin: ^f32,
) -> sim.Collision_Testing_State
{
	trace := (^Box_Sphere_Allow_Trace)(user_context);
	if trace.count < len(trace.pairs)
	{
		trace.pairs[trace.count] = {a, b};
		trace.workers[trace.count] = worker_index;
	}
	trace.count += 1;
	speculative_margin^ = 0;
	if a == trace.rejected || b == trace.rejected
	{
		return .Reject;
	}
	return .Allow;
}

verify_box_sphere_fixture :: proc(
	t: ^testing.T, main_kind, main_count: int,
	continuity_a, continuity_b: sim.Continuous_Detection_Mode,
	fast_ccd: sim.Reference_State, pending_capacity: int = 64,
)
{
	world_pools := new([2]memory.Buffer_Pool);
	world_simulations := new([2]sim.Simulation);
	defer free(world_pools);
	defer free(world_simulations);
	created_worlds, prepared_pools := 0, 0;
	defer
	{
		for route_case in 0 ..< created_worlds
		{
			testing.expect_value(t, sim.simulation_destroy(&world_simulations[route_case]), sim.Physics_Status.Ok);
		}
		for route_case in 0 ..< prepared_pools
		{
			testing.expect_value(t, memory.buffer_pool_dispose(&world_pools[route_case]), memory.Memory_Status.Ok);
		}
	}
	traces: [2]Box_Sphere_Allow_Trace;
	handles: [2][64]sim.Body_Handle;
	pair_count := main_count + 4;
	for route_case in 0 ..< 2
	{
		pool := &world_pools[route_case];
		pool^ = {};
		test_pool_prepare(t, pool);
		prepared_pools += 1;
		world := &world_simulations[route_case];
		world^ = {};
		callbacks := sim.narrow_phase_default_callbacks();
		callbacks.allow = box_sphere_oracle_allow;
		callbacks.user_context = &traces[route_case];
		description := test_simulation_description(pool, callbacks);
		description.allocation_sizes.bodies = 64;
		description.allocation_sizes.statics = 64;
		description.allocation_sizes.pending_pairs_per_worker = i32(pending_capacity);
		if !testing.expect_value(t, sim.simulation_create(world, &description).status, sim.Physics_Status.Ok)
		{
			return;
		}
		created_worlds += 1;
		testing.expect_value(t, sim.narrow_phase_bind_default_stored_completion(&world.narrow_phase, {
			friction_coefficient=0.7, spring_settings=sim.spring_settings_create(30, 1), maximum_recovery_velocity=2,
		}), sim.Physics_Status.Ok);
		box := sim.Box{0.5, 0.5, 0.5};
		sphere := sim.Sphere{radius=0.5};
		box_shape, box_status := sim.shape_registry_add(&world.shapes, sim.BOX_TYPE_ID, &box);
		sphere_shape, sphere_status := sim.shape_registry_add(&world.shapes, sim.SPHERE_TYPE_ID, &sphere);
		testing.expect_value(t, box_status, sim.Physics_Status.Ok);
		testing.expect_value(t, sphere_status, sim.Physics_Status.Ok);
		if route_case == 1
		{
			unused_capsule := sim.Capsule{radius=0.125, half_length=0.125};
			_, status := sim.shape_registry_add(&world.shapes, sim.CAPSULE_TYPE_ID, &unused_capsule);
			testing.expect_value(t, status, sim.Physics_Status.Ok);
		}
		for pair_index in 0 ..< pair_count
		{
			kind := main_kind;
			x := f32(pair_index * 8);
			if pair_index >= main_count
			{
				extra := pair_index - main_count;
				x = f32(4 + extra * 8);
				kind = (main_kind + extra + 1) % 3;
				if extra == 2
				{
					kind = 1;
					if main_kind == 1
					{
						kind = 2;
					}
				}
			}
			shape_a, shape_b := box_shape, box_shape;
			if kind == 1
			{
				shape_a, shape_b = sphere_shape, sphere_shape;
			}
			else if kind == 2
			{
				shape_a, shape_b = sphere_shape, box_shape;
				if (pair_index + main_count) % 2 != 0
				{
					shape_a, shape_b = shape_b, shape_a;
				}
			}
			body := test_body_description(shape_a, {x, 0.9, 0});
			body.activity.sleep_threshold = -1;
			body.pose.orientation = math.quaternion_from_axis_angle({0, 0, 1}, f32(pair_index % 3) * 0.1);
			body.collidable.continuity = {
				mode=continuity_a, minimum_sweep_timestep=1e-4, sweep_convergence_threshold=1e-4,
			};
			if pair_index == main_count + 2
			{
				body.pose.position = {x + 0.95, 0.95, 0};
			}
			if fast_ccd == .Present && pair_index == 0
			{
				body.pose.position.y = 3;
				body.velocity.linear = {0, -240, 0};
			}
			handle, body_status := sim.simulation_add_body(world, &body);
			testing.expect_value(t, body_status, sim.Physics_Status.Ok);
			handles[route_case][pair_index] = handle;
			if pair_index == main_count + 3
			{
				rejected, status := sim.collidable_reference_create(.Dynamic, int(handle.value));
				testing.expect_value(t, status, sim.Physics_Status.Ok);
				traces[route_case].rejected = rejected;
			}
			if pair_index == 0
			{
				other_body := test_body_description(shape_b, {x, 0, 0});
				other_body.activity.sleep_threshold = -1;
				other_body.collidable.continuity = {mode=continuity_b, minimum_sweep_timestep=1e-4, sweep_convergence_threshold=1e-4};
				other_handle, other_status := sim.simulation_add_body(world, &other_body);
				testing.expect_value(t, other_status, sim.Physics_Status.Ok);
				handles[route_case][pair_count] = other_handle;
			}
			else
			{
				_, static_status := sim.simulation_add_static(world, &sim.Static_Description{
					pose={position={x, 0, 0}, orientation=math.quaternion_identity()},
					shape=shape_b,
					continuity={mode=continuity_b, minimum_sweep_timestep=1e-4, sweep_convergence_threshold=1e-4},
				});
				testing.expect_value(t, static_status, sim.Physics_Status.Ok);
			}
		}
	}
	a, b := &world_simulations[0], &world_simulations[1];
	transition_shape: sim.Typed_Index;
	for step_index in 0 ..< 3
	{
		expected_route: sim.Narrow_Phase_Collision_Route = .Box_Sphere_Direct;
		if main_kind == 0 && main_count == 1 && continuity_a == .Discrete &&
			continuity_b == .Discrete && fast_ccd == .Missing && step_index > 0
		{
			// keep the independent world on its predecessor while the tested world
			// changes route at the next preparation boundary and then changes back
			if step_index == 1
			{
				capsule: sim.Capsule = {radius=0.125, half_length=0.125};
				shape_status: sim.Physics_Status;
				transition_shape, shape_status = sim.shape_registry_add(&a.shapes, sim.CAPSULE_TYPE_ID, &capsule);
				testing.expect_value(t, shape_status, sim.Physics_Status.Ok);
				expected_route = .Predecessor;
			}
			else
			{
				testing.expect_value(t, sim.shape_registry_remove(&a.shapes, transition_shape), sim.Physics_Status.Ok);
			}
		}
		for route_case in 0 ..< 2
		{
			world := &world_simulations[route_case];
			traces[route_case].count = 0;
			for index in 0 ..< world.narrow_phase.pending_capacity_per_worker
			{
				world.narrow_phase.continuations.memory[index] = {
					t=0.375, worker_index=-77, kind=.Continuous,
					relative_linear_velocity={1, 2, 3}, angular_a={4, 5, 6}, angular_b={7, 8, 9},
				};
			}
			testing.expect_value(t, sim.simulation_timestep(world, 1.0 / 60.0), sim.Physics_Status.Ok);
		}
		actual_route: sim.Narrow_Phase_Collision_Route = sim.narrow_phase_collision_route_state(&a.narrow_phase, 1);
		if actual_route == .Predecessor
		{
			actual_route = sim.narrow_phase_box_sphere_route_state(&a.narrow_phase, 1);
		}
		reference_route: sim.Narrow_Phase_Collision_Route = sim.narrow_phase_collision_route_state(&b.narrow_phase, 1);
		if reference_route == .Predecessor
		{
			reference_route = sim.narrow_phase_box_sphere_route_state(&b.narrow_phase, 1);
		}
		testing.expect_value(t, actual_route, expected_route);
		testing.expect_value(t, reference_route, sim.Narrow_Phase_Collision_Route.Predecessor);
		testing.expect_value(t, traces[0].count, traces[1].count);
		if step_index == 0
		{
			testing.expect_value(t, traces[0].count, pair_count);
		}
		testing.expect(t, traces[0].count <= len(traces[0].pairs));
		for index in 0 ..< min(traces[0].count, len(traces[0].pairs))
		{
			testing.expect_value(t, traces[0].pairs[index], traces[1].pairs[index]);
			testing.expect_value(t, traces[0].workers[index], traces[1].workers[index]);
		}
		for index in 0 ..< min(traces[0].count, pending_capacity)
		{
			testing.expect_value(t, a.narrow_phase.continuations.memory[index], b.narrow_phase.continuations.memory[index]);
		}
		if fast_ccd == .Present && step_index == 0
		{
			continuous_count := 0;
			for index in 0 ..< min(traces[0].count, a.narrow_phase.pending_capacity_per_worker)
			{
				if a.narrow_phase.continuations.memory[index].kind == .Continuous &&
					a.narrow_phase.continuations.memory[index].worker_index != -77
				{
					continuous_count += 1;
				}
			}
			testing.expect(t, continuous_count > 0);
		}
		testing.expect_value(t, a.narrow_phase.last_stage, b.narrow_phase.last_stage);
		testing.expect_value(t, a.narrow_phase.pair_cache.mapping.count, b.narrow_phase.pair_cache.mapping.count);
		testing.expect_value(t, a.solver.active_set.constraint_count, b.solver.active_set.constraint_count);
		for pair_index in 0 ..< a.narrow_phase.pair_cache.mapping.count
		{
			key := a.narrow_phase.pair_cache.mapping.keys.memory[pair_index];
			other_index := sim.pair_cache_index_of(&b.narrow_phase.pair_cache, key);
			if !testing.expect(t, other_index >= 0)
			{
				continue;
			}
			cache_a := &a.narrow_phase.pair_cache.mapping.values.memory[pair_index];
			cache_b := &b.narrow_phase.pair_cache.mapping.values.memory[other_index];
			testing.expect_value(t, cache_a.constraint_handle, cache_b.constraint_handle);
			testing.expect_value(t, cache_a.feature_ids, cache_b.feature_ids);
			testing.expect_value(t, a.narrow_phase.pair_cache.pair_freshness.memory[pair_index], b.narrow_phase.pair_cache.pair_freshness.memory[other_index]);
			capture_a, capture_b: Contact_View_Capture;
			testing.expect_value(t, sim.narrow_phase_try_extract_solver_contact_data(&a.narrow_phase, cache_a.constraint_handle, capture_contact_view, &capture_a), sim.Physics_Status.Ok);
			testing.expect_value(t, sim.narrow_phase_try_extract_solver_contact_data(&b.narrow_phase, cache_b.constraint_handle, capture_contact_view, &capture_b), sim.Physics_Status.Ok);
			testing.expect_value(t, capture_a.call_count, i32(1));
			testing.expect_value(t, capture_b.call_count, i32(1));
			testing.expect_value(t, capture_a.view, capture_b.view);
		}
		for body_index in 0 ..< pair_count + 1
		{
			location_a := a.bodies.handle_to_location.memory[handles[0][body_index].value];
			location_b := b.bodies.handle_to_location.memory[handles[1][body_index].value];
			motion_a := &a.bodies.sets.memory[location_a.set_index].dynamics_state.memory[location_a.index].motion;
			motion_b := &b.bodies.sets.memory[location_b.set_index].dynamics_state.memory[location_b.index].motion;
			testing.expect_value(t, motion_a.pose.position, motion_b.pose.position);
			testing.expect_value(t, motion_a.pose.orientation, motion_b.pose.orientation);
			testing.expect_value(t, motion_a.velocity.linear, motion_b.velocity.linear);
			testing.expect_value(t, motion_a.velocity.angular, motion_b.velocity.angular);
		}
	}
	if main_kind == 0 && main_count == 1 && continuity_a == .Discrete && continuity_b == .Discrete && fast_ccd == .Missing
	{
		verify_box_sphere_admission_guards(t, a, &handles[0], pair_count + 1);
	}
}

@(test)
box_sphere_compact_contacts_match_predecessor :: proc(t: ^testing.T)
{
	counts := [?]int{1, 2, 3, 4, 5, 6, 7, 8, 32, 33};
	for task_case in 0 ..< 3
	{
		for count in counts
		{
			verify_box_sphere_fixture(t, task_case, count, .Discrete, .Discrete, .Missing);
		}
	}
	modes := [?]sim.Continuous_Detection_Mode{.Discrete, .Passive, .Continuous};
	for mode_a in modes
	{
		for mode_b in modes
		{
			verify_box_sphere_fixture(t, 2, 2, mode_a, mode_b, .Missing);
		}
	}
	verify_box_sphere_fixture(t, 2, 1, .Continuous, .Discrete, .Present);
	verify_box_sphere_fixture(t, 0, 33, .Discrete, .Discrete, .Missing, 16);
}

box_sphere_override_calls: i32;

box_sphere_override_wide_into :: proc "contextless" (
	bundle: ^sim.Collision_Convex_Wide_Bundle, shapes: ^sim.Shape_Registry,
	result: ^sim.Collision_Wide_Manifold_Result,
) -> sim.Physics_Status
{
	_, _, _ = bundle, shapes, result;
	box_sphere_override_calls += 1;
	return .Invalid_Description;
}

verify_box_sphere_admission_guards :: proc(
	t: ^testing.T, world: ^sim.Simulation, handles: ^[64]sim.Body_Handle, body_count: int,
)
{
	narrow := &world.narrow_phase;
	for task_case in 0 ..< 3
	{
		type_a, type_b := sim.SPHERE_TYPE_ID, sim.SPHERE_TYPE_ID;
		if task_case == 1
		{
			type_b = sim.BOX_TYPE_ID;
		}
		else if task_case == 2
		{
			type_a, type_b = sim.BOX_TYPE_ID, sim.BOX_TYPE_ID;
		}
		route_index := sim.collision_task_matrix_index(type_a, type_b);
		reference := world.collision_tasks.routes[route_index];
		task := &world.collision_tasks.tasks[reference.task_id];
		original_task := task^;
		for guard_case in 0 ..< 8
		{
			switch guard_case
			{
				case 0: task.convex_test = nil;
				case 1: task.convex_wide_test = nil;
				case 2: task.convex_wide_test_into = nil;
				case 3: task.batch_size = 16;
				case 4: task.pair_type = .Standard;
				case 5: task.kind = .Convex_Compound;
				case 6: task.capabilities = {.Convex_Result};
				case 7: task.shape_type_a = sim.CAPSULE_TYPE_ID;
			}
			testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
			task^ = original_task;
			testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Box_Sphere_Direct);
		}
		world.collision_tasks.routes[route_index].order = .Flipped;
		testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
		world.collision_tasks.routes[route_index] = reference;
		world.collision_tasks.routes[route_index].batch_size = 16;
		testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
		world.collision_tasks.routes[route_index] = reference;
		if type_a != type_b
		{
			reverse_index := sim.collision_task_matrix_index(type_b, type_a);
			reverse := world.collision_tasks.routes[reverse_index];
			world.collision_tasks.routes[reverse_index].order = .Expected;
			testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
			world.collision_tasks.routes[reverse_index] = reverse;
			world.collision_tasks.routes[reverse_index].expected_first_type_id = sim.BOX_TYPE_ID;
			testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
			world.collision_tasks.routes[reverse_index] = reverse;
		}
	}
	original_stored_state := narrow.stored_completion_state;
	narrow.stored_completion_state = .Missing;
	testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
	narrow.stored_completion_state = original_stored_state;
	original_select := narrow.callbacks.select_constraint;
	narrow.callbacks.select_constraint = test_select_custom_constraint;
	testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
	narrow.callbacks.select_constraint = original_select;
	original_material := narrow.stored_completion_material;
	narrow.stored_completion_material.friction_coefficient = -1;
	testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
	narrow.stored_completion_material = original_material;
	for bodies in 1 ..= 2
	{
		for contacts in 1 ..= 4
		{
			type_id := sim.contact_constraint_type_id(bodies, contacts, .Convex);
			accessor := &narrow.accessors.records[type_id];
			original_offset := accessor.impulse_offset;
			accessor.impulse_offset = nil;
			testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
			accessor.impulse_offset = original_offset;
		}
	}
	batcher := &narrow.batchers[0];
	original_completion := batcher.stored_pair_completed;
	batcher.stored_pair_completed = sim.narrow_phase_pair_completed_stored_fused;
	testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
	batcher.stored_pair_completed = original_completion;
	original_child := batcher.procedures.allow_child_pair;
	batcher.procedures.allow_child_pair = nil;
	testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
	batcher.procedures.allow_child_pair = original_child;
	original_user_context := batcher.user_context;
	batcher.user_context = nil;
	testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
	batcher.user_context = original_user_context;
	testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Box_Sphere_Direct);
	for task_case in 0 ..< 3
	{
		for body_index in 0 ..< body_count
		{
			location := world.bodies.handle_to_location.memory[handles[body_index].value];
			set := &world.bodies.sets.memory[location.set_index];
			motion := &set.dynamics_state.memory[location.index].motion;
			position := math.Vector3{motion.pose.position.x, 0.9, 0};
			if body_index == body_count - 1
			{
				position.y = 0;
			}
			body := test_body_description(set.collidables.memory[location.index].shape, position);
			body.activity.sleep_threshold = -1;
			testing.expect_value(t, sim.simulation_apply_body_description(world, handles[body_index], &body), sim.Physics_Status.Ok);
		}
		type_a, type_b := sim.SPHERE_TYPE_ID, sim.SPHERE_TYPE_ID;
		if task_case == 1
		{
			type_b = sim.BOX_TYPE_ID;
		}
		else if task_case == 2
		{
			type_a, type_b = sim.BOX_TYPE_ID, sim.BOX_TYPE_ID;
		}
		reference := world.collision_tasks.routes[sim.collision_task_matrix_index(type_a, type_b)];
		task := &world.collision_tasks.tasks[reference.task_id];
		original_into := task.convex_wide_test_into;
		task.convex_wide_test_into = box_sphere_override_wide_into;
		box_sphere_override_calls = 0;
		testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Predecessor);
		testing.expect_value(t, sim.simulation_timestep(world, 1.0 / 60.0), sim.Physics_Status.Invalid_Description);
		testing.expect(t, box_sphere_override_calls > 0);
		task.convex_wide_test_into = original_into;
		testing.expect_value(t, sim.simulation_timestep(world, 1.0 / 60.0), sim.Physics_Status.Ok);
		testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Box_Sphere_Direct);
	}
	testing.expect_value(t, sim.narrow_phase_box_sphere_route_state(narrow, 1), sim.Narrow_Phase_Collision_Route.Box_Sphere_Direct);
}
