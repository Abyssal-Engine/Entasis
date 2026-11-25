package narrowphase_integration_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"
import "core:testing"
import "core:mem"
import sim "entasis:internal/simulation"

@(private)
test_fused_simulation: sim.Simulation;

@(private)
test_fused_flush_tasks: sim.Collision_Task_Registry;

@(test)
pair_freshness_contact_update_and_removal :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	test_pool_prepare(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	callback_state := Narrow_Callback_State{
		margin_override=0, rejected_child=0,
		allow_result=.Allow, configure_result=.Allow,
	};
	callbacks := sim.Narrow_Phase_Callbacks{
		initialize=test_narrow_initialize,
		allow=test_narrow_allow,
		allow_child=test_narrow_allow_child,
		configure=test_narrow_configure,
		configure_child=test_narrow_configure_child,
		dispose=test_narrow_dispose,
		user_context=&callback_state,
	};
	description := test_simulation_description(&pool, callbacks);
	memory_value: rawptr;
	allocation_error: mem.Allocator_Error;
	memory_value, allocation_error = mem.alloc(size_of(sim.Simulation), align_of(sim.Simulation));
	if !testing.expect(t, allocation_error == nil && memory_value != nil)
	{
		return;
	}
	defer testing.expect_value(t, mem.free(memory_value), mem.Allocator_Error.None);
	simulation_value: ^sim.Simulation = cast(^sim.Simulation)memory_value;
	simulation_value^ = {};
	result := sim.simulation_create(simulation_value, &description);
	testing.expect_value(t, result.status, sim.Physics_Status.Ok);
	defer sim.simulation_destroy(simulation_value);
	sphere := sim.Sphere{radius=1};
	shape, shape_status := sim.shape_registry_add(&simulation_value.shapes, sim.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, shape_status, sim.Physics_Status.Ok);
	children := [2]sim.Compound_Child{
		{local_position={-0.5, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=shape},
		{local_position={0.5, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=shape},
	};
	compound: sim.Big_Compound;
	testing.expect_value(
		t, sim.big_compound_create(&compound, &children[0], len(children), &simulation_value.shapes, &pool),
		sim.Physics_Status.Ok,
	);
	compound_shape, compound_status := sim.shape_registry_add(
		&simulation_value.shapes, sim.BIG_COMPOUND_TYPE_ID, &compound,
	);
	testing.expect_value(t, compound_status, sim.Physics_Status.Ok);
	body_description := test_body_description(shape, {0, 1.947, 0});
	body_description.velocity.linear = {1, 0, 0};
	body, body_status := sim.simulation_add_body(simulation_value, &body_description);
	testing.expect_value(t, body_status, sim.Physics_Status.Ok);
	static_description := sim.Static_Description{
		pose={orientation=math.quaternion_identity()}, shape=compound_shape,
	};
	_, static_status := sim.simulation_add_static(simulation_value, &static_description);
	testing.expect_value(t, static_status, sim.Physics_Status.Ok);
	last_status := sim.simulation_timestep(simulation_value, 1.0 / 60.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect(t, callback_state.margin_before > callback_state.margin_override);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 0);
	body_description.pose.position = {0, 1.5, 0};
	testing.expect_value(
		t, sim.simulation_apply_body_description(simulation_value, body, &body_description), sim.Physics_Status.Ok,
	);
	stale_result := sim.Narrow_Phase_Pair_Result{
		manifold={kind=.Convex, convex={count=4}},
		material={friction_coefficient=123},
		state=.Accepted,
	};
	simulation_value.narrow_phase.results.memory[0] = stale_result;
	forward_route_index := sim.collision_task_matrix_index(
		sim.SPHERE_TYPE_ID, sim.BIG_COMPOUND_TYPE_ID,
	);
	reverse_route_index := sim.collision_task_matrix_index(
		sim.BIG_COMPOUND_TYPE_ID, sim.SPHERE_TYPE_ID,
	);
	forward_route := simulation_value.collision_tasks.routes[forward_route_index];
	reverse_route := simulation_value.collision_tasks.routes[reverse_route_index];
	simulation_value.collision_tasks.routes[forward_route_index].task_id = -1;
	simulation_value.collision_tasks.routes[reverse_route_index].task_id = -1;
	last_status = sim.simulation_timestep(simulation_value, 1.0 / 60.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect_value(
		t, simulation_value.narrow_phase.results.memory[0].state,
		sim.Narrow_Phase_Result_State.Rejected,
	);
	testing.expect_value(
		t, simulation_value.narrow_phase.results.memory[0].manifold.convex.count,
		i32(4),
	);
	testing.expect_value(
		t, simulation_value.narrow_phase.results.memory[0].material.friction_coefficient,
		f32(123),
	);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 0);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(0));
	simulation_value.collision_tasks.routes[forward_route_index] = forward_route;
	simulation_value.collision_tasks.routes[reverse_route_index] = reverse_route;
	last_status = sim.simulation_timestep(simulation_value, 1.0 / 60.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect_value(
		t,
		simulation_value.narrow_phase.results.memory[0].state,
		sim.Narrow_Phase_Result_State.Accepted
	);
	testing.expect_value(t, simulation_value.narrow_phase.results.memory[0].manifold.kind, sim.Manifold_Kind.Nonconvex);
	testing.expect_value(t, simulation_value.narrow_phase.results.memory[0].manifold.nonconvex.count, i32(1));
	testing.expect_value(t, simulation_value.narrow_phase.last_stage, sim.Narrow_Phase_Stage.Changes_Flushed);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 1);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(1));
	testing.expect(t, callback_state.allow_child_count >= 2);
	testing.expect(t, callback_state.configure_child_count > 0);
	manifold_result := simulation_value.narrow_phase.results.memory[0].manifold;
	testing.expect_value(t, manifold_result.kind, sim.Manifold_Kind.Nonconvex);
	for contact_index in 0 ..< int(manifold_result.nonconvex.count)
	{
		feature := u32(manifold_result.nonconvex.contacts[contact_index].feature_id);
		testing.expect_value(t, feature & 0xff, u32(77));
		testing.expect(t, ((feature >> 8) & 0xff) != 0 || ((feature >> 16) & 0xff) != 0);
	}
	first_handle := simulation_value.narrow_phase.pair_cache.mapping.values.memory[0].constraint_handle;
	contact_capture: Contact_View_Capture;
	testing.expect_value(
		t,
		sim.narrow_phase_try_extract_solver_contact_data(
		&simulation_value.narrow_phase, first_handle,
		capture_contact_view, &contact_capture,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(t, contact_capture.call_count, i32(1));
	testing.expect_value(
		t, contact_capture.view.type_id,
		i32(sim.CONTACT_1_ONE_BODY_TYPE_ID),
	);
	testing.expect_value(
		t, contact_capture.view.kind,
		sim.Contact_Constraint_Kind.Convex,
	);
	testing.expect_value(t, contact_capture.view.body_count, i32(1));
	testing.expect_value(t, contact_capture.view.contact_count, i32(1));
	testing.expect_value(t, contact_capture.view.body_handles[0], body);
	testing.expect_value(
		t, contact_capture.view.prestep_size,
		i32(size_of(sim.Contact_1_One_Body)),
	);
	builtin_prestep := (^sim.Contact_1_One_Body)(
		&contact_capture.view.prestep[0],
	);
	testing.expect_value(
		t, builtin_prestep.material.friction_coefficient, f32(0.7),
	);
	builtin_record, builtin_record_status :=
		sim.constraint_type_registry_lookup(
		&simulation_value.solver.registry,
		sim.CONTACT_1_ONE_BODY_TYPE_ID,
	);
	testing.expect_value(
		t, builtin_record_status, sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, contact_capture.view.impulse_count,
		builtin_record.impulse_bundle_size /
		i32(size_of(wide.F32x8)),
	);
	expect_contact_view_impulses_match_solver(
		t, simulation_value, first_handle, &contact_capture.view,
	);
	noncontact_description := sim.One_Body_Linear_Servo{
		spring_settings={angular_frequency=10, twice_damping_ratio=2},
		servo_settings={maximum_speed=10, base_speed=0.1, maximum_force=100},
	};
	noncontact_handles := [4]sim.Body_Handle{body, {}, {}, {}};
	noncontact, noncontact_status := sim.simulation_add_constraint(
		simulation_value, &noncontact_handles, &noncontact_description,
	);
	testing.expect_value(t, noncontact_status, sim.Physics_Status.Ok);
	testing.expect_value(
		t,
		sim.narrow_phase_try_extract_solver_contact_data(
		&simulation_value.narrow_phase, noncontact,
		capture_contact_view, &contact_capture,
	),
		sim.Physics_Status.Not_Found,
	);
	testing.expect_value(t, contact_capture.call_count, i32(1));
	testing.expect_value(
		t,
		sim.narrow_phase_try_extract_solver_contact_data(
		&simulation_value.narrow_phase,
		sim.constraint_handle_invalid(),
		capture_contact_view, &contact_capture,
	),
		sim.Physics_Status.Not_Found,
	);
	testing.expect_value(t, contact_capture.call_count, i32(1));
	testing.expect_value(
		t, sim.simulation_remove_constraint(simulation_value, noncontact),
		sim.Physics_Status.Ok,
	);
	testing.expect(t, callback_state.allow_count > 0);
	testing.expect(t, callback_state.configure_count > 0);
	last_status = sim.simulation_timestep(simulation_value, 1.0 / 60.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect_value(
		t,
		simulation_value.narrow_phase.pair_cache.mapping.values.memory[0].constraint_handle,
		first_handle
	);
	simulation_value.narrow_phase.results.memory[0] = stale_result;
	callback_state.allow_result = .Reject;
	last_status = sim.simulation_timestep(simulation_value, 1.0 / 60.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect_value(
		t, simulation_value.narrow_phase.results.memory[0].state,
		sim.Narrow_Phase_Result_State.Skipped,
	);
	testing.expect_value(
		t, simulation_value.narrow_phase.results.memory[0].manifold.convex.count,
		i32(4),
	);
	testing.expect_value(
		t, simulation_value.narrow_phase.results.memory[0].material.friction_coefficient,
		f32(123),
	);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 0);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(0));
	callback_state.allow_result = .Allow;
	last_status = sim.simulation_timestep(simulation_value, 1.0 / 60.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 1);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(1));
	simulation_value.narrow_phase.results.memory[0] = stale_result;
	callback_state.configure_result = .Reject;
	last_status = sim.simulation_timestep(simulation_value, 1.0 / 60.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect_value(
		t, simulation_value.narrow_phase.results.memory[0].state,
		sim.Narrow_Phase_Result_State.Rejected,
	);
	testing.expect_value(
		t, simulation_value.narrow_phase.results.memory[0].manifold.convex.count,
		i32(4),
	);
	testing.expect_value(
		t, simulation_value.narrow_phase.results.memory[0].material.friction_coefficient,
		f32(123),
	);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 0);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(0));
	callback_state.configure_result = .Allow;
	last_status = sim.simulation_timestep(simulation_value, 1.0 / 60.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 1);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(1));
	body_description.pose.position = {0, 8, 0};
	testing.expect_value(
		t, sim.simulation_apply_body_description(simulation_value, body, &body_description), sim.Physics_Status.Ok,
	);
	last_status = sim.simulation_timestep(simulation_value, 1.0 / 60.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 0);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(0));
	kinematic_description := test_body_description(shape, {20, 0, 0});
	kinematic_description.local_inertia = {};
	kinematic_description.activity.sleep_threshold = -1;
	kinematic, kinematic_status := sim.simulation_add_body(
		simulation_value, &kinematic_description,
	);
	testing.expect_value(t, kinematic_status, sim.Physics_Status.Ok);
	dynamic_description := test_body_description(shape, {20, 0, 0});
	dynamic_description.activity.sleep_threshold = -1;
	dynamic_handle, dynamic_status := sim.simulation_add_body(
		simulation_value, &dynamic_description,
	);
	testing.expect_value(t, dynamic_status, sim.Physics_Status.Ok);
	testing.expect(t, kinematic.value < dynamic_handle.value);
	expected_a, expected_a_status :=
		sim.collidable_reference_body(.Kinematic, kinematic);
	expected_b, expected_b_status :=
		sim.collidable_reference_body(.Dynamic, dynamic_handle);
	testing.expect_value(t, expected_a_status, sim.Physics_Status.Ok);
	testing.expect_value(t, expected_b_status, sim.Physics_Status.Ok);
	last_status = sim.simulation_timestep(simulation_value, 1.0 / 60.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect(t, callback_state.body_pair_allow_count > 0);
	testing.expect(t, callback_state.body_pair_configure_count > 0);
	testing.expect_value(t, callback_state.body_pair_allow_a, expected_a);
	testing.expect_value(t, callback_state.body_pair_allow_b, expected_b);
	testing.expect_value(t, callback_state.body_pair_configure_a, expected_a);
	testing.expect_value(t, callback_state.body_pair_configure_b, expected_b);
	body_pair := sim.collidable_pair_create(expected_a, expected_b);
	body_pair_index := sim.pair_cache_index_of(
		&simulation_value.narrow_phase.pair_cache, body_pair,
	);
	testing.expect(t, body_pair_index >= 0);
	testing.expect_value(
		t,
		simulation_value.narrow_phase.pair_cache.mapping.keys.memory[
		body_pair_index
	],
		body_pair,
	);
	body_pair_handle :=
		simulation_value.narrow_phase.pair_cache.mapping.values.memory[
		body_pair_index
	].constraint_handle;
	body_pair_capture: Contact_View_Capture;
	testing.expect_value(
		t, sim.narrow_phase_try_extract_solver_contact_data(
		&simulation_value.narrow_phase, body_pair_handle,
		capture_contact_view, &body_pair_capture,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(t, body_pair_capture.view.body_count, i32(2));
	testing.expect_value(
		t, body_pair_capture.view.body_handles[0], kinematic,
	);
	testing.expect_value(
		t, body_pair_capture.view.body_handles[1], dynamic_handle,
	);
	testing.expect_value(
		t, sim.simulation_remove_body(simulation_value, dynamic_handle),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, sim.pair_cache_index_of(
		&simulation_value.narrow_phase.pair_cache, body_pair,
	),
		-1,
	);
	testing.expect_value(
		t, sim.solver_reference_state(
		&simulation_value.solver, body_pair_handle,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.simulation_remove_body(simulation_value, kinematic),
		sim.Physics_Status.Ok,
	);
	child_count_before_motion := callback_state.allow_child_count;
	callback_state.rejected_child = -1;
	passive_description := test_body_description(shape, {-4, 0, 0});
	passive_description.velocity.linear = {4, 0, 0};
	passive_description.collidable.continuity = sim.continuous_detection_passive();
	passive_description.collidable.maximum_speculative_margin = 0.25;
	_, passive_status := sim.simulation_add_body(simulation_value, &passive_description);
	testing.expect_value(t, passive_status, sim.Physics_Status.Ok);
	last_status = sim.simulation_timestep(simulation_value, 1.0);
	testing.expect_value(t, last_status, sim.Physics_Status.Ok);
	testing.expect(t, callback_state.allow_child_count > child_count_before_motion);

	test_fused_simulation = {};
	fused_simulation := &test_fused_simulation;
	fused_description := test_simulation_description(
		&pool, sim.narrow_phase_default_callbacks(),
	);
	fused_description.use_default_narrow = .Present;
	testing.expect_value(
		t, sim.simulation_create(fused_simulation, &fused_description).status,
		sim.Physics_Status.Ok,
	);
	defer sim.simulation_destroy(fused_simulation);
	testing.expect_value(
		t, sim.narrow_phase_bind_default_stored_completion(
		&fused_simulation.narrow_phase,
		{
			friction_coefficient=1,
			spring_settings=sim.spring_settings_create(30, 1),
			maximum_recovery_velocity=2,
		},
	),
		sim.Physics_Status.Ok,
	);
	box := sim.Box{0.5, 0.5, 0.5};
	box_shape, box_shape_status := sim.shape_registry_add(
		&fused_simulation.shapes, sim.BOX_TYPE_ID, &box,
	);
	testing.expect_value(t, box_shape_status, sim.Physics_Status.Ok);
	fused_body_description := test_body_description(box_shape, {0, 0.9, 0});
	fused_body_description.activity.sleep_threshold = -1;
	fused_body, fused_body_status := sim.simulation_add_body(
		fused_simulation, &fused_body_description,
	);
	testing.expect_value(t, fused_body_status, sim.Physics_Status.Ok);
	_, fused_static_status := sim.simulation_add_static(
		fused_simulation,
		&sim.Static_Description{
			pose={orientation=math.quaternion_identity()}, shape=box_shape,
		},
	);
	testing.expect_value(t, fused_static_status, sim.Physics_Status.Ok);
	fused_simulation.narrow_phase.results.memory[0].state = .Skipped;
	testing.expect_value(
		t, sim.simulation_timestep(fused_simulation, 1.0 / 60.0),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, fused_simulation.narrow_phase.pair_cache.mapping.count, 1,
	);
	testing.expect_value(
		t, fused_simulation.narrow_phase.results.memory[0].state,
		sim.Narrow_Phase_Result_State.Skipped,
	);
	fused_narrow := &fused_simulation.narrow_phase;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Present,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Box_Direct,
	);
	testing.expect_value(t, size_of(sim.Narrow_Phase_Convex_Direct_Record), 88);
	testing.expect_value(t, size_of(sim.Narrow_Phase_Convex_Deferred_Record), 160);
	box_route_index := sim.collision_task_matrix_index(
		sim.BOX_TYPE_ID, sim.BOX_TYPE_ID,
	);
	box_route := fused_simulation.collision_tasks.routes[box_route_index];
	default_stored_completion := fused_narrow.batchers[0].stored_pair_completed;
	fused_simulation.collision_tasks.routes[box_route_index].task_id = -1;
	fused_narrow.batchers[0].stored_pair_completed =
		sim.narrow_phase_pair_completed_stored_fused;
	fused_narrow.batchers[0].state = .Ready;
	fused_narrow.state = .Stepping;
	fused_narrow.transaction_streams[0].traversal_candidate_count = 0;
	fused_narrow.transaction_statuses[0] = .Ok;
	missing_task_pose := sim.Rigid_Pose{
		orientation=math.quaternion_identity(),
	};
	testing.expect_value(
		t, sim.collision_batcher_add(
		&fused_narrow.batchers[0], box_shape, box_shape,
		missing_task_pose, missing_task_pose, 0, 0,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(t, fused_narrow.batchers[0].pair_count, 0);
	fused_narrow.stored_completion_state = .Missing;
	testing.expect_value(
		t, sim.collision_batcher_add(
		&fused_narrow.batchers[0], box_shape, box_shape,
		missing_task_pose, missing_task_pose, 0, 0,
	),
		sim.Physics_Status.Invalid_Argument,
	);
	testing.expect_value(t, fused_narrow.batchers[0].pair_count, 0);
	testing.expect_value(
		t, fused_narrow.transaction_statuses[0], sim.Physics_Status.Ok,
	);
	fused_narrow.stored_completion_state = .Present;
	fused_narrow.state = .Ready;
	fused_narrow.batchers[0].stored_pair_completed = default_stored_completion;
	fused_simulation.collision_tasks.routes[box_route_index] = box_route;
	fused_narrow.stored_completion_state = .Missing;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	fused_narrow.stored_completion_state = .Present;
	fused_narrow.callbacks.select_constraint = test_select_custom_constraint;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	fused_narrow.callbacks.select_constraint = nil;
	stored_material := fused_narrow.stored_completion_material;
	fused_narrow.stored_completion_material.friction_coefficient = -1;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	fused_narrow.stored_completion_material = stored_material;
	stored_completion := fused_narrow.batchers[0].stored_pair_completed;
	fused_narrow.batchers[0].stored_pair_completed = nil;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	fused_narrow.batchers[0].stored_pair_completed = stored_completion;
	box_task, _, box_task_status := sim.collision_task_registry_lookup(
		fused_narrow.tasks, sim.BOX_TYPE_ID, sim.BOX_TYPE_ID,
	);
	testing.expect_value(t, box_task_status, sim.Physics_Status.Ok);
	box_test := box_task.convex_test;
	box_task.convex_test = nil;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	box_task.convex_test = box_test;
	box_wide := box_task.convex_wide_test;
	box_task.convex_wide_test = nil;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	box_task.convex_wide_test = box_wide;
	box_wide_into := box_task.convex_wide_test_into;
	box_task.convex_wide_test_into = nil;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	box_task.convex_wide_test_into = box_wide_into;
	stored_user_context := fused_narrow.batchers[0].user_context;
	fused_narrow.batchers[0].user_context = nil;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	fused_narrow.batchers[0].user_context = stored_user_context;
	stored_pair_completed := fused_narrow.batchers[0].procedures.pair_completed;
	fused_narrow.batchers[0].procedures.pair_completed = nil;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	fused_narrow.batchers[0].procedures.pair_completed = stored_pair_completed;
	stored_child_completed := fused_narrow.batchers[0].procedures.child_pair_completed;
	fused_narrow.batchers[0].procedures.child_pair_completed = nil;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	fused_narrow.batchers[0].procedures.child_pair_completed = stored_child_completed;
	stored_allow_child := fused_narrow.batchers[0].procedures.allow_child_pair;
	fused_narrow.batchers[0].procedures.allow_child_pair = nil;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	fused_narrow.batchers[0].procedures.allow_child_pair = stored_allow_child;
	accessor := &fused_narrow.accessors.records[sim.CONTACT_1_ONE_BODY_TYPE_ID];
	accessor_registration := accessor.registration;
	accessor.registration = .Missing;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	accessor.registration = accessor_registration;
	type_record := &fused_narrow.solver.registry.records[sim.CONTACT_1_ONE_BODY_TYPE_ID];
	type_registration := type_record.registration;
	type_record.registration = .Missing;
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	type_record.registration = type_registration;
	capsule_for_gate := sim.Capsule{radius=0.25, half_length=0.25};
	capsule_gate_shape, capsule_gate_status := sim.shape_registry_add(
		&fused_simulation.shapes, sim.CAPSULE_TYPE_ID, &capsule_for_gate,
	);
	testing.expect_value(t, capsule_gate_status, sim.Physics_Status.Ok);
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Missing,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Predecessor,
	);
	testing.expect_value(
		t, sim.shape_registry_remove(&fused_simulation.shapes, capsule_gate_shape),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, sim.narrow_phase_fused_route_state(
		fused_narrow, 1,
	),
		sim.Reference_State.Present,
	);
	testing.expect_value(
		t, sim.narrow_phase_collision_route_state(
		fused_narrow, 1,
	),
		sim.Narrow_Phase_Collision_Route.Box_Direct,
	);
	testing.expect_value(
		t, sim.simulation_apply_body_description(
		fused_simulation, fused_body, &fused_body_description,
	),
		sim.Physics_Status.Ok,
	);
	fused_narrow.results.memory[0].state = .Rejected;
	testing.expect_value(
		t, sim.simulation_timestep(fused_simulation, 1.0 / 60.0),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, fused_narrow.results.memory[0].state,
		sim.Narrow_Phase_Result_State.Rejected,
	);
	testing.expect_value(
		t, fused_narrow.pair_cache.mapping.count, 1,
	);
	second := fused_body_description;
	second.pose.position.x = 20;
	_, second_added := sim.simulation_add_body(fused_simulation, &second);
	_, second_fixed := sim.simulation_add_static(fused_simulation,
		&sim.Static_Description{pose={position={20, 0, 0}, orientation=math.quaternion_identity()}, shape=box_shape});
	if !testing.expect_value(t, second_added, sim.Physics_Status.Ok) ||
		!testing.expect_value(t, second_fixed, sim.Physics_Status.Ok) ||
		!testing.expect_value(t, sim.simulation_timestep(fused_simulation, 1.0/60.0), sim.Physics_Status.Ok)
	{
		return;
	}
	cache: ^sim.Pair_Cache = &fused_narrow.pair_cache;
	if !testing.expect_value(t, cache.mapping.count, 2)
	{
		return;
	}
	first: sim.Constraint_Handle = cache.mapping.values.memory[0].constraint_handle;
	survivor: sim.Constraint_Handle = cache.mapping.values.memory[1].constraint_handle;
	surviving_key: sim.Collidable_Pair = cache.mapping.keys.memory[1];
	cache.pair_freshness.memory[0], cache.pair_freshness.memory[1] = 7, 9;
	stale: sim.Constraint_Handle = {value=i32(cache.constraint_handle_to_pair.length)-1};
	saved: sim.Collision_Pair_Location = cache.constraint_handle_to_pair.memory[stale.value];
	cache.constraint_handle_to_pair.memory[stale.value] = cache.constraint_handle_to_pair.memory[first.value];
	sim.pair_cache_forget_active_constraint(cache, stale);
	cache.constraint_handle_to_pair.memory[stale.value] = saved;
	testing.expect_value(t, cache.mapping.count, 2);
	testing.expect_value(t, cache.mapping.values.memory[0].constraint_handle, first);
	if !testing.expect_value(t, sim.simulation_remove_constraint(fused_simulation, first), sim.Physics_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, cache.mapping.count, 1);
	testing.expect_value(t, sim.pair_cache_index_of(cache, surviving_key), 0);
	testing.expect_value(t, cache.mapping.values.memory[0].constraint_handle, survivor);
	testing.expect_value(t, cache.pair_freshness.memory[0], u8(9));
	testing.expect_value(t, cache.constraint_handle_to_pair.memory[survivor.value].pair, surviving_key);
	testing.expect_value(t, cache.constraint_handle_to_pair.memory[first.value],
		sim.Collision_Pair_Location{inactive_set_index=-1, inactive_pair_index=-1});
}
