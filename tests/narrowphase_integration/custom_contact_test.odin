package narrowphase_integration_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"
import "core:testing"
import "core:mem"
import sim "entasis:internal/simulation"

test_select_custom_constraint :: proc "contextless" (
	user_context: rawptr, a, b: sim.Collidable_Reference,
	manifold: ^sim.Manifold_Result, default_type_id: i32,
) -> i32
{
	_, _, _, _, _ = user_context, a, b, manifold, default_type_id;
	return sim.FIRST_CALLER_CONSTRAINT_TYPE_ID;
}

test_custom_contact_validate :: proc "contextless" (type_id: i32, description: rawptr) -> sim.Physics_Status
{
	if type_id != sim.FIRST_CALLER_CONSTRAINT_TYPE_ID || description == nil
	{
		return .Invalid_Description;
	}
	return sim.constraint_description_validate((^sim.Contact_1)(description));
}

test_custom_contact_build :: proc "contextless" (
	manifold: ^sim.Manifold_Result, body_count: int, material: sim.Contact_Material_Properties,
	target: rawptr, feature_ids: ^[sim.MAXIMUM_MANIFOLD_CONTACT_COUNT]i32,
) -> sim.Physics_Status
{
	return sim.contact_constraint_builtin_build(manifold, body_count, material, target, feature_ids);
}

@(test)
caller_registered_contact_accessor_uses_dense_dispatch :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	test_pool_prepare(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	memory_value, allocation_error := mem.alloc(size_of(sim.Simulation), align_of(sim.Simulation));
	if !testing.expect(t, allocation_error == nil && memory_value != nil)
	{
		return;
	}
	defer testing.expect_value(t, mem.free(memory_value), mem.Allocator_Error.None);
	simulation_value := (^sim.Simulation)(memory_value);
	simulation_value^ = {};
	callback_state := Narrow_Callback_State{
		margin_override=0.25, rejected_child=-1,
		allow_result=.Allow, configure_result=.Allow,
	};
	callbacks := sim.Narrow_Phase_Callbacks{
		initialize=test_narrow_initialize,
		allow=test_narrow_allow,
		allow_child=test_narrow_allow_child,
		configure=test_narrow_configure,
		configure_child=test_narrow_configure_child,
		dispose=test_narrow_dispose,
		select_constraint=test_select_custom_constraint,
		user_context=&callback_state,
	};
	description := test_simulation_description(&pool, callbacks);
	testing.expect_value(t, sim.simulation_create(simulation_value, &description).status, sim.Physics_Status.Ok);
	defer sim.simulation_destroy(simulation_value);
	builtin, lookup_status := sim.constraint_type_registry_lookup(
		&simulation_value.solver.registry,
		sim.CONTACT_1_TYPE_ID
	);
	testing.expect_value(t, lookup_status, sim.Physics_Status.Ok);
	custom_record := builtin^;
	custom_record.type_id = sim.FIRST_CALLER_CONSTRAINT_TYPE_ID;
	custom_record.validate_description = test_custom_contact_validate;
	custom_record.registration = .Missing;
	testing.expect_value(
		t, sim.solver_register_constraint_type(&simulation_value.solver, custom_record), sim.Physics_Status.Ok,
	);
	accessor := sim.Contact_Constraint_Accessor_Record{
		type_id=sim.FIRST_CALLER_CONSTRAINT_TYPE_ID,
		body_count=2,
		contact_count=1,
		kind=.Convex,
		build_description=test_custom_contact_build,
		impulse_offset=sim.contact_constraint_builtin_impulse_offset_convex,
	};
	testing.expect_value(
		t, sim.contact_constraint_accessors_register_custom(
		&simulation_value.narrow_phase.accessors, &simulation_value.solver, accessor,
	), sim.Physics_Status.Ok,
	);
	sphere := sim.Sphere{radius=1};
	shape, shape_status := sim.shape_registry_add(&simulation_value.shapes, sim.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, shape_status, sim.Physics_Status.Ok);
	body_a_description := test_body_description(shape, {0, 0, 0});
	body_b_description := test_body_description(shape, {1.5, 0, 0});
	body_a, status_a := sim.simulation_add_body(simulation_value, &body_a_description);
	body_b, status_b := sim.simulation_add_body(simulation_value, &body_b_description);
	testing.expect_value(t, status_a, sim.Physics_Status.Ok);
	testing.expect_value(t, status_b, sim.Physics_Status.Ok);
	testing.expect_value(t, sim.simulation_timestep(simulation_value, 1.0 / 60.0), sim.Physics_Status.Ok);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 1);
	handle := simulation_value.narrow_phase.pair_cache.mapping.values.memory[0].constraint_handle;
	location, resolve_status := sim.solver_resolve(&simulation_value.solver, handle);
	testing.expect_value(t, resolve_status, sim.Physics_Status.Ok);
	testing.expect_value(t, location.type_id, i32(sim.FIRST_CALLER_CONSTRAINT_TYPE_ID));
	// the generated caller-owned contact still recomputes its own coefficients
	testing.expect_value(t, simulation_value.solver.contact_coefficient_offsets.memory, nil);
	testing.expect_value(t, simulation_value.solver.contact_coefficients.memory, nil);
	contact_capture: Contact_View_Capture;
	testing.expect_value(
		t,
		sim.narrow_phase_try_extract_solver_contact_data(
		&simulation_value.narrow_phase, handle,
		capture_contact_view, &contact_capture,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(t, contact_capture.call_count, i32(1));
	testing.expect_value(
		t, contact_capture.view.type_id,
		i32(sim.FIRST_CALLER_CONSTRAINT_TYPE_ID),
	);
	testing.expect_value(
		t, contact_capture.view.kind,
		sim.Contact_Constraint_Kind.Convex,
	);
	testing.expect_value(t, contact_capture.view.body_count, i32(2));
	testing.expect_value(t, contact_capture.view.contact_count, i32(1));
	testing.expect_value(t, contact_capture.view.body_handles[0], body_a);
	testing.expect_value(t, contact_capture.view.body_handles[1], body_b);
	testing.expect_value(
		t, contact_capture.view.prestep_size,
		i32(size_of(sim.Contact_1)),
	);
	custom_prestep := (^sim.Contact_1)(
		&contact_capture.view.prestep[0],
	);
	testing.expect_value(
		t, custom_prestep.material.friction_coefficient, f32(0.7),
	);
	custom_type_record, custom_type_status :=
		sim.constraint_type_registry_lookup(
		&simulation_value.solver.registry,
		sim.FIRST_CALLER_CONSTRAINT_TYPE_ID,
	);
	testing.expect_value(t, custom_type_status, sim.Physics_Status.Ok);
	testing.expect_value(
		t, contact_capture.view.impulse_count,
		custom_type_record.impulse_bundle_size /
		i32(size_of(wide.F32x8)),
	);
	expect_contact_view_impulses_match_solver(
		t, simulation_value, handle, &contact_capture.view,
	);
	active_impulses := contact_capture.view.impulses;
	active_impulse_count := contact_capture.view.impulse_count;
	body_a_sleep, body_a_sleep_status := sim.bodies_get_description(
		&simulation_value.bodies, body_a,
	);
	body_b_sleep, body_b_sleep_status := sim.bodies_get_description(
		&simulation_value.bodies, body_b,
	);
	testing.expect_value(t, body_a_sleep_status, sim.Physics_Status.Ok);
	testing.expect_value(t, body_b_sleep_status, sim.Physics_Status.Ok);
	body_a_sleep.velocity = {};
	body_b_sleep.velocity = {};
	body_a_sleep.activity = {
		sleep_threshold=100,
		minimum_timestep_count_under_threshold=1,
	};
	body_b_sleep.activity = body_a_sleep.activity;
	testing.expect_value(
		t,
		sim.simulation_apply_body_description(
		simulation_value, body_a, &body_a_sleep,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t,
		sim.simulation_apply_body_description(
		simulation_value, body_b, &body_b_sleep,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(
		t, sim.simulation_timestep(simulation_value, 1.0 / 60.0),
		sim.Physics_Status.Ok,
	);
	active_location, active_status := sim.bodies_resolve(
		&simulation_value.bodies, body_a,
	);
	testing.expect_value(t, active_status, sim.Physics_Status.Ok);
	testing.expect_value(
		t, active_location.set_index,
		i32(sim.BODIES_ACTIVE_SET_INDEX),
	);
	pre_sleep_capture: Contact_View_Capture;
	testing.expect_value(
		t,
		sim.narrow_phase_try_extract_solver_contact_data(
		&simulation_value.narrow_phase, handle,
		capture_contact_view, &pre_sleep_capture,
	),
		sim.Physics_Status.Ok,
	);
	active_impulses = pre_sleep_capture.view.impulses;
	active_impulse_count = pre_sleep_capture.view.impulse_count;
	testing.expect_value(
		t, sim.simulation_timestep(simulation_value, 1.0 / 60.0),
		sim.Physics_Status.Ok,
	);
	sleeping_location, sleeping_status := sim.bodies_resolve(
		&simulation_value.bodies, body_a,
	);
	testing.expect_value(t, sleeping_status, sim.Physics_Status.Ok);
	testing.expect(t, sleeping_location.set_index > 0);
	testing.expect_value(
		t,
		sim.narrow_phase_try_extract_solver_contact_data(
		&simulation_value.narrow_phase, handle,
		capture_contact_view, &contact_capture,
	),
		sim.Physics_Status.Ok,
	);
	testing.expect_value(t, contact_capture.call_count, i32(2));
	testing.expect_value(
		t, contact_capture.view.type_id,
		i32(sim.FIRST_CALLER_CONSTRAINT_TYPE_ID),
	);
	testing.expect_value(
		t, contact_capture.view.impulse_count, active_impulse_count,
	);
	for impulse_index in 0 ..< int(active_impulse_count)
	{
		testing.expect_value(
			t, contact_capture.view.impulses[impulse_index],
			active_impulses[impulse_index],
		);
	}
	testing.expect_value(t, contact_capture.view.body_handles[0], body_a);
	testing.expect_value(t, contact_capture.view.body_handles[1], body_b);
	// inactive capture restores authored data and impulses before any new step
	sleeping_authored := (^sim.Contact_1)(&contact_capture.view.prestep[0])^;
	awake_body, awake_body_status := sim.bodies_get_description(&simulation_value.bodies, body_a);
	testing.expect_value(t, awake_body_status, sim.Physics_Status.Ok);
	awake_body.velocity = {linear={0.05, 0, 0}, angular={0.01, 0.02, 0.03}};
	awake_body.activity = {sleep_threshold=-1, minimum_timestep_count_under_threshold=32};
	testing.expect_value(
		t, sim.simulation_apply_body_description(simulation_value, body_a, &awake_body),
		sim.Physics_Status.Ok,
	);
	awakened_handles := [2]sim.Body_Handle{body_a, body_b};
	for body_handle in awakened_handles
	{
		awake_location, awake_status := sim.bodies_resolve(&simulation_value.bodies, body_handle);
		testing.expect_value(t, awake_status, sim.Physics_Status.Ok);
		testing.expect_value(t, awake_location.set_index, i32(sim.BODIES_ACTIVE_SET_INDEX));
	}
	awake_authored: sim.Contact_1;
	testing.expect_value(
		t, sim.solver_get_description_raw(
		&simulation_value.solver, handle, sim.FIRST_CALLER_CONSTRAINT_TYPE_ID,
		&awake_authored, size_of(awake_authored),
	), sim.Physics_Status.Ok,
	);
	testing.expect_value(t, awake_authored.contact_0, sleeping_authored.contact_0);
	testing.expect_value(t, awake_authored.offset_b, sleeping_authored.offset_b);
	testing.expect_value(t, awake_authored.normal, sleeping_authored.normal);
	testing.expect_value(t, awake_authored.material, sleeping_authored.material);
	awake_capture: Contact_View_Capture;
	testing.expect_value(
		t, sim.narrow_phase_try_extract_solver_contact_data(
		&simulation_value.narrow_phase, handle, capture_contact_view, &awake_capture,
	), sim.Physics_Status.Ok,
	);
	testing.expect_value(t, awake_capture.call_count, i32(1));
	testing.expect_value(t, awake_capture.view.type_id, i32(sim.FIRST_CALLER_CONSTRAINT_TYPE_ID));
	testing.expect_value(t, awake_capture.view.body_handles[0], body_a);
	testing.expect_value(t, awake_capture.view.body_handles[1], body_b);
	testing.expect_value(t, awake_capture.view.impulse_count, active_impulse_count);
	for impulse_index in 0 ..< int(active_impulse_count)
	{
		testing.expect_value(t, awake_capture.view.impulses[impulse_index], active_impulses[impulse_index]);
	}
	expect_contact_view_impulses_match_solver(t, simulation_value, handle, &awake_capture.view);
	testing.expect_value(t, sim.simulation_timestep(simulation_value, 1.0 / 60.0), sim.Physics_Status.Ok);
	testing.expect_value(t, sim.solver_reference_state(&simulation_value.solver, handle), sim.Reference_State.Present);
	testing.expect_value(
		t, sim.narrow_phase_try_extract_solver_contact_data(
		&simulation_value.narrow_phase, handle, capture_contact_view, &awake_capture,
	), sim.Physics_Status.Ok,
	);
	testing.expect_value(t, awake_capture.call_count, i32(2));
	testing.expect_value(t, awake_capture.view.type_id, i32(sim.FIRST_CALLER_CONSTRAINT_TYPE_ID));
	expect_contact_view_impulses_match_solver(t, simulation_value, handle, &awake_capture.view);
	for impulse_index in 0 ..< int(awake_capture.view.impulse_count)
	{
		testing.expect_value(t, math.math_check_f32(awake_capture.view.impulses[impulse_index]), math.Math_Check_Status.Ok);
	}
	// mix an authored builtin with the existing generated caller contact. the
	// builtin receives a cache while the caller record keeps its own layout
	authored_body_description: sim.Body_Description = test_body_description(shape, {50, 10, 0});
	authored_body, authored_body_status := sim.simulation_add_body(simulation_value, &authored_body_description);
	testing.expect_value(t, authored_body_status, sim.Physics_Status.Ok);
	authored_handles: [4]sim.Body_Handle = {authored_body, {}, {}, {}};
	authored_description: sim.Contact_1_One_Body = {
		contact_0={penetration_depth=0.05}, normal={0, 1, 0}, material=awake_authored.material,
	};
	authored_handle, authored_status := sim.simulation_add_constraint(simulation_value, &authored_handles, &authored_description);
	testing.expect_value(t, authored_status, sim.Physics_Status.Ok);
	testing.expect_value(t, sim.solver_solve_substep(&simulation_value.solver, 1.0 / 60.0, 4, .First), sim.Physics_Status.Ok);
	testing.expect(t, simulation_value.solver.contact_coefficients.length > 0);
	authored_readback: sim.Contact_1_One_Body;
	testing.expect_value(t, sim.simulation_get_constraint_description(simulation_value, authored_handle, &authored_readback), sim.Physics_Status.Ok);
	testing.expect_value(t, authored_readback, authored_description);
	for batch_index in 0 ..< int(simulation_value.solver.active_set.batch_count)
	{
		batch: ^sim.Constraint_Batch = &simulation_value.solver.active_set.batches.memory[batch_index];
		for block_index in int(batch.work_block_start) ..< int(batch.work_block_start + batch.work_block_count)
		{
			block: ^sim.Solver_Work_Block = &simulation_value.solver.work_blocks.memory[block_index];
			type_id: i32 = batch.type_batches.memory[block.type_batch_index].type_id;
			offset: i32 = simulation_value.solver.contact_coefficient_offsets.memory[block_index];
			if type_id == sim.FIRST_CALLER_CONSTRAINT_TYPE_ID
			{
				testing.expect_value(t, offset, i32(-1));
			}
			else
			{
				testing.expect_value(t, type_id, i32(sim.CONTACT_1_ONE_BODY_TYPE_ID));
				testing.expect(t, offset >= 0 && offset % 2 == 0);
			}
		}
	}
	testing.expect_value(t, sim.solver_reference_state(&simulation_value.solver, handle), sim.Reference_State.Present);
}
