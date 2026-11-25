package public_api_tests

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Filter_Callback_State :: struct
{
	pair_calls:  i32,
	child_calls: i32,
}

filter_test_pair :: proc "contextless" (
	user_context: rawptr,
	a, b: physics.Collidable_Reference,
) -> bool
{
	_, _ = a, b;
	state := (^Filter_Callback_State)(user_context);
	if state == nil
	{
		return false;
	}
	state.pair_calls += 1;
	return true;
}

filter_test_child :: proc "contextless" (
	user_context: rawptr,
	a, b: physics.Collidable_Reference,
	child_a, child_b: i32,
) -> bool
{
	_, _, _ = a, b, child_a;
	state := (^Filter_Callback_State)(user_context);
	if state == nil
	{
		return false;
	}
	state.child_calls += 1;
	return child_b != 7;
}

@(test)
layer_masks_and_matrix_are_symmetric_and_fail_closed :: proc(t: ^testing.T)
{
	layer_a, status_a := physics.collision_layer(2);
	layer_b, status_b := physics.collision_layer(9);
	testing.expect_value(t, status_a, physics.Status.Ok);
	testing.expect_value(t, status_b, physics.Status.Ok);
	_, invalid_status := physics.collision_layer(64);
	testing.expect_value(t, invalid_status, physics.Status.Invalid_Argument);

	mask := physics.layer_mask_none();
	mask = physics.layer_mask_add(mask, layer_b);
	testing.expect(t, physics.layer_mask_contains(mask, layer_b));
	testing.expect(t, !physics.layer_mask_contains(mask, layer_a));
	mask = physics.layer_mask_remove(mask, layer_b);
	testing.expect(t, !physics.layer_mask_contains(mask, layer_b));

	layer_rules := physics.layer_matrix_none();
	testing.expect(t, !physics.layer_matrix_allows(&layer_rules, layer_a, layer_b));
	testing.expect_value(
		t, physics.layer_matrix_allow(&layer_rules, layer_a, layer_b), physics.Status.Ok,
	);
	testing.expect(t, physics.layer_matrix_allows(&layer_rules, layer_a, layer_b));
	testing.expect(t, physics.layer_matrix_allows(&layer_rules, layer_b, layer_a));
	testing.expect_value(
		t, physics.layer_matrix_deny(&layer_rules, layer_b, layer_a), physics.Status.Ok,
	);
	testing.expect(t, !physics.layer_matrix_allows(&layer_rules, layer_a, layer_b));

	filter_a := physics.collision_filter(layer_a, physics.layer_mask(layer_b));
	filter_b := physics.collision_filter(layer_b, physics.layer_mask(layer_a));
	all_rules := physics.layer_matrix_all();
	testing.expect(t, physics.collision_filter_allows(filter_a, filter_b, &all_rules));
	filter_b.mask = physics.layer_mask_none();
	testing.expect(t, !physics.collision_filter_allows(filter_a, filter_b, &all_rules));
}

@(test)
default_material_combination_is_commutative_and_table_backed :: proc(t: ^testing.T)
{
	soft := physics.material(0.5, 2, physics.spring_settings(10, 0.5));
	stiff := physics.material(0.25, 4, physics.spring_settings(30, 1));
	combined_ab := physics.material_combine_default(soft, stiff);
	combined_ba := physics.material_combine_default(stiff, soft);
	testing.expect_value(t, combined_ab, combined_ba);
	testing.expect_value(t, combined_ab.friction, f32(0.125));
	testing.expect_value(t, combined_ab.maximum_recovery_velocity, f32(4));
	testing.expect_value(t, combined_ab.spring, stiff.spring);
	testing.expect_value(t, physics.material_validate(combined_ab), physics.Status.Ok);

	values := [2]physics.Material{soft, stiff};
	table := physics.material_table(values[:]);
	first_id, first_status := physics.material_id(0);
	second_id, second_status := physics.material_id(1);
	testing.expect_value(t, first_status, physics.Status.Ok);
	testing.expect_value(t, second_status, physics.Status.Ok);
	first, first_get := physics.material_table_get(table, first_id);
	second, second_get := physics.material_table_get(table, second_id);
	if testing.expect_value(t, first_get, physics.Status.Ok)
	{
		testing.expect_value(t, first^, soft);
	}
	if testing.expect_value(t, second_get, physics.Status.Ok)
	{
		testing.expect_value(t, second^, stiff);
	}
	_, missing := physics.material_table_get(table, physics.material_id_invalid());
	testing.expect_value(t, missing, physics.Status.Not_Found);
}

@(test)
layer_material_callbacks_use_one_dense_property_record_per_collidable :: proc(t: ^testing.T)
{
	properties: physics.Collision_Property_Table;
	if !testing.expect_value(t, physics.collision_property_init(&properties, 2, 0), physics.Status.Ok)
	{
		return;
	}
	defer physics.collision_property_destroy(&properties);

	layer_a, _ := physics.collision_layer(1);
	layer_b, _ := physics.collision_layer(2);
	material_a, _ := physics.material_id(0);
	material_b, _ := physics.material_id(1);
	materials := [2]physics.Material{
		physics.material(0.5, 2, physics.spring_settings(10, 0.5)),
		physics.material(0.25, 4, physics.spring_settings(30, 1)),
	};
	body_a := physics.Body_Handle{value=0};
	body_b := physics.Body_Handle{value=1};
	testing.expect_value(
		t,
		physics.collision_property_set_body(
		&properties, body_a,
		physics.collision_properties(
		physics.collision_filter(layer_a, physics.layer_mask(layer_b)), material_a,
	),
	),
		physics.Status.Ok,
	);
	testing.expect_value(
		t,
		physics.collision_property_set_body(
		&properties, body_b,
		physics.collision_properties(
		physics.collision_filter(layer_b, physics.layer_mask(layer_a)), material_b,
	),
	),
		physics.Status.Ok,
	);
	reference_a, _ := simulation.collidable_reference_body(.Dynamic, body_a);
	reference_b, _ := simulation.collidable_reference_body(.Dynamic, body_b);

	layer_rules := physics.layer_matrix_all();
	callback_state: Filter_Callback_State;
	policy := physics.layer_material_policy(
		&properties, &layer_rules, physics.material_table(materials[:]),
	);
	policy.pair_filter = filter_test_pair;
	policy.child_filter = filter_test_child;
	policy.user_context = &callback_state;
	callbacks := physics.narrow_policy_layers_materials(&policy);

	speculative_margin: f32;
	allow_result := callbacks.allow(
		callbacks.user_context, 0, reference_a, reference_b, &speculative_margin,
	);
	testing.expect_value(t, allow_result, physics.Collision_Testing_State.Allow);
	testing.expect_value(t, callback_state.pair_calls, i32(1));

	child_allow := callbacks.allow_child(
		callbacks.user_context, 0, reference_a, reference_b, 3, 4,
	);
	child_reject := callbacks.allow_child(
		callbacks.user_context, 4, reference_a, reference_b, 3, 7,
	);
	testing.expect_value(t, child_allow, physics.Collision_Testing_State.Allow);
	testing.expect_value(t, child_reject, physics.Collision_Testing_State.Reject);
	testing.expect_value(t, callback_state.child_calls, i32(2));

	manifold: physics.Manifold_Result;
	first_contact, second_contact: physics.Contact_Material;
	first_result := callbacks.configure(
		callbacks.user_context, 0, reference_a, reference_b, &manifold, &first_contact,
	);
	second_result := callbacks.configure(
		callbacks.user_context, 4, reference_a, reference_b, &manifold, &second_contact,
	);
	testing.expect_value(t, first_result, physics.Collision_Testing_State.Allow);
	testing.expect_value(t, second_result, physics.Collision_Testing_State.Allow);
	testing.expect_value(t, first_contact, second_contact);
	testing.expect_value(
		t, first_contact,
		physics.material_to_contact(physics.material_combine_default(materials[0], materials[1])),
	);
}

material_filter_body :: proc(
	world: ^physics.World,
	shape: physics.Shape_Handle,
	inertia: physics.Body_Inertia,
	position: physics.Vector3,
) -> (physics.Body_Handle, physics.Status)
{
	return physics.body_add(
		world,
		physics.body_dynamic(
		shape, inertia, physics.pose(position), {}, physics.body_activity(-1, 255),
	),
	);
}

@(test)
layer_policy_filters_real_contacts_and_accepts_after_idle_policy_change :: proc(t: ^testing.T)
{
	properties: physics.Collision_Property_Table;
	if !testing.expect_value(t, physics.collision_property_init(&properties, 4, 0), physics.Status.Ok)
	{
		return;
	}
	defer physics.collision_property_destroy(&properties);

	layer_a, _ := physics.collision_layer(3);
	layer_b, _ := physics.collision_layer(4);
	layer_rules := physics.layer_matrix_all();
	if !testing.expect_value(
		t, physics.layer_matrix_deny(&layer_rules, layer_a, layer_b), physics.Status.Ok,
	)
	{
		return;
	}
	materials := [1]physics.Material{physics.material_default()};
	policy := physics.layer_material_policy(
		&properties, &layer_rules, physics.material_table(materials[:]),
	);
	pose_policy := physics.uniform_gravity_policy({}, 0, 0);
	description := small_world_description();
	description.gravity = {};
	if !testing.expect_value(
		t,
		physics.world_description_set_callbacks(
		&description,
		physics.narrow_policy_layers_materials(&policy),
		physics.pose_policy_uniform(&pose_policy),
	),
		physics.Status.Ok,
	)
	{
		return;
	}

	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	shape_value := physics.sphere(1);
	shape, shape_status := physics.shape_add(&world, shape_value);
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return;
	}
	inertia, inertia_status := physics.shape_inertia(shape_value, 1);
	if !testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}
	body_a, body_a_status := material_filter_body(&world, shape, inertia, {0, 0, 0});
	body_b, body_b_status := material_filter_body(&world, shape, inertia, {1.5, 0, 0});
	if !testing.expect_value(t, body_a_status, physics.Status.Ok) ||
		!testing.expect_value(t, body_b_status, physics.Status.Ok)
	{
		return;
	}
	material_zero, _ := physics.material_id(0);
	testing.expect_value(
		t,
		physics.collision_property_set_body(
		&properties, body_a,
		physics.collision_properties(
		physics.collision_filter(layer_a, physics.layer_mask(layer_b)), material_zero,
	),
	),
		physics.Status.Ok,
	);
	testing.expect_value(
		t,
		physics.collision_property_set_body(
		&properties, body_b,
		physics.collision_properties(
		physics.collision_filter(layer_b, physics.layer_mask(layer_a)), material_zero,
	),
	),
		physics.Status.Ok,
	);

	testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok);
	count, count_status := physics.constraint_count(&world);
	testing.expect_value(t, count_status, physics.Status.Ok);
	testing.expect_value(t, count, 0);

	// policies may be changed while the world is idle. the next step accepts the
	// same broad-phase candidate and creates the contact constraint
	testing.expect_value(
		t, physics.layer_matrix_allow(&layer_rules, layer_a, layer_b), physics.Status.Ok,
	);
	testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok);
	count, count_status = physics.constraint_count(&world);
	testing.expect_value(t, count_status, physics.Status.Ok);
	testing.expect(t, count > 0);
}

@(test)
invalid_material_table_is_rejected_during_world_initialization :: proc(t: ^testing.T)
{
	invalid_materials := [1]physics.Material{
		physics.material(-1, 2, physics.spring_settings(30, 1)),
	};
	policy := physics.layer_material_policy(
		nil, nil, physics.material_table(invalid_materials[:]),
	);
	pose_policy := physics.uniform_gravity_policy();
	description := small_world_description();
	if !testing.expect_value(
		t,
		physics.world_description_set_callbacks(
		&description,
		physics.narrow_policy_layers_materials(&policy),
		physics.pose_policy_uniform(&pose_policy),
	),
		physics.Status.Ok,
	)
	{
		return;
	}
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, description), physics.Status.Invalid_Description);
}

@(test)
collision_property_specialization_preserves_dense_table_contract :: proc(t: ^testing.T)
{
	table: physics.Collision_Property_Table;
	if !testing.expect_value(t, physics.collision_property_init(&table, 1, 1), physics.Status.Ok)
	{
		return;
	}
	destroyed := false;
	defer if !destroyed
	{
		physics.collision_property_destroy(&table);
	}
	testing.expect_value(
		t, physics.collision_property_ensure_capacity(&table, 8, 8), physics.Status.Ok,
	);

	layer, _ := physics.collision_layer(5);
	value := physics.collision_properties(
		physics.collision_filter(layer, physics.layer_mask_all()),
		physics.material_id_invalid(),
	);
	body := physics.Body_Handle{value=3};
	static := physics.Static_Handle{value=3};
	body_reference, _ := simulation.collidable_reference_body(.Dynamic, body);
	static_reference, _ := simulation.collidable_reference_static(static);

	testing.expect_value(
		t, physics.collision_property_set_body(&table, body, value), physics.Status.Ok,
	);
	testing.expect_value(
		t, physics.collision_property_set_static(&table, static, value), physics.Status.Ok,
	);
	body_value, body_status := physics.collision_property_get_body(&table, body);
	static_value, static_status := physics.collision_property_get_static(&table, static);
	if testing.expect_value(t, body_status, physics.Status.Ok)
	{
		testing.expect_value(t, body_value^, value);
	}
	if testing.expect_value(t, static_status, physics.Status.Ok)
	{
		testing.expect_value(t, static_value^, value);
	}

	updated := value;
	updated.mask = physics.layer_mask(layer);
	testing.expect_value(
		t, physics.collision_property_set(&table, body_reference, updated), physics.Status.Ok,
	);
	generic_value, generic_status := physics.collision_property_get(&table, body_reference);
	if testing.expect_value(t, generic_status, physics.Status.Ok)
	{
		testing.expect_value(t, generic_value^, updated);
	}

	collidables := [2]physics.Collidable_Reference{body_reference, static_reference};
	values := [2]physics.Collision_Properties{value, updated};
	written, set_status := physics.collision_property_set_batch(
		&table, collidables[:], values[:],
	);
	testing.expect_value(t, written, 2);
	testing.expect_value(t, set_status, physics.Status.Ok);
	removed, remove_status := physics.collision_property_remove_batch(&table, collidables[:]);
	testing.expect_value(t, removed, 2);
	testing.expect_value(t, remove_status, physics.Status.Ok);

	testing.expect_value(
		t, physics.collision_property_set_body(&table, body, value), physics.Status.Ok,
	);
	testing.expect_value(t, physics.collision_property_remove_body(&table, body), physics.Status.Ok);
	testing.expect_value(
		t, physics.collision_property_set_static(&table, static, value), physics.Status.Ok,
	);
	testing.expect_value(
		t, physics.collision_property_remove_static(&table, static), physics.Status.Ok,
	);
	testing.expect_value(
		t, physics.collision_property_set(&table, body_reference, value), physics.Status.Ok,
	);
	testing.expect_value(
		t, physics.collision_property_remove(&table, body_reference), physics.Status.Ok,
	);
	testing.expect_value(t, physics.collision_property_clear(&table), physics.Status.Ok);

	invalid := value;
	invalid.layer = physics.Collision_Layer(64);
	testing.expect_value(
		t, physics.collision_properties_validate(invalid), physics.Status.Invalid_Description,
	);
	testing.expect_value(
		t, physics.collision_property_set_body(&table, body, invalid),
		physics.Status.Invalid_Description,
	);

	testing.expect_value(t, physics.collision_property_destroy(&table), physics.Status.Ok);
	destroyed = true;
}
