package narrowphase_integration_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"
import "core:testing"
import "core:simd"
import sim "entasis:internal/simulation"

Narrow_Callback_State :: struct
{
	allow_count:          i32,
	configure_count:      i32,
	allow_child_count:    i32,
	configure_child_count: i32,
	margin_before:        f32,
	margin_override:      f32,
	preserve_margin:      sim.Reference_State,
	rejected_child:       i32,
	allow_result:         sim.Collision_Testing_State,
	configure_result: sim.Collision_Testing_State,
	body_pair_allow_a:     sim.Collidable_Reference,
	body_pair_allow_b:     sim.Collidable_Reference,
	body_pair_configure_a: sim.Collidable_Reference,
	body_pair_configure_b: sim.Collidable_Reference,
	body_pair_allow_count: i32,
	body_pair_configure_count: i32,
}

Contact_View_Capture :: struct
{
	view:       sim.Contact_Constraint_Data_View,
	call_count: i32,
}

capture_contact_view :: proc "contextless" (
	user_context: rawptr,
	view: ^sim.Contact_Constraint_Data_View,
)
{
	capture := (^Contact_View_Capture)(user_context);
	capture.view = view^;
	capture.call_count += 1;
}

expect_contact_view_impulses_match_solver :: proc(
	t: ^testing.T, simulation_value: ^sim.Simulation,
	handle: sim.Constraint_Handle,
	view: ^sim.Contact_Constraint_Data_View,
)
{
	location, resolve_status := sim.solver_resolve(
		&simulation_value.solver, handle,
	);
	testing.expect_value(t, resolve_status, sim.Physics_Status.Ok);
	batch := &simulation_value.solver.active_set.batches.memory[location.batch_index];
	type_batch := &batch.type_batches.memory[
		batch.type_id_to_batch_index[location.type_id]
	];
	impulse_vectors := ([^]wide.F32x8)(
		sim.type_batch_impulse_bundle(
		type_batch, int(location.index_in_type_batch),
	),
	);
	lane := int(location.index_in_type_batch) % wide.PRODUCTION_LANE_COUNT;
	for impulse_index in 0 ..< int(view.impulse_count)
	{
		testing.expect_value(
			t, view.impulses[impulse_index],
			simd.extract(impulse_vectors[impulse_index], lane),
		);
	}
}

test_pool_prepare :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool)
{
	testing.expect_value(t, memory.buffer_pool_initialize(pool, 256), memory.Memory_Status.Ok);
	for power in 0 ..= 22
	{
		testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(pool, 524288, power), memory.Memory_Status.Ok);
	}
}

test_narrow_initialize :: proc "contextless" (
	user_context: rawptr, simulation_value: ^sim.Simulation,
) -> sim.Physics_Status
{
	_ = simulation_value;
	if user_context == nil
	{
		return .Invalid_Argument;
	}
	return .Ok;
}

test_narrow_allow :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: sim.Collidable_Reference, speculative_margin: ^f32,
) -> sim.Collision_Testing_State
{
	_ = worker_index;
	state := (^Narrow_Callback_State)(user_context);
	state.allow_count += 1;
	if sim.collidable_reference_mobility(a) != .Static &&
		sim.collidable_reference_mobility(b) != .Static
	{
		state.body_pair_allow_a = a;
		state.body_pair_allow_b = b;
		state.body_pair_allow_count += 1;
	}
	state.margin_before = speculative_margin^;
	if state.preserve_margin != .Present
	{
		speculative_margin^ = state.margin_override;
	}
	return state.allow_result;
}

test_narrow_allow_child :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: sim.Collidable_Reference, child_a, child_b: int,
) -> sim.Collision_Testing_State
{
	_, _, _ = worker_index, a, b;
	state := (^Narrow_Callback_State)(user_context);
	state.allow_child_count += 1;
	if child_b == int(state.rejected_child)
	{
		return .Reject;
	}
	return .Allow;
}

test_narrow_configure :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: sim.Collidable_Reference,
	manifold: ^sim.Manifold_Result, material: ^sim.Contact_Material_Properties,
) -> sim.Collision_Testing_State
{
	_, _ = worker_index, manifold;
	state := (^Narrow_Callback_State)(user_context);
	state.configure_count += 1;
	if sim.collidable_reference_mobility(a) != .Static &&
		sim.collidable_reference_mobility(b) != .Static
	{
		state.body_pair_configure_a = a;
		state.body_pair_configure_b = b;
		state.body_pair_configure_count += 1;
	}
	material^ = {
		friction_coefficient=0.7,
		spring_settings={angular_frequency=30, twice_damping_ratio=2},
		maximum_recovery_velocity=2,
	};
	return state.configure_result;
}

test_narrow_configure_child :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: sim.Collidable_Reference,
	child_a, child_b: int, manifold: ^sim.Convex_Contact_Manifold,
) -> sim.Collision_Testing_State
{
	_, _, _, _, _ = worker_index, a, b, child_a, child_b;
	state := (^Narrow_Callback_State)(user_context);
	state.configure_child_count += 1;
	for contact_index in 0 ..< int(manifold.count)
	{
		manifold.contacts[contact_index].feature_id = 77;
	}
	return .Allow;
}

test_narrow_dispose :: proc "contextless" (user_context: rawptr)
{
	_ = user_context;
}

test_simulation_description :: proc(
	pool: ^memory.Buffer_Pool, callbacks: sim.Narrow_Phase_Callbacks,
) -> sim.Simulation_Create_Description
{
	description := sim.simulation_create_description_default(pool);
	description.allocation_sizes = {
		bodies=32, statics=32, inactive_body_sets=8, shapes_per_type=8,
		constraints=64, constraint_batches=8, initial_constraints_per_type_batch=8,
		minimum_constraints_per_body=8, broad_phase_candidates=128, pairs=128,
		inactive_pairs=64, pending_pairs_per_worker=64, workers=1,
	};
	description.narrow_callbacks = callbacks;
	description.use_default_narrow = .Missing;
	description.default_pose_context.gravity = {};
	description.profiling = .Enabled;
	return description;
}

expect_narrow_pair_results_equal :: proc(
	t: ^testing.T,
	actual, expected: ^sim.Narrow_Phase_Pair_Result,
)
{
	testing.expect_value(t, actual.state, expected.state);
	if actual.state != .Accepted
	{
		return;
	}
	testing.expect_value(t, actual.material, expected.material);
	testing.expect_value(t, actual.manifold.kind, expected.manifold.kind);
	if actual.manifold.kind == .Convex
	{
		testing.expect_value(t, actual.manifold.convex, expected.manifold.convex);
	}
	else
	{
		testing.expect_value(t, actual.manifold.nonconvex, expected.manifold.nonconvex);
	}
}

test_body_description :: proc(shape: sim.Typed_Index, position: math.Vector3) -> sim.Body_Description
{
	return {
		pose={orientation=math.quaternion_identity(), position=position},
		local_inertia={inverse_inertia_tensor={1, 0, 1, 0, 0, 1}, inverse_mass=1},
		collidable={shape=shape, maximum_speculative_margin=0.25},
		activity={sleep_threshold=0.001, minimum_timestep_count_under_threshold=255},
	};
}
