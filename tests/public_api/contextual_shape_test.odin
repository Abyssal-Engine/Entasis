package public_api_tests

import math "entasis:math"
import memory "entasis:memory"

import "base:runtime"
import "core:mem"
import "core:sync"
import "core:testing"
import "core:thread"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Contextual_Child_Forwarding :: enum u8
{
	Local,
	Forward,
}

Contextual_Compound_Kind :: enum u8
{
	Small,
	Big,
}

Contextual_Shape_State :: struct
{
	scale: f32,
	calls: [6]i32,
	failure: physics.Status,
	bounds_failure_call: i32,
	child: physics.Shape_Handle,
	forward_child: Contextual_Child_Forwarding,
}

contextual_shape_bounds_test :: proc "contextless" (
	user_context, shape: rawptr, orientation: ^math.Quaternion,
	access: physics.Shape_Access, result: ^simulation.Shape_Bounds,
) -> physics.Status
{
	state: ^Contextual_Shape_State = (^Contextual_Shape_State)(user_context);
	bounds_call: i32 = sync.atomic_add_explicit(&state.calls[0], 1, .Relaxed) + 1;
	if state.failure != .Ok && (state.bounds_failure_call == 0 || bounds_call == state.bounds_failure_call)
	{
		result.max = {123, 123, 123};
		return state.failure;
	}
	if state.forward_child == .Forward
	{
		value: simulation.Shape_Access_Value;
		status: simulation.Physics_Status;
		value, status = physics.shape_access_resolve(access, state.child);
		if status != .Ok || value.data == nil || value.size <= 0
		{
			return .Not_Found;
		}
		result^, status = physics.shape_access_compute_bounds(access, state.child, orientation^);
		return status;
	}
	sphere: physics.Sphere = physics.sphere((^Custom_Sphere)(shape).radius * state.scale);
	if simulation.sphere_validate(sphere) != .Ok
	{
		return .Invalid_Description;
	}
	result^ = simulation.sphere_bounds(sphere, orientation^);
	return .Ok;
}

contextual_shape_inertia_test :: proc "contextless" (
	user_context, shape: rawptr, mass: f32, access: physics.Shape_Access, result: ^simulation.Body_Inertia,
) -> physics.Status
{
	state: ^Contextual_Shape_State = (^Contextual_Shape_State)(user_context);
	sync.atomic_add_explicit(&state.calls[1], 1, .Relaxed);
	if state.failure != .Ok
	{
		result.inverse_mass = 123;
		return state.failure;
	}
	if state.forward_child == .Forward
	{
		value: simulation.Body_Inertia;
		status: simulation.Physics_Status;
		value, status = physics.shape_access_compute_inertia(access, state.child, mass);
		result^ = value;
		return status;
	}
	value: simulation.Body_Inertia;
	status: simulation.Physics_Status;
	value, status = simulation.sphere_inertia(physics.sphere((^Custom_Sphere)(shape).radius * state.scale), mass);
	result^ = value;
	return status;
}

contextual_shape_ray_test :: proc "contextless" (
	user_context, shape: rawptr, pose: ^simulation.Rigid_Pose, ray: ^simulation.Tree_Ray,
	access: physics.Shape_Access, result: ^simulation.Shape_Ray_Hit,
) -> physics.Status
{
	state: ^Contextual_Shape_State = (^Contextual_Shape_State)(user_context);
	sync.atomic_add_explicit(&state.calls[2], 1, .Relaxed);
	if state.failure != .Ok
	{
		result.state = .Present;
		return state.failure;
	}
	if state.forward_child == .Forward
	{
		value: simulation.Shape_Ray_Hit;
		status: simulation.Physics_Status;
		value, status = physics.shape_access_ray_test(access, state.child, pose^, ray^);
		result^ = value;
		return status;
	}
	value: simulation.Shape_Ray_Hit;
	status: simulation.Physics_Status;
	value, status = simulation.sphere_ray_test(physics.sphere((^Custom_Sphere)(shape).radius * state.scale), pose^, ray^);
	result^ = value;
	return status;
}

contextual_shape_support_test :: proc "contextless" (
	user_context, shape: rawptr, direction: ^math.Vector3,
	access: physics.Shape_Access, result: ^math.Vector3,
) -> physics.Status
{
	state: ^Contextual_Shape_State = (^Contextual_Shape_State)(user_context);
	sync.atomic_add_explicit(&state.calls[3], 1, .Relaxed);
	if state.failure != .Ok
	{
		result^ = {123, 123, 123};
		return state.failure;
	}
	if state.forward_child == .Forward
	{
		value: math.Vector3;
		status: simulation.Physics_Status;
		value, status = physics.shape_access_support(access, state.child, direction^);
		result^ = value;
		return status;
	}
	value: math.Vector3;
	status: simulation.Physics_Status;
	value, status = simulation.sphere_support(physics.sphere((^Custom_Sphere)(shape).radius * state.scale), direction^);
	result^ = value;
	return status;
}

contextual_shape_sweep_support_test :: proc "contextless" (
	user_context, shape: rawptr, direction: ^math.Vector3,
	access: physics.Shape_Access, result: ^math.Vector3,
) -> physics.Status
{
	state: ^Contextual_Shape_State = (^Contextual_Shape_State)(user_context);
	sync.atomic_add_explicit(&state.calls[4], 1, .Relaxed);
	if state.forward_child == .Forward
	{
		value: math.Vector3;
		status: simulation.Physics_Status;
		value, status = physics.shape_access_sweep_support(access, state.child, direction^);
		result^ = value;
		return status;
	}
	value: math.Vector3;
	status: simulation.Physics_Status;
	value, status = simulation.sphere_support(physics.sphere((^Custom_Sphere)(shape).radius * state.scale), direction^);
	result^ = value;
	return status;
}

contextual_shape_dispose_test :: proc "contextless" (
	user_context, shape: rawptr, access: physics.Shape_Access, pool: ^memory.Buffer_Pool,
) -> physics.Status
{
	_ = shape;
	_ = access;
	_ = pool;
	state: ^Contextual_Shape_State = (^Contextual_Shape_State)(user_context);
	sync.atomic_add_explicit(&state.calls[5], 1, .Relaxed);
	return state.failure;
}

contextual_sphere_registration :: proc "contextless" (
	state: ^Contextual_Shape_State,
) -> physics.Contextual_Custom_Shape_Registration
{
	return physics.custom_shape_registration_contextual(Custom_Sphere, .Convex, state,
		contextual_shape_bounds_test, contextual_shape_inertia_test, contextual_shape_ray_test,
		contextual_shape_support_test, contextual_shape_sweep_support_test, contextual_shape_dispose_test);
}

contextual_sphere_add :: proc (
	t: ^testing.T, world: ^physics.World, state: ^Contextual_Shape_State,
) -> (physics.Shape_Handle, physics.Shape_Type_ID, physics.Status)
{
	registration: physics.Contextual_Custom_Shape_Registration = contextual_sphere_registration(state);
	type_id: physics.Shape_Type_ID;
	status: physics.Status;
	type_id, status = physics.custom_shape_register_contextual(world, registration);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return {}, {}, status;
	}
	// the registered table must not reference this stack descriptor
	registration.bounds = nil;
	registration.user_context = nil;
	handle: physics.Shape_Handle;
	add_status: physics.Status;
	handle, add_status = physics.custom_shape_add(world, type_id, &Custom_Sphere{1});
	testing.expect_value(t, add_status, physics.Status.Ok);
	return handle, type_id, add_status;
}

@(test)
contextual_shapes_copy_tables_and_keep_world_bindings_independent :: proc(t: ^testing.T)
{
	worlds: [2]physics.World;
	states: [2]Contextual_Shape_State = [2]Contextual_Shape_State{{scale=1}, {scale=2}};
	types: [2]physics.Shape_Type_ID;
	defer for &world in worlds
	{
		_ = physics.world_destroy(&world);
	}
	for &world, i in worlds
	{
		if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
		{
			return;
		}
		handle: physics.Shape_Handle;
		type_id: physics.Shape_Type_ID;
		ok: physics.Status;
		handle, type_id, ok = contextual_sphere_add(t, &world, &states[i]);
		if ok != .Ok
		{
			return;
		}
		types[i] = type_id;
		info: physics.Shape_Info;
		status: physics.Status;
		info, status = physics.shape_inspect(&world, handle);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, info.value_size, size_of(Custom_Sphere));
		testing.expect_value(t, info.value_alignment, align_of(Custom_Sphere));
		bounds: physics.Shape_Bounds;
		bounds_status: physics.Status;
		bounds, bounds_status = physics.shape_bounds(&world, handle);
		testing.expect_value(t, bounds_status, physics.Status.Ok);
		testing.expect_value(t, bounds.max.x, states[i].scale);
		registry: ^simulation.Shape_Registry = contextual_shape_test_registry(&world);
		inertia: simulation.Body_Inertia;
		inertia_status: simulation.Physics_Status;
		inertia, inertia_status = simulation.shape_registry_compute_inertia(registry, handle, 2);
		expected: simulation.Body_Inertia;
		expected, _ = simulation.sphere_inertia(physics.sphere(states[i].scale), 2);
		testing.expect_value(t, inertia_status, physics.Status.Ok);
		testing.expect_value(t, inertia, expected);
		support: math.Vector3;
		support_status: simulation.Physics_Status;
		support, support_status = simulation.shape_registry_support(registry, handle, {1, 0, 0});
		testing.expect_value(t, support_status, physics.Status.Ok);
		testing.expect_value(t, support, math.Vector3{states[i].scale, 0, 0});
		ray: physics.Shape_Ray_Hit;
		ray_status: physics.Status;
		ray, ray_status = physics.shape_ray(&world, handle, physics.pose(), {origin={-5, 0, 0}, direction={1, 0, 0}, maximum_t=10});
		testing.expect_value(t, ray_status, physics.Status.Ok);
		testing.expect_value(t, ray.t, 5-states[i].scale);
	}
	testing.expect_value(t, types[0], types[1]);
}

@(test)
contextual_shapes_reject_invalid_tables_layouts_and_late_registration :: proc(t: ^testing.T)
{
	world: physics.World;
	state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer _ = physics.world_destroy(&world);
	initial: physics.Shape_Type_ID;
	initial, _ = physics.custom_shape_next_type_id(&world);
	for invalid in 0 ..< 13
	{
		bad: physics.Contextual_Custom_Shape_Registration = contextual_sphere_registration(&state);
		switch invalid
		{
			case 0: bad.bounds = nil;
			case 1: bad.inertia = nil;
			case 2: bad.ray = nil;
			case 3: bad.support = nil;
			case 4: bad.sweep_support = nil;
			case 5: bad.dispose = nil;
			case 6: bad.size = 0;
			case 7: bad.alignment = 0;
			case 8: bad.alignment = 3;
			case 9: bad.alignment = 256;
			case 10: bad.size = max(int);
			case 11: bad.expected_type_id = physics.Shape_Type_ID(int(initial)+1);
			case 12: bad.batch_type = cast(physics.Shape_Batch_Type)255;
		}
		id: physics.Shape_Type_ID;
		status: physics.Status;
		id, status = physics.custom_shape_register_contextual(&world, bad);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, id, physics.SHAPE_TYPE_INVALID);
		next: physics.Shape_Type_ID;
		next, _ = physics.custom_shape_next_type_id(&world);
		testing.expect_value(t, next, initial);
	}
	testing.expect_value(t, physics.world_step(&world, 1.0/60.0), physics.Status.Ok);
	status: physics.Status;
	_, status = physics.custom_shape_register_contextual(&world, contextual_sphere_registration(&state));
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
}

@(test)
contextual_shapes_keep_full_type_capacity_and_allow_native_neighbors :: proc(t: ^testing.T)
{
	world: physics.World;
	state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer _ = physics.world_destroy(&world);
	for expected in physics.BUILT_IN_SHAPE_TYPE_COUNT ..< physics.MAXIMUM_SHAPE_TYPE_COUNT
	{
		id: physics.Shape_Type_ID;
		status: physics.Status;
		if expected & 1 == 0
		{
			id, status = physics.custom_shape_register_contextual(&world, contextual_sphere_registration(&state));
		}
		else
		{
			id, status = physics.custom_shape_register(&world, physics.custom_shape_registration(Custom_Sphere, .Convex,
					custom_sphere_bounds, custom_sphere_inertia, custom_sphere_ray, custom_sphere_support));
		}
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, int(id), expected);
	}
	status: physics.Status;
	_, status = physics.custom_shape_register_contextual(&world, contextual_sphere_registration(&state));
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
}

@(test)
contextual_shapes_callback_errors_do_not_publish_partial_results :: proc(t: ^testing.T)
{
	world: physics.World;
	state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer _ = physics.world_destroy(&world);
	handle: physics.Shape_Handle;
	ok: physics.Status;
	handle, _, ok = contextual_sphere_add(t, &world, &state);
	if ok != .Ok
	{
		return;
	}
	registry: ^simulation.Shape_Registry = contextual_shape_test_registry(&world);
	state.failure = .Invalid_Description;
	bounds: physics.Shape_Bounds;
	bs: physics.Status;
	bounds, bs = physics.shape_bounds(&world, handle);
	inertia: simulation.Body_Inertia;
	is: simulation.Physics_Status;
	inertia, is = simulation.shape_registry_compute_inertia(registry, handle, 1);
	ray: physics.Shape_Ray_Hit;
	rs: physics.Status;
	ray, rs = physics.shape_ray(&world, handle, physics.pose(), {origin={-5, 0, 0}, direction={1, 0, 0}, maximum_t=10});
	support: math.Vector3;
	ss: simulation.Physics_Status;
	support, ss = simulation.shape_registry_support(registry, handle, {1, 0, 0});
	testing.expect_value(t, bs, state.failure);
	testing.expect_value(t, is, state.failure);
	testing.expect_value(t, rs, state.failure);
	testing.expect_value(t, ss, state.failure);
	testing.expect_value(t, bounds, simulation.Shape_Bounds{});
	testing.expect_value(t, inertia, simulation.Body_Inertia{});
	testing.expect_value(t, ray.state, simulation.Reference_State.Missing);
	testing.expect_value(t, support, math.Vector3{});
	testing.expect_value(t, physics.shape_remove(&world, handle), state.failure);
	inspect_status: physics.Status;
	_, inspect_status = physics.shape_inspect(&world, handle);
	testing.expect_value(t, inspect_status, physics.Status.Ok);
	state.failure = .Ok;
	testing.expect_value(t, physics.shape_remove(&world, handle), physics.Status.Ok);
	testing.expect_value(t, physics.shape_remove(&world, handle), physics.Status.Not_Found);
	testing.expect_value(t, state.calls[5], i32(2));

	state = {scale=1};
	query_shape: physics.Shape_Handle;
	query_type: physics.Shape_Type_ID;
	query_shape, query_type, ok = contextual_sphere_add(t, &world, &state);
	if ok != .Ok
	{
		return;
	}
	query_context: physics.Query_Context;
	if !testing.expect_value(t, physics.query_context_init(&query_context, &world), physics.Status.Ok)
	{
		return;
	}
	defer _ = physics.query_context_destroy(&query_context);
	hits: [2]physics.Overlap_Hit;
	count: int;
	status: physics.Status;
	for route in 0..<2
	{
		for failure_call in ([2]i32{0, 2})
		{
			state.calls = {};
			state.failure = .Ok if failure_call == 0 else .Invalid_Description;
			state.bounds_failure_call = failure_call;
			if route == 0
			{
				count, status = physics.overlap_all(&world, query_shape, physics.pose(), hits[:]);
			}
			else
			{
				count, status = physics.overlap_all_with_context(&query_context, query_shape, physics.pose(), hits[:]);
			}
			testing.expect_value(t, count, 0);
			testing.expect_value(t, status, state.failure);
			testing.expect_value(t, state.calls[0], i32(2));
		}
	}

	simulation_value: ^physics.Simulation;
	simulation_value, ok = physics.world_borrow_simulation(&world);
	testing.expect_value(t, ok, physics.Status.Ok);
	low_hits: [2]simulation.Overlap_Query_Hit;
	collector: simulation.Overlap_Query_Collector = {hits={memory=&low_hits[0], length=2, id=-1}};
	resolver_context: simulation.Query_Buffer_Target_Context;
	resolver: simulation.Query_Target_Resolver = {user_context=&resolver_context, resolve=simulation.query_buffer_target_resolve};
	invalid_batcher: simulation.Query_Overlap_Batcher;
	state.calls = {};
	state.failure = .Invalid_Description;
	state.bounds_failure_call = 1;
	status = simulation.query_overlap_resolved(query_shape, physics.pose(), &simulation_value.broad_phase.active_tree,
		resolver, registry, &simulation_value.collision_tasks, &collector, simulation_value.pool, &invalid_batcher);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, collector.count, 0);
	testing.expect_value(t, state.calls[0], i32(1));
	state.calls = {};
	state.failure = .Ok;
	status = simulation.query_overlap_resolved(query_shape, physics.pose(), &simulation_value.broad_phase.active_tree,
		resolver, registry, &simulation_value.collision_tasks, &collector, simulation_value.pool, &invalid_batcher);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, state.calls[0], i32(1));
	state.calls = {};
	state.failure = .Invalid_Description;
	status = simulation.query_overlap_resolved(handle, physics.pose(), &simulation_value.broad_phase.active_tree,
		resolver, registry, &simulation_value.collision_tasks, &collector, simulation_value.pool, &invalid_batcher);
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect_value(t, state.calls[0], i32(0));
	state.failure = .Ok;
	state.bounds_failure_call = 0;

	_, status = physics.collision_task_register(&world, physics.collision_task_convex(
		query_type, physics.SHAPE_TYPE_SPHERE, 16, .Sphere, custom_sphere_builtin_pair, custom_sphere_pair_wide,
	));
	testing.expect_value(t, status, physics.Status.Ok);
	target_shape: physics.Shape_Handle;
	target_shape, status = physics.shape_add(&world, physics.sphere(1));
	testing.expect_value(t, status, physics.Status.Ok);
	active_body: physics.Body_Handle;
	active_body, status = physics.body_add(&world, physics.body_kinematic(target_shape, physics.pose({0.5, 0, 0}), {}, physics.body_activity(-1, 255)));
	testing.expect_value(t, status, physics.Status.Ok);
	static_body: physics.Static_Handle;
	static_body, status = physics.static_add(&world, physics.static_body(target_shape, physics.pose({-0.5, 0, 0})), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	active_reference, static_reference: physics.Collidable_Reference;
	active_reference, status = physics.body_collidable_reference(&world, active_body);
	testing.expect_value(t, status, physics.Status.Ok);
	static_reference, status = physics.static_collidable_reference(&world, static_body);
	testing.expect_value(t, status, physics.Status.Ok);
	previous_pool: ^memory.Buffer_Pool = simulation_value.query_overlap_batcher.collision.traversal_pool;
	for route in 0..<2
	{
		for failure_call in ([3]i32{0, 1, 2})
		{
			state.calls = {};
			state.failure = .Ok if failure_call == 0 else .Invalid_Description;
			state.bounds_failure_call = failure_call;
			if route == 0
			{
				count, status = physics.overlap_all(&world, query_shape, physics.pose(), hits[:]);
			}
			else
			{
				count, status = physics.overlap_all_with_context(&query_context, query_shape, physics.pose(), hits[:]);
			}
			expected_count: int = 2 if failure_call == 0 else int(failure_call - 1);
			testing.expect_value(t, count, expected_count);
			testing.expect_value(t, status, state.failure);
			testing.expect_value(t, state.calls[0], i32(1) if failure_call == 1 else i32(2));
			if count > 0
			{
				testing.expect_value(t, hits[0].collidable, active_reference);
			}
			if count == 2
			{
				testing.expect_value(t, hits[1].collidable, static_reference);
			}
			testing.expect_value(t, simulation_value.query_overlap_batcher.collision.traversal_pool, previous_pool);
		}
		state.calls = {};
		state.failure = .Invalid_Description;
		state.bounds_failure_call = 2;
		if route == 0
		{
			count, status = physics.overlap_all(&world, query_shape, physics.pose(), hits[:0]);
		}
		else
		{
			count, status = physics.overlap_all_with_context(&query_context, query_shape, physics.pose(), hits[:0]);
		}
		testing.expect_value(t, count, 0);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, state.calls[0], i32(2));
	}
	state.calls = {};
	collector.count = 0;
	status = simulation.simulation_overlap_query(simulation_value, query_shape, physics.pose(), &collector, simulation_value.pool);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, collector.count, 1);
	testing.expect_value(t, low_hits[0].target_id, i32(active_reference.packed));
	testing.expect_value(t, state.calls[0], i32(2));
	testing.expect_value(t, simulation_value.query_overlap_batcher.collision.traversal_pool, previous_pool);
	state.failure = .Ok;
	state.bounds_failure_call = 0;
}

@(test)
contextual_shapes_child_scope_handles_native_and_contextual_values :: proc(t: ^testing.T)
{
	world: physics.World;
	states: [2]Contextual_Shape_State = [2]Contextual_Shape_State{{scale=2}, {scale=1, forward_child=.Forward}};
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer _ = physics.world_destroy(&world);
	child: physics.Shape_Handle;
	child_ok: physics.Status;
	child, _, child_ok = contextual_sphere_add(t, &world, &states[0]);
	parent: physics.Shape_Handle;
	parent_ok: physics.Status;
	parent, _, parent_ok = contextual_sphere_add(t, &world, &states[1]);
	if child_ok != .Ok || parent_ok != .Ok
	{
		return;
	}
	native_child: physics.Shape_Handle;
	native_child, _ = physics.shape_add(&world, physics.sphere(2));
	registry: ^simulation.Shape_Registry = contextual_shape_test_registry(&world);
	for selected in ([2]physics.Shape_Handle{native_child, child})
	{
		states[1].child = selected;
		bounds: physics.Shape_Bounds;
		bs: physics.Status;
		bounds, bs = physics.shape_bounds(&world, parent);
		testing.expect_value(t, bs, physics.Status.Ok);
		testing.expect_value(t, bounds.max.x, f32(2));
		inertia: simulation.Body_Inertia;
		is: simulation.Physics_Status;
		inertia, is = simulation.shape_registry_compute_inertia(registry, parent, 1);
		expected: simulation.Body_Inertia;
		expected, _ = simulation.sphere_inertia(physics.sphere(2), 1);
		testing.expect_value(t, is, physics.Status.Ok);
		testing.expect_value(t, inertia, expected);
		support: math.Vector3;
		ss: simulation.Physics_Status;
		support, ss = simulation.shape_registry_support(registry, parent, {1, 0, 0});
		testing.expect_value(t, ss, physics.Status.Ok);
		testing.expect_value(t, support.x, f32(2));
		// test-only borrowed scope permits checking the distinct sweep callback
		sweep: math.Vector3;
		sws: simulation.Physics_Status;
		sweep, sws = simulation.shape_access_sweep_support(simulation.Shape_Access(registry), parent, {1, 0, 0});
		testing.expect_value(t, sws, physics.Status.Ok);
		testing.expect_value(t, sweep.x, f32(2));
		ray: physics.Shape_Ray_Hit;
		rs: physics.Status;
		ray, rs = physics.shape_ray(&world, parent, physics.pose(), {origin={-5, 0, 0}, direction={1, 0, 0}, maximum_t=10});
		testing.expect_value(t, rs, physics.Status.Ok);
		testing.expect_value(t, ray.t, f32(3));
	}
	testing.expect_value(t, states[0].calls[4], i32(1));
	states[1].child = physics.shape_handle_invalid();
	missing_status: physics.Status;
	_, missing_status = physics.shape_bounds(&world, parent);
	testing.expect_value(t, missing_status, physics.Status.Not_Found);
	nil_status: simulation.Physics_Status;
	_, nil_status = physics.shape_access_resolve(nil, child);
	testing.expect_value(t, nil_status, physics.Status.Not_Found);
}

Contextual_Aligned_Shape :: struct #align(128)
{
	radius: f32,
	marker: u32,
	payload: [120]u8,
}

@(test)
contextual_shapes_preserve_payload_alignment_growth_resize_and_reuse :: proc(t: ^testing.T)
{
	world: physics.World;
	state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer _ = physics.world_destroy(&world);
	registration: physics.Contextual_Custom_Shape_Registration = contextual_sphere_registration(&state);
	registration.size = size_of(Contextual_Aligned_Shape);
	registration.alignment = align_of(Contextual_Aligned_Shape);
	id: physics.Shape_Type_ID;
	status: physics.Status;
	id, status = physics.custom_shape_register_contextual(&world, registration);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	handles: [33]physics.Shape_Handle;
	for &handle, i in handles
	{
		value: Contextual_Aligned_Shape = Contextual_Aligned_Shape{radius=1, marker=u32(i)};
		for &byte in value.payload
		{
			byte = 0xa7;
		}
		handle, status = physics.custom_shape_add(&world, id, &value);
		testing.expect_value(t, status, physics.Status.Ok);
	}
	registry: ^simulation.Shape_Registry = contextual_shape_test_registry(&world);
	for capacity in ([2]int{256, 33})
	{
		testing.expect_value(t, simulation.shape_batch_resize(registry, int(id), capacity), physics.Status.Ok);
		for handle, i in handles
		{
			pointer: rawptr;
			info: physics.Shape_Info;
			borrow_status: physics.Status;
			pointer, info, borrow_status = physics.shape_borrow_raw(&world, handle);
			testing.expect_value(t, borrow_status, physics.Status.Ok);
			testing.expect_value(t, uintptr(pointer)%128, uintptr(0));
			testing.expect_value(t, info.value_size, 128);
			value: ^Contextual_Aligned_Shape = (^Contextual_Aligned_Shape)(pointer);
			testing.expect_value(t, value.marker, u32(i));
			for byte in value.payload
			{
				testing.expect_value(t, byte, u8(0xa7));
			}
		}
	}
	testing.expect_value(t, physics.world_clear(&world), physics.Status.Ok);
	testing.expect_value(t, state.calls[5], i32(33));
	_, status = physics.custom_shape_add(&world, id, &Contextual_Aligned_Shape{radius=1});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	testing.expect_value(t, state.calls[5], i32(34));
}

@(test)
contextual_shapes_bindings_have_one_cold_owner_and_fail_without_consuming_id :: proc(t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	owner: Contextual_Fallible_Allocator = Contextual_Fallible_Allocator{backing=mem.tracking_allocator(&tracker)};
	description: physics.World_Description = small_world_description();
	description.allocator = {procedure=contextual_fallible_allocator, data=&owner};
	world: physics.World;
	state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
	testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok);
	initial_bytes: i64 = tracker.current_memory_allocated;
	next: physics.Shape_Type_ID;
	next, _ = physics.custom_shape_next_type_id(&world);
	owner.failure = .Reject;
	status: physics.Status;
	_, status = physics.custom_shape_register_contextual(&world, contextual_sphere_registration(&state));
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	current: physics.Shape_Type_ID;
	current, _ = physics.custom_shape_next_type_id(&world);
	testing.expect_value(t, current, next);
	testing.expect_value(t, tracker.current_memory_allocated, initial_bytes);
	owner.failure = .Allow;
	handle: physics.Shape_Handle;
	ok: physics.Status;
	handle, _, ok = contextual_sphere_add(t, &world, &state);
	if ok != .Ok
	{
		_ = physics.world_destroy(&world);
		return;
	}
	testing.expect_value(t, tracker.current_memory_allocated-initial_bytes, i64(64));
	_ = handle;
	owner.failure = .Reject;
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	testing.expect_value(t, state.calls[5], i32(1));
	testing.expect_value(t, owner.failed, 1);
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.allocation_map), 0);
}

@(test)
contextual_shapes_compound_children_retain_and_use_registered_callbacks :: proc(t: ^testing.T)
{
	for compound_kind in ([2]Contextual_Compound_Kind{.Small, .Big})
	{
		f: Contextual_Task_Fixture;
		state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
		description: physics.World_Description = small_world_description();
		description.capacity.collision_child_pairs = 256;
		testing.expect_value(t, physics.world_init(&f.world, description), physics.Status.Ok);
		defer _ = physics.world_destroy(&f.world);
		var_ok: physics.Status;
		f.custom, f.type_id, var_ok = contextual_sphere_add(t, &f.world, &state);
		if var_ok != .Ok
		{
			return;
		}
		f.sphere, _ = physics.shape_add(&f.world, physics.sphere(0.5));
		if contextual_bind_fixture(t, &f) != .Ok
		{
			return;
		}
		children: [2]physics.Compound_Child = [2]physics.Compound_Child{
			physics.compound_child(f.custom, physics.pose({-0.4, 0, 0})),
			physics.compound_child(f.custom, physics.pose({0.4, 0, 0})),
		};
		compound: physics.Shape_Handle;
		status: physics.Status;
		if compound_kind == .Big
		{
			compound, status = physics.shape_import_big_compound(&f.world, children[:]);
		}
		else
		{
			compound, status = physics.shape_import_compound(&f.world, children[:]);
		}
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, physics.shape_remove(&f.world, f.custom), physics.Status.Shape_In_Use);
		result: physics.Manifold_Result;
		collision_status: physics.Status;
		result, collision_status = physics.collision_query(&f.world, f.sphere, physics.pose({0, 1, 0}), compound, physics.pose());
		testing.expect_value(t, collision_status, physics.Status.Ok);
		testing.expect(t, result.nonconvex.count > 0);
		_, status = physics.static_add(&f.world, physics.static_body(compound, physics.pose()), .None);
		testing.expect_value(t, status, physics.Status.Ok);
		hit: physics.Ray_Hit;
		ray_status: physics.Status;
		hit, ray_status = physics.ray_cast_closest(&f.world, {origin={-5, 0, 0}, direction={1, 0, 0}, maximum_t=10});
		testing.expect_value(t, ray_status, physics.Status.Ok);
		testing.expect(t, hit.t > 3 && hit.t < 4);
		sweep_status: physics.Status;
		_, sweep_status = physics.sweep_closest(&f.world, f.sphere, physics.pose({-4, 0, 0}), physics.velocity({1, 0, 0}), 10);
		testing.expect_value(t, sweep_status, physics.Status.Ok);
		testing.expect(t, state.calls[0] > 0 && state.calls[2] > 0);
		testing.expect_value(t, physics.world_clear(&f.world), physics.Status.Ok);
		testing.expect_value(t, state.calls[5], i32(1));
	}
}

@(test)
contextual_shapes_depth_refiner_dispatch_is_selected_before_iteration :: proc(t: ^testing.T)
{
	world: physics.World;
	state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer _ = physics.world_destroy(&world);
	custom: physics.Shape_Handle;
	custom_type: physics.Shape_Type_ID;
	ok: physics.Status;
	custom, custom_type, ok = contextual_sphere_add(t, &world, &state);
	if ok != .Ok
	{
		return;
	}
	sphere: physics.Shape_Handle;
	sphere, _ = physics.shape_add(&world, physics.sphere(1));
	registry: ^simulation.Shape_Registry = contextual_shape_test_registry(&world);
	custom_ptr: rawptr;
	custom_ptr, _, _ = simulation.shape_registry_resolve(registry, custom);
	native_ptr: rawptr;
	native_ptr, _, _ = simulation.shape_registry_resolve(registry, sphere);
	views_a: [2]simulation.Collision_Shape_View;
	views_b: [2]simulation.Collision_Shape_View;
	views_a[0], _ = simulation.collision_shape_view(native_ptr, simulation.SPHERE_TYPE_ID, physics.pose(), registry);
	views_a[1], _ = simulation.collision_shape_view(custom_ptr, int(custom_type), physics.pose(), registry);
	views_b[0], _ = simulation.collision_shape_view(native_ptr, simulation.SPHERE_TYPE_ID, physics.pose({0, 1.5, 0}), registry);
	views_b[1], _ = simulation.collision_shape_view(custom_ptr, int(custom_type), physics.pose({0, 1.5, 0}), registry);
	expected_depth: f32;
	expected_normal: math.Vector3;
	expected_witness: math.Vector3;
	expected_status: simulation.Physics_Status;
	expected_depth, expected_normal, expected_witness, expected_status = simulation.depth_refiner_find_minimum_depth(
		views_a[0], views_b[0], {0, 1, 0}, 1e-4, -0.1, registry);
	testing.expect_value(t, expected_status, physics.Status.Ok);
	for a in views_a
	{
		for b in views_b
		{
			depth: f32;
			normal: math.Vector3;
			witness: math.Vector3;
			status: simulation.Physics_Status;
			depth, normal, witness, status = simulation.depth_refiner_find_minimum_depth(a, b, {0, 1, 0}, 1e-4, -0.1, registry);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, depth, expected_depth);
			testing.expect_value(t, normal, expected_normal);
			testing.expect_value(t, witness, expected_witness);
		}
	}
	testing.expect(t, state.calls[3] > 0);
	state.failure = .Capacity_Missing;
	status: simulation.Physics_Status;
	_, _, _, status = simulation.depth_refiner_find_minimum_depth(views_a[1], views_b[1], {0, 1, 0}, 1e-4, -0.1, registry);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
}

Contextual_Shape_Query_Call :: struct
{
	query: physics.Query_Context,
	failures: int,
}

contextual_shape_query_thread :: proc(host: ^thread.Thread)
{
	context = runtime.default_context();
	call: ^Contextual_Shape_Query_Call = (^Contextual_Shape_Query_Call)(host.data);
	for _ in 0 ..< 40
	{
		hit: physics.Ray_Hit;
		status: physics.Status;
		hit, status = physics.ray_cast_closest_with_context(&call.query, {origin={-5, 0, 0}, direction={1, 0, 0}, maximum_t=10});
		if status != .Ok || hit.t != 4
		{
			call.failures += 1;
		}
	}
}

@(test)
contextual_shapes_queries_use_independent_contexts_concurrently :: proc(t: ^testing.T)
{
	world: physics.World;
	state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer _ = physics.world_destroy(&world);
	handle: physics.Shape_Handle;
	ok: physics.Status;
	handle, _, ok = contextual_sphere_add(t, &world, &state);
	if ok != .Ok
	{
		return;
	}
	static_status: physics.Status;
	_, static_status = physics.static_add(&world, physics.static_body(handle, physics.pose()), .None);
	testing.expect_value(t, static_status, physics.Status.Ok);
	calls: [4]Contextual_Shape_Query_Call;
	hosts: [4]^thread.Thread;
	defer for host in hosts
	{
		if host != nil
		{
			thread.destroy(host);
		}
	}
	initialized: int = 0;
	defer for i in 0 ..< initialized
	{
		_ = physics.query_context_destroy(&calls[i].query);
	}
	for &call, i in calls
	{
		if !testing.expect_value(t, physics.query_context_init(&call.query, &world), physics.Status.Ok)
		{
			return;
		}
		initialized += 1;
		hosts[i] = thread.create(contextual_shape_query_thread);
		if !testing.expect(t, hosts[i] != nil)
		{
			return;
		}
		hosts[i].data = &call;
	}
	for host in hosts
	{
		thread.start(host);
	}
	for host in hosts
	{
		thread.join(host);
	}
	for call in calls
	{
		testing.expect_value(t, call.failures, 0);
	}
	testing.expect_value(t, state.calls[2], i32(160));
}

@(test)
contextual_shapes_preserve_native_shape_storage_layout :: proc(t: ^testing.T)
{
	testing.expect_value(t, size_of(simulation.Shape_Type_Registration), 72);
	testing.expect_value(t, align_of(simulation.Shape_Type_Registration), 8);
	testing.expect_value(t, size_of(simulation.Shape_Batch), 168);
	testing.expect_value(t, size_of(simulation.Shape_Registry), 21544);
	testing.expect_value(t, size_of(simulation.Collision_Shape_View), 48);
	batch: simulation.Shape_Batch;
	testing.expect_value(t, uintptr(&batch.metadata)-uintptr(&batch), uintptr(88));
	testing.expect_value(t, uintptr(&batch.state)-uintptr(&batch), uintptr(160));
	testing.expect_value(t, uintptr(&batch.stride)-uintptr(&batch), uintptr(80));
}

contextual_shape_test_registry :: proc "contextless" (world: ^physics.World) -> ^simulation.Shape_Registry
{
	simulation_value: ^physics.Simulation;
	simulation_value, _ = physics.world_borrow_simulation(world);
	return simulation.simulation_shape_registry(simulation_value);
}

@(test)
shape_clear_releases_native_custom_children_after_builtin_compounds :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer _ = physics.world_destroy(&world);
	registration: physics.Custom_Shape_Registration = physics.custom_shape_registration(Custom_Sphere, .Convex,
		custom_sphere_bounds, custom_sphere_inertia, custom_sphere_ray, custom_sphere_support);
	id: physics.Shape_Type_ID;
	status: physics.Status;
	id, status = physics.custom_shape_register(&world, registration);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	// both parent batches retain the same later-ID native custom child. exercise
	// clear, reuse with the retained registration, and direct world destruction
	for iteration in 0 ..< 2
	{
		child: physics.Shape_Handle;
		child_status: physics.Status;
		child, child_status = physics.custom_shape_add(&world, id, &Custom_Sphere{1});
		if !testing.expect_value(t, child_status, physics.Status.Ok)
		{
			return;
		}
		children: [1]physics.Compound_Child = [1]physics.Compound_Child{physics.compound_child(child, physics.pose())};
		compound_status: physics.Status;
		_, compound_status = physics.shape_import_compound(&world, children[:]);
		big_status: physics.Status;
		_, big_status = physics.shape_import_big_compound(&world, children[:]);
		testing.expect_value(t, compound_status, physics.Status.Ok);
		testing.expect_value(t, big_status, physics.Status.Ok);
		testing.expect_value(t, physics.shape_remove(&world, child), physics.Status.Shape_In_Use);
		if iteration == 0
		{
			testing.expect_value(t, physics.world_clear(&world), physics.Status.Ok);
			old_status: physics.Status;
			_, old_status = physics.shape_bounds(&world, child);
			testing.expect_value(t, old_status, physics.Status.Not_Found);
		}
	}
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
}

@(test)
contextual_shapes_default_sweep_and_disposal_are_real_operations :: proc(t: ^testing.T)
{
	world: physics.World;
	state: Contextual_Shape_State = Contextual_Shape_State{scale=2};
	if !testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer _ = physics.world_destroy(&world);
	registration: physics.Contextual_Custom_Shape_Registration = physics.custom_shape_registration_contextual(Custom_Sphere, .Convex, &state,
		contextual_shape_bounds_test, contextual_shape_inertia_test, contextual_shape_ray_test, contextual_shape_support_test);
	id: physics.Shape_Type_ID;
	status: physics.Status;
	id, status = physics.custom_shape_register_contextual(&world, registration);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	handle: physics.Shape_Handle;
	add_status: physics.Status;
	handle, add_status = physics.custom_shape_add(&world, id, &Custom_Sphere{1});
	if !testing.expect_value(t, add_status, physics.Status.Ok)
	{
		return;
	}
	access: physics.Shape_Access = physics.Shape_Access(contextual_shape_test_registry(&world));
	result: math.Vector3;
	support_status: simulation.Physics_Status;
	result, support_status = physics.shape_access_sweep_support(access, handle, {1, 0, 0});
	testing.expect_value(t, support_status, physics.Status.Ok);
	testing.expect_value(t, result, math.Vector3{2, 0, 0});
	testing.expect_value(t, state.calls[3], i32(1));
	testing.expect_value(t, state.calls[4], i32(0));
	testing.expect_value(t, physics.shape_remove(&world, handle), physics.Status.Ok);
	testing.expect_value(t, state.calls[5], i32(0));
}

@(test)
custom_shape_raw_bytes_require_exact_registered_size :: proc(t: ^testing.T)
{
	world: physics.World;
	value: Custom_Sphere = Custom_Sphere{2};
	status: physics.Status;
	_, status = physics.custom_shape_add_raw(&world, physics.Shape_Type_ID(9), &value, size_of(value));
	testing.expect_value(t, status, physics.Status.Disposed);
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer _ = physics.world_destroy(&world);
	state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
	registration: physics.Contextual_Custom_Shape_Registration = contextual_sphere_registration(&state);
	registration.alignment = 128;
	id: physics.Shape_Type_ID;
	register_status: physics.Status;
	id, register_status = physics.custom_shape_register_contextual(&world, registration);
	testing.expect_value(t, register_status, physics.Status.Ok);
	for size in ([3]int{0, size_of(value)-1, size_of(value)+1})
	{
		handle: physics.Shape_Handle;
		add_status: physics.Status;
		handle, add_status = physics.custom_shape_add_raw(&world, id, &value, size);
		testing.expect_value(t, add_status, physics.Status.Invalid_Argument);
		testing.expect(t, !physics.shape_handle_is_valid(handle));
	}
	_, status = physics.custom_shape_add_raw(&world, physics.Shape_Type_ID(simulation.SPHERE_TYPE_ID), &value, size_of(value));
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	_, status = physics.custom_shape_add_raw(&world, id, nil, size_of(value));
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	storage: [size_of(value)+1]u8;
	mem.copy(&storage[1], &value, size_of(value));
	for i in 0 ..< 12
	{
		handle: physics.Shape_Handle;
		add_status: physics.Status;
		handle, add_status = physics.custom_shape_add_raw(&world, id, &storage[1], size_of(value));
		testing.expect_value(t, add_status, physics.Status.Ok);
		data: physics.Shape_Access_Value;
		get_status: physics.Status;
		data, get_status = physics.custom_shape_data(&world, handle);
		testing.expect_value(t, get_status, physics.Status.Ok);
		testing.expect_value(t, data.type_id, i32(id));
		testing.expect_value(t, data.size, size_of(value));
		testing.expect_value(t, data.alignment, 128);
		testing.expect_value(t, uintptr(data.data) % 128, uintptr(0));
		testing.expect_value(t, (^Custom_Sphere)(data.data)^, value);
		_ = i;
	}
}

@(test)
custom_shape_raw_get_rejects_builtin_missing_and_disposed_payloads :: proc(t: ^testing.T)
{
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
	handle: physics.Shape_Handle;
	ok: physics.Status;
	handle, _, ok = contextual_sphere_add(t, &world, &state);
	if ok != .Ok
	{
		_ = physics.world_destroy(&world);
		return;
	}
	data: physics.Shape_Access_Value;
	status: physics.Status;
	data, status = physics.custom_shape_data(&world, handle);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, data.data != nil);
	built_in: physics.Shape_Handle;
	add_status: physics.Status;
	built_in, add_status = physics.shape_add(&world, physics.sphere(1));
	testing.expect_value(t, add_status, physics.Status.Ok);
	data, status = physics.custom_shape_data(&world, built_in);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect(t, data.data == nil);
	testing.expect_value(t, physics.shape_remove(&world, handle), physics.Status.Ok);
	data, status = physics.custom_shape_data(&world, handle);
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect(t, data.data == nil);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	data, status = physics.custom_shape_data(&world, handle);
	testing.expect_value(t, status, physics.Status.Disposed);
	testing.expect(t, data.data == nil);
}

@(test)
custom_shape_instance_inertia_preserves_native_and_contextual_callbacks :: proc(t: ^testing.T)
{
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, small_world_description()), physics.Status.Ok);
	defer _ = physics.world_destroy(&world);
	state: Contextual_Shape_State = Contextual_Shape_State{scale=1};
	native_type: physics.Shape_Type_ID;
	native_status: physics.Status;
	native_type, native_status = physics.custom_shape_register(&world, physics.custom_shape_registration(
			Custom_Sphere, .Convex, custom_sphere_bounds, custom_sphere_inertia, custom_sphere_ray, custom_sphere_support));
	testing.expect_value(t, native_status, physics.Status.Ok);
	contextual_type: physics.Shape_Type_ID;
	contextual_status: physics.Status;
	contextual_type, contextual_status = physics.custom_shape_register_contextual(&world, contextual_sphere_registration(&state));
	testing.expect_value(t, contextual_status, physics.Status.Ok);
	for id in ([2]physics.Shape_Type_ID{native_type, contextual_type})
	{
		value: Custom_Sphere = Custom_Sphere{2};
		handle: physics.Shape_Handle;
		add_status: physics.Status;
		handle, add_status = physics.custom_shape_add_raw(&world, id, &value, size_of(value));
		testing.expect_value(t, add_status, physics.Status.Ok);
		inertia: physics.Body_Inertia;
		status: physics.Status;
		inertia, status = physics.custom_shape_inertia(&world, handle, 3);
		expected: simulation.Body_Inertia;
		expected_status: simulation.Physics_Status;
		expected, expected_status = simulation.sphere_inertia(physics.sphere(2), 3);
		testing.expect_value(t, expected_status, physics.Status.Ok);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, inertia, expected);
	}
	state.failure = .Invalid_Description;
	value: Custom_Sphere = Custom_Sphere{1};
	handle: physics.Shape_Handle;
	handle, _ = physics.custom_shape_add_raw(&world, contextual_type, &value, size_of(value));
	inertia: physics.Body_Inertia;
	status: physics.Status;
	inertia, status = physics.custom_shape_inertia(&world, handle, 1);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, inertia, physics.Body_Inertia{});
	state.failure = .Ok;
}
