package main

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import "core:fmt"
import "core:simd"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Payload :: struct
{
	child: physics.Shape_Handle, radius: f32, tag: u32
}

State :: struct
{
	disposed: int
}

require :: proc(status: physics.Status)
{
	if status != .Ok
	{
		panic(fmt.tprintf("custom shape semantic status: %v", status));
	}
}

bounds :: proc "contextless" (ctx, raw: rawptr, q: ^math.Quaternion, access: physics.Shape_Access, out: ^physics.Shape_Bounds) -> physics.Status
{
	_ = ctx;
	value, status := physics.shape_access_compute_bounds(access, (^Payload)(raw).child, q^);
	out^ = value;
	return status;
}

inertia :: proc "contextless" (ctx, raw: rawptr, mass: f32, access: physics.Shape_Access, out: ^physics.Body_Inertia) -> physics.Status
{
	_ = ctx;
	value, status := physics.shape_access_compute_inertia(access, (^Payload)(raw).child, mass);
	out^ = value;
	return status;
}

ray :: proc "contextless" (ctx, raw: rawptr, pose: ^physics.Rigid_Pose, input: ^simulation.Tree_Ray, access: physics.Shape_Access, out: ^physics.Shape_Ray_Hit) -> physics.Status
{
	_ = ctx;
	value, status := physics.shape_access_ray_test(access, (^Payload)(raw).child, pose^, input^);
	out^ = value;
	return status;
}

support :: proc "contextless" (ctx, raw: rawptr, direction: ^math.Vector3, access: physics.Shape_Access, out: ^math.Vector3) -> physics.Status
{
	_ = ctx;
	value, status := physics.shape_access_support(access, (^Payload)(raw).child, direction^);
	out^ = value;
	return status;
}

dispose :: proc "contextless" (ctx, raw: rawptr, access: physics.Shape_Access, pool: ^memory.Buffer_Pool) -> physics.Status
{
	_, _, _ = raw, access, pool;
	(^State)(ctx).disposed += 1;
	return .Ok;
}

Task_State :: struct
{
	sweep_status, wide_status: physics.Status
}

scalar_task :: proc "contextless" (ctx, a, b: rawptr, pa, pb: simulation.Rigid_Pose, margin: f32, shapes: ^simulation.Shape_Registry) -> (simulation.Convex_Contact_Manifold, physics.Status)
{
	_ = ctx;
	first := physics.sphere((^Payload)(a).radius);
	result, status := simulation.sphere_pair_test(&first, b, pa, pb, margin, shapes);
	for i in 0..<int(result.count)
	{
		result.contacts[i].feature_id = 73;
	}
	return result, status;
}

wide_task :: proc "contextless" (ctx: rawptr, bundle: ^simulation.Collision_Convex_Wide_Bundle, shapes: ^simulation.Shape_Registry, out: ^simulation.Collision_Wide_Manifold_Result) -> physics.Status
{
	_ = shapes;
	if (^Task_State)(ctx).wide_status != .Ok
	{
		return (^Task_State)(ctx).wide_status;
	}
	a, b: simulation.Sphere_Wide;
	for i in 0..<bundle.count
	{
		_ = simulation.sphere_wide_write_slot(&a, i, physics.sphere((^Payload)(bundle.shape_a[i]).radius));
		_ = simulation.sphere_wide_write_slot(&b, i, (^simulation.Sphere)(bundle.shape_b[i])^);
	}
	manifold, status := simulation.sphere_pair_test_wide(a, b, bundle.speculative_margin, bundle.offset_b, bundle.count);
	manifold.feature_id = wide.I32x8(73);
	out.kind = .One_Contact;
	out.one = manifold;
	return status;
}

child_task :: proc "contextless" (ctx, a, b: rawptr, ta, tb: int, pa, pb, la, lb: simulation.Rigid_Pose, va, vb: simulation.Body_Velocity,
	maximum_t, progression, convergence: f32, iterations: int, shapes: ^simulation.Shape_Registry, tasks: ^simulation.Collision_Task_Registry) -> (simulation.Sweep_Result, physics.Status)
{
	_, _, _, _ = ctx, ta, tb, tasks;
	first := physics.sphere((^Payload)(a).radius);
	result, status := simulation.sweep_task_test_convex_distance_internal(&first, b, simulation.SPHERE_TYPE_ID, simulation.SPHERE_TYPE_ID,
		pa, pb, la, lb, va, vb, maximum_t, progression, convergence, iterations, shapes);
	if result.state == .Hit
	{
		result.child_a = 3;
		result.child_b = 7;
	}
	return result, status;
}

sweep_task :: proc "contextless" (ctx, a, b: rawptr, ta, tb: int, pa, pb: simulation.Rigid_Pose, va, vb: simulation.Body_Velocity,
	maximum_t, progression, convergence: f32, iterations: int, shapes: ^simulation.Shape_Registry, tasks: ^simulation.Collision_Task_Registry,
	filter: simulation.Collision_Child_Filter_Proc, filter_context: rawptr) -> (simulation.Sweep_Result, physics.Status)
{
	state := (^Task_State)(ctx);
	if state.sweep_status != .Ok
	{
		return {}, state.sweep_status;
	}
	if filter != nil && filter(filter_context, 19, 3, 7) == .Reject
	{
		return {state=.Miss, t0=maximum_t, t1=maximum_t, child_a=-1, child_b=-1}, .Ok;
	}
	return child_task(ctx, a, b, ta, tb, pa, pb, physics.pose(), physics.pose(), va, vb, maximum_t, progression, convergence, iterations, shapes, tasks);
}

triangle_scalar :: proc "contextless" (ctx, a, b: rawptr, pa, pb: simulation.Rigid_Pose, margin: f32, shapes: ^simulation.Shape_Registry) -> (simulation.Convex_Contact_Manifold, physics.Status)
{
	_ = ctx;
	sphere := physics.sphere((^Payload)(a).radius);
	return simulation.sphere_triangle_test(&sphere, b, pa, pb, margin, shapes);
}

triangle_wide :: proc "contextless" (ctx: rawptr, bundle: ^simulation.Collision_Convex_Wide_Bundle, shapes: ^simulation.Shape_Registry, out: ^simulation.Collision_Wide_Manifold_Result) -> physics.Status
{
	if (^Task_State)(ctx).wide_status != .Ok
	{
		return (^Task_State)(ctx).wide_status;
	}
	out.kind = .One_Contact;
	for i in 0..<bundle.count
	{
		pa := physics.pose();
		pb := physics.pose(wide.vector3_wide_read_slot(bundle.offset_b, i));
		pa.orientation = wide.quaternion_wide_read_slot(bundle.orientation_a, i);
		pb.orientation = wide.quaternion_wide_read_slot(bundle.orientation_b, i);
		triangle := simulation.Triangle{wide.vector3_wide_read_slot(bundle.b.triangle.a, i),
			wide.vector3_wide_read_slot(bundle.b.triangle.b, i), wide.vector3_wide_read_slot(bundle.b.triangle.c, i)};
		result, status := triangle_scalar(ctx, bundle.shape_a[i], &triangle, pa, pb, simd.extract(bundle.speculative_margin, i), shapes);
		if status != .Ok
		{
			return status;
		}
		if result.count > 1
		{
			return .Invalid_Description;
		}
		if result.count == 0
		{
			continue;
		}
		c := result.contacts[0];
		wide.vector3_wide_write_slot(&out.one.normal, i, result.normal);
		out.one.contact_exists=simd.replace(out.one.contact_exists, i, -1);
		out.one.depth=simd.replace(out.one.depth, i, c.depth);
		out.one.feature_id=simd.replace(out.one.feature_id, i, c.feature_id);
		wide.vector3_wide_write_slot(&out.one.offset_a, i, c.offset);
	}
	return .Ok;
}

print_compound :: proc(target, mode, batch, flipped: int, m: physics.Manifold_Result)
{
	fmt.printf("compound target=%d context=%d batch=%d flip=%d kind=%d count=%d offset=%d,%d,%d\n",
		target, mode, batch, flipped, u32(m.kind), m.nonconvex.count, transmute(u32)m.nonconvex.offset_b.x, transmute(u32)m.nonconvex.offset_b.y, transmute(u32)m.nonconvex.offset_b.z);
	for i in 0..<int(m.nonconvex.count)
	{
		c := m.nonconvex.contacts[i];
		fmt.printf("contact index=%d offset=%d,%d,%d normal=%d,%d,%d depth=%d feature=%d\n",
			i, transmute(u32)c.offset.x, transmute(u32)c.offset.y, transmute(u32)c.offset.z,
			transmute(u32)c.normal.x, transmute(u32)c.normal.y, transmute(u32)c.normal.z, transmute(u32)c.depth, c.feature_id);
	}
}

main :: proc()
{
	world: physics.World;
	description := physics.world_description_default();
	description.threading.worker_count = 1;
	description.gravity = {};
	description.capacity.bodies = 32;
	description.capacity.statics = 16;
	description.capacity.shapes_per_type = 4;
	description.capacity.constraints = 32;
	description.capacity.pairs = 128;
	description.capacity.broad_phase_candidates = 128;
	description.capacity.collision_child_pairs = 256;
	require(physics.world_init(&world, description));
	shape_state: State;
	task_state: Task_State;
	registration := physics.custom_shape_registration_contextual(Payload, .Convex, &shape_state, bounds, inertia, ray, support, support, dispose);
	registration.alignment = 16;
	type_id, status := physics.custom_shape_register_contextual(&world, registration);
	require(status);
	sphere, sphere_status := physics.shape_add(&world, physics.sphere(1));
	require(sphere_status);
	payload := Payload{child=sphere, radius=1};
	custom, custom_status := physics.custom_shape_add_raw(&world, type_id, &payload, size_of(payload));
	require(custom_status);
	_, status = physics.collision_task_register_contextual(&world, {shape_type_a=type_id, shape_type_b=physics.SHAPE_TYPE_SPHERE,
			batch_size=32, pair_type=.Standard, user_context=&task_state, test=scalar_task, wide_test=wide_task});
	require(status);
	_, status = physics.sweep_task_register_contextual(&world, {shape_type_a=type_id, shape_type_b=physics.SHAPE_TYPE_SPHERE,
			user_context=&task_state, test=sweep_task, child_test=child_task});
	require(status);
	for flipped in 0..<2
	{
		m: physics.Manifold_Result;
		if flipped == 0
		{
			m, status = physics.collision_query(&world, custom, physics.pose(), sphere, physics.pose({0, 1, 0}));
		}
		else
		{
			m, status = physics.collision_query(&world, sphere, physics.pose({0, 1, 0}), custom, physics.pose());
		}
		require(status);
		fmt.printf("collision flip=%d count=%d depth=%d normal=%d feature=%d\n", flipped, m.convex.count,
			transmute(u32)m.convex.contacts[0].depth, transmute(u32)m.convex.normal.y, m.convex.contacts[0].feature_id);
	}
	handle, add_status := physics.static_add(&world, physics.static_body(custom, physics.pose()), .None);
	require(add_status);
	query: physics.Query_Context;
	require(physics.query_context_init(&query, &world));
	hit: physics.Sweep_Hit;
	for mode in 0..<2
	{
		if mode == 0
		{
			hit, status = physics.sweep_closest(&world, sphere, physics.pose({-5, 0, 0}), physics.velocity({1, 0, 0}), 10);
		}
		else
		{
			hit, status = physics.sweep_closest_with_context(&query, sphere, physics.pose({-5, 0, 0}), physics.velocity({1, 0, 0}), 10);
		}
		require(status);
		fmt.printf("sweep context=%d t0=%d t1=%d normal=%d child_a=%d child_b=%d\n", mode,
			transmute(u32)hit.sweep.t0, transmute(u32)hit.sweep.t1, transmute(u32)hit.sweep.normal.x, hit.sweep.child_a, hit.sweep.child_b);
		task_state.sweep_status = .Capacity_Missing;
		found: physics.Query_Hit_State;
		if mode == 0
		{
			native_hit, native_status := physics.sweep_any(&world, sphere, physics.pose({-5, 0, 0}), physics.velocity({1, 0, 0}), 10);
			status = native_status;
			found = .Hit if native_hit else .Miss;
		}
		else
		{
			found, status = physics.sweep_any_with_context(&query, sphere, physics.pose({-5, 0, 0}), physics.velocity({1, 0, 0}), 10);
		}
		if status != .Capacity_Missing || found == .Hit
		{
			panic("lost capacity failure");
		}
		fmt.printf("failure context=%d status=%d found=%d\n", mode, u32(status), int(found == .Hit));
		task_state.sweep_status = .Ok;
	}
	require(physics.query_context_destroy(&query));
	require(physics.static_remove(&world, handle, .None));
	children := [2]physics.Compound_Child{physics.compound_child(custom, physics.pose({-0.4, 0, 0})), physics.compound_child(custom, physics.pose({0.4, 0, 0}))};
	compound, compound_status := physics.shape_import_compound(&world, children[:]);
	require(compound_status);
	handle, status = physics.static_add(&world, physics.static_body(compound, physics.pose()), .None);
	require(status);
	hit, status = physics.sweep_closest(&world, sphere, physics.pose({-5, 0, 0}), physics.velocity({1, 0, 0}), 10);
	require(status);
	fmt.printf("child t0=%d t1=%d normal=%d child_b=%d\n", transmute(u32)hit.sweep.t0, transmute(u32)hit.sweep.t1, transmute(u32)hit.sweep.normal.x, hit.sweep.child_b);
	require(physics.static_remove(&world, handle, .None));
	_, status = physics.collision_task_register_contextual(&world, {shape_type_a=type_id, shape_type_b=physics.SHAPE_TYPE_TRIANGLE,
			batch_size=32, pair_type=.Standard, user_context=&task_state, test=triangle_scalar, wide_test=triangle_wide});
	require(status);
	for i in 0..<3
	{
		caps := physics.Collision_Task_Capabilities{.Subtask_Generator, .Child_Order};
		if i == 2
		{
			caps += {.Mesh_Reduction};
		}
		_, status = physics.collision_task_register(&world, physics.collision_task_compound(type_id, physics.Shape_Type_ID(simulation.COMPOUND_TYPE_ID+i), 16, .Convex_Compound, caps));
		require(status);
	}
	targets: [3]physics.Shape_Handle;
	target_children := [2]physics.Compound_Child{physics.compound_child(sphere, physics.pose({-1, 0, 0})), physics.compound_child(sphere, physics.pose({1, 0, 0}))};
	targets[0], status = physics.shape_import_compound(&world, target_children[:]);
	require(status);
	targets[1], status = physics.shape_import_big_compound(&world, target_children[:]);
	require(status);
	cooking_context: cooking.Cooking_Context;
	require(cooking.cooking_context_init(&cooking_context));
	triangles := [8]physics.Triangle{
		{{0, 0, 0}, {-4, 0, -4}, {0, 0, -4}}, {{0, 0, 0}, {0, 0, -4}, {4, 0, -4}},
		{{0, 0, 0}, {4, 0, -4}, {4, 0, 0}}, {{0, 0, 0}, {4, 0, 0}, {4, 0, 4}},
		{{0, 0, 0}, {4, 0, 4}, {0, 0, 4}}, {{0, 0, 0}, {0, 0, 4}, {-4, 0, 4}},
		{{0, 0, 0}, {-4, 0, 4}, {-4, 0, 0}}, {{0, 0, 0}, {-4, 0, 0}, {-4, 0, -4}}};
	mesh, mesh_status := cooking.cook_mesh(&cooking_context, triangles[:]);
	require(mesh_status);
	targets[2], status = cooking.cooked_mesh_import(&world, &mesh);
	require(status);
	require(cooking.cooked_mesh_destroy(&mesh));
	require(cooking.cooking_context_destroy(&cooking_context));
	require(physics.query_context_init(&query, &world));
	for target in 0..<3
	{
		a := physics.pose({0, target == 2 ? f32(0.5) : f32(0), 0});
		b := physics.pose();
		pairs := [2]physics.Collision_Query{{shape_a=custom, pose_a=a, shape_b=targets[target], pose_b=b},
			{shape_a=targets[target], pose_a=b, shape_b=custom, pose_b=a}};
		for mode in 0..<2
		{
			for flipped in 0..<2
			{
				pair := pairs[flipped];
				m: physics.Manifold_Result;
				if mode == 0
				{
					m, status=physics.collision_query(&world, pair.shape_a, pair.pose_a, pair.shape_b, pair.pose_b);
				}
				else
				{
					m, status=physics.collision_query_with_context(&query, pair.shape_a, pair.pose_a, pair.shape_b, pair.pose_b);
				}
				require(status);
				print_compound(target, mode, 0, flipped, m);
			}
			results: [2]physics.Collision_Query_Result;
			if mode == 0
			{
				status=physics.collision_query_batch(&world, pairs[:], results[:]);
			}
			else
			{
				status=physics.collision_query_batch_with_context(&query, pairs[:], results[:]);
			}
			require(status);
			for flipped in 0..<2
			{
				require(results[flipped].status);
				if !results[flipped].hit
				{
					panic("missing compound batch hit");
				}
				print_compound(target, mode, 1, flipped, results[flipped].manifold);
			}
			task_state.wide_status=.Capacity_Missing;
			if mode == 0
			{
				_, status=physics.collision_query(&world, custom, a, targets[target], b);
			}
			else
			{
				_, status=physics.collision_query_with_context(&query, custom, a, targets[target], b);
			}
			if status != .Capacity_Missing
			{
				panic("lost compound capacity failure");
			}
			fmt.printf("compound-failure target=%d context=%d status=%d\n", target, mode, u32(status));
			task_state.wide_status=.Ok;
			if mode == 0
			{
				_, status=physics.collision_query(&world, custom, a, targets[target], b);
			}
			else
			{
				_, status=physics.collision_query_with_context(&query, custom, a, targets[target], b);
			}
			require(status);
		}
	}
	require(physics.query_context_destroy(&query));
	require(physics.world_destroy(&world));
}
