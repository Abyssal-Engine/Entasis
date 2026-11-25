package main

import math "entasis:math"
import memory "entasis:memory"

import "core:fmt"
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

main :: proc()
{
	for w in 0 ..< 2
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
		require(physics.world_init(&world, description));
		state: State;
		registration := physics.custom_shape_registration_contextual(Payload, .Convex, &state,
			bounds, inertia, ray, support, support, dispose);
		registration.alignment = 32;
		type_id, status := physics.custom_shape_register_contextual(&world, registration);
		require(status);
		registration = {};
		input := Payload{radius=f32(w+1), tag=u32(123+w)};
		input.child, status = physics.shape_add(&world, physics.sphere(input.radius));
		require(status);
		shape, shape_status := physics.custom_shape_add_raw(&world, type_id, &input, size_of(input));
		require(shape_status);
		data, data_status := physics.custom_shape_data(&world, shape);
		require(data_status);
		output := (^Payload)(data.data)^;
		body_inertia, inertia_status := physics.custom_shape_inertia(&world, shape, 2);
		require(inertia_status);
		_, status = physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
		require(status);
		query: physics.Query_Context;
		require(physics.query_context_init(&query, &world));
		hit, hit_status := physics.ray_cast_closest_with_context(&query, {origin={-5, 0, 0}, direction={1, 0, 0}, maximum_t=10});
		require(hit_status);
		fmt.printf("world=%d type=%d tag=%d bytes=%d mass=%d tensor=%d ray=%d normal=%d\n", w, i32(type_id), output.tag,
			data.size, transmute(u32)body_inertia.inverse_mass, transmute(u32)body_inertia.inverse_inertia_tensor.xx,
			transmute(u32)hit.t, transmute(u32)hit.normal.x);
		require(physics.query_context_destroy(&query));
		require(physics.world_destroy(&world));
		fmt.printf("disposed=%d\n", state.disposed);
	}
}
