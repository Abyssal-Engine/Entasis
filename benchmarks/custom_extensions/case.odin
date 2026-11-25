package custom_extensions

import wide "entasis:internal/wide"

import extension_fixtures "entasis_tools:physics/extension_fixtures"

import "core:fmt"
import "core:simd"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

BODY_COUNT :: 1024;
WARMUP_STEPS :: 30;
MEASURED_STEPS :: 300;
DT :: f32(1.0 / 60.0);
MODES: [5]string = {"arity1", "arity2", "arity3", "arity4", "sequential_fallback"};
Description :: struct
{
	target: f32,
}

Prestep :: struct
{
	target: physics.F32x8,
}

Result :: struct
{
	elapsed: f64,
	active_bodies, custom_constraints, fallback_constraints, contact_pairs: int,
}

Owner :: struct
{
	world: physics.World,
	description: physics.World_Description,
	shape: physics.Shape_Handle,
	shape_value: extension_fixtures.Custom_Sphere,
	bodies: [BODY_COUNT]physics.Body_Handle,
	constraints: [BODY_COUNT * 3]physics.Constraint_Handle,
	constraint_count: int,
	pose: physics.Uniform_Gravity_Policy,
	material: physics.Default_Narrow_Policy,
}

validate_description :: proc "contextless" (_: i32, raw: rawptr) -> physics.Status
{
	if raw == nil
	{
		return .Invalid_Argument;
	}
	value: f32 = (^Description)(raw).target;
	if value != value || abs(value) > 10
	{
		return .Invalid_Description;
	}
	return .Ok;
}

// distinct native procedure addresses deliberately select the existing custom
// pose/material path, not the engine's recognized built-in specializations
custom_integrate :: proc "contextless" (
	ctx: rawptr, indices: wide.I32x8, position: wide.Vector3_Wide,
	orientation: wide.Quaternion_Wide, inertia: simulation.Body_Inertia_Wide,
	mask: wide.I32x8, worker: int, dt: wide.F32x8, velocity: ^simulation.Body_Velocity_Wide,
)
{
	simulation.pose_integrator_default_velocity(ctx, indices, position, orientation, inertia, mask, worker, dt, velocity);
}

custom_material :: proc "contextless" (
	ctx: rawptr, _: int, a, b: physics.Collidable_Reference,
	manifold: ^physics.Manifold_Result, material: ^physics.Contact_Material,
) -> physics.Collision_Testing_State
{
	_, _, _ = a, b, manifold;
	material^ = (^physics.Default_Narrow_Policy)(ctx).material;
	return .Allow;
}

Impulses2 :: struct
{
	values: [2]physics.F32x8,
}

kernel2 :: proc "contextless" (
	prestep_raw: rawptr, bodies: ^[4]physics.Constraint_Kernel_Body_Wide,
	_: f32, _: f32, impulses_raw: rawptr, mask: physics.I32x8, phase: physics.Constraint_Kernel_Phase,
)
{
	prestep: ^Prestep = (^Prestep)(prestep_raw);
	impulses: ^Impulses2 = (^Impulses2)(impulses_raw);
	for index in 0..<2
	{
		body: ^physics.Constraint_Kernel_Body_Wide = &bodies[index];
		if phase == .Warmstart
		{
			v: physics.F32x8 = simd.add(body.linear_velocity.x, simd.mul(impulses.values[index], body.inverse_mass));
			body.linear_velocity.x = wide.wide_select_f32(mask, v, body.linear_velocity.x);
		}
		else if phase == .Solve
		{
			dv: physics.F32x8 = simd.sub(prestep.target, body.linear_velocity.x);
			// inactive lanes must not produce 0/0, even though their outputs are masked
			inverse_mass: physics.F32x8 = wide.wide_select_f32(mask, body.inverse_mass, physics.F32x8(1));
			di: physics.F32x8 = simd.div(dv, inverse_mass);
			body.linear_velocity.x = wide.wide_select_f32(mask, simd.add(body.linear_velocity.x, simd.mul(di, inverse_mass)), body.linear_velocity.x);
			impulses.values[index] = wide.wide_select_f32(mask, simd.add(impulses.values[index], di), impulses.values[index]);
		}
	}
}

Impulses3 :: struct
{
	values: [3]physics.F32x8,
}

kernel3 :: proc "contextless" (
	prestep_raw: rawptr, bodies: ^[4]physics.Constraint_Kernel_Body_Wide,
	_: f32, _: f32, impulses_raw: rawptr, mask: physics.I32x8, phase: physics.Constraint_Kernel_Phase,
)
{
	prestep: ^Prestep = (^Prestep)(prestep_raw);
	impulses: ^Impulses3 = (^Impulses3)(impulses_raw);
	for index in 0..<3
	{
		body: ^physics.Constraint_Kernel_Body_Wide = &bodies[index];
		if phase == .Warmstart
		{
			v: physics.F32x8 = simd.add(body.linear_velocity.x, simd.mul(impulses.values[index], body.inverse_mass));
			body.linear_velocity.x = wide.wide_select_f32(mask, v, body.linear_velocity.x);
		}
		else if phase == .Solve
		{
			dv: physics.F32x8 = simd.sub(prestep.target, body.linear_velocity.x);
			// inactive lanes must not produce 0/0, even though their outputs are masked
			inverse_mass: physics.F32x8 = wide.wide_select_f32(mask, body.inverse_mass, physics.F32x8(1));
			di: physics.F32x8 = simd.div(dv, inverse_mass);
			body.linear_velocity.x = wide.wide_select_f32(mask, simd.add(body.linear_velocity.x, simd.mul(di, inverse_mass)), body.linear_velocity.x);
			impulses.values[index] = wide.wide_select_f32(mask, simd.add(impulses.values[index], di), impulses.values[index]);
		}
	}
}

Impulses4 :: struct
{
	values: [4]physics.F32x8,
}

kernel4 :: proc "contextless" (
	prestep_raw: rawptr, bodies: ^[4]physics.Constraint_Kernel_Body_Wide,
	_: f32, _: f32, impulses_raw: rawptr, mask: physics.I32x8, phase: physics.Constraint_Kernel_Phase,
)
{
	prestep: ^Prestep = (^Prestep)(prestep_raw);
	impulses: ^Impulses4 = (^Impulses4)(impulses_raw);
	for index in 0..<4
	{
		body: ^physics.Constraint_Kernel_Body_Wide = &bodies[index];
		if phase == .Warmstart
		{
			v: physics.F32x8 = simd.add(body.linear_velocity.x, simd.mul(impulses.values[index], body.inverse_mass));
			body.linear_velocity.x = wide.wide_select_f32(mask, v, body.linear_velocity.x);
		}
		else if phase == .Solve
		{
			dv: physics.F32x8 = simd.sub(prestep.target, body.linear_velocity.x);
			// inactive lanes must not produce 0/0, even though their outputs are masked
			inverse_mass: physics.F32x8 = wide.wide_select_f32(mask, body.inverse_mass, physics.F32x8(1));
			di: physics.F32x8 = simd.div(dv, inverse_mass);
			body.linear_velocity.x = wide.wide_select_f32(mask, simd.add(body.linear_velocity.x, simd.mul(di, inverse_mass)), body.linear_velocity.x);
			impulses.values[index] = wide.wide_select_f32(mask, simd.add(impulses.values[index], di), impulses.values[index]);
		}
	}
}

owner_init :: proc(owner: ^Owner, workers, mode: int) -> physics.Status
{
	desc: physics.World_Description = physics.world_description_default();
	desc.threading.worker_count = i32(workers);
	desc.capacity.bodies = BODY_COUNT;
	desc.capacity.constraints = BODY_COUNT * 4;
	desc.capacity.initial_constraints_per_type_batch = BODY_COUNT;
	desc.solve.velocity_iterations = 1;
	desc.solve.substeps = 4;
	if mode == 4
	{
		desc.solve.fallback_batch_threshold = 1;
	}
	owner.pose = physics.Uniform_Gravity_Policy{gravity={0, -2, 0}, linear_damping=0, angular_damping=0};
	desc.pose_callbacks = physics.pose_policy_uniform(&owner.pose);
	desc.pose_callbacks.integrate_velocity = custom_integrate;
	owner.material.material = physics.contact_material(0, 2, physics.spring_settings(30, 1));
	desc.narrow_callbacks = physics.narrow_policy_default(&owner.material);
	desc.narrow_callbacks.configure = custom_material;
	owner.description = desc;
	if failure: physics.Status = physics.world_init(&owner.world, desc); failure != .Ok
	{
		return failure;
	}
	shape_id: physics.Shape_Type_ID;
	registration_status: physics.Status;
	shape_id, registration_status = extension_fixtures.extension_register_sphere(&owner.world);
	if registration_status != .Ok
	{
		return registration_status;
	}
	value: extension_fixtures.Custom_Sphere = extension_fixtures.Custom_Sphere{radius=0.5};
	shape: physics.Shape_Handle;
	status: physics.Status;
	shape, status = physics.custom_shape_add(&owner.world, shape_id, &value);
	if status != .Ok
	{
		return status;
	}
	owner.shape, owner.shape_value = shape, value;
	floor: physics.Shape_Handle;
	floor_status: physics.Status;
	floor, floor_status = physics.shape_add(&owner.world, physics.box(128, 2, 128));
	if floor_status != .Ok
	{
		return floor_status;
	}
	_, status = physics.static_add(&owner.world, physics.static_body(floor, physics.pose({0, -1, 0})), .None);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia_status: physics.Status;
	inertia, inertia_status = physics.shape_inertia(physics.sphere(0.5), 1);
	if inertia_status != .Ok
	{
		return inertia_status;
	}
	for index in 0..<BODY_COUNT
	{
		body: physics.Body_Handle;
		add_status: physics.Status;
		body, add_status = physics.body_add(&owner.world, physics.body_dynamic(shape, inertia,
				physics.pose({f32(index % 32) * 2 - 32, 0.5, f32(index / 32) * 2 - 32}), {}, physics.body_activity(-1, 255)));
		if add_status != .Ok
		{
			return add_status;
		}
		owner.bodies[index] = body;
	}
	type_id: physics.Constraint_Type_ID;
	next_status: physics.Status;
	type_id, next_status = physics.custom_constraint_next_type_id(&owner.world);
	if next_status != .Ok
	{
		return next_status;
	}
	arity: int = mode + 1;
	if mode == 4
	{
		arity = 1;
	}
	access: [4]physics.Body_Access_Mask;
	for i in 0..<arity
	{
		access[i] = physics.BODY_ACCESS_NO_POSE;
	}
	registration: physics.Custom_Constraint_Registration;
	switch arity
	{
		case 1: registration = physics.custom_constraint_registration(Description, extension_fixtures.Velocity_Target_Prestep, extension_fixtures.Velocity_Target_Impulses, type_id, 1, access, access, validate_description, extension_fixtures.velocity_target_kernel);
		case 2: registration = physics.custom_constraint_registration(Description, Prestep, Impulses2, type_id, 2, access, access, validate_description, kernel2);
		case 3: registration = physics.custom_constraint_registration(Description, Prestep, Impulses3, type_id, 3, access, access, validate_description, kernel3);
		case 4: registration = physics.custom_constraint_registration(Description, Prestep, Impulses4, type_id, 4, access, access, validate_description, kernel4);
	}
	if failure: physics.Status = physics.custom_constraint_register(&owner.world, registration); failure != .Ok
	{
		return failure;
	}
	copies: int = 1;
	if mode == 4
	{
		copies = 3;
	}
	for group in 0..<(BODY_COUNT + arity - 1) / arity
	{
		for _ in 0..<copies
		{
			target: Description = Description{target=1};
			first: int = min(group * arity, BODY_COUNT - arity);
			handle: physics.Constraint_Handle;
			add_status: physics.Status;
			handle, add_status = physics.custom_constraint_add_typed(&owner.world, owner.bodies[first:first+arity], type_id, &target);
			if add_status != .Ok
			{
				return add_status;
			}
			owner.constraints[owner.constraint_count] = handle;
			owner.constraint_count += 1;
		}
	}
	return .Ok;
}

validate_owner :: proc(owner: ^Owner, mode: int) -> (Result, physics.Status)
{
	stats: physics.World_Stats;
	status: physics.Status;
	stats, status = physics.world_stats(&owner.world);
	if status != .Ok
	{
		return {}, status;
	}
	if stats.active_bodies != BODY_COUNT || stats.sleeping_bodies != 0 || stats.active_pairs < BODY_COUNT
	{
		fmt.eprintfln("custom coverage invalid mode=%s stats=%v", MODES[mode], stats);
		return {}, .Invalid_Argument;
	}
	arity: int = mode + 1;
	if mode == 4
	{
		arity = 1;
	}
	for handle, index in owner.bodies
	{
		state: physics.Body_State;
		get_status: physics.Status;
		state, get_status = physics.body_get(&owner.world, handle);
		if get_status != .Ok
		{
			return {}, get_status;
		}
		expected_x: f32 = f32(1);
		if abs(state.velocity.linear.x - expected_x) > 1e-3 ||
		state.pose.position.y < 0.45 || state.pose.position.y > 0.55 ||
		state.pose.position.x != state.pose.position.x
		{
			fmt.eprintfln("custom body failed mode=%s body=%d state=%v", MODES[mode], index, state);
			return {}, .Invalid_Argument;
		}
	}
	fallback: int = 0;
	simulation_value: ^simulation.Simulation;
	borrow_status: physics.Status;
	simulation_value, borrow_status = physics.world_borrow_simulation(&owner.world);
	if borrow_status != .Ok
	{
		return {}, borrow_status;
	}
	for handle in owner.constraints[:owner.constraint_count]
	{
		info: physics.Constraint_Info;
		inspect_status: physics.Status;
		info, inspect_status = physics.constraint_inspect(&owner.world, handle);
		if inspect_status != .Ok
		{
			return {}, inspect_status;
		}
		if int(info.body_count) != arity
		{
			return {}, .Invalid_Argument;
		}
		location: simulation.Constraint_Location = simulation_value.solver.handle_to_constraint.memory[handle.value];
		if mode == 4 && location.batch_index == 1
		{
			fallback += 1;
		}
	}
	if mode == 4 && fallback != BODY_COUNT * 2
	{
		return {}, .Invalid_Argument;
	}
	return {active_bodies=stats.active_bodies, custom_constraints=owner.constraint_count, fallback_constraints=fallback, contact_pairs=stats.active_pairs}, .Ok;
}
