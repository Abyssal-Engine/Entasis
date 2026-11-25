package custom_constraint

import wide "entasis:internal/wide"

import "core:simd"
import physics "entasis:physics"

Description :: struct
{
	target_speed: f32,
}
Prestep :: struct
{
	target_speed: physics.F32x8,
}
Impulses :: struct
{
	accumulated: physics.F32x8,
}

validate :: proc "contextless" (_: i32, description: rawptr) -> physics.Status
{
	if description == nil
	{
		return .Invalid_Argument;
	}
	return .Ok;
}
kernel :: proc "contextless" (
	prestep_raw: rawptr,
	bodies: ^[4]physics.Constraint_Kernel_Body_Wide,
	_: f32,
	_: f32,
	impulses_raw: rawptr,
	mask: physics.I32x8,
	phase: physics.Constraint_Kernel_Phase
)
{
	prestep := (^Prestep)(prestep_raw);
	impulses := (^Impulses)(impulses_raw);
	body := &bodies[0];
	if phase == .Warmstart
	{
		v := simd.add(body.linear_velocity.x, simd.mul(impulses.accumulated, body.inverse_mass));
		body.linear_velocity.x = wide.wide_select_f32(mask, v, body.linear_velocity.x);
	}
	else if phase == .Solve
	{
		dv := simd.sub(prestep.target_speed, body.linear_velocity.x);
		di := simd.div(dv, body.inverse_mass);
		body.linear_velocity.x = wide.wide_select_f32(
			mask,
			simd.add(body.linear_velocity.x, simd.mul(di, body.inverse_mass)),
			body.linear_velocity.x
		);
		impulses.accumulated = wide.wide_select_f32(mask, simd.add(impulses.accumulated, di), impulses.accumulated);
	}
}

STEPS :: 1;
TIMESTEP :: f32(1.0 / 60.0);
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	body: physics.Body_Handle,
	target: Description,
	tick: int,
	velocity: f32,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	c.description = description;
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	type_id: physics.Constraint_Type_ID;
	type_id, status = physics.custom_constraint_next_type_id(&c.world);
	if status != .Ok
	{
		return status;
	}
	access: [4]physics.Body_Access_Mask = {physics.BODY_ACCESS_NO_POSE, {}, {}, {}};
	registration: physics.Custom_Constraint_Registration = physics.custom_constraint_registration(
		Description, Prestep, Impulses, type_id, 1, access, access, validate, kernel);
	status = physics.custom_constraint_register(&c.world, registration);
	if status != .Ok
	{
		return status;
	}
	c.body, status = physics.body_add(&c.world, physics.body_shapeless(
		{inverse_inertia_tensor={xx=1, yy=1, zz=1}, inverse_mass=1}, physics.pose()));
	if status != .Ok
	{
		return status;
	}
	c.target = {target_speed=4};
	_, status = physics.custom_constraint_add_typed(&c.world, []physics.Body_Handle{c.body}, type_id, &c.target);
	return status;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status = physics.world_step(&c.world, TIMESTEP);
	if status != .Ok
	{
		return status;
	}
	state: physics.Body_State;
	state, status = physics.body_get(&c.world, c.body);
	if status == .Ok
	{
		c.tick += 1;
		c.velocity = state.velocity.linear.x;
	}
	return status;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
