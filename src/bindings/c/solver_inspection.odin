package entasis_c

import physics "entasis:physics"

abi_constraint_accumulated_impulses :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Constraint_Handle,
	output: [^]f32,
	capacity: u64,
	out_written: ^u64,
	out_required: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_written != nil
	{
		out_written^ = 0;
	}
	if out_required != nil
	{
		out_required^ = 0;
	}
	if !abi_count_valid(capacity) || out_written == nil || out_required == nil ||
	(capacity > 0 && output == nil)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	written, required, status := physics.constraint_accumulated_impulses(
		&resource.world, abi_constraint_handle_to_core(handle), output[:int(capacity)],
	);
	out_written^ = u64(max(written, 0));
	out_required^ = u64(max(required, 0));
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_constraint_accumulated_impulse_magnitude :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Constraint_Handle,
	out_value: ^f32,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_value == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	out_value^ = 0;
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	value, status := physics.constraint_accumulated_impulse_magnitude(
		&resource.world, abi_constraint_handle_to_core(handle),
	);
	if status == .Ok
	{
		out_value^ = value;
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_constraint_accumulated_impulse_magnitude_squared :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Constraint_Handle,
	out_value: ^f32,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_value == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	out_value^ = 0;
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	value, status := physics.constraint_accumulated_impulse_magnitude_squared(
		&resource.world, abi_constraint_handle_to_core(handle),
	);
	if status == .Ok
	{
		out_value^ = value;
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_world_scale_active_accumulated_impulses :: proc "contextless" (
	world: ^Entasis_World,
	scale: f32,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	return abi_status_finish(physics.world_scale_active_accumulated_impulses(
			&resource.world, scale,
		), diagnostic, .Constraint_Register);
}

abi_world_scale_accumulated_impulses :: proc "contextless" (
	world: ^Entasis_World,
	scale: f32,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	return abi_status_finish(physics.world_scale_accumulated_impulses(
			&resource.world, scale,
		), diagnostic, .Constraint_Register);
}

abi_solver_contact_data_from_core :: #force_inline proc "contextless" (
	value: physics.Solver_Contact_Data,
) -> Entasis_Solver_Contact_Data
{
	result := Entasis_Solver_Contact_Data{
		constraint=abi_constraint_handle_from_core(value.constraint),
		pair_a={packed=value.pair_a.packed},
		pair_b={packed=value.pair_b.packed},
		kind=Entasis_Contact_Constraint_Kind(value.kind),
		body_count=value.body_count,
		contact_count=value.contact_count,
		impulse_count=value.impulse_count,
		offset_b=abi_vector3_from_core(value.offset_b),
		normal=abi_vector3_from_core(value.normal),
		material=abi_material_from_core(value.material),
	};
	for index in 0 ..< 4
	{
		result.body_handles[index] = abi_body_handle_from_core(value.body_handles[index]);
		contact := value.contacts[index];
		result.contacts[index] = {
			offset_a=abi_vector3_from_core(contact.offset_a),
			normal=abi_vector3_from_core(contact.normal),
			depth=contact.depth,
			feature_id=contact.feature_id,
			normal_impulse=contact.normal_impulse,
		};
	}
	for index in 0 ..< 32
	{
		result.impulses[index] = value.impulses[index];
	}
	return result;
}

abi_solver_contact_data :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Constraint_Handle,
	out_data: ^Entasis_Solver_Contact_Data,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_data == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	out_data^ = {};
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	core_handle := abi_constraint_handle_to_core(handle);
	value, status := physics.solver_contact_data(&resource.world, core_handle);
	if status == .Ok
	{
		out_data^ = abi_solver_contact_data_from_core(value);
	}
	else if status == .Not_Found
	{
		// a live user-authored constraint is not a solver contact. distinguish that
		// domain error from a stale or unknown handle without exposing solver IDs
		_, inspect_status := physics.constraint_inspect(&resource.world, core_handle);
		if inspect_status == .Ok
		{
			status = .Invalid_Argument;
		}
		else if inspect_status != .Not_Found
		{
			status = inspect_status;
		}
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}
