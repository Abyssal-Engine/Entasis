package entasis_c

import physics "entasis:physics"

abi_constraint_info_from_core :: #force_inline proc "contextless" (
	value: physics.Constraint_Info,
) -> Entasis_Constraint_Info
{
	result := Entasis_Constraint_Info{
		handle=abi_constraint_handle_from_core(value.handle),
		type_id=Entasis_Constraint_Type_ID(value.type_id),
		body_count=value.body_count,
		state=Entasis_Constraint_State(value.state),
	};
	for index in 0 ..< 4
	{
		result.bodies[index] = abi_body_handle_from_core(value.bodies[index]);
	}
	return result;
}

abi_constraint_inspect :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Constraint_Handle,
	out_info: ^Entasis_Constraint_Info,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_info == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	out_info^ = {};
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	info, status := physics.constraint_inspect(
		&resource.world, abi_constraint_handle_to_core(handle),
	);
	if status == .Ok
	{
		out_info^ = abi_constraint_info_from_core(info);
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_constraint_count :: proc "contextless" (
	world: ^Entasis_World,
	out_count: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_count == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	out_count^ = 0;
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	count, status := physics.constraint_count(&resource.world);
	if status == .Ok
	{
		out_count^ = u64(max(count, 0));
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_constraint_enumerate :: proc "contextless" (
	world: ^Entasis_World,
	out_infos: [^]Entasis_Constraint_Info,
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
	(capacity > 0 && out_infos == nil)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	// assertions verify matching core and ABI layouts. the core fills only the caller's capacity
	output := (cast([^]physics.Constraint_Info)out_infos)[:int(capacity)];
	written, required, status := physics.constraint_enumerate(&resource.world, output);
	out_written^ = u64(max(written, 0));
	out_required^ = u64(max(required, 0));
	// clear ABI padding deterministically and normalize exact handle representations
	for index in 0 ..< written
	{
		out_infos[index] = abi_constraint_info_from_core(output[index]);
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_body_constraint_count :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	out_count: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_count == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	out_count^ = 0;
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	count, status := physics.body_constraint_count(&resource.world, abi_body_handle_to_core(handle));
	if status == .Ok
	{
		out_count^ = u64(max(count, 0));
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_body_constraints :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	output: [^]Entasis_Constraint_Handle,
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
	core_output := (cast([^]physics.Constraint_Handle)output)[:int(capacity)];
	written, required, status := physics.body_constraints(
		&resource.world, abi_body_handle_to_core(handle), core_output,
	);
	out_written^ = u64(max(written, 0));
	out_required^ = u64(max(required, 0));
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_body_connected_bodies :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	output: [^]Entasis_Body_Handle,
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
	core_output := (cast([^]physics.Body_Handle)output)[:int(capacity)];
	written, required, status := physics.body_connected_bodies(
		&resource.world, abi_body_handle_to_core(handle), core_output,
	);
	out_written^ = u64(max(written, 0));
	out_required^ = u64(max(required, 0));
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_constraint_connected_bodies :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Constraint_Handle,
	output: [^]Entasis_Body_Handle,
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
	core_output := (cast([^]physics.Body_Handle)output)[:int(capacity)];
	written, required, status := physics.constraint_connected_bodies(
		&resource.world, abi_constraint_handle_to_core(handle), core_output,
	);
	out_written^ = u64(max(written, 0));
	out_required^ = u64(max(required, 0));
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}
