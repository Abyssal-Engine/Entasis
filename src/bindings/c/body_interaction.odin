package entasis_c

import physics "entasis:physics"

abi_body_apply_linear_impulse :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	impulse: Entasis_Vector3,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	return abi_status_finish(physics.body_apply_linear_impulse(
			&resource.world, abi_body_handle_to_core(handle), abi_vector3_to_core(impulse),
		), diagnostic, .None);
}

abi_body_apply_angular_impulse :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	impulse: Entasis_Vector3,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	return abi_status_finish(physics.body_apply_angular_impulse(
			&resource.world, abi_body_handle_to_core(handle), abi_vector3_to_core(impulse),
		), diagnostic, .None);
}

abi_body_apply_impulse :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	impulse: Entasis_Vector3,
	offset: Entasis_Vector3,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	return abi_status_finish(physics.body_apply_impulse(
			&resource.world, abi_body_handle_to_core(handle),
			abi_vector3_to_core(impulse), abi_vector3_to_core(offset),
		), diagnostic, .None);
}

abi_body_velocity_at_offset :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	offset: Entasis_Vector3,
	out_velocity: ^Entasis_Vector3,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_velocity == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_velocity^ = {};
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	value, status := physics.body_velocity_at_offset(
		&resource.world, abi_body_handle_to_core(handle), abi_vector3_to_core(offset),
	);
	if status == .Ok
	{
		out_velocity^ = abi_vector3_from_core(value);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_body_bounds :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	out_bounds: ^Entasis_Bounding_Box,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_bounds == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_bounds^ = {};
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	value, status := physics.body_bounds(&resource.world, abi_body_handle_to_core(handle));
	if status == .Ok
	{
		out_bounds^ = abi_bounds_from_core(value);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_body_update_bounds :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	return abi_status_finish(physics.body_update_bounds(
			&resource.world, abi_body_handle_to_core(handle),
		), diagnostic, .None);
}

abi_static_bounds :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Static_Handle,
	out_bounds: ^Entasis_Bounding_Box,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_bounds == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_bounds^ = {};
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	value, status := physics.static_bounds(&resource.world, abi_static_handle_to_core(handle));
	if status == .Ok
	{
		out_bounds^ = abi_bounds_from_core(value);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_static_update_bounds :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Static_Handle,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	return abi_status_finish(physics.static_update_bounds(
			&resource.world, abi_static_handle_to_core(handle),
		), diagnostic, .None);
}
