package entasis_c

import "base:runtime"
import physics "entasis:physics"

abi_body_activation_state :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	out_state: ^Entasis_Body_Activation_State,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_state == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_state^ = Entasis_Body_Activation_State(0);
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	state, status := physics.body_activation_state(&resource.world, abi_body_handle_to_core(handle));
	if status == .Ok
	{
		out_state^ = Entasis_Body_Activation_State(state);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_body_is_active :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	out_value: ^Entasis_Bool,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_value == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_value^ = 0;
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	value, status := physics.body_is_active(&resource.world, abi_body_handle_to_core(handle));
	if status == .Ok
	{
		out_value^ = abi_bool(value);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_body_is_sleeping :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Body_Handle,
	out_value: ^Entasis_Bool,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_value == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_value^ = 0;
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	value, status := physics.body_is_sleeping(&resource.world, abi_body_handle_to_core(handle));
	if status == .Ok
	{
		out_value^ = abi_bool(value);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_body_awaken :: proc "contextless" (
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
	context = runtime.default_context();
	return abi_status_finish(physics.body_awaken(
			&resource.world, abi_body_handle_to_core(handle),
		), diagnostic, .None);
}
