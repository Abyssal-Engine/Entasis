package entasis_c

import physics "entasis:physics"

abi_global_position :: #force_inline proc "contextless" (x, y, z: f64) -> Entasis_Global_Position
{
	return {x=x, y=y, z=z};
}

abi_origin_frame_at :: proc "contextless" (
	origin: ^Entasis_Global_Position, result: ^Entasis_Origin_Frame,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if origin == nil || result == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	frame: physics.Origin_Frame;
	status: physics.Status;
	frame, status = physics.origin_frame_at(cast(physics.Global_Position)origin^);
	if status == .Ok
	{
		result^ = transmute(Entasis_Origin_Frame)frame;
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_origin_frame_to_local :: proc "contextless" (
	frame: ^Entasis_Origin_Frame, position: ^Entasis_Global_Position,
	result: ^Entasis_Vector3, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if frame == nil || position == nil || result == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	local: physics.Vector3;
	status: physics.Status;
	local, status = physics.origin_frame_to_local(
		transmute(physics.Origin_Frame)frame^, cast(physics.Global_Position)position^,
	);
	if status == .Ok
	{
		result^ = abi_vector3_from_core(local);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_origin_frame_to_global :: proc "contextless" (
	frame: ^Entasis_Origin_Frame, position: ^Entasis_Vector3,
	result: ^Entasis_Global_Position, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if frame == nil || position == nil || result == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	global: physics.Global_Position;
	status: physics.Status;
	global, status = physics.origin_frame_to_global(
		transmute(physics.Origin_Frame)frame^, abi_vector3_to_core(position^),
	);
	if status == .Ok
	{
		result^ = cast(Entasis_Global_Position)global;
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_global_position_delta :: proc "contextless" (
	from, to: ^Entasis_Global_Position, result: ^Entasis_Vector3,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if from == nil || to == nil || result == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	delta: physics.Vector3;
	status: physics.Status;
	delta, status = physics.global_position_delta(
		cast(physics.Global_Position)from^, cast(physics.Global_Position)to^,
	);
	if status == .Ok
	{
		result^ = abi_vector3_from_core(delta);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_origin_frame_translate :: proc "contextless" (
	frame: ^Entasis_Origin_Frame, delta: ^Entasis_Global_Position,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if frame == nil || delta == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	native: physics.Origin_Frame = transmute(physics.Origin_Frame)frame^;
	status: physics.Status = physics.origin_frame_translate(&native, cast(physics.Global_Position)delta^);
	if status == .Ok
	{
		frame^ = transmute(Entasis_Origin_Frame)native;
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_world_shift_origin :: proc "contextless" (
	world: ^Entasis_World, frame: ^Entasis_Origin_Frame,
	delta: ^Entasis_Vector3, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_world_resource;
	ready: Entasis_Status;
	resource, ready = abi_world_resource_for_domain(world, diagnostic, .None, .Exclusive);
	if ready != abi_status(.Ok)
	{
		return ready;
	}
	defer abi_world_release(resource);
	if frame == nil || delta == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	native: physics.Origin_Frame = transmute(physics.Origin_Frame)frame^;
	status: physics.Status = physics.world_shift_origin(&resource.world, &native, abi_vector3_to_core(delta^));
	if status == .Ok
	{
		frame^ = transmute(Entasis_Origin_Frame)native;
	}
	return abi_status_finish(status, diagnostic, .None);
}
