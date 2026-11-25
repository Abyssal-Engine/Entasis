package entasis_c

import "base:runtime"
import physics "entasis:physics"

abi_constraint_type_valid :: #force_inline proc "contextless" (
	type_id: Entasis_Constraint_Type_ID,
) -> bool
{
	switch type_id
	{
		case 22, 23, 24, 25, 26, 27, 28, 29, 30, 31,
		32, 33, 34, 35, 36, 37, 38, 39, 40, 41,
		42, 43, 44, 45, 46, 47, 52, 53, 54, 55:
		return true;
	}
	return false;
}

abi_constraint_type_id :: #force_inline proc "contextless" (
	candidate: Entasis_Constraint_Type_ID,
) -> Entasis_Constraint_Type_ID
{
	if abi_constraint_type_valid(candidate)
	{
		return candidate;
	}
	return Entasis_Constraint_Type_ID(ENTASIS_CONSTRAINT_TYPE_INVALID);
}

abi_constraint_body_count :: #force_inline proc "contextless" (
	type_id: Entasis_Constraint_Type_ID,
) -> u32
{
	switch type_id
	{
		case 42, 43, 44, 45:
		return 1;
		case 36:
		return 3;
		case 32:
		return 4;
	}
	if abi_constraint_type_valid(type_id)
	{
		return 2;
	}
	return 0;
}

abi_servo_settings :: #force_inline proc "contextless" (
	maximum_speed, base_speed, maximum_force: f32,
) -> Entasis_Servo_Settings
{
	return Entasis_Servo_Settings(physics.servo_settings(
			maximum_speed, base_speed, maximum_force,
	));
}

abi_motor_settings :: #force_inline proc "contextless" (
	maximum_force, softness: f32,
) -> Entasis_Motor_Settings
{
	return Entasis_Motor_Settings(physics.motor_settings(
			maximum_force, softness,
	));
}

abi_constraint_pointer_aligned :: #force_inline proc "contextless" (
	pointer: rawptr, alignment: int,
) -> bool
{
	return pointer != nil && uintptr(pointer) % uintptr(alignment) == 0;
}

abi_constraint_add_typed :: proc "contextless" (
	resource: ^abi_world_resource,
	bodies: [^]Entasis_Body_Handle,
	body_count: u32,
	description: rawptr,
	description_size: u32,
	out_handle: ^Entasis_Constraint_Handle,
	diagnostic: ^Entasis_Diagnostic,
	$T: typeid,
) -> Entasis_Status
{
	if body_count != u32(physics.constraint_body_count(T)) ||
	description_size != u32(size_of(T)) ||
	!abi_constraint_pointer_aligned(description, align_of(T))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	core_bodies := (cast([^]physics.Body_Handle)bodies)[:int(body_count)];
	context = runtime.default_context();
	handle, status := physics.constraint_add(
		&resource.world, core_bodies, (^T)(description)^,
	);
	if status == .Ok
	{
		out_handle^ = abi_constraint_handle_from_core(handle);
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_constraint_add :: proc "contextless" (
	world: ^Entasis_World,
	type_id: Entasis_Constraint_Type_ID,
	bodies: [^]Entasis_Body_Handle,
	body_count: u32,
	description: rawptr,
	description_size: u32,
	out_handle: ^Entasis_Constraint_Handle,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_handle != nil
	{
		out_handle^ = {value=-1};
	}
	if out_handle == nil || description == nil || body_count == 0 || bodies == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	switch type_id
	{
		case 22:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Ball_Socket
		);
		case 23:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Angular_Hinge
		);
		case 24:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Angular_Swivel_Hinge
		);
		case 25:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Swing_Limit
		);
		case 26:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Twist_Servo
		);
		case 27:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Twist_Limit
		);
		case 28:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Twist_Motor
		);
		case 29:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Angular_Servo
		);
		case 30:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Angular_Motor
		);
		case 31:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Weld
		);
		case 32:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Volume_Constraint
		);
		case 33:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Distance_Servo
		);
		case 34:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Distance_Limit
		);
		case 35:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Center_Distance_Constraint
		);
		case 36:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Area_Constraint
		);
		case 37:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Point_On_Line_Servo
		);
		case 38:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Linear_Axis_Servo
		);
		case 39:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Linear_Axis_Motor
		);
		case 40:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Linear_Axis_Limit
		);
		case 41:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Angular_Axis_Motor
		);
		case 42:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.One_Body_Angular_Servo
		);
		case 43:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.One_Body_Angular_Motor
		);
		case 44:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.One_Body_Linear_Servo
		);
		case 45:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.One_Body_Linear_Motor
		);
		case 46:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Swivel_Hinge
		);
		case 47:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Hinge
		);
		case 52:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Ball_Socket_Motor
		);
		case 53:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Ball_Socket_Servo
		);
		case 54:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Angular_Axis_Gear_Motor
		);
		case 55:
		return abi_constraint_add_typed(
			resource,
			bodies,
			body_count,
			description,
			description_size,
			out_handle,
			diagnostic,
			physics.Center_Distance_Limit
		);
	}
	return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
}

abi_constraint_get_typed :: proc "contextless" (
	resource: ^abi_world_resource,
	handle: Entasis_Constraint_Handle,
	out_description: rawptr,
	description_size: u32,
	diagnostic: ^Entasis_Diagnostic,
	$T: typeid,
) -> Entasis_Status
{
	if description_size != u32(size_of(T)) ||
	!abi_constraint_pointer_aligned(out_description, align_of(T))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	status := physics.constraint_get(
		&resource.world, abi_constraint_handle_to_core(handle), (^T)(out_description),
	);
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_constraint_get :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Constraint_Handle,
	type_id: Entasis_Constraint_Type_ID,
	out_description: rawptr,
	description_size: u32,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_description == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	switch type_id
	{
		case 22:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Ball_Socket
		);
		case 23:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Angular_Hinge
		);
		case 24:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Angular_Swivel_Hinge
		);
		case 25:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Swing_Limit
		);
		case 26:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Twist_Servo
		);
		case 27:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Twist_Limit
		);
		case 28:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Twist_Motor
		);
		case 29:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Angular_Servo
		);
		case 30:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Angular_Motor
		);
		case 31:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Weld
		);
		case 32:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Volume_Constraint
		);
		case 33:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Distance_Servo
		);
		case 34:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Distance_Limit
		);
		case 35:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Center_Distance_Constraint
		);
		case 36:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Area_Constraint
		);
		case 37:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Point_On_Line_Servo
		);
		case 38:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Linear_Axis_Servo
		);
		case 39:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Linear_Axis_Motor
		);
		case 40:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Linear_Axis_Limit
		);
		case 41:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Angular_Axis_Motor
		);
		case 42:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.One_Body_Angular_Servo
		);
		case 43:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.One_Body_Angular_Motor
		);
		case 44:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.One_Body_Linear_Servo
		);
		case 45:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.One_Body_Linear_Motor
		);
		case 46:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Swivel_Hinge
		);
		case 47:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Hinge
		);
		case 52:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Ball_Socket_Motor
		);
		case 53:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Ball_Socket_Servo
		);
		case 54:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Angular_Axis_Gear_Motor
		);
		case 55:
		return abi_constraint_get_typed(
			resource,
			handle,
			out_description,
			description_size,
			diagnostic,
			physics.Center_Distance_Limit
		);
	}
	return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
}

abi_constraint_apply_typed :: proc "contextless" (
	resource: ^abi_world_resource,
	handle: Entasis_Constraint_Handle,
	description: rawptr,
	description_size: u32,
	diagnostic: ^Entasis_Diagnostic,
	$T: typeid,
) -> Entasis_Status
{
	if description_size != u32(size_of(T)) ||
	!abi_constraint_pointer_aligned(description, align_of(T))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	context = runtime.default_context();
	status := physics.constraint_apply(
		&resource.world, abi_constraint_handle_to_core(handle), (^T)(description)^,
	);
	return abi_status_finish(status, diagnostic, .Constraint_Register);
}

abi_constraint_apply :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Constraint_Handle,
	type_id: Entasis_Constraint_Type_ID,
	description: rawptr,
	description_size: u32,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if description == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	switch type_id
	{
		case 22:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Ball_Socket
		);
		case 23:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Angular_Hinge
		);
		case 24:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Angular_Swivel_Hinge
		);
		case 25:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Swing_Limit
		);
		case 26:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Twist_Servo
		);
		case 27:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Twist_Limit
		);
		case 28:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Twist_Motor
		);
		case 29:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Angular_Servo
		);
		case 30:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Angular_Motor
		);
		case 31:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Weld
		);
		case 32:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Volume_Constraint
		);
		case 33:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Distance_Servo
		);
		case 34:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Distance_Limit
		);
		case 35:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Center_Distance_Constraint
		);
		case 36:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Area_Constraint
		);
		case 37:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Point_On_Line_Servo
		);
		case 38:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Linear_Axis_Servo
		);
		case 39:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Linear_Axis_Motor
		);
		case 40:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Linear_Axis_Limit
		);
		case 41:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Angular_Axis_Motor
		);
		case 42:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.One_Body_Angular_Servo
		);
		case 43:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.One_Body_Angular_Motor
		);
		case 44:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.One_Body_Linear_Servo
		);
		case 45:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.One_Body_Linear_Motor
		);
		case 46:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Swivel_Hinge
		);
		case 47:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Hinge
		);
		case 52:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Ball_Socket_Motor
		);
		case 53:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Ball_Socket_Servo
		);
		case 54:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Angular_Axis_Gear_Motor
		);
		case 55:
		return abi_constraint_apply_typed(
			resource,
			handle,
			description,
			description_size,
			diagnostic,
			physics.Center_Distance_Limit
		);
	}
	return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
}

abi_constraint_remove :: proc "contextless" (
	world: ^Entasis_World,
	handle: Entasis_Constraint_Handle,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	return abi_status_finish(physics.constraint_remove(
			&resource.world, abi_constraint_handle_to_core(handle),
		), diagnostic, .Constraint_Register);
}

abi_constraint_add_batch_typed :: proc "contextless" (
	resource: ^abi_world_resource,
	bodies: [^]Entasis_Body_Handle,
	body_handle_count: u64,
	descriptions: rawptr,
	description_stride: u32,
	count: u64,
	out_handles: [^]Entasis_Constraint_Handle,
	out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
	$T: typeid,
) -> Entasis_Status
{
	if description_stride != u32(size_of(T)) ||
	!abi_constraint_pointer_aligned(descriptions, align_of(T))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	core_descriptions := (cast([^]T)descriptions)[:int(count)];
	core_handles := (cast([^]physics.Constraint_Handle)out_handles)[:int(count)];
	written := 0;
	status := physics.Status.Invalid_Argument;
	context = runtime.default_context();
	when T == physics.One_Body_Angular_Servo || T == physics.One_Body_Angular_Motor ||
	T == physics.One_Body_Linear_Servo || T == physics.One_Body_Linear_Motor
	{
		core_bodies := (cast([^]physics.Body_Handle)bodies)[:int(count)];
		written, status = physics.constraint_add_batch_1(
			&resource.world, core_bodies, core_descriptions, core_handles,
		);
	}
	else when T == physics.Area_Constraint
	{
		core_bodies := (cast([^][3]physics.Body_Handle)bodies)[:int(count)];
		written, status = physics.constraint_add_batch_3(
			&resource.world, core_bodies, core_descriptions, core_handles,
		);
	}
	else when T == physics.Volume_Constraint
	{
		core_bodies := (cast([^][4]physics.Body_Handle)bodies)[:int(count)];
		written, status = physics.constraint_add_batch_4(
			&resource.world, core_bodies, core_descriptions, core_handles,
		);
	}
	else
	{
		core_bodies := (cast([^][2]physics.Body_Handle)bodies)[:int(count)];
		written, status = physics.constraint_add_batch_2(
			&resource.world, core_bodies, core_descriptions, core_handles,
		);
	}
	if out_completed != nil
	{
		out_completed^ = u64(max(written, 0));
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register, i32(written));
}

abi_constraint_add_batch :: proc "contextless" (
	world: ^Entasis_World,
	type_id: Entasis_Constraint_Type_ID,
	bodies: [^]Entasis_Body_Handle,
	body_handle_count: u64,
	descriptions: rawptr,
	description_stride: u32,
	count: u64,
	out_handles: [^]Entasis_Constraint_Handle,
	out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	if !abi_count_valid(count) || !abi_count_valid(body_handle_count)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	arity := u64(abi_constraint_body_count(type_id));
	if arity == 0 || count > max(u64) / arity || body_handle_count != count * arity ||
	(count > 0 && (bodies == nil || descriptions == nil || out_handles == nil))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	if count == 0
	{
		return abi_status_finish(.Ok, diagnostic, .Constraint_Register);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	switch type_id
	{
		case 22:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Ball_Socket
		);
		case 23:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Angular_Hinge
		);
		case 24:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Angular_Swivel_Hinge
		);
		case 25:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Swing_Limit
		);
		case 26:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Twist_Servo
		);
		case 27:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Twist_Limit
		);
		case 28:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Twist_Motor
		);
		case 29:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Angular_Servo
		);
		case 30:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Angular_Motor
		);
		case 31:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Weld
		);
		case 32:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Volume_Constraint
		);
		case 33:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Distance_Servo
		);
		case 34:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Distance_Limit
		);
		case 35:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Center_Distance_Constraint
		);
		case 36:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Area_Constraint
		);
		case 37:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Point_On_Line_Servo
		);
		case 38:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Linear_Axis_Servo
		);
		case 39:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Linear_Axis_Motor
		);
		case 40:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Linear_Axis_Limit
		);
		case 41:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Angular_Axis_Motor
		);
		case 42:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.One_Body_Angular_Servo
		);
		case 43:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.One_Body_Angular_Motor
		);
		case 44:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.One_Body_Linear_Servo
		);
		case 45:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.One_Body_Linear_Motor
		);
		case 46:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Swivel_Hinge
		);
		case 47:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Hinge
		);
		case 52:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Ball_Socket_Motor
		);
		case 53:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Ball_Socket_Servo
		);
		case 54:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Angular_Axis_Gear_Motor
		);
		case 55:
		return abi_constraint_add_batch_typed(
			resource,
			bodies,
			body_handle_count,
			descriptions,
			description_stride,
			count,
			out_handles,
			out_completed,
			diagnostic,
			physics.Center_Distance_Limit
		);
	}
	return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
}

abi_constraint_apply_batch_typed :: proc "contextless" (
	resource: ^abi_world_resource,
	handles: [^]Entasis_Constraint_Handle,
	descriptions: rawptr,
	description_stride: u32,
	count: u64,
	out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
	$T: typeid,
) -> Entasis_Status
{
	if description_stride != u32(size_of(T)) ||
	!abi_constraint_pointer_aligned(descriptions, align_of(T))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	core_handles := (cast([^]physics.Constraint_Handle)handles)[:int(count)];
	core_descriptions := (cast([^]T)descriptions)[:int(count)];
	context = runtime.default_context();
	applied, status := physics.constraint_apply_batch(
		&resource.world, core_handles, core_descriptions,
	);
	if out_completed != nil
	{
		out_completed^ = u64(max(applied, 0));
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register, i32(applied));
}

abi_constraint_apply_batch :: proc "contextless" (
	world: ^Entasis_World,
	type_id: Entasis_Constraint_Type_ID,
	handles: [^]Entasis_Constraint_Handle,
	descriptions: rawptr,
	description_stride: u32,
	count: u64,
	out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	if !abi_count_valid(count) || !abi_constraint_type_valid(type_id) ||
	(count > 0 && (handles == nil || descriptions == nil))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	if count == 0
	{
		return abi_status_finish(.Ok, diagnostic, .Constraint_Register);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	switch type_id
	{
		case 22:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Ball_Socket
		);
		case 23:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Angular_Hinge
		);
		case 24:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Angular_Swivel_Hinge
		);
		case 25:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Swing_Limit
		);
		case 26:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Twist_Servo
		);
		case 27:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Twist_Limit
		);
		case 28:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Twist_Motor
		);
		case 29:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Angular_Servo
		);
		case 30:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Angular_Motor
		);
		case 31:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Weld
		);
		case 32:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Volume_Constraint
		);
		case 33:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Distance_Servo
		);
		case 34:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Distance_Limit
		);
		case 35:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Center_Distance_Constraint
		);
		case 36:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Area_Constraint
		);
		case 37:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Point_On_Line_Servo
		);
		case 38:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Linear_Axis_Servo
		);
		case 39:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Linear_Axis_Motor
		);
		case 40:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Linear_Axis_Limit
		);
		case 41:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Angular_Axis_Motor
		);
		case 42:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.One_Body_Angular_Servo
		);
		case 43:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.One_Body_Angular_Motor
		);
		case 44:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.One_Body_Linear_Servo
		);
		case 45:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.One_Body_Linear_Motor
		);
		case 46:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Swivel_Hinge
		);
		case 47:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Hinge
		);
		case 52:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Ball_Socket_Motor
		);
		case 53:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Ball_Socket_Servo
		);
		case 54:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Angular_Axis_Gear_Motor
		);
		case 55:
		return abi_constraint_apply_batch_typed(
			resource,
			handles,
			descriptions,
			description_stride,
			count,
			out_completed,
			diagnostic,
			physics.Center_Distance_Limit
		);
	}
	return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
}

abi_constraint_remove_batch :: proc "contextless" (
	world: ^Entasis_World,
	handles: [^]Entasis_Constraint_Handle,
	count: u64,
	out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	if !abi_count_valid(count) || (count > 0 && handles == nil)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Constraint_Register);
	}
	if count == 0
	{
		return abi_status_finish(.Ok, diagnostic, .Constraint_Register);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .Constraint_Register);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	core_handles := (cast([^]physics.Constraint_Handle)handles)[:int(count)];
	context = runtime.default_context();
	removed, status := physics.constraint_remove_batch(&resource.world, core_handles);
	if out_completed != nil
	{
		out_completed^ = u64(max(removed, 0));
	}
	return abi_status_finish(status, diagnostic, .Constraint_Register, i32(removed));
}
