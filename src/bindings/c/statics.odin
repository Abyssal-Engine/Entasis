package entasis_c

import "base:runtime"
import physics "entasis:physics"

abi_static_body :: #force_inline proc "contextless" (
	shape: Entasis_Shape_Handle,
	pose: Entasis_Rigid_Pose,
	continuity: Entasis_Continuous_Detection,
) -> Entasis_Static_Description
{
	return abi_static_description_from_core(physics.static_body(
			abi_shape_handle_to_core(shape), abi_pose_to_core(pose), abi_continuity_to_core(continuity),
	));
}

abi_awakening_to_core :: #force_inline proc "contextless" (
	awakening: Entasis_Awakening_Policy,
) -> (physics.Awakening_Policy, physics.Status)
{
	if awakening > 1
	{
		return {}, .Invalid_Argument;
	}
	return physics.Awakening_Policy(awakening), .Ok;
}

abi_static_add :: proc "contextless" (
	world: ^Entasis_World, description: ^Entasis_Static_Description,
	awakening: Entasis_Awakening_Policy, out_handle: ^Entasis_Static_Handle,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_handle != nil
	{
		out_handle^ = abi_static_handle_invalid();
	}
	if description == nil || out_handle == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	wake, wake_status := abi_awakening_to_core(awakening);
	if wake_status != .Ok
	{
		return abi_status_finish(wake_status, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	handle, status := physics.static_add(&resource.world, abi_static_description_to_core(description^), wake);
	if status == .Ok
	{
		out_handle^ = abi_static_handle_from_core(handle);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_static_get :: proc "contextless" (
	world: ^Entasis_World, handle: Entasis_Static_Handle,
	out_state: ^Entasis_Static_State, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_state == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	out_state^ = {};
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	state, status := physics.static_get(&resource.world, abi_static_handle_to_core(handle));
	if status == .Ok
	{
		out_state^ = abi_static_description_from_core(state);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_static_apply :: proc "contextless" (
	world: ^Entasis_World, handle: Entasis_Static_Handle,
	description: ^Entasis_Static_Description, awakening: Entasis_Awakening_Policy,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if description == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	wake, wake_status := abi_awakening_to_core(awakening);
	if wake_status != .Ok
	{
		return abi_status_finish(wake_status, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	return abi_status_finish(physics.static_apply(
			&resource.world, abi_static_handle_to_core(handle), abi_static_description_to_core(description^), wake,
		), diagnostic, .None);
}

abi_static_remove :: proc "contextless" (
	world: ^Entasis_World, handle: Entasis_Static_Handle,
	awakening: Entasis_Awakening_Policy, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	wake, wake_status := abi_awakening_to_core(awakening);
	if wake_status != .Ok
	{
		return abi_status_finish(wake_status, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	return abi_status_finish(physics.static_remove(
			&resource.world, abi_static_handle_to_core(handle), wake,
		), diagnostic, .None);
}

abi_static_set_pose :: proc "contextless" (
	world: ^Entasis_World, handle: Entasis_Static_Handle,
	value: ^Entasis_Rigid_Pose, awakening: Entasis_Awakening_Policy,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if value == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	wake, wake_status := abi_awakening_to_core(awakening);
	if wake_status != .Ok
	{
		return abi_status_finish(wake_status, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	return abi_status_finish(physics.static_set_pose(
			&resource.world, abi_static_handle_to_core(handle), abi_pose_to_core(value^), wake,
		), diagnostic, .None);
}

abi_static_set_shape :: proc "contextless" (
	world: ^Entasis_World, handle: Entasis_Static_Handle,
	shape: Entasis_Shape_Handle, awakening: Entasis_Awakening_Policy,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	wake, wake_status := abi_awakening_to_core(awakening);
	if wake_status != .Ok
	{
		return abi_status_finish(wake_status, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	return abi_status_finish(physics.static_set_shape(
			&resource.world, abi_static_handle_to_core(handle), abi_shape_handle_to_core(shape), wake,
		), diagnostic, .None);
}

abi_static_set_continuity :: proc "contextless" (
	world: ^Entasis_World, handle: Entasis_Static_Handle,
	value: ^Entasis_Continuous_Detection, awakening: Entasis_Awakening_Policy,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if value == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	wake, wake_status := abi_awakening_to_core(awakening);
	if wake_status != .Ok
	{
		return abi_status_finish(wake_status, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	return abi_status_finish(physics.static_set_continuity(
			&resource.world, abi_static_handle_to_core(handle), abi_continuity_to_core(value^), wake,
		), diagnostic, .None);
}

abi_static_add_batch :: #force_inline proc "contextless" (
	world: ^Entasis_World, descriptions: [^]Entasis_Static_Description,
	count: u64, awakening: Entasis_Awakening_Policy,
	out_handles: [^]Entasis_Static_Handle, out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	if !abi_count_valid(count) || (count > 0 && (descriptions == nil || out_handles == nil))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	wake, wake_status := abi_awakening_to_core(awakening);
	if wake_status != .Ok
	{
		return abi_status_finish(wake_status, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	core_descriptions := (cast([^]physics.Static_Description)descriptions)[:int(count)];
	core_handles := (cast([^]physics.Static_Handle)out_handles)[:int(count)];
	completed, status := physics.static_add_batch(
		&resource.world, core_descriptions, core_handles, wake,
	);
	if out_completed != nil
	{
		out_completed^ = u64(completed);
	}
	return abi_status_finish(status, diagnostic, .None, i32(completed));
}

abi_static_get_batch :: proc "contextless" (
	world: ^Entasis_World, handles: [^]Entasis_Static_Handle,
	count: u64, out_states: [^]Entasis_Static_State,
	out_completed: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	if !abi_count_valid(count) || (count > 0 && (handles == nil || out_states == nil))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None, access_mode=.Read_Only);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	for index in 0 ..< int(count)
	{
		state, status := physics.static_get(&resource.world, abi_static_handle_to_core(handles[index]));
		if status != .Ok
		{
			return abi_status_finish(status, diagnostic, .None, i32(index));
		}
		out_states[index] = abi_static_description_from_core(state);
		if out_completed != nil
		{
			out_completed^ = u64(index + 1);
		}
	}
	return abi_status_finish(.Ok, diagnostic, .None);
}

abi_static_apply_batch :: #force_inline proc "contextless" (
	world: ^Entasis_World, handles: [^]Entasis_Static_Handle,
	descriptions: [^]Entasis_Static_Description, count: u64,
	awakening: Entasis_Awakening_Policy, out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	if !abi_count_valid(count) || (count > 0 && (handles == nil || descriptions == nil))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	wake, wake_status := abi_awakening_to_core(awakening);
	if wake_status != .Ok
	{
		return abi_status_finish(wake_status, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	core_handles := (cast([^]physics.Static_Handle)handles)[:int(count)];
	core_descriptions := (cast([^]physics.Static_Description)descriptions)[:int(count)];
	completed, status := physics.static_apply_batch(
		&resource.world, core_handles, core_descriptions, wake,
	);
	if out_completed != nil
	{
		out_completed^ = u64(completed);
	}
	return abi_status_finish(status, diagnostic, .None, i32(completed));
}

abi_static_remove_batch :: #force_inline proc "contextless" (
	world: ^Entasis_World, handles: [^]Entasis_Static_Handle,
	count: u64, awakening: Entasis_Awakening_Policy,
	out_completed: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	if !abi_count_valid(count) || (count > 0 && handles == nil)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	wake, wake_status := abi_awakening_to_core(awakening);
	if wake_status != .Ok
	{
		return abi_status_finish(wake_status, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	core_handles := (cast([^]physics.Static_Handle)handles)[:int(count)];
	completed, status := physics.static_remove_batch(&resource.world, core_handles, wake);
	if out_completed != nil
	{
		out_completed^ = u64(completed);
	}
	return abi_status_finish(status, diagnostic, .None, i32(completed));
}

abi_static_set_pose_batch :: proc "contextless" (
	world: ^Entasis_World, handles: [^]Entasis_Static_Handle,
	values: [^]Entasis_Rigid_Pose, count: u64,
	awakening: Entasis_Awakening_Policy, out_completed: ^u64,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	abi_batch_begin(out_completed);
	if !abi_count_valid(count) || (count > 0 && (handles == nil || values == nil))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	wake, wake_status := abi_awakening_to_core(awakening);
	if wake_status != .Ok
	{
		return abi_status_finish(wake_status, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	context = runtime.default_context();
	for index in 0 ..< int(count)
	{
		status := physics.static_set_pose(
			&resource.world,
			abi_static_handle_to_core(handles[index]),
			abi_pose_to_core(values[index]),
			wake
		);
		if status != .Ok
		{
			return abi_status_finish(status, diagnostic, .None, i32(index));
		}
		if out_completed != nil
		{
			out_completed^ = u64(index + 1);
		}
	}
	return abi_status_finish(.Ok, diagnostic, .None);
}

abi_static_awakening_bridge :: struct
{
	callback: Entasis_Static_Awakening_Filter_Proc,
	user_context: rawptr,
}

abi_static_awakening_filter :: proc "contextless" (raw: rawptr, body: physics.Body_Handle) -> physics.Collision_Testing_State
{
	bridge := cast(^abi_static_awakening_bridge)raw;
	return .Allow if bridge.callback(bridge.user_context, abi_body_handle_from_core(body)) != 0 else .Reject;
}

abi_static_add_filtered :: proc "contextless" (
	world: ^Entasis_World, description: ^Entasis_Static_Description,
	filter: Entasis_Static_Awakening_Filter_Proc, user_context: rawptr,
	out_handle: ^Entasis_Static_Handle, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if out_handle != nil
	{
		out_handle^ = abi_static_handle_invalid();
	}
	if description == nil || out_handle == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	bridge := abi_static_awakening_bridge{callback=filter, user_context=user_context};
	core_filter: physics.Static_Awakening_Filter_Proc;
	if filter != nil
	{
		core_filter = abi_static_awakening_filter;
	}
	context = runtime.default_context();
	handle, status := physics.static_add_filtered(&resource.world, abi_static_description_to_core(description^), core_filter, &bridge);
	if status == .Ok
	{
		out_handle^ = abi_static_handle_from_core(handle);
	}
	return abi_status_finish(status, diagnostic, .None);
}

abi_static_remove_filtered :: proc "contextless" (
	world: ^Entasis_World, handle: Entasis_Static_Handle,
	filter: Entasis_Static_Awakening_Filter_Proc, user_context: rawptr,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	bridge := abi_static_awakening_bridge{callback=filter, user_context=user_context};
	core_filter: physics.Static_Awakening_Filter_Proc;
	if filter != nil
	{
		core_filter = abi_static_awakening_filter;
	}
	context = runtime.default_context();
	return abi_status_finish(physics.static_remove_filtered(&resource.world, abi_static_handle_to_core(handle), core_filter, &bridge), diagnostic, .None);
}

abi_static_apply_filtered :: proc "contextless" (
	world: ^Entasis_World, handle: Entasis_Static_Handle, description: ^Entasis_Static_Description,
	filter: Entasis_Static_Awakening_Filter_Proc, user_context: rawptr,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if description == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .None);
	}
	resource, ready := abi_world_resource_for_domain(world, diagnostic, .None);
	defer abi_world_release(resource);
	if resource == nil
	{
		return ready;
	}
	bridge := abi_static_awakening_bridge{callback=filter, user_context=user_context};
	core_filter: physics.Static_Awakening_Filter_Proc;
	if filter != nil
	{
		core_filter = abi_static_awakening_filter;
	}
	context = runtime.default_context();
	return abi_status_finish(physics.static_apply_filtered(&resource.world, abi_static_handle_to_core(handle), abi_static_description_to_core(description^), core_filter, &bridge), diagnostic, .None);
}
