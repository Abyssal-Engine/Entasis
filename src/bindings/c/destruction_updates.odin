// exclusive C damage/graph boundary. native owners retain all arithmetic and
// topology algorithms. held logical events are not physical replacement events
package entasis_c

import memory "entasis:memory"

import destruction "entasis:destruction"
import physics "entasis:physics"

ENTASIS_DESTRUCTION_WORKSPACE_MAGIC :: u64(0x454E544455504431);

abi_destruction_workspace_resource :: struct
{
	magic: u64,
	owner: ^abi_destruction_context_resource,
	instance: destruction.Instance_ID,
	queue: destruction.Damage_Queue,
	translation: []destruction.Damage_Command,
	graph: destruction.Connectivity_Workspace,
	allocation: rawptr,
	allocation_bytes: int,
	batch_serial: u64,
	event_count, event_members: int,
	physical: ^abi_destruction_physical_resource,
}

abi_destruction_workspace_get :: #force_inline proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace,
) -> ^abi_destruction_workspace_resource
{
	if workspace == nil || workspace.opaque == nil
	{
		return nil;
	}
	resource: ^abi_destruction_workspace_resource = (^abi_destruction_workspace_resource)(workspace.opaque);
	if resource.magic != ENTASIS_DESTRUCTION_WORKSPACE_MAGIC
	{
		return nil;
	}
	return resource;
}

abi_destruction_damage_finish :: proc "contextless" (
	status: destruction.Damage_Status, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	mapped: physics.Status;
	switch status
	{
		case .Ok: mapped = .Ok;
		case .Invalid_Argument: mapped = .Invalid_Argument;
		case .Invalid_Command: mapped = .Invalid_Description;
		case .Stale_Instance: mapped = .Not_Found;
		case .Capacity_Missing, .Work_Remaining: mapped = .Capacity_Missing;
	}
	return abi_status_finish(mapped, diagnostic, .Asset_Import, 768 + i32(status));
}

abi_destruction_connectivity_finish :: proc "contextless" (
	status: destruction.Connectivity_Status, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	mapped: physics.Status;
	switch status
	{
		case .Ok: mapped = .Ok;
		case .Invalid_Argument: mapped = .Invalid_Argument;
		case .Stale_Instance: mapped = .Not_Found;
		case .Capacity_Missing, .Work_Remaining: mapped = .Capacity_Missing;
	}
	return abi_status_finish(mapped, diagnostic, .Asset_Import, 1024 + i32(status));
}

abi_destruction_workspace_description_init :: proc "contextless" (
	out_description: ^Entasis_Destruction_Workspace_Description,
) -> Entasis_Status
{
	if out_description == nil
	{
		return abi_status(.Invalid_Argument);
	}
	out_description^ = {struct_size=u32(size_of(Entasis_Destruction_Workspace_Description)),
		struct_version=ENTASIS_STRUCT_VERSION, command_capacity=1, change_capacity=1, storage_byte_limit=1048576};
	return abi_status(.Ok);
}

// cold admission. one allocation for the owner, one for aligned graph/queue
// backing. count checks precede multiplication, narrowing, allocation and views
// only a successfully constructed owner acquires the instance's exclusive lease
abi_destruction_workspace_create :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, instance: Entasis_Destruction_Instance,
	description: ^Entasis_Destruction_Workspace_Description,
	out_workspace: ^Entasis_Destruction_Workspace, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	owner: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if owner == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if description == nil || out_workspace == nil || out_workspace.opaque != nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if description.struct_size < u32(size_of(Entasis_Destruction_Workspace_Description)) ||
		description.struct_version != ENTASIS_STRUCT_VERSION
	{
		return abi_status_finish(.Invalid_Description, diagnostic, .Asset_Import);
	}
	native: ^destruction.Instance;
	instance_status: destruction.Instance_Status;
	native, instance_status = abi_destruction_instance_get(owner, instance);
	if instance_status != .Ok
	{
		return abi_destruction_instance_finish(instance_status, diagnostic);
	}
	if owner.instance_workspaces[int(instance.slot)] != nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Instance_In_Use));
	}
	maximum: u64 = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if description.command_capacity > min(u64(max(i32)), maximum / u64(2 * size_of(destruction.Damage_Command))) ||
		description.change_capacity > u64(max(i32))
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import);
	}
	layout: destruction.Connectivity_Layout;
	graph_status: destruction.Connectivity_Status;
	layout, graph_status = destruction.connectivity_storage_layout(len(native.asset.chunks),
		int(native.asset.support_chunk_count), int(description.change_capacity));
	if graph_status != .Ok
	{
		return abi_destruction_connectivity_finish(graph_status, diagnostic);
	}
	graph_bytes: int = layout.word_count * size_of(u64);
	command_count: int = int(description.command_capacity);
	command_bytes: int = command_count * size_of(destruction.Damage_Command);
	allocation_bytes: int = graph_bytes + 2 * command_bytes;
	if u64(allocation_bytes) > maximum ||
		u64(allocation_bytes + size_of(abi_destruction_workspace_resource)) > description.storage_byte_limit
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import);
	}
	memory_value: rawptr;
	status: physics.Status;
	memory_value, _, status = abi_resource_allocate_owned(size_of(abi_destruction_workspace_resource),
		align_of(abi_destruction_workspace_resource), &owner.allocator);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource: ^abi_destruction_workspace_resource = (^abi_destruction_workspace_resource)(memory_value);
	resource.owner = owner;
	resource.instance = {generation=instance.generation, slot=instance.slot};
	resource.allocation, _, status = abi_resource_allocate_owned(allocation_bytes, 8, &owner.allocator);
	if status != .Ok
	{
		abi_resource_free(resource, size_of(abi_destruction_workspace_resource),
			align_of(abi_destruction_workspace_resource), &owner.allocator);
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource.allocation_bytes = allocation_bytes;
	// shapes/counts above prove both native bindings. retain explicit results
	// rather than publishing a partially bound lease on any native rejection
	resource.graph, graph_status = destruction.connectivity_workspace_bind(
		([^]u64)(resource.allocation)[:layout.word_count], len(native.asset.chunks),
		int(native.asset.support_chunk_count), int(description.change_capacity));
	ring: []destruction.Damage_Command = ([^]destruction.Damage_Command)(uintptr(resource.allocation) + uintptr(graph_bytes))[:command_count];
	resource.translation = ([^]destruction.Damage_Command)(uintptr(resource.allocation) + uintptr(graph_bytes + command_bytes))[:command_count];
	damage_status: destruction.Damage_Status;
	resource.queue, damage_status = destruction.damage_queue_bind(owner.instances, ring);
	if graph_status != .Ok || damage_status != .Ok
	{
		abi_resource_free(resource.allocation, allocation_bytes, 8, &owner.allocator);
		abi_resource_free(resource, size_of(abi_destruction_workspace_resource),
			align_of(abi_destruction_workspace_resource), &owner.allocator);
		return abi_status_finish(.Invalid_Description, diagnostic, .Asset_Import);
	}
	resource.magic = ENTASIS_DESTRUCTION_WORKSPACE_MAGIC;
	owner.instance_workspaces[int(instance.slot)] = resource;
	out_workspace.opaque = resource;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_workspace_destroy :: proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_workspace_resource = abi_destruction_workspace_get(workspace);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.queue.count != 0 || resource.event_count != 0 || resource.physical != nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Workspace_Busy));
	}
	owner: ^abi_destruction_context_resource = resource.owner;
	owner.instance_workspaces[int(resource.instance.slot)] = nil;
	abi_resource_free(resource.allocation, resource.allocation_bytes, 8, &owner.allocator);
	resource.magic = 0;
	abi_resource_free(resource, size_of(abi_destruction_workspace_resource),
		align_of(abi_destruction_workspace_resource), &owner.allocator);
	workspace.opaque = nil;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_workspace_get_counts :: proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace, out_counts: ^Entasis_Destruction_Workspace_Counts,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_workspace_resource = abi_destruction_workspace_get(workspace);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if out_counts == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	batch: u64 = 0;
	if resource.event_count != 0
	{
		batch = resource.batch_serial;
	}
	out_counts^ = {queued_commands=u64(resource.queue.count), component_events=u64(resource.event_count),
		event_members=u64(resource.event_members), batch=batch,
		storage_bytes=u64(size_of(abi_destruction_workspace_resource) + resource.allocation_bytes)};
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_damage_enqueue :: proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace, commands: [^]Entasis_Destruction_Damage_Command,
	count: u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_workspace_resource = abi_destruction_workspace_get(workspace);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if count > u64(max(int) / size_of(Entasis_Destruction_Damage_Command)) || (count != 0 && commands == nil)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if count > u64(len(resource.queue.commands) - resource.queue.count)
	{
		return abi_destruction_damage_finish(.Capacity_Missing, diagnostic);
	}
	for index: int = 0; index < int(count); index += 1
	{
		command: Entasis_Destruction_Damage_Command = commands[index];
		resource.translation[index] = {instance=resource.instance, sequence=command.sequence,
			bond=destruction.Bond_ID(command.bond), amount=command.amount};
	}
	return abi_destruction_damage_finish(destruction.damage_enqueue(&resource.queue, resource.translation[:int(count)]), diagnostic);
}

abi_destruction_damage_apply :: proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace, maximum_commands: u64,
	out_result: ^Entasis_Destruction_Damage_Result, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_workspace_resource = abi_destruction_workspace_get(workspace);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if out_result == nil || maximum_commands > u64(max(int))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if resource.event_count != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Workspace_Busy));
	}
	result: destruction.Damage_Result = destruction.damage_apply(&resource.queue, int(maximum_commands));
	out_result^ = {processed=u64(result.processed), broken=u64(result.broken), remaining=u64(resource.queue.count),
		status=Entasis_Destruction_Damage_Status(result.status)};
	return abi_destruction_damage_finish(result.status, diagnostic);
}

abi_destruction_damage_discard :: proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace, count: u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_workspace_resource = abi_destruction_workspace_get(workspace);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if count > u64(max(int))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	return abi_destruction_damage_finish(destruction.damage_discard(&resource.queue, int(count)), diagnostic);
}

// keep every native published prefix, including on capacity/work exhaustion
// no native instance mutation is allowed while its membership is borrowed by
// these records. queueing future damage is safe, applying it is not
abi_destruction_connectivity_update :: proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace, maximum_work: u64,
	out_result: ^Entasis_Destruction_Connectivity_Result, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_workspace_resource = abi_destruction_workspace_get(workspace);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if out_result == nil || maximum_work > u64(max(int))
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if resource.event_count != 0 || resource.queue.count != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Workspace_Busy));
	}
	if resource.batch_serial == max(u64)
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Batch_Generation_Exhausted));
	}
	result: destruction.Connectivity_Result = destruction.connectivity_update(resource.owner.instances,
		resource.instance, &resource.graph, int(maximum_work));
	resource.event_count = result.published;
	resource.event_members = 0;
	batch: u64 = 0;
	if result.published != 0
	{
		resource.batch_serial += 1;
		batch = resource.batch_serial;
		for index: int = 0; index < result.published; index += 1
		{
			resource.event_members += int(resource.graph.changes[index].range.count);
		}
	}
	out_result^ = {processed=u64(result.processed), published=u64(result.published), work=u64(result.work),
		remaining_dirty=u64(resource.owner.instances[int(resource.instance.slot)].dirty_count),
		batch=batch, status=Entasis_Destruction_Connectivity_Status(result.status)};
	return abi_destruction_connectivity_finish(result.status, diagnostic);
}

abi_destruction_component_events_copy :: proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace, batch: u64,
	output: [^]Entasis_Destruction_Component_Event, capacity: u64,
	out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_workspace_resource = abi_destruction_workspace_get(workspace);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.event_count == 0 || batch != resource.batch_serial
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Stale_Batch));
	}
	status: physics.Status = abi_destruction_copy_admit(output, capacity, u64(resource.event_count),
		size_of(Entasis_Destruction_Component_Event), out_required);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	start: u64 = 0;
	for index: int = 0; index < resource.event_count; index += 1
	{
		change: destruction.Component_Change = resource.graph.changes[index];
		output[index] = {source=i32(change.source), component=i32(change.component), member_start=start,
			member_count=u64(change.range.count), anchor=u32(change.anchor)};
		start += u64(change.range.count);
	}
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_component_event_members_copy :: proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace, batch: u64,
	output: [^]i32, capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_workspace_resource = abi_destruction_workspace_get(workspace);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.event_count == 0 || batch != resource.batch_serial
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Stale_Batch));
	}
	status: physics.Status = abi_destruction_copy_admit(output, capacity, u64(resource.event_members), size_of(i32), out_required);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	members: []destruction.Chunk_ID = resource.owner.instances[int(resource.instance.slot)].component_members;
	start: int = 0;
	for index: int = 0; index < resource.event_count; index += 1
	{
		range: destruction.Component_Range = resource.graph.changes[index].range;
		for member: int = 0; member < int(range.count); member += 1
		{
			output[start + member] = i32(members[int(range.start) + member]);
		}
		start += int(range.count);
	}
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_component_events_release :: proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace, batch: u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_workspace_resource = abi_destruction_workspace_get(workspace);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.event_count == 0 || batch != resource.batch_serial
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Stale_Batch));
	}
	if resource.physical != nil && abi_destruction_physical_logical_ready(resource.physical) != .Ready
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 10);
	}
	resource.event_count = 0;
	resource.event_members = 0;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}
