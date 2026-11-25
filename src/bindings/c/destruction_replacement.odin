// physical batch sequencing only. native split/stage/commit own the algorithms
package entasis_c

import "base:runtime"
import destruction "entasis:destruction"
import physics "entasis:physics"

abi_destruction_logical_state :: enum u8
{
	Blocked,
	Ready,
}

// the logical release boundary asks this only while a graph batch is retained
// physical acknowledgements never erase the graph, both owners must finish
abi_destruction_physical_logical_ready :: proc "contextless" (
	resource: ^abi_destruction_physical_resource,
) -> abi_destruction_logical_state
{
	if resource.stage.state != .Empty || resource.transaction.state != .Empty || resource.output.event_count != 0 ||
		resource.logical_batch != resource.workspace.batch_serial
	{
		return .Blocked;
	}
	for index: int = 0; index < resource.workspace.event_count; index += 1
	{
		if resource.resolved[index] != .Consumed
		{
			return .Blocked;
		}
	}
	return .Ready;
}

abi_destruction_physical_prepare :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, batch: u64, source: i32,
	anchor_policy: Entasis_Destruction_Anchor_Policy, out_pieces: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	status: Entasis_Status = abi_destruction_physical_acquire(resource, diagnostic);
	if status != abi_status(.Ok)
	{
		return status;
	}
	defer abi_destruction_physical_release_world(resource);
	if out_pieces == nil || source < 0 || int(source) >= len(resource.mapping.entries) || anchor_policy > 2
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if resource.stage.state != .Empty || resource.output.event_count != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 10);
	}
	work: ^abi_destruction_workspace_resource = resource.workspace;
	if work.event_count == 0 || batch != work.batch_serial
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import, 7);
	}
	if resource.logical_batch != batch
	{
		for index: int = 0; index < work.event_count; index += 1
		{
			resource.resolved[index] = .Pending;
		}
		resource.logical_batch = batch;
	}
	start: int = 0;
	for start < work.event_count && i32(work.graph.changes[start].source) != source
	{
		start += 1;
	}
	if start == work.event_count || resource.resolved[start] != .Pending
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	end: int = start + 1;
	for end < work.event_count && work.graph.changes[end].source == destruction.Component_ID(source)
	{
		end += 1;
	}
	// a no-change partition requires no native body association or mutation
	if end - start == 1
	{
		resource.resolved[start] = .Consumed;
		out_pieces^ = 0;
		return abi_destruction_split_finish(.No_Split, diagnostic);
	}
	body: physics.Body_Handle = resource.mapping.entries[int(source)].body;
	if body == physics.body_handle_invalid()
	{
		return abi_destruction_commit_finish(.Stale_Target, .Ok, diagnostic);
	}
	context = runtime.default_context();
	native_status: physics.Status = physics.body_awaken(&resource.world.world, body);
	if native_status != .Ok
	{
		return abi_status_finish(native_status, diagnostic, .Asset_Import);
	}
	target: destruction.Staging_Target;
	parent: physics.Body_State;
	stage_status: destruction.Staging_Status;
	target, parent, stage_status = destruction.staging_target_capture(&resource.world.world, body);
	if stage_status != .Ok
	{
		return abi_destruction_staging_finish(stage_status, diagnostic);
	}
	split_status: destruction.Split_Status;
	resource.plan, split_status = destruction.split_plan_prepare(work.owner.instances, work.instance,
		resource.mass, parent, work.graph.changes[start:end], resource.plan_workspace, destruction.Anchor_Policy(anchor_policy));
	if split_status != .Ok
	{
		return abi_destruction_split_finish(split_status, diagnostic);
	}
	stage_status = destruction.shape_stage_prepare(&resource.world.world, &resource.cache, target,
		work.owner.instances, resource.plan, resource.plan_workspace, &resource.stage);
	if stage_status != .Ok
	{
		return abi_destruction_staging_finish(stage_status, diagnostic, resource.stage.cause);
	}
	resource.group_start = start;
	resource.group_count = end - start;
	out_pieces^ = u64(resource.plan.piece_count);
	return abi_destruction_staging_finish(.Ok, diagnostic);
}

abi_destruction_physical_discard :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.state != .Active || resource.output.event_count != 0 || resource.transaction.state == .Faulted
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 11 if resource.transaction.state == .Faulted else 10);
	}
	context = runtime.default_context();
	if resource.transaction.state == .Rolling_Back
	{
		// only this journal owns an access fence left by its failed commit
		defer abi_destruction_physical_release_world(resource);
		return abi_destruction_commit_finish(destruction.replacement_cleanup(&resource.world.world, &resource.transaction), .Ok, diagnostic);
	}
	status: Entasis_Status = abi_destruction_physical_acquire(resource, diagnostic);
	if status != abi_status(.Ok)
	{
		return status;
	}
	defer abi_destruction_physical_release_world(resource);
	if resource.stage.state == .Empty
	{
		return abi_status_finish(.Ok, diagnostic, .Asset_Import);
	}
	return abi_destruction_staging_finish(destruction.shape_stage_discard(&resource.world.world, &resource.stage), diagnostic);
}

abi_destruction_physical_commit :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, external_policy: Entasis_Destruction_External_Policy,
	out_result: ^Entasis_Destruction_Replacement_Result, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	status: Entasis_Status = abi_destruction_physical_acquire(resource, diagnostic);
	if status != abi_status(.Ok)
	{
		return status;
	}
	defer abi_destruction_physical_release_world(resource);
	if out_result == nil || external_policy > 1
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if resource.stage.state != .Ready || resource.output.event_count != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 10);
	}
	if resource.physical_serial == max(u64)
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import, 8);
	}
	context = runtime.default_context();
	result: destruction.Commit_Result = destruction.replacement_commit(&resource.world.world, &resource.mapping,
		resource.workspace.owner.instances, resource.plan, resource.plan_workspace, &resource.stage,
		&resource.transaction, &resource.output, destruction.External_Constraint_Policy(external_policy));
	batch: u64 = 0;
	if result.status == .Ok
	{
		resource.physical_serial += 1;
		batch = resource.physical_serial;
		for index: int = resource.group_start; index < resource.group_start + resource.group_count; index += 1
		{
			resource.resolved[index] = .Consumed;
		}
	}
	out_result^ = {batch=batch, added=u64(result.added), native_status=u32(result.status), cause=abi_status(result.cause)};
	return abi_destruction_commit_finish(result.status, result.cause, diagnostic);
}

abi_destruction_physical_event_get :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, out_event: ^Entasis_Destruction_Replacement_Event,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if out_event == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if resource.output.event_count == 0
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	event: destruction.Replacement_Event = resource.event[0];
	out_event^ = {batch=resource.physical_serial, logical_batch=resource.logical_batch,
		source=i32(event.source), parent=abi_body_handle_from_core(event.parent),
		fragment_count=u64(resource.output.fragment_count), detached_count=u64(resource.output.detached_count)};
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_physical_fragments_copy :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, batch: u64,
	output: [^]Entasis_Destruction_Fragment, capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.output.event_count == 0 || batch != resource.physical_serial
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import, 7);
	}
	status: physics.Status = abi_destruction_copy_admit(output, capacity, u64(resource.output.fragment_count),
		size_of(Entasis_Destruction_Fragment), out_required);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	for index: int = 0; index < int(resource.output.fragment_count); index += 1
	{
		fragment: destruction.Published_Fragment = resource.output.fragments[index];
		output[index] = {component=i32(fragment.component), body=abi_body_handle_from_core(fragment.body)};
	}
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_physical_detached_copy :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, batch: u64,
	output: [^]Entasis_Constraint_Info, capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.output.event_count == 0 || batch != resource.physical_serial
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import, 7);
	}
	status: physics.Status = abi_destruction_copy_admit(output, capacity, u64(resource.output.detached_count),
		size_of(Entasis_Constraint_Info), out_required);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	for index: int = 0; index < int(resource.output.detached_count); index += 1
	{
		output[index] = abi_constraint_info_from_core(resource.output.detached[index]);
	}
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_physical_event_release :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, batch: u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	status: Entasis_Status = abi_destruction_physical_acquire(resource, diagnostic);
	if status != abi_status(.Ok)
	{
		return status;
	}
	defer abi_destruction_physical_release_world(resource);
	if resource.output.event_count == 0 || batch != resource.physical_serial
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import, 7);
	}
	context = runtime.default_context();
	return abi_destruction_commit_finish(destruction.replacement_output_release(&resource.world.world, &resource.output), .Ok, diagnostic);
}
