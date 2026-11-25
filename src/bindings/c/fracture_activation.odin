// C runtime-cut ownership. all geometry, physical admission and mutation use the
// existing native Runtime_Cut and Replacement_Output. no scheduler or World hook
package entasis_c

import memory "entasis:memory"

import "base:runtime"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import shared "entasis:bindings/c/shared"

ENTASIS_FRACTURE_ACTIVATION_MAGIC :: u64(0x454e544641435431);

abi_fracture_activation_resource :: struct
{
	magic: u64,
	world: ^abi_world_resource,
	allocator: shared.Allocator,
	allocation_bytes: int,
	metadata: cooking.Cooking_Context,
	cut: destruction.Runtime_Cut,
	worker: ^abi_fracture_worker_resource,
	job: Entasis_Fracture_Job,
	output: destruction.Replacement_Output,
	events: [1]destruction.Replacement_Event,
	fragments: [2]destruction.Published_Fragment,
	serial: u64,
}

abi_fracture_activation_get :: #force_inline proc "contextless" (
	activation: ^Entasis_Fracture_Activation,
) -> ^abi_fracture_activation_resource
{
	if activation == nil || activation.opaque == nil
	{
		return nil;
	}
	resource: ^abi_fracture_activation_resource = (^abi_fracture_activation_resource)(activation.opaque);
	if resource.magic != ENTASIS_FRACTURE_ACTIVATION_MAGIC
	{
		return nil;
	}
	return resource;
}

abi_fracture_activation_status :: proc "contextless" (
	status: destruction.Runtime_Cut_Status, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	mapped: physics.Status;
	switch status
	{
		case .Ok, .No_Cut: mapped = .Ok;
		case .Invalid_Argument, .Job_Not_Ready, .Cancelled, .In_Use: mapped = .Invalid_Argument;
		case .Invalid_World: mapped = .Disposed;
		case .Stale: mapped = .Not_Found;
		case .Source_Mismatch, .Physical_Rejected: mapped = .Invalid_Description;
		case .Capacity_Missing, .Staging_Failed: mapped = .Capacity_Missing;
		case .Commit_Failed: mapped = .Invalid_Argument;
		case .Cleanup_Blocked: mapped = .Shape_In_Use;
	}
	return abi_status_finish(mapped, diagnostic, .Asset_Import, 2560 + i32(status));
}

abi_fracture_activation_acquire :: proc "contextless" (
	resource: ^abi_fracture_activation_resource, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.world.header.access != .Ready || resource.cut.transaction.state != .Empty
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import,
			11 if resource.cut.transaction.state == .Faulted else 10);
	}
	resource.world.header.access = .Exclusive;
	return abi_status(.Ok);
}

abi_fracture_activation_release_world :: proc "contextless" (resource: ^abi_fracture_activation_resource)
{
	if resource.cut.transaction.state == .Empty
	{
		abi_world_release(resource.world);
	}
}

// native metadata retirement clears this pointer only after all job-backed
// hulls are no longer borrowed. imported shapes/events have independent owners
abi_fracture_activation_release_job :: proc "contextless" (resource: ^abi_fracture_activation_resource)
{
	if resource.worker != nil && resource.cut.publication.job == nil
	{
		resource.worker.slots[int(resource.job.slot)].activation = nil;
		resource.worker = nil;
		resource.job = {};
	}
}

abi_fracture_job_import_source :: proc "contextless" (
	worker: ^Entasis_Fracture_Worker, job: Entasis_Fracture_Job, world: ^Entasis_World,
	out_shape: ^Entasis_Shape_Handle, out_inertia: ^Entasis_Body_Inertia, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	native: ^destruction.Fracture_Job = abi_fracture_job_get(resource, job);
	if native == nil || out_shape == nil || out_inertia == nil || int(job.slot) >= resource.collected ||
		resource.slots[int(job.slot)].publication.state != .Ready
	{
		return abi_fracture_finish(.Invalid_Argument, diagnostic);
	}
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		if abi_world_get(world) == nil
		{
			return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
		}
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	world_owner: ^abi_world_resource;
	result: Entasis_Status;
	world_owner, result = abi_world_resource_for_domain(world, diagnostic, .Asset_Import);
	if world_owner == nil
	{
		return result;
	}
	defer abi_world_release(world_owner);
	context = runtime.default_context();
	handle: physics.Shape_Handle;
	inertia: physics.Body_Inertia;
	status: physics.Status;
	inertia, status = simulation.convex_hull_inertia(&native.snapshot, native.request.mass);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	handle, status = physics.shape_import_convex_hull(&world_owner.world, &native.snapshot);
	if status == .Ok
	{
		out_shape^ = abi_shape_handle_from_core(handle);
		out_inertia^ = abi_inertia_from_core(inertia);
	}
	return abi_status_finish(status, diagnostic, .Asset_Import);
}

abi_fracture_activation_create :: proc "contextless" (
	world: ^Entasis_World, description: ^Entasis_Destruction_Physical_Description,
	out_activation: ^Entasis_Fracture_Activation, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if description == nil || out_activation == nil || out_activation.opaque != nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if description.struct_size < u32(size_of(Entasis_Destruction_Physical_Description)) ||
		description.struct_version != ENTASIS_STRUCT_VERSION
	{
		return abi_status_finish(.Invalid_Description, diagnostic, .Asset_Import);
	}
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		if abi_world_get(world) == nil
		{
			return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
		}
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	world_owner: ^abi_world_resource;
	result: Entasis_Status;
	world_owner, result = abi_world_resource_for_domain(world, diagnostic, .Asset_Import);
	if world_owner == nil
	{
		return result;
	}
	defer abi_world_release(world_owner);
	maximum: u64 = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	header: int = size_of(abi_fracture_activation_resource);
	if world_owner.destruction_binding_count == max(i32) || description.detached_capacity > u64(max(i32)) ||
		description.detached_capacity > (maximum - u64(header)) / u64(size_of(physics.Constraint_Info))
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import);
	}
	bytes: int = header + int(description.detached_capacity) * size_of(physics.Constraint_Info);
	if u64(bytes) > description.storage_byte_limit
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import);
	}
	memory_value: rawptr;
	status: physics.Status;
	memory_value, _, status = abi_resource_allocate_owned(bytes, align_of(abi_fracture_activation_resource), &world_owner.allocator);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource: ^abi_fracture_activation_resource = (^abi_fracture_activation_resource)(memory_value);
	resource.world = world_owner;
	resource.allocator = world_owner.allocator;
	resource.allocation_bytes = bytes;
	context = runtime.default_context();
	status = cooking.cooking_context_init_with_allocator(&resource.metadata,
		shared.Allocator_To_Core(&resource.allocator), 128, 4);
	if status != .Ok
	{
		abi_resource_free(resource, bytes, align_of(abi_fracture_activation_resource), &world_owner.allocator);
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource.output = {events=resource.events[:], fragments=resource.fragments[:],
		detached=([^]physics.Constraint_Info)(uintptr(resource) + uintptr(header))[:int(description.detached_capacity)]};
	resource.magic = ENTASIS_FRACTURE_ACTIVATION_MAGIC;
	world_owner.destruction_binding_count += 1;
	out_activation.opaque = resource;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_fracture_activation_prepare :: proc "contextless" (
	activation: ^Entasis_Fracture_Activation, worker: ^Entasis_Fracture_Worker,
	job: Entasis_Fracture_Job, current: ^Entasis_Fracture_Token, parent: Entasis_Body_Handle,
	material: ^Entasis_Material, source: ^Entasis_Fracture_Activation, source_component: i32,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_activation_resource = abi_fracture_activation_get(activation);
	result: Entasis_Status = abi_fracture_activation_acquire(resource, diagnostic);
	if result != abi_status(.Ok)
	{
		return result;
	}
	defer abi_fracture_activation_release_world(resource);
	jobs: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	if jobs == nil || current == nil || material == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if resource.cut.state != .Empty || resource.output.event_count != 0 || resource.worker != nil
	{
		return abi_fracture_activation_status(.In_Use, diagnostic);
	}
	native: ^destruction.Fracture_Job = abi_fracture_job_get(jobs, job);
	if native == nil || int(job.slot) >= jobs.collected || jobs.slots[int(job.slot)].publication.state != .Ready ||
		jobs.slots[int(job.slot)].activation != nil
	{
		return abi_fracture_activation_status(.Job_Not_Ready, diagnostic);
	}
	token: destruction.Fracture_Token = {object=current.object, generation=current.generation, revision=current.revision};
	publication: destruction.Fracture_Publication = jobs.slots[int(job.slot)].publication;
	status: destruction.Runtime_Cut_Status = destruction.runtime_cut_publication_status(publication, token);
	if status != .Ok
	{
		return abi_fracture_activation_status(status, diagnostic);
	}
	mapping: ^destruction.Body_Map;
	if source != nil
	{
		previous: ^abi_fracture_activation_resource = abi_fracture_activation_get(source);
		if previous == nil || previous == resource || previous.world != resource.world ||
			previous.cut.state != .Active || previous.output.event_count != 0 || previous.worker != nil ||
			source_component < 0 || source_component > 1
		{
			return abi_fracture_activation_status(.Invalid_Argument, diagnostic);
		}
		mapping = &previous.cut.mapping;
	}
	context = runtime.default_context();
	awake: physics.Status = physics.body_awaken(&resource.world.world, abi_body_handle_to_core(parent));
	if awake != .Ok
	{
		return abi_status_finish(awake, diagnostic, .Asset_Import);
	}
	resource.worker = jobs;
	resource.job = job;
	jobs.slots[int(job.slot)].activation = resource;
	status = destruction.runtime_cut_prepare(&resource.world.world, &resource.metadata, publication, token,
		abi_body_handle_to_core(parent), {friction=material.friction, maximum_recovery_velocity=material.maximum_recovery_velocity,
		spring=abi_spring_to_core(material.spring)}, &resource.cut, mapping, destruction.Component_ID(source_component));
	abi_fracture_activation_release_job(resource);
	return abi_fracture_activation_status(status, diagnostic);
}

abi_fracture_activation_discard :: proc "contextless" (
	activation: ^Entasis_Fracture_Activation, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_activation_resource = abi_fracture_activation_get(activation);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.cut.state == .Active || resource.output.event_count != 0 || resource.cut.transaction.state == .Faulted
	{
		return abi_fracture_activation_status(.In_Use, diagnostic);
	}
	// only this transaction owns an exclusive fence retained after partial rollback
	if resource.cut.transaction.state != .Rolling_Back
	{
		result: Entasis_Status = abi_fracture_activation_acquire(resource, diagnostic);
		if result != abi_status(.Ok)
		{
			return result;
		}
	}
	defer abi_fracture_activation_release_world(resource);
	if resource.cut.state == .Empty
	{
		return abi_status_finish(.Ok, diagnostic, .Asset_Import);
	}
	context = runtime.default_context();
	status: destruction.Runtime_Cut_Status = destruction.runtime_cut_discard(&resource.world.world, &resource.cut);
	abi_fracture_activation_release_job(resource);
	return abi_fracture_activation_status(status, diagnostic);
}

abi_fracture_activation_commit :: proc "contextless" (
	activation: ^Entasis_Fracture_Activation, current: ^Entasis_Fracture_Token,
	external_policy: Entasis_Destruction_External_Policy,
	out_result: ^Entasis_Destruction_Replacement_Result, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_activation_resource = abi_fracture_activation_get(activation);
	result: Entasis_Status = abi_fracture_activation_acquire(resource, diagnostic);
	if result != abi_status(.Ok)
	{
		return result;
	}
	defer abi_fracture_activation_release_world(resource);
	if current == nil || out_result == nil || external_policy > 1
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if resource.cut.state != .Ready || resource.output.event_count != 0
	{
		return abi_fracture_activation_status(.In_Use, diagnostic);
	}
	if resource.serial == max(u64)
	{
		return abi_fracture_activation_status(.Capacity_Missing, diagnostic);
	}
	// a pre-commit rejection must not replay counts from an earlier failed attempt
	resource.cut.commit_result = {};
	context = runtime.default_context();
	status: destruction.Runtime_Cut_Status = destruction.runtime_cut_commit(&resource.world.world, &resource.cut,
		{object=current.object, generation=current.generation, revision=current.revision}, &resource.output,
		destruction.External_Constraint_Policy(external_policy));
	batch: u64 = 0;
	if resource.output.event_count != 0
	{
		resource.serial += 1;
		batch = resource.serial;
	}
	abi_fracture_activation_release_job(resource);
	out_result^ = {batch=batch, added=u64(resource.cut.commit_result.added), native_status=u32(status),
		cause=abi_status(resource.cut.commit_result.cause)};
	if status == .Commit_Failed
	{
		return abi_destruction_commit_finish(resource.cut.commit_result.status, resource.cut.commit_result.cause, diagnostic);
	}
	return abi_fracture_activation_status(status, diagnostic);
}

abi_fracture_activation_finish :: proc "contextless" (
	activation: ^Entasis_Fracture_Activation, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_activation_resource = abi_fracture_activation_get(activation);
	result: Entasis_Status = abi_fracture_activation_acquire(resource, diagnostic);
	if result != abi_status(.Ok)
	{
		return result;
	}
	defer abi_fracture_activation_release_world(resource);
	context = runtime.default_context();
	status: destruction.Runtime_Cut_Status = destruction.runtime_cut_finish(&resource.cut);
	abi_fracture_activation_release_job(resource);
	return abi_fracture_activation_status(status, diagnostic);
}

abi_fracture_activation_event_get :: proc "contextless" (
	activation: ^Entasis_Fracture_Activation, out_event: ^Entasis_Fracture_Activation_Event,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_activation_resource = abi_fracture_activation_get(activation);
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
	lineage: destruction.Runtime_Cut_Lineage = resource.cut.lineage;
	out_event^ = {batch=resource.serial, parent_token={object=lineage.parent_token.object,
		generation=lineage.parent_token.generation, revision=lineage.parent_token.revision},
		sequence=lineage.sequence, plane_id=lineage.plane_id, parent=abi_body_handle_from_core(resource.events[0].parent),
		source_depth=lineage.source_depth, fragment_count=u64(resource.output.fragment_count),
		detached_count=u64(resource.output.detached_count)};
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_fracture_activation_fragments_copy :: proc "contextless" (
	activation: ^Entasis_Fracture_Activation, batch: u64, output: [^]Entasis_Destruction_Fragment,
	capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_activation_resource = abi_fracture_activation_get(activation);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.output.event_count == 0 || resource.serial != batch
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	status: physics.Status = abi_destruction_copy_admit(output, capacity, u64(resource.output.fragment_count),
		size_of(Entasis_Destruction_Fragment), out_required);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	for index: int = 0; index < int(resource.output.fragment_count); index += 1
	{
		value: destruction.Published_Fragment = resource.output.fragments[index];
		output[index] = {component=i32(value.component), body=abi_body_handle_from_core(value.body)};
	}
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_fracture_activation_detached_copy :: proc "contextless" (
	activation: ^Entasis_Fracture_Activation, batch: u64, output: [^]Entasis_Constraint_Info,
	capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_activation_resource = abi_fracture_activation_get(activation);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.output.event_count == 0 || resource.serial != batch
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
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

abi_fracture_activation_event_release :: proc "contextless" (
	activation: ^Entasis_Fracture_Activation, batch: u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_activation_resource = abi_fracture_activation_get(activation);
	result: Entasis_Status = abi_fracture_activation_acquire(resource, diagnostic);
	if result != abi_status(.Ok)
	{
		return result;
	}
	defer abi_fracture_activation_release_world(resource);
	if resource.output.event_count == 0 || resource.serial != batch
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	context = runtime.default_context();
	return abi_destruction_commit_finish(destruction.replacement_output_release(&resource.world.world, &resource.output), .Ok, diagnostic);
}

abi_fracture_activation_remove_body :: proc "contextless" (
	activation: ^Entasis_Fracture_Activation, component: i32, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_activation_resource = abi_fracture_activation_get(activation);
	result: Entasis_Status = abi_fracture_activation_acquire(resource, diagnostic);
	if result != abi_status(.Ok)
	{
		return result;
	}
	defer abi_fracture_activation_release_world(resource);
	if component < 0 || component > 1 || resource.cut.state != .Active || resource.output.event_count != 0 ||
		resource.worker != nil || resource.cut.mapping.state != .Ready
	{
		return abi_fracture_activation_status(.In_Use, diagnostic);
	}
	context = runtime.default_context();
	body: physics.Body_Handle = resource.cut.mapping.entries[int(component)].body;
	if body != physics.body_handle_invalid()
	{
		status: physics.Status = physics.body_awaken(&resource.world.world, body);
		if status != .Ok
		{
			return abi_status_finish(status, diagnostic, .Asset_Import);
		}
	}
	return abi_destruction_commit_finish(destruction.body_map_remove(&resource.world.world,
		&resource.cut.mapping, destruction.Component_ID(component)), .Ok, diagnostic);
}

abi_fracture_activation_destroy :: proc "contextless" (
	activation: ^Entasis_Fracture_Activation, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_activation_resource = abi_fracture_activation_get(activation);
	result: Entasis_Status = abi_fracture_activation_acquire(resource, diagnostic);
	if result != abi_status(.Ok)
	{
		return result;
	}
	world: ^abi_world_resource = resource.world;
	defer abi_world_release(world);
	if resource.worker != nil || resource.output.event_count != 0 ||
		(resource.cut.state != .Empty && resource.cut.state != .Active)
	{
		return abi_fracture_activation_status(.In_Use, diagnostic);
	}
	context = runtime.default_context();
	if resource.cut.state == .Active
	{
		if resource.cut.mapping.state != .Ready
		{
			return abi_fracture_activation_status(.In_Use, diagnostic);
		}
		for entry in resource.cut.mapping.entries
		{
			if entry.body != physics.body_handle_invalid() || entry.owned_shape != physics.shape_handle_invalid()
			{
				return abi_fracture_activation_status(.In_Use, diagnostic);
			}
		}
		status: destruction.Runtime_Cut_Status = destruction.runtime_cut_destroy(&world.world, &resource.cut);
		if status != .Ok
		{
			return abi_fracture_activation_status(status, diagnostic);
		}
	}
	status: physics.Status = cooking.cooking_context_destroy(&resource.metadata);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	world.destruction_binding_count -= 1;
	resource.magic = 0;
	abi_resource_free(resource, resource.allocation_bytes, align_of(abi_fracture_activation_resource), &world.allocator);
	activation.opaque = nil;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}
