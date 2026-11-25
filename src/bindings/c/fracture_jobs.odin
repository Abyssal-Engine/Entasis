// C-owned fixed job batch over the native caller-scheduled fracture worker
// source contexts are borrowed only for submission. no World is accessed here
package entasis_c

import memory "entasis:memory"

import "base:runtime"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import shared "entasis:bindings/c/shared"

ENTASIS_FRACTURE_WORKER_MAGIC :: u64(0x454E54464A4F4231);

abi_fracture_slot :: struct
{
	generation: u64,
	publication: destruction.Fracture_Publication,
	activation: ^abi_fracture_activation_resource,
}

// jobs are contiguous for native storage, slot metadata is separate from the
// geometry kernels. a batch is reused only after all its issued handles retire
// one caller executes native work at a time per worker. only cancellation may
// race advance, with generations/slot storage stable across that interval
abi_fracture_worker_resource :: struct
{
	magic: u64,
	allocator: shared.Allocator,
	native: destruction.Fracture_Worker,
	jobs: []destruction.Fracture_Job,
	slots: []abi_fracture_slot,
	allocation: rawptr,
	allocation_bytes: int,
	issued, collected, live: int,
	serial, last_sequence: u64,
}

abi_fracture_worker_get :: #force_inline proc "contextless" (
	worker: ^Entasis_Fracture_Worker,
) -> ^abi_fracture_worker_resource
{
	if worker == nil || worker.opaque == nil
	{
		return nil;
	}
	resource: ^abi_fracture_worker_resource = (^abi_fracture_worker_resource)(worker.opaque);
	if resource.magic != ENTASIS_FRACTURE_WORKER_MAGIC
	{
		return nil;
	}
	return resource;
}

abi_fracture_job_get :: #force_inline proc "contextless" (
	resource: ^abi_fracture_worker_resource, id: Entasis_Fracture_Job,
) -> ^destruction.Fracture_Job
{
	if id.reserved != 0 || id.generation == 0 || id.slot < 0 || int(id.slot) >= resource.issued ||
		resource.slots[int(id.slot)].generation != id.generation
	{
		return nil;
	}
	return &resource.jobs[int(id.slot)];
}

abi_fracture_finish :: proc "contextless" (
	status: destruction.Fracture_Job_Status, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	mapped: physics.Status;
	switch status
	{
		case .Ok: mapped = .Ok;
		case .Pending, .Capacity_Missing: mapped = .Capacity_Missing;
		case .Invalid_Argument, .Already_Consumed, .Cancelled: mapped = .Invalid_Argument;
		case .Invalid_Source, .Geometry_Rejected, .Cooking_Failed: mapped = .Invalid_Description;
		case .Stale: mapped = .Not_Found;
		case .Cleanup_Failed: mapped = .Shape_In_Use;
	}
	return abi_status_finish(mapped, diagnostic, .Asset_Import, 2304 + i32(status));
}

abi_fracture_worker_description_init :: proc "contextless" (
	out_description: ^Entasis_Fracture_Worker_Description,
) -> Entasis_Status
{
	if out_description == nil
	{
		return abi_status(.Invalid_Argument);
	}
	out_description^ = {struct_size=u32(size_of(Entasis_Fracture_Worker_Description)),
		struct_version=ENTASIS_STRUCT_VERSION, job_capacity=1, working_byte_limit=16777216, storage_byte_limit=1048576};
	return abi_status(.Ok);
}

abi_fracture_request_init :: proc "contextless" (out_request: ^Entasis_Fracture_Request) -> Entasis_Status
{
	if out_request == nil
	{
		return abi_status(.Invalid_Argument);
	}
	out_request^ = {struct_size=u32(size_of(Entasis_Fracture_Request)), struct_version=ENTASIS_STRUCT_VERSION,
		normal={x=1}, mass=1, limits={points=1024, faces=1024, indices=8192,
		output_bytes=8388608, working_bytes=16777216, cut_depth=16, fragments=2}};
	return abi_status(.Ok);
}

abi_fracture_worker_create :: proc "contextless" (
	description: ^Entasis_Fracture_Worker_Description,
	out_worker: ^Entasis_Fracture_Worker, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if description == nil || out_worker == nil || out_worker.opaque != nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if description.struct_size < u32(size_of(Entasis_Fracture_Worker_Description)) ||
		description.struct_version != ENTASIS_STRUCT_VERSION || description.job_capacity == 0 || description.working_byte_limit == 0
	{
		return abi_status_finish(.Invalid_Description, diagnostic, .Asset_Import);
	}
	per_slot: int = size_of(destruction.Fracture_Job) + size_of(abi_fracture_slot);
	maximum: u64 = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if description.job_capacity > min(u64(max(i32)), maximum / u64(per_slot)) ||
		description.job_capacity * u64(per_slot) + u64(size_of(abi_fracture_worker_resource)) > description.storage_byte_limit
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import);
	}
	memory_value: rawptr;
	allocator: shared.Allocator;
	status: physics.Status;
	memory_value, allocator, status = abi_resource_allocate(size_of(abi_fracture_worker_resource),
		align_of(abi_fracture_worker_resource), &description.allocator, .All_Owned);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource: ^abi_fracture_worker_resource = (^abi_fracture_worker_resource)(memory_value);
	resource.allocator = allocator;
	resource.allocation_bytes = int(description.job_capacity) * per_slot;
	resource.allocation, _, status = abi_resource_allocate_owned(resource.allocation_bytes, 8, &resource.allocator);
	if status == .Ok
	{
		resource.jobs = ([^]destruction.Fracture_Job)(resource.allocation)[:int(description.job_capacity)];
		resource.slots = ([^]abi_fracture_slot)(uintptr(resource.allocation) +
			uintptr(int(description.job_capacity) * size_of(destruction.Fracture_Job)))[:int(description.job_capacity)];
		context = runtime.default_context();
		status = destruction.fracture_worker_init(&resource.native, shared.Allocator_To_Core(&resource.allocator),
			int(description.job_capacity), description.working_byte_limit, 128);
	}
	if status != .Ok
	{
		if resource.allocation != nil
		{
			abi_resource_free(resource.allocation, resource.allocation_bytes, 8, &resource.allocator);
		}
		abi_resource_free(resource, size_of(abi_fracture_worker_resource), align_of(abi_fracture_worker_resource), &resource.allocator);
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource.magic = ENTASIS_FRACTURE_WORKER_MAGIC;
	out_worker.opaque = resource;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_fracture_worker_destroy :: proc "contextless" (
	worker: ^Entasis_Fracture_Worker, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.live != 0
	{
		return abi_status_finish(.Shape_In_Use, diagnostic, .Asset_Import);
	}
	context = runtime.default_context();
	status: physics.Status = destruction.fracture_worker_destroy(&resource.native);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	abi_resource_free(resource.allocation, resource.allocation_bytes, 8, &resource.allocator);
	resource.magic = 0;
	abi_resource_free(resource, size_of(abi_fracture_worker_resource), align_of(abi_fracture_worker_resource), &resource.allocator);
	worker.opaque = nil;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

// both public submission routes synchronously copy a validated immutable hull
abi_fracture_submit_snapshot :: proc "contextless" (
	resource: ^abi_fracture_worker_resource, source: ^cooking.Cooked_Hull,
	request: ^Entasis_Fracture_Request, out_job: ^Entasis_Fracture_Job, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if request == nil || out_job == nil || out_job.generation != 0 || out_job.slot != 0 || out_job.reserved != 0
	{
		return abi_fracture_finish(.Invalid_Argument, diagnostic);
	}
	if request.struct_size < u32(size_of(Entasis_Fracture_Request)) || request.struct_version != ENTASIS_STRUCT_VERSION ||
		request.reserved != 0 || (resource.serial != 0 && request.sequence <= resource.last_sequence)
	{
		return abi_fracture_finish(.Invalid_Argument, diagnostic);
	}
	if resource.issued == len(resource.jobs) || resource.serial == max(u64) ||
		request.limits.points > u64(max(int)) || request.limits.faces > u64(max(int)) || request.limits.indices > u64(max(int))
	{
		return abi_fracture_finish(.Capacity_Missing, diagnostic);
	}
	native_request: destruction.Fracture_Request = {
		token={object=request.token.object, generation=request.token.generation, revision=request.token.revision},
		sequence=request.sequence, plane_id=request.plane_id, mass=request.mass, source_depth=request.source_depth,
		plane={normal={request.normal.x, request.normal.y, request.normal.z}, offset=request.offset}};
	limits: destruction.Fracture_Limits = {points=int(request.limits.points), faces=int(request.limits.faces),
		indices=int(request.limits.indices), output_bytes=request.limits.output_bytes, working_bytes=request.limits.working_bytes,
		cut_depth=request.limits.cut_depth, fragments=request.limits.fragments};
	context = runtime.default_context();
	status: destruction.Fracture_Job_Status = destruction.fracture_job_prepare(&resource.native,
		&resource.jobs[resource.issued], source, native_request, limits);
	if status == .Ok
	{
		resource.serial += 1;
		resource.slots[resource.issued] = {generation=resource.serial};
		out_job^ = {generation=resource.serial, slot=i32(resource.issued)};
		resource.issued += 1;
		resource.live += 1;
		resource.last_sequence = request.sequence;
	}
	return abi_fracture_finish(status, diagnostic);
}

abi_fracture_job_submit :: proc "contextless" (
	worker: ^Entasis_Fracture_Worker, context_: ^Entasis_Destruction_Context, asset: Entasis_Destruction_Asset,
	shape_slot: u64, request: ^Entasis_Fracture_Request, out_job: ^Entasis_Fracture_Job, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	owner: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil || owner == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	slot: ^abi_destruction_asset_slot = abi_destruction_asset_get(owner, asset);
	if slot == nil || slot.state != .Ready || shape_slot >= u64(len(slot.bundle.hulls))
	{
		return abi_fracture_finish(.Invalid_Source, diagnostic);
	}
	return abi_fracture_submit_snapshot(resource, &slot.bundle.hulls[int(shape_slot)], request, out_job, diagnostic);
}

abi_fracture_job_submit_half :: proc "contextless" (
	worker: ^Entasis_Fracture_Worker, source_worker: ^Entasis_Fracture_Worker,
	source_job: Entasis_Fracture_Job, half: u32, request: ^Entasis_Fracture_Request,
	out_job: ^Entasis_Fracture_Job, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	source: ^abi_fracture_worker_resource = abi_fracture_worker_get(source_worker);
	if resource == nil || source == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	native: ^destruction.Fracture_Job = abi_fracture_job_get(source, source_job);
	if native == nil || half > 1 || int(source_job.slot) >= source.collected ||
		source.slots[int(source_job.slot)].publication.state != .Ready
	{
		return abi_fracture_finish(.Invalid_Source, diagnostic);
	}
	cooked: ^cooking.Cooked_Hull = &native.result.front.cooked;
	if half == 1
	{
		cooked = &native.result.back.cooked;
	}
	return abi_fracture_submit_snapshot(resource, cooked, request, out_job, diagnostic);
}

abi_fracture_job_advance :: proc "contextless" (
	worker: ^Entasis_Fracture_Worker, job: Entasis_Fracture_Job,
	operation_budget: u32, out_operations: ^u32, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	native: ^destruction.Fracture_Job = abi_fracture_job_get(resource, job);
	if native == nil || out_operations == nil
	{
		return abi_fracture_finish(.Invalid_Argument, diagnostic);
	}
	context = runtime.default_context();
	status: destruction.Fracture_Job_Status;
	status, out_operations^ = destruction.fracture_job_advance(native, operation_budget);
	return abi_fracture_finish(status, diagnostic);
}

abi_fracture_job_cancel :: proc "contextless" (
	worker: ^Entasis_Fracture_Worker, job: Entasis_Fracture_Job, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	native: ^destruction.Fracture_Job = abi_fracture_job_get(resource, job);
	// only immutable C slot metadata is read here. do not read native.state while
	// a worker may change it. collection/release are behind the caller's join
	if native == nil || (int(job.slot) < resource.collected && resource.slots[int(job.slot)].publication.state != .Ready)
	{
		return abi_fracture_finish(.Invalid_Argument, diagnostic);
	}
	destruction.fracture_job_request_cancel(native);
	return abi_fracture_finish(.Ok, diagnostic);
}

abi_fracture_collect_next :: proc "contextless" (
	worker: ^Entasis_Fracture_Worker, current: ^Entasis_Fracture_Token,
	out_completion: ^Entasis_Fracture_Completion, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if current == nil || out_completion == nil || resource.collected == resource.issued
	{
		return abi_fracture_finish(.Invalid_Argument, diagnostic);
	}
	index: int = resource.collected;
	tokens: [1]destruction.Fracture_Token = {{object=current.object, generation=current.generation, revision=current.revision}};
	publication: [1]destruction.Fracture_Publication;
	context = runtime.default_context();
	result: destruction.Fracture_Collection = destruction.fracture_jobs_collect(
		resource.jobs[index:index + 1], tokens[:], 0, publication[:], 1);
	if result.count == 0
	{
		return abi_fracture_finish(result.status, diagnostic);
	}
	resource.slots[index].publication = publication[0];
	resource.collected += 1;
	native: ^destruction.Fracture_Job = &resource.jobs[index];
	value: Entasis_Fracture_Completion = {
		job={generation=resource.slots[index].generation, slot=i32(index)},
		token={object=publication[0].token.object, generation=publication[0].token.generation, revision=publication[0].token.revision},
		sequence=publication[0].sequence, plane_id=native.request.plane_id, state=u32(publication[0].state),
		status=u32(publication[0].status), cook_status=u32(native.cook_status), clip_status=u32(native.clip_status)};
	if publication[0].state == .Ready
	{
		value.front_mass = native.result.front.mass;
		value.back_mass = native.result.back.mass;
		value.front_volume = native.result.front.volume;
		value.back_volume = native.result.back.volume;
		value.front_center = {native.result.front.cooked.center.x, native.result.front.cooked.center.y, native.result.front.cooked.center.z};
		value.back_center = {native.result.back.cooked.center.x, native.result.back.cooked.center.y, native.result.back.cooked.center.z};
	}
	out_completion^ = value;
	return abi_fracture_finish(.Ok, diagnostic);
}

abi_fracture_job_get_outcome :: proc "contextless" (
	worker: ^Entasis_Fracture_Worker, job: Entasis_Fracture_Job,
	out_outcome: ^Entasis_Cut_Outcome, out_reason: ^Entasis_Cooked_Cut_Rejection_Reason,
	diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	native: ^destruction.Fracture_Job = abi_fracture_job_get(resource, job);
	if native == nil || out_outcome == nil || out_reason == nil
	{
		return abi_fracture_finish(.Invalid_Argument, diagnostic);
	}
	if int(job.slot) >= resource.collected
	{
		return abi_fracture_finish(.Pending, diagnostic);
	}
	publication: destruction.Fracture_Publication = resource.slots[int(job.slot)].publication;
	outcome: cooking.Cut_Outcome = .Failed;
	#partial switch publication.state
	{
	case .Ready:
		outcome = .Complete;
	case .No_Cut:
		outcome = .No_Cut;
	case .Failed:
		if publication.status == .Cooking_Failed
		{
			outcome = cooking.cooked_cut_outcome(.Rejected, native.cook_status, native.cook_rejection);
		}
	}
	out_outcome^ = Entasis_Cut_Outcome(outcome);
	out_reason^ = Entasis_Cooked_Cut_Rejection_Reason(native.cook_rejection);
	return abi_fracture_finish(.Ok, diagnostic);
}

abi_fracture_job_encode_half :: proc "contextless" (
	worker: ^Entasis_Fracture_Worker, job: Entasis_Fracture_Job, half: u32,
	bytes: [^]u8, capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	native: ^destruction.Fracture_Job = abi_fracture_job_get(resource, job);
	if native == nil || half > 1 || out_required == nil || capacity > u64(max(int)) || (capacity != 0 && bytes == nil)
	{
		return abi_fracture_finish(.Invalid_Argument, diagnostic);
	}
	if int(job.slot) >= resource.collected || resource.slots[int(job.slot)].publication.state != .Ready
	{
		return abi_fracture_finish(.Already_Consumed, diagnostic);
	}
	cooked: ^cooking.Cooked_Hull = &native.result.front.cooked;
	if half == 1
	{
		cooked = &native.result.back.cooked;
	}
	required: int;
	status: physics.Status;
	required, status = cooking.prepared_hull_encoded_size(cooked);
	if status == .Ok
	{
		out_required^ = u64(required);
		if capacity < u64(required)
		{
			status = .Capacity_Missing;
		}
		else
		{
			_, status = cooking.prepared_hull_encode(cooked, bytes[:int(capacity)]);
		}
	}
	return abi_status_finish(status, diagnostic, .Asset_Import);
}

abi_fracture_job_release :: proc "contextless" (
	worker: ^Entasis_Fracture_Worker, job: ^Entasis_Fracture_Job, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_fracture_worker_resource = abi_fracture_worker_get(worker);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if job == nil
	{
		return abi_fracture_finish(.Invalid_Argument, diagnostic);
	}
	native: ^destruction.Fracture_Job = abi_fracture_job_get(resource, job^);
	if native == nil || int(job.slot) >= resource.collected
	{
		return abi_fracture_finish(.Already_Consumed, diagnostic);
	}
	if resource.slots[int(job.slot)].activation != nil
	{
		return abi_status_finish(.Shape_In_Use, diagnostic, .Asset_Import);
	}
	context = runtime.default_context();
	status: destruction.Fracture_Job_Status = destruction.fracture_job_release(native);
	if status == .Ok
	{
		resource.slots[int(job.slot)] = {};
		resource.live -= 1;
		job^ = {};
		if resource.live == 0
		{
			resource.issued = 0;
			resource.collected = 0;
		}
	}
	return abi_fracture_finish(status, diagnostic);
}
