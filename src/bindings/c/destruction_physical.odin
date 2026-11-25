// C physical ownership. reuses native mass, cache, mapping and transaction owners
// cold fixed reservations derive from the admitted asset, not a global scene cap
package entasis_c

import memory "entasis:memory"
import simulation "entasis:internal/simulation"

import "base:runtime"
import destruction "entasis:destruction"
import physics "entasis:physics"

ENTASIS_DESTRUCTION_PHYSICAL_MAGIC :: u64(0x454e544450485931);
abi_destruction_physical_state :: enum u8
{
	Active,
	Retiring,
}
abi_destruction_source_state :: enum u8
{
	Pending,
	Consumed,
}
abi_destruction_physical_resource :: struct
{
	magic: u64,
	workspace: ^abi_destruction_workspace_resource,
	world: ^abi_world_resource,
	allocation: rawptr,
	allocation_bytes: int,
	mass: destruction.Split_Mass_Data,
	plan: destruction.Split_Plan,
	plan_workspace: destruction.Split_Plan_Workspace,
	cache: destruction.Shape_Cache,
	stage: destruction.Shape_Stage,
	mapping: destruction.Body_Map,
	transaction: destruction.Replacement_Transaction,
	output: destruction.Replacement_Output,
	event: [1]destruction.Replacement_Event,
	resolved: []abi_destruction_source_state,
	logical_batch, physical_serial: u64,
	group_start, group_count: int,
	state: abi_destruction_physical_state,
}

abi_destruction_physical_get :: #force_inline proc "contextless" (
	handle: ^Entasis_Destruction_Physical,
) -> ^abi_destruction_physical_resource
{
	if handle == nil || handle.opaque == nil
	{
		return nil;
	}
	resource: ^abi_destruction_physical_resource = (^abi_destruction_physical_resource)(handle.opaque);
	if resource.magic != ENTASIS_DESTRUCTION_PHYSICAL_MAGIC
	{
		return nil;
	}
	return resource;
}

// public C external/lifetime admission only. an unfinished native body rollback
// owns the World exclusive phase across calls. only discard may finish it
abi_destruction_physical_acquire :: proc "contextless" (
	resource: ^abi_destruction_physical_resource, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.state != .Active || resource.transaction.state != .Empty
	{
		detail: i32 = 10;
		if resource.transaction.state == .Faulted
		{
			detail = 11;
		}
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, detail);
	}
	if resource.world.header.access != .Ready
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 9);
	}
	resource.world.header.access = .Exclusive;
	return abi_status(.Ok);
}

abi_destruction_physical_release_world :: proc "contextless" (resource: ^abi_destruction_physical_resource)
{
	if resource.transaction.state == .Empty
	{
		abi_world_release(resource.world);
	}
}

abi_destruction_split_finish :: proc "contextless" (
	status: destruction.Split_Status, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	mapped: physics.Status;
	switch status
	{
		case .Ok, .No_Split: mapped = .Ok;
		case .Capacity_Missing: mapped = .Capacity_Missing;
		case .Stale_Instance: mapped = .Not_Found;
		case .Parent_Mismatch, .Mass_Not_Representable, .Invalid_Asset: mapped = .Invalid_Description;
		case .Invalid_Argument, .Invalid_Changes, .Pending_Damage: mapped = .Invalid_Argument;
	}
	return abi_status_finish(mapped, diagnostic, .Asset_Import, 1280 + i32(status));
}

abi_destruction_staging_finish :: proc "contextless" (
	status: destruction.Staging_Status, diagnostic: ^Entasis_Diagnostic, cause: physics.Status = .Ok,
) -> Entasis_Status
{
	mapped: physics.Status;
	switch status
	{
		case .Ok: mapped = .Ok;
		case .Capacity_Missing: mapped = .Capacity_Missing;
		case .Import_Failed: mapped = cause if cause != .Ok else .Invalid_Description;
		case .Stale_Target, .Stale_Instance: mapped = .Not_Found;
		case .Invalid_World: mapped = .Disposed;
		case .Invalid_Asset: mapped = .Invalid_Description;
		case .Invalid_Argument, .Changed_Partition, .In_Use, .Cleanup_Blocked: mapped = .Invalid_Argument;
	}
	return abi_status_finish(mapped, diagnostic, .Asset_Import, 1536 + i32(status));
}

abi_destruction_commit_finish :: proc "contextless" (
	status: destruction.Commit_Status, cause: physics.Status, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	mapped: physics.Status;
	switch status
	{
		case .Ok: mapped = .Ok;
		case .Capacity_Missing: mapped = .Capacity_Missing;
		case .Stale_Target, .Stale_Instance: mapped = .Not_Found;
		case .Invalid_World: mapped = .Disposed;
		case .Structural_Failure:
			mapped = cause if cause != .Ok else .Invalid_Argument;
		case .Invalid_Argument, .Changed_Partition, .In_Use, .Sleeping_Parent,
			.External_Constraint, .Anchored_Component, .Cleanup_Blocked: mapped = .Invalid_Argument;
	}
	return abi_status_finish(mapped, diagnostic, .Asset_Import, 1792 + i32(status));
}

abi_destruction_physical_description_init :: proc "contextless" (
	out_description: ^Entasis_Destruction_Physical_Description,
) -> Entasis_Status
{
	if out_description == nil
	{
		return abi_status(.Invalid_Argument);
	}
	out_description^ = {struct_size=u32(size_of(Entasis_Destruction_Physical_Description)),
		struct_version=ENTASIS_STRUCT_VERSION, storage_byte_limit=1048576};
	return abi_status(.Ok);
}

// stable header plus one aligned block. no private heap or per-fragment owners
// the native pool is separately owned by the World and can grow during imports
abi_destruction_physical_create :: proc "contextless" (
	workspace: ^Entasis_Destruction_Workspace, world: ^Entasis_World,
	description: ^Entasis_Destruction_Physical_Description,
	out_physical: ^Entasis_Destruction_Physical, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	work: ^abi_destruction_workspace_resource = abi_destruction_workspace_get(workspace);
	if work == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if description == nil || out_physical == nil || out_physical.opaque != nil || work.physical != nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 9);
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
	if world_owner.destruction_binding_count == max(i32) || description.detached_capacity > u64(max(i32))
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import);
	}
	asset: ^destruction.Asset = work.owner.instances[int(work.instance.slot)].asset;
	supports: int = int(asset.support_chunk_count);
	slots: int = len(asset.shape_slots);
	plan_layout: destruction.Split_Plan_Layout;
	split_status: destruction.Split_Status;
	plan_layout, split_status = destruction.split_plan_storage_layout(supports, supports);
	if split_status != .Ok
	{
		return abi_destruction_split_finish(split_status, diagnostic);
	}
	counts: [12]int = {len(asset.chunks), plan_layout.word_count, supports, slots, supports, supports,
		slots, supports, supports, supports, int(description.detached_capacity), len(work.graph.changes)};
	strides: [12]int = {size_of(physics.Compound_Mass_Child), size_of(u64), size_of(destruction.Component_Body),
		size_of(physics.Shape_Handle), size_of(physics.Body_State), size_of(physics.Shape_Handle), size_of(i32),
		size_of(physics.Compound_Child), size_of(physics.Body_Handle), size_of(destruction.Published_Fragment),
		size_of(physics.Constraint_Info), size_of(abi_destruction_source_state)};
	offsets: [12]int;
	bytes: int = 0;
	maximum: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	for count, index in counts
	{
		if count > (maximum - bytes - 31) / strides[index]
		{
			return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import);
		}
		offsets[index] = bytes;
		bytes = (bytes + count * strides[index] + 31) & ~int(31);
	}
	if u64(bytes + size_of(abi_destruction_physical_resource)) > description.storage_byte_limit
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import);
	}
	memory_value: rawptr;
	status: physics.Status;
	memory_value, _, status = abi_resource_allocate_owned(size_of(abi_destruction_physical_resource),
		align_of(abi_destruction_physical_resource), &work.owner.allocator);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource: ^abi_destruction_physical_resource = (^abi_destruction_physical_resource)(memory_value);
	resource.workspace = work;
	resource.world = world_owner;
	resource.allocation, _, status = abi_resource_allocate_owned(bytes, 32, &work.owner.allocator);
	if status != .Ok
	{
		abi_resource_free(resource, size_of(abi_destruction_physical_resource), align_of(abi_destruction_physical_resource), &work.owner.allocator);
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource.allocation_bytes = bytes;
	base: uintptr = uintptr(resource.allocation);
	resource.mass, split_status = destruction.split_mass_prepare(asset,
		([^]physics.Compound_Mass_Child)(base + uintptr(offsets[0]))[:counts[0]]);
	if split_status == .Ok
	{
		resource.plan_workspace, split_status = destruction.split_plan_workspace_bind(
			([^]u64)(base + uintptr(offsets[1]))[:counts[1]], supports, supports);
	}
	stage_status: destruction.Staging_Status = .Invalid_Asset;
	commit_status: destruction.Commit_Status = .Invalid_Argument;
	if split_status == .Ok
	{
		context = runtime.default_context();
		resource.cache, stage_status = destruction.shape_cache_bind(&world_owner.world, asset,
			([^]physics.Shape_Handle)(base + uintptr(offsets[3]))[:slots]);
		resource.mapping, commit_status = destruction.body_map_bind(&world_owner.world, work.owner.instances, work.instance,
			([^]destruction.Component_Body)(base + uintptr(offsets[2]))[:supports]);
	}
	if split_status != .Ok || stage_status != .Ok || commit_status != .Ok
	{
		abi_resource_free(resource.allocation, bytes, 32, &work.owner.allocator);
		abi_resource_free(resource, size_of(abi_destruction_physical_resource), align_of(abi_destruction_physical_resource), &work.owner.allocator);
		if split_status != .Ok
		{
			return abi_destruction_split_finish(split_status, diagnostic);
		}
		if stage_status != .Ok
		{
			return abi_destruction_staging_finish(stage_status, diagnostic);
		}
		return abi_destruction_commit_finish(commit_status, .Ok, diagnostic);
	}
	resource.stage.bodies = ([^]physics.Body_State)(base + uintptr(offsets[4]))[:supports];
	resource.stage.shapes = ([^]physics.Shape_Handle)(base + uintptr(offsets[5]))[:supports];
	resource.stage.new_slots = ([^]i32)(base + uintptr(offsets[6]))[:slots];
	resource.stage.children = ([^]physics.Compound_Child)(base + uintptr(offsets[7]))[:supports];
	resource.transaction.handles = ([^]physics.Body_Handle)(base + uintptr(offsets[8]))[:supports];
	resource.output.events = resource.event[:];
	resource.output.fragments = ([^]destruction.Published_Fragment)(base + uintptr(offsets[9]))[:supports];
	resource.output.detached = ([^]physics.Constraint_Info)(base + uintptr(offsets[10]))[:counts[10]];
	resource.resolved = ([^]abi_destruction_source_state)(base + uintptr(offsets[11]))[:counts[11]];
	resource.magic = ENTASIS_DESTRUCTION_PHYSICAL_MAGIC;
	work.physical = resource;
	world_owner.destruction_binding_count += 1;
	out_physical.opaque = resource;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_physical_attach :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, component: i32, body: Entasis_Body_Handle, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	status: Entasis_Status = abi_destruction_physical_acquire(resource, diagnostic);
	if status != abi_status(.Ok)
	{
		return status;
	}
	defer abi_destruction_physical_release_world(resource);
	if resource.stage.state != .Empty || resource.output.event_count != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 10);
	}
	return abi_destruction_commit_finish(destruction.body_map_attach(&resource.world.world, &resource.mapping,
		resource.workspace.owner.instances, destruction.Component_ID(component), abi_body_handle_to_core(body)), .Ok, diagnostic);
}

abi_destruction_physical_get_body :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, component: i32, out_body: ^Entasis_Body_Handle, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if out_body == nil || component < 0 || int(component) >= len(resource.mapping.entries)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if resource.transaction.state != .Empty || resource.state != .Active
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 10);
	}
	body: physics.Body_Handle = resource.mapping.entries[int(component)].body;
	if body == physics.body_handle_invalid()
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	out_body^ = abi_body_handle_from_core(body);
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_physical_remove_body :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, component: i32, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	status: Entasis_Status = abi_destruction_physical_acquire(resource, diagnostic);
	if status != abi_status(.Ok)
	{
		return status;
	}
	defer abi_destruction_physical_release_world(resource);
	if component < 0 || int(component) >= len(resource.mapping.entries)
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if resource.stage.state != .Empty || resource.output.event_count != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 10);
	}
	context = runtime.default_context();
	body: physics.Body_Handle = resource.mapping.entries[int(component)].body;
	if body != physics.body_handle_invalid()
	{
		native_status: physics.Status = physics.body_awaken(&resource.world.world, body);
		if native_status != .Ok
		{
			return abi_status_finish(native_status, diagnostic, .Asset_Import);
		}
	}
	return abi_destruction_commit_finish(destruction.body_map_remove(&resource.world.world, &resource.mapping,
		destruction.Component_ID(component)), .Ok, diagnostic);
}

abi_destruction_physical_destroy :: proc "contextless" (
	physical: ^Entasis_Destruction_Physical, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_physical_resource = abi_destruction_physical_get(physical);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.world.header.access != .Ready || resource.transaction.state != .Empty ||
		resource.stage.state != .Empty || resource.output.event_count != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 10);
	}
	for entry in resource.mapping.entries
	{
		if entry.body != physics.body_handle_invalid() || entry.owned_shape != physics.shape_handle_invalid()
		{
			return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, 9);
		}
	}
	world: ^abi_world_resource = resource.world;
	world.header.access = .Exclusive;
	defer abi_world_release(world);
	resource.state = .Retiring;
	context = runtime.default_context();
	stage_status: destruction.Staging_Status = destruction.shape_cache_destroy(&world.world, &resource.cache);
	if stage_status != .Ok
	{
		return abi_destruction_staging_finish(stage_status, diagnostic);
	}
	owner: ^abi_destruction_context_resource = resource.workspace.owner;
	resource.workspace.physical = nil;
	world.destruction_binding_count -= 1;
	abi_resource_free(resource.allocation, resource.allocation_bytes, 32, &owner.allocator);
	resource.magic = 0;
	abi_resource_free(resource, size_of(abi_destruction_physical_resource), align_of(abi_destruction_physical_resource), &owner.allocator);
	physical.opaque = nil;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}
