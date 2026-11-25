// C lifetime boundary. native decoding, graph validation and instance state keep
// their existing owners. context mutation is caller-serialized, immutable reads
// may run concurrently after publication and before the caller's disposal barrier
package entasis_c

import memory "entasis:memory"

import "base:intrinsics"
import "base:runtime"
import cooking_package "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import shared "entasis:bindings/c/shared"

ENTASIS_DESTRUCTION_CONTEXT_MAGIC :: u64(0x454E544453545231);

// values mirror the manifest's named C lifetime diagnostics
abi_destruction_lifetime_detail :: enum i32
{
	Context_In_Use = 1,
	Asset_In_Use = 2,
	Asset_Slot_In_Use = 3,
	Asset_Generation_Exhausted = 4,
	Instance_In_Use = 5,
	Workspace_Busy = 6,
	Stale_Batch = 7,
	Batch_Generation_Exhausted = 8,
}

abi_destruction_asset_state :: enum u8
{
	Vacant,
	Ready,
	Retiring,
}

abi_destruction_asset_slot :: struct
{
	bundle: destruction.Loaded_Asset_Bundle,
	generation: u64,
	instance_count: u64,
	state: abi_destruction_asset_state,
}

// fixed slot arrays are allocated once, not grown on asset/instance use. native
// Instance slots retain their generations on release. slot owner indices avoid
// an asset scan during release. IDs are scoped to this context's lifetime
abi_destruction_context_resource :: struct
{
	magic: u64,
	allocator: shared.Allocator,
	cooking: cooking_package.Cooking_Context,
	assets: []abi_destruction_asset_slot,
	instances: []destruction.Instance,
	instance_asset_slots: []i32,
	instance_workspaces: []rawptr,
	allocation: rawptr,
	allocation_bytes: int,
	asset_count, instance_count: u64,
}

abi_destruction_context_get :: #force_inline proc "contextless" (
	handle: ^Entasis_Destruction_Context,
) -> ^abi_destruction_context_resource
{
	if handle == nil || handle.opaque == nil
	{
		return nil;
	}
	resource: ^abi_destruction_context_resource = (^abi_destruction_context_resource)(handle.opaque);
	if resource.magic != ENTASIS_DESTRUCTION_CONTEXT_MAGIC
	{
		return nil;
	}
	return resource;
}

abi_destruction_asset_get :: #force_inline proc "contextless" (
	resource: ^abi_destruction_context_resource, id: Entasis_Destruction_Asset,
) -> ^abi_destruction_asset_slot
{
	if id.reserved != 0 || id.generation == 0 || id.slot < 0 || int(id.slot) >= len(resource.assets)
	{
		return nil;
	}
	slot: ^abi_destruction_asset_slot = &resource.assets[int(id.slot)];
	if slot.state == .Vacant || slot.generation != id.generation
	{
		return nil;
	}
	return slot;
}

abi_destruction_instance_get :: #force_inline proc "contextless" (
	resource: ^abi_destruction_context_resource, id: Entasis_Destruction_Instance,
) -> (^destruction.Instance, destruction.Instance_Status)
{
	if id.reserved != 0
	{
		return nil, .Stale_Instance;
	}
	return destruction.instance_resolve(resource.instances, {generation=id.generation, slot=id.slot});
}

abi_destruction_bundle_finish :: proc "contextless" (
	status: destruction.Asset_Bundle_Decode_Status, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	mapped: physics.Status;
	switch status
	{
		case .Ok: mapped = .Ok;
		case .Invalid_Argument: mapped = .Invalid_Argument;
		case .Invalid_Context: mapped = .Disposed;
		case .Budget_Exceeded, .Allocation_Failed: mapped = .Capacity_Missing;
		case .Truncated, .Bad_Magic, .Unsupported_Version, .Invalid_Record, .Invalid_Geometry, .Invalid_Asset:
			mapped = .Invalid_Description;
	}
	return abi_status_finish(mapped, diagnostic, .Asset_Import, 256 + i32(status));
}

abi_destruction_instance_finish :: proc "contextless" (
	status: destruction.Instance_Status, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	mapped: physics.Status;
	switch status
	{
		case .Ok: mapped = .Ok;
		case .Invalid_Context: mapped = .Disposed;
		case .Invalid_Asset, .Invalid_Slot, .Slot_In_Use: mapped = .Invalid_Argument;
		case .Stale_Instance: mapped = .Not_Found;
		case .Generation_Exhausted, .Capacity_Missing: mapped = .Capacity_Missing;
	}
	return abi_status_finish(mapped, diagnostic, .Asset_Import, 512 + i32(status));
}

abi_destruction_context_description_init :: proc "contextless" (
	out_description: ^Entasis_Destruction_Context_Description,
) -> Entasis_Status
{
	if out_description == nil
	{
		return abi_status(.Invalid_Argument);
	}
	out_description^ = {struct_size=u32(size_of(Entasis_Destruction_Context_Description)),
		struct_version=ENTASIS_STRUCT_VERSION, asset_capacity=1, instance_capacity=1};
	return abi_status(.Ok);
}

abi_destruction_context_create :: proc "contextless" (
	description: ^Entasis_Destruction_Context_Description,
	out_context: ^Entasis_Destruction_Context, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	if description == nil || out_context == nil || out_context.opaque != nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if description.struct_size < u32(size_of(Entasis_Destruction_Context_Description)) ||
		description.struct_version != ENTASIS_STRUCT_VERSION || description.asset_capacity == 0 || description.instance_capacity == 0
	{
		return abi_status_finish(.Invalid_Description, diagnostic, .Asset_Import);
	}
	// checked before narrowing or multiplication, including the final alignment
	maximum: u64 = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if description.asset_capacity > min(u64(max(i32)), maximum / u64(size_of(abi_destruction_asset_slot))) ||
		description.instance_capacity > min(u64(max(i32)), maximum / u64(size_of(destruction.Instance) + size_of(i32) + size_of(rawptr)))
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import);
	}
	asset_count: int = int(description.asset_capacity);
	instance_count: int = int(description.instance_capacity);
	instances_offset: int = (asset_count * size_of(abi_destruction_asset_slot) + 7) & ~int(7);
	owners_offset: int = instances_offset + instance_count * size_of(destruction.Instance);
	workspaces_offset: int = (owners_offset + instance_count * size_of(i32) + 7) & ~int(7);
	allocation_bytes: int = workspaces_offset + instance_count * size_of(rawptr);
	if u64(allocation_bytes) > maximum
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import);
	}
	memory_value: rawptr;
	allocator: shared.Allocator;
	status: physics.Status;
	memory_value, allocator, status = abi_resource_allocate(size_of(abi_destruction_context_resource),
		align_of(abi_destruction_context_resource), &description.allocator, .All_Owned);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource: ^abi_destruction_context_resource = (^abi_destruction_context_resource)(memory_value);
	resource.allocator = allocator;
	resource.allocation, _, status = abi_resource_allocate_owned(allocation_bytes, 8, &resource.allocator);
	if status != .Ok
	{
		abi_resource_free(memory_value, size_of(abi_destruction_context_resource), align_of(abi_destruction_context_resource), &resource.allocator);
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource.allocation_bytes = allocation_bytes;
	resource.instance_workspaces = ([^]rawptr)(uintptr(resource.allocation) + uintptr(workspaces_offset))[:instance_count];
	resource.assets = ([^]abi_destruction_asset_slot)(resource.allocation)[:asset_count];
	resource.instances = ([^]destruction.Instance)(uintptr(resource.allocation) + uintptr(instances_offset))[:instance_count];
	resource.instance_asset_slots = ([^]i32)(uintptr(resource.allocation) + uintptr(owners_offset))[:instance_count];
	context = runtime.default_context();
	status = cooking_package.cooking_context_init_with_allocator(&resource.cooking, shared.Allocator_To_Core(&resource.allocator), 128);
	if status != .Ok
	{
		abi_resource_free(resource.allocation, resource.allocation_bytes, 8, &resource.allocator);
		abi_resource_free(memory_value, size_of(abi_destruction_context_resource), align_of(abi_destruction_context_resource), &resource.allocator);
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	resource.magic = ENTASIS_DESTRUCTION_CONTEXT_MAGIC;
	out_context.opaque = resource;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_context_destroy :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if resource.asset_count != 0 || resource.instance_count != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Context_In_Use));
	}
	context = runtime.default_context();
	status: physics.Status = cooking_package.cooking_context_destroy(&resource.cooking);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	abi_resource_free(resource.allocation, resource.allocation_bytes, 8, &resource.allocator);
	resource.magic = 0;
	abi_resource_free(resource, size_of(abi_destruction_context_resource), align_of(abi_destruction_context_resource), &resource.allocator);
	context_.opaque = nil;
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_asset_load :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, slot: u64, bytes: [^]u8, count: u64,
	limits: ^Entasis_Destruction_Decode_Limits, out_asset: ^Entasis_Destruction_Asset,
	out_consumed: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if limits == nil || out_asset == nil || out_consumed == nil || count > u64(max(int)) ||
		(count != 0 && bytes == nil) || slot >= u64(len(resource.assets)) ||
		out_asset.generation != 0 || out_asset.slot != 0 || out_asset.reserved != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if limits.chunks > u64(max(int)) || limits.bonds > u64(max(int)) || limits.shape_slots > u64(max(int)) ||
		limits.hull_points > u64(max(int)) || limits.hull_faces > u64(max(int)) || limits.hull_indices > u64(max(int))
	{
		return abi_destruction_bundle_finish(.Budget_Exceeded, diagnostic);
	}
	target: ^abi_destruction_asset_slot = &resource.assets[int(slot)];
	if target.state != .Vacant
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Asset_Slot_In_Use));
	}
	if target.generation == max(u64)
	{
		return abi_status_finish(.Capacity_Missing, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Asset_Generation_Exhausted));
	}
	native_limits: destruction.Asset_Bundle_Decode_Limits = {
		chunks=int(limits.chunks), bonds=int(limits.bonds), shape_slots=int(limits.shape_slots),
		record_bytes=limits.record_bytes, live_span_bytes=limits.live_span_bytes, work=limits.work,
		hull={points=int(limits.hull_points), faces=int(limits.hull_faces), indices=int(limits.hull_indices),
			record_bytes=limits.hull_record_bytes, live_span_bytes=limits.hull_live_span_bytes, work=limits.hull_work},
	};
	context = runtime.default_context();
	bundle: destruction.Loaded_Asset_Bundle;
	consumed: int;
	status: destruction.Asset_Bundle_Decode_Status;
	bundle, consumed, status = destruction.asset_bundle_decode(&resource.cooking, bytes[:int(count)], native_limits);
	if status != .Ok
	{
		return abi_destruction_bundle_finish(status, diagnostic);
	}
	target.bundle = bundle;
	target.generation += 1;
	target.state = .Ready;
	resource.asset_count += 1;
	out_asset^ = {generation=target.generation, slot=i32(slot)};
	out_consumed^ = u64(consumed);
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_asset_destroy :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, asset: ^Entasis_Destruction_Asset, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if asset == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	target: ^abi_destruction_asset_slot = abi_destruction_asset_get(resource, asset^);
	if target == nil
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	if target.instance_count != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Asset_In_Use));
	}
	context = runtime.default_context();
	target.state = .Retiring;
	status: physics.Status = destruction.asset_bundle_destroy(&target.bundle);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	target^ = {generation=target.generation};
	resource.asset_count -= 1;
	asset^ = {};
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_asset_get_counts :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, asset: Entasis_Destruction_Asset,
	out_counts: ^Entasis_Destruction_Asset_Counts, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if out_counts == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	target: ^abi_destruction_asset_slot = abi_destruction_asset_get(resource, asset);
	if target == nil || target.state != .Ready
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	native: ^destruction.Asset = &target.bundle.asset;
	layout: destruction.Instance_Layout;
	status: destruction.Instance_Status;
	layout, status = destruction.instance_storage_layout(len(native.chunks), len(native.bonds), int(native.support_chunk_count));
	if status != .Ok
	{
		return abi_destruction_instance_finish(status, diagnostic);
	}
	out_counts^ = {chunks=u64(len(native.chunks)), bonds=u64(len(native.bonds)), shape_slots=u64(len(native.shape_slots)),
		support_chunks=u64(native.support_chunk_count), render_references=u64(len(target.bundle.render_references)),
		instance_storage_bytes=u64(layout.byte_count)};
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

// count/pointer admission at the C output boundary. valid short buffers report
// the complete required count but never expose a partial record prefix
abi_destruction_copy_admit :: #force_inline proc "contextless" (
	output: rawptr, capacity, required: u64, element_bytes: int, out_required: ^u64,
) -> physics.Status
{
	if out_required == nil || capacity > u64(max(int) / element_bytes)
	{
		return .Invalid_Argument;
	}
	out_required^ = required;
	if capacity < required
	{
		return .Capacity_Missing;
	}
	if required != 0 && output == nil
	{
		return .Invalid_Argument;
	}
	return .Ok;
}

abi_destruction_asset_copy_chunks :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, asset: Entasis_Destruction_Asset,
	output: [^]Entasis_Destruction_Chunk, capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	target: ^abi_destruction_asset_slot = abi_destruction_asset_get(resource, asset);
	if target == nil || target.state != .Ready
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	chunks: []destruction.Chunk = target.bundle.asset.chunks;
	status: physics.Status = abi_destruction_copy_admit(output, capacity, u64(len(chunks)), size_of(Entasis_Destruction_Chunk), out_required);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	for chunk, index in chunks
	{
		output[index] = {local_pose=abi_pose_from_core(chunk.local_pose), mass=chunk.mass,
			material={friction=chunk.material.friction, maximum_recovery_velocity=chunk.material.maximum_recovery_velocity,
				spring=abi_spring_from_core(chunk.material.spring)}, shape_slot=chunk.shape_slot, parent=i32(chunk.parent),
			support=Entasis_Destruction_Support(chunk.support), anchor=Entasis_Destruction_Anchor(chunk.anchor)};
	}
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_asset_copy_bonds :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, asset: Entasis_Destruction_Asset,
	output: [^]Entasis_Destruction_Bond, capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	target: ^abi_destruction_asset_slot = abi_destruction_asset_get(resource, asset);
	if target == nil || target.state != .Ready
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	bonds: []destruction.Bond = target.bundle.asset.bonds;
	status: physics.Status = abi_destruction_copy_admit(output, capacity, u64(len(bonds)), size_of(Entasis_Destruction_Bond), out_required);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	for bond, index in bonds
	{
		output[index] = {a=i32(bond.a), b=i32(bond.b), centroid=abi_vector3_from_core(bond.centroid),
			normal=abi_vector3_from_core(bond.normal), area=bond.area, strength=bond.strength};
	}
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_asset_copy_render_references :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, asset: Entasis_Destruction_Asset,
	output: [^]Entasis_Destruction_Render_Reference, capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	target: ^abi_destruction_asset_slot = abi_destruction_asset_get(resource, asset);
	if target == nil || target.state != .Ready
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	values: []destruction.Asset_Bundle_Render_Reference = target.bundle.render_references;
	status: physics.Status = abi_destruction_copy_admit(output, capacity, u64(len(values)), size_of(Entasis_Destruction_Render_Reference), out_required);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	for value, index in values
	{
		output[index] = {mesh=value.mesh_id, material=value.material_id};
	}
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_instance_create :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, slot: u64, asset: Entasis_Destruction_Asset,
	out_instance: ^Entasis_Destruction_Instance, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if out_instance == nil || out_instance.generation != 0 || out_instance.slot != 0 || out_instance.reserved != 0
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	if slot >= u64(len(resource.instances))
	{
		return abi_destruction_instance_finish(.Invalid_Slot, diagnostic);
	}
	target: ^abi_destruction_asset_slot = abi_destruction_asset_get(resource, asset);
	if target == nil || target.state != .Ready
	{
		return abi_status_finish(.Not_Found, diagnostic, .Asset_Import);
	}
	context = runtime.default_context();
	id: destruction.Instance_ID;
	status: destruction.Instance_Status;
	id, status = destruction.instance_reserve(resource.instances, int(slot), &resource.cooking, &target.bundle.asset);
	if status != .Ok
	{
		return abi_destruction_instance_finish(status, diagnostic);
	}
	resource.instance_asset_slots[int(slot)] = asset.slot;
	target.instance_count += 1;
	resource.instance_count += 1;
	out_instance^ = {generation=id.generation, slot=id.slot};
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_instance_destroy :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, instance: ^Entasis_Destruction_Instance, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if instance == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	native: ^destruction.Instance;
	status: destruction.Instance_Status;
	native, status = abi_destruction_instance_get(resource, instance^);
	if status != .Ok
	{
		return abi_destruction_instance_finish(status, diagnostic);
	}
	if resource.instance_workspaces[int(instance.slot)] != nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import, i32(abi_destruction_lifetime_detail.Instance_In_Use));
	}
	context = runtime.default_context();
	status = destruction.instance_release(resource.instances, {generation=instance.generation, slot=instance.slot});
	if status != .Ok
	{
		return abi_destruction_instance_finish(status, diagnostic);
	}
	target: ^abi_destruction_asset_slot = &resource.assets[int(resource.instance_asset_slots[int(instance.slot)])];
	target.instance_count -= 1;
	resource.instance_count -= 1;
	instance^ = {};
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_instance_get_counts :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, instance: Entasis_Destruction_Instance,
	out_counts: ^Entasis_Destruction_Instance_Counts, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	if out_counts == nil
	{
		return abi_status_finish(.Invalid_Argument, diagnostic, .Asset_Import);
	}
	native: ^destruction.Instance;
	status: destruction.Instance_Status;
	native, status = abi_destruction_instance_get(resource, instance);
	if status != .Ok
	{
		return abi_destruction_instance_finish(status, diagnostic);
	}
	out_counts^ = {chunks=u64(len(native.component_by_chunk)), bonds=u64(len(native.bond_health)),
		components=u64(native.component_count), dirty_components=u64(native.dirty_count), storage_bytes=u64(native.storage.length)};
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_instance_copy_bond_health :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, instance: Entasis_Destruction_Instance,
	output: [^]f32, capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	native: ^destruction.Instance;
	instance_status: destruction.Instance_Status;
	native, instance_status = abi_destruction_instance_get(resource, instance);
	if instance_status != .Ok
	{
		return abi_destruction_instance_finish(instance_status, diagnostic);
	}
	status: physics.Status = abi_destruction_copy_admit(output, capacity, u64(len(native.bond_health)), size_of(f32), out_required);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	if len(native.bond_health) != 0
	{
		intrinsics.mem_copy_non_overlapping(output, raw_data(native.bond_health), len(native.bond_health) * size_of(f32));
	}
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}

abi_destruction_instance_copy_components :: proc "contextless" (
	context_: ^Entasis_Destruction_Context, instance: Entasis_Destruction_Instance,
	output: [^]i32, capacity: u64, out_required: ^u64, diagnostic: ^Entasis_Diagnostic,
) -> Entasis_Status
{
	resource: ^abi_destruction_context_resource = abi_destruction_context_get(context_);
	if resource == nil
	{
		return abi_status_finish(.Disposed, diagnostic, .Asset_Import);
	}
	native: ^destruction.Instance;
	instance_status: destruction.Instance_Status;
	native, instance_status = abi_destruction_instance_get(resource, instance);
	if instance_status != .Ok
	{
		return abi_destruction_instance_finish(instance_status, diagnostic);
	}
	status: physics.Status = abi_destruction_copy_admit(output, capacity, u64(len(native.component_by_chunk)), size_of(i32), out_required);
	if status != .Ok
	{
		return abi_status_finish(status, diagnostic, .Asset_Import);
	}
	intrinsics.mem_copy_non_overlapping(output, raw_data(native.component_by_chunk), len(native.component_by_chunk) * size_of(i32));
	return abi_status_finish(.Ok, diagnostic, .Asset_Import);
}
