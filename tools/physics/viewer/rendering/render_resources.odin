package rendering

import "base:runtime"
import rl "vendor:raylib"
import gl "vendor:raylib/rlgl"
import slice_art "entasis_examples:showcases/destruction_slice/presentation"
import scene "entasis_tools:physics/scene"

Renderer_Resource_Change :: struct
{
	geometry, demand, capacity: int,
	slice_group: u32,
	slice_surface: slice_art.Slice_Surface,
	mesh: rl.Mesh,
	batches: [STYLE_COUNT]Batch,
}
Renderer_Resource_Plan :: struct
{
	meshes: []rl.Mesh,
	batches: []Batch,
	demands, slots: []int,
	changes: []Renderer_Resource_Change,
	offsets: []int,
	roles: []Part_Role,
	change_count, part_count: int,
	bytes, gpu_bytes, peak_bytes: u64,
}

renderer_resource_capacity :: proc(current, required: int) -> int
{
	capacity: int = current;
	if capacity < required
	{
		capacity = max(4, capacity);
		for capacity < required
		{
			if capacity > max(int)/2
			{
				return required;
			}
			capacity *= 2;
		}
	}
	return capacity;
}

renderer_resources_discard :: proc(plan: ^Renderer_Resource_Plan, r: ^Renderer)
{
	for &change in plan.changes[:plan.change_count]
	{
		if change.mesh.vaoId != 0 || change.mesh.vertices != nil
		{
			rl.UnloadMesh(change.mesh);
		}
		for &batch in change.batches
		{
			if batch.buffer != 0
			{
				gl.UnloadVertexBuffer(batch.buffer);
			}
			delete(batch.transforms);
		}
		plan.slots[change.geometry] = 0;
		change = {};
	}
	if raw_data(plan.meshes) != raw_data(r.meshes)
	{
		delete(plan.meshes);
		delete(plan.batches);
		delete(plan.demands);
		delete(plan.slots);
		delete(plan.changes);
	}
	if raw_data(plan.offsets) != raw_data(r.part_offsets)
	{
		delete(plan.offsets);
	}
	if raw_data(plan.roles) != raw_data(r.part_roles)
	{
		delete(plan.roles);
	}
}

renderer_resources_reserve :: proc(plan: ^Renderer_Resource_Plan, r: ^Renderer,
	p: ^scene.Scene_Packet, budget, transient_bytes: u64) -> scene.Status
{
	plan.meshes, plan.batches = r.meshes, r.batches;
	plan.demands, plan.slots, plan.changes = r.geometry_demands, r.resource_slots, r.resource_changes;
	plan.offsets, plan.roles = r.part_offsets, r.part_roles;
	plan.bytes, plan.gpu_bytes, plan.peak_bytes = r.bytes, r.gpu_bytes, r.bytes;
	plan.part_count = 0 if r.entity_count == 0 else r.part_offsets[r.entity_count];
	for entity in p.entities[r.entity_count:]
	{
		parts: int = max(1, len(p.geometries[entity.geometry].children));
		if parts > max(int)-plan.part_count
		{
			return .Unsupported;
		}
		plan.part_count += parts;
	}
	geometry_capacity: int = renderer_resource_capacity(len(r.meshes), len(p.geometries));
	offset_capacity: int = renderer_resource_capacity(len(r.part_offsets), len(p.entities)+1);
	role_capacity: int = renderer_resource_capacity(len(r.part_roles), plan.part_count);
	if geometry_capacity > max(int)/STYLE_COUNT
	{
		return .Unsupported;
	}
	if geometry_capacity != len(r.meshes)
	{
		stride :: size_of(rl.Mesh)+STYLE_COUNT*size_of(Batch)+2*size_of(int)+size_of(Renderer_Resource_Change);
		plan.peak_bytes += u64(geometry_capacity)*stride;
		plan.bytes += u64(geometry_capacity-len(r.meshes))*stride;
	}
	if offset_capacity != len(r.part_offsets)
	{
		plan.peak_bytes += u64(offset_capacity)*size_of(int);
		plan.bytes += u64(offset_capacity-len(r.part_offsets))*size_of(int);
	}
	if role_capacity != len(r.part_roles)
	{
		plan.peak_bytes += u64(role_capacity)*size_of(Part_Role);
		plan.bytes += u64(role_capacity-len(r.part_roles))*size_of(Part_Role);
	}
	r.required_bytes = plan.peak_bytes+transient_bytes;
	if r.required_bytes > budget
	{
		return .Budget_Exceeded;
	}
	error: runtime.Allocator_Error;
	if geometry_capacity != len(r.meshes)
	{
		// shallow header copies borrow existing GPU objects until the admission commits
		plan.meshes = nil;
		plan.batches = nil;
		plan.demands = nil;
		plan.slots = nil;
		plan.changes = nil;
		plan.meshes, error = make([]rl.Mesh, geometry_capacity);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		plan.batches, error = make([]Batch, geometry_capacity*STYLE_COUNT);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		plan.demands, error = make([]int, geometry_capacity);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		plan.slots, error = make([]int, geometry_capacity);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		plan.changes, error = make([]Renderer_Resource_Change, geometry_capacity);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		for mesh, index in r.meshes
		{
			plan.meshes[index] = mesh;
			plan.demands[index] = r.geometry_demands[index];
		}
		for batch, index in r.batches
		{
			plan.batches[index] = batch;
		}
	}
	if offset_capacity != len(r.part_offsets)
	{
		plan.offsets, error = make([]int, offset_capacity);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		for offset, index in r.part_offsets
		{
			plan.offsets[index] = offset;
		}
	}
	if role_capacity != len(r.part_roles)
	{
		plan.roles, error = make([]Part_Role, role_capacity);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		for role, index in r.part_roles
		{
			plan.roles[index] = role;
		}
	}
	return .Ok;
}

renderer_resource_demand :: proc(plan: ^Renderer_Resource_Plan, p: ^scene.Scene_Packet, geometry: int,
	materials: Packet_Material_Mode, group, slice_group: u32, depth: int = 0, part: u32 = 0) -> scene.Status
{
	g: ^scene.Geometry = &p.geometries[geometry];
	if g.kind == .Compound
	{
		for child in g.children
		{
			status: scene.Status = renderer_resource_demand(plan, p, int(child.geometry),
				materials, group, slice_group if depth == 0 else 0, depth+1, child.part);
			if status != .Ok
			{
				return status;
			}
		}
		return .Ok;
	}
	if materials != .Other && renderer_packet_material_style(materials, group, part) >= u32(STYLE_COUNT)
	{
		return .Invalid_Data;
	}
	slot: int = plan.slots[geometry];
	if slot == 0
	{
		plan.change_count += 1;
		slot = plan.change_count;
		plan.slots[geometry] = slot;
		plan.changes[slot-1] = {geometry=geometry, demand=plan.demands[geometry]};
	}
	change: ^Renderer_Resource_Change = &plan.changes[slot-1];
	if change.demand >= int(max(i32))/64
	{
		return .Unsupported;
	}
	if change.slice_group == 0 && g.kind == .Triangles
	{
		change.slice_group, change.slice_surface = slice_group, .Fracture if part > 0 else .Exterior;
	}
	change.demand += 1;
	return .Ok;
}

renderer_resources_plan :: proc(plan: ^Renderer_Resource_Plan, r: ^Renderer,
	p: ^scene.Scene_Packet, budget, transient_bytes: u64) -> scene.Status
{
	status: scene.Status = renderer_resources_reserve(plan, r, p, budget, transient_bytes);
	if status != .Ok
	{
		return status;
	}
	materials: Packet_Material_Mode = renderer_packet_material_mode(r);
	// immutable definitions retain their conservative demand across retirement and replay seeks
	for entity in p.entities[r.entity_count:]
	{
		slice_group: u32 = slice_art.mesh_owner_group(entity.group) if r.presentation == .Slice else 0;
		status = renderer_resource_demand(plan, p, int(entity.geometry), materials, entity.group, slice_group);
		if status != .Ok
		{
			return status;
		}
	}
	mesh_scratch: u64;
	identity_status: scene.Status = .Ok;
	for &change in plan.changes[:plan.change_count]
	{
		index: int = change.geometry;
		previous_capacity: int = len(plan.batches[index*STYLE_COUNT].transforms);
		change.capacity = renderer_resource_capacity(previous_capacity, change.demand);
		if change.capacity > int(max(i32))/64
		{
			return .Unsupported;
		}
		if plan.meshes[index].vaoId == 0 && plan.meshes[index].vertices == nil
		{
			mesh_bytes: u64 = renderer_mesh_bound(&p.geometries[index]);
			if r.presentation == .Slice && p.geometries[index].kind == .Triangles
			{
				if change.slice_group == 0
				{
					identity_status = .Invalid_Data;
				}
				mesh_bytes += u64(len(p.geometries[index].indices))*4;
				mesh_scratch = max(mesh_scratch, slice_mesh_scratch_bytes(&p.geometries[index]));
			}
			if mesh_bytes > u64(max(i32))
			{
				return .Unsupported;
			}
			// raylib creates both copies during upload. indirect untextured meshes
			// release their temporary GPU copy before packing the arena
			plan.peak_bytes += 2*mesh_bytes;
			plan.bytes += mesh_bytes;
			if r.mode == .Instanced
			{
				plan.bytes += mesh_bytes;
				plan.gpu_bytes += mesh_bytes;
			}
		}

	}
	plan.peak_bytes += mesh_scratch;
	r.required_bytes = plan.peak_bytes+transient_bytes;
	if r.required_bytes > budget
	{
		return .Budget_Exceeded;
	}
	return identity_status;
}

renderer_resources_upload :: proc(plan: ^Renderer_Resource_Plan, p: ^scene.Scene_Packet, r: ^Renderer) -> scene.Status
{
	for &change in plan.changes[:plan.change_count]
	{
		index: int = change.geometry;
		if plan.meshes[index].vaoId == 0 && plan.meshes[index].vertices == nil
		{
			status: scene.Status;
			if r.presentation == .Slice && p.geometries[index].kind == .Triangles
			{
				change.mesh, status = slice_mesh(&p.geometries[index], change.slice_group, change.slice_surface);
			}
			else
			{
				change.mesh, status = renderer_resource_mesh(&p.geometries[index]);
			}
			if status != .Ok
			{
				return status;
			}
			if r.mode == .Indirect
			{
				renderer_mesh_release_gpu(&change.mesh);
			}
		}
	}
	return .Ok;
}

renderer_resources_commit :: proc(plan: ^Renderer_Resource_Plan, r: ^Renderer, p: ^scene.Scene_Packet)
{
	for &change in plan.changes[:plan.change_count]
	{
		index: int = change.geometry;
		plan.demands[index] = change.demand;
		if change.mesh.vaoId != 0 || change.mesh.vertices != nil
		{
			plan.meshes[index] = change.mesh;
			r.mesh_uploads += 1;
			r.geometry_upload_bytes += renderer_mesh_upload_bytes(change.mesh);
			change.mesh = {};
		}
		for &batch, style in change.batches
		{
			if batch.buffer == 0
			{
				continue;
			}
			previous: ^Batch = &plan.batches[index*STYLE_COUNT+style];
			if previous.buffer != 0
			{
				gl.UnloadVertexBuffer(previous.buffer);
			}
			delete(previous.transforms);
			previous^ = batch;
			batch = {};
			r.buffer_growths += 1;
		}
		plan.slots[index] = 0;
		change = {};
	}
	for entity, index in p.entities[r.entity_count:]
	{
		entity_index: int = r.entity_count+index;
		plan.offsets[entity_index+1] = plan.offsets[entity_index]+max(1, len(p.geometries[entity.geometry].children));
	}
	if raw_data(plan.meshes) != raw_data(r.meshes)
	{
		delete(r.meshes);
		delete(r.batches);
		delete(r.geometry_demands);
		delete(r.resource_slots);
		delete(r.resource_changes);
	}
	if raw_data(plan.offsets) != raw_data(r.part_offsets)
	{
		delete(r.part_offsets);
	}
	if raw_data(plan.roles) != raw_data(r.part_roles)
	{
		delete(r.part_roles);
	}
	r.meshes, r.batches = plan.meshes, plan.batches;
	r.geometry_demands, r.resource_slots, r.resource_changes = plan.demands, plan.slots, plan.changes;
	r.part_offsets, r.part_roles = plan.offsets, plan.roles;
	r.bytes, r.gpu_bytes = plan.bytes, plan.gpu_bytes;
	r.geometry_count, r.entity_count = len(p.geometries), len(p.entities);
	r.definition_epoch = p.definition_epoch;
}

renderer_resources_admit :: proc(r: ^Renderer, p: ^scene.Scene_Packet, budget: u64, transient_bytes: u64 = 0) -> scene.Status
{
	plan: Renderer_Resource_Plan;
	status: scene.Status = renderer_resources_plan(&plan, r, p, budget, transient_bytes);
	if status != .Ok
	{
		renderer_resources_discard(&plan, r);
		return status;
	}
	status = renderer_resources_upload(&plan, p, r);
	if status != .Ok
	{
		renderer_resources_discard(&plan, r);
		return status;
	}
	renderer_resources_commit(&plan, r, p);
	return .Ok;
}

// a replacement uses the active shader and presentation, with fresh geometry indices,
// style buffers and indirect ranges. the displayed renderer owns its buffers until commit
renderer_definition_candidate :: proc(r: ^Renderer) -> Renderer
{
	return {mode=r.mode, presentation=r.presentation, bridge_style=r.bridge_style, static_surface=r.static_surface,
		frustum=r.frustum, marker_scale=r.marker_scale,
		indirect={api=r.indirect.api, capabilities=r.indirect.capabilities,
			compute=r.indirect.compute, vao=r.indirect.vao, count_location=r.indirect.count_location,
			planes_location=r.indirect.planes_location}};
}

renderer_replace_definitions :: proc(r: ^Renderer, p: ^scene.Scene_Packet, budget: u64, filter: View_Filter) -> scene.Status
{
	next: Renderer = renderer_definition_candidate(r);
	available: u64 = budget-min(budget, r.bytes);
	status: scene.Status = renderer_resources_admit(&next, p, available);
	if status == .Ok
	{
		status = renderer_finish_definition_users(r);
	}
	if status == .Ok
	{
		renderer_part_roles(&next, p);
		status = renderer_prepare(&next, p, filter, available);
	}
	r.required_bytes = r.bytes+next.required_bytes;
	if status != .Ok
	{
		next.indirect.compute, next.indirect.vao = 0, 0;
		renderer_destroy(&next);
		return status;
	}

	old: Renderer = r^;
	r.meshes, r.batches = next.meshes, next.batches;
	r.geometry_demands, r.resource_slots, r.resource_changes = next.geometry_demands, next.resource_slots, next.resource_changes;
	r.part_offsets, r.part_roles = next.part_offsets, next.part_roles;
	r.geometry_count, r.entity_count, r.definition_epoch = next.geometry_count, next.entity_count, next.definition_epoch;
	r.visible_instances, r.culled_instances, r.upload_bytes = next.visible_instances, next.culled_instances, next.upload_bytes;
	r.live_geometries, r.retired_geometries = next.live_geometries, next.retired_geometries;
	r.gpu_bytes, r.bytes = next.gpu_bytes, next.bytes+32*4;
	if r.impact_sprite.id != 0
	{
		r.gpu_bytes += IMPACT_SPRITE_BYTES;
		r.bytes += IMPACT_SPRITE_BYTES;
	}
	r.mesh_uploads += next.mesh_uploads;
	r.buffer_growths += next.buffer_growths;
	r.geometry_upload_bytes += next.geometry_upload_bytes;
	r.indirect = next.indirect;
	r.indirect.dispatches += old.indirect.dispatches;
	r.indirect.errors += old.indirect.errors;
	r.indirect.pending_frames += old.indirect.pending_frames;
	old.shader, old.impact_sprite = {}, {};
	old.indirect.compute, old.indirect.vao = 0, 0;
	renderer_destroy(&old);
	return .Ok;
}

renderer_finish_definition_users :: proc(r: ^Renderer) -> scene.Status
{
	timeout_ns :: 1_000_000_000;
	api: Renderer_GL;
	if r.mode == .Indirect
	{
		for frame in r.indirect.frames
		{
			if frame.fence != nil
			{
				state: u32 = r.indirect.api.wait(frame.fence, 1, timeout_ns);
				if state != 0x911A && state != 0x911C
				{
					return .Unsupported;
				}
			}
		}
		if r.indirect.phase != .Ready || r.indirect.frames[r.indirect.current].fence != nil
		{
			return .Ok;
		}
		// a second publication in the same render interval can replace a compute
		// dispatch before its first draw has installed the ring fence
		api = r.indirect.api;
	}
	else
	{
		api.fence = cast(type_of(api.fence))gl.GetProcAddress("glFenceSync");
		api.wait = cast(type_of(api.wait))gl.GetProcAddress("glClientWaitSync");
		api.delete_sync = cast(type_of(api.delete_sync))gl.GetProcAddress("glDeleteSync");
		gl.DrawRenderBatchActive();
	}
	if api.fence == nil || api.wait == nil || api.delete_sync == nil
	{
		return .Unsupported;
	}
	sync: rawptr = api.fence(0x9117, 0);
	if sync == nil
	{
		return .Unsupported;
	}
	defer api.delete_sync(sync);
	state: u32 = api.wait(sync, 1, timeout_ns);
	return .Ok if state == 0x911A || state == 0x911C else .Unsupported;
}
