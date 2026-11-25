// immutable metadata and mutable successor construction after all jobs join
package destruction

import "base:intrinsics"
import cooking "entasis:cooking"
import memory "entasis:memory"

session_revision_budget :: proc "contextless" (session: ^Session) -> u64
{
	per_worker: u64 = session.description.bytes_per_worker;
	workers: u64 = u64(session.description.worker_count);
	return max(u64) if per_worker > max(u64) / workers else per_worker * workers;
}

session_member_revision_limit :: proc "contextless" (session: ^Session, revision: ^Session_Revision) -> u64
{
	return min(session_revision_budget(session), revision.member.limits.working_bytes);
}

@(private)
session_member_revision_reject :: proc "contextless" (
	revision: ^Session_Revision, status: Fracture_Job_Status, clip_status: cooking.Convex_Clip_Status = .Ok,
) -> Session_Status
{
	revision.phase = .Failed;
	revision.member.job_status, revision.member.clip_status = status, clip_status;
	return .Ok;
}

session_member_revision_overhead :: proc (revision: ^Session_Revision) -> u64
{
	// asset revision admission already counts the logical chunk, shape, bond,
	// and parent-map workspaces. charge rounding and the extra Session buffers
	asset_workspace: int = int(revision.chunks.length) * (size_of(Chunk) + size_of(Chunk_ID)) +
		int(revision.bonds.length) * (size_of(Bond) + size_of(Bond_ID)) +
		int(revision.hulls.length) * size_of(^cooking.Cooked_Hull);
	return revision.member.revision_bytes - u64(asset_workspace) + revision.member.header_bytes;
}

@(private)
session_member_revision_bonds :: proc (
	session: ^Session, revision: ^Session_Revision, allocation: ^memory.Memory_Status, budget: Session_Pool_Budget,
) -> (Cut_Bonds_Result, Session_Status)
{
	source: ^Session_Cluster = revision.source;
	asset: ^Asset = revision.view.asset;
	interfaces: []Bond_Interface = source.interfaces.memory[:len(asset.bonds)];
	work: ^Session_Member_Fracture_Work = &revision.member;
	layout, layout_status := cut_partition_bonds_storage_layout(asset, interfaces, work.partition, &revision.asset_update_status);
	revision.bond_status = layout_status;
	if layout_status != .Ok
	{
		if layout_status == .Capacity_Missing
		{
			return {}, session_member_revision_reject(revision, .Capacity_Missing);
		}
		return {}, session_member_revision_reject(revision, .Geometry_Rejected, .Ambiguous_Cut);
	}
	status: Session_Status = session_member_revision_admit(session, revision, layout, allocation, budget);
	if status != .Ok || revision.phase == .Failed
	{
		return {}, status;
	}
	remaining: u64 = session_member_revision_limit(session, revision) - work.retained_bytes - work.revision_bytes;
	cap_workspace: memory.Buffer(u64);
	if layout.cap_words > 0
	{
		if fracture_span_bytes(layout.cap_words * size_of(u64)) > remaining
		{
			return {}, session_member_revision_reject(revision, .Capacity_Missing);
		}
		allocation_status: memory.Memory_Status;
		cap_workspace, allocation_status = session_pool_take(session, u64, layout.cap_words, budget);
		if allocation_status != .Ok
		{
			memory.record_allocator_refusal(allocation_status, allocation);
			return {}, .Capacity_Missing;
		}
	}
	defer
	{
		if cap_workspace.memory != nil
		{
			_ = memory.buffer_pool_return(&session.pool, &cap_workspace);
		}
	}
	result, bond_status := cut_partition_bonds_prepare(asset, interfaces, work.partition, work.cohesion, {
		edits=revision.edits.memory[:layout.edits],
		bonds=revision.interface_bonds.memory[:layout.bonds],
		interfaces=revision.interfaces.memory[:layout.interfaces],
		vertices=revision.vertices.memory[:layout.vertices],
	}, cap_workspace.memory[:layout.cap_words], &revision.asset_update_status);
	revision.bond_status = bond_status;
	if bond_status == .Capacity_Missing
	{
		return {}, session_member_revision_reject(revision, .Capacity_Missing);
	}
	if bond_status != .Ok
	{
		return {}, session_member_revision_reject(revision, .Geometry_Rejected, .Ambiguous_Cut);
	}
	return result, .Ok;
}

@(private)
session_revision_surface_ancestry :: proc (revision: ^Session_Revision, target: ^Session_Cluster)
{
	source: ^Session_Cluster = revision.source;
	for parent, chunk in revision.revision.chunk_parents
	{
		from: ^Session_Chunk_Surface = &source.surfaces.memory[int(parent)];
		to: ^Session_Chunk_Surface = &target.surfaces.memory[chunk];
		to.depth = from.depth;
		if asset_revision_shape_new(&revision.revision, revision.revision.asset.chunks[chunk].shape_slot) == .Missing
		{
			intrinsics.mem_copy_non_overlapping(raw_data(to.faces), raw_data(from.faces), len(from.faces) * size_of(Session_Face_Kind));
		}
	}
	if len(revision.member.planes) > 0
	{
		partition: Asset_Member_Partition = revision.member.partition;
		splits: int = len(partition.publications);
		if splits == 0
		{
			return;
		}
		source_count: int = len(source.instances[0].asset.chunks);
		geometry: cooking.Fracture_Bond_Geometry = {nodes=partition.geometry.nodes, steps=partition.geometry.steps,
			cut_refs=partition.geometry.cuts, excluded_leaf=-1};
		for node, leaf in partition.leaves
		{
			child: Chunk_ID = partition.source if leaf == 0 else Chunk_ID(source_count + leaf - 1);
			target_surface: ^Session_Chunk_Surface = &target.surfaces.memory[int(child)];
			target_surface.depth += 1;
			for index: int = 0; index < len(target_surface.faces); index += 1
			{
				source_face: i32 = cooking.fracture_bond_geometry_face(geometry, int(node), index).source_face;
				target_surface.faces[index] = .Fracture if source_face < 0 else source.surfaces.memory[int(partition.source)].faces[int(source_face)];
			}
		}
		return;
	}
	for cut, index in revision.cuts.memory[:revision.cut_count]
	{
		children: [2]Chunk_ID = {cut.chunk, revision.revision.cuts[index].back};
		for child, side in children
		{
			surface: ^Session_Chunk_Surface = &target.surfaces.memory[int(child)];
			surface.depth += 1;
			for face, face_index in cut.publication.job.result.provenance.faces[side]
			{
				surface.faces[face_index] = .Fracture if face.source_face < 0 else
					source.surfaces.memory[int(cut.chunk)].faces[int(face.source_face)];
			}
		}
	}
}

session_revision_build :: proc (
	session: ^Session, object: ^Session_Object, allocation: ^memory.Memory_Status, budget: Session_Pool_Budget,
) -> Session_Status
{
	revision: ^Session_Revision = object.revision.memory;
	source: ^Session_Cluster = revision.source;
	asset: ^Asset = source.instances[0].asset;
	bond_result: Cut_Bonds_Result;
	status: Session_Status;
	live_bytes: u64 = session_revision_budget(session);
	if object.operation == .Member_Fracture
	{
		live_bytes = session_member_revision_limit(session, revision);
		if revision.phase == .Collected
		{
			bond_result, status = session_member_revision_bonds(session, revision, allocation, budget);
			if status != .Ok || revision.phase == .Failed
			{
				return status;
			}
			revision.member.prepared_bonds = bond_result;
			revision.phase = .Bonds_Prepared;
		}
		bond_result = revision.member.prepared_bonds;
	}
	else
	{
		layout: Cut_Bonds_Layout = revision.bond_layout;
		bond_status: Cut_Bonds_Status;
		bond_result, bond_status = cut_bonds_prepare(asset, revision.plane, revision.cut_ids.memory[:revision.cut_count],
			source.interfaces.memory[:len(asset.bonds)], {
				edits=revision.edits.memory[:layout.edits], bonds=revision.interface_bonds.memory[:layout.bonds],
				interfaces=revision.interfaces.memory[:layout.interfaces], vertices=revision.vertices.memory[:layout.vertices],
				chunk_backs=revision.chunk_backs.memory[:layout.chunk_backs],
			}, source.instances[0].bond_health);
		if bond_status != .Ok
		{
			revision.bond_status = bond_status;
			revision.phase = .Failed;
			return .Ok;
		}
	}
	if revision.revision.asset.state == .Empty
	{
		next: Fracture_Token = object.token;
		next.revision += 1;
		limits: Asset_Revision_Limits = {chunks=int(revision.chunks.length), bonds=int(revision.bonds.length),
			shape_slots=int(revision.hulls.length), live_bytes=live_bytes};
		workspace: Asset_Revision_Workspace = {
			revision_storage=session.description.revision_storage,
			chunks=revision.chunks.memory[:int(revision.chunks.length)],
			bonds=revision.bonds.memory[:int(revision.bonds.length)],
			shape_slots=revision.hulls.memory[:int(revision.hulls.length)],
			chunk_parents=revision.chunk_parents.memory[:int(revision.chunk_parents.length)],
			bond_parents=revision.bond_parents.memory[:int(revision.bond_parents.length)],
		};
		update_status: Asset_Update_Status;
		if object.operation == .Member_Fracture
		{
			limits.other_live_bytes = session_member_revision_overhead(revision);
			allocation_status: memory.Memory_Status;
			revision.revision, update_status = asset_revision_create_partition(&session.metadata, revision.view,
				object.token, next, revision.member.partition, bond_result.edits, bond_result.cohesive_bonds,
				limits, workspace, &allocation_status);
			if update_status == .Capacity_Missing && allocation_status != .Out_Of_Memory
			{
				return session_member_revision_reject(revision, .Capacity_Missing);
			}
			memory.record_allocator_refusal(allocation_status, allocation);
		}
		else
		{
			revision.revision, update_status = asset_revision_create(&session.metadata, revision.view, object.token, next,
				revision.cuts.memory[:revision.cut_count], bond_result.edits, limits, workspace, allocation);
		}
		if update_status == .Physical_Rejected
		{
			revision.asset_update_status = update_status;
			revision.phase = .Failed;
			return .Ok;
		}
		if update_status != .Ok
		{
			return .Capacity_Missing if update_status == .Capacity_Missing else .Invalid_Argument;
		}
	}
	if object.operation == .Member_Fracture
	{
		source_bytes, source_status := session_cluster_working_bytes(asset, source.interfaces.memory[:len(asset.bonds)], session.description.revision_storage);
		target_bytes, target_status := session_cluster_working_bytes(&revision.revision.asset, bond_result.interfaces, session.description.revision_storage);
		if source_status != .Ok || target_status != .Ok
		{
			return session_member_revision_reject(revision, .Capacity_Missing);
		}
		revision.member.cluster_bytes = source_bytes + target_bytes + session_buffer_span_bytes(source.commands);
		if session.description.revision_storage == .Current_Material
		{
			revision.member.cluster_bytes += fracture_span_bytes((int(source.instances[0].component_count) +
				int(revision.revision.asset.support_chunk_count) + len(asset.chunks)) * size_of(i32));
			for holder in source.holders.memory[:int(source.holders.length)]
			{
				revision.member.cluster_bytes += session_buffer_span_bytes(holder);
			}
			for parent in revision.revision.shape_slot_parents
			{
				if parent < 0
				{
					revision.member.cluster_bytes += fracture_span_bytes(size_of(Session_Hull_Holder));
				}
			}
		}
		if revision.member.cluster_bytes > live_bytes - revision.revision.admitted_live_bytes
		{
			return session_member_revision_reject(revision, .Capacity_Missing);
		}
	}
	status = session_cluster_admit(session, &revision.successor, &revision.revision.asset, allocation, budget);
	if status != .Ok
	{
		return status;
	}
	target: ^Session_Cluster = revision.successor.memory;
	if session.description.revision_storage == .Current_Material
	{
		status = session_material_prepare_slots(session, revision, allocation, budget);
		if status != .Ok
		{
			return status;
		}
	}
	if instance_release(target.instances[:], target.id) != .Ok
	{
		return .Cleanup_Blocked;
	}
	update_status: Asset_Update_Status;
	revision.migration, update_status = instance_revision_reserve(source.instances[:], source.id, 0, &session.metadata,
		&revision.revision, object.token, .Conserve_By_Area, live_bytes, target.instances[:], allocation);
	if update_status != .Ok
	{
		return .Capacity_Missing if update_status == .Capacity_Missing else .Invalid_Argument;
	}
	target.id = revision.migration.target;
	target.revision_owner = revision;
	commit_status: Commit_Status;
	target.mapping, commit_status = body_map_bind(session.description.world, target.instances[:], target.id,
		target.entries.memory[:len(target.instances[0].components)]);
	if commit_status != .Ok
	{
		return .Invalid_Argument;
	}
	status = session_cluster_set_interfaces(session, target, bond_result.interfaces, allocation, budget);
	if status != .Ok
	{
		return status;
	}
	session_revision_surface_ancestry(revision, target);
	target.graph_result = connectivity_update(target.instances[:], target.id, &target.graph, max(int));
	if target.graph_result.status != .Ok
	{
		return .Capacity_Missing;
	}
	if revision.revision.component_parents != nil
	{
		initial: int = len(revision.revision.component_parents);
		parents := ([^]Component_ID)(raw_data(revision.revision.component_parents))[:int(target.instances[0].component_count)];
		for index: int = initial; index < len(parents); index += 1
		{
			member := target.instances[0].component_members[int(target.instances[0].components[index].start)];
			parents[index] = source.instances[0].component_by_chunk[int(revision.revision.chunk_parents[int(member)])];
		}
		revision.revision.component_parents = parents;
	}
	if shape_cache_destroy(session.description.world, &target.cache) != .Ok
	{
		return .Cleanup_Blocked;
	}
	stage_status: Staging_Status;
	target.cache, stage_status = shape_cache_revision_bind(session.description.world, &source.cache, &revision.revision,
		target.cache_handles.memory[:len(revision.revision.asset.shape_slots)]);
	if stage_status != .Ok
	{
		return .Invalid_Argument;
	}
	revision.commit.native.handles = target.body_handles.memory[:len(target.instances[0].components)];
	revision.phase = .Built;
	return .Ok;
}
