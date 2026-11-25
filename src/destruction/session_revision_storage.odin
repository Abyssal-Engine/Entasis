package destruction

import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"

session_revision_release :: proc (session: ^Session, storage: ^memory.Buffer(Session_Revision)) -> Session_Status
{
	if storage.memory == nil
	{
		return .Ok;
	}
	revision: ^Session_Revision = storage.memory;
	if revision.commit.predecessor != nil && revision_commit_cleanup(session.description.world, &revision.commit) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if session_cluster_release(session, &revision.successor) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.revision.owner != nil && asset_revision_destroy(&revision.revision) != .Ok
	{
		return .Cleanup_Blocked;
	}
	for index: int = 0; index < revision.job_count; index += 1
	{
		if fracture_job_release(&revision.jobs.memory[index].job) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	if revision.bounds.memory != nil && memory.buffer_pool_return(&session.pool, &revision.bounds) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.selection.memory != nil && memory.buffer_pool_return(&session.pool, &revision.selection) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.members.memory != nil && memory.buffer_pool_return(&session.pool, &revision.members) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.jobs.memory != nil && memory.buffer_pool_return(&session.pool, &revision.jobs) != .Ok
	{
		return .Cleanup_Blocked;
	}
	revision.job_count = 0;
	if revision.cut_ids.memory != nil && memory.buffer_pool_return(&session.pool, &revision.cut_ids) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.cuts.memory != nil && memory.buffer_pool_return(&session.pool, &revision.cuts) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.chunks.memory != nil && memory.buffer_pool_return(&session.pool, &revision.chunks) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.bonds.memory != nil && memory.buffer_pool_return(&session.pool, &revision.bonds) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.hulls.memory != nil && memory.buffer_pool_return(&session.pool, &revision.hulls) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.chunk_parents.memory != nil && memory.buffer_pool_return(&session.pool, &revision.chunk_parents) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.material_links.memory != nil && memory.buffer_pool_return(&session.pool, &revision.material_links) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.bond_parents.memory != nil && memory.buffer_pool_return(&session.pool, &revision.bond_parents) != .Ok
	{
		return .Cleanup_Blocked;
	}
	revision.member.prepared_bonds = {};
	if revision.member.storage.memory != nil && memory.buffer_pool_return(&session.pool, &revision.member.storage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.edits.memory != nil && memory.buffer_pool_return(&session.pool, &revision.edits) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.interface_bonds.memory != nil && memory.buffer_pool_return(&session.pool, &revision.interface_bonds) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.interfaces.memory != nil && memory.buffer_pool_return(&session.pool, &revision.interfaces) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.vertices.memory != nil && memory.buffer_pool_return(&session.pool, &revision.vertices) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if revision.chunk_backs.memory != nil && memory.buffer_pool_return(&session.pool, &revision.chunk_backs) != .Ok
	{
		return .Cleanup_Blocked;
	}

	if memory.buffer_pool_return(&session.pool, storage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	return .Ok;
}

session_revision_admit :: proc (
	session: ^Session, object: ^Session_Object, refusal: ^memory.Memory_Status,
) -> Session_Status
{
	if object.revision.memory != nil
	{
		return .Busy;
	}
	allocation: memory.Memory_Status;
	object.revision, allocation = memory.buffer_pool_take(&session.pool, Session_Revision, 1);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	revision: ^Session_Revision = object.revision.memory;
	revision^ = {source=object.cluster};
	asset: ^Asset = object.cluster.instances[0].asset;
	count: int = int(object.cluster.instances[0].components[int(object.component)].count);
	bond_status: Cut_Bonds_Status;
	revision.bond_layout, bond_status = cut_bonds_storage_layout(asset, object.cluster.interfaces.memory[:len(asset.bonds)]);
	if bond_status != .Ok
	{
		return .Invalid_Argument;
	}
	if len(asset.shape_slots) > 0
	{
		revision.bounds, allocation = memory.buffer_pool_take(&session.pool, Asset_Cut_Bounds, len(asset.shape_slots));
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if count > 0
	{
		revision.selection, allocation = memory.buffer_pool_take(&session.pool, Asset_Cut_Child, count);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if count > 0
	{
		revision.members, allocation = memory.buffer_pool_take(&session.pool, Chunk_ID, count);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if count > 0
	{
		revision.jobs, allocation = memory.buffer_pool_take(&session.pool, Session_Cut_Job, count);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if count > 0
	{
		revision.cut_ids, allocation = memory.buffer_pool_take(&session.pool, Chunk_ID, count);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if count > 0
	{
		revision.cuts, allocation = memory.buffer_pool_take(&session.pool, Asset_Chunk_Cut, count);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if len(asset.chunks) + count > 0
	{
		revision.chunks, allocation = memory.buffer_pool_take(&session.pool, Chunk, len(asset.chunks) + count);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if 2 * len(asset.bonds) > 0
	{
		revision.bonds, allocation = memory.buffer_pool_take(&session.pool, Bond, 2 * len(asset.bonds));
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if len(asset.shape_slots) + 2 * count > 0
	{
		revision.hulls, allocation = memory.buffer_pool_take(&session.pool, ^cooking.Cooked_Hull, len(asset.shape_slots) + 2 * count);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if len(asset.chunks) + count > 0
	{
		revision.chunk_parents, allocation = memory.buffer_pool_take(&session.pool, Chunk_ID, len(asset.chunks) + count);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if 2 * len(asset.bonds) > 0
	{
		revision.bond_parents, allocation = memory.buffer_pool_take(&session.pool, Bond_ID, 2 * len(asset.bonds));
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if revision.bond_layout.edits > 0
	{
		revision.edits, allocation = memory.buffer_pool_take(&session.pool, Asset_Bond_Edit, revision.bond_layout.edits);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if revision.bond_layout.bonds > 0
	{
		revision.interface_bonds, allocation = memory.buffer_pool_take(&session.pool, Bond, revision.bond_layout.bonds);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if revision.bond_layout.interfaces > 0
	{
		revision.interfaces, allocation = memory.buffer_pool_take(&session.pool, Bond_Interface, revision.bond_layout.interfaces);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if revision.bond_layout.vertices > 0
	{
		revision.vertices, allocation = memory.buffer_pool_take(&session.pool, physics.Vector3, revision.bond_layout.vertices);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}
	if revision.bond_layout.chunk_backs > 0
	{
		revision.chunk_backs, allocation = memory.buffer_pool_take(&session.pool, Chunk_ID, revision.bond_layout.chunk_backs);
		if allocation != .Ok
		{
			memory.record_allocator_refusal(allocation, refusal);
			return .Capacity_Missing;
		}
	}

	for index: int = 0; index < count; index += 1
	{
		revision.jobs.memory[index] = {};
	}
	return .Ok;
}

session_member_fracture_admit :: proc (
	session: ^Session, object: ^Session_Object, splits, words: int, allocation: ^memory.Memory_Status,
) -> Session_Status
{
	result: memory.Memory_Status;
	object.revision, result = memory.buffer_pool_take(&session.pool, Session_Revision, 1);
	if result != .Ok
	{
		memory.record_allocator_refusal(result, allocation);
		return .Capacity_Missing;
	}
	revision: ^Session_Revision = object.revision.memory;
	revision^ = {source=object.cluster, view={asset=object.cluster.instances[0].asset, token=object.token}};
	revision.member.storage, result = memory.buffer_pool_take(&session.pool, u64, words);
	if result != .Ok
	{
		memory.record_allocator_refusal(result, allocation);
		return .Capacity_Missing;
	}
	if splits == 0
	{
		return .Ok;
	}
	revision.jobs, result = memory.buffer_pool_take(&session.pool, Session_Cut_Job, splits);
	if result != .Ok
	{
		memory.record_allocator_refusal(result, allocation);
		return .Capacity_Missing;
	}
	for index: int = 0; index < splits; index += 1
	{
		revision.jobs.memory[index] = {};
	}
	return .Ok;
}

@(private)
session_member_revision_take :: proc (
	session: ^Session, revision: ^Session_Revision, buffer: ^memory.Buffer($T), count: int,
	remaining: ^u64, allocation: ^memory.Memory_Status, budget: Session_Pool_Budget,
) -> Session_Status
{
	if count == 0
	{
		return .Ok;
	}
	if count < 0 || count > (1 << memory.MAXIMUM_SPAN_SIZE_POWER) / size_of(T)
	{
		_ = session_member_revision_reject(revision, .Capacity_Missing);
		return .Capacity_Missing;
	}
	bytes: u64 = fracture_span_bytes(count * size_of(T));
	if bytes > remaining^
	{
		_ = session_member_revision_reject(revision, .Capacity_Missing);
		return .Capacity_Missing;
	}
	if buffer.memory == nil
	{
		result: memory.Memory_Status;
		buffer^, result = session_pool_take(session, T, count, budget);
		if result != .Ok
		{
			memory.record_allocator_refusal(result, allocation);
			return .Capacity_Missing;
		}
	}
	remaining^ -= bytes;
	return .Ok;
}

session_member_revision_admit :: proc (
	session: ^Session, revision: ^Session_Revision, layout: Cut_Bonds_Layout, allocation: ^memory.Memory_Status,
	budget: Session_Pool_Budget,
) -> Session_Status
{
	work: ^Session_Member_Fracture_Work = &revision.member;
	capacity: u64 = min(work.limits.working_bytes, session_revision_budget(session));
	if work.retained_bytes > capacity
	{
		return session_member_revision_reject(revision, .Capacity_Missing);
	}
	available: u64 = capacity - work.retained_bytes;
	remaining: u64 = available;
	asset: ^Asset = revision.view.asset;
	splits: int = len(work.partition.publications);
	chunks: int = len(asset.chunks) + splits;
	hulls: int = len(asset.shape_slots);
	if splits > 0
	{
		hulls += splits + 1;
	}
	if session_member_revision_take(session, revision, &revision.chunks, chunks, &remaining, allocation, budget) != .Ok ||
		session_member_revision_take(session, revision, &revision.bonds, layout.bonds, &remaining, allocation, budget) != .Ok ||
		session_member_revision_take(session, revision, &revision.hulls, hulls, &remaining, allocation, budget) != .Ok ||
		session_member_revision_take(session, revision, &revision.chunk_parents, chunks, &remaining, allocation, budget) != .Ok ||
		session_member_revision_take(session, revision, &revision.bond_parents, layout.bonds, &remaining, allocation, budget) != .Ok ||
		session_member_revision_take(session, revision, &revision.edits, layout.edits, &remaining, allocation, budget) != .Ok ||
		session_member_revision_take(session, revision, &revision.interface_bonds, layout.bonds, &remaining, allocation, budget) != .Ok ||
		session_member_revision_take(session, revision, &revision.interfaces, layout.interfaces, &remaining, allocation, budget) != .Ok ||
		session_member_revision_take(session, revision, &revision.vertices, layout.vertices, &remaining, allocation, budget) != .Ok
	{
		return .Ok if revision.phase == .Failed else .Capacity_Missing;
	}
	work.revision_bytes = available - remaining;
	revision.bond_layout = layout;
	return .Ok;
}
