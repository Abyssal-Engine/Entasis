package destruction

import memory "entasis:memory"
import physics "entasis:physics"

// every recut migrates surviving components to the newest cluster. only that
// current map can prove the lineage unused. an empty predecessor still has a
// successor borrowing its shape-slot prefix. stable headers live until destroy
session_revision_reclaim :: proc (session: ^Session, cluster: ^Session_Cluster) -> Session_Status
{
	for entry in cluster.mapping.entries
	{
		if entry.body != physics.body_handle_invalid() || entry.owned_shape != physics.shape_handle_invalid()
		{
			return .Ok;
		}
	}
	for revision: ^Session_Revision = cluster.revision_owner; revision != nil; revision = revision.source.revision_owner
	{
		target: ^Session_Cluster = revision.successor.memory;
		if session_cluster_retire(session, target) != .Ok
		{
			return .Cleanup_Blocked;
		}
		// retain the chain across a later blocked asset/job release and preserve
		// historical object aliases without returning their stable headers
		target.revision_owner = revision;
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
		if revision.jobs.memory != nil && memory.buffer_pool_return(&session.pool, &revision.jobs) != .Ok
		{
			return .Cleanup_Blocked;
		}
		revision.job_count = 0;
	}
	return .Ok;
}

// published child assets contain their own topology/provenance. their preserved
// shape-slot prefix still borrows old cooked results, whose stable jobs stay
// alive. old clipping, graph, staging and metadata workspaces can be returned
session_revision_retire_workspace :: proc (session: ^Session, revision: ^Session_Revision) -> Session_Status
{
	revision.revision.partition.geometry, revision.revision.partition.leaves, revision.revision.partition.outside_count = {}, nil, 0;
	previous: ^Session_Revision = revision.source.revision_owner;
	if session_cluster_retire(session, revision.source) != .Ok
	{
		return .Cleanup_Blocked;
	}
	revision.source.revision_owner = previous;
	if previous != nil && previous.revision.asset.state == .Ready && asset_revision_destroy(&previous.revision) != .Ok
	{
		return .Cleanup_Blocked;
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
	return .Ok;
}
