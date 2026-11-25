// complete one source-compound revision through the existing structural owner
package destruction

import collections "entasis:collections"
import math "entasis:math"

import "base:intrinsics"

import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// only an unfinished compensated native add prefix retains this lease. Empty
// means no borrowed map obligations remain. on success ordinary caller-owned
// successor map/cache and Replacement_Output carry every deletion obligation.
// keep source/target instance slots, both maps/caches and revision stable. do not
// step or mutate anything during a cleanup retry. native Faulted stays Faulted
Revision_Commit :: struct
{
	native: Replacement_Transaction,
	predecessor: ^Body_Map,
	successor: ^Body_Map,
}

revision_source_component :: proc "contextless" (revision: ^Asset_Revision, component: Component_ID) -> Component_ID
{
	if revision.component_parents == nil
	{
		return component;
	}
	if component < 0 || int(component) >= len(revision.component_parents)
	{
		return COMPONENT_ID_NONE;
	}
	return revision.component_parents[int(component)];
}

// match the actual stored flat source compound, not a convex hull around it.
// requires the member order used by the existing shape stage and the same
// origin-relative f32 COM placement. initial authoring must use that order and
// framing. mismatches reject rather than introducing an approximate search.
// cache handles prove which registrations are reused. registered geometry and
// cache ownership may not be modified behind these owners. no view escapes
revision_source_matches :: proc "contextless" (
	world: ^physics.World, source: ^Instance, component: Component_ID,
	cache: ^Shape_Cache, shape: physics.Shape_Handle,
) -> collections.Presence_Status
{
	range: Component_Range = source.components[int(component)];
	members: []Chunk_ID = source.component_members[int(range.start):int(range.start + range.count)];
	origin, center: physics.Vector3;
	origin, center = component_geometry_frame(source.asset, members);
	children: []physics.Compound_Child;
	status: physics.Status;
	switch simulation.typed_index_type(shape)
	{
		case simulation.COMPOUND_TYPE_ID:
			compound: ^simulation.Compound;
			compound, status = physics.shape_borrow_typed(world, shape, simulation.Compound);
			if status != .Ok
			{
				return .Missing;
			}
			children = compound.children.memory[:int(compound.children.length)];
		case simulation.BIG_COMPOUND_TYPE_ID:
			compound: ^simulation.Big_Compound;
			compound, status = physics.shape_borrow_typed(world, shape, simulation.Big_Compound);
			if status != .Ok
			{
				return .Missing;
			}
			children = compound.children.memory[:int(compound.children.length)];
		case simulation.CONVEX_HULL_TYPE_ID:
			chunk: Chunk = source.asset.chunks[int(members[0])];
			if len(members) == 1 && shape == cache.handles[int(chunk.shape_slot)] && chunk.local_pose.orientation == (physics.Quaternion{w=1})
			{
				return .Present;
			}
			return .Missing;
		case:
			return .Missing;
	}
	if len(children) != len(members)
	{
		return .Missing;
	}
	for member, index in members
	{
		chunk: Chunk = source.asset.chunks[int(member)];
		child: physics.Compound_Child = children[index];
		if child.shape_index != cache.handles[int(chunk.shape_slot)] ||
			child.local_orientation != chunk.local_pose.orientation ||
			child.local_position != math.vector3_subtract(math.vector3_subtract(chunk.local_pose.position, origin), center)
		{
			return .Missing;
		}
	}
	return .Present;
}

// a member partition must still reference the published dependent chain and
// exact final hulls at activation. empty jobs preserve the extracted source
revision_partition_matches :: proc "contextless" (
	revision: ^Asset_Revision, source: ^Instance, component: Component_ID,
	current: Fracture_Token, partition: Asset_Member_Partition,
) -> collections.Presence_Status
{
	lineage: Asset_Partition_Lineage = revision.partition;
	if partition.source != lineage.source || partition.sequence != lineage.sequence || partition.plane_id != lineage.plane_id ||
		len(partition.publications) != len(lineage.jobs) || source.component_by_chunk[int(lineage.source)] != component
	{
		return .Missing;
	}
	for stage, index in partition.publications
	{
		if stage.job != lineage.jobs[index]
		{
			return .Missing;
		}
	}
	if asset_partition_geometry(source.asset, current, partition) != .Ok ||
		len(lineage.chips) != len(partition.leaves) - partition.outside_count
	{
		return .Missing;
	}
	for chip, index in lineage.chips
	{
		if chip != asset_partition_chunk(len(source.asset.chunks), lineage.source, partition.outside_count + index)
		{
			return .Missing;
		}
	}
	stage_count: int = len(lineage.jobs);
	if stage_count == 0
	{
		before: Chunk = source.asset.chunks[int(lineage.source)];
		after: Chunk = revision.asset.chunks[int(lineage.chip)];
		before_hull := source.asset.shape_slots[int(before.shape_slot)];
		before.shape_slot = after.shape_slot;
		if before != after || before_hull != revision.asset.shape_slots[int(after.shape_slot)]
		{
			return .Missing;
		}
		return .Present;
	}
	for leaf: int = 0; leaf <= stage_count; leaf += 1
	{
		node: ^cooking.Fracture_Recipe_Node;
		hull: ^cooking.Cooked_Hull;
		node, hull = asset_partition_leaf(partition, leaf);
		chunk_id: Chunk_ID = asset_partition_chunk(len(source.asset.chunks), lineage.source, leaf);
		chunk: Chunk = revision.asset.chunks[int(chunk_id)];
		if chunk.mass != node.mass || chunk.local_pose != node.local_pose ||
			revision.asset.shape_slots[int(chunk.shape_slot)] != hull
		{
			return .Missing;
		}
	}
	return .Present;
}

// clears only duplicated lease views, never native bodies/shapes. called after
// successful compensation or a pre-add rejection. original ownership survives
revision_commit_unlease :: proc "contextless" (commit: ^Revision_Commit)
{
	for &entry in commit.successor.entries
	{
		entry = {body=physics.body_handle_invalid()};
	}
	commit.predecessor.state = .Ready;
	commit.predecessor = nil;
	commit.successor = nil;
}

revision_commit_cleanup :: proc (world: ^physics.World, commit: ^Revision_Commit) -> Commit_Status
{
	if commit == nil || commit.predecessor == nil || commit.successor == nil
	{
		return .Invalid_Argument;
	}
	status: Commit_Status = replacement_cleanup(world, &commit.native);
	if status != .Ok
	{
		return status;
	}
	revision_commit_unlease(commit);
	return .Ok;
}

// owner-phase final admission after instance_revision_reserve, connectivity,
// split_plan_prepare(Geometry_Revision), shared cache binding and normal staging.
// the old instance must have no unresolved dirty graph. every cut belongs to one
// old body component. multi-source publication needs separately bounded work.
// this call never pretends a partial set of old bodies adopted a whole revision.
// an unchanged sibling's exact native handle/motion and ownership transfer to
// the successor map, without removal, creation, recooking or physical updates
//
// freeze source instance and both immutable assets from migration through this
// call. finish/cancel queued input and join writers first. the actual current
// application token and complete joined publication set are checked again, as
// are generation, parent geometry, partition, native epoch and cancellation.
// do not manufacture a token from an old snapshot. new instance/map/cache and
// plan/stage backing are disjoint. no reader/reentry/World step may interleave
//
// failed native additions use the existing compensation journal. original map,
// body and prior event prefixes survive. new state/cache may be explicitly kept
// for retry or destroyed. no damage is replayed. all successful deletion-owner
// transfers occur after the native commit point and cannot allocate or fail
revision_commit_apply :: proc (
	world: ^physics.World, predecessor, successor: ^Body_Map, instances: []Instance,
	migration: Revision_Instance, current: Fracture_Token, cuts: []Asset_Chunk_Cut,
	plan: Split_Plan, workspace: Split_Plan_Workspace, stage: ^Shape_Stage,
	commit: ^Revision_Commit, output: ^Replacement_Output,
	external_policy: External_Constraint_Policy = .Reject_Connected,
	target_instances: []Instance = nil, partition: Asset_Member_Partition = {},
	activation_policy: Parent_Activation_Policy = .Require_Active,
) -> Commit_Result
{
	destination_instances: []Instance = target_instances;
	if destination_instances == nil
	{
		destination_instances = instances;
	}
	revision: ^Asset_Revision = migration.revision;
	if predecessor == nil || successor == nil || predecessor == successor || stage == nil || commit == nil ||
		revision == nil || output == nil
	{
		return {status=.Invalid_Argument};
	}
	if predecessor.state != .Ready || successor.state != .Ready || stage.state != .Ready ||
		commit.native.state != .Empty || commit.predecessor != nil
	{
		return {status=.In_Use};
	}
	if world == nil || world^ == nil || predecessor.world != world^ || successor.world != world^
	{
		return {status=.Invalid_World};
	}
	if migration.source.generation != predecessor.instance.generation || migration.source.slot != predecessor.instance.slot ||
		migration.target.generation != plan.instance.generation || migration.target.slot != plan.instance.slot
	{
		return {status=.Stale_Instance};
	}
	source, target: ^Instance;
	instance_status: Instance_Status;
	source, instance_status = instance_resolve(instances, predecessor.instance);
	if instance_status != .Ok
	{
		return {status=.Stale_Instance};
	}
	target, instance_status = instance_resolve(destination_instances, plan.instance);
	if instance_status != .Ok || (plan.instance.generation != successor.instance.generation || plan.instance.slot != successor.instance.slot) || target.asset != &revision.asset ||
		source.asset != revision.source_asset || fracture_token_matches(current, revision.parent_token) == .Missing
	{
		return {status=.Stale_Instance};
	}
	cache: ^Shape_Cache = stage.cache;
	if cache == nil || cache.asset != &revision.asset || cache.predecessor == nil ||
		cache.predecessor.state != .Lent || cache.predecessor.asset != source.asset
	{
		return {status=.Invalid_Argument};
	}
	source_component := revision_source_component(revision, plan.source);
	if source.dirty_count != 0 || source_component < 0 || int(source_component) >= int(source.component_count) ||
		len(cuts) != len(revision.cuts) || (revision.component_successors == nil && len(predecessor.entries) > len(successor.entries))
	{
		return {status=.Changed_Partition};
	}
	if len(cuts) == 0 && revision_partition_matches(revision, source, source_component, current, partition) == .Missing
	{
		return {status=.Stale_Target};
	}
	for cut, index in cuts
	{
		lineage: Asset_Cut_Lineage = revision.cuts[index];
		if cut.chunk != lineage.source || runtime_cut_publication_status(cut.publication, current) != .Ok ||
			cut.publication.sequence != lineage.sequence || cut.publication.job.request.plane_id != lineage.plane_id ||
			source.component_by_chunk[int(cut.chunk)] != source_component ||
			&cut.publication.job.result.front.cooked != revision.asset.shape_slots[int(revision.asset.chunks[int(cut.chunk)].shape_slot)] ||
			&cut.publication.job.result.back.cooked != revision.asset.shape_slots[int(revision.asset.chunks[int(lineage.back)].shape_slot)]
		{
			return {status=.Stale_Target};
		}
	}
	for piece in workspace.pieces[:int(plan.piece_count)]
	{
		for member in workspace.members[int(piece.members.start):int(piece.members.start + piece.members.count)]
		{
			if source.component_by_chunk[int(revision.chunk_parents[int(member)])] != source_component
			{
				return {status=.Changed_Partition};
			}
		}
	}
	for entry in successor.entries
	{
		if entry.body != physics.body_handle_invalid() || entry.owned_shape != physics.shape_handle_invalid()
		{
			return {status=.In_Use};
		}
	}
	parent: physics.Body_State;
	status: physics.Status;
	parent, status = physics.body_get(world, predecessor.entries[int(source_component)].body);
	if status != .Ok || predecessor.entries[int(source_component)].body != stage.target.parent ||
		revision_source_matches(world, source, source_component, cache.predecessor, parent.collidable.shape) == .Missing
	{
		return {status=.Stale_Target};
	}
	if revision.component_successors != nil
	{
		for component, old in revision.component_successors
		{
			entry := predecessor.entries[old];
			if component != COMPONENT_ID_NONE && entry.body != physics.body_handle_invalid()
			{
				successor.entries[int(component)] = entry;
			}
		}
	}
	else
	{
		intrinsics.mem_copy_non_overlapping(raw_data(successor.entries), raw_data(predecessor.entries), len(predecessor.entries) * size_of(Component_Body));
	}
	predecessor.state = .In_Use;
	commit.predecessor = predecessor;
	commit.successor = successor;
	result: Commit_Result = replacement_commit(world, successor, destination_instances, plan, workspace, stage, &commit.native,
		output, external_policy, activation_policy);
	if result.status != .Ok
	{
		if commit.native.state == .Empty
		{
			revision_commit_unlease(commit);
		}
		return result;
	}
	// the existing commit transferred the affected compound into its event and
	// new compounds into successor entries. unchanged entries move, not duplicate
	if revision.component_successors != nil
	{
		for component, old in revision.component_successors
		{
			if component != COMPONENT_ID_NONE && predecessor.entries[old].body != physics.body_handle_invalid()
			{
				predecessor.entries[old] = {body=physics.body_handle_invalid()};
			}
		}
		predecessor.state = .Ready;
	}
	else
	{
		for &entry in predecessor.entries
		{
			entry = {body=physics.body_handle_invalid()};
		}
		predecessor^ = {};
	}
	_ = shape_cache_revision_adopt(cache);
	commit.predecessor = nil;
	commit.successor = nil;
	return result;
}
