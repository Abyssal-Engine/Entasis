// byte admission for the concrete old/new compound-revision geometry overlap
package destruction

import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Revision_Staging_Limits :: struct
{
	live_bytes: u64,
	// other retained revisions, graph/mass scratch, queues, output/journals and
	// unrelated native geometry belong here. excludes registry/broadphase/solver
	// capacity, allocator overhead and retained free pool spans: this is not RSS
	other_live_bytes: u64,
}

// the lower-level staging contract also admits callers whose metadata is not
// stored by Session. return its logical overlap once for both callers
@(private)
revision_stage_metadata_bytes :: proc (
	source, revised: ^Instance, cache: ^Shape_Cache,
	workspace: Split_Plan_Workspace, stage: ^Shape_Stage,
) -> u64
{
	return fracture_span_bytes(int(source.storage.length)) + fracture_span_bytes(int(revised.storage.length)) +
		u64((len(cache.handles) + len(cache.predecessor.handles)) * size_of(physics.Shape_Handle)) +
		u64((len(source.components) + len(revised.components)) * size_of(Component_Body)) +
		u64(len(workspace.children) * size_of(physics.Compound_Mass_Child) + len(workspace.members) * size_of(Chunk_ID) +
			len(workspace.pieces) * size_of(Split_Piece)) +
		u64(len(stage.bodies) * size_of(physics.Body_State) + len(stage.shapes) * size_of(physics.Shape_Handle) +
			len(stage.new_slots) * size_of(i32) + len(stage.children) * size_of(physics.Compound_Child));
}

// admit before any native import/reserve. covers asset_revision_create's logical spans,
// both mutable blocks, both cache/map views, this plan/stage backing, all cached
// hull copies of the new slot prefix and new compound buffers, plus the actual
// original compound buffers. hull slots are counted even if unused, so this is
// conservative rather than permission for a hidden fallback. scratch may have
// been prepared earlier. its own layout limits remain separately enforced
revision_shape_stage_prepare :: proc (
	world: ^physics.World, predecessor: ^Body_Map, instances: []Instance,
	migration: Revision_Instance, current: Fracture_Token,
	cache: ^Shape_Cache, target: Staging_Target, plan: Split_Plan,
	workspace: Split_Plan_Workspace, stage: ^Shape_Stage, limits: Revision_Staging_Limits,
	target_instances: []Instance = nil,
) -> (Staging_Status, u64)
{
	destination_instances: []Instance = target_instances;
	if destination_instances == nil
	{
		destination_instances = instances;
	}
	status, required := revision_shape_stage_admit(world, predecessor, instances, migration, current,
		cache, target, plan, workspace, stage, limits, destination_instances);
	if status != .Ok
	{
		return status, required;
	}
	return shape_stage_prepare(world, cache, target, destination_instances, plan, workspace, stage), required;
}

@(private)
revision_shape_stage_admit :: proc (
	world: ^physics.World, predecessor: ^Body_Map, instances: []Instance,
	migration: Revision_Instance, current: Fracture_Token,
	cache: ^Shape_Cache, target: Staging_Target, plan: Split_Plan,
	workspace: Split_Plan_Workspace, stage: ^Shape_Stage, limits: Revision_Staging_Limits,
	destination_instances: []Instance,
) -> (Staging_Status, u64)
{
	revision: ^Asset_Revision = migration.revision;
	if revision == nil || revision.asset.state != .Ready || predecessor == nil || cache == nil || stage == nil ||
		predecessor.state != .Ready || cache.state != .Ready || stage.state != .Empty || cache.predecessor == nil
	{
		return .In_Use, 0;
	}
	if fracture_token_matches(current, revision.parent_token) == .Missing ||
		migration.source.generation != predecessor.instance.generation || migration.source.slot != predecessor.instance.slot ||
		migration.target.generation != plan.instance.generation || migration.target.slot != plan.instance.slot
	{
		return .Stale_Instance, 0;
	}
	source, revised: ^Instance;
	instance_status: Instance_Status;
	source, instance_status = instance_resolve(instances, migration.source);
	if instance_status != .Ok
	{
		return .Stale_Instance, 0;
	}
	revised, instance_status = instance_resolve(destination_instances, migration.target);
	if instance_status != .Ok || source.asset != revision.source_asset || revised.asset != &revision.asset ||
		cache.asset != revised.asset || cache.predecessor.asset != source.asset || cache.predecessor.state != .Lent
	{
		return .Stale_Instance, 0;
	}
	source_component := revision_source_component(revision, plan.source);
	if source.dirty_count != 0 || source_component < 0 || int(source_component) >= int(source.component_count)
	{
		return .Changed_Partition, 0;
	}
	if len(revision.cuts) == 0 && source.component_by_chunk[int(revision.partition.source)] != source_component
	{
		return .Changed_Partition, 0;
	}
	for cut in revision.cuts
	{
		if source.component_by_chunk[int(cut.source)] != source_component
		{
			return .Changed_Partition, 0;
		}
	}
	status: Staging_Status = staging_validate_plan(world, cache, target, destination_instances, plan, workspace);
	if status != .Ok
	{
		return status, 0;
	}
	if predecessor.entries[int(source_component)].body != target.parent ||
		revision_source_matches(world, source, source_component, cache.predecessor, plan.parent.collidable.shape) == .Missing
	{
		return .Stale_Target, 0;
	}
	required: u64 = revision.admitted_live_bytes;
	counts: [2]u64 = {limits.other_live_bytes, revision_stage_metadata_bytes(source, revised, cache, workspace, stage)};
	if required > limits.live_bytes
	{
		return .Capacity_Missing, required;
	}
	for count in counts
	{
		if count > limits.live_bytes - required
		{
			return .Capacity_Missing, required + min(count, max(u64) - required);
		}
		required += count;
	}
	for hull in revision.asset.shape_slots
	{
		count: u64 = asset_update_hull_bytes(&hull.hull);
		if count > limits.live_bytes - required
		{
			return .Capacity_Missing, required + min(count, max(u64) - required);
		}
		required += count;
	}
	for piece in workspace.pieces[:int(plan.piece_count)]
	{
		count: u64 = fracture_span_bytes(int(piece.members.count) * size_of(physics.Compound_Child));
		if count > limits.live_bytes - required
		{
			return .Capacity_Missing, required + min(count, max(u64) - required);
		}
		required += count;
	}
	// source hull buffers were counted with the inherited slots. add only its
	// compound container/tree buffers, whose typed read cannot escape imports
	source_bytes: u64;
	shape: physics.Shape_Handle = plan.parent.collidable.shape;
	switch simulation.typed_index_type(shape)
	{
		case simulation.COMPOUND_TYPE_ID:
			value: ^simulation.Compound;
			value, _ = physics.shape_borrow_typed(world, shape, simulation.Compound);
			source_bytes = fracture_span_bytes(int(value.children.length) * size_of(physics.Compound_Child));
		case simulation.BIG_COMPOUND_TYPE_ID:
			value: ^simulation.Big_Compound;
			value, _ = physics.shape_borrow_typed(world, shape, simulation.Big_Compound);
			source_bytes = fracture_span_bytes(int(value.children.length) * size_of(physics.Compound_Child)) +
				fracture_span_bytes(int(value.child_bounds.length) * size_of(physics.Bounding_Box)) +
				fracture_span_bytes(int(value.tree.nodes.length) * size_of(simulation.Tree_Node)) +
				fracture_span_bytes(int(value.tree.metanodes.length) * size_of(simulation.Tree_Metanode)) +
				fracture_span_bytes(int(value.tree.leaves.length) * size_of(simulation.Tree_Leaf)) +
				fracture_span_bytes(int(value.tree.build_references.length) * size_of(simulation.Tree_Build_Reference)) +
				fracture_span_bytes(int(value.tree.build_scratch.length) * size_of(simulation.Tree_Build_Reference));
	}
	if source_bytes > limits.live_bytes - required
	{
		return .Capacity_Missing, required + min(source_bytes, max(u64) - required);
	}
	return .Ok, required + source_bytes;
}
