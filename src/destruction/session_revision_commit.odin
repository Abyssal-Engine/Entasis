// sequential native activation and ordered publication of a compound cut
package destruction

import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"

@(private)
session_revision_prepare_detached :: proc (
	session: ^Session, object: ^Session_Object, policy: External_Constraint_Policy,
	live_bytes: u64, allocation: ^memory.Memory_Status, budget: Session_Pool_Budget,
) -> Session_Status
{
	revision: ^Session_Revision = object.revision.memory;
	target: ^Session_Cluster = revision.successor.memory;
	world: ^physics.World = session.description.world;
	operation: Session_Operation = object.operation;
	detached_bytes, remaining_bytes: u64;
	if operation == .Member_Fracture
	{
		working_bytes: u64 = revision.revision.admitted_live_bytes + revision.member.cluster_bytes;
		detached_bytes = session_buffer_span_bytes(object.detached);
		if working_bytes > live_bytes || detached_bytes > live_bytes - working_bytes
		{
			return session_member_revision_reject(revision, .Capacity_Missing);
		}
		remaining_bytes = live_bytes - working_bytes - detached_bytes;
	}
	target.output.detached = nil;
	if policy == .Detach_And_Report
	{
		constraints: int;
		physics_status: physics.Status;
		if operation == .Member_Fracture
		{
			constraints, physics_status = commit_parent_constraint_count(world, object.body);
		}
		else
		{
			constraints, physics_status = physics.body_constraint_count(world, object.body);
		}
		if physics_status != .Ok
		{
			return .Invalid_World;
		}
		if constraints > 0
		{
			if operation == .Member_Fracture
			{
				power, budget_status := memory.buffer_pool_power_for_count(physics.Constraint_Info, constraints);
				if budget_status != .Ok
				{
					return session_member_revision_reject(revision, .Capacity_Missing);
				}
				required: u64 = u64(1) << uint(power);
				if required > detached_bytes && required > remaining_bytes
				{
					return session_member_revision_reject(revision, .Capacity_Missing);
				}
			}
			if budget.backing != nil &&
				session_admit_pool_resize(session, object.detached, constraints, budget.starting_bytes, budget.backing) != .Ok
			{
				return .Capacity_Missing;
			}
			result: memory.Memory_Status = memory.buffer_pool_resize(&session.pool, &object.detached, constraints, 0);
			if result != .Ok
			{
				memory.record_allocator_refusal(result, allocation);
				return .Capacity_Missing;
			}
		}
		target.output.detached = object.detached.memory[:constraints];
	}
	return .Ok;
}

@(private)
session_revision_activate :: proc (
	session: ^Session, object: ^Session_Object, policy: External_Constraint_Policy,
	allocation: ^memory.Memory_Status, budget: Session_Pool_Budget,
) -> Session_Status
{
	revision: ^Session_Revision = object.revision.memory;
	target: ^Session_Cluster = revision.successor.memory;
	world: ^physics.World = session.description.world;
	operation: Session_Operation = object.operation;
	if session.description.revision_storage == .Current_Material
	{
		routes := session_material_body_routes(session, target.graph_result.published, allocation);
		if routes != .Ok
		{
			return routes;
		}
	}
	if revision.commit.native.state != .Empty
	{
		return .Cleanup_Blocked;
	}
	if target.stage.state != .Empty && shape_stage_discard(world, &target.stage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if operation != .Member_Fracture && physics.body_awaken(world, object.body) != .Ok
	{
		return .Stale;
	}
	live_bytes: u64 = session_member_revision_limit(session, revision) if operation == .Member_Fracture else session_revision_budget(session);
	status: Session_Status = session_revision_prepare_detached(session, object, policy, live_bytes, allocation, budget);
	if status != .Ok || revision.phase == .Failed
	{
		return status;
	}
	captured: Staging_Target;
	parent: physics.Body_State;
	stage_status: Staging_Status;
	captured, parent, stage_status = staging_target_capture(world, object.body);
	if stage_status != .Ok
	{
		return .Stale;
	}
	plan: Split_Plan;
	split_status: Split_Status;
	anchor_policy: Anchor_Policy = revision.member.anchor_policy if operation == .Member_Fracture else .Reject_Anchored;
	plan, split_status = split_plan_prepare(target.instances[:], target.id, target.mass, parent,
		target.graph.changes[:target.graph_result.published], target.workspace, anchor_policy, .Geometry_Revision);
	if split_status != .Ok
	{
		return .Invalid_Argument;
	}
	target.asset_origin = plan.asset_origin;
	limits: Revision_Staging_Limits = {live_bytes=live_bytes};
	if operation == .Member_Fracture
	{
		counted: u64 = revision_stage_metadata_bytes(&revision.source.instances[0], &target.instances[0],
			&target.cache, target.workspace, &target.stage);
		limits.other_live_bytes = revision.member.cluster_bytes - counted + session_buffer_span_bytes(object.detached);
		demand: u64;
		stage_status, demand = revision_shape_stage_admit(world, &revision.source.mapping, revision.source.instances[:],
			revision.migration, object.token, &target.cache, captured, plan, target.workspace, &target.stage,
			limits, target.instances[:]);
		if stage_status != .Ok
		{
			if stage_status == .Capacity_Missing && demand > live_bytes
			{
				return session_member_revision_reject(revision, .Capacity_Missing);
			}
			return .Capacity_Missing if stage_status == .Capacity_Missing else .Invalid_Argument;
		}
		stage_status = shape_stage_prepare(world, &target.cache, captured, target.instances[:], plan, target.workspace, &target.stage);
	}
	else
	{
		stage_status, _ = revision_shape_stage_prepare(world, &revision.source.mapping, revision.source.instances[:],
			revision.migration, object.token, &target.cache, captured, plan, target.workspace, &target.stage,
			limits, target.instances[:]);
	}
	if stage_status != .Ok
	{
		return .Capacity_Missing if stage_status == .Capacity_Missing || target.stage.cause == .Capacity_Missing else .Invalid_Argument;
	}
	activation_policy: Parent_Activation_Policy = .Wake_Before_Remove if operation == .Member_Fracture else .Require_Active;
	session.last_commit_result = revision_commit_apply(world, &revision.source.mapping, &target.mapping,
		revision.source.instances[:], revision.migration, object.token, revision.cuts.memory[:revision.cut_count],
		plan, target.workspace, &target.stage, &revision.commit, &target.output, policy, target.instances[:],
		revision.member.partition, activation_policy);
	if session.last_commit_result.status != .Ok
	{
		if revision.commit.native.state != .Empty ||
			(target.stage.state != .Empty && shape_stage_discard(world, &target.stage) != .Ok)
		{
			return .Cleanup_Blocked;
		}
		return .Capacity_Missing if session.last_commit_result.status == .Capacity_Missing || session.last_commit_result.cause == .Capacity_Missing else .Pending;
	}
	_ = physics.body_property_remove(&session.body_ids, object.body);
	object.body, object.state = physics.body_handle_invalid(), .Retired;
	revision.phase = .Active;
	target.phase = .Published;
	// immutable revision preserves untouched components and pending shape
	// deletion. both live and retiring identities follow the transferred map
	for component: int = 0; component < int(revision.source.instances[0].component_count); component += 1
	{
		index: int = revision.source.object_indices.memory[component];
		successor: Component_ID = Component_ID(component);
		if revision.revision.component_successors != nil
		{
			successor = revision.revision.component_successors[component];
			if successor == COMPONENT_ID_NONE || revision.source.mapping.entries[component].owned_shape != physics.shape_handle_invalid()
			{
				continue;
			}
		}
		if index >= 0 && index != object.slot
		{
			other: ^Session_Object = session_object_at(session, index);
			if other.state == .Live || other.state == .Retiring
			{
				other.cluster, other.geometry.asset, other.component = target, &revision.revision.asset, successor;
				target.object_indices.memory[int(successor)] = index;
			}
		}
		revision.source.object_indices.memory[component] = -1;
	}
	return .Ok;
}

session_revision_failed_change :: proc (
	object: ^Session_Object, change: ^Session_Change, allocation: ^memory.Memory_Status,
)
{
	revision: ^Session_Revision = object.revision.memory;
	change.publication.state = .Failed;
	change.cut_status = .Physical_Rejected;
	change.bond_status, change.asset_update_status = revision.bond_status, revision.asset_update_status;
	if object.operation == .Member_Fracture
	{
		if revision.phase == .Cancelled
		{
			change.publication.state, change.publication.status, change.cut_status = .Cancelled, .Cancelled, .Cancelled;
			return;
		}
		change.publication.status, change.clip_status = revision.member.job_status, revision.member.clip_status;
		if change.publication.status == .Cooking_Failed && revision.job_count > 0
		{
			job: ^Fracture_Job = &revision.jobs.memory[revision.job_count - 1].job;
			change.cook_status, change.cook_rejection = job.cook_status, job.cook_rejection;
		}
		memory.record_allocator_refusal(object.job_allocation, allocation);
	}
	else if revision.bond_status == .Ok && revision.asset_update_status == .Ok
	{
		for index: int = 0; index < revision.job_count; index += 1
		{
			memory.record_allocator_refusal(revision.jobs.memory[index].allocation, allocation);
		}
		index: int = session_revision_failed_job_index(revision);
		item: ^Session_Cut_Job = &revision.jobs.memory[index];
		change.publication = item.publication;
		change.clip_status = item.job.clip_status;
		change.cook_status, change.cook_rejection = item.job.cook_status, item.job.cook_rejection;
		if item.publication.state == .Cancelled
		{
			change.cut_status = .Cancelled;
			return;
		}
	}
	if change.publication.status == .Ok
	{
		change.publication.status = .Capacity_Missing if revision.bond_status == .Capacity_Missing else .Geometry_Rejected;
	}
	if change.publication.status == .Capacity_Missing || change.cook_status == .Capacity_Missing ||
		(object.operation == .Member_Fracture && object.job_allocation != .Ok)
	{
		change.cut_status = .Capacity_Missing;
	}
}

session_commit_compound_cut :: proc (
	session: ^Session, object: ^Session_Object, policy: External_Constraint_Policy,
	starting_bytes: u64, backing: ^memory.Backing_Budget,
) -> (Session_Change, Session_Status)
{
	revision: ^Session_Revision = object.revision.memory;
	allocation: ^memory.Memory_Status = &backing.allocation if backing != nil else nil;
	operation: Session_Operation = object.operation;
	budget: Session_Pool_Budget = {starting_bytes=starting_bytes, backing=backing} if operation == .Member_Fracture else {};
	status: Session_Status;
	if revision.phase == .Prepared
	{
		status = session_member_fracture_collect(object) if operation == .Member_Fracture else session_revision_collect(object);
	}
	if status != .Ok
	{
		return {}, status;
	}
	if revision.phase == .Collected || revision.phase == .Bonds_Prepared
	{
		status = session_revision_build(session, object, allocation, budget);
		if status != .Ok
		{
			return {}, status;
		}
	}
	if revision.phase == .Built
	{
		status = session_revision_activate(session, object, policy, allocation, budget);
		if status != .Ok
		{
			return {}, status;
		}
	}
	change: Session_Change = {sequence=revision.sequence, operation=object.operation, parent=object.token,
		publication={sequence=revision.sequence, token=object.token, state=.Ready}, cut_status=.No_Cut};
	if revision.phase == .No_Cut || revision.phase == .Cancelled || revision.phase == .Failed
	{
		if operation == .Member_Fracture && revision.member.run == .Material_Limited
		{
			change.material_limited = .Present;
		}
		if revision.phase != .No_Cut
		{
			session_revision_failed_change(object, &change, allocation);
		}
		if operation == .Member_Fracture && revision.phase == .Failed
		{
			if session_cluster_release(session, &revision.successor) != .Ok ||
				(revision.revision.owner != nil && asset_revision_destroy(&revision.revision) != .Ok) ||
				(object.detached.memory != nil && memory.buffer_pool_return(&session.pool, &object.detached) != .Ok)
			{
				return {}, .Cleanup_Blocked;
			}
		}
		for index: int = 0; index < revision.job_count; index += 1
		{
			if fracture_job_release(&revision.jobs.memory[index].job) != .Ok
			{
				return {}, .Cleanup_Blocked;
			}
		}
		object.state = .Live;
		return change, .Ok;
	}
	target: ^Session_Cluster = revision.successor.memory;
	for fragment, index in target.output.fragments[:int(target.output.fragment_count)]
	{
		child: ^Session_Object = session_object_at(session, object.child_slots.memory[index]);
		piece: Split_Piece = target.workspace.pieces[index];
		child.state = .Live;
		_ = session_publish_identity(session, child);
		child.body, child.cluster, child.component = fragment.body, target, fragment.component;
		child.parent, child.next, child.children = -1, -1, {-1, -1};
		child.material, child.ownership = object.material, .Transferred;
		depth: u32 = object.geometry.depth + 1;
		if operation == .Member_Fracture
		{
			depth = 0;
			range: Component_Range = target.instances[0].components[int(fragment.component)];
			members: []Chunk_ID = target.instances[0].component_members[int(range.start):int(range.start + range.count)];
			for member in members
			{
				depth = max(depth, target.surfaces.memory[int(member)].depth);
			}
		}
		child.geometry = {asset=&revision.revision.asset, mass=piece.mass,
			local_center=math.vector3_add(target.asset_origin, piece.local_center),
			depth=depth, application=object.geometry.application};
		target.tokens.memory[index] = child.token;
		target.object_indices.memory[int(fragment.component)] = child.slot;
	}
	if operation == .Member_Fracture
	{
		lineage: ^Asset_Partition_Lineage = &revision.revision.partition;
		lineage.geometry, lineage.leaves = revision.member.partition.geometry, revision.member.partition.leaves;
		lineage.outside_count = revision.member.partition.outside_count;
		change.fracture_chips = revision.member.chip_tokens[:len(revision.revision.partition.chips)];
		for chip, index in revision.revision.partition.chips
		{
			component: Component_ID = target.instances[0].component_by_chunk[int(chip)];
			change.fracture_chips[index] = session_object_at(session, target.object_indices.memory[int(component)]).token;
		}
		if len(change.fracture_chips) == 1
		{
			change.fracture_chip = change.fracture_chips[0];
		}
	}
	for index: int = 0; index < revision.job_count; index += 1
	{
		job: ^Fracture_Job = &revision.jobs.memory[index].job;
		if job.state == .Published && fracture_job_retire_workspace(job) != .Ok
		{
			return {}, .Cleanup_Blocked;
		}
	}
	for index: int = 0; index < int(target.output.fragment_count); index += 1
	{
		child: ^Session_Object = session_object_at(session, object.child_slots.memory[index]);
		if physics.body_property_set(&session.body_ids, child.body, child.token) != .Ok
		{
			return {}, .Cleanup_Blocked;
		}
	}
	change.children = target.tokens.memory[:int(target.output.fragment_count)];
	change.output, change.cut_status = &target.output, .Ok;
	change.asset_revision = &revision.revision;
	return change, .Ok;
}
