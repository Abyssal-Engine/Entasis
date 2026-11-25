// joined compound publication uses the existing split/stage/commit transaction
package destruction

import memory "entasis:memory"
import math "entasis:math"
import physics "entasis:physics"

session_commit_damage :: proc (
	session: ^Session, object: ^Session_Object, policy: External_Constraint_Policy,
) -> (Session_Change, Session_Status)
{
	cluster: ^Session_Cluster = object.cluster;
	if object.operation == .Hierarchy
	{
		cluster = object.expansion.memory;
	}
	change: Session_Change = {sequence=cluster.sequence, operation=object.operation, parent=object.token,
		publication={sequence=cluster.sequence, token=object.token, state=.Ready}, cut_status=.No_Cut};
	if cluster.status != .Ok
	{
		return {}, cluster.status;
	}
	if cluster.phase == .Cancelled || (object.operation == .Damage && cluster.phase == .Partitioned && cluster.graph_result.published <= 1)
	{
		if cluster.phase == .Cancelled
		{
			change.publication.state = .Cancelled;
		}
		object.state = .Live;
		return change, .Ok;
	}
	if cluster.phase != .Partitioned && cluster.phase != .Published
	{
		return {}, .Pending;
	}
	world: ^physics.World = session.description.world;
	if cluster.phase == .Partitioned
	{
		if session.description.revision_storage == .Current_Material
		{
			routes := session_material_body_routes(session, cluster.graph_result.published);
			if routes != .Ok
			{
				return {}, routes;
			}
		}
		if cluster.transaction.state != .Empty
		{
			return {}, .Cleanup_Blocked;
		}
		if cluster.stage.state != .Empty && shape_stage_discard(world, &cluster.stage) != .Ok
		{
			return {}, .Cleanup_Blocked;
		}
		if physics.body_awaken(world, object.body) != .Ok
		{
			return {}, .Stale;
		}
		cluster.output.detached = nil;
		if policy == .Detach_And_Report
		{
			constraints: int;
			physics_status: physics.Status;
			constraints, physics_status = physics.body_constraint_count(world, object.body);
			if physics_status != .Ok
			{
				return {}, .Invalid_World;
			}
			if constraints > 0 && memory.buffer_pool_resize(&session.pool, &object.detached, constraints, 0) != .Ok
			{
				return {}, .Capacity_Missing;
			}
			cluster.output.detached = object.detached.memory[:constraints];
		}
		target: Staging_Target;
		parent: physics.Body_State;
		stage_status: Staging_Status;
		target, parent, stage_status = staging_target_capture(world, object.body);
		if stage_status != .Ok
		{
			return {}, .Stale;
		}
		anchor: Anchor_Policy = .Reject_Anchored;
		if parent.local_inertia.inverse_mass == 0
		{
			anchor = .Fixed;
		}
		plan: Split_Plan;
		split_status: Split_Status;
		plan, split_status = split_plan_prepare(cluster.instances[:], cluster.id, cluster.mass, parent,
			cluster.graph.changes[:cluster.graph_result.published], cluster.workspace, anchor,
			.Geometry_Revision if object.operation == .Hierarchy else .Fracture);
		if split_status != .Ok
		{
			return {}, .Invalid_Argument;
		}
		cluster.asset_origin = plan.asset_origin;
		stage_status = shape_stage_prepare(world, &cluster.cache, target, cluster.instances[:], plan, cluster.workspace, &cluster.stage);
		if stage_status != .Ok
		{
			return {}, .Capacity_Missing if stage_status == .Capacity_Missing || cluster.stage.cause == .Capacity_Missing else .Cleanup_Blocked;
		}
		if object.operation == .Hierarchy
		{
			source_map: ^Body_Map;
			if object.cluster != nil
			{
				source_map = &object.cluster.mapping;
			}
			else if object.parent >= 0
			{
				source_map = &session_object_at(session, object.parent).mapping;
			}
			if source_map != nil
			{
				if source_map.state != .Ready || source_map.entries[int(object.component)].body != object.body
				{
					return {}, .Stale;
				}
				cluster.mapping.entries[0] = source_map.entries[int(object.component)];
				source_map.state = .In_Use;
				cluster.predecessor, cluster.predecessor_component = source_map, object.component;
			}
			else
			{
				cluster.mapping.entries[0] = {body=object.body};
			}
		}
		session.last_commit_result = replacement_commit(world, &cluster.mapping, cluster.instances[:], plan,
			cluster.workspace, &cluster.stage, &cluster.transaction, &cluster.output, policy);
		if session.last_commit_result.status != .Ok
		{
			if cluster.transaction.state == .Faulted || shape_stage_discard(world, &cluster.stage) != .Ok
			{
				return {}, .Cleanup_Blocked;
			}
			session_hierarchy_unlease(cluster, .Restored);
			return {}, .Capacity_Missing if session.last_commit_result.status == .Capacity_Missing || session.last_commit_result.cause == .Capacity_Missing else .Pending;
		}
		session_hierarchy_unlease(cluster, .Transferred);
		_ = physics.body_property_remove(&session.body_ids, object.body);
		object.body, object.state = physics.body_handle_invalid(), .Retired;
		cluster.phase = .Published;
	}
	for fragment, index in cluster.output.fragments[:int(cluster.output.fragment_count)]
	{
		child: ^Session_Object = session_object_at(session, object.child_slots.memory[index]);
		piece: Split_Piece = cluster.workspace.pieces[index];
		child.state = .Live;
		_ = session_publish_identity(session, child);
		child.body, child.cluster, child.component = fragment.body, cluster, fragment.component;
		child.parent, child.next, child.children = -1, -1, {-1, -1};
		child.material, child.ownership = object.material, .Transferred;
		child.geometry = {asset=cluster.instances[0].asset, mass=piece.mass, local_center=math.vector3_add(cluster.asset_origin, piece.local_center),
			depth=object.geometry.depth + 1, application=object.geometry.application};
		cluster.tokens.memory[index] = child.token;
		cluster.object_indices.memory[int(fragment.component)] = child.slot;
	}
	// all physical owners exist before a fallible routing growth
	for index: int = 0; index < int(cluster.output.fragment_count); index += 1
	{
		child: ^Session_Object = session_object_at(session, object.child_slots.memory[index]);
		if physics.body_property_set(&session.body_ids, child.body, child.token) != .Ok
		{
			return {}, .Cleanup_Blocked;
		}
	}
	change.children = cluster.tokens.memory[:int(cluster.output.fragment_count)];
	change.output, change.cut_status = &cluster.output, .Ok;
	return change, .Ok;
}

session_cluster_remove_object :: proc (session: ^Session, object: ^Session_Object) -> Session_Status
{
	world: ^physics.World = session.description.world;
	if object.state == .Live || object.state == .Queued
	{
		object.state = .Retiring;
	}
	if object.state == .Retiring && object.cluster.mapping.state != .Empty
	{
		entry: ^Component_Body = &object.cluster.mapping.entries[int(object.component)];
		if object.ownership == .Borrowed
		{
			entry.body = physics.body_handle_invalid();
		}
		else
		{
			if entry.body != physics.body_handle_invalid() && physics.body_awaken(world, entry.body) != .Ok
			{
				return .Cleanup_Blocked;
			}
			if body_map_remove(world, &object.cluster.mapping, object.component) != .Ok
			{
				if entry.body == physics.body_handle_invalid()
				{
					_ = physics.body_property_remove(&session.body_ids, object.body);
					object.body = physics.body_handle_invalid();
				}
				return .Cleanup_Blocked;
			}
		}
		_ = physics.body_property_remove(&session.body_ids, object.body);
		object.body = physics.body_handle_invalid();
	}
	if object.ownership == .Transferred && object.original_shape != physics.shape_handle_invalid()
	{
		if physics.shape_remove(world, object.original_shape) != .Ok
		{
			return .Cleanup_Blocked;
		}
		object.original_shape = physics.shape_handle_invalid();
	}
	object.state = .Retired;
	return .Ok;
}
