// activation of one authored flat frontier through the ordinary replacement path
package destruction

import "core:math"
import physics "entasis:physics"

Hierarchy_Lease_Result :: enum u8
{
	Restored,
	Transferred,
}

session_hierarchy_unlease :: proc "contextless" (cluster: ^Session_Cluster, result: Hierarchy_Lease_Result)
{
	if cluster.predecessor == nil
	{
		return;
	}
	if result == .Transferred
	{
		cluster.predecessor.entries[int(cluster.predecessor_component)] = {body=physics.body_handle_invalid()};
	}
	else
	{
		cluster.mapping.entries[0] = {body=physics.body_handle_invalid()};
	}
	cluster.predecessor.state = .Ready;
	cluster.predecessor = nil;
}

// the authored child asset lives in the selected body's local frame and its
// support COM must be zero. it and its independent hull owners outlive this
// session. health supplies the remaining budget of every newly active internal
// interface. activation cannot raise it above authored strength. external broken
// interfaces remain in the predecessor and cannot reconnect to this frontier
session_expand_hierarchy :: proc (
	session: ^Session, token: Fracture_Token, asset: ^Asset, health: []f32,
) -> (u64, Session_Status)
{
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve(session, token);
	if status != .Ok
	{
		return 0, status;
	}
	if object.state != .Live || object.expansion.memory != nil || session.committed != 0 ||
		session.change_count != 0 || session.cut.state != .Empty ||
		(object.cluster != nil && object.cluster.phase != .Idle)
	{
		return 0, .Busy;
	}
	if asset == nil || asset.state != .Ready || len(health) != len(asset.bonds)
	{
		return 0, .Invalid_Argument;
	}
	for chunk in asset.chunks
	{
		if chunk.support != .Support || chunk.parent != CHUNK_ID_NONE
		{
			return 0, .Invalid_Argument;
		}
	}
	for value, index in health
	{
		if !(value >= 0 && value <= asset.bonds[index].strength)
		{
			return 0, .Invalid_Argument;
		}
	}
	capacity: int = int(asset.support_chunk_count);
	if session.sequence == max(u64) || capacity > max(int) - session.object_count ||
		session_reserve(session, session.object_count + capacity, session.queued + 1, 0) != .Ok
	{
		return 0, .Capacity_Missing;
	}
	status = session_cluster_admit(session, &object.expansion, asset);
	if status != .Ok
	{
		cleanup: Session_Status = session_cluster_release(session, &object.expansion);
		return 0, status if cleanup == .Ok else cleanup;
	}
	cluster: ^Session_Cluster = object.expansion.memory;
	// admission creates only private instance state. failed matching releases it
	// before the live source identity or its native ownership changes
	admission: Session_Status = .Invalid_Argument;
	defer
	{
		if admission != .Ok
		{
			_ = session_cluster_release(session, &object.expansion);
		}
	}
	for value, index in health
	{
		amount: f32 = asset.bonds[index].strength - value;
		if amount > 0
		{
			command: [1]Damage_Command = {{instance=cluster.id, bond=Bond_ID(index), amount=amount}};
			queue: Damage_Queue;
			queue, _ = damage_queue_bind(cluster.instances[:], command[:]);
			queue.count = 1;
			if damage_apply(&queue, 1).status != .Ok
			{
				return 0, .Invalid_Argument;
			}
		}
	}
	graph: Connectivity_Result = connectivity_update(cluster.instances[:], cluster.id, &cluster.graph, max(int));
	if graph.status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	instance: ^Instance = &cluster.instances[0];
	for index: int = 0; index < int(instance.component_count); index += 1
	{
		range: Component_Range = instance.components[index];
		anchor: Chunk_Anchor;
		for member in instance.component_members[int(range.start):int(range.start + range.count)]
		{
			if asset.chunks[int(member)].anchor == .World
			{
				anchor = .World;
			}
		}
		cluster.graph.changes[index] = {source=0, component=Component_ID(index), range=range, anchor=anchor};
	}
	cluster.graph_result = {published=int(instance.component_count)};
	parent: physics.Body_State;
	physics_status: physics.Status;
	parent, physics_status = physics.body_get(session.description.world, object.body);
	if physics_status != .Ok
	{
		return 0, .Stale;
	}
	policy: Anchor_Policy = .Fixed if parent.local_inertia.inverse_mass == 0 else .Reject_Anchored;
	plan: Split_Plan;
	split_status: Split_Status;
	plan, split_status = split_plan_prepare(cluster.instances[:], cluster.id, cluster.mass, parent,
		cluster.graph.changes[:cluster.graph_result.published], cluster.workspace, policy, .Geometry_Revision);
	if split_status != .Ok || math.abs(plan.asset_origin.x + plan.local_center.x) > 1e-4 ||
		math.abs(plan.asset_origin.y + plan.local_center.y) > 1e-4 || math.abs(plan.asset_origin.z + plan.local_center.z) > 1e-4
	{
		return 0, .Invalid_Argument;
	}
	status = session_reserve_child_slots(session, object, capacity);
	if status != .Ok
	{
		_ = session_cluster_release(session, &object.expansion);
		return 0, status;
	}
	cluster.sequence, cluster.phase = session.sequence + 1, .Partitioned;
	if object.cluster != nil
	{
		object.cluster.phase = .Admitted;
	}
	object.operation = .Hierarchy;
	session_enqueue_object(session, object, 0, 0);
	admission = .Ok;
	return cluster.sequence, .Ok;
}
