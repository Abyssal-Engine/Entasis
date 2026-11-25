// shared compound ownership and one ordered damage batch per mutable instance
package destruction

import collections "entasis:collections"
import memory "entasis:memory"
import physics "entasis:physics"

Session_Damage :: struct
{
	bond: Bond_ID,
	amount: f32,
}

Session_Cluster_Phase :: enum u8
{
	Idle,
	Admitted,
	Applied,
	Partitioned,
	Published,
	Cancelled,
}

Session_Cluster :: struct
{
	instances: [1]Instance,
	revision_owner: ^Session_Revision,
	next_material: memory.Buffer(Session_Cluster),
	clear: memory.Buffer(Session_Material_Clear),
	clear_reclaim: collections.Presence_Status,
	active_asset: Asset,
	holders: memory.Buffer(memory.Buffer(Session_Hull_Holder)),
	slot_identities: memory.Buffer(Session_Shape_Identity),
	authored_chunk_ids: memory.Buffer(Chunk_ID),
	id: Instance_ID,
	mass: Split_Mass_Data,
	queue: Damage_Queue,
	graph: Connectivity_Workspace,
	graph_result: Connectivity_Result,
	workspace: Split_Plan_Workspace,
	cache: Shape_Cache,
	mapping: Body_Map,
	stage: Shape_Stage,
	transaction: Replacement_Transaction,
	output: Replacement_Output,
	events: [1]Replacement_Event,
	phase: Session_Cluster_Phase,
	status: Session_Status,
	sequence: u64,
	predecessor: ^Body_Map,
	predecessor_component: Component_ID,
	asset_origin: physics.Vector3,
	mass_storage: memory.Buffer(physics.Compound_Mass_Child),
	graph_storage, plan_storage: memory.Buffer(u64),
	commands: memory.Buffer(Damage_Command),
	bodies: memory.Buffer(physics.Body_State),
	shapes, cache_handles: memory.Buffer(physics.Shape_Handle),
	body_handles: memory.Buffer(physics.Body_Handle),
	slots: memory.Buffer(i32),
	children: memory.Buffer(physics.Compound_Child),
	entries: memory.Buffer(Component_Body),
	fragments: memory.Buffer(Published_Fragment),
	tokens: memory.Buffer(Fracture_Token),
	object_indices: memory.Buffer(int),
	interfaces: memory.Buffer(Bond_Interface),
	interface_vertices: memory.Buffer(physics.Vector3),
	surfaces: memory.Buffer(Session_Chunk_Surface),
	face_kinds: memory.Buffer(Session_Face_Kind),
}

// the returned component membership is borrowed from the registered instance.
// it can change during execute, commit or unregister, just like convex views
session_cluster_geometry :: proc "contextless" (object: ^Session_Object) -> Session_Geometry
{
	view: Session_Geometry = object.geometry;
	instance: ^Instance = &object.cluster.instances[0];
	range: Component_Range = instance.components[int(object.component)];
	view.asset = instance.asset;
	view.slot_identities = object.cluster.slot_identities.memory[:int(object.cluster.slot_identities.length)];
	view.authored_chunk_ids = object.cluster.authored_chunk_ids.memory[:int(object.cluster.authored_chunk_ids.length)];
	view.members = instance.component_members[int(range.start):int(range.start + range.count)];
	return view;
}

session_cluster_advance :: proc "contextless" (cluster: ^Session_Cluster)
{
	if cluster.status != .Ok
	{
		return;
	}
	switch cluster.phase
	{
	case .Admitted:
		result: Damage_Result = damage_apply(&cluster.queue, cluster.queue.count);
		if result.status != .Ok
		{
			cluster.status = .Invalid_Argument;
			return;
		}
		cluster.phase = .Applied;
	case .Applied:
		cluster.graph_result = connectivity_update(cluster.instances[:], cluster.id, &cluster.graph, max(int));
		if cluster.graph_result.status != .Ok
		{
			cluster.status = .Capacity_Missing;
			return;
		}
		cluster.phase = .Partitioned;
	case .Idle, .Partitioned, .Published, .Cancelled:
	}
}

// all commands target this body's current component. different live bodies of
// one compound share one instance and therefore cannot execute simultaneously
session_submit_damage :: proc (
	session: ^Session, token: Fracture_Token, damage: []Session_Damage, allocation: ^memory.Memory_Status = nil,
) -> (u64, Session_Status)
{
	if allocation != nil
	{
		allocation^ = .Ok;
	}
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve(session, token);
	if status != .Ok
	{
		return 0, status;
	}
	if object.cluster == nil || len(damage) == 0
	{
		return 0, .Invalid_Argument;
	}
	cluster: ^Session_Cluster = object.cluster;
	if object.state != .Live || cluster.phase != .Idle || session.committed != 0 || session.change_count != 0 || session.cut.state != .Empty
	{
		return 0, .Busy;
	}
	instance: ^Instance = &cluster.instances[0];
	for item in damage
	{
		if item.bond < 0 || int(item.bond) >= len(instance.asset.bonds) || !(item.amount > 0 && item.amount <= 3.402823466e38)
		{
			return 0, .Invalid_Argument;
		}
		bond: Bond = instance.asset.bonds[int(item.bond)];
		if instance.component_by_chunk[int(bond.a)] != object.component || instance.component_by_chunk[int(bond.b)] != object.component
		{
			return 0, .Stale;
		}
	}
	capacity: int = int(instance.components[int(object.component)].count);
	if session.sequence == max(u64) || capacity > max(int) - session.object_count || session.queued == max(int)
	{
		return 0, .Capacity_Missing;
	}
	backing: memory.Backing_Budget = {available=max(u64)};
	status = session_reserve(session, session.object_count + capacity, session.queued + 1, 0,
		&backing if allocation != nil else nil);
	if status != .Ok
	{
		memory.record_allocator_refusal(backing.allocation, allocation);
		return 0, .Capacity_Missing;
	}
	allocation_status: memory.Memory_Status = memory.buffer_pool_resize_to_at_least(&session.pool, &cluster.commands, len(damage), 0);
	if allocation_status != .Ok
	{
		memory.record_allocator_refusal(allocation_status, allocation);
		return 0, .Capacity_Missing;
	}
	status = session_reserve_child_slots(session, object, capacity, allocation);
	if status != .Ok
	{
		return 0, status;
	}
	// copy only after full admission. these are already validated queue records,
	// so binding their owned FIFO does not need a second overlapping enqueue
	cluster.queue, _ = damage_queue_bind(cluster.instances[:], cluster.commands.memory[:len(damage)]);
	for item, index in damage
	{
		cluster.queue.commands[index] = {instance=cluster.id, bond=item.bond, amount=item.amount, sequence=session.sequence + 1};
	}
	cluster.queue.count = len(damage);
	cluster.sequence, cluster.phase, cluster.status = session.sequence + 1, .Admitted, .Ok;
	object.operation = .Damage;
	lane: int;
	for index: int = 1; index < session.description.worker_count; index += 1
	{
		if session.workers.memory[index].work < session.workers.memory[lane].work
		{
			lane = index;
		}
	}
	session_enqueue_object(session, object, lane, u64(capacity + len(damage)));
	return cluster.sequence, .Ok;
}
