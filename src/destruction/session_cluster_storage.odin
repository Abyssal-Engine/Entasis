// cold admission owns all working spans. workers never grow compound storage
package destruction

import memory "entasis:memory"
import physics "entasis:physics"

session_cluster_release :: proc (session: ^Session, storage: ^memory.Buffer(Session_Cluster)) -> Session_Status
{
	if storage.memory == nil
	{
		return .Ok;
	}
	status: Session_Status = session_cluster_retire(session, storage.memory);
	if status != .Ok
	{
		return status;
	}
	if memory.buffer_pool_return(&session.pool, storage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	return .Ok;
}

// once every body mapping and observation moves to the successor, only the
// stable record address remains. no old graph/staging/surface scratch survives
session_cluster_retire :: proc (session: ^Session, cluster: ^Session_Cluster) -> Session_Status
{
	world: ^physics.World = session.description.world;
	if cluster.transaction.state != .Empty && replacement_cleanup(world, &cluster.transaction) != .Ok ||
		cluster.stage.state != .Empty && shape_stage_discard(world, &cluster.stage) != .Ok ||
		cluster.output.event_count > 0 && replacement_output_release(world, &cluster.output) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.cache.state != .Empty && shape_cache_destroy(world, &cluster.cache) != .Ok
	{
		return .Cleanup_Blocked;
	}
	session_hierarchy_unlease(cluster, .Restored);
	if cluster.instances[0].state == .Live && instance_release(cluster.instances[:], cluster.id) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if session_cluster_release_material(session, cluster) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.mass_storage.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.mass_storage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.graph_storage.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.graph_storage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.plan_storage.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.plan_storage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.bodies.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.bodies) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.shapes.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.shapes) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.cache_handles.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.cache_handles) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.body_handles.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.body_handles) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.slots.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.slots) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.children.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.children) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.entries.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.entries) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.fragments.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.fragments) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.tokens.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.tokens) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cluster.commands.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.commands) != .Ok
	{
		return .Cleanup_Blocked;
	}

	if cluster.object_indices.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.object_indices) != .Ok ||
		cluster.interfaces.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.interfaces) != .Ok ||
		cluster.interface_vertices.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.interface_vertices) != .Ok ||
		cluster.surfaces.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.surfaces) != .Ok ||
		cluster.face_kinds.memory != nil && memory.buffer_pool_return(&session.pool, &cluster.face_kinds) != .Ok
	{
		return .Cleanup_Blocked;
	}
	cluster^ = {};
	return .Ok;
}

// rounded spans owned by an admitted cluster. the revision keeps both clusters
// live until replacement or rollback, including surface and interface storage
@(private)
session_cluster_working_bytes :: proc (
	asset: ^Asset, interfaces: []Bond_Interface, storage: Session_Revision_Storage = .Inherited_Prefix,
) -> (u64, Session_Status)
{
	count: int = int(asset.support_chunk_count);
	chunks: int = len(asset.chunks);
	slots: int = len(asset.shape_slots);
	graph, graph_status := connectivity_storage_layout(chunks, count, count);
	plan, plan_status := split_plan_storage_layout(count, count);
	instance, instance_status := instance_storage_layout(chunks, len(asset.bonds), count);
	if graph_status != .Ok || plan_status != .Ok || instance_status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	span_limit: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	faces, vertices: int;
	for chunk in asset.chunks
	{
		if chunk.support == .Support
		{
			face_count: int = int(asset.shape_slots[int(chunk.shape_slot)].hull.face_start_indices.length);
			if face_count > span_limit / size_of(Session_Face_Kind) - faces
			{
				return 0, .Capacity_Missing;
			}
			faces += face_count;
		}
	}
	for interface in interfaces
	{
		if len(interface.vertices) > span_limit / size_of(physics.Vector3) - vertices
		{
			return 0, .Capacity_Missing;
		}
		vertices += len(interface.vertices);
	}
	spans: [19]int = {
		size_of(Session_Cluster),
		instance.byte_count,
		chunks * size_of(physics.Compound_Mass_Child),
		graph.word_count * size_of(u64),
		plan.word_count * size_of(u64),
		count * size_of(physics.Body_State),
		count * size_of(physics.Shape_Handle),
		slots * size_of(physics.Shape_Handle),
		count * size_of(physics.Body_Handle),
		slots * size_of(i32),
		count * size_of(physics.Compound_Child),
		count * size_of(Component_Body),
		count * size_of(Published_Fragment),
		count * size_of(Fracture_Token),
		count * size_of(int),
		chunks * size_of(Session_Chunk_Surface),
		faces * size_of(Session_Face_Kind),
		len(interfaces) * size_of(Bond_Interface),
		vertices * size_of(physics.Vector3),
	};
	bytes: u64;
	for span in spans
	{
		if span > span_limit
		{
			return 0, .Capacity_Missing;
		}
		if span != 0
		{
			bytes += fracture_span_bytes(span);
		}
	}
	if storage == .Current_Material
	{
		bytes += fracture_span_bytes(chunks * size_of(Chunk_ID)) + fracture_span_bytes(slots * size_of(Session_Shape_Identity)) +
			fracture_span_bytes(slots * size_of(memory.Buffer(Session_Hull_Holder)));
	}
	return bytes, .Ok;
}

@(private)
session_buffer_span_bytes :: proc "contextless" (buffer: memory.Buffer($T)) -> u64
{
	if buffer.memory == nil
	{
		return 0;
	}
	return u64(1) << uint(buffer.id >> memory.BUFFER_POOL_ID_POWER_SHIFT);
}

session_cluster_admit :: proc (
	session: ^Session, storage: ^memory.Buffer(Session_Cluster), asset: ^Asset,
	refusal: ^memory.Memory_Status = nil, budget: Session_Pool_Budget = {},
) -> Session_Status
{
	if session_cluster_release(session, storage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	allocation: memory.Memory_Status;
	storage^, allocation = session_pool_take(session, Session_Cluster, 1, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster: ^Session_Cluster = storage.memory;
	cluster^ = {};
	instance_status: Instance_Status;
	cluster.id, instance_status = instance_reserve(cluster.instances[:], 0, &session.metadata, asset, refusal);
	if instance_status != .Ok
	{
		return .Capacity_Missing;
	}
	count: int = int(asset.support_chunk_count);
	chunk_count: int = len(asset.chunks);
	slots: int = len(asset.shape_slots);
	if session.description.revision_storage == .Current_Material
	{
		status := session_cluster_material_admit(session, cluster, asset, refusal, budget);
		if status != .Ok
		{
			return status;
		}
	}
	graph_layout: Connectivity_Layout;
	graph_status: Connectivity_Status;
	graph_layout, graph_status = connectivity_storage_layout(chunk_count, count, count);
	plan_layout: Split_Plan_Layout;
	plan_status: Split_Status;
	plan_layout, plan_status = split_plan_storage_layout(count, count);
	if graph_status != .Ok || plan_status != .Ok
	{
		return .Capacity_Missing;
	}
	cluster.mass_storage, allocation = session_pool_take(session, physics.Compound_Mass_Child, chunk_count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.graph_storage, allocation = session_pool_take(session, u64, graph_layout.word_count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.plan_storage, allocation = session_pool_take(session, u64, plan_layout.word_count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.bodies, allocation = session_pool_take(session, physics.Body_State, count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.shapes, allocation = session_pool_take(session, physics.Shape_Handle, count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.cache_handles, allocation = session_pool_take(session, physics.Shape_Handle, slots, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.body_handles, allocation = session_pool_take(session, physics.Body_Handle, count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.slots, allocation = session_pool_take(session, i32, slots, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.children, allocation = session_pool_take(session, physics.Compound_Child, count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.entries, allocation = session_pool_take(session, Component_Body, count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.fragments, allocation = session_pool_take(session, Published_Fragment, count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cluster.tokens, allocation = session_pool_take(session, Fracture_Token, count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}

	cluster.object_indices, allocation = session_pool_take(session, int, count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	for index: int = 0; index < count; index += 1
	{
		cluster.object_indices.memory[index] = -1;
	}
	if session_cluster_surfaces_init(session, cluster, refusal, budget) != .Ok
	{
		return .Capacity_Missing;
	}
	cluster.graph, _ = connectivity_workspace_bind(cluster.graph_storage.memory[:graph_layout.word_count], chunk_count, count, count);
	cluster.workspace, _ = split_plan_workspace_bind(cluster.plan_storage.memory[:plan_layout.word_count], count, count);
	cluster.mass, plan_status = split_mass_prepare(asset, cluster.mass_storage.memory[:chunk_count]);
	if plan_status != .Ok
	{
		return .Invalid_Argument;
	}
	stage_status: Staging_Status;
	cluster.cache, stage_status = shape_cache_bind(session.description.world, asset, cluster.cache_handles.memory[:slots]);
	if stage_status != .Ok
	{
		return .Capacity_Missing;
	}
	cluster.stage = {bodies=cluster.bodies.memory[:count], shapes=cluster.shapes.memory[:count],
		new_slots=cluster.slots.memory[:slots], children=cluster.children.memory[:count]};
	commit_status: Commit_Status;
	cluster.mapping, commit_status = body_map_bind(session.description.world, cluster.instances[:], cluster.id, cluster.entries.memory[:count]);
	if commit_status != .Ok
	{
		return .Invalid_Argument;
	}
	cluster.transaction.handles = cluster.body_handles.memory[:count];
	cluster.output = {world=session.description.world^, events=cluster.events[:], fragments=cluster.fragments.memory[:count]};
	return .Ok;
}

// source axes are asset axes, with the physical origin at its support COM.
// the immutable asset and all shape-slot wrappers remain caller-owned
session_register_compound :: proc (session: ^Session, registration: Session_Registration) -> (registered: Fracture_Token, status: Session_Status)
{
	if registration.geometry != nil || registration.asset == nil || registration.asset.state != .Ready ||
		u8(registration.ownership) > u8(Session_Ownership.Transferred)
	{
		return {}, .Invalid_Argument;
	}
	body: physics.Body_State;
	physics_status: physics.Status;
	body, physics_status = physics.body_get(session.description.world, registration.body);
	if physics_status != .Ok
	{
		return {}, .Invalid_Argument;
	}
	_, physics_status = physics.body_property_get(&session.body_ids, registration.body);
	if physics_status == .Ok
	{
		return {}, .Invalid_Argument;
	}
	if session.object_count == max(int) || session_reserve(session, session.object_count + 1, session.queued, int(registration.body.value) + 1) != .Ok
	{
		return {}, .Capacity_Missing;
	}
	object: ^Session_Object = session_take_slot(session);
	defer
	{
		if object.state == .Reserved
		{
			cleanup: Session_Status = session_cluster_release(session, &object.owned_cluster);
			if cleanup != .Ok
			{
				status = cleanup;
			}
			else
			{
				session_return_slot(session, object);
			}
		}
	}
	status = session_cluster_admit(session, &object.owned_cluster, registration.asset);
	if status != .Ok
	{
		return {}, status;
	}
	cluster: ^Session_Cluster = object.owned_cluster.memory;
	if cluster.instances[0].component_count != 1
	{
		return {}, .Invalid_Argument;
	}
	instance: ^Instance = &cluster.instances[0];
	count: int = int(registration.asset.support_chunk_count);
	anchor: Chunk_Anchor;
	for member, index in instance.component_members[:count]
	{
		cluster.workspace.children[index] = cluster.mass.children[int(member)];
		if registration.asset.chunks[int(member)].anchor == .World
		{
			anchor = .World;
		}
	}
	mass: physics.Compound_Mass_Properties;
	mass, physics_status = physics.compound_mass_properties_precomputed(cluster.workspace.children[:count]);
	if physics_status != .Ok ||
		(anchor == .Free && (!(body.local_inertia.inverse_mass > 0) ||
		abs(body.local_inertia.inverse_mass - mass.inertia.inverse_mass) > 2e-4 * mass.inertia.inverse_mass ||
		physics.compound_mass_inverse_validate(mass.inertia_tensor, body.local_inertia.inverse_inertia_tensor) != .Ok)) ||
		(anchor == .World && (body.local_inertia.inverse_mass != 0 || body.velocity.linear != physics.Vector3{} || body.velocity.angular != physics.Vector3{}))
	{
		return {}, .Invalid_Argument;
	}
	token: Fracture_Token = {object=session.last_object_id + 1, generation=1, revision=1};
	if physics.body_property_set(&session.body_ids, registration.body, token) != .Ok
	{
		return {}, .Capacity_Missing;
	}
	if body_map_attach(session.description.world, &cluster.mapping, cluster.instances[:], 0, registration.body) != .Ok
	{
		_ = physics.body_property_remove(&session.body_ids, registration.body);
		return {}, .Invalid_Argument;
	}
	object.cluster = cluster;
	object.state = .Live;
	_ = session_publish_identity(session, object);
	object.body, object.original_shape = registration.body, body.collidable.shape;
	object.ownership, object.material = registration.ownership, registration.material;
	object.parent, object.next, object.children = -1, -1, {-1, -1};
	object.component = 0;
	cluster.object_indices.memory[0] = object.slot;
	object.geometry = {asset=registration.asset, mass=mass.mass, local_center=mass.center, application=registration.application};
	if session.description.revision_storage == .Current_Material
	{
		session_link_material_cluster(session, &object.owned_cluster);
	}
	return token, .Ok;
}
