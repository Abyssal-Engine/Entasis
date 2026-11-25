// stable compound surface ancestry and explicitly authored bond interfaces
package destruction

import "base:intrinsics"
import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"

Session_Component_View :: struct
{
	body: physics.Body_Handle,
	geometry: Session_Geometry,
	component: Component_ID,
	component_by_chunk: []Component_ID,
	bond_health: []f32,
	interfaces: []Bond_Interface,
}

// borrow the live compound's body, members and shared graph without allocation.
// graph spans use the current chunk and bond IDs. geometry.authored_chunk_ids
// maps current chunks to their authored origins in Current_Material storage.
// only entries for the resolved component are coherent. interfaces are empty
// when the asset has no supplied polygons.
// read synchronously on the owner thread and reacquire after session mutation
session_component_view :: proc "contextless" (
	session: ^Session, token: Fracture_Token,
) -> (Session_Component_View, Session_Status)
{
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve(session, token);
	if status != .Ok
	{
		return {}, status;
	}
	return session_component_view_from_object(object);
}

// resolve a body route once and borrow its current compound view. a resolved
// identity remains available when the view is busy or the body is convex-only
session_component_from_body :: proc "contextless" (
	session: ^Session, body: physics.Body_Handle,
) -> (Fracture_Token, Session_Component_View, Session_Status)
{
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve_body(session, body);
	if status != .Ok
	{
		return {}, {}, status;
	}
	view: Session_Component_View;
	view, status = session_component_view_from_object(object);
	return object.token, view, status;
}

@(private="file")
session_component_view_from_object :: proc "contextless" (object: ^Session_Object) -> (Session_Component_View, Session_Status)
{
	if object.state == .Queued
	{
		return {}, .Busy;
	}
	cluster: ^Session_Cluster = object.cluster;
	if cluster == nil
	{
		return {}, .Invalid_Argument;
	}
	instance: ^Instance = &cluster.instances[0];
	view: Session_Component_View = {
		body=object.body,
		geometry=session_cluster_geometry(object),
		component=object.component,
		component_by_chunk=instance.component_by_chunk,
		bond_health=instance.bond_health,
	};
	if cluster.interfaces.memory != nil
	{
		view.interfaces = cluster.interfaces.memory[:len(instance.asset.bonds)];
	}
	return view, .Ok;
}

// read the original asset-space plane by value from the published change prefix.
// acknowledgement ends access through the index. descendants can retain the revision
session_change_asset_plane :: proc "contextless" (
	session: ^Session, change_index: int,
) -> (cooking.Convex_Clip_Plane, Session_Status)
{
	if session == nil || session.state != .Ready
	{
		return {}, .Busy;
	}
	if change_index < 0 || change_index >= session.change_count
	{
		return {}, .Invalid_Argument;
	}
	change: ^Session_Change = &session.changes.memory[change_index];
	if change.asset_revision == nil || change.operation == .Member_Fracture
	{
		return {}, .Invalid_Argument;
	}
	object: ^Session_Object = session_object_at(session, session_identity_slot(session, change.parent));
	return object.revision.memory[0].plane, .Ok;
}

Session_Chunk_Surface :: struct
{
	faces: []Session_Face_Kind,
	depth: u32,
}

session_chunk_faces :: proc "contextless" (
	session: ^Session, token: Fracture_Token, chunk: Chunk_ID,
) -> ([]Session_Face_Kind, Session_Status)
{
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve(session, token);
	if status != .Ok
	{
		return nil, status;
	}
	if object.cluster == nil || chunk < 0 || int(chunk) >= len(object.cluster.instances[0].component_by_chunk) ||
		object.cluster.instances[0].component_by_chunk[int(chunk)] != object.component
	{
		return nil, .Invalid_Argument;
	}
	return object.cluster.surfaces.memory[int(chunk)].faces, .Ok;
}

session_cluster_surfaces_init :: proc (
	session: ^Session, cluster: ^Session_Cluster, refusal: ^memory.Memory_Status, budget: Session_Pool_Budget,
) -> Session_Status
{
	asset: ^Asset = cluster.instances[0].asset;
	count: int;
	for chunk in asset.chunks
	{
		if chunk.support != .Support
		{
			continue;
		}
		faces: int = int(asset.shape_slots[int(chunk.shape_slot)].hull.face_start_indices.length);
		if faces > max(int) - count
		{
			return .Capacity_Missing;
		}
		count += faces;
	}
	allocation: memory.Memory_Status;
	cluster.surfaces, allocation = session_pool_take(session, Session_Chunk_Surface, len(asset.chunks), budget);
	if allocation == .Ok
	{
		cluster.face_kinds, allocation = session_pool_take(session, Session_Face_Kind, count, budget);
	}
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	for index: int = 0; index < count; index += 1
	{
		cluster.face_kinds.memory[index] = .Exterior;
	}
	cursor: int;
	for chunk, index in asset.chunks
	{
		cluster.surfaces.memory[index] = {};
		if chunk.support != .Support
		{
			continue;
		}
		faces: int = int(asset.shape_slots[int(chunk.shape_slot)].hull.face_start_indices.length);
		cluster.surfaces.memory[index].faces = cluster.face_kinds.memory[cursor:cursor + faces];
		cursor += faces;
	}
	return .Ok;
}

// copy polygon storage as one transaction while idle. no failed growth can
// invalidate the previously admitted interface views used by a later recut
session_cluster_set_interfaces :: proc (
	session: ^Session, cluster: ^Session_Cluster, interfaces: []Bond_Interface,
	refusal: ^memory.Memory_Status = nil, budget: Session_Pool_Budget = {},
) -> Session_Status
{
	if len(interfaces) != len(cluster.instances[0].asset.bonds)
	{
		return .Invalid_Argument;
	}
	if len(interfaces) == 0
	{
		return .Ok;
	}
	count: int;
	for interface in interfaces
	{
		if len(interface.vertices) < 3 || len(interface.vertices) > max(int) - count
		{
			return .Invalid_Argument;
		}
		count += len(interface.vertices);
	}
	views: memory.Buffer(Bond_Interface);
	vertices: memory.Buffer(physics.Vector3);
	allocation: memory.Memory_Status;
	views, allocation = session_pool_take(session, Bond_Interface, len(interfaces), budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	defer
	{
		if views.memory != nil
		{
			_ = memory.buffer_pool_return(&session.pool, &views);
		}
		if vertices.memory != nil
		{
			_ = memory.buffer_pool_return(&session.pool, &vertices);
		}
	}
	vertices, allocation = session_pool_take(session, physics.Vector3, count, budget);
	if allocation != .Ok
	{
		memory.record_allocator_refusal(allocation, refusal);
		return .Capacity_Missing;
	}
	cursor: int;
	for interface, index in interfaces
	{
		views.memory[index] = {vertices=vertices.memory[cursor:cursor + len(interface.vertices)], numerics=interface.numerics};
		intrinsics.mem_copy_non_overlapping(raw_data(views.memory[index].vertices), raw_data(interface.vertices),
			len(interface.vertices) * size_of(physics.Vector3));
		cursor += len(interface.vertices);
	}
	cluster.interfaces, views = views, cluster.interfaces;
	cluster.interface_vertices, vertices = vertices, cluster.interface_vertices;
	return .Ok;
}

session_set_bond_interfaces :: proc (
	session: ^Session, token: Fracture_Token, interfaces: []Bond_Interface,
) -> Session_Status
{
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve(session, token);
	if status != .Ok
	{
		return status;
	}
	if object.cluster == nil || object.cluster.phase != .Idle || object.cluster.clear.memory != nil || session.queued != 0
	{
		return .Busy;
	}
	return session_cluster_set_interfaces(session, object.cluster, interfaces);
}
