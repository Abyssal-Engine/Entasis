package scenarios

import cooking "entasis:cooking"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import art "entasis_examples:showcases/destruction_connectivity/presentation"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"

session_bridge_publication_budget :: proc(s: ^Session, shared_spare: u64 = max(u64))
{
	owner: ^connectivity.Case = s.owner.(^connectivity.Case);
	observed: u64 = observation.observation_bytes(&s.observation);
	observation_limit: u64 = min(s.observation.budget, observed+min(shared_spare, max(u64)-observed));
	native: u64 = connectivity.case_storage_bytes(owner);
	s.bridge_publication_budget = native+min(observation_limit, max(u64)-native);
	s.bridge_publication_status = .Ok;
}

bridge_partition_leaf :: proc(s: ^Session, token: destruction.Fracture_Token, geometry: destruction.Session_Geometry,
	member: destruction.Chunk_ID, lineage: ^destruction.Asset_Partition_Lineage, leaf: i32,
	source_geometry: u32) -> scene.Status
{
	o: ^observation.Observation = &s.observation;
	chunk: destruction.Chunk = geometry.asset.chunks[member];
	origin: destruction.Chunk_ID = geometry.authored_chunk_ids[member];
	key: observation.Fracture_Material_Key = showcase_material_key(geometry, chunk.shape_slot, {stone=int(origin)});
	if showcase_material_binding(o, key) != nil
	{
		return .Ok;
	}
	nodes: []cooking.Fracture_Recipe_Node = lineage.geometry.nodes;
	depth: int;
	for id := leaf; id != 0; id = nodes[id].parent
	{
		depth += 1;
	}
	span: int = 3+depth;
	bytes: u64 = u64(depth)*size_of(cooking.Convex_Clip_Plane)+2*u64(span)*size_of(observation.Masonry_Clip_Vertex);
	o.required_bytes = observation.observation_bytes(o)+o.pending_bytes+bytes;
	if o.required_bytes > o.budget
	{
		return .Budget_Exceeded;
	}
	planes, plane_allocation := make([]cooking.Convex_Clip_Plane, depth);
	if plane_allocation != nil
	{
		return .Out_Of_Memory;
	}
	defer delete(planes);
	vertices, vertex_allocation := make([]observation.Masonry_Clip_Vertex, 2*span);
	if vertex_allocation != nil
	{
		return .Out_Of_Memory;
	}
	defer delete(vertices);
	o.pending_bytes += bytes;
	defer o.pending_bytes -= bytes;
	id: i32 = leaf;
	for index := depth-1; index >= 0; index -= 1
	{
		child: cooking.Fracture_Recipe_Node = nodes[id];
		parent: cooking.Fracture_Recipe_Node = nodes[child.parent];
		plane: cooking.Convex_Clip_Plane = lineage.geometry.steps[child.created_by].plane;
		normal: physics.Vector3 = vectors.quaternion_transform(plane.normal, parent.local_pose.orientation);
		position: physics.Vector3 = parent.local_pose.position;
		offset: f64 = plane.offset+f64(normal.x)*f64(position.x)+f64(normal.y)*f64(position.y)+f64(normal.z)*f64(position.z);
		if id == parent.first_child
		{
			normal, offset = vectors.vector3_scale(normal, -1), -offset;
		}
		planes[index] = {normal, offset};
		id = child.parent;
	}
	owner: ^connectivity.Case = s.owner.(^connectivity.Case);
	faces, face_status := destruction.session_chunk_faces(&owner.session, token, member);
	if face_status != .Ok
	{
		return .Invalid_Data;
	}
	detail: art.Cell_Detail = {packet=&o.packet, predecessor=source_geometry, pose=nodes[0].local_pose,
		planes=planes, polygon=vertices[:span], scratch=vertices[span:]};
	geometry_id, status := bridge_observation_cell(o, &geometry.asset.shape_slots[chunk.shape_slot].hull,
		chunk.local_pose, origin, faces, detail);
	if status == .Ok
	{
		append(&o.fracture_materials, observation.Fracture_Material{key, geometry_id, .Available});
	}
	return status;
}

bridge_partition_stage :: proc(s: ^Session, owner: ^connectivity.Case, change: destruction.Session_Change,
	predecessor: destruction.Session_Shape_Identity) -> (result: scene.Status)
{
	revision: ^destruction.Asset_Revision = change.asset_revision;
	lineage: ^destruction.Asset_Partition_Lineage = &revision.partition;
	if len(lineage.geometry.steps) == 0
	{
		return .Ok;
	}
	o: ^observation.Observation = &s.observation;
	first_geometry, first_material: int = len(o.packet.geometries), len(o.fracture_materials);
	defer if result != .Ok
	{
		for &g in o.packet.geometries[first_geometry:]
		{
			scene.geometry_destroy(&g);
		}
		resize(&o.packet.geometries, first_geometry);
		resize(&o.fracture_materials, first_material);
	}
	result = observation.observation_reserve(o, materials=first_material+len(lineage.leaves));
	if result != .Ok
	{
		return result;
	}
	view, route := destruction.session_geometry(&owner.session, change.children[0]);
	if route != .Ok
	{
		return .Invalid_Data;
	}
	origin: destruction.Chunk_ID = owner.member_origins[lineage.source];
	key: observation.Fracture_Material_Key = {view.application, predecessor.sequence, predecessor.ordinal, {stone=int(origin)}};
	source: ^observation.Fracture_Material = showcase_material_binding(o, key);
	if source == nil
	{
		return .Invalid_Data;
	}
	source_geometry: u32 = source.geometry;
	for token in change.children
	{
		geometry, status := destruction.session_geometry(&owner.session, token);
		if status != .Ok
		{
			return .Invalid_Data;
		}
		for member in geometry.members
		{
			slot: i32 = geometry.asset.chunks[member].shape_slot;
			ordinal: i32 = revision.new_leaf_by_slot[slot];
			if ordinal >= 0
			{
				result = bridge_partition_leaf(s, token, geometry, member, lineage, lineage.leaves[ordinal], source_geometry);
				if result != .Ok
				{
					return result;
				}
			}
		}
	}
	// every surviving leaf now has its own current binding. its predecessor may
	// be reclaimed if the next publication in this same tick needs the space
	for material, index in o.fracture_materials[:first_material]
	{
		if material.key == key
		{
			unordered_remove(&o.fracture_materials, index);
			break;
		}
	}
	return .Ok;
}

@(private="package")
bridge_partition_published :: proc(user: rawptr, owner: ^connectivity.Case, change: destruction.Session_Change,
	predecessor: destruction.Session_Shape_Identity) -> physics.Status
{
	s: ^Session = (^Session)(user);
	native: u64 = connectivity.case_storage_bytes(owner);
	s.observation.budget = s.bridge_publication_budget-min(native, s.bridge_publication_budget);
	// the native change has already replaced this body. the material binding
	// keeps the predecessor skin alive until every new leaf has been staged
	for binding, index in s.observation.fracture_bodies
	{
		if binding.token == change.parent
		{
			showcase_retire_body(&s.observation, binding);
			unordered_remove(&s.observation.fracture_bodies, index);
			break;
		}
	}
	s.bridge_publication_status = bridge_partition_stage(s, owner, change, predecessor);
	if s.bridge_publication_status == .Budget_Exceeded && s.observation.retention == .Current
	{
		s.bridge_publication_status = showcase_compact_for_growth(&s.observation, s.bridge_projectile_entities[:]);
		if s.bridge_publication_status == .Ok
		{
			s.bridge_publication_status = bridge_partition_stage(s, owner, change, predecessor);
		}
	}
	bytes: u64 = observation.observation_bytes(&s.observation)+s.observation.pending_bytes;
	owner.allocator.limit = min(s.showcase_native_budget,
		s.bridge_publication_budget-min(s.bridge_publication_budget, bytes));
	switch s.bridge_publication_status
	{
	case .Ok: return .Ok;
	case .Out_Of_Memory, .Budget_Exceeded: return .Capacity_Missing;
	case .Invalid_Data, .Unsupported, .File_Error, .End: return .Invalid_Description;
	}
	unreachable();
}
