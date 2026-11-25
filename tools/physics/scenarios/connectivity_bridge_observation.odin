package scenarios

import "core:math"
import destruction "entasis:destruction"
import physics "entasis:physics"
import art "entasis_examples:showcases/destruction_connectivity/presentation"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"

bridge_observation_leaf :: proc(o: ^observation.Observation, index: int) -> scene.Status
{
	g: scene.Geometry = {kind=.Triangles};
	vertices, indices := art.baked_mesh_size(index);
	status: scene.Status = observation.observation_geometry_allocate(o, &g, vertices=vertices, indices=indices);
	if status == .Ok
	{
		art.baked_mesh_write(index, &g);
	}
	return observation.observation_geometry_finish(o, &g, status);
}

bridge_observation_piece :: proc(o: ^observation.Observation, index: int) -> scene.Status
{
	g: scene.Geometry = {kind=.Compound};
	status: scene.Status = observation.observation_geometry_allocate(o, &g, children=art.baked_piece_size(index));
	if status == .Ok
	{
		art.baked_piece_write(index, g.children);
		observation.observation_compound_bounds(o, &g);
	}
	return observation.observation_geometry_finish(o, &g, status);
}

bridge_observation_cell :: proc(o: ^observation.Observation, hull: ^physics.Convex_Hull,
	pose: physics.Rigid_Pose, origin: destruction.Chunk_ID, kinds: []destruction.Session_Face_Kind,
	detail: art.Cell_Detail = {}) -> (u32, scene.Status)
{
	surfaces, count, status := art.cell_skin_measure(hull, pose, origin, kinds, detail);
	if status != .Ok
	{
		return 0, status;
	}
	start: int = len(o.packet.geometries);
	if start+count+1 > cap(o.packet.geometries)
	{
		status = observation.observation_reserve(o, geometries=max(start+count+1, cap(o.packet.geometries)*2));
		if status != .Ok
		{
			return 0, status;
		}
	}
	bound: scene.Vec3 = {math.F32_MAX, math.F32_MAX, math.F32_MAX};
	compound: scene.Geometry = {kind=.Compound};
	leaves: [art.CELL_SURFACE_CAPACITY]scene.Geometry;
	pending_start: u64 = o.pending_bytes;
	defer
	{
		o.pending_bytes = pending_start;
		for &leaf in leaves
		{
			scene.geometry_destroy(&leaf);
		}
		scene.geometry_destroy(&compound);
	}
	status = observation.observation_geometry_allocate(o, &compound, children=count);
	if status != .Ok
	{
		return 0, status;
	}
	child: int;
	for surface, index in surfaces
	{
		if surface.vertices == 0
		{
			continue;
		}
		leaves[index] = {kind=.Triangles, minimum=bound, maximum=-bound};
		status = observation.observation_geometry_allocate(o, &leaves[index],
			vertices=surface.vertices, indices=surface.indices);
		if status != .Ok
		{
			return 0, status;
		}
		compound.children[child] = {geometry=u32(start+child), part=surface.part, pose=scene.IDENTITY};
		child += 1;
	}
	status = art.cell_skin_write(hull, pose, origin, kinds, detail, leaves[:]);
	if status != .Ok
	{
		return 0, status;
	}
	return observation.observation_publish_identity_compound(o, &compound, leaves[:]);
}

bridge_observation_body :: proc(s: ^Session, owner: ^connectivity.Case,
	body: physics.Body_Handle, token: destruction.Fracture_Token, geometry: destruction.Session_Geometry) -> (u32, scene.Status)
{
	o: ^observation.Observation = &s.observation;
	g: scene.Geometry = {kind=.Compound};
	status: scene.Status = observation.observation_geometry_allocate(o, &g, children=len(geometry.members));
	if status == .Ok
	{
		for &child, index in g.children
		{
			member: destruction.Chunk_ID = geometry.members[index];
			chunk: ^destruction.Chunk = &geometry.asset.chunks[member];
			origin: destruction.Chunk_ID = geometry.authored_chunk_ids[member];
			key: observation.Fracture_Material_Key = showcase_material_key(geometry, chunk.shape_slot, {stone=int(origin)});
			binding: ^observation.Fracture_Material = showcase_material_binding(o, key);
			id: u32;
			if binding != nil
			{
				id = binding.geometry;
			}
			else
			{
				if key.sequence != 0
				{
					return 0, observation.observation_geometry_finish(o, &g, .Invalid_Data);
				}
				kinds, face_status := destruction.session_chunk_faces(&owner.session, token, member);
				if face_status != .Ok
				{
					status = .Invalid_Data;
					break;
				}
				id, status = bridge_observation_cell(o, &geometry.asset.shape_slots[chunk.shape_slot].hull,
					chunk.local_pose, origin, kinds);
				if status != .Ok
				{
					break;
				}
				append(&o.fracture_materials, observation.Fracture_Material{key, id, .Available});
			}
			pose: scene.Pose = observation.copy_pose(chunk.local_pose);
			pose.position -= observation.copy_vector(geometry.local_center);
			child = {geometry=id, part=u32(index), pose=pose};
		}
		if status == .Ok
		{
			observation.observation_compound_bounds(o, &g);
		}
	}
	id: u32 = u32(len(o.packet.geometries));
	status = observation.observation_geometry_finish(o, &g, status);
	if status != .Ok
	{
		return 0, status;
	}
	entity: u32;
	entity, status = observation.observation_define(o, {.Body, body.value, id, u32(art.Bridge_Art_Group.Masonry)});
	if status != .Ok
	{
		scene.geometry_destroy(&o.packet.geometries[id]);
		resize(&o.packet.geometries, int(id));
	}
	return entity, status;
}

session_bridge_publish :: proc(s: ^Session, owner: ^connectivity.Case, mode: Showcase_Sync_Mode = .Update) -> scene.Status
{
	status: scene.Status = session_showcase_publish(s, &owner.session, owner.tokens[:owner.token_count],
		connectivity.case_body_handles(owner), mode, s.bridge_projectile_entities[:]);
	if status == .Ok
	{
		s.showcase_topology_changed = .Available if mode == .Update && s.observation.retention == .Current else .Unavailable;
		s.showcase_revision = owner.topology_revision;
	}
	return status;
}

session_bridge_sync :: proc(s: ^Session, owner: ^connectivity.Case) -> scene.Status
{
	if s.showcase_revision != owner.topology_revision
	{
		status: scene.Status = session_bridge_publish(s, owner);
		if status != .Ok
		{
			return status;
		}
	}
	for projectile, index in owner.projectiles
	{
		entity: u32 = s.bridge_projectile_entities[index];
		s.observation.lifetimes[entity] = .Unavailable if projectile.state == .Idle else .Available;
	}
	return .Ok;
}

session_bridge_observation :: proc(s: ^Session, owner: ^connectivity.Case) -> scene.Status
{
	o: ^observation.Observation = &s.observation;
	entities: int = len(owner.static_handles)+2+len(owner.projectiles);
	status: scene.Status = observation.observation_reserve(o,
		geometries=art.BAKED_MESH_COUNT+art.BAKED_PIECE_COUNT+2,
		entities=entities+owner.token_count, instances=entities+owner.token_count, previews=1, overlays=1,
		metrics=art.BRIDGE_FRAME_METRIC_CAPACITY, bodies=owner.token_count);
	if status != .Ok
	{
		return status;
	}
	for mesh in 0 ..< art.BAKED_MESH_COUNT
	{
		status = bridge_observation_leaf(o, mesh);
		if status != .Ok
		{
			return status;
		}
	}
	for piece in 0 ..< art.BAKED_PIECE_COUNT
	{
		status = bridge_observation_piece(o, piece);
		if status != .Ok
		{
			return status;
		}
	}
	for handle, index in owner.static_handles
	{
		piece: u32 = owner.static_piece_ids[index];
		_, status = observation.observation_define(o,
			{.Static, handle.value, art.baked_piece_geometry(piece), u32(art.Bridge_Art_Group.Terrain)});
		if status != .Ok
		{
			return status;
		}
	}
	water: u32;
	water, status = observation.observation_define(o,
		{.Shape, 0, art.WATER_GEOMETRY, u32(art.Bridge_Art_Group.Water)});
	if status != .Ok
	{
		return status;
	}
	append(&o.previews, observation.Shape_Preview{water, scene.IDENTITY, {.Static}});
	sphere: u32;
	sphere, status = observation.geometry_copy(o, &owner.world, owner.projectile_shape);
	if status != .Ok
	{
		return status;
	}
	for projectile, index in owner.projectiles
	{
		entity: u32;
		entity, status = observation.observation_define(o, {.Body, projectile.body.value, sphere, u32(art.Bridge_Art_Group.Projectile)});
		if status != .Ok
		{
			return status;
		}
		s.bridge_projectile_entities[index] = entity;
		o.lifetimes[entity] = .Unavailable;
	}
	status = session_bridge_publish(s, owner, .Initial);
	if status == .Ok
	{
		owner.publication_context, owner.publication_consumer = s, bridge_partition_published;
		session_bridge_publication_budget(s);
	}
	return status;
}
