package scenarios

import citadel "entasis_examples:showcases/destruction_citadel"
import citadel_art "entasis_examples:showcases/destruction_citadel/presentation"
import physics "entasis:physics"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"

// partition only newly copied, unpublished hull geometry. native faces retain
// their exact winding and vertices. visual parts distinguish surface ancestry
@(private="file")
session_citadel_node_observation :: proc(s: ^Session, entity_id: u32, owner: ^citadel.Case, node: int) -> scene.Status
{
	piece: ^citadel.Fracture_Node = &owner.nodes[node];
	s.observation.packet.entities[entity_id].group = citadel_art.root_group(piece.root);
	body, status := physics.body_get(&owner.world, piece.body);
	if status != .Ok
	{
		return .Invalid_Data;
	}
	hull, borrow := physics.shape_borrow_typed(&owner.world, body.collidable.shape, physics.Convex_Hull);
	if borrow != .Ok
	{
		return .Invalid_Data;
	}
	return fracture_observation_partition(&s.observation, int(entity_id), hull, piece.face_kinds[:], citadel_art.SURFACE_PARTS);
}

session_citadel_observation :: proc (s: ^Session, owner: ^citadel.Case) -> scene.Status
{
	for &entity, index in s.observation.packet.entities
	{
		if entity.kind != .Body
		{
			entity.group = citadel_art.FOUNDATION;
			continue;
		}
		handle: physics.Body_Handle = {entity.source_handle};
		if handle == owner.projectile
		{
			entity.group = citadel_art.PROJECTILE;
			continue;
		}
		node: int = citadel.case_body_node(owner, handle);
		if node < 0
		{
			return .Invalid_Data;
		}
		status: scene.Status = session_citadel_node_observation(s, u32(index), owner, node);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

// preserve unrelated definitions and evict the retired private hull's binding
// before a registry slot can be reused by newly published fragments
session_citadel_replace :: proc (s: ^Session, owner: ^citadel.Case) -> scene.Status
{
	record: citadel.Cut_Record = owner.cut_records[owner.cut_count-1];
	o: ^observation.Observation = &s.observation;
	status: scene.Status = fracture_observation_retire(o, record.parent_body);
	if status != .Ok
	{
		return status;
	}
	for child in record.children
	{
		entity: u32;
		entity, status = observation.observation_add(o, &owner.world, .Body, owner.nodes[child].body.value);
		if status == .Ok
		{
			status = session_citadel_node_observation(s, entity, owner, child);
		}
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}
