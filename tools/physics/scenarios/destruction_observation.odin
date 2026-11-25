package scenarios

import destruction "entasis:destruction"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import observation "entasis_tools:physics/observation"
import destruction_connectivity "entasis_examples:showcases/destruction_connectivity"
import destruction_blast_cover "entasis_examples:showcases/destruction_blast_cover"
import destruction_moving_front "entasis_examples:showcases/destruction_moving_front"
import destruction_precision_breach "entasis_examples:showcases/destruction_precision_breach"

Showcase_Sync_Mode :: enum
{
	Update, Initial,
}

showcase_retire_body :: proc(o: ^observation.Observation, binding: observation.Fracture_Body)
{
	o.lifetimes[binding.entity] = .Unavailable;
	o.part_capacity -= max(1, len(o.packet.geometries[o.packet.entities[binding.entity].geometry].children));
}

showcase_observation_membership :: proc(s: ^Session, native: ^destruction.Session,
	tokens: []destruction.Fracture_Token) -> (int, scene.Status)
{
	o: ^observation.Observation = &s.observation;
	for &material in o.fracture_materials
	{
		material.referenced = .Unavailable;
	}
	members: int;
	for token in tokens
	{
		geometry, status := destruction.session_geometry(native, token);
		if status != .Ok
		{
			return 0, .Invalid_Data;
		}
		members += len(geometry.members);
		for member in geometry.members
		{
			chunk: destruction.Chunk = geometry.asset.chunks[member];
			dressing: observation.Fracture_Dressing;
			if s.recipe.scenario == .Destruction_Connectivity
			{
				dressing.stone = int(geometry.authored_chunk_ids[member]);
			}
			else
			{
				dressing = showcase_fracture_exterior(s, geometry, member).dressing;
			}
			binding: ^observation.Fracture_Material = showcase_material_binding(o,
				showcase_material_key(geometry, chunk.shape_slot, dressing));
			if binding != nil
			{
				binding.referenced = .Available;
			}
		}
	}
	kept: int;
	for binding in o.fracture_materials
	{
		if binding.referenced == .Available
		{
			o.fracture_materials[kept] = binding;
			kept += 1;
		}
	}
	resize(&o.fracture_materials, kept);
	kept = 0;
	for binding in o.fracture_bodies
	{
		present: scene.Availability;
		for token in tokens
		{
			if token == binding.token
			{
				present = .Available;
				break;
			}
		}
		if present == .Available
		{
			o.fracture_bodies[kept] = binding;
			kept += 1;
		}
		else
		{
			showcase_retire_body(o, binding);
		}
	}
	resize(&o.fracture_bodies, kept);
	return members, .Ok;
}

showcase_observation_publish :: proc(s: ^Session, native: ^destruction.Session, tokens: []destruction.Fracture_Token,
	handles: []physics.Body_Handle, members: int) -> scene.Status
{
	o: ^observation.Observation = &s.observation;
	status: scene.Status = observation.observation_reserve(o, bodies=len(tokens), materials=members);
	if status != .Ok
	{
		return status;
	}
	for token, index in tokens
	{
		found: scene.Availability;
		for binding in o.fracture_bodies
		{
			if binding.token == token
			{
				found = .Available;
				break;
			}
		}
		if found == .Available
		{
			continue;
		}
		geometry, native_status := destruction.session_geometry(native, token);
		if native_status != .Ok
		{
			return .Invalid_Data;
		}
		entity: u32;
		if owner, bridge := s.owner.(^destruction_connectivity.Case); bridge
		{
			entity, status = bridge_observation_body(s, owner, handles[index], token, geometry);
		}
		else
		{
			entity, status = showcase_observation_body(s, native, token, geometry, handles[index]);
		}
		if status != .Ok
		{
			return status;
		}
		append(&o.fracture_bodies, observation.Fracture_Body{token, entity});
	}
	return .Ok;
}

showcase_compact_for_growth :: proc(o: ^observation.Observation, parked: []u32) -> scene.Status
{
	required: u64 = o.required_bytes;
	epoch: u64 = o.packet.definition_epoch;
	status: scene.Status = observation.observation_compact(o, .Before_Growth, parked);
	if status == .Ok && o.packet.definition_epoch == epoch
	{
		o.required_bytes = required;
		return .Budget_Exceeded;
	}
	return status;
}

session_showcase_publish :: proc(s: ^Session, native: ^destruction.Session, tokens: []destruction.Fracture_Token,
	handles: []physics.Body_Handle, mode: Showcase_Sync_Mode, parked: []u32 = nil) -> scene.Status
{
	o: ^observation.Observation = &s.observation;
	members, status := showcase_observation_membership(s, native, tokens);
	if status != .Ok
	{
		return status;
	}
	status = showcase_observation_publish(s, native, tokens, handles, members);
	if status == .Budget_Exceeded && o.retention == .Current && mode == .Update
	{
		// the new World membership owns these references, including surviving material
		// about to receive a new compound. the previous frame belongs to the display
		status = showcase_compact_for_growth(o, parked);
		if status == .Ok
		{
			status = showcase_observation_publish(s, native, tokens, handles, members);
		}
	}
	if status != .Ok
	{
		return status;
	}
	return .Ok;
}

session_showcase_sync :: proc(s: ^Session, mode: Showcase_Sync_Mode = .Update) -> scene.Status
{
	revision: u32;
	handles: []physics.Body_Handle;
	tokens: []destruction.Fracture_Token;
	native: ^destruction.Session;
	ordinary: physics.Body_Handle = physics.body_handle_invalid();
	group: u32;
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case:
		return session_bridge_sync(s, owner);
	case ^destruction_blast_cover.Case:
		revision = owner.topology_revision;
		handles = destruction_blast_cover.case_body_handles(owner);
		tokens = owner.tokens[:owner.token_count];
		native = &owner.session;
	case ^destruction_moving_front.Case:
		revision = owner.topology_revision;
		handles = destruction_moving_front.case_body_handles(owner);
		tokens = owner.tokens[:owner.token_count];
		native = &owner.session;
		ordinary, group = owner.head_body, 5;
	case ^destruction_precision_breach.Case:
		revision = owner.topology_revision;
		handles = destruction_precision_breach.case_body_handles(owner);
		tokens = owner.tokens[:owner.token_count];
		native = &owner.session;
		ordinary, group = owner.probe_body, 5;
	case:
		return .Unsupported;
	}
	if mode == .Update && revision == s.showcase_revision
	{
		return .Ok;
	}
	o: ^observation.Observation = &s.observation;
	status: scene.Status = session_showcase_publish(s, native, tokens, handles, mode);
	if status != .Ok
	{
		return status;
	}
	if mode == .Initial
	{
		status = showcase_observation_statics(s);
		if status == .Ok && ordinary != physics.body_handle_invalid()
		{
			_, status = observation.observation_add(o, session_world(s), .Body, ordinary.value, group);
		}
		if status != .Ok
		{
			return status;
		}
	}
	s.showcase_topology_changed = .Available if mode == .Update && o.retention == .Current else .Unavailable;
	s.showcase_revision = revision;
	return .Ok;
}
