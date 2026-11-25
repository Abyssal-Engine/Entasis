package scenarios

import slice_lab "entasis_examples:showcases/destruction_slice"
import slice_art "entasis_examples:showcases/destruction_slice/presentation"
import physics "entasis:physics"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"

slice_result_status :: proc (owner: ^slice_lab.Case, status: physics.Status,
	admission: slice_lab.Case_Admission = {}) -> scene.Status
{
	#partial switch status
	{
	case .Ok: return .Ok;
	case .Not_Found: return .End;
	case .Capacity_Missing:
		if admission.outcome == .Out_Of_Memory
		{
			return .Out_Of_Memory;
		}
		if admission.outcome == .Budget_Exceeded || slice_lab.case_path_admission(owner) != .Ok
		{
			return .Budget_Exceeded;
		}
	}
	return .Invalid_Data;
}

// enqueue a world-space gesture while the native case is idle between steps
// native admission owns finite, unit, orthogonal and endpoint validation
// End reports a valid stroke with no eligible piece, without changing the case
session_slice :: proc (
	s: ^Session, normal: scene.Vec3, offset: f64, tangent: scene.Vec3, minimum, maximum: f32,
) -> scene.Status
{
	if s == nil || (s.state != .Paused && s.state != .Running)
	{
		return .Invalid_Data;
	}
	#partial switch owner in s.owner
	{
	case ^slice_lab.Case:
		request: slice_lab.Slice_Request = {
			normal={normal.x, normal.y, normal.z}, offset=offset,
			tangent={tangent.x, tangent.y, tangent.z}, minimum=minimum, maximum=maximum,
		};
		return slice_result_status(owner, slice_lab.case_request_slice(owner, &request));
	}
	return .Unsupported;
}

// perspective endpoint boundaries share the camera origin and bound the actual
// hull-plane section. the native owner validates their finite geometric contract
session_slice_perspective :: proc (
	s: ^Session, normal, tangent, origin: scene.Vec3, boundaries: [2]scene.Vec3,
	target: int = -1,
) -> scene.Status
{
	if s == nil || (s.state != .Paused && s.state != .Running)
	{
		return .Invalid_Data;
	}
	#partial switch owner in s.owner
	{
	case ^slice_lab.Case:
		request: slice_lab.Slice_Request = {
			normal={normal.x, normal.y, normal.z}, tangent={tangent.x, tangent.y, tangent.z},
			offset=f64(normal.x)*f64(origin.x)+f64(normal.y)*f64(origin.y)+f64(normal.z)*f64(origin.z),
			extent=.Perspective, origin={origin.x, origin.y, origin.z},
			boundaries={{boundaries[0].x, boundaries[0].y, boundaries[0].z},
				{boundaries[1].x, boundaries[1].y, boundaries[1].z}},
		};
		return slice_result_status(owner, slice_lab.case_request_slice(owner, &request, target));
	}
	return .Unsupported;
}

// origin and rays are frozen in the original root frame, in scene units
// the native case copies this intent before accepting its stable target
// scratch_budget admits additional retained pool blocks before publication
session_slice_path :: proc (
	s: ^Session, target: int, origin: scene.Vec3, rays: []physics.Vector3,
	scratch_budget: u64 = max(u64), admission: ^slice_lab.Case_Admission = nil,
) -> scene.Status
{
	result: slice_lab.Case_Admission;
	defer if admission != nil
	{
		admission^ = result;
	}
	if s == nil || (s.state != .Paused && s.state != .Running)
	{
		return .Invalid_Data;
	}
	#partial switch owner in s.owner
	{
	case ^slice_lab.Case:
		status: physics.Status = slice_lab.case_request_path(owner, target,
			{origin.x, origin.y, origin.z}, rays, scratch_budget, &result);
		return slice_result_status(owner, status, result);
	}
	return .Unsupported;
}

// queue one native-authored row or column gesture without advancing physics
session_slice_demo :: proc (s: ^Session, ordinal: int, scratch_budget: u64 = max(u64),
	admission: ^slice_lab.Case_Admission = nil) -> scene.Status
{
	result: slice_lab.Case_Admission;
	defer if admission != nil
	{
		admission^ = result;
	}
	if s == nil || (s.state != .Paused && s.state != .Running)
	{
		return .Invalid_Data;
	}
	#partial switch owner in s.owner
	{
	case ^slice_lab.Case:
		status: physics.Status = slice_lab.case_demo_slice(owner, ordinal, scratch_budget, &result);
		return slice_result_status(owner, status, result);
	}
	return .Unsupported;
}

@(private="file")
session_slice_node_observation :: proc(s: ^Session, entity_id: u32, owner: ^slice_lab.Case, piece: ^slice_lab.Fracture_Node) -> scene.Status
{
	s.observation.packet.entities[entity_id].group = slice_art.root_group(piece.root);
	if piece.geometry != .Hull
	{
		return session_slice_path_geometry(&s.observation, int(entity_id), piece);
	}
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
	return fracture_observation_partition(&s.observation, int(entity_id), hull, piece.face_kinds, slice_art.SURFACE_PARTS);
}

session_slice_observation :: proc (s: ^Session, owner: ^slice_lab.Case) -> scene.Status
{
	for &entity, index in s.observation.packet.entities
	{
		handle: physics.Body_Handle = {entity.source_handle};
		if entity.kind != .Body || handle == owner.floor
		{
			entity.group = slice_art.FLOOR_GROUP;
			continue;
		}
		node: int = slice_lab.case_body_node(owner, handle);
		if node < 0
		{
			return .Invalid_Data;
		}
		status: scene.Status = session_slice_node_observation(s, u32(index), owner, slice_lab.case_node(owner, node));
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

session_slice_replace :: proc (s: ^Session, owner: ^slice_lab.Case) -> scene.Status
{
	o: ^observation.Observation = &s.observation;
	status: scene.Status = fracture_observation_retire(o, slice_lab.case_node(owner, owner.latest_cut_parent).body);
	if status != .Ok
	{
		return status;
	}
	for child in owner.latest_cut_children
	{
		piece: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, child);
		entity: u32;
		entity, status = observation.observation_add(o, &owner.world, .Body, piece.body.value);
		if status == .Ok
		{
			status = session_slice_node_observation(s, entity, owner, piece);
		}
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}
