package scenarios

import "base:intrinsics"
import physics "entasis:physics"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"

// partition only newly copied, unpublished hull geometry. native faces retain
// their exact winding and vertices. visual parts distinguish surface ancestry
fracture_observation_partition :: proc (
	o: ^observation.Observation, entity_id: int, hull: ^physics.Convex_Hull, face_kinds: []$Face_Kind, parts: [2]u32,
) -> scene.Status
{
	original: u32 = o.packet.entities[entity_id].geometry;
	geometry: u32;
	status: scene.Status;
	geometry, status = fracture_geometry_partition(o, original, hull, face_kinds, parts);
	if status != .Ok
	{
		return status;
	}
	o.packet.entities[entity_id].geometry = geometry;
	for &binding in o.shapes
	{
		if binding.geometry == original
		{
			binding.geometry = geometry;
			break;
		}
	}
	return .Ok;
}

fracture_geometry_partition :: proc (
	o: ^observation.Observation, original: u32, hull: ^physics.Convex_Hull, face_kinds: []$Face_Kind, parts: [2]u32,
) -> (u32, scene.Status)
{
	counts: [2]int;
	for face: int = 0; face < int(hull.face_start_indices.length); face += 1
	{
		start: int = int(hull.face_start_indices.memory[face]);
		end: int = int(hull.face_start_indices.memory[face+1]) if face+1 < int(hull.face_start_indices.length) else int(hull.face_vertex_indices.length);
		part: int = 1 if face_kinds[face] == .Fracture else 0;
		counts[part] += (end-start-2)*3;
	}
	if counts[1] == 0
	{
		return original, .Ok;
	}
	added: int = 2 if counts[0] > 0 else 1;
	status: scene.Status;
	if len(o.packet.geometries)+added > cap(o.packet.geometries)
	{
		status = observation.observation_reserve(o,
			geometries=max(len(o.packet.geometries)+added, max(8, cap(o.packet.geometries)*2)));
		if status != .Ok
		{
			return 0, status;
		}
	}
	source: ^scene.Geometry = &o.packet.geometries[original];
	exterior, fracture: scene.Geometry;
	compound: scene.Geometry = {kind=.Compound, minimum=source.minimum, maximum=source.maximum};
	pending: u64;
	defer
	{
		o.pending_bytes -= pending;
		scene.geometry_destroy(&exterior);
		scene.geometry_destroy(&fracture);
		scene.geometry_destroy(&compound);
	}
	children: int = 2 if counts[0] > 0 else 1;
	status = observation.observation_geometry_allocate(o, &compound, children=children);
	pending += scene.geometry_bytes(&compound)-size_of(scene.Geometry);
	if status != .Ok
	{
		return 0, status;
	}
	if counts[0] > 0
	{
		status = observation.observation_geometry_allocate(o, &exterior, indices=counts[0]);
		pending += scene.geometry_bytes(&exterior)-size_of(scene.Geometry);
		if status != .Ok
		{
			return 0, status;
		}
		fracture = {kind=.Triangles, minimum=source.minimum, maximum=source.maximum};
		status = observation.observation_geometry_allocate(o, &fracture, vertices=len(source.vertices), indices=counts[1]);
		pending += scene.geometry_bytes(&fracture)-size_of(scene.Geometry);
		if status != .Ok
		{
			return 0, status;
		}
		intrinsics.mem_copy_non_overlapping(raw_data(fracture.vertices), raw_data(source.vertices), len(source.vertices)*size_of(scene.Vec3));
		cursor: [2]int;
		input: int;
		for face: int = 0; face < int(hull.face_start_indices.length); face += 1
		{
			start: int = int(hull.face_start_indices.memory[face]);
			end: int = int(hull.face_start_indices.memory[face+1]) if face+1 < int(hull.face_start_indices.length) else int(hull.face_vertex_indices.length);
			part: int = 1 if face_kinds[face] == .Fracture else 0;
			count: int = (end-start-2)*3;
			output: []u32 = fracture.indices if part == 1 else exterior.indices;
			intrinsics.mem_copy_non_overlapping(raw_data(output[cursor[part]:cursor[part]+count]), raw_data(source.indices[input:input+count]), count*size_of(u32));
			cursor[part] += count;
			input += count;
		}
		source.indices, exterior.indices = exterior.indices, source.indices;
		fracture_id: u32 = u32(len(o.packet.geometries));
		append(&o.packet.geometries, fracture);
		fracture = {};
		compound.children[0] = {geometry=original, pose=scene.IDENTITY, part=parts[0]};
		compound.children[1] = {geometry=fracture_id, pose=scene.IDENTITY, part=parts[1]};
	}
	else
	{
		compound.children[0] = {geometry=original, pose=scene.IDENTITY, part=parts[1]};
	}
	compound_id: u32 = u32(len(o.packet.geometries));
	append(&o.packet.geometries, compound);
	compound = {};
	return compound_id, .Ok;
}

fracture_observation_retire :: proc (o: ^observation.Observation, parent_body: physics.Body_Handle) -> scene.Status
{
	parent: u32 = scene.NO_ENTITY;
	for entity, id in o.packet.entities
	{
		if entity.kind == .Body && entity.source_handle == parent_body.value && o.lifetimes[id] == .Available
		{
			parent = u32(id);
			break;
		}
	}
	if parent == scene.NO_ENTITY
	{
		return .Invalid_Data;
	}
	geometry: u32 = o.packet.entities[parent].geometry;
	binding: int = -1;
	for shape, index in o.shapes
	{
		if shape.geometry == geometry
		{
			binding = index;
			break;
		}
	}
	if binding < 0
	{
		return .Invalid_Data;
	}
	status: scene.Status = observation.observation_remove(o, .Body, parent_body.value);
	if status != .Ok
	{
		return status;
	}
	o.shapes[binding] = o.shapes[len(o.shapes)-1];
	resize(&o.shapes, len(o.shapes)-1);
	return .Ok;
}

// case_step publishes at most one cut, followed by its exact two new bodies
