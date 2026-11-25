package scenarios

import "core:math"
import slice_lab "entasis_examples:showcases/destruction_slice"
import slice_art "entasis_examples:showcases/destruction_slice/presentation"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"

// visual vertices remain in the authored root frame across physical recentering
// each immutable leaf owns its copied attributes and real exterior/interior faces
session_slice_path_geometry :: proc (
	o: ^observation.Observation, entity_id: int, node: ^slice_lab.Fracture_Node,
) -> scene.Status
{
	original: u32 = o.packet.entities[entity_id].geometry;
	surfaces: [2][]u32 = {node.visual.exterior, node.visual.interior};
	part_count: int;
	for indices in surfaces
	{
		if len(indices) > 0
		{
			part_count += 1;
		}
	}
	needed: int = len(o.packet.geometries)+part_count;
	if needed > cap(o.packet.geometries)
	{
		status: scene.Status = observation.observation_reserve(o,
			geometries=max(needed, max(8, cap(o.packet.geometries)*2)));
		if status != .Ok
		{
			return status;
		}
	}
	leaves: [2]scene.Geometry;
	compound: scene.Geometry = {kind=.Compound};
	pending: u64;
	defer
	{
		o.pending_bytes -= pending;
		for &leaf in leaves
		{
			scene.geometry_destroy(&leaf);
		}
		scene.geometry_destroy(&compound);
	}
	status: scene.Status = observation.observation_geometry_allocate(o, &compound, children=part_count);
	pending += scene.geometry_bytes(&compound)-size_of(scene.Geometry);
	if status != .Ok
	{
		return status;
	}
	offset: scene.Vec3 = observation.copy_vector(node.root_offset);
	compound.minimum = {math.F32_MAX, math.F32_MAX, math.F32_MAX};
	compound.maximum = {-math.F32_MAX, -math.F32_MAX, -math.F32_MAX};
	for indices, surface in surfaces
	{
		if len(indices) == 0
		{
			continue;
		}
		leaf: ^scene.Geometry = &leaves[surface];
		leaf.kind = .Triangles;
		status = observation.observation_geometry_allocate(o, leaf,
			vertices=len(node.visual.vertices), indices=len(indices));
		pending += scene.geometry_bytes(leaf)-size_of(scene.Geometry);
		if status != .Ok
		{
			return status;
		}
		leaf.minimum = {math.F32_MAX, math.F32_MAX, math.F32_MAX};
		leaf.maximum = {-math.F32_MAX, -math.F32_MAX, -math.F32_MAX};
		for vertex, index in node.visual.vertices
		{
			point: scene.Vec3 = vertex.position;
			leaf.vertices[index] = point;
			for axis: int = 0; axis < 3; axis += 1
			{
				leaf.minimum[axis] = min(leaf.minimum[axis], point[axis]);
				leaf.maximum[axis] = max(leaf.maximum[axis], point[axis]);
			}
		}
		for index, slot in indices
		{
			leaf.indices[slot] = index;
		}
		for axis: int = 0; axis < 3; axis += 1
		{
			compound.minimum[axis] = min(compound.minimum[axis], leaf.minimum[axis]-offset[axis]);
			compound.maximum[axis] = max(compound.maximum[axis], leaf.maximum[axis]-offset[axis]);
		}
	}
	child: int;
	for indices, surface in surfaces
	{
		if len(indices) == 0
		{
			continue;
		}
		geometry: u32 = original;
		if child == 0
		{
			scene.geometry_destroy(&o.packet.geometries[original]);
			o.packet.geometries[original] = leaves[surface];
		}
		else
		{
			geometry = u32(len(o.packet.geometries));
			append(&o.packet.geometries, leaves[surface]);
		}
		leaves[surface] = {};
		part: u32 = slice_art.EXTERIOR_PART if surface == 0 else slice_art.FRACTURE_PART;
		compound.children[child] = {geometry=geometry, part=part,
			pose={position=-offset, orientation=scene.IDENTITY.orientation}};
		child += 1;
	}
	geometry: u32 = u32(len(o.packet.geometries));
	append(&o.packet.geometries, compound);
	compound = {};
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
