package scenarios

import destruction "entasis:destruction"
import physics "entasis:physics"
import blast_art "entasis_examples:showcases/destruction_blast_cover/presentation"
import destruction_blast_cover "entasis_examples:showcases/destruction_blast_cover"
import destruction_moving_front "entasis_examples:showcases/destruction_moving_front"
import front_art "entasis_examples:showcases/destruction_moving_front/presentation"
import destruction_precision_breach "entasis_examples:showcases/destruction_precision_breach"
import breach_art "entasis_examples:showcases/destruction_precision_breach/presentation"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"

showcase_fracture_exterior :: proc(s: ^Session, geometry: destruction.Session_Geometry,
	member: destruction.Chunk_ID) -> observation.Fracture_Exterior
{
	origin: destruction.Chunk_ID = geometry.authored_chunk_ids[member];
	source: ^destruction.Asset;
	dressing: observation.Fracture_Dressing;
	#partial switch owner in s.owner
	{
	case ^destruction_blast_cover.Case:
		source = &owner.assemblies[0 if geometry.application == 0 else 1].asset;
		dressing = blast_art.exterior_dressing(int(origin), geometry.application);
	case ^destruction_moving_front.Case:
		source = &owner.assembly.asset;
		dressing = front_art.exterior_dressing(int(origin));
	case ^destruction_precision_breach.Case:
		source = &owner.assembly.asset;
		dressing = breach_art.exterior_dressing(int(origin));
	}
	original: destruction.Chunk = source.chunks[origin];
	return {source=&source.shape_slots[original.shape_slot].hull, source_pose=original.local_pose,
		current_pose=geometry.asset.chunks[member].local_pose, dressing=dressing};
}

showcase_material_key :: proc "contextless" (geometry: destruction.Session_Geometry, slot: i32,
	dressing: observation.Fracture_Dressing) -> observation.Fracture_Material_Key
{
	identity := geometry.slot_identities[slot];
	return {geometry.application, identity.sequence, identity.ordinal, dressing};
}

@(private="package")
showcase_material_binding :: proc "contextless" (o: ^observation.Observation,
	key: observation.Fracture_Material_Key) -> ^observation.Fracture_Material
{
	for &binding in o.fracture_materials
	{
		if binding.key == key
		{
			return &binding;
		}
	}
	return nil;
}

showcase_observation_statics :: proc(s: ^Session) -> scene.Status
{
	world: ^physics.World = session_world(s);
	statics, native_status := physics.static_view(world);
	if native_status != .Ok
	{
		return .Invalid_Data;
	}
	for index in 0 ..< statics.count
	{
		group: u32 = 4 if index > 0 && s.recipe.scenario != .Destruction_Blast_Cover else 1;
		_, status := observation.observation_add(&s.observation, world, .Static, statics.handles[index].value, group);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

showcase_observation_body :: proc(s: ^Session, native: ^destruction.Session, token: destruction.Fracture_Token,
	geometry: destruction.Session_Geometry, handle: physics.Body_Handle) -> (u32, scene.Status)
{
	o: ^observation.Observation = &s.observation;
	compound: scene.Geometry = {kind=.Compound};
	status: scene.Status = observation.observation_geometry_allocate(o, &compound, children=len(geometry.members));
	if status == .Ok
	{
		for &child, index in compound.children
		{
			member: destruction.Chunk_ID = geometry.members[index];
			chunk: destruction.Chunk = geometry.asset.chunks[member];
			exterior: observation.Fracture_Exterior = showcase_fracture_exterior(s, geometry, member);
			key: observation.Fracture_Material_Key = showcase_material_key(geometry, chunk.shape_slot, exterior.dressing);
			binding: ^observation.Fracture_Material = showcase_material_binding(o, key);
			hull_id: u32;
			if binding == nil
			{
				faces, native_status := destruction.session_chunk_faces(native, token, member);
				if native_status != .Ok
				{
					status = .Invalid_Data;
					break;
				}
				hull: ^physics.Convex_Hull = &geometry.asset.shape_slots[chunk.shape_slot].hull;
				hull_id, status = observation.observation_fracture_hull(o, hull, faces, exterior);
				if status != .Ok
				{
					break;
				}
				append(&o.fracture_materials, observation.Fracture_Material{key, hull_id, .Available});
			}
			else
			{
				hull_id = binding.geometry;
			}
			pose: scene.Pose = observation.copy_pose(chunk.local_pose);
			pose.position -= observation.copy_vector(geometry.local_center);
			child = {geometry=hull_id, part=u32(index), pose=pose};
		}
		if status == .Ok
		{
			observation.observation_compound_bounds(o, &compound);
		}
	}
	id: u32 = u32(len(o.packet.geometries));
	status = observation.observation_geometry_finish(o, &compound, status);
	if status != .Ok
	{
		return 0, status;
	}
	entity, define_status := observation.observation_define(o, {.Body, handle.value, id, 0});
	if define_status != .Ok
	{
		scene.geometry_destroy(&o.packet.geometries[id]);
		resize(&o.packet.geometries, int(id));
	}
	return entity, define_status;
}

showcase_observation_event :: proc(frame: ^scene.Frame, tick: u64, point, normal: physics.Vector3, value: f32)
{
	if value > 0
	{
		append(&frame.metrics, scene.Metric{.Impact_Tick, f64(tick)});
		showcase_observation_contact(frame, point, normal, value);
	}
}

showcase_observation_contact :: proc(frame: ^scene.Frame, point, normal: physics.Vector3, value: f32)
{
	origin: scene.Vec3 = observation.copy_vector(point);
	append(&frame.overlays, scene.Overlay{kind=.Point, entity_a=scene.NO_ENTITY, entity_b=scene.NO_ENTITY,
		part_a=-1, part_b=-1, a=origin, b=origin+observation.copy_vector(normal), value=value});
}
