package rendering

import "core:math"
import gl "vendor:raylib/rlgl"
import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"
import slice "entasis_examples:showcases/destruction_slice/presentation"
import citadel "entasis_examples:showcases/destruction_citadel/presentation"
import connectivity "entasis_examples:showcases/destruction_connectivity/presentation"

renderer_shadow_footprint :: proc(source: [4]f32, light: scene.Vec3, ground_height: f32) -> [4]f32
{
	height: f32 = max(0, source.y-ground_height);
	center_x: f32 = source.x-light.x*height/light.y;
	center_z: f32 = source.z-light.z*height/light.y;
	radius: f32 = source.w+height*0.12;
	return {center_x, center_z, radius*radius*4, 1+height*0.10};
}

renderer_shadows :: proc(r: ^Renderer, p: ^scene.Scene_Packet, light: scene.Vec3, filter: View_Filter)
{
	shadows: presentation.Shadow_Sources;
	if r.presentation == .Citadel
	{
		citadel.shadow_sources(&shadows, p);
	}
	else if r.presentation == .Slice
	{
		slice.shadow_sources(&shadows, p);
	}
	else if r.bridge_style == .Authored
	{
		connectivity.shadow_sources(&shadows, p);
	}
	else if renderer_authored_destruction(r.presentation) == .Available
	{
		renderer_destruction_shadows(&shadows, r, p, filter);
	}
	gl.SetUniform(r.shadow_count_location, &shadows.count, 4, 1);
	gl.SetUniform(r.ground_height_location, &shadows.ground_height, 0, 1);
	if shadows.count > 0
	{
		projected: [len(shadows.sources)][4]f32;
		for source, index in shadows.sources[:shadows.count]
		{
			projected[index] = renderer_shadow_footprint(source, light, shadows.ground_height);
		}
		gl.SetUniform(r.shadows_location, raw_data(shadows.sources[:]), 3, shadows.count);
		gl.SetUniform(r.projected_shadows_location, raw_data(projected[:]), 3, shadows.count);
	}
}

renderer_destruction_shadows :: proc(shadows: ^presentation.Shadow_Sources, r: ^Renderer, p: ^scene.Scene_Packet, filter: View_Filter)
{
	for id, index in p.frame.ids
	{
		entity: scene.Entity = p.entities[id];
		if entity.kind != .Body || entity_visible(p, id, index, filter) == .Unavailable
		{
			continue;
		}
		geometry: ^scene.Geometry = &p.geometries[entity.geometry];
		pose: scene.Pose = p.frame.poses[index];
		state: scene.State = p.frame.states[index];
		if geometry.kind != .Compound
		{
			effective: scene.State = renderer_effective_state(r, id, 0, state);
			if renderer_sensor_visibility(effective, filter) == .Available
			{
				renderer_destruction_shadow(shadows, geometry, pose);
			}
			continue;
		}
		for child, part in geometry.children
		{
			effective: scene.State = renderer_effective_state(r, id, i32(part), state);
			if renderer_sensor_visibility(effective, filter) == .Available
			{
				renderer_destruction_shadow(shadows, &p.geometries[child.geometry], scene.pose_compose(pose, child.pose));
			}
		}
	}
}

renderer_destruction_shadow :: proc(shadows: ^presentation.Shadow_Sources, geometry: ^scene.Geometry, pose: scene.Pose)
{
	if shadows.count == len(shadows.sources)
	{
		return;
	}
	center: scene.Vec3 = scene.pose_transform(pose, (geometry.minimum+geometry.maximum)*0.5);
	extent: scene.Vec3 = geometry.maximum-geometry.minimum;
	radius: f32 = math.sqrt(extent.x*extent.x+extent.y*extent.y+extent.z*extent.z)*0.24;
	shadows.sources[shadows.count] = {center.x, center.y, center.z, max(0.15, radius)};
	shadows.count += 1;
}
