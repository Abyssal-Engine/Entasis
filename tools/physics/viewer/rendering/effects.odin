package rendering

import rl "vendor:raylib"
import gl "vendor:raylib/rlgl"
import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"
import citadel "entasis_examples:showcases/destruction_citadel/presentation"
import connectivity "entasis_examples:showcases/destruction_connectivity/presentation"
import blast_cover "entasis_examples:showcases/destruction_blast_cover/presentation"
import moving_front "entasis_examples:showcases/destruction_moving_front/presentation"
import precision_breach "entasis_examples:showcases/destruction_precision_breach/presentation"

IMPACT_SPRITE_SIZE :: 64;
IMPACT_SPRITE_BYTES :: u64(IMPACT_SPRITE_SIZE*IMPACT_SPRITE_SIZE*4);

Destruction_Overlay :: enum
{
	Diagnostic, Event, Flash, Surface_Contact, Charge, Front, Breach_Mark, Breach_Selection,
}

renderer_destruction_overlay :: proc(showcase: presentation.Showcase, overlay: scene.Overlay) -> Destruction_Overlay
{
	if renderer_authored_destruction(showcase) == .Unavailable
	{
		return .Diagnostic;
	}
	unbound: scene.Availability = .Available if overlay.entity_a == scene.NO_ENTITY &&
		overlay.entity_b == scene.NO_ENTITY && overlay.part_a == -1 && overlay.part_b == -1 else .Unavailable;
	if unbound == .Available
	{
		if overlay.kind == .Point && overlay.value > 0
		{
			return .Event;
		}
		if showcase == .Blast_Cover && overlay.value > 0
		{
			if overlay.kind == .Ray_Hit
			{
				return .Flash;
			}
			if overlay.kind == .Contact
			{
				return .Surface_Contact;
			}
		}
		if showcase == .Blast_Cover && overlay.kind == .Sphere_Volume
		{
			return .Charge;
		}
		if showcase == .Moving_Front && overlay.kind == .Bounds
		{
			return .Front;
		}
	}
	if showcase == .Precision_Breach && overlay.kind == .Line && overlay.entity_a != scene.NO_ENTITY &&
		overlay.entity_b == scene.NO_ENTITY && overlay.part_a >= 0 && overlay.part_b == -1
	{
		return .Breach_Selection if overlay.value == 1 else .Breach_Mark;
	}
	return .Diagnostic;
}

renderer_destruction_overlay_visible :: proc(r: ^Renderer, p: ^scene.Scene_Packet, overlay: scene.Overlay, filter: View_Filter) -> scene.Availability
{
	if overlay_visible(p, overlay, filter, -1) == .Unavailable
	{
		return .Unavailable;
	}
	if overlay.entity_a == scene.NO_ENTITY
	{
		return .Available if filter.group <= 0 else .Unavailable;
	}
	for id, index in p.frame.ids
	{
		if id == overlay.entity_a
		{
			visibility: scene.Availability = entity_visible(p, id, index, filter);
			if visibility == .Unavailable || .Sensors not_in filter.hidden
			{
				return visibility;
			}
			geometry: ^scene.Geometry = &p.geometries[p.entities[id].geometry];
			for child, part in geometry.children
			{
				if child.part == u32(overlay.part_a)
				{
					state: scene.State = renderer_effective_state(r, id, i32(part), p.frame.states[index]);
					return renderer_sensor_visibility(state, filter);
				}
			}
			return .Unavailable;
		}
	}
	return .Unavailable;
}

renderer_destruction_effects :: proc(r: ^Renderer, p: ^scene.Scene_Packet, camera: rl.Camera3D, filter: View_Filter, timestep: f32)
{
	if .Overlays in filter.hidden
	{
		return;
	}
	age: f32 = -1;
	if timestep > 0
	{
		for metric in p.frame.metrics
		{
			if metric.kind == .Impact_Tick && metric.value >= 0
			{
				age = f32(f64(p.frame.tick)-metric.value)*timestep;
				break;
			}
		}
	}
	for overlay in p.frame.overlays
	{
		role: Destruction_Overlay = renderer_destruction_overlay(r.presentation, overlay);
		if role == .Diagnostic || renderer_destruction_overlay_visible(r, p, overlay, filter) == .Unavailable
		{
			continue;
		}
		switch role
		{
		case .Diagnostic:
		case .Event, .Flash, .Surface_Contact:
			if age >= 0
			{
				renderer_destruction_burst(r, camera, overlay, age, role);
			}
		case .Charge: renderer_charge_marker(overlay, filter);
		case .Front: renderer_front_marker(overlay, filter);
		case .Breach_Mark: rl.DrawCylinderEx(overlay.a, overlay.b, 0.018, 0.008, 6, rl.Color(precision_breach.MARK_COLOR));
		case .Breach_Selection: rl.DrawCylinderEx(overlay.a, overlay.b, 0.016, 0.016, 6, rl.Color(precision_breach.SELECTION_COLOR));
		}
	}
}

renderer_charge_marker :: proc(overlay: scene.Overlay, filter: View_Filter)
{
	amber: rl.Color = {244, 166, 65, 235};
	rl.DrawSphereEx(overlay.a, overlay.value*0.58, 8, 12, amber);
	rl.DrawCircle3D(overlay.a, overlay.value*1.15, {1, 0, 0}, 90, amber);
	if .Statics not_in filter.hidden
	{
		floor: scene.Vec3 = {overlay.a.x, 0.015, overlay.a.z};
		rl.DrawCircle3D(floor, overlay.value*1.9, {1, 0, 0}, 90, {205, 137, 61, 180});
		rl.DrawLine3D(floor, overlay.a, {205, 137, 61, 130});
	}
}

renderer_front_marker :: proc(overlay: scene.Overlay, filter: View_Filter)
{
	center: f32 = (overlay.a.x+overlay.b.x)*0.5;
	height: f32 = overlay.a.y+0.016;
	near: f32 = overlay.a.z-1.15;
	far: f32 = overlay.a.z-0.025;
	amber: rl.Color = {239, 166, 70, 194};
	rl.DrawLine3D({center, height, far}, {center, min(overlay.b.y, 2.2), far}, amber);
	if .Statics in filter.hidden
	{
		return;
	}
	// earlier recordings store a narrower marker around the same front center
	band: scene.Overlay = moving_front.front_band(center);
	rl.DrawLine3D({center, height, near}, {center, height, far}, amber);
	rl.DrawLine3D({band.a.x, height, near}, {band.b.x, height, near}, {222, 151, 60, 145});
	for edge in ([2]f32{band.a.x, band.b.x})
	{
		rl.DrawLine3D({edge, height, near}, {edge, height, far}, {222, 151, 60, 145});
	}
}

renderer_destruction_burst :: proc(r: ^Renderer, camera: rl.Camera3D, event: scene.Overlay, age: f32, role: Destruction_Overlay)
{
	lifetime: f32;
	#partial switch r.presentation
	{
	case .Blast_Cover: lifetime = blast_cover.DUST_SECONDS;
	case .Moving_Front: lifetime = moving_front.DUST_SECONDS;
	case .Precision_Breach: lifetime = precision_breach.DUST_SECONDS;
	}
	if age >= lifetime
	{
		return;
	}
	gl.DrawRenderBatchActive();
	gl.DisableDepthMask();
	if r.presentation == .Blast_Cover && role != .Surface_Contact && age < blast_cover.FLASH_SECONDS
	{
		flash: presentation.Billboard = blast_cover.flash(event.a, age, event.value);
		rl.BeginBlendMode(.ADDITIVE);
		rl.DrawBillboard(camera, r.impact_sprite, flash.position, flash.size, rl.Color(flash.color));
		rl.EndBlendMode();
	}
	normal: scene.Vec3 = event.b-event.a;
	for index in 0 ..< (0 if role == .Flash else 6)
	{
		particle: presentation.Billboard;
		#partial switch r.presentation
		{
		case .Blast_Cover: particle = blast_cover.dust(event.a, normal, age, event.value, index);
		case .Moving_Front: particle = moving_front.dust(event.a, normal, age, event.value, index);
		case .Precision_Breach: particle = precision_breach.dust(event.a, normal, age, event.value, index);
		}
		rl.DrawBillboard(camera, r.impact_sprite, particle.position, particle.size, rl.Color(particle.color));
	}
	gl.DrawRenderBatchActive();
	gl.EnableDepthMask();
}

renderer_bridge_dust :: proc(sprite: rl.Texture, p: ^scene.Scene_Packet, camera: rl.Camera3D, timestep: f32)
{
	impact: presentation.Impact_Effect_Observation = presentation.impact_effect_observe(p, timestep);
	if impact.impact == .Unavailable
	{
		return;
	}
	gl.DisableDepthMask();
	for overlay in p.frame.overlays
	{
		if overlay.kind != .Contact_Impulse || overlay.value <= 0
		{
			continue;
		}
		impact.point, impact.impulse = overlay.a, overlay.value;
		impact.normal = (overlay.b-overlay.a)/overlay.value;
		effect, available := connectivity.dust_effect(impact);
		if available == .Unavailable
		{
			break;
		}
		for index in 0 ..< connectivity.DUST_COUNT
		{
			particle := connectivity.dust(effect, index);
			rl.DrawBillboard(camera, sprite, particle.position, particle.size, rl.Color(particle.color));
		}
	}
	gl.DrawRenderBatchActive();
	gl.EnableDepthMask();
}

renderer_citadel_effects :: proc(sprite: rl.Texture, p: ^scene.Scene_Packet, camera: rl.Camera3D, timestep: f32)
{
	observation, available := citadel.effect(p, timestep);
	if available == .Unavailable
	{
		return;
	}
	gl.DisableDepthMask();
	rl.BeginBlendMode(.ADDITIVE);
	flash, flash_available := citadel.flash(observation);
	if flash_available == .Available
	{
		rl.DrawBillboard(camera, sprite, flash.position, flash.size, rl.Color(flash.color));
	}
	for index in 0 ..< citadel.SPARK_COUNT
	{
		spark, spark_available := citadel.spark(observation, index);
		if spark_available == .Available
		{
			billboard := spark.billboard;
			rl.DrawLine3D(spark.trail, billboard.position, rl.Color(spark.trail_color));
			rl.DrawBillboard(camera, sprite, billboard.position, billboard.size, rl.Color(billboard.color));
		}
	}
	rl.EndBlendMode();
	for index in 0 ..< citadel.DUST_COUNT
	{
		dust, dust_available := citadel.dust(observation, index);
		if dust_available == .Available
		{
			rl.DrawBillboard(camera, sprite, dust.position, dust.size, rl.Color(dust.color));
		}
	}
	gl.DrawRenderBatchActive();
	gl.EnableDepthMask();
}
