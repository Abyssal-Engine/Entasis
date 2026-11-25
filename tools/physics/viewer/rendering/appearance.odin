package rendering

import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"
import connectivity "entasis_examples:showcases/destruction_connectivity/presentation"
import slice "entasis_examples:showcases/destruction_slice/presentation"
import citadel "entasis_examples:showcases/destruction_citadel/presentation"
import blast_cover "entasis_examples:showcases/destruction_blast_cover/presentation"
import moving_front "entasis_examples:showcases/destruction_moving_front/presentation"
import precision_breach "entasis_examples:showcases/destruction_precision_breach/presentation"

Appearance :: struct
{
	colors: presentation.Palette,
	light: scene.Vec3,
	atmosphere, projectile_emission: f32,
}

renderer_authored_destruction :: proc "contextless" (showcase: presentation.Showcase) -> scene.Availability
{
	return .Available if showcase == .Blast_Cover || showcase == .Moving_Front || showcase == .Precision_Breach else .Unavailable;
}

renderer_sky :: proc(r: ^Renderer) -> (top, bottom: presentation.Color, available: scene.Availability)
{
	#partial switch r.presentation
	{
	case .Blast_Cover: return blast_cover.SKY_TOP, blast_cover.SKY_BOTTOM, .Available;
	case .Moving_Front: return moving_front.SKY_TOP, moving_front.SKY_BOTTOM, .Available;
	case .Precision_Breach: return precision_breach.SKY_TOP, precision_breach.SKY_BOTTOM, .Available;
	case .Connectivity:
		if r.bridge_style == .Authored
		{
			return connectivity.AUTHORED_SKY_TOP, connectivity.AUTHORED_SKY_BOTTOM, .Available;
		}
	}
	return {}, {}, .Unavailable;
}

renderer_appearance :: proc(r: ^Renderer) -> Appearance
{
	appearance: Appearance = {
		colors={{232.0/255, 155.0/255, 67.0/255, 1}, {0.45, 0.48, 0.52, 1}, {0.98, 0.25, 0.24, 1},
			{185.0/255, 121.0/255, 62.0/255, 1}, {0.85, 0.63, 0.25, 0.3}, {0.93, 0.85, 0.31, 1}},
		light={-0.5, 1, 0.7},
	};
	switch r.presentation
	{
	case .Standard:
	case .Citadel:
		appearance = {citadel.PALETTE, citadel.LIGHT, citadel.ATMOSPHERE, citadel.PROJECTILE_EMISSION};
	case .Slice:
		appearance.colors[1] = slice.FLOOR_COLOR;
		appearance.atmosphere = slice.ATMOSPHERE;
	case .Connectivity:
		appearance.colors = connectivity.palette(r.bridge_style);
		if r.bridge_style == .Authored
		{
			appearance.light = connectivity.LIGHT;
			appearance.atmosphere = connectivity.ATMOSPHERE;
			appearance.projectile_emission = connectivity.PROJECTILE_EMISSION;
		}
	case .Blast_Cover: appearance = {blast_cover.PALETTE, blast_cover.LIGHT, blast_cover.ATMOSPHERE, 0};
	case .Moving_Front: appearance = {moving_front.PALETTE, moving_front.LIGHT, moving_front.ATMOSPHERE, 0};
	case .Precision_Breach: appearance = {precision_breach.PALETTE, precision_breach.LIGHT, precision_breach.ATMOSPHERE, 0};
	}
	return appearance;
}
