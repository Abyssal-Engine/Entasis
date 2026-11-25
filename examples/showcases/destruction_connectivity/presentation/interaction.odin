package destruction_connectivity_presentation

import "core:fmt"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import presentation "entasis_tools:physics/presentation"

AIM_RING_RADIUS :: f32(6);
AIM_POINT_RADIUS :: f32(1.5);
CUE_SECONDS :: f32(0.28);

Cue_Marker :: struct
{
	color: presentation.Color,
	radius: f32,
}

aim_color :: proc(state: connectivity.Target_State) -> presentation.Color
{
	#partial switch state
	{
	case .Fixed: return {142, 159, 170, 255};
	case .Miss: return {221, 232, 236, 255};
	}
	return {255, 211, 104, 255};
}

cue_marker :: proc(elapsed: f32) -> Cue_Marker
{
	return {{255, 225, 156, u8(255*(1-elapsed/CUE_SECONDS))}, 8+18*elapsed/CUE_SECONDS};
}

target_text :: proc(target: connectivity.Target, buffer: []u8) -> string
{
	switch target.state
	{
	case .Fixed: return fmt.bprintf(buffer, "Target  /  %s  /  Fixed", target.name);
	case .Loose: return fmt.bprintf(buffer, "Target  /  %s  /  Loose", target.name);
	case .Supported: return fmt.bprintf(buffer, "Target  /  %s  /  Mortar %.0f%%", target.name, target.integrity*100);
	case .Miss: return "Target  /  —";
	}
	unreachable();
}
