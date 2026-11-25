package destruction_precision_breach_presentation

import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"

DUST_SECONDS :: f32(0.39);
MARK_COLOR :: presentation.Color{31, 30, 34, 255};
SELECTION_COLOR :: presentation.Color{227, 163, 81, 236};

dust :: proc(point, normal: scene.Vec3, age, damage: f32, index: int) -> presentation.Billboard
{
	remaining: f32 = 1-age/DUST_SECONDS;
	noise :: presentation.impact_effect_noise;
	drift: scene.Vec3 = {noise(index, 12)-0.5, noise(index, 13)-0.64, noise(index, 14)-0.5};
	position: scene.Vec3 = point+normal*(0.055+age*0.62)+drift*(0.30+age*0.56);
	size: f32 = (0.11+noise(index, 15)*0.12)*(1+age);
	alpha: u8 = u8((40+min(damage, 2)*7)*remaining*remaining);
	return {position, size, {195, 176, 150, alpha}};
}
