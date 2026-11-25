package destruction_moving_front_presentation

import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"

DUST_SECONDS :: f32(0.57);

dust :: proc(point, normal: scene.Vec3, age, released: f32, index: int) -> presentation.Billboard
{
	remaining: f32 = 1-age/DUST_SECONDS;
	noise :: presentation.impact_effect_noise;
	drift: scene.Vec3 = {(noise(index, 8)-0.5)*1.5, (noise(index, 10)-0.5)*0.5, noise(index, 9)*0.3};
	position: scene.Vec3 = point+normal*(0.10+age*0.48)+drift*(0.62+age);
	size: f32 = (0.24+noise(index, 11)*0.34)*(1+age*1.25);
	alpha: u8 = u8((35+min(released, 3)*8)*remaining*remaining);
	return {position, size, {173, 152, 128, alpha}};
}
