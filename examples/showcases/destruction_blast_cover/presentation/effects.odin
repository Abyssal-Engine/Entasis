package destruction_blast_cover_presentation

import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"

DUST_SECONDS :: f32(0.64);
FLASH_SECONDS :: f32(0.13);

flash :: proc(point: scene.Vec3, age, strength: f32) -> presentation.Billboard
{
	remaining: f32 = 1-age/FLASH_SECONDS;
	size: f32 = (0.56+0.012*min(strength, 32))*(1+age*4);
	return {point, size, {255, 183, 88, u8(218*remaining*remaining)}};
}

dust :: proc(point, normal: scene.Vec3, age, strength: f32, index: int) -> presentation.Billboard
{
	remaining: f32 = 1-age/DUST_SECONDS;
	noise :: presentation.impact_effect_noise;
	drift: scene.Vec3 = normal*0.31+scene.Vec3{noise(index, 3)-0.5, 0.14+noise(index, 5)*0.36, noise(index, 4)-0.5};
	position: scene.Vec3 = point+drift*(0.45+age*2.3);
	size: f32 = (0.20+noise(index, 6)*0.31)*(1+age*1.4);
	alpha: u8 = u8((33+min(strength, 32))*remaining*remaining);
	return {position, size, {177, 151, 122, alpha}};
}
