package destruction_connectivity_presentation

import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"

DUST_COUNT :: 8;
LIGHT :: scene.Vec3{-0.35, 1, -0.8};
ATMOSPHERE :: f32(1);
PROJECTILE_EMISSION :: f32(0.85);

Dust :: struct
{
	impact: presentation.Impact_Effect_Observation,
	color: presentation.Color,
}

dust_effect :: proc(impact: presentation.Impact_Effect_Observation) -> (Dust, scene.Availability)
{
	lifetime: f32 : 0.48;
	if impact.impact == .Unavailable || impact.age < 0 || impact.age >= lifetime
	{
		return {}, .Unavailable;
	}
	age: f32 = impact.age;
	remaining: f32 = 1-age/lifetime;
	strength: f32 = min(1, impact.impulse/350);
	alpha: u8 = u8(69*strength*min(1, age*30)*remaining*remaining);
	color: presentation.Color = {174, 162, 145, alpha};
	return {impact, color}, .Available;
}

dust :: proc(effect: Dust, index: int) -> presentation.Billboard
{
	impact: presentation.Impact_Effect_Observation = effect.impact;
	age: f32 = impact.age;
	variation: scene.Vec3 = {presentation.impact_effect_noise(index, 2)-0.5, presentation.impact_effect_noise(index, 3), presentation.impact_effect_noise(index, 4)-0.5};
	drift: scene.Vec3 = impact.normal*(0.22+0.18*presentation.impact_effect_noise(index, 5))+variation*0.26;
	position: scene.Vec3 = impact.point+impact.normal*0.08+drift*(0.22+age);
	size: f32 = (0.18+0.24*presentation.impact_effect_noise(index, 6))*(1+age*1.4);
	return {position, size, effect.color};
}
