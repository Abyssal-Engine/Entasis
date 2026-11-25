package destruction_citadel_presentation

import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"
import "core:math"

SPARK_COUNT :: 24;
DUST_COUNT :: 48;
LIGHT :: scene.Vec3{-0.35, 1, -0.8};
ATMOSPHERE :: f32(1);
PROJECTILE_EMISSION :: f32(0.85);

effect :: proc(p: ^scene.Scene_Packet, timestep: f32) -> (presentation.Impact_Effect_Observation, scene.Availability)
{
	observation: presentation.Impact_Effect_Observation = presentation.impact_effect_observe(p, timestep);
	return observation, .Available if observation.impact == .Available && observation.age >= 0 && observation.age <= 4.5 else .Unavailable;
}

flash :: proc(observation: presentation.Impact_Effect_Observation) -> (presentation.Billboard, scene.Availability)
{
	age: f32 = observation.age;
	if age >= 0.24
	{
		return {}, .Unavailable;
	}
	alpha: u8 = u8(210*math.exp(-age*18));
	return {observation.point+observation.normal*0.12,
		8*(1+age*3), {255, 191, 101, alpha}}, .Available;
}

spark :: proc(observation: presentation.Impact_Effect_Observation, index: int) -> (presentation.Spark, scene.Availability)
{
	age: f32 = observation.age;
	life: f32 = 0.45+presentation.impact_effect_noise(index, 1)*0.8;
	if age >= life
	{
		return {}, .Unavailable;
	}
	velocity: scene.Vec3 = observation.normal*(3+presentation.impact_effect_noise(index, 2)*5)+
		scene.Vec3{(presentation.impact_effect_noise(index, 3)-0.5)*13, 2+presentation.impact_effect_noise(index, 4)*8, (presentation.impact_effect_noise(index, 5)-0.5)*13};
	position: scene.Vec3 = observation.point+velocity*age+scene.Vec3{0, -4.9*age*age, 0};
	alpha: u8 = u8(220*(1-age/life));
	return {position-velocity*0.018, {255, 174, 64, alpha}, {position, 0.13, {255, 213, 132, alpha}}}, .Available;
}

dust :: proc(observation: presentation.Impact_Effect_Observation, index: int) -> (presentation.Billboard, scene.Availability)
{
	delay: f32 = presentation.impact_effect_noise(index, 6)*0.18;
	life: f32 = 2.2+presentation.impact_effect_noise(index, 7)*2.1;
	elapsed: f32 = observation.age-delay;
	if elapsed <= 0 || elapsed >= life
	{
		return {}, .Unavailable;
	}
	velocity: scene.Vec3 = observation.normal*(0.8+presentation.impact_effect_noise(index, 8)*2)+
		scene.Vec3{(presentation.impact_effect_noise(index, 9)-0.5)*8, 1+presentation.impact_effect_noise(index, 10)*4, (presentation.impact_effect_noise(index, 11)-0.5)*8};
	position: scene.Vec3 = observation.point+velocity*(1-math.exp(-elapsed))*1.7+scene.Vec3{0, elapsed*0.45, 0};
	fade: f32 = min(1, elapsed*6)*(1-elapsed/life);
	alpha: u8 = u8(42*fade*fade);
	return {position, (1.2+presentation.impact_effect_noise(index, 12)*1.6)*(1+elapsed*0.75),
		{160, 146, 126, alpha}}, .Available;
}
