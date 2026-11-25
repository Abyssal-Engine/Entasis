package presentation

import "core:math"
import scene "entasis_tools:physics/scene"

Impact_Effect_Observation :: struct
{
	impact: scene.Availability,
	age, impulse: f32,
	point, normal: scene.Vec3,
	cuts: int,
}

impact_effect_observe :: proc(p: ^scene.Scene_Packet, timestep: f32) -> Impact_Effect_Observation
{
	observation: Impact_Effect_Observation;
	impact_tick: f64 = -1;
	for metric in p.frame.metrics
	{
		#partial switch metric.kind
		{
		case .Impact_Tick: impact_tick = metric.value;
		case .Operation_Index: observation.cuts = int(metric.value);
		}
	}
	if impact_tick < 0 || timestep <= 0
	{
		return observation;
	}
	for overlay in p.frame.overlays
	{
		if overlay.kind != .Contact_Impulse || overlay.value <= 0
		{
			continue;
		}
		direction: scene.Vec3 = overlay.b-overlay.a;
		length: f32 = math.sqrt(direction.x*direction.x+direction.y*direction.y+direction.z*direction.z);
		if length <= 0
		{
			continue;
		}
		observation.impact = .Available;
		observation.age = f32((f64(p.frame.tick)-impact_tick)*f64(timestep));
		observation.point, observation.normal = overlay.a, direction/length;
		observation.impulse = overlay.value;
		break;
	}
	return observation;
}

impact_effect_noise :: proc(index: int, seed: f32) -> f32
{
	value: f32 = math.sin(f32(index)*12.9898+seed*78.233)*43758.5453;
	return value-math.floor(value);
}
