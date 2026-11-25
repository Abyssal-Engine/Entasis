package destruction_citadel_presentation

import authored "entasis_examples:showcases/destruction_citadel"
import scene "entasis_tools:physics/scene"

metrics :: proc(c: ^authored.Case) -> [3]scene.Metric
{
	return {
		{.Operation_Index, f64(c.cut_count)},
		{.Destruction_Pieces, f64(c.current_leaf_count)},
		{.Impact_Tick, f64(c.impact_tick) if c.impact_tick > 0 else -1},
	};
}

impact_overlay :: proc(c: ^authored.Case) -> (scene.Overlay, scene.Availability)
{
	if c.impact_tick <= 0
	{
		return {}, .Unavailable;
	}
	point: scene.Vec3 = {c.impact_position.x, c.impact_position.y, c.impact_position.z};
	normal: scene.Vec3 = {c.impact_normal.x, c.impact_normal.y, c.impact_normal.z};
	return {kind=.Contact_Impulse, entity_a=scene.NO_ENTITY, entity_b=scene.NO_ENTITY,
		part_a=-1, part_b=-1, a=point, b=point+normal*c.impact_impulse, value=c.impact_impulse}, .Available;
}
