package destruction_moving_front_presentation

import authored "entasis_examples:showcases/destruction_moving_front"
import scene "entasis_tools:physics/scene"

import destruction "entasis:destruction"

STATIC_GROUP :: u32(1);

body_group :: proc(members: []destruction.Chunk_ID) -> u32
{
	return 0 if len(members) > 1 || members[0] == 0 else 3;
}

metrics :: proc(c: ^authored.Case) -> [4]scene.Metric
{
	return {
		{.Operation_Index, f64(c.operation_count)},
		{.Front_Position, f64(c.front_position)},
		{.Front_Direction, f64(c.front_direction)},
		{.Front_Advancing, 1 if c.front_motion == .Advancing else 0},
	};
}

front_band :: proc(position: f32) -> scene.Overlay
{
	return {kind=.Bounds, entity_a=scene.NO_ENTITY, entity_b=scene.NO_ENTITY, part_a=-1, part_b=-1,
		a={position-f32(2.2), 0, -0.35}, b={position+f32(2.2), 5.4, 2.05}};
}
