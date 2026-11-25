package destruction_blast_cover_presentation

import authored "entasis_examples:showcases/destruction_blast_cover"
import scene "entasis_tools:physics/scene"

STATIC_GROUP :: u32(1);
CHARGE_RADIUS :: f32(0.2);

body_group :: proc(source: u64) -> u32
{
	return 0 if source == 0 else (2 if source == 1 else 4);
}

metrics :: proc(c: ^authored.Case) -> ([4]scene.Metric, int)
{
	rows: [4]scene.Metric = {
		0={.Operation_Index, f64(c.operation_count)},
		1={.Blast_Charge_Strength, f64(c.strength)},
	};
	if c.operation_count == 0
	{
		return rows, 2;
	}
	rows[2] = {.Blast_Target_A_Exposure, f64(c.last_exposure[1])};
	rows[3] = {.Blast_Target_B_Exposure, f64(c.last_exposure[2])};
	return rows, len(rows);
}

charge_marker :: proc(c: ^authored.Case) -> scene.Overlay
{
	return {kind=.Sphere_Volume, entity_a=scene.NO_ENTITY, entity_b=scene.NO_ENTITY,
		part_a=-1, part_b=-1, a={c.charge.x, c.charge.y, c.charge.z}, value=CHARGE_RADIUS};
}
