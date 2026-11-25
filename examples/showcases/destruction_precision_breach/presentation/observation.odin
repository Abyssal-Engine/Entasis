package destruction_precision_breach_presentation

import authored "entasis_examples:showcases/destruction_precision_breach"
import scene "entasis_tools:physics/scene"

STATIC_GROUP :: u32(1);

body_group :: proc(inverse_mass: f32) -> u32
{
	return 3 if inverse_mass > 0 else 0;
}

metrics :: proc(c: ^authored.Case) -> [2]scene.Metric
{
	return {
		{.Operation_Index, f64(c.operation_count)},
		{.Breach_Components, f64(c.token_count)},
	};
}
