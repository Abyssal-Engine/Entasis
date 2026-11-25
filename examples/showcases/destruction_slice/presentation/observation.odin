package destruction_slice_presentation

import authored "entasis_examples:showcases/destruction_slice"
import scene "entasis_tools:physics/scene"

metrics :: proc(c: ^authored.Case) -> [2]scene.Metric
{
	return {{.Operation_Index, f64(c.cut_count)}, {.Destruction_Pieces, f64(c.body_count-1)}};
}
