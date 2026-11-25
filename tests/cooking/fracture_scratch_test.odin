package cooking_tests

import "core:testing"
import cooking "entasis:cooking"

@(test)
offline_recipe_budget_includes_normalized_vertex_scratch :: proc (t: ^testing.T)
{
	growth_cases: int;
	for sides: int = 3; sides <= 128; sides += 1
	{
		layout: cooking.Fracture_Recipe_Cut_Layout;
		status: cooking.Fracture_Recipe_Status;
		layout, status = cooking.fracture_recipe_cut_layout(2 * sides, sides + 2, 6 * sides, recipe_test_limits());
		if !testing.expect_value(t, status, cooking.Fracture_Recipe_Status.Ok)
		{
			continue;
		}
		// native f32 points, f64 normalized vertices, and i32 face/ring scratch
		// share one rounded pool span. reuse across halves is not double charged
		native_bytes: int = 12 * layout.points + 4 * (layout.faces + layout.indices);
		normalized_bytes: int = 24 * layout.points;
		scratch_span: u64 = cooking.fracture_recipe_span((native_bytes + normalized_bytes + 7) & ~int(7));
		topology_span: u64 = cooking.fracture_recipe_span(layout.words * 8);
		testing.expect_value(t, layout.working_bytes, layout.output_bytes + topology_span + scratch_span);
		if scratch_span > cooking.fracture_recipe_span((native_bytes + 7) & ~int(7))
		{
			growth_cases += 1;
		}
	}
	testing.expect(t, growth_cases > 0);
}
