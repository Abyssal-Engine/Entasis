package destruction_tests

import "core:testing"
import destruction "entasis:destruction"

@(test)
fracture_job_budget_includes_normalized_vertex_scratch :: proc (t: ^testing.T)
{
	growth_cases: int;
	for sides: int = 3; sides <= 128; sides += 1
	{
		limits: destruction.Fracture_Limits = jobs_test_limits();
		layout: destruction.Fracture_Job_Layout;
		status: destruction.Fracture_Job_Status;
		layout, status = destruction.fracture_job_layout(2 * sides, sides + 2, 6 * sides, 0, limits);
		if !testing.expect_value(t, status, destruction.Fracture_Job_Status.Ok)
		{
			continue;
		}
		native_bytes: int = 12 * layout.points_per_half + 4 * (layout.faces_per_half + layout.indices_per_half);
		normalized_bytes: int = 24 * layout.points_per_half;
		scratch_span: u64 = destruction.fracture_span_bytes((native_bytes + normalized_bytes + 7) & ~int(7));
		input_span: u64 = destruction.fracture_span_bytes(layout.byte_count);
		testing.expect_value(t, layout.working_bytes, layout.output_bytes + input_span + scratch_span);
		old_span: u64 = destruction.fracture_span_bytes((native_bytes + 7) & ~int(7));
		if scratch_span > old_span
		{
			growth_cases += 1;
			limits.working_bytes = layout.output_bytes + input_span + old_span;
			rejected: destruction.Fracture_Job_Layout;
			rejected_status: destruction.Fracture_Job_Status;
			rejected, rejected_status = destruction.fracture_job_layout(2 * sides, sides + 2, 6 * sides, 0, limits);
			testing.expect_value(t, rejected_status, destruction.Fracture_Job_Status.Capacity_Missing);
			testing.expect_value(t, rejected.byte_count, 0);
		}
		limits.working_bytes = layout.working_bytes;
		admitted: destruction.Fracture_Job_Layout;
		admitted_status: destruction.Fracture_Job_Status;
		admitted, admitted_status = destruction.fracture_job_layout(2 * sides, sides + 2, 6 * sides, 0, limits);
		testing.expect_value(t, admitted_status, destruction.Fracture_Job_Status.Ok);
		testing.expect_value(t, admitted.working_bytes, layout.working_bytes);
	}
	testing.expect(t, growth_cases > 0);
}
