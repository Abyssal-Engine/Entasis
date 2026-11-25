// the live demo button and recorded automation use the same world-plane program
package destruction_slice

import math "entasis:math"

import core_math "core:math"
import physics "entasis:physics"

case_demo_slice :: proc (c: ^Case, ordinal: int, scratch_budget: u64 = max(u64),
	admission: ^Case_Admission = nil) -> physics.Status
{
	case_admission_clear(admission);
	if ordinal < 0
	{
		return .Invalid_Argument;
	}
	normal: physics.Vector3 = {0.25, 1, 0.32};
	tangent: physics.Vector3 = {1, -0.25, 0};
	point: physics.Vector3 = {0, f32(2 + 3 * (ordinal % 3)), 0};
	if (ordinal / 3) & 1 != 0
	{
		normal = {1, 0.17, 0.32};
		tangent = {-0.17, 1, 0};
		point = {f32(-3 + 3 * (ordinal % 3)), 5, 0};
	}
	normal = math.vector3_scale(normal, 1 / core_math.sqrt(math.vector3_dot(normal, normal)));
	tangent = math.vector3_scale(tangent, 1 / core_math.sqrt(math.vector3_dot(tangent, tangent)));
	request: Slice_Request = {normal=normal, offset=f64(math.vector3_dot(normal, point)) + 0.037,
		tangent=tangent, minimum=-14, maximum=14};
	return case_request_slice(c, &request, scratch_budget=scratch_budget, admission=admission);
}

// one real simulation step per call. six attempts start at tick 30 and repeat
// every 90 ticks. misses or exhausted gesture capacity still consume an attempt
case_scripted_step :: proc (c: ^Case, step_budget: u64 = max(u64), admission: ^Case_Admission = nil) -> physics.Status
{
	case_admission_clear(admission);
	remaining: u64 = step_budget;
	if c.scripted_ordinal < 6 && c.tick + 1 >= 30 + 90 * c.scripted_ordinal
	{
		before: u64;
		if remaining != max(u64)
		{
			before = case_path_admitted_bytes(c);
		}
		result: Case_Admission;
		status: physics.Status = case_demo_slice(c, c.scripted_ordinal, remaining, &result);
		if result.outcome == .Budget_Exceeded ||
			(result.outcome == .Out_Of_Memory && (remaining != max(u64) || admission != nil))
		{
			if admission != nil
			{
				admission^ = result;
			}
			return status;
		}
		if remaining != max(u64)
		{
			remaining = case_remaining_bytes(remaining, case_path_admitted_bytes(c)-before);
		}
		c.scripted_ordinal += 1;
		if status != .Ok && status != .Not_Found && status != .Capacity_Missing
		{
			return status;
		}
	}
	return case_step(c, remaining, admission);
}
