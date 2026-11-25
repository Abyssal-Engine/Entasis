package large_world_precision

import workload "entasis_tools:benchmark/workload"

import "core:math"
import physics "entasis:physics"

precision_close :: #force_inline proc "contextless" (
	a, b, tolerance: f64,
) -> Precision_Admission
{
	if math.abs(a-b) <= tolerance
	{
		return .Accepted;
	}
	return .Rejected;
}

precision_global_close :: #force_inline proc "contextless" (
	a, b: physics.Global_Position,
	tolerance: f64,
) -> Precision_Admission
{
	if precision_close(a.x, b.x, tolerance) == .Accepted &&
		precision_close(a.y, b.y, tolerance) == .Accepted &&
		precision_close(a.z, b.z, tolerance) == .Accepted
	{
		return .Accepted;
	}
	return .Rejected;
}

precision_vector_close :: #force_inline proc "contextless" (
	a, b: physics.Vector3,
	tolerance: f64,
) -> Precision_Admission
{
	if precision_close(f64(a.x), f64(b.x), tolerance) == .Accepted &&
		precision_close(f64(a.y), f64(b.y), tolerance) == .Accepted &&
		precision_close(f64(a.z), f64(b.z), tolerance) == .Accepted
	{
		return .Accepted;
	}
	return .Rejected;
}

validate_initial_placement :: proc(owner: ^Benchmark_Owner) -> workload.Benchmark_Result
{
	for handle, index in owner.bodies
	{
		global, global_status := candidate_body_global_position(owner, handle);
		if global_status != .Ok
		{
			return {status=.Fixture_Failed, physics_status=global_status};
		}
		expected := owner.expected_global_positions[index];
		if precision_close(global.x, expected.x, POSITION_TOLERANCE) != .Accepted ||
			precision_close(global.y, expected.y, POSITION_TOLERANCE) != .Accepted ||
			precision_close(global.z, expected.z, POSITION_TOLERANCE) != .Accepted
		{
			return {status=.Fixture_Failed};
		}
	}
	return {status=.Ok};
}

compact_validate_positions :: proc(
	owner: ^Benchmark_Owner,
	sample: ^workload.Benchmark_Sample,
) -> workload.Benchmark_Result
{
	o := owner.options;
	radius := math.sqrt(
		o.shape_size[0]*o.shape_size[0] +
		o.shape_size[1]*o.shape_size[1] +
		o.shape_size[2]*o.shape_size[2],
	)/2;
	x_limit := max(
		o.container_size[0]/2+o.layout_scale/2,
		f32(o.grid[0]-1)*o.spacing[0]/2,
	) + radius;
	z_limit := max(
		o.container_size[2]/2+o.layout_scale/2,
		f32(o.grid[2]-1)*o.spacing[2]/2,
	) + radius;
	y_limit := 2*max(
		o.container_size[1],
		o.spawn_height+f32(o.grid[1]-1)*o.spacing[1],
	) + radius;
	for global in owner.exported_global_positions
	{
		x := global.x-owner.frame.origin.x;
		y := global.y-owner.frame.origin.y;
		z := global.z-owner.frame.origin.z;
		if math.is_nan(x) || math.is_inf(x, 0) ||
			math.is_nan(y) || math.is_inf(y, 0) ||
			math.is_nan(z) || math.is_inf(z, 0)
		{
			sample.invalid_transform_count += 1;
			continue;
		}
		if y < min(f64(0), f64(o.spawn_height-o.shape_size[1]))
		{
			sample.below_floor_count += 1;
		}
		if math.abs(x) > f64(x_limit) || math.abs(z) > f64(z_limit) || y > f64(y_limit)
		{
			sample.out_of_bounds_count += 1;
		}
	}
	if sample.invalid_transform_count != 0 || sample.below_floor_count != 0
	{
		return {status=.Validation_Failed};
	}
	return {status=.Ok};
}

benchmark_validate :: proc(
	owner: ^Benchmark_Owner,
	sample: ^workload.Benchmark_Sample,
) -> workload.Benchmark_Result
{
	stats, status := physics.world_stats(&owner.world);
	if status != .Ok
	{
		return {status=.Validation_Failed, physics_status=status};
	}
	sample.stats = stats;
	profile := precision_profile(owner.precision_case);
	expected_step_index := u64(MEASURED_STEPS);
	if profile.fixture == .Query_Local || profile.fixture == .Query_Spanning
	{
		expected_step_index = 0;
	}
	if stats.step_index != expected_step_index ||
		stats.active_bodies+stats.sleeping_bodies != profile.body_count ||
		stats.statics != profile.static_count ||
		stats.registered_shapes != owner.registered_shapes
	{
		return {status=.Validation_Failed};
	}
	maintenance_interval := precision_case_maintenance_interval(owner.precision_case);
	expected_maintenance_count := 0;
	if maintenance_interval != 0
	{
		expected_maintenance_count = MEASURED_STEPS / maintenance_interval;
	}
	if owner.maintenance_count != expected_maintenance_count
	{
		return {status=.Validation_Failed};
	}
	switch profile.fixture
	{
		case .Compact: return compact_validate_positions(owner, sample);
		case .Crossing: return crossing_validate(owner, sample);
		case .Query_Local: return query_local_validate(owner, sample);
		case .Distributed, .Query_Spanning:
			when PRECISION_NATIVE_GLOBAL
			{
				if profile.fixture == .Distributed
				{
					return distributed_global_validate(owner, sample);
				}
				return global_spanning_validate(owner);
			}
			else
			{
				unreachable();
			}
	}
	unreachable();
}
