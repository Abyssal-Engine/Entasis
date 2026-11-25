package shape_mixed_bounds

import "core:math"
import physics "entasis:physics"

benchmark_vector_length :: #force_inline proc "contextless" (value: physics.Vector3) -> f32
{
	return math.sqrt(value.x * value.x + value.y * value.y + value.z * value.z);
}

benchmark_vector_normalize :: #force_inline proc "contextless" (
	value: physics.Vector3,
) -> physics.Vector3
{
	inverse_length := 1 / benchmark_vector_length(value);
	return {
		value.x * inverse_length,
		value.y * inverse_length,
		value.z * inverse_length,
	};
}

benchmark_quaternion_axis_angle :: #force_inline proc "contextless" (
	axis: physics.Vector3,
	angle: f32,
) -> physics.Quaternion
{
	half_angle := f64(angle) * 0.5;
	sine := math.sin(half_angle);
	return {
		f32(f64(axis.x) * sine),
		f32(f64(axis.y) * sine),
		f32(f64(axis.z) * sine),
		f32(math.cos(half_angle)),
	};
}

benchmark_angular_bounds_expansion :: #force_inline proc "contextless" (
	angular_speed, dt, maximum_radius, maximum_angular_expansion: f32,
) -> f32
{
	angle := min(angular_speed * dt, f32(math.PI / 3));
	angle_squared := angle * angle;
	angle_fourth := angle_squared * angle_squared;
	angle_sixth := angle_fourth * angle_squared;
	cosine_minus_one :=
		angle_squared * (-1.0 / 2.0) +
		angle_fourth * (1.0 / 24.0) -
		angle_sixth * (1.0 / 720.0);
	return min(
		maximum_angular_expansion,
		math.sqrt(max(0, -2 * maximum_radius * maximum_radius * cosine_minus_one)),
	);
}

benchmark_motion_bounds_expansion :: #force_inline proc "contextless" (
	linear_velocity, angular_velocity: physics.Vector3,
	dt, maximum_radius, maximum_angular_expansion, maximum_allowed_expansion: f32,
) -> (minimum, maximum: physics.Vector3)
{
	linear_displacement := physics.Vector3{
		linear_velocity.x * dt,
		linear_velocity.y * dt,
		linear_velocity.z * dt,
	};
	angular_expansion := benchmark_angular_bounds_expansion(
		benchmark_vector_length(angular_velocity),
		dt,
		maximum_radius,
		maximum_angular_expansion,
	);
	minimum = {
		max(-maximum_allowed_expansion, min(f32(0), linear_displacement.x) - angular_expansion),
		max(-maximum_allowed_expansion, min(f32(0), linear_displacement.y) - angular_expansion),
		max(-maximum_allowed_expansion, min(f32(0), linear_displacement.z) - angular_expansion),
	};
	maximum = {
		min(maximum_allowed_expansion, max(f32(0), linear_displacement.x) + angular_expansion),
		min(maximum_allowed_expansion, max(f32(0), linear_displacement.y) + angular_expansion),
		min(maximum_allowed_expansion, max(f32(0), linear_displacement.z) + angular_expansion),
	};
	return;
}

benchmark_f32_status :: #force_inline proc "contextless" (value: f32) -> Case_Status
{
	if transmute(u32)value & 0x7f80_0000 == 0x7f80_0000
	{
		return .Validation_Failed;
	}
	return .Ok;
}

benchmark_compare :: #force_inline proc "contextless" (a, b: f32) -> Case_Status
{
	if abs(a - b) <= BOUND_TOLERANCE * max(f32(1), max(abs(a), abs(b)))
	{
		return .Ok;
	}
	return .Validation_Failed;
}

benchmark_validate_bounds :: proc(
	owner: ^Benchmark_Simulation_Owner,
	counters: ^Bounds_Counters,
) -> Case_Status
{
	if owner == nil || owner.state != .Ready || counters == nil
	{
		return .Invalid_Argument;
	}
	counters^ = {};
	view, view_status := physics.active_body_view(&owner.world);
	if view_status != .Ok || view.count != owner.body_count
	{
		return .Validation_Failed;
	}
	for body_index in 0 ..< view.count
	{
		type_id: int = benchmark_body_index(owner.layout, owner.body_count, body_index) % SHAPE_TYPE_COUNT;
		collidable := &view.collidables[body_index];
		if collidable.shape != owner.shapes[type_id]
		{
			counters.mismatched_bounds_count += 1;
			continue;
		}
		counters.shape_type_mask |= u32(1) << u32(type_id);
		actual, actual_status := physics.body_bounds(&owner.world, view.handles[body_index]);
		if actual_status != .Ok
		{
			return .Validation_Failed;
		}
		if benchmark_f32_status(actual.min.x) != .Ok || benchmark_f32_status(actual.min.y) != .Ok ||
			benchmark_f32_status(actual.min.z) != .Ok || benchmark_f32_status(actual.max.x) != .Ok ||
			benchmark_f32_status(actual.max.y) != .Ok || benchmark_f32_status(actual.max.z) != .Ok ||
			actual.min.x > actual.max.x || actual.min.y > actual.max.y ||
			actual.min.z > actual.max.z
		{
			counters.invalid_bounds_count += 1;
			continue;
		}

		motion := view.dynamics[body_index].motion;
		bounds, bounds_status := physics.shape_bounds(
			&owner.world,
			collidable.shape,
			motion.pose.orientation,
		);
		if bounds_status != .Ok
		{
			return .Validation_Failed;
		}
		angular_expansion := benchmark_angular_bounds_expansion(
			benchmark_vector_length(motion.velocity.angular),
			TIMESTEP_DURATION,
			bounds.maximum_radius,
			bounds.maximum_angular_expansion,
		);
		margin := clamp(
			benchmark_vector_length(motion.velocity.linear) * TIMESTEP_DURATION + angular_expansion,
			collidable.minimum_speculative_margin,
			collidable.maximum_speculative_margin,
		);
		maximum_allowed_expansion := margin;
		if collidable.continuity.mode != .Discrete
		{
			maximum_allowed_expansion = f32(math.F32_MAX);
		}
		minimum_expansion, maximum_expansion := benchmark_motion_bounds_expansion(
			motion.velocity.linear,
			motion.velocity.angular,
			TIMESTEP_DURATION,
			bounds.maximum_radius,
			bounds.maximum_angular_expansion,
			maximum_allowed_expansion,
		);
		expected_min := physics.Vector3{
			motion.pose.position.x + bounds.min.x + minimum_expansion.x,
			motion.pose.position.y + bounds.min.y + minimum_expansion.y,
			motion.pose.position.z + bounds.min.z + minimum_expansion.z,
		};
		expected_max := physics.Vector3{
			motion.pose.position.x + bounds.max.x + maximum_expansion.x,
			motion.pose.position.y + bounds.max.y + maximum_expansion.y,
			motion.pose.position.z + bounds.max.z + maximum_expansion.z,
		};
		if benchmark_compare(actual.min.x, expected_min.x) != .Ok ||
			benchmark_compare(actual.min.y, expected_min.y) != .Ok ||
			benchmark_compare(actual.min.z, expected_min.z) != .Ok ||
			benchmark_compare(actual.max.x, expected_max.x) != .Ok ||
			benchmark_compare(actual.max.y, expected_max.y) != .Ok ||
			benchmark_compare(actual.max.z, expected_max.z) != .Ok ||
			benchmark_compare(collidable.speculative_margin, margin) != .Ok
		{
			counters.mismatched_bounds_count += 1;
		}
		counters.body_count += 1;
	}
	if counters.body_count != owner.body_count || counters.invalid_bounds_count != 0 ||
		counters.mismatched_bounds_count != 0 ||
		counters.shape_type_mask != (u32(1) << u32(min(owner.body_count, SHAPE_TYPE_COUNT))) - 1
	{
		return .Validation_Failed;
	}
	return .Ok;
}
