package physics

import math "entasis:math"
import memory "entasis:memory"

import simulation "entasis:internal/simulation"

@(private)
query_sweep_buffer :: #force_inline proc "contextless" (
	hits: []Sweep_Hit,
) -> memory.Buffer(simulation.Sweep_Query_Hit)
{
	if len(hits) == 0
	{
		return {};
	}
	return {
		memory=([^]simulation.Sweep_Query_Hit)(rawptr(&hits[0])),
		length=i32(len(hits)),
		id=memory.BUFFER_CALLER_OWNED_ID,
	};
}

@(private)
sweep_settings_resolve :: proc "contextless" (
	data: ^world_data,
	shape: Shape_Handle,
	velocity_value: Body_Velocity,
	maximum_t: f32,
	settings: Sweep_Settings,
) -> (Sweep_Settings, Status)
{
	if maximum_t < 0
	{
		return {}, .Invalid_Argument;
	}
	if settings.maximum_iteration_count < 0 || settings.minimum_progression < 0 ||
	settings.convergence_threshold < 0
	{
		return {}, .Invalid_Description;
	}
	if settings.maximum_iteration_count > 0
	{
		return settings, .Ok;
	}
	registry := simulation.simulation_shape_registry(&data.simulation);
	bounds, status := simulation.shape_registry_compute_bounds(
		registry, shape, math.quaternion_identity(),
	);
	if status != .Ok
	{
		return {}, status;
	}
	minimum_radius := bounds.maximum_radius - bounds.maximum_angular_expansion;
	size_estimate := max(minimum_radius, bounds.maximum_radius * 0.25);
	minimum_progression_distance := 0.1 * size_estimate;
	convergence_threshold_distance := 1e-5 * size_estimate;
	tangent_velocity := f32(0);
	if maximum_t > 0
	{
		tangent_velocity = min(
			math.vector3_length(velocity_value.angular) * bounds.maximum_radius,
			bounds.maximum_angular_expansion / maximum_t,
		);
	}
	total_velocity := math.vector3_length(velocity_value.linear) + tangent_velocity;
	if total_velocity <= 1e-20
	{
		return {
			minimum_progression=0,
			convergence_threshold=0,
			maximum_iteration_count=25,
		}, .Ok;
	}
	inverse_velocity := 1 / total_velocity;
	return {
		minimum_progression=minimum_progression_distance * inverse_velocity,
		convergence_threshold=convergence_threshold_distance * inverse_velocity,
		maximum_iteration_count=25,
	}, .Ok;
}

// sweep_closest sweeps one registered shape through the world while treating
// world targets as stationary, matching Entasis sweep semantics.
// Not_Found reports no impact
sweep_closest :: proc "contextless" (
	world: ^World,
	shape: Shape_Handle,
	pose_value: Rigid_Pose,
	velocity_value: Body_Velocity,
	maximum_t: f32,
	filter: Query_Filter = {},
	settings: Sweep_Settings = {},
) -> (Sweep_Hit, Status)
{
	data, world_status := query_world_data(world);
	if world_status != .Ok
	{
		return {}, world_status;
	}
	resolved_settings, settings_status := sweep_settings_resolve(
		data, shape, velocity_value, maximum_t, settings,
	);
	if settings_status != .Ok
	{
		return {}, settings_status;
	}
	hits: [1]Sweep_Hit;
	ctx := query_filter_context{filter=filter};
	collector := simulation.Sweep_Query_Collector{
		hits=query_sweep_buffer(hits[:]),
		mode=.Earliest,
		callbacks={
			filter=query_filter_low_level(filter),
			user_context=&ctx,
		},
	};
	status := simulation.simulation_sweep_query(
		&data.simulation,
		shape,
		pose_value,
		velocity_value,
		maximum_t,
		resolved_settings.minimum_progression,
		resolved_settings.convergence_threshold,
		int(resolved_settings.maximum_iteration_count),
		&collector,
		data.pool,
	);
	if status != .Ok
	{
		return {}, status;
	}
	if collector.count == 0
	{
		return {}, .Not_Found;
	}
	return hits[0], .Ok;
}

@(private)
query_sweep_stop_hit :: proc "contextless" (
	user_context: rawptr, _hit: ^simulation.Sweep_Query_Hit, maximum_t: ^f32,
) -> Status
{
	_, _ = user_context, _hit;
	if maximum_t == nil
	{
		return .Invalid_Argument;
	}
	maximum_t^ = 0;
	return .Ok;
}

@(private)
query_sweep_stop_zero :: proc "contextless" (
	user_context: rawptr, _target_id: i32, maximum_t: ^f32,
) -> Status
{
	_, _ = user_context, _target_id;
	if maximum_t == nil
	{
		return .Invalid_Argument;
	}
	maximum_t^ = 0;
	return .Ok;
}

// sweep_query_advanced executes a sweep using a caller-owned low-level
// collector. use it for custom hit callbacks and traversal pruning while
// retaining the facade World
sweep_query_advanced :: proc "contextless" (
	world: ^World,
	shape: Shape_Handle,
	pose_value: Rigid_Pose,
	velocity_value: Body_Velocity,
	maximum_t: f32,
	collector: ^Sweep_Collector,
	settings: Sweep_Settings = {},
) -> Status
{
	data, world_status := query_world_data(world);
	if world_status != .Ok
	{
		return world_status;
	}
	if collector == nil
	{
		return .Invalid_Argument;
	}
	resolved_settings, settings_status := sweep_settings_resolve(
		data, shape, velocity_value, maximum_t, settings,
	);
	if settings_status != .Ok
	{
		return settings_status;
	}
	return simulation.simulation_sweep_query(
		&data.simulation, shape, pose_value, velocity_value, maximum_t,
		resolved_settings.minimum_progression,
		resolved_settings.convergence_threshold,
		int(resolved_settings.maximum_iteration_count), collector, data.pool,
	);
}

// sweep_any returns true on the first permitted impact and stops traversal
// the hit collector uses stack storage. traversal scratch may grow in the World
// pool, and caller callbacks retain their own allocation behavior
sweep_any :: proc "contextless" (
	world: ^World,
	shape: Shape_Handle,
	pose_value: Rigid_Pose,
	velocity_value: Body_Velocity,
	maximum_t: f32,
	filter: Query_Filter = {},
	settings: Sweep_Settings = {},
) -> (bool, Status)
{
	hits: [1]Sweep_Hit;
	ctx := query_filter_context{filter=filter, stop_on_first=true};
	collector := simulation.Sweep_Query_Collector{
		hits=query_sweep_buffer(hits[:]),
		mode=.All,
		callbacks={
			filter=query_filter_low_level(filter),
			hit=query_sweep_stop_hit,
			hit_at_zero=query_sweep_stop_zero,
			user_context=&ctx,
		},
	};
	status := sweep_query_advanced(
		world, shape, pose_value, velocity_value, maximum_t, &collector, settings,
	);
	// only collector overflow after a hit can be collapsed into success.
	// a task or traversal failure before any hit must remain visible
	if status != .Ok && (status != .Capacity_Missing || collector.count == 0)
	{
		return false, status;
	}
	return collector.count > 0, .Ok;
}

// sweep_all writes every permitted impact into caller-owned storage in
// low-level traversal order. the collection order is not canonical
sweep_all :: proc "contextless" (
	world: ^World,
	shape: Shape_Handle,
	pose_value: Rigid_Pose,
	velocity_value: Body_Velocity,
	maximum_t: f32,
	hits: []Sweep_Hit,
	filter: Query_Filter = {},
	settings: Sweep_Settings = {},
) -> (int, Status)
{
	if len(hits) == 0
	{
		found, status := sweep_any(
			world, shape, pose_value, velocity_value, maximum_t, filter, settings,
		);
		if status != .Ok
		{
			return 0, status;
		}
		if found
		{
			return 0, .Capacity_Missing;
		}
		return 0, .Ok;
	}
	ctx := query_filter_context{filter=filter};
	collector := simulation.Sweep_Query_Collector{
		hits=query_sweep_buffer(hits),
		mode=.All,
		callbacks={filter=query_filter_low_level(filter), user_context=&ctx},
	};
	status := sweep_query_advanced(
		world, shape, pose_value, velocity_value, maximum_t, &collector, settings,
	);
	count := collector.count;
	return count, status;
}
