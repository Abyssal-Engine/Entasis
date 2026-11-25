package physics

import memory "entasis:memory"

import simulation "entasis:internal/simulation"

@(private)
query_context_ray_execute :: proc "contextless" (
	data: ^query_context_data, ray_value: Ray, hits: []Ray_Hit,
	filter: Query_Filter, mode: simulation.Query_Collection_Mode, early_out: Query_Early_Out,
) -> (int, Status)
{
	ctx: query_filter_context = query_filter_context{filter=filter, stop_on_first=early_out == .Enabled};
	collector: simulation.Ray_Query_Collector;
	callbacks: simulation.Ray_Query_Callbacks = simulation.Ray_Query_Callbacks{filter=query_filter_low_level(filter), user_context=&ctx};
	if early_out == .Enabled
	{
		callbacks.hit = query_ray_stop_on_first;
	}
	status: Status = simulation.ray_query_collector_initialize(&collector, query_ray_buffer(hits), mode, callbacks);
	if status != .Ok
	{
		return 0, status;
	}
	status = simulation.simulation_ray_query(&data.world.simulation, ray_value, &collector, data.pool);
	return collector.count, status;
}

@(private)
query_context_sweep_execute :: proc "contextless" (
	data: ^query_context_data, shape: Shape_Handle, pose_value: Rigid_Pose,
	velocity_value: Body_Velocity, maximum_t: f32, hits: []Sweep_Hit,
	filter: Query_Filter, settings: Sweep_Settings, mode: simulation.Query_Collection_Mode, early_out: Query_Early_Out,
) -> (int, Status)
{
	resolved: Sweep_Settings;
	settings_status: Status;
	resolved, settings_status = sweep_settings_resolve(data.world, shape, velocity_value, maximum_t, settings);
	if settings_status != .Ok
	{
		return 0, settings_status;
	}
	ctx: query_filter_context = query_filter_context{filter=filter};
	collector: simulation.Sweep_Query_Collector = simulation.Sweep_Query_Collector{hits=query_sweep_buffer(hits), mode=mode,
		callbacks={filter=query_filter_low_level(filter), user_context=&ctx}};
	if early_out == .Enabled
	{
		collector.callbacks.hit = query_sweep_stop_hit;
		collector.callbacks.hit_at_zero = query_sweep_stop_zero;
	}
	status: Status = simulation.simulation_sweep_query(&data.world.simulation, shape, pose_value, velocity_value, maximum_t,
		resolved.minimum_progression, resolved.convergence_threshold, int(resolved.maximum_iteration_count), &collector, data.pool);
	return collector.count, status;
}

@(private)
query_context_overlap_execute :: proc "contextless" (
	data: ^query_context_data, shape: Shape_Handle, pose_value: Rigid_Pose, hits: []Overlap_Hit, filter: Query_Filter,
) -> (int, Status)
{
	temporary: [1]Overlap_Hit;
	output: []Overlap_Hit = hits;
	if len(output) == 0
	{
		output = temporary[:];
	}
	ctx: query_filter_context = query_filter_context{filter=filter};
	collector: simulation.Overlap_Query_Collector = simulation.Overlap_Query_Collector{hits=query_overlap_buffer(output), filter=query_filter_low_level(filter), user_context=&ctx};
	simulation_value: ^simulation.Simulation = &data.world.simulation;
	shapes: ^simulation.Shape_Registry = simulation.simulation_shape_registry(simulation_value);
	active_context, static_context: simulation.Simulation_Query_Target_Context;
	status: Status = simulation.query_overlap_resolved(shape, pose_value, &simulation_value.broad_phase.active_tree,
		simulation.simulation_query_resolver(&active_context, simulation_value, simulation_value.broad_phase.active_leaves),
		shapes, &simulation_value.collision_tasks, &collector, data.pool, &data.overlap);
	if status == .Ok
	{
		status = simulation.query_overlap_resolved(shape, pose_value, &simulation_value.broad_phase.static_tree,
			simulation.simulation_query_resolver(&static_context, simulation_value, simulation_value.broad_phase.static_leaves),
			shapes, &simulation_value.collision_tasks, &collector, data.pool, &data.overlap);
	}
	if len(hits) == 0 && collector.count > 0
	{
		return 0, .Capacity_Missing;
	}
	return collector.count, status;
}

@(private)
query_context_volume_execute :: proc "contextless" (
	data: ^query_context_data, bounds: Bounding_Box, hits: []Volume_Hit, filter: Query_Filter,
) -> (int, Status)
{
	temporary: [1]Volume_Hit;
	output: []Volume_Hit = hits;
	if len(output) == 0
	{
		output = temporary[:];
	}
	ctx: query_filter_context = query_filter_context{filter=filter};
	collector: simulation.Volume_Query_Collector = simulation.Volume_Query_Collector{hits=query_volume_buffer(output), filter=query_filter_low_level(filter), user_context=&ctx};
	status: Status = simulation.simulation_volume_query(&data.world.simulation, bounds, &collector, data.pool);
	if len(hits) == 0 && collector.count > 0
	{
		return 0, .Capacity_Missing;
	}
	return collector.count, status;
}

ray_cast_any_with_context :: proc "contextless" (query_context: ^Query_Context, ray_value: Ray, filter: Query_Filter = {}) -> (Query_Hit_State, Status)
{
	data: ^query_context_data;
	ready: Status;
	data, ready = query_context_begin(query_context);
	if ready != .Ok
	{
		return .Miss, ready;
	}
	defer data.execution = .Idle;
	temporary: [1]Ray_Hit;
	output: []Ray_Hit = temporary[:];
	count: int;
	status: Status;
	count, status = query_context_ray_execute(data, ray_value, output, filter, .Earliest, .Enabled);
	if status != .Ok
	{
		return .Miss, status;
	}
	return .Hit if count > 0 else .Miss, .Ok;
}

ray_cast_closest_with_context :: proc "contextless" (query_context: ^Query_Context, ray_value: Ray, filter: Query_Filter = {}) -> (Ray_Hit, Status)
{
	data: ^query_context_data;
	ready: Status;
	data, ready = query_context_begin(query_context);
	if ready != .Ok
	{
		return {child_index=-1}, ready;
	}
	defer data.execution = .Idle;
	temporary: [1]Ray_Hit;
	output: []Ray_Hit = temporary[:];
	count: int;
	status: Status;
	count, status = query_context_ray_execute(data, ray_value, output, filter, .Earliest, .Disabled);
	if status != .Ok
	{
		return {child_index=-1}, status;
	}
	if count == 0
	{
		return {child_index=-1}, .Not_Found;
	}
	return temporary[0], .Ok;
}

ray_cast_all_with_context :: proc "contextless" (query_context: ^Query_Context, ray_value: Ray, hits: []Ray_Hit, filter: Query_Filter = {}) -> (int, Status)
{
	data: ^query_context_data;
	ready: Status;
	data, ready = query_context_begin(query_context);
	if ready != .Ok
	{
		return 0, ready;
	}
	defer data.execution = .Idle;
	temporary: [1]Ray_Hit;
	output: []Ray_Hit = hits;
	if len(output) == 0
	{
		output = temporary[:];
	}
	if len(hits) == 0
	{
		count: int;
		status: Status;
		count, status = query_context_ray_execute(data, ray_value, output, filter, .Earliest, .Enabled);
		if status != .Ok
		{
			return 0, status;
		}
		if count > 0
		{
			return 0, .Capacity_Missing;
		}
		return 0, .Ok;
	}
	return query_context_ray_execute(data, ray_value, output, filter, .All, .Disabled);
}

sweep_any_with_context :: proc "contextless" (query_context: ^Query_Context, shape: Shape_Handle, pose_value: Rigid_Pose, velocity_value: Body_Velocity, maximum_t: f32, filter: Query_Filter = {}, settings: Sweep_Settings = {}) -> (Query_Hit_State, Status)
{
	data: ^query_context_data;
	ready: Status;
	data, ready = query_context_begin(query_context);
	if ready != .Ok
	{
		return .Miss, ready;
	}
	defer data.execution = .Idle;
	temporary: [1]Sweep_Hit;
	output: []Sweep_Hit = temporary[:];
	count: int;
	status: Status;
	count, status = query_context_sweep_execute(data, shape, pose_value, velocity_value, maximum_t, output, filter, settings, .All, .Enabled);
	if status != .Ok && (status != .Capacity_Missing || count == 0)
	{
		return .Miss, status;
	}
	return .Hit if count > 0 else .Miss, .Ok;
}

sweep_closest_with_context :: proc "contextless" (query_context: ^Query_Context, shape: Shape_Handle, pose_value: Rigid_Pose, velocity_value: Body_Velocity, maximum_t: f32, filter: Query_Filter = {}, settings: Sweep_Settings = {}) -> (Sweep_Hit, Status)
{
	data: ^query_context_data;
	ready: Status;
	data, ready = query_context_begin(query_context);
	if ready != .Ok
	{
		return {}, ready;
	}
	defer data.execution = .Idle;
	temporary: [1]Sweep_Hit;
	output: []Sweep_Hit = temporary[:];
	count: int;
	status: Status;
	count, status = query_context_sweep_execute(data, shape, pose_value, velocity_value, maximum_t, output, filter, settings, .Earliest, .Disabled);
	if status != .Ok
	{
		return {}, status;
	}
	if count == 0
	{
		return {}, .Not_Found;
	}
	return temporary[0], .Ok;
}

sweep_all_with_context :: proc "contextless" (query_context: ^Query_Context, shape: Shape_Handle, pose_value: Rigid_Pose, velocity_value: Body_Velocity, maximum_t: f32, hits: []Sweep_Hit, filter: Query_Filter = {}, settings: Sweep_Settings = {}) -> (int, Status)
{
	data: ^query_context_data;
	ready: Status;
	data, ready = query_context_begin(query_context);
	if ready != .Ok
	{
		return 0, ready;
	}
	defer data.execution = .Idle;
	temporary: [1]Sweep_Hit;
	output: []Sweep_Hit = hits;
	if len(output) == 0
	{
		output = temporary[:];
	}
	if len(hits) == 0
	{
		count: int;
		status: Status;
		count, status = query_context_sweep_execute(data, shape, pose_value, velocity_value, maximum_t, output, filter, settings, .All, .Enabled);
		if status != .Ok && status != .Capacity_Missing
		{
			return 0, status;
		}
		if count > 0
		{
			return 0, .Capacity_Missing;
		}
		return 0, .Ok;
	}
	return query_context_sweep_execute(data, shape, pose_value, velocity_value, maximum_t, output, filter, settings, .All, .Disabled);
}

overlap_all_with_context :: proc "contextless" (query_context: ^Query_Context, shape: Shape_Handle, pose_value: Rigid_Pose, hits: []Overlap_Hit, filter: Query_Filter = {}) -> (int, Status)
{
	data: ^query_context_data;
	ready: Status;
	data, ready = query_context_begin(query_context);
	if ready != .Ok
	{
		return 0, ready;
	}
	defer data.execution = .Idle;
	return query_context_overlap_execute(data, shape, pose_value, hits, filter);
}

volume_all_with_context :: proc "contextless" (query_context: ^Query_Context, bounds: Bounding_Box, hits: []Volume_Hit, filter: Query_Filter = {}) -> (int, Status)
{
	data: ^query_context_data;
	ready: Status;
	data, ready = query_context_begin(query_context);
	if ready != .Ok
	{
		return 0, ready;
	}
	defer data.execution = .Idle;
	return query_context_volume_execute(data, bounds, hits, filter);
}

@(private)
query_context_collision_execute :: proc "contextless" (
	query_data: ^query_context_data,
	shape_a: Shape_Handle,
	pose_a: Rigid_Pose,
	shape_b: Shape_Handle,
	pose_b: Rigid_Pose,
	speculative_margin: f32 = 0,
) -> (Manifold_Result, Status)
{
	data: ^world_data = query_data.world;
	if data == nil || data.simulation.state == .Disposed
	{
		return {}, .Disposed;
	}
	if data.simulation.state != .Ready
	{
		return {}, .Invalid_Argument;
	}
	if speculative_margin < 0
	{
		return {}, .Invalid_Argument;
	}
	simulation_value: ^simulation.Simulation = &data.simulation;
	registry: ^simulation.Shape_Registry = simulation.simulation_shape_registry(simulation_value);
	raw_a: rawptr;
	resolve_a: Status;
	raw_a, _, resolve_a = simulation.shape_registry_resolve(registry, shape_a);
	if resolve_a != .Ok
	{
		return {}, resolve_a;
	}
	raw_b: rawptr;
	resolve_b: Status;
	raw_b, _, resolve_b = simulation.shape_registry_resolve(registry, shape_b);
	if resolve_b != .Ok
	{
		return {}, resolve_b;
	}
	type_a: int = int(simulation.typed_index_type(shape_a));
	type_b: int = int(simulation.typed_index_type(shape_b));
	task: ^simulation.Collision_Task;
	lookup_status: Status;
	task, _, lookup_status = simulation.collision_task_registry_lookup(
		&simulation_value.collision_tasks, type_a, type_b,
	);
	if lookup_status != .Ok
	{
		return {}, lookup_status;
	}
	if task.kind == .Convex
	{
		manifold: simulation.Convex_Contact_Manifold;
		status: Status;
		manifold, status = simulation.collision_task_registry_test_convex(
			&simulation_value.collision_tasks, type_a, type_b,
			raw_a, raw_b, pose_a, pose_b, speculative_margin, registry,
		);
		if status != .Ok
		{
			return {}, status;
		}
		result: Manifold_Result = Manifold_Result{kind=.Convex, convex=manifold};
		if manifold.count <= 0
		{
			return result, .Not_Found;
		}
		return result, .Ok;
	}
	if speculative_margin != 0
	{
		return {}, .Invalid_Argument;
	}
	hit: simulation.Overlap_Query_Hit;
	collector: simulation.Overlap_Query_Collector = simulation.Overlap_Query_Collector{
		hits={memory=&hit, length=1, id=memory.BUFFER_CALLER_OWNED_ID},
	};
	status: Status = simulation.query_overlap_batcher_test(
		&query_data.overlap,
		shape_a, shape_b, pose_a, pose_b, 0, &collector,
	);
	if status != .Ok
	{
		return {}, status;
	}
	if collector.count == 0
	{
		return {}, .Not_Found;
	}
	return hit.manifold, .Ok;
}

collision_query_with_context :: proc "contextless" (
	query_context: ^Query_Context, shape_a: Shape_Handle, pose_a: Rigid_Pose,
	shape_b: Shape_Handle, pose_b: Rigid_Pose, speculative_margin: f32 = 0,
) -> (Manifold_Result, Status)
{
	data: ^query_context_data;
	ready: Status;
	data, ready = query_context_begin(query_context);
	if ready != .Ok
	{
		return {}, ready;
	}
	defer data.execution = .Idle;
	return query_context_collision_execute(data, shape_a, pose_a, shape_b, pose_b, speculative_margin);
}

collision_query_batch_with_context :: proc "contextless" (
	query_context: ^Query_Context, queries: []Collision_Query, results: []Collision_Query_Result,
) -> Status
{
	data: ^query_context_data;
	ready: Status;
	data, ready = query_context_begin(query_context);
	if ready != .Ok
	{
		return ready;
	}
	defer data.execution = .Idle;
	if len(results) < len(queries)
	{
		return .Invalid_Argument;
	}
	overall: Status = Status.Ok;
	index: int;
	for index < len(queries)
	{
		consumed: int;
		if simulation.typed_index_type(queries[index].shape_a) == i32(SHAPE_TYPE_BOX) &&
			simulation.typed_index_type(queries[index].shape_b) == i32(SHAPE_TYPE_BOX)
		{
			consumed = collision_query_box_run(data.world, queries[index:], results[index:]);
		}
		if consumed > 0
		{
			index += consumed;
			continue;
		}
		query: Collision_Query = queries[index];
		manifold: Manifold_Result;
		status: Status;
		manifold, status = query_context_collision_execute(data, query.shape_a, query.pose_a, query.shape_b, query.pose_b, query.speculative_margin);
		result: ^Collision_Query_Result = &results[index];
		result.manifold = manifold;
		result.status = status;
		result.hit = status == .Ok;
		if overall == .Ok && status != .Ok && status != .Not_Found
		{
			overall = status;
		}
		index += 1;
	}
	return overall;
}

// independent scratch and the same early-out route as the ordinary query
overlap_any_with_context :: proc "contextless" (
	query_context: ^Query_Context, shape: Shape_Handle, pose_value: Rigid_Pose, filter: Query_Filter = {},
) -> (Overlap_State, Status)
{
	data: ^query_context_data;
	status: Status;
	data, status = query_context_begin(query_context);
	if status != .Ok
	{
		return .Separated, status;
	}
	defer data.execution = .Idle;
	filter_context: query_filter_context = {filter=filter};
	return simulation.simulation_overlap_any_query(&data.world.simulation, shape, pose_value,
		query_filter_low_level(filter), &filter_context, data.pool, &data.overlap);
}
