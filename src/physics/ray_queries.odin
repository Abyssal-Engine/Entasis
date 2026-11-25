package physics

import memory "entasis:memory"

import simulation "entasis:internal/simulation"

@(private)
query_ray_stop_on_first :: proc "contextless" (
	user_context: rawptr,
	_ray: simulation.Tree_Ray,
	_hit: ^simulation.Ray_Query_Hit,
	maximum_t: ^f32,
) -> simulation.Physics_Status
{
	ctx := (^query_filter_context)(user_context);
	if ctx == nil || maximum_t == nil
	{
		return .Invalid_Argument;
	}
	if ctx.stop_on_first
	{
		maximum_t^ = 0;
	}
	return .Ok;
}

@(private)
query_ray_buffer :: #force_inline proc "contextless" (
	hits: []Ray_Hit,
) -> memory.Buffer(simulation.Ray_Query_Hit)
{
	if len(hits) == 0
	{
		return {};
	}
	return {
		memory=([^]simulation.Ray_Query_Hit)(rawptr(&hits[0])),
		length=i32(len(hits)),
		id=memory.BUFFER_CALLER_OWNED_ID,
	};
}

// ray_cast_any reports whether the ray intersects any permitted collidable.
// it uses one stack hit and clips traversal after the first accepted impact
ray_cast_any :: proc "contextless" (
	world: ^World,
	ray_value: Ray,
	filter: Query_Filter = {},
) -> (bool, Status)
{
	data, world_status := query_world_data(world);
	if world_status != .Ok
	{
		return false, world_status;
	}
	hits: [1]Ray_Hit;
	ctx := query_filter_context{filter=filter, stop_on_first=true};
	collector: simulation.Ray_Query_Collector;
	status := simulation.ray_query_collector_initialize(
		&collector,
		query_ray_buffer(hits[:]),
		.Earliest,
		{
			filter=query_filter_low_level(filter),
			hit=query_ray_stop_on_first,
			user_context=&ctx,
		},
	);
	if status != .Ok
	{
		return false, status;
	}
	status = simulation.simulation_ray_query(
		&data.simulation, ray_value, &collector, data.pool,
	);
	if status != .Ok
	{
		return false, status;
	}
	return collector.count > 0, .Ok;
}

// ray_cast_closest returns Not_Found when no permitted collidable is hit
ray_cast_closest :: proc "contextless" (
	world: ^World,
	ray_value: Ray,
	filter: Query_Filter = {},
) -> (Ray_Hit, Status)
{
	data, world_status := query_world_data(world);
	if world_status != .Ok
	{
		return {child_index=-1}, world_status;
	}
	hits: [1]Ray_Hit;
	ctx := query_filter_context{filter=filter};
	collector: simulation.Ray_Query_Collector;
	status := simulation.ray_query_collector_initialize(
		&collector,
		query_ray_buffer(hits[:]),
		.Earliest,
		{
			filter=query_filter_low_level(filter),
			user_context=&ctx,
		},
	);
	if status != .Ok
	{
		return {child_index=-1}, status;
	}
	status = simulation.simulation_ray_query(
		&data.simulation, ray_value, &collector, data.pool,
	);
	if status != .Ok
	{
		return {child_index=-1}, status;
	}
	if collector.count == 0
	{
		return {child_index=-1}, .Not_Found;
	}
	return hits[0], .Ok;
}

// ray_cast_all writes a successful traversal prefix into caller-owned storage.
// Capacity_Missing reports overflow and count identifies the written prefix.
// results preserve low-level traversal order. this order is not
// canonical and may change with world topology or implementation details
ray_cast_all :: proc "contextless" (
	world: ^World,
	ray_value: Ray,
	hits: []Ray_Hit,
	filter: Query_Filter = {},
) -> (int, Status)
{
	data, world_status := query_world_data(world);
	if world_status != .Ok
	{
		return 0, world_status;
	}
	if len(hits) == 0
	{
		found, status := ray_cast_any(world, ray_value, filter);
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
	collector: simulation.Ray_Query_Collector;
	status := simulation.ray_query_collector_initialize(
		&collector,
		query_ray_buffer(hits),
		.All,
		{
			filter=query_filter_low_level(filter),
			user_context=&ctx,
		},
	);
	if status != .Ok
	{
		return 0, status;
	}
	status = simulation.simulation_ray_query(
		&data.simulation, ray_value, &collector, data.pool,
	);
	count := collector.count;
	return count, status;
}
