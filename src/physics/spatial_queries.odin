package physics

import memory "entasis:memory"

import simulation "entasis:internal/simulation"

@(private)
query_overlap_buffer :: #force_inline proc "contextless" (
	hits: []Overlap_Hit,
) -> memory.Buffer(simulation.Overlap_Query_Hit)
{
	if len(hits) == 0
	{
		return {};
	}
	return {
		memory=([^]simulation.Overlap_Query_Hit)(rawptr(&hits[0])),
		length=i32(len(hits)),
		id=memory.BUFFER_CALLER_OWNED_ID,
	};
}

@(private)
query_volume_buffer :: #force_inline proc "contextless" (
	hits: []Volume_Hit,
) -> memory.Buffer(simulation.Volume_Query_Hit)
{
	if len(hits) == 0
	{
		return {};
	}
	return {
		memory=([^]simulation.Volume_Query_Hit)(rawptr(&hits[0])),
		length=i32(len(hits)),
		id=memory.BUFFER_CALLER_OWNED_ID,
	};
}

// overlap_all performs exact shape overlap tests and writes contact manifolds to
// caller-owned storage in low-level traversal order. the collection order is
// not canonical and callers must not use it as a stable identity
overlap_all :: proc "contextless" (
	world: ^World,
	shape: Shape_Handle,
	pose_value: Rigid_Pose,
	hits: []Overlap_Hit,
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
		temporary: [1]Overlap_Hit;
		count, status := overlap_all(world, shape, pose_value, temporary[:], filter);
		if count > 0
		{
			return 0, .Capacity_Missing;
		}
		return 0, status;
	}
	ctx := query_filter_context{filter=filter};
	collector := simulation.Overlap_Query_Collector{
		hits=query_overlap_buffer(hits),
		filter=query_filter_low_level(filter),
		user_context=&ctx,
	};
	status := simulation.simulation_overlap_query(
		&data.simulation, shape, pose_value, &collector, data.pool,
	);
	count := collector.count;
	return count, status;
}

// volume_all returns broad-phase collidables whose bounds overlap the volume in
// low-level traversal order. the collection order is not canonical
volume_all :: proc "contextless" (
	world: ^World,
	bounds: Bounding_Box,
	hits: []Volume_Hit,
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
		temporary: [1]Volume_Hit;
		count, status := volume_all(world, bounds, temporary[:], filter);
		if count > 0
		{
			return 0, .Capacity_Missing;
		}
		return 0, status;
	}
	ctx := query_filter_context{filter=filter};
	collector := simulation.Volume_Query_Collector{
		hits=query_volume_buffer(hits),
		filter=query_filter_low_level(filter),
		user_context=&ctx,
	};
	status := simulation.simulation_volume_query(
		&data.simulation, bounds, &collector, data.pool,
	);
	count := collector.count;
	return count, status;
}

overlap_any :: proc "contextless" (
	world: ^World, shape: Shape_Handle, pose_value: Rigid_Pose, filter: Query_Filter = {},
) -> (Overlap_State, Status)
{
	data: ^world_data;
	status: Status;
	data, status = query_world_data(world);
	if status != .Ok
	{
		return .Separated, status;
	}
	batcher: ^simulation.Query_Overlap_Batcher = &data.simulation.query_overlap_batcher;
	if batcher.state == .Uninitialized
	{
		status = simulation.query_overlap_batcher_bind(batcher, &data.simulation.narrow_phase);
		if status != .Ok
		{
			return .Separated, status;
		}
	}
	filter_context: query_filter_context = {filter=filter};
	return simulation.simulation_overlap_any_query(&data.simulation, shape, pose_value,
		query_filter_low_level(filter), &filter_context, data.pool, batcher);
}
