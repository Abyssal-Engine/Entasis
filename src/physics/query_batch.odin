package physics

import simulation "entasis:internal/simulation"

@(private)
query_output_range_valid :: #force_inline proc "contextless" (
	output: Query_Output,
	capacity: int,
) -> bool
{
	if output.start < 0 || output.capacity < 0
	{
		return false;
	}
	start := int(output.start);
	count := int(output.capacity);
	return start <= capacity && count <= capacity - start;
}

@(private)
query_batch_ray_run :: proc "contextless" (
	data: ^world_data, queries: []Query, results: []Query_Result, pool: ^Buffer_Pool,
) -> Status
{
	QUERY_RAY_RUN_CAPACITY :: int(32);
	rays: [QUERY_RAY_RUN_CAPACITY]simulation.Tree_Ray = ---;
	completions: [QUERY_RAY_RUN_CAPACITY]simulation.Ray_Query_Batch_Completion = ---;
	filter := queries[0].ray_data.filter;
	ctx := query_filter_context{filter=filter};
	callbacks := simulation.Ray_Query_Callbacks{filter=query_filter_low_level(filter), user_context=&ctx};
	overall := Status.Ok;
	for start := 0; start < len(queries); start += QUERY_RAY_RUN_CAPACITY
	{
		count := min(QUERY_RAY_RUN_CAPACITY, len(queries) - start);
		for lane in 0 ..< count
		{
			rays[lane] = queries[start + lane].ray_data.ray;
		}
		simulation.simulation_ray_query_batch(&data.simulation, rays[:count], completions[:count], callbacks, pool);
		// the outer range admits only nonempty chunks
		remaining: int = count;
		for
		{
			lane: int = count - remaining;
			completion: ^simulation.Ray_Query_Batch_Completion = &completions[lane];
			result := &results[start + lane];
			if completion.status == .Ok && completion.presence == .Present
			{
				result^ = {
					status=.Ok,
					count=1,
					hit=completion.presence == .Present,
					ray_hit=transmute(Ray_Hit)completion.hit,
				};
			}
			else if completion.status == .Ok
			{
				result^ = {status=.Not_Found, ray_hit={child_index=-1}};
			}
			else
			{
				result^ = {status=completion.status, ray_hit={child_index=-1}};
			}
			if overall == .Ok && result.status != .Ok
			{
				overall = result.status;
			}
			remaining -= 1;
			if remaining == 0
			{
				break;
			}
		}
	}
	return overall;
}

// query_batch combines compatible pure ray work and writes one result per input
// in input order. queries are read-only. internal query scratch may grow.
// large callback-free closest-ray batches may use the world's included workers.
// other batches execute on their caller
// all-hit queries write to the caller-owned Query_Scratch range selected by their
// Query_Output, preserving the low-level collector traversal order without
// canonicalization. every query is attempted. the return value is the first
// non-Ok result status
query_batch :: proc "contextless" (
	world: ^World,
	queries: []Query,
	results: []Query_Result,
	scratch: ^Query_Scratch = nil,
) -> Status
{
	if len(results) < len(queries)
	{
		return .Invalid_Argument;
	}
	data, _ := query_world_data(world);
	if data != nil && data.dispatcher == &data.owned_dispatcher.boundary &&
	data.dispatcher.worker_count > 1 &&
	len(queries) >= data.dispatcher.worker_count * QUERY_BATCH_DISPATCH_SUBMISSION_SIZE
	{
		status: Status;
		execution: Query_Batch_Dispatch_State;
		status, execution = query_batch_try_dispatch(world, data, queries, results);
		if execution == .Completed
		{
			return status;
		}
	}
	return query_batch_execute(world, data, queries, results, scratch, data.pool if data != nil else nil);
}

@(private)
query_batch_execute :: #force_no_inline proc "contextless" (
	world: ^World, data: ^world_data, queries: []Query, results: []Query_Result,
	scratch: ^Query_Scratch, pool: ^Buffer_Pool,
) -> Status
{
	ray_run_eligibility: simulation.Reference_State = query_batch_ray_run_eligibility(data);
	overall := Status.Ok;
	for query_index := 0; query_index < len(queries);
	{
		if ray_run_eligibility == .Present && queries[query_index].kind == .Ray_Closest
		{
			first := queries[query_index].ray_data;
			if first.filter.allow == nil && first.filter.allow_child == nil && simulation.shape_ray_valid(first.ray) == .Ok
			{
				include := first.filter.include;
				if include == {}
				{
					include = COLLIDABLE_ALL;
				}
				end := query_index + 1;
				for end < len(queries) && queries[end].kind == .Ray_Closest
				{
					next := queries[end].ray_data;
					next_include := next.filter.include;
					if next_include == {}
					{
						next_include = COLLIDABLE_ALL;
					}
					if next.filter.allow != nil || next.filter.allow_child != nil || next_include != include ||
					next.filter.exclude != first.filter.exclude || simulation.shape_ray_valid(next.ray) != .Ok
					{
						break;
					}
					end += 1;
				}
				status := query_batch_ray_run(data, queries[query_index:end], results[query_index:end], pool);
				if overall == .Ok && status != .Ok
				{
					overall = status;
				}
				query_index = end;
				continue;
			}
		}
		query_value := queries[query_index];
		result := &results[query_index];
		result^ = {};
		switch query_value.kind
		{
			case .Ray_Any:
			result.hit, result.status = ray_cast_any(
				world, query_value.ray_data.ray, query_value.ray_data.filter,
			);
			if result.hit
			{
				result.count = 1;
			}
			case .Ray_Closest:
			result.ray_hit, result.status = ray_cast_closest(
				world, query_value.ray_data.ray, query_value.ray_data.filter,
			);
			if result.status == .Ok
			{
				result.hit = true;
				result.count = 1;
			}
			case .Ray_All:
			if scratch == nil || !query_output_range_valid(
				query_value.ray_data.output, len(scratch.ray_hits),
			)
			{
				result.status = .Invalid_Argument;
				break;
			}
			start := int(query_value.ray_data.output.start);
			end := start + int(query_value.ray_data.output.capacity);
			result_count, status := ray_cast_all(
				world, query_value.ray_data.ray, scratch.ray_hits[start:end],
				query_value.ray_data.filter,
			);
			result.count = i32(result_count);
			result.hit = result_count > 0;
			result.status = status;
			case .Sweep_Closest:
			result.sweep_hit, result.status = sweep_closest(
				world,
				query_value.sweep_data.shape,
				query_value.sweep_data.pose,
				query_value.sweep_data.velocity,
				query_value.sweep_data.maximum_t,
				query_value.sweep_data.filter,
				query_value.sweep_data.settings,
			);
			if result.status == .Ok
			{
				result.hit = true;
				result.count = 1;
			}
			case .Overlap_All:
			if scratch == nil || !query_output_range_valid(
				query_value.overlap_data.output, len(scratch.overlap_hits),
			)
			{
				result.status = .Invalid_Argument;
				break;
			}
			start := int(query_value.overlap_data.output.start);
			end := start + int(query_value.overlap_data.output.capacity);
			result_count, status := overlap_all(
				world, query_value.overlap_data.shape, query_value.overlap_data.pose,
				scratch.overlap_hits[start:end], query_value.overlap_data.filter,
			);
			result.count = i32(result_count);
			result.hit = result_count > 0;
			result.status = status;
			case .Volume_All:
			if scratch == nil || !query_output_range_valid(
				query_value.volume_data.output, len(scratch.volume_hits),
			)
			{
				result.status = .Invalid_Argument;
				break;
			}
			start := int(query_value.volume_data.output.start);
			end := start + int(query_value.volume_data.output.capacity);
			result_count, status := volume_all(
				world, query_value.volume_data.bounds, scratch.volume_hits[start:end],
				query_value.volume_data.filter,
			);
			result.count = i32(result_count);
			result.hit = result_count > 0;
			result.status = status;
		}
		if overall == .Ok && result.status != .Ok
		{
			overall = result.status;
		}
		query_index += 1;
	}
	return overall;
}

@(private)
query_batch_ray_run_eligibility :: proc "contextless" (data: ^world_data) -> simulation.Reference_State
{
	ray_run_eligibility := simulation.Reference_State.Present;
	if data == nil
	{
		ray_run_eligibility = .Missing;
	}
	else
	{
		shapes := simulation.simulation_shape_registry(&data.simulation);
		for type_id in simulation.BUILT_IN_SHAPE_TYPE_COUNT ..< shapes.registered_type_count
		{
			if shapes.batches[type_id].active_count != 0
			{
				ray_run_eligibility = .Missing;
				break;
			}
		}
	}
	return ray_run_eligibility;
}
