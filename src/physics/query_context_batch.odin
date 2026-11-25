package physics

import simulation "entasis:internal/simulation"

query_batch_with_context :: proc "contextless" (
	query_context: ^Query_Context, queries: []Query, results: []Query_Result, scratch: ^Query_Scratch = nil,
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
	first_error: Status = Status.Ok;
	for query, index in queries
	{
		result: ^Query_Result = &results[index];
		result^ = {};
		switch query.kind
		{
			case .Ray_Any, .Ray_Closest:
			input: query_ray_data = query.ray_data;
			hit: [1]Ray_Hit;
			count: int;
			status: Status;
			count, status = query_context_ray_execute(data, input.ray, hit[:], input.filter, .Earliest, .Enabled if query.kind==.Ray_Any else .Disabled);
			result.status = status;
			if query.kind == .Ray_Closest
			{
				result.ray_hit = {child_index=-1};
			}
			if status == .Ok
			{
				result.count = i32(count);
				result.hit = count > 0;
				if query.kind == .Ray_Closest
				{
					if count > 0
					{
						result.ray_hit = hit[0];
					}
					else
					{
						result.status = .Not_Found;
					}
				}
			}
			case .Ray_All:
			input: query_ray_data = query.ray_data;
			if scratch == nil || !query_output_range_valid(input.output, len(scratch.ray_hits))
			{
				result.status = .Invalid_Argument;
				break;
			}
			hits: []Ray_Hit = scratch.ray_hits[int(input.output.start):int(input.output.start)+int(input.output.capacity)];
			temporary: [1]Ray_Hit;
			output: []Ray_Hit = hits;
			if len(output) == 0
			{
				output = temporary[:];
			}
			mode: simulation.Query_Collection_Mode = simulation.Query_Collection_Mode.All;
			if len(hits) == 0
			{
				mode = .Earliest;
			}
			count: int;
			status: Status;
			count, status = query_context_ray_execute(data, input.ray, output, input.filter, mode, .Enabled if len(hits) == 0 else .Disabled);
			if len(hits) == 0
			{
				if status == .Ok && count > 0
				{
					status = .Capacity_Missing;
				}
				count = 0;
			}
			result.status = status;
			result.count = i32(count);
			result.hit = count > 0;
			case .Sweep_Closest:
			input: query_sweep_data = query.sweep_data;
			hit: [1]Sweep_Hit;
			count: int;
			status: Status;
			count, status = query_context_sweep_execute(data, input.shape, input.pose, input.velocity, input.maximum_t,
				hit[:], input.filter, input.settings, .Earliest, .Disabled);
			result.status = status;
			if status == .Ok
			{
				result.hit = count > 0;
				result.count = i32(count);
				if count > 0
				{
					result.sweep_hit = hit[0];
				}
				else
				{
					result.status = .Not_Found;
				}
			}
			case .Overlap_All:
			input: query_overlap_data = query.overlap_data;
			if scratch == nil || !query_output_range_valid(input.output, len(scratch.overlap_hits))
			{
				result.status = .Invalid_Argument;
				break;
			}
			hits: []Overlap_Hit = scratch.overlap_hits[int(input.output.start):int(input.output.start)+int(input.output.capacity)];
			count: int;
			status: Status;
			count, status = query_context_overlap_execute(data, input.shape, input.pose, hits, input.filter);
			result.status = status;
			result.count = i32(count);
			result.hit = count > 0;
			case .Volume_All:
			input: query_volume_data = query.volume_data;
			if scratch == nil || !query_output_range_valid(input.output, len(scratch.volume_hits))
			{
				result.status = .Invalid_Argument;
				break;
			}
			hits: []Volume_Hit = scratch.volume_hits[int(input.output.start):int(input.output.start)+int(input.output.capacity)];
			count: int;
			status: Status;
			count, status = query_context_volume_execute(data, input.bounds, hits, input.filter);
			result.status = status;
			result.count = i32(count);
			result.hit = count > 0;
			case:
			result.status = .Invalid_Argument;
		}
		if first_error == .Ok && result.status != .Ok
		{
			first_error = result.status;
		}
	}
	return first_error;
}

// admits only callback-free closest-ray batches without live custom shapes
// before a C read phase may use the ordinary Odin batch implementation
query_batch_read_only_status :: proc "contextless" (world: ^World, queries: []Query) -> Status
{
	data: ^world_data;
	status: Status;
	data, status = query_world_data(world);
	if status != .Ok
	{
		return .Invalid_Argument;
	}
	shapes: ^simulation.Shape_Registry = simulation.simulation_shape_registry(&data.simulation);
	for type_id in simulation.BUILT_IN_SHAPE_TYPE_COUNT ..< shapes.registered_type_count
	{
		if shapes.batches[type_id].active_count != 0
		{
			return .Invalid_Argument;
		}
	}
	for query in queries
	{
		if query.kind != .Ray_Closest || query.ray_data.filter.allow != nil ||
		query.ray_data.filter.allow_child != nil || simulation.shape_ray_valid(query.ray_data.ray) != .Ok
		{
			return .Invalid_Argument;
		}
	}
	return .Ok;
}
