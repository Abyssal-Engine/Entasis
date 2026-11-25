package simulation

import memory "entasis:memory"

import "base:runtime"

Narrow_Phase_Region_Input :: struct
{
	pair_id:        i32,
	pair:           Collidable_Pair,
	regions:        memory.Buffer(Contact_Region_Manifold),
	count:          int,
	representative: int,
	transaction_index: int,
	material:       Contact_Material_Properties,
	root_claim_index: int,
	extra:          memory.Buffer(Cached_Contact_Region),
	new_extra:      Reference_State,
}

Narrow_Phase_Region_Inputs :: struct
{
	values:        memory.Buffer(Narrow_Phase_Region_Input),
	count:         int,
	pending_start: int,
}

narrow_phase_region_inputs_dispose :: proc (narrow: ^Narrow_Phase, inputs: ^Narrow_Phase_Region_Inputs, pool: ^memory.Buffer_Pool)
{
	for index in 0 ..< inputs.count
	{
		input := &inputs.values.memory[index];
		if input.new_extra == .Present
		{
			physics_return_buffer(narrow.pool, &input.extra);
		}
		physics_return_buffer(pool, &input.regions);
	}
	physics_return_buffer(pool, &inputs.values);
	inputs^ = {};
}

narrow_phase_region_input_for_pair :: proc "contextless" (
	inputs: ^Narrow_Phase_Region_Inputs, pair_id: i32,
) -> ^Narrow_Phase_Region_Input
{
	for index in inputs.pending_start ..< inputs.count
	{
		input := &inputs.values.memory[index];
		if input.pair_id == pair_id
		{
			return input;
		}
	}
	return nil;
}

narrow_phase_regions_completed :: proc "contextless" (
	user: rawptr, pair_id: i32, result: ^Nonconvex_Contact_Manifold, output: ^Contact_Region_Output,
) -> Physics_Status
{
	if output.count == 0
	{
		return .Ok;
	}
	context = runtime.default_context();
	worker := (^Narrow_Phase_Worker_Context)(user);
	narrow := worker.narrow;
	inputs := &narrow.region_inputs[worker.worker_index];
	input := Narrow_Phase_Region_Input{
		pair_id=pair_id, pair=narrow.continuations.memory[pair_id].pair,
		transaction_index=-1, root_claim_index=-1,
	};
	defer physics_return_buffer(output.pool, &input.regions);
	status: Physics_Status;
	point_count: int;
	input.count, point_count, input.representative, status = collision_region_rank(output, result, &input.regions);
	if status != .Ok
	{
		return status;
	}
	if (input.count < 2 || point_count <= MAXIMUM_MANIFOLD_CONTACT_COUNT) &&
		pair_cache_region_supplement(&narrow.pair_cache, input.pair) == nil
	{
		return .Ok;
	}
	if inputs.count == int(inputs.values.length)
	{
		limit := (1 << memory.MAXIMUM_SPAN_SIZE_POWER) / size_of(Narrow_Phase_Region_Input);
		if inputs.count >= limit
		{
			return .Capacity_Missing;
		}
		status = physics_ensure_buffer_capacity(
			output.pool, &inputs.values, min(limit, max(4, 2 * inputs.count)), inputs.count,
		);
		if status != .Ok
		{
			return status;
		}
	}
	for index in 0 ..< input.count
	{
		narrow_phase_rewind_nonconvex_depths(
			&narrow.continuations.memory[pair_id], &input.regions.memory[index].manifold,
		);
	}
	inputs.values.memory[inputs.count] = input;
	inputs.count += 1;
	input.regions = {};
	return .Ok;
}
