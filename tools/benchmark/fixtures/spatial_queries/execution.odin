package spatial_queries

import memory "entasis:memory"
import threading "entasis:threading"

import "base:runtime"
import "core:time"
import sim "entasis:internal/simulation"

Dispatch_Context :: struct
{
	owner:  ^Benchmark_Owner,
	family: Query_Family,
	mode:   Execution_Mode,
}

caller_buffer :: #force_inline proc "contextless" (
	$T: typeid,
	value: ^T,
) -> memory.Buffer(T)
{
	return {
		memory=([^]T)(rawptr(value)),
		length=1,
		id=memory.BUFFER_CALLER_OWNED_ID,
	};
}

checksum_mix :: #force_inline proc "contextless" (value: u64) -> u64
{
	mixed := value;
	mixed ~= mixed >> 30;
	mixed *= 0xbf58_476d_1ce4_e5b9;
	mixed ~= mixed >> 27;
	mixed *= 0x94d0_49bb_1331_11eb;
	mixed ~= mixed >> 31;
	return mixed;
}

ray_execute :: #force_inline proc "contextless" (
	simulation: ^sim.Simulation,
	pool: ^memory.Buffer_Pool,
	input: Ray_Input,
) -> (bool, sim.Ray_Query_Hit, sim.Physics_Status)
{
	hit_storage: sim.Ray_Query_Hit;
	collector: sim.Ray_Query_Collector;
	status := sim.ray_query_collector_initialize(
		&collector,
		caller_buffer(sim.Ray_Query_Hit, &hit_storage),
		.Earliest,
	);
	if status != .Ok
	{
		return false, {}, status;
	}
	status = sim.simulation_ray_query(simulation, input.ray, &collector, pool);
	return collector.count > 0, hit_storage, status;
}

sphere_cast_execute :: #force_inline proc "contextless" (
	simulation: ^sim.Simulation,
	pool: ^memory.Buffer_Pool,
	shape: sim.Typed_Index,
	input: Sphere_Cast_Input,
) -> (bool, sim.Sweep_Query_Hit, sim.Physics_Status)
{
	hit_storage: sim.Sweep_Query_Hit;
	collector := sim.Sweep_Query_Collector{
		hits=caller_buffer(sim.Sweep_Query_Hit, &hit_storage),
		mode=.Earliest,
	};
	status := sim.simulation_sweep_query(
		simulation,
		shape,
		input.pose,
		input.velocity,
		QUERY_DISTANCE,
		0.05,
		0.000005,
		25,
		&collector,
		pool,
	);
	return collector.count > 0, hit_storage, status;
}

overlap_execute :: #force_inline proc "contextless" (
	simulation: ^sim.Simulation,
	pool: ^memory.Buffer_Pool,
	input: Overlap_Input,
) -> (bool, sim.Volume_Query_Hit, sim.Physics_Status)
{
	_ = pool;
	if simulation == nil || simulation.state != .Ready && simulation.state != .Stepping
	{
		return false, {}, .Disposed;
	}
	reference, state, status := sim.broad_phase_volume_any_query(
		&simulation.broad_phase, input.bounds,
	);
	return state == .Present, {target_id=i32(reference.packed)}, status;
}

ray_lane_timed :: proc "contextless" (
	owner: ^Benchmark_Owner,
	worker_index: int,
	pool: ^memory.Buffer_Pool,
) -> Lane_Result
{
	begin := len(owner.ray_inputs) * worker_index / owner.worker_count;
	end := len(owner.ray_inputs) * (worker_index + 1) / owner.worker_count;
	hit_count := u64(0);
	for index in begin ..< end
	{
		hit, _, status := ray_execute(owner.simulation, pool, owner.ray_inputs[index]);
		if status != .Ok
		{
			return {status=status};
		}
		if hit
		{
			hit_count += 1;
		}
	}
	return {hit_count=hit_count, status=.Ok};
}

ray_lane_validate :: proc "contextless" (
	owner: ^Benchmark_Owner,
	worker_index: int,
	pool: ^memory.Buffer_Pool,
) -> Lane_Result
{
	begin := len(owner.ray_inputs) * worker_index / owner.worker_count;
	end := len(owner.ray_inputs) * (worker_index + 1) / owner.worker_count;
	result := Lane_Result{status=.Ok};
	for index in begin ..< end
	{
		hit, value, status := ray_execute(simulation=owner.simulation, pool=pool, input=owner.ray_inputs[index]);
		if status != .Ok
		{
			return {status=status};
		}
		token := u64(index + 1) * 0x9e37_79b9_7f4a_7c15;
		if hit
		{
			result.hit_count += 1;
			token ~= u64(u32(value.target_id)) << 32;
			token ~= u64(transmute(u32)value.t);
			token ~= 0x7261_795f_6869_7401;
		}
		else
		{
			token ~= 0x7261_795f_6d69_7373;
		}
		result.checksum ~= checksum_mix(token);
	}
	return result;
}

sphere_cast_lane_timed :: proc "contextless" (
	owner: ^Benchmark_Owner,
	worker_index: int,
	pool: ^memory.Buffer_Pool,
) -> Lane_Result
{
	begin := len(owner.sphere_cast_inputs) * worker_index / owner.worker_count;
	end := len(owner.sphere_cast_inputs) * (worker_index + 1) / owner.worker_count;
	hit_count := u64(0);
	for index in begin ..< end
	{
		hit, _, status := sphere_cast_execute(
			owner.simulation,
			pool,
			owner.sphere_shape,
			owner.sphere_cast_inputs[index],
		);
		if status != .Ok
		{
			return {status=status};
		}
		if hit
		{
			hit_count += 1;
		}
	}
	return {hit_count=hit_count, status=.Ok};
}

sphere_cast_lane_validate :: proc "contextless" (
	owner: ^Benchmark_Owner,
	worker_index: int,
	pool: ^memory.Buffer_Pool,
) -> Lane_Result
{
	begin := len(owner.sphere_cast_inputs) * worker_index / owner.worker_count;
	end := len(owner.sphere_cast_inputs) * (worker_index + 1) / owner.worker_count;
	result := Lane_Result{status=.Ok};
	for index in begin ..< end
	{
		hit, value, status := sphere_cast_execute(
			simulation=owner.simulation,
			pool=pool,
			shape=owner.sphere_shape,
			input=owner.sphere_cast_inputs[index],
		);
		if status != .Ok
		{
			return {status=status};
		}
		token := u64(index + 1) * 0xd6e8_feb8_6659_fd93;
		if hit
		{
			result.hit_count += 1;
			token ~= u64(u32(value.target_id)) << 32;
			token ~= u64(transmute(u32)value.sweep.t0);
			token ~= 0x7377_6565_705f_6869;
		}
		else
		{
			token ~= 0x7377_6565_705f_6d73;
		}
		result.checksum ~= checksum_mix(token);
	}
	return result;
}

overlap_lane_timed :: proc "contextless" (
	owner: ^Benchmark_Owner,
	worker_index: int,
	pool: ^memory.Buffer_Pool,
) -> Lane_Result
{
	begin := len(owner.overlap_inputs) * worker_index / owner.worker_count;
	end := len(owner.overlap_inputs) * (worker_index + 1) / owner.worker_count;
	hit_count := u64(0);
	for index in begin ..< end
	{
		hit, _, status := overlap_execute(owner.simulation, pool, owner.overlap_inputs[index]);
		if status != .Ok
		{
			return {status=status};
		}
		if hit
		{
			hit_count += 1;
		}
	}
	return {hit_count=hit_count, status=.Ok};
}

overlap_lane_validate :: proc "contextless" (
	owner: ^Benchmark_Owner,
	worker_index: int,
	pool: ^memory.Buffer_Pool,
) -> Lane_Result
{
	begin := len(owner.overlap_inputs) * worker_index / owner.worker_count;
	end := len(owner.overlap_inputs) * (worker_index + 1) / owner.worker_count;
	result := Lane_Result{status=.Ok};
	for index in begin ..< end
	{
		hit, value, status := overlap_execute(simulation=owner.simulation, pool=pool, input=owner.overlap_inputs[index]);
		if status != .Ok
		{
			return {status=status};
		}
		token := u64(index + 1) * 0xa076_1d64_78bd_642f;
		if hit
		{
			result.hit_count += 1;
			token ~= u64(u32(value.target_id)) << 32;
			token ~= 0x6f76_6572_6c61_705f;
		}
		else
		{
			token ~= 0x6f76_6572_5f6d_6973;
		}
		result.checksum ~= checksum_mix(token);
	}
	return result;
}

query_worker :: proc "contextless" (
	worker_index: int,
	dispatcher: ^threading.Thread_Dispatcher_Boundary,
)
{
	if dispatcher == nil || dispatcher.unmanaged_context == nil || dispatcher.worker_pool == nil
	{
		return;
	}
	ctx := (^Dispatch_Context)(dispatcher.unmanaged_context);
	if ctx == nil || ctx.owner == nil || worker_index < 0 || worker_index >= ctx.owner.worker_count
	{
		return;
	}
	context = runtime.default_context();
	pool, pool_status := dispatcher.worker_pool(dispatcher, worker_index);
	if pool_status != .Ok || pool == nil
	{
		ctx.owner.lanes[worker_index] = {status=.Invalid_Argument};
		return;
	}
	result: Lane_Result;
	switch ctx.family
	{
		case .Ray:
			if ctx.mode == .Validate
			{
				result = ray_lane_validate(ctx.owner, worker_index, pool);
			}
			else
			{
				result = ray_lane_timed(ctx.owner, worker_index, pool);
			}
		case .Sphere_Cast:
			if ctx.mode == .Validate
			{
				result = sphere_cast_lane_validate(ctx.owner, worker_index, pool);
			}
			else
			{
				result = sphere_cast_lane_timed(ctx.owner, worker_index, pool);
			}
		case .Overlap:
			if ctx.mode == .Validate
			{
				result = overlap_lane_validate(ctx.owner, worker_index, pool);
			}
			else
			{
				result = overlap_lane_timed(ctx.owner, worker_index, pool);
			}
	}
	ctx.owner.lanes[worker_index] = result;
}

family_execute :: proc(
	owner: ^Benchmark_Owner,
	family: Query_Family,
	mode: Execution_Mode,
) -> Family_Result
{
	if owner == nil || owner.state != .Ready || owner.simulation == nil || owner.owner_pool == nil
	{
		return {status=.Invalid_Argument};
	}
	for worker_index in 0 ..< owner.worker_count
	{
		owner.lanes[worker_index] = {status=.Invalid_Argument};
	}
	ctx := Dispatch_Context{owner=owner, family=family, mode=mode};
	if owner.worker_count == 1
	{
		switch family
		{
			case .Ray:
				if mode == .Validate
				{
					owner.lanes[0] = ray_lane_validate(owner, 0, owner.owner_pool);
				}
				else
				{
					owner.lanes[0] = ray_lane_timed(owner, 0, owner.owner_pool);
				}
			case .Sphere_Cast:
				if mode == .Validate
				{
					owner.lanes[0] = sphere_cast_lane_validate(owner, 0, owner.owner_pool);
				}
				else
				{
					owner.lanes[0] = sphere_cast_lane_timed(owner, 0, owner.owner_pool);
				}
			case .Overlap:
				if mode == .Validate
				{
					owner.lanes[0] = overlap_lane_validate(owner, 0, owner.owner_pool);
				}
				else
				{
					owner.lanes[0] = overlap_lane_timed(owner, 0, owner.owner_pool);
				}
		}
	}
	else
	{
		if owner.dispatcher == nil || owner.dispatcher.dispatch == nil
		{
			return {status=.Invalid_Argument};
		}
		dispatch_status := owner.dispatcher.dispatch(
			owner.dispatcher,
			query_worker,
			owner.worker_count,
			&ctx,
		);
		if dispatch_status != .Ok
		{
			return {status=.Invalid_Argument};
		}
	}
	result := Family_Result{status=.Ok};
	for worker_index in 0 ..< owner.worker_count
	{
		lane := owner.lanes[worker_index];
		if lane.status != .Ok
		{
			return {status=lane.status};
		}
		result.hit_count += lane.hit_count;
		result.checksum ~= lane.checksum;
	}
	return result;
}

batch_execute :: proc(
	owner: ^Benchmark_Owner,
	mode: Execution_Mode,
	families: bit_set[Query_Family] = {.Ray, .Sphere_Cast, .Overlap},
) -> Batch_Result
{
	result := Batch_Result{status=.Ok, physics_status=.Ok};
	if .Ray in families
	{
		start := time.tick_now();
		ray_result := family_execute(owner, .Ray, mode);
		end := time.tick_now();
		if ray_result.status != .Ok
		{
			return {status=.Query_Failed, physics_status=ray_result.status};
		}
		result.ray_nanoseconds = u64(time.tick_diff(start, end));
		result.ray_hits = ray_result.hit_count;
		result.ray_checksum = ray_result.checksum;
	}
	if .Sphere_Cast in families
	{
		start := time.tick_now();
		sphere_result := family_execute(owner, .Sphere_Cast, mode);
		end := time.tick_now();
		if sphere_result.status != .Ok
		{
			return {status=.Query_Failed, physics_status=sphere_result.status};
		}
		result.sphere_nanoseconds = u64(time.tick_diff(start, end));
		result.sphere_cast_hits = sphere_result.hit_count;
		result.sphere_cast_checksum = sphere_result.checksum;
	}
	if .Overlap in families
	{
		start := time.tick_now();
		overlap_result := family_execute(owner, .Overlap, mode);
		end := time.tick_now();
		if overlap_result.status != .Ok
		{
			return {status=.Query_Failed, physics_status=overlap_result.status};
		}
		result.overlap_nanoseconds = u64(time.tick_diff(start, end));
		result.overlap_hits = overlap_result.hit_count;
		result.overlap_checksum = overlap_result.checksum;
	}
	return result;
}
