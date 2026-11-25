// stable geometric blocks own presentation nodes, and the Session owns the native cut lifecycle
package destruction_slice

import memory "entasis:memory"

import destruction "entasis:destruction"
import physics "entasis:physics"
import mesh_cut "mesh_cut"

Case_Admission_Outcome :: enum u8
{
	None, Budget_Exceeded, Out_Of_Memory,
}

Case_Admission :: struct
{
	outcome: Case_Admission_Outcome,
	required, available: u64,
}

Case_Budget :: struct
{
	pool_limit, step_limit: u64,
	admission: ^Case_Admission,
}

UNBOUNDED_CASE_BUDGET :: Case_Budget{pool_limit=max(u64), step_limit=max(u64)};

case_admission_clear :: proc "contextless" (admission: ^Case_Admission)
{
	if admission != nil
	{
		admission^ = {};
	}
}

case_admission_bytes :: proc "contextless" (admission: ^Case_Admission, required, available: u64)
{
	if admission != nil && required > available
	{
		admission^ = {outcome=.Budget_Exceeded, required=required, available=available};
	}
}

case_allocation_status :: proc "contextless" (status: memory.Memory_Status, admission: ^Case_Admission) -> physics.Status
{
	if status == .Ok
	{
		return .Ok;
	}
	if status == .Out_Of_Memory && admission != nil
	{
		admission.outcome = .Out_Of_Memory;
	}
	return .Capacity_Missing;
}

case_admission_backing :: proc "contextless" (admission: ^Case_Admission, backing: memory.Backing_Budget)
{
	case_admission_bytes(admission, backing.required, backing.available);
	if backing.allocation == .Out_Of_Memory
	{
		_ = case_allocation_status(backing.allocation, admission);
	}
}

case_byte_limit :: proc "contextless" (retained, additional: u64) -> u64
{
	return retained+min(additional, max(u64)-retained);
}

case_remaining_bytes :: proc "contextless" (limit, retained: u64) -> u64
{
	return limit-min(retained, limit);
}

case_staged_bytes :: proc "contextless" (c: ^Case) -> u64
{
	bytes: u64;
	for &proxy in c.path.proxies
	{
		bytes += mesh_cut.bytes(&proxy);
	}
	for &visual in c.pending_visual
	{
		bytes += mesh_cut.bytes(&visual);
	}
	return bytes;
}

case_path_admitted_bytes :: proc(c: ^Case) -> u64
{
	return memory.buffer_pool_total_allocated_byte_count(&c.storage_pool)+
		memory.buffer_pool_total_allocated_byte_count(&c.source_context.pool)+
		memory.buffer_pool_total_allocated_byte_count(&c.session.pool);
}

case_path_limit :: proc "contextless" (c: ^Case) -> u64
{
	return c.path.scratch_byte_limit;
}

case_budget_pool_limit :: proc(c: ^Case, budget: Case_Budget) -> u64
{
	limit: u64 = budget.pool_limit;
	if c.pending_head < c.pending_count
	{
		limit = min(limit, case_path_limit(c));
	}
	if budget.step_limit != max(u64)
	{
		limit = min(limit, case_remaining_bytes(budget.step_limit, case_staged_bytes(c)));
	}
	return limit;
}

case_convex_backing_limit :: proc(c: ^Case, budget: Case_Budget) -> u64
{
	limit: u64 = case_budget_pool_limit(c, budget);
	return limit if limit == max(u64) else
		case_remaining_bytes(limit, memory.buffer_pool_total_allocated_byte_count(&c.session.pool));
}

case_backing_budget :: proc(c: ^Case, budget: Case_Budget) -> memory.Backing_Budget
{
	limit: u64 = case_budget_pool_limit(c, budget);
	return {available=limit if limit == max(u64) else case_remaining_bytes(limit, case_path_admitted_bytes(c))};
}

// borrowed records remain at one address until case_destroy releases their block
case_cut_record :: proc "contextless" (c: ^Case, index: int) -> ^Cut_Record
{
	remaining: int = index;
	for block in c.record_blocks[:c.block_count]
	{
		if remaining < int(block.length)
		{
			return &block.memory[remaining];
		}
		remaining -= int(block.length);
	}
	unreachable();
}

// logical node IDs and borrowed node addresses survive all later storage growth
case_node :: proc "contextless" (c: ^Case, index: int) -> ^Fracture_Node
{
	if index < ROOT_COUNT
	{
		return &c.root_nodes[index];
	}
	child: int = index-ROOT_COUNT;
	return &case_cut_record(c, child/2).nodes[child%2];
}

// retained Case and cooking blocks plus heap-owned visual products. the World
// pool remains separately scoped, and the source cooking pool is counted once
case_storage_bytes :: proc (c: ^Case) -> u64
{
	bytes: u64 = case_path_admitted_bytes(c)+case_staged_bytes(c);
	for index: int = 0; index < c.node_count; index += 1
	{
		bytes += mesh_cut.bytes(&case_node(c, index).visual);
		bytes += mesh_cut.bytes(&case_node(c, index).proxy);
	}
	return bytes;
}

// return zero when the current block still has room for the next cut
case_record_block_requirement :: proc(c: ^Case) -> (int, physics.Status)
{
	if c.cut_count < c.record_capacity
	{
		return 0, .Ok;
	}
	count: int = max(1, (16<<10)/size_of(Cut_Record));
	if c.block_count > 0
	{
		previous: int = int(c.record_blocks[c.block_count-1].length);
		if previous > int(max(i32))/2
		{
			return 0, .Capacity_Missing;
		}
		count = previous*2;
	}
	if c.block_count == len(c.record_blocks) || count > max(int)-c.record_capacity
	{
		return 0, .Capacity_Missing;
	}
	return count, .Ok;
}

case_record_prepare :: proc (c: ^Case, budget: Case_Budget = UNBOUNDED_CASE_BUDGET) -> physics.Status
{
	count: int;
	status: physics.Status;
	count, status = case_record_block_requirement(c);
	if status != .Ok
	{
		return status;
	}
	if count > 0
	{
		block: memory.Buffer(Cut_Record);
		if c.pending_head < c.pending_count
		{
			slots: [memory.BUFFER_POOL_POWER_COUNT]int;
			if case_path_scratch_slot(block, count, slots[:]) != .Ok ||
				case_path_admit_slots(c, slots[:], budget) != .Ok
			{
				return .Capacity_Missing;
			}
		}
		memory_status: memory.Memory_Status;
		block, memory_status = memory.buffer_pool_take(&c.storage_pool, Cut_Record, count);
		if memory_status != .Ok
		{
			return case_allocation_status(memory_status, budget.admission);
		}
		c.record_blocks[c.block_count] = block;
		c.block_count += 1;
		c.record_capacity += count;
	}
	if c.cut_count == c.record_count
	{
		record: ^Cut_Record = case_cut_record(c, c.cut_count);
		record^ = {};
		c.record_count += 1;
	}
	return .Ok;
}

case_cut_storage_prepare :: proc (c: ^Case, node: ^Fracture_Node, budget: Case_Budget) -> physics.Status
{
	if c.node_count > max(int)-2 || c.cut_count == max(int) || node.depth == max(u32)
	{
		return .Capacity_Missing;
	}
	status: physics.Status = case_record_prepare(c, budget);
	if status != .Ok
	{
		return status;
	}
	needed: int = c.body_count+2;
	if needed > int(c.description.capacity.bodies)
	{
		capacity: i64 = i64(c.description.capacity.bodies)*2;
		capacity = max(capacity, i64(needed));
		if capacity > i64(max(i32))/16
		{
			return .Capacity_Missing;
		}
		hints: physics.Capacity_Hints = c.description.capacity;
		hints.bodies, hints.shapes_per_type = i32(capacity), i32(capacity);
		hints.constraints = i32(capacity*12);
		hints.broad_phase_candidates, hints.pairs = i32(capacity*16), i32(capacity*16);
		hints.inactive_pairs, hints.pending_pairs_per_worker = hints.pairs, hints.pairs;
		status = physics.world_ensure_capacity(&c.world, hints);
		if status != .Ok
		{
			return status;
		}
		c.description.capacity = hints;
	}
	return .Ok;
}

case_cut_capacity :: proc (c: ^Case, node: ^Fracture_Node, budget: Case_Budget) -> (destruction.Fracture_Limits, physics.Status)
{
	status: physics.Status = case_cut_storage_prepare(c, node, budget);
	if status != .Ok
	{
		return {}, status;
	}
	limits: destruction.Fracture_Limits = {points=max(int), faces=max(int), indices=max(int),
		cut_depth=node.depth+1, fragments=2, output_bytes=max(u64), working_bytes=max(u64)};
	backing: memory.Backing_Budget = case_backing_budget(c, budget);
	if destruction.session_reserve(&c.session, c.session.object_count + 2, 1, int(c.description.capacity.bodies),
		backing=&backing if backing.available != max(u64) || budget.admission != nil else nil) != .Ok
	{
		case_admission_backing(budget.admission, backing);
		return {}, .Capacity_Missing;
	}
	return limits, .Ok;
}
