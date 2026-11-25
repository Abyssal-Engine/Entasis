// reserve actual physical leaf work for this step's potentially overlapping body pairs
package destruction_slice

import math "entasis:math"
import memory "entasis:memory"

import destruction "entasis:destruction"
import physics "entasis:physics"

Slice_Collision_Root :: enum u8
{
	Convex, Tree,
}

Slice_Collision_Body :: struct
{
	bounds: physics.Bounding_Box,
	body: physics.Body_State,
	leaves: int,
	root: Slice_Collision_Root,
}

case_collision_body_bounds :: proc(c: ^Case, handle: physics.Body_Handle) -> (Slice_Collision_Body, physics.Status)
{
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&c.world, handle);
	if status != .Ok
	{
		return {}, status;
	}
	bounds, bounds_status := physics.body_motion_bounds(&c.world, &body, TIMESTEP);
	return {body=body, bounds=bounds, leaves=1}, bounds_status;
}

case_collision_leaf_envelope :: proc(c: ^Case, count: int, limit: u64) -> (u64, physics.Status)
{
	pairs: u64;
	for first: int = 0; first < count; first += 1
	{
		a: ^Slice_Collision_Body = &c.collision_bodies.memory[first];
		for second: int = first+1; second < count; second += 1
		{
			b: ^Slice_Collision_Body = &c.collision_bodies.memory[second];
			if (a.root == .Convex && b.root == .Convex) ||
				math.bounding_box_intersection_state(a.bounds, b.bounds) == .Separate
			{
				continue;
			}
			bound, status := physics.collision_child_pair_bound(&c.world, &a.body, &b.body, TIMESTEP, limit-pairs);
			if status != .Ok
			{
				return 0, status;
			}
			pairs += bound;
		}
	}
	return pairs, .Ok;
}

case_collision_scratch_slots :: proc(c: ^Case, slots: []int) -> physics.Status
{
	if (c.mesh_body_count == 0 && c.convex_body_count == 0) ||
		destruction.session_has_outstanding_requests(&c.session)
	{
		return .Ok;
	}
	return case_path_scratch_slot(c.collision_bodies, c.body_count, slots);
}

case_collision_prepare :: proc(c: ^Case, budget: Case_Budget) -> physics.Status
{
	if c.body_count > int(c.collision_bodies.length)
	{
		slots: [memory.BUFFER_POOL_POWER_COUNT]int;
		if case_path_scratch_slot(c.collision_bodies, c.body_count, slots[:]) != .Ok ||
			case_path_admit_slots(c, slots[:], budget) != .Ok
		{
			return .Capacity_Missing;
		}
	}
	if case_allocation_status(
		memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.collision_bodies, c.body_count, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	status: physics.Status;
	c.collision_bodies.memory[0], status = case_collision_body_bounds(c, c.floor);
	if status != .Ok
	{
		return status;
	}
	count: int = 1;
	for index: int = 0; index < c.node_count; index += 1
	{
		node: ^Fracture_Node = case_node(c, index);
		if node.state != .Live
		{
			continue;
		}
		body: ^Slice_Collision_Body = &c.collision_bodies.memory[count];
		body^, status = case_collision_body_bounds(c, node.body);
		if status != .Ok
		{
			return status;
		}
		if node.geometry == .Mesh
		{
			body.leaves = (len(node.proxy.exterior)+len(node.proxy.interior))/3;
			body.root = .Tree;
		}
		else if node.geometry == .Convex_Compound && node.cell_count > 1
		{
			body.leaves = node.cell_count;
			body.root = .Tree;
		}
		count += 1;
	}
	workers: int = int(c.description.threading.worker_count);
	// each worker owns an equal scratch partition. a full leaf product bounds
	// either hierarchical routing direction without querying a single tree leaf
	remaining: u64 = u64(c.description.capacity.collision_child_pairs)/u64(workers);
	bound_fits: physics.Status = .Ok;
	for first: int = 0; first < count && bound_fits == .Ok; first += 1
	{
		a: ^Slice_Collision_Body = &c.collision_bodies.memory[first];
		for second: int = first+1; second < count; second += 1
		{
			b: ^Slice_Collision_Body = &c.collision_bodies.memory[second];
			if (a.root == .Convex && b.root == .Convex) ||
				math.bounding_box_intersection_state(a.bounds, b.bounds) == .Separate
			{
				continue;
			}
			if u64(a.leaves) > remaining/u64(b.leaves)
			{
				bound_fits = .Capacity_Missing;
				break;
			}
			remaining -= u64(a.leaves)*u64(b.leaves);
		}
	}
	if bound_fits == .Ok
	{
		return .Ok;
	}
	limit: u64 = u64(int(max(i32))/physics.MAXIMUM_SOLVER_CONTACT_COUNT/workers);
	pairs: u64;
	pairs, status = case_collision_leaf_envelope(c, count, limit);
	if status != .Ok
	{
		return status;
	}
	// one worker may receive the whole overlapping batch. the shared scratch is
	// partitioned evenly, so each lane needs room for that concrete envelope
	required: i32 = i32(pairs*u64(workers));
	if required <= c.description.capacity.collision_child_pairs
	{
		return .Ok;
	}
	hints: physics.Capacity_Hints = c.description.capacity;
	hints.collision_child_pairs = i32(max(i64(required), min(i64(max(i32))/physics.MAXIMUM_SOLVER_CONTACT_COUNT,
		2*i64(hints.collision_child_pairs))));
	status = physics.world_ensure_capacity(&c.world, hints);
	if status == .Ok
	{
		c.description.capacity = hints;
	}
	return status;
}
