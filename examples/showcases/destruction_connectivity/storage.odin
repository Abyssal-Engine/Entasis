// current bridge topology and contact demand share the case's bounded allocator
package destruction_connectivity

import "base:intrinsics"
import "core:mem"
import assets "entasis_examples:showcases/destruction_assets"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"

Bridge_Fracture_Event :: struct
{
	point, normal: physics.Vector3,
	impulse: f32,
	tick: u64,
}

case_reserve_collision_children :: proc(c: ^Case) -> physics.Status
{
	return assets.fracture_reserve_collision_children(&c.world, &c.description, c.collision_children_per_worker);
}

Bridge_Material_Rows :: struct
{
	member_tokens: []destruction.Fracture_Token,
	member_bodies: []physics.Body_Handle,
	member_origins: []destruction.Chunk_ID,
	bond_origins: []destruction.Bond_ID,
	impact_damage: []f32,
	reactions: []Supported_Impact,
}

case_grow_span :: proc(c: ^Case, column: ^[]$T, count: int) -> physics.Status
{
	if count <= len(column^)
	{
		return .Ok;
	}
	if count > max(int) / size_of(T)
	{
		return .Capacity_Missing;
	}
	capacity: int = max(count, len(column^) + min(len(column^), max(int)/size_of(T) - len(column^)));
	next: []T;
	err: mem.Allocator_Error;
	next, err = make([]T, capacity, c.contact_allocator);
	if err != nil
	{
		return .Capacity_Missing;
	}
	if len(column^) > 0
	{
		intrinsics.mem_copy_non_overlapping(raw_data(next), raw_data(column^), len(column^) * size_of(T));
		_ = delete(column^, c.contact_allocator);
	}
	column^ = next;
	return .Ok;
}

case_reserve_rows :: proc(c: ^Case, table: ^Bridge_Material_Rows, chunks, bonds: int) -> physics.Status
{
	if case_grow_span(c, &table.member_tokens, chunks) != .Ok ||
		case_grow_span(c, &table.member_bodies, chunks) != .Ok ||
		case_grow_span(c, &table.member_origins, chunks) != .Ok ||
		case_grow_span(c, &table.reactions, chunks) != .Ok ||
		case_grow_span(c, &table.impact_damage, bonds) != .Ok ||
		case_grow_span(c, &table.bond_origins, bonds) != .Ok
	{
		return .Capacity_Missing;
	}
	return .Ok;
}

case_release_rows :: proc(c: ^Case, table: ^Bridge_Material_Rows)
{
	delete(table.member_tokens, c.contact_allocator);
	delete(table.member_bodies, c.contact_allocator);
	delete(table.member_origins, c.contact_allocator);
	delete(table.reactions, c.contact_allocator);
	delete(table.impact_damage, c.contact_allocator);
	delete(table.bond_origins, c.contact_allocator);
	table^ = {};
}

// the caller's allowance survives each successful operation. a later reserve
// or commit can use storage released by acknowledgement under the current limit
case_operation_backing :: proc(c: ^Case) -> memory.Backing_Budget
{
	if c.backing == nil
	{
		return {};
	}
	retained: u64 = c.allocator.retained;
	if c.backing_checkpoint != nil
	{
		c.backing_checkpoint^ = retained;
	}
	operation: memory.Backing_Budget = c.backing^;
	operation.available = min(operation.available, c.allocator.limit-min(c.allocator.limit, retained));
	return operation;
}

case_operation_result :: proc(c: ^Case, operation: memory.Backing_Budget, status: destruction.Session_Status) -> physics.Status
{
	if c.backing != nil && (status != .Ok || operation.required > operation.available || operation.allocation != .Ok)
	{
		c.backing^ = operation;
	}
	return assets.fracture_session_status(status);
}

case_reserve_replacement :: proc(c: ^Case, children, members, bonds: int) -> physics.Status
{
	if children > int(max(i32)) - c.token_count - PROJECTILE_COUNT - 1
	{
		return .Capacity_Missing;
	}
	bodies: int = c.token_count + children + PROJECTILE_COUNT + 1;
	if case_reserve_rows(c, &c.rows, members, bonds) != .Ok ||
		case_reserve_rows(c, &c.next_rows, members, bonds) != .Ok ||
		case_grow_span(c, &c.commands, bonds) != .Ok ||
		case_grow_span(c, &c.motions, bodies) != .Ok ||
		assets.fracture_live_reserve(&c.live, &c.world_pool, c.token_count + children) != .Ok
	{
		return .Capacity_Missing;
	}
	if bodies > int(c.description.capacity.bodies)
	{
		capacity: physics.Capacity_Hints = c.description.capacity;
		capacity.bodies = i32(max(bodies, min(2 * int(capacity.bodies), int(max(i32)))));
		status: physics.Status = physics.world_ensure_capacity(&c.world, capacity);
		if status != .Ok
		{
			return status;
		}
		c.description.capacity = capacity;
	}
	bodies = int(c.description.capacity.bodies);
	if physics.collision_property_ensure_capacity(&c.properties, bodies, STATIC_COUNT) != .Ok ||
		physics.contact_user_table_ensure_capacity(&c.users, bodies, STATIC_COUNT) != .Ok
	{
		return .Capacity_Missing;
	}
	operation := case_operation_backing(c);
	reserve := destruction.session_reserve(&c.session, 0, 1, bodies, &operation if c.backing != nil else nil);
	return case_operation_result(c, operation, reserve);
}

// a capacity refusal leaves the solved step undrained. the next attempt uses
// the actual current pair count or the requested Begin/Persist/End output
case_drain_contacts :: proc(c: ^Case) -> physics.Status
{
	for
	{
		required: int;
		status: physics.Status;
		c.contact_count, required, status = physics.contact_events_drain(&c.tracker, c.contact_events);
		if status != .Capacity_Missing
		{
			return status;
		}
		if required > physics.contact_tracker_capacity(&c.tracker)
		{
			status = physics.contact_tracker_ensure_capacity(&c.tracker, required);
			if status != .Ok
			{
				return status;
			}
		}
		else if required <= len(c.contact_events)
		{
			return status;
		}
		if case_grow_span(c, &c.contact_events, required) != .Ok
		{
			return .Capacity_Missing;
		}
	}
}

case_clear_rubble :: proc(c: ^Case, backing: ^memory.Backing_Budget = nil) -> (assets.Fracture_Clear, physics.Status)
{
	if c.stopped_status != .Ok
	{
		return {}, c.stopped_status;
	}
	before: memory.Buffer(physics.Body_Handle);
	old_count: int = c.token_count;
	allocation: memory.Memory_Status;
	before, allocation = memory.buffer_pool_take(&c.world_pool, physics.Body_Handle, old_count);
	if allocation != .Ok
	{
		return {}, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(&c.world_pool, &before);
	intrinsics.mem_copy_non_overlapping(before.memory, raw_data(c.body_handles), old_count * size_of(physics.Body_Handle));
	result, status := assets.fracture_clear_rubble(&c.live, &c.world, &c.world_pool, &c.session, backing);
	c.clear = result;
	if status == .Ok
	{
		c.last_batch_completed, c.last_batch_no_cuts, c.last_batch_numerical_refusals = 0, 0, 0;
		c.last_batch_material_limited = .Missing;
	}
	for handle in before.memory[:old_count]
	{
		_, body_status := physics.body_get(&c.world, handle);
		if body_status == .Not_Found
		{
			_ = physics.collision_property_remove_body(&c.properties, handle);
			_ = physics.contact_user_remove_body(&c.users, handle);
		}
	}
	if result.count == 0
	{
		return result, status;
	}
	c.topology_revision += 1;
	view, native := destruction.session_geometry(&c.session, c.root);
	if native != .Ok
	{
		return result, assets.fracture_session_status(native);
	}
	c.member_count, c.bond_count = len(view.asset.chunks), len(view.asset.bonds);
	for origin, index in view.authored_chunk_ids
	{
		c.member_origins[index] = origin;
	}
	for bond, index in view.asset.bonds
	{
		a, b: destruction.Chunk_ID = view.authored_chunk_ids[int(bond.a)], view.authored_chunk_ids[int(bond.b)];
		c.bond_origins[index] = destruction.ASSET_BOND_PARENT_NONE;
		for edge in destruction.asset_neighbors(&c.asset, a)
		{
			if edge.neighbor == b
			{
				c.bond_origins[index] = edge.bond;
				break;
			}
		}
	}
	c.last_hit, c.cut_member_count = {}, 0;
	refresh: physics.Status = case_refresh_members(c);
	c.stopped_status = status if status != .Ok else refresh;
	return result, c.stopped_status;
}
