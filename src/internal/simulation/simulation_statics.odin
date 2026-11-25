// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import collections "entasis:collections"


simulation_add_static_internal :: proc (
	simulation: ^Simulation, description: ^Static_Description,
	awaken_bodies: Reference_State,
	global_position: ^Global_Position = nil,
	filter: Static_Awakening_Filter_Proc = nil, filter_context: rawptr = nil,
) -> (Static_Handle, Physics_Status)
{
	if simulation == nil || simulation.state != .Ready
	{
		return static_handle_invalid(), .Disposed;
	}
	if static_description_validate(description) != .Ok
	{
		return static_handle_invalid(), .Invalid_Description;
	}
	position: Tree_Position = tree_position_from_local(description.pose.position);
	when PRECISION_MODE == .Double_Coordinates
	{
		if global_position != nil
		{
			position = global_position^;
			if world_precision_position_validate(position) != .Ok
			{
				return static_handle_invalid(), .Invalid_Argument;
			}
		}
	}
	if awaken_bodies == .Present || (PRECISION_MODE == .Double_Coordinates && global_position != nil)
	{
		bounds, bounds_status := broad_phase_shape_bounds(
			simulation_shape_registry(simulation), description.shape,
			position, description.pose.orientation,
		);
		if bounds_status != .Ok
		{
			return static_handle_invalid(), bounds_status;
		}
		if awaken_bodies == .Present
		{
			wake_status := simulation_awaken_inactive_bodies_in_bounds_filtered(
				simulation, bounds, filter, filter_context,
			);
			if wake_status != .Ok
			{
				return static_handle_invalid(), wake_status;
			}
		}
	}
	handle, status := statics_add(&simulation.statics, description);
	if status != .Ok
	{
		return handle, status;
	}
	when PRECISION_MODE == .Double_Coordinates
	{
		if global_position != nil
		{
			_ = statics_set_global_position(&simulation.statics, handle, position);
		}
	}
	status = broad_phase_add_static(&simulation.broad_phase, handle);
	if status != .Ok
	{
		_ = statics_remove(&simulation.statics, handle);
		return static_handle_invalid(), status;
	}
	return handle, .Ok;
}

simulation_add_static :: proc (
	simulation: ^Simulation, description: ^Static_Description,
) -> (Static_Handle, Physics_Status)
{
	return simulation_add_static_internal(simulation, description, .Present);
}

simulation_add_static_without_awakening_bodies :: proc (
	simulation: ^Simulation, description: ^Static_Description,
) -> (Static_Handle, Physics_Status)
{
	return simulation_add_static_internal(simulation, description, .Missing);
}

simulation_awaken_inactive_bodies_in_bounds_filtered :: proc (
	simulation: ^Simulation, bounds: Tree_Bounds,
	filter: Static_Awakening_Filter_Proc, user_context: rawptr,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	leaves := simulation.broad_phase.leaf_scratch;
	leaf_count, status := tree_query_overlaps(&simulation.broad_phase.static_tree, bounds, leaves);
	if status != .Ok
	{
		return status;
	}
	set_count := 0;
	for candidate_index in 0 ..< leaf_count
	{
		leaf_index := int(leaves.memory[candidate_index]);
		if leaf_index < 0 || leaf_index >= simulation.broad_phase.static_tree.leaf_count
		{
			return .Invalid_Description;
		}
		reference := simulation.broad_phase.static_leaves.memory[leaf_index];
		if collidable_reference_mobility(reference) != .Dynamic
		{
			continue;
		}
		handle := Body_Handle{collidable_reference_raw_handle(reference)};
		if filter != nil && filter(user_context, handle) != .Allow
		{
			continue;
		}
		location, resolve_status := bodies_resolve(&simulation.bodies, handle);
		if resolve_status != .Ok
		{
			return resolve_status;
		}
		if location.set_index <= BODIES_ACTIVE_SET_INDEX
		{
			continue;
		}
		leaves.memory[set_count] = location.set_index;
		set_count += 1;
	}
	if set_count == 0
	{
		return .Ok;
	}
	if set_count == 1
	{
		return island_awakener_awaken_set(&simulation.awakener, int(leaves.memory[0]));
	}
	sort_status := collections.quick_sort_keys(leaves.memory, 0, set_count - 1, collections.primitive_i32_comparer());
	if sort_status != .Ok
	{
		return .Invalid_Description;
	}
	unique_count: int = 1;
	for set_index in leaves.memory[1:set_count]
	{
		if set_index != leaves.memory[unique_count - 1]
		{
			leaves.memory[unique_count] = set_index;
			unique_count += 1;
		}
	}
	if unique_count == 1
	{
		return island_awakener_awaken_set(&simulation.awakener, int(leaves.memory[0]));
	}
	// each wake can grow the active tree and replace its query scratch. reserve
	// the active leaf upper bound while the sorted candidate prefix is intact
	broad_phase: ^Broad_Phase = &simulation.broad_phase;
	active_capacity: int = broad_phase.active_tree.leaf_count;
	for set_index in leaves.memory[:unique_count]
	{
		body_count: int = simulation.bodies.sets.memory[set_index].count;
		if body_count > max(int) - active_capacity
		{
			return .Capacity_Missing;
		}
		active_capacity += body_count;
	}
	scratch_capacity: int = max(active_capacity, broad_phase.static_tree.leaf_count);
	status = physics_ensure_buffer_capacity(broad_phase.pool, &broad_phase.leaf_scratch, scratch_capacity, unique_count);
	if status != .Ok
	{
		return status;
	}
	leaves = broad_phase.leaf_scratch;
	for set_index in leaves.memory[:unique_count]
	{
		status = island_awakener_awaken_set(&simulation.awakener, int(set_index));
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

simulation_remove_static_internal :: proc (
	simulation: ^Simulation, handle: Static_Handle, awaken_bodies: Reference_State,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	if awaken_bodies == .Present && (simulation.triggers==nil || trigger_static_member(simulation.triggers, handle) == .Missing)
	{
		static_description, description_status := statics_get_description(
			&simulation.statics, handle,
		);
		if description_status != .Ok
		{
			return description_status;
		}
		position: Tree_Position;
		position, description_status = broad_phase_static_handle_position(&simulation.broad_phase, handle);
		if description_status != .Ok
		{
			return description_status;
		}
		bounds, bounds_status := broad_phase_shape_bounds(
			simulation_shape_registry(simulation), static_description.shape,
			position, static_description.pose.orientation,
		);
		if bounds_status != .Ok
		{
			return bounds_status;
		}
		status := mixed_colliders_awaken_static(
			simulation, handle, &static_description, &static_description,
			position, position, bounds, nil, nil,
		);
		if status != .Ok
		{
			return status;
		}
	}
	reference, referenced := collidable_reference_static(handle);
	if referenced != .Ok
	{
		return .Not_Found;
	}
	status := simulation_prepare_contact_retirement(simulation, reference);
	if status != .Ok
	{
		return status;
	}
	status = broad_phase_remove_static(&simulation.broad_phase, handle);
	if status != .Ok
	{
		return status;
	}
	simulation_commit_contact_retirement(simulation, reference);
	return statics_remove(&simulation.statics, handle);
}

simulation_remove_static :: proc (
	simulation: ^Simulation, handle: Static_Handle,
) -> Physics_Status
{
	return simulation_remove_static_internal(simulation, handle, .Present);
}

simulation_remove_static_without_awakening_bodies :: proc (
	simulation: ^Simulation, handle: Static_Handle,
) -> Physics_Status
{
	return simulation_remove_static_internal(simulation, handle, .Missing);
}

simulation_apply_static_description_internal :: proc (
	simulation: ^Simulation, handle: Static_Handle,
	description: ^Static_Description, awaken_bodies: Reference_State,
	global_position: ^Global_Position = nil,
	filter: Static_Awakening_Filter_Proc = nil, filter_context: rawptr = nil,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	if static_description_validate(description) != .Ok
	{
		return .Invalid_Description;
	}
	old_description, old_status := statics_get_description(
		&simulation.statics, handle,
	);
	if old_status != .Ok
	{
		return old_status;
	}
	old_position, position_status := broad_phase_static_handle_position(&simulation.broad_phase, handle);
	if position_status != .Ok
	{
		return position_status;
	}
	// geometry may overflow the finite float tree even when its center is valid
	// admit the replacement before changing membership, including no-wake calls
	next_position: Tree_Position = tree_position_from_local(description.pose.position);
	when PRECISION_MODE == .Double_Coordinates
	{
		if global_position != nil
		{
			next_position = global_position^;
			if world_precision_position_validate(next_position) != .Ok
			{
				return .Invalid_Argument;
			}
		}
	}
	new_bounds: Tree_Bounds;
	bounds_status: Physics_Status;
	new_bounds, bounds_status = broad_phase_shape_bounds(
		simulation_shape_registry(simulation), description.shape, next_position, description.pose.orientation,
	);
	if bounds_status != .Ok
	{
		return bounds_status;
	}
	if awaken_bodies == .Present && (simulation.triggers==nil || trigger_static_member(simulation.triggers, handle) == .Missing)
	{
		old_bounds, old_bounds_status := broad_phase_shape_bounds(
			simulation_shape_registry(simulation), old_description.shape, old_position, old_description.pose.orientation,
		);
		if old_bounds_status != .Ok
		{
			return old_bounds_status;
		}
		status := mixed_colliders_awaken_static(
			simulation, handle, &old_description, description, old_position, next_position,
			tree_bounds_merge(old_bounds, new_bounds), filter, filter_context,
		);
		if status != .Ok
		{
			return status;
		}
	}
	replace_shape: Reference_State = .Present if old_description.shape != description.shape else .Missing;
	reference: Collidable_Reference;
	status: Physics_Status;
	if replace_shape == .Present
	{
		reference, _ = collidable_reference_static(handle);
		status = simulation_prepare_contact_retirement(simulation, reference);
		if status != .Ok
		{
			return status;
		}
	}
	status = broad_phase_remove_static(&simulation.broad_phase, handle);
	if status != .Ok
	{
		return status;
	}
	replacement: ^Global_Position;
	rollback: ^Global_Position;
	when PRECISION_MODE == .Double_Coordinates
	{
		replacement = &next_position;
		rollback = &old_position;
	}
	status = statics_apply_description(&simulation.statics, handle, description, replacement);
	if status != .Ok
	{
		_ = broad_phase_add_static(&simulation.broad_phase, handle);
		return status;
	}
	status = broad_phase_add_static(&simulation.broad_phase, handle);
	if status != .Ok
	{
		_ = statics_apply_description(
			&simulation.statics, handle, &old_description, rollback,
		);
		_ = broad_phase_add_static(&simulation.broad_phase, handle);
		return status;
	}
	if replace_shape == .Present
	{
		simulation_commit_contact_retirement(simulation, reference);
	}
	return .Ok;
}

simulation_apply_static_description :: proc (
	simulation: ^Simulation, handle: Static_Handle,
	description: ^Static_Description,
) -> Physics_Status
{
	return simulation_apply_static_description_internal(
		simulation, handle, description, .Present,
	);
}

simulation_apply_static_description_without_awakening_bodies :: proc (
	simulation: ^Simulation, handle: Static_Handle,
	description: ^Static_Description,
) -> Physics_Status
{
	return simulation_apply_static_description_internal(
		simulation, handle, description, .Missing,
	);
}

simulation_set_static_shape :: proc (
	simulation: ^Simulation, handle: Static_Handle, shape: Typed_Index,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	description, status := statics_get_description(&simulation.statics, handle);
	if status != .Ok
	{
		return status;
	}
	position: Tree_Position;
	position, status = broad_phase_static_handle_position(&simulation.broad_phase, handle);
	if status != .Ok
	{
		return status;
	}
	position_override: ^Global_Position;
	when PRECISION_MODE == .Double_Coordinates
	{
		position_override = &position;
	}
	description.shape = shape;
	return simulation_apply_static_description_internal(
		simulation, handle, &description, .Present, position_override,
	);
}

simulation_set_static_shape_without_awakening_bodies :: proc (
	simulation: ^Simulation, handle: Static_Handle, shape: Typed_Index,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	description, status := statics_get_description(&simulation.statics, handle);
	if status != .Ok
	{
		return status;
	}
	position: Tree_Position;
	position, status = broad_phase_static_handle_position(&simulation.broad_phase, handle);
	if status != .Ok
	{
		return status;
	}
	position_override: ^Global_Position;
	when PRECISION_MODE == .Double_Coordinates
	{
		position_override = &position;
	}
	description.shape = shape;
	return simulation_apply_static_description_internal(
		simulation, handle, &description, .Missing, position_override,
	);
}
