// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import memory "entasis:memory"

simulation_add_constraint :: proc (
	simulation: ^Simulation, body_handles: ^[4]Body_Handle, description: ^$T,
) -> (Constraint_Handle, Physics_Status)
{
	if simulation == nil || simulation.state != .Ready
	{
		return constraint_handle_invalid(), .Disposed;
	}
	if body_handles == nil || description == nil
	{
		return constraint_handle_invalid(), .Invalid_Argument;
	}
	type_id := constraint_description_type_id(T);
	body_count := int(constraint_description_body_count(T));
	_, type_status := constraint_type_registry_lookup(&simulation.solver.registry, type_id);
	if type_status != .Ok
	{
		return constraint_handle_invalid(), type_status;
	}
	for body_index in 0 ..< body_count
	{
		status := island_awakener_awaken_body(&simulation.awakener, body_handles[body_index]);
		if status != .Ok
		{
			return constraint_handle_invalid(), status;
		}
	}
	return solver_add(&simulation.solver, body_handles, description);
}

simulation_get_constraint_description_raw :: proc "contextless" (
	simulation: ^Simulation, handle: Constraint_Handle, type_id: i32,
	target: rawptr, target_size: int,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	if target == nil
	{
		return .Invalid_Argument;
	}
	if handle.value < 0 ||
	int(handle.value) >= int(simulation.solver.handle_to_constraint.length)
	{
		return .Not_Found;
	}
	location := simulation.solver.handle_to_constraint.memory[handle.value];
	if location.set_index == 0
	{
		return solver_get_description_raw(
			&simulation.solver, handle, type_id, target, target_size,
		);
	}
	record_index, resolve_status :=
	island_sleeper_resolve_inactive_constraint_index(
		&simulation.sleeper, handle,
	);
	if resolve_status != .Ok
	{
		return resolve_status;
	}
	record := &simulation.sleeper.inactive_constraints.memory[record_index];
	if record.type_id != type_id
	{
		return .Invalid_Argument;
	}
	type_record, lookup_status := constraint_type_registry_lookup(
		&simulation.solver.registry, type_id,
	);
	if lookup_status != .Ok
	{
		return lookup_status;
	}
	if target_size != int(type_record.description_size) ||
	target_size != int(record.description_size)
	{
		return .Invalid_Argument;
	}
	target_bytes := ([^]u8)(target);
	for index in 0 ..< target_size
	{
		target_bytes[index] = record.description[index];
	}
	return .Ok;
}

simulation_get_constraint_description :: proc "contextless" (
	simulation: ^Simulation, handle: Constraint_Handle, target: ^$T,
) -> Physics_Status
{
	return simulation_get_constraint_description_raw(
		simulation, handle, constraint_description_type_id(T),
		target, size_of(T),
	);
}

simulation_apply_constraint_description_raw :: proc (
	simulation: ^Simulation, handle: Constraint_Handle, type_id: i32,
	description: rawptr,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	if description == nil
	{
		return .Invalid_Argument;
	}
	if handle.value < 0 ||
	int(handle.value) >= int(simulation.solver.handle_to_constraint.length)
	{
		return .Not_Found;
	}
	location := simulation.solver.handle_to_constraint.memory[handle.value];
	if location.set_index == 0
	{
		return solver_apply_description_raw(
			&simulation.solver, handle, type_id, description,
		);
	}
	record_index, resolve_status :=
	island_sleeper_resolve_inactive_constraint_index(
		&simulation.sleeper, handle,
	);
	if resolve_status != .Ok
	{
		return resolve_status;
	}
	record := &simulation.sleeper.inactive_constraints.memory[record_index];
	if record.type_id != type_id
	{
		return .Invalid_Argument;
	}
	type_record, lookup_status := constraint_type_registry_lookup(
		&simulation.solver.registry, type_id,
	);
	if lookup_status != .Ok
	{
		return lookup_status;
	}
	if int(record.description_size) != int(type_record.description_size)
	{
		return .Invalid_Description;
	}
	validation_status: Physics_Status = constraint_type_validate_description(type_record,
		type_id, description,
	);
	if validation_status != .Ok
	{
		return validation_status;
	}
	awaken_status := island_awakener_awaken_set(
		&simulation.awakener, int(location.set_index),
	);
	if awaken_status != .Ok
	{
		return awaken_status;
	}
	return solver_apply_description_raw(
		&simulation.solver, handle, type_id, description,
	);
}

simulation_apply_constraint_description :: proc (
	simulation: ^Simulation, handle: Constraint_Handle, description: ^$T,
) -> Physics_Status
{
	return simulation_apply_constraint_description_raw(
		simulation, handle, constraint_description_type_id(T), description,
	);
}

simulation_remove_constraint :: proc (simulation: ^Simulation, handle: Constraint_Handle) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	_, resolve_status := solver_resolve(&simulation.solver, handle);
	if resolve_status == .Not_Found
	{
		if handle.value < 0 ||
		int(handle.value) >= int(simulation.solver.handle_to_constraint.length)
		{
			return .Not_Found;
		}
		location := simulation.solver.handle_to_constraint.memory[handle.value];
		if location.set_index <= 0
		{
			return .Not_Found;
		}
		_, inactive_status :=
		island_sleeper_resolve_inactive_constraint_index(
			&simulation.sleeper, handle,
		);
		if inactive_status != .Ok
		{
			return inactive_status;
		}
		status := island_awakener_awaken_set(
			&simulation.awakener, int(location.set_index),
		);
		if status != .Ok
		{
			return status;
		}
	}
	else if resolve_status != .Ok
	{
		return resolve_status;
	}
	status := solver_remove(&simulation.solver, handle);
	if status == .Ok
	{
		pair_cache_forget_active_constraint(&simulation.narrow_phase.pair_cache, handle, simulation.restitution);
	}
	return status;
}

simulation_contact_pair_matches :: proc "contextless" (pair: Collidable_Pair, reference: Collidable_Reference) -> Reference_State
{
	return .Present if collidable_reference_same_instance(pair.a, reference) == .Present ||
		collidable_reference_same_instance(pair.b, reference) == .Present else .Missing;
}

simulation_prepare_contact_retirement :: proc (simulation: ^Simulation, reference: Collidable_Reference,
	maximum_body_removals: int = 0) -> Physics_Status
{
	cache: ^Pair_Cache = &simulation.narrow_phase.pair_cache;
	solver: ^Solver = &simulation.solver;
	count: int;
	for index in 0 ..< cache.mapping.count
	{
		pair: Collidable_Pair = cache.mapping.keys.memory[index];
		if simulation_contact_pair_matches(pair, reference) == .Missing
		{
			continue;
		}
		primary: Constraint_Cache = cache.mapping.values.memory[index];
		for ordinal in 0 ..< pair_cache_constraint_count(cache, pair)
		{
			stored, _ := pair_cache_constraint_at(cache, pair, primary, ordinal);
			_, status := solver_resolve(solver, stored.constraint_handle);
			if status != .Ok
			{
				return status;
			}
			count += 1;
		}
	}
	for index in 0 ..< cache.inactive_count
	{
		entry: Inactive_Pair_Cache_Entry = cache.inactive_entries.memory[index];
		if simulation_contact_pair_matches(entry.pair, reference) == .Missing
		{
			continue;
		}
		for ordinal in 0 ..< pair_cache_constraint_count(cache, entry.pair)
		{
			stored, _ := pair_cache_constraint_at(cache, entry.pair, entry.cache, ordinal);
			_, status := island_sleeper_resolve_inactive_constraint_index(&simulation.sleeper, stored.constraint_handle);
			if status != .Ok
			{
				return status;
			}
			count += 1;
		}
	}
	count = max(count, maximum_body_removals);
	if count == 0
	{
		return .Ok;
	}
	if count > max(int)-solver.handle_pool.available_id_count
	{
		return .Capacity_Missing;
	}
	return physics_memory_status(memory.id_pool_ensure_capacity(&solver.handle_pool,
		solver.handle_pool.available_id_count+count, solver.pool));
}

// retire every physical region of each matched parent without waking sleeping bodies
simulation_commit_contact_retirement :: proc (simulation: ^Simulation, reference: Collidable_Reference)
{
	cache: ^Pair_Cache = &simulation.narrow_phase.pair_cache;
	solver: ^Solver = &simulation.solver;
	sleeper: ^Island_Sleeper = &simulation.sleeper;
	for index := cache.mapping.count-1; index >= 0; index -= 1
	{
		pair: Collidable_Pair = cache.mapping.keys.memory[index];
		if simulation_contact_pair_matches(pair, reference) == .Missing
		{
			continue;
		}
		primary: Constraint_Cache = cache.mapping.values.memory[index];
		for ordinal in 0 ..< pair_cache_constraint_count(cache, pair)
		{
			stored, _ := pair_cache_constraint_at(cache, pair, primary, ordinal);
			transaction: Solver_Constraint_Remove_Transaction = solver_prepare_remove_transaction_trusted(solver, stored.constraint_handle);
			solver_commit_remove_transaction(solver, &transaction);
		}
		pair_cache_commit_remove(cache, pair);
	}
	for index := cache.inactive_count-1; index >= 0; index -= 1
	{
		entry: Inactive_Pair_Cache_Entry = cache.inactive_entries.memory[index];
		if simulation_contact_pair_matches(entry.pair, reference) == .Missing
		{
			continue;
		}
		for ordinal in 0 ..< pair_cache_constraint_count(cache, entry.pair)
		{
			stored, _ := pair_cache_constraint_at(cache, entry.pair, entry.cache, ordinal);
			handle: Constraint_Handle = stored.constraint_handle;
			record_index: int = int(solver.handle_to_constraint.memory[handle.value].index_in_type_batch);
			sleeper.inactive_constraint_count -= 1;
			if record_index < sleeper.inactive_constraint_count
			{
				moved: ^Inactive_Constraint_Record = &sleeper.inactive_constraints.memory[sleeper.inactive_constraint_count];
				sleeper.inactive_constraints.memory[record_index] = moved^;
				solver.handle_to_constraint.memory[moved.handle.value].index_in_type_batch = i32(record_index);
			}
			sleeper.inactive_constraints.memory[sleeper.inactive_constraint_count] = {};
			solver.handle_to_constraint.memory[handle.value] = constraint_location_missing();
			_ = memory.id_pool_return_unsafely(&solver.handle_pool, handle.value);
			pair_cache_unbind_constraint(cache, handle);
		}
		pair_cache_forget_region_supplement(cache, entry.pair);
		pair_cache_compact_inactive_root(cache, index);
	}
	if simulation.restitution != nil
	{
		restitution_storage_invalidate(simulation.restitution, restitution_key(reference));
	}
}
