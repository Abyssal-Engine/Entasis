// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation


simulation_add_body :: proc (
	simulation: ^Simulation, description: ^Body_Description,
	global_position: ^Global_Position = nil,
) -> (Body_Handle, Physics_Status)
{
	if simulation == nil || simulation.state != .Ready
	{
		return body_handle_invalid(), .Disposed;
	}
	when PRECISION_MODE == .Double_Coordinates
	{
		if global_position != nil
		{
			if world_precision_position_validate(global_position^) != .Ok
			{
				return body_handle_invalid(), .Invalid_Argument;
			}
			if body_description_validate(description) != .Ok
			{
				return body_handle_invalid(), .Invalid_Description;
			}
			if typed_index_state(description.collidable.shape) == .Present
			{
				_, bounds_status := broad_phase_shape_bounds(
					simulation_shape_registry(simulation), description.collidable.shape,
					global_position^, description.pose.orientation,
				);
				if bounds_status != .Ok
				{
					return body_handle_invalid(), bounds_status;
				}
			}
		}
	}
	handle, status := bodies_add(&simulation.bodies, description);
	if status != .Ok
	{
		return handle, status;
	}
	when PRECISION_MODE == .Double_Coordinates
	{
		if global_position != nil
		{
			_ = bodies_set_global_position(&simulation.bodies, handle, global_position^);
		}
	}
	if typed_index_state(description.collidable.shape) == .Present
	{
		status = broad_phase_add_body(&simulation.broad_phase, handle);
		if status != .Ok
		{
			_ = bodies_remove(&simulation.bodies, handle);
			return body_handle_invalid(), status;
		}
	}
	return handle, .Ok;
}

simulation_remove_body :: proc (simulation: ^Simulation, handle: Body_Handle) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	status := island_awakener_awaken_body(&simulation.awakener, handle);
	if status != .Ok
	{
		return status;
	}
	location, resolve_status := bodies_resolve(&simulation.bodies, handle);
	if resolve_status != .Ok
	{
		return resolve_status;
	}
	constraints := &simulation.bodies.sets.memory[location.set_index].constraints.memory[location.index];
	for constraints.count > 0
	{
		constraint := constraints.span.memory[constraints.count - 1].connecting_constraint_handle;
		status = solver_remove(&simulation.solver, constraint);
		if status != .Ok
		{
			return status;
		}
		pair_cache_forget_active_constraint(&simulation.narrow_phase.pair_cache, constraint, simulation.restitution);
	}
	if typed_index_state(simulation.bodies.sets.memory[location.set_index].collidables.memory[location.index].shape) == .Present
	{
		status = broad_phase_remove_body(&simulation.broad_phase, handle);
		if status != .Ok
		{
			return status;
		}
	}
	return bodies_remove(&simulation.bodies, handle);
}

simulation_apply_body_description :: proc (
	simulation: ^Simulation, handle: Body_Handle, description: ^Body_Description,
	global_position: ^Global_Position = nil,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	validation: Physics_Status = body_description_validate(description);
	if validation != .Ok
	{
		return validation;
	}
	when PRECISION_MODE == .Double_Coordinates
	{
		if global_position != nil && world_precision_position_validate(global_position^) != .Ok
		{
			return .Invalid_Argument;
		}
	}
	status := island_awakener_awaken_body(&simulation.awakener, handle);
	if status != .Ok
	{
		return status;
	}
	broad_phase_change, broad_phase_status :=
	broad_phase_prepare_body_description_change(
		&simulation.broad_phase, handle, description, global_position,
	);
	if broad_phase_status != .Ok
	{
		return broad_phase_status;
	}
	location, _ := bodies_resolve(&simulation.bodies, handle);
	set: ^Body_Set = &simulation.bodies.sets.memory[location.set_index];
	retire_shape: Reference_State = .Present if set.collidables.memory[location.index].shape != description.collidable.shape else .Missing;
	reference: Collidable_Reference;
	if retire_shape == .Present
	{
		reference, _ = collidable_reference_body(.Dynamic, handle);
		maximum_removals: int;
		if body_inertia_mobility(description.local_inertia) == .Kinematic &&
			body_inertia_mobility(set.dynamics_state.memory[location.index].inertia.local) == .Dynamic
		{
			// space for contacts and any joints removed by the same mobility transition
			maximum_removals = set.constraints.memory[location.index].count;
		}
		status = simulation_prepare_contact_retirement(simulation, reference, maximum_removals);
		if status != .Ok
		{
			return status;
		}
	}
	status = bodies_apply_description(
		&simulation.bodies, handle, description, global_position, &simulation.narrow_phase.pair_cache,
	);
	if status != .Ok
	{
		return status;
	}
	broad_phase_commit_body_description_change(
		&simulation.broad_phase, &broad_phase_change,
	);
	if retire_shape == .Present
	{
		simulation_commit_contact_retirement(simulation, reference);
	}
	return .Ok;
}
