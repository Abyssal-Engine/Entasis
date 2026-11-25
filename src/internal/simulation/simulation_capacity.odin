// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation


simulation_capacity_target_normalize :: proc "contextless" (
	simulation: ^Simulation, target: Simulation_Allocation_Sizes,
) -> (Simulation_Allocation_Sizes, Physics_Status)
{
	if simulation == nil
	{
		return {}, .Invalid_Description;
	}
	normalized_target := target;
	normalized_target.workers = max(
		normalized_target.workers, simulation.allocation_sizes.workers,
	);
	if normalized_target.collision_child_pairs == 0
	{
		normalized_target.collision_child_pairs = max(
			simulation.allocation_sizes.collision_child_pairs,
			normalized_target.workers,
		);
	}
	normalized_target.collision_child_pairs = max(
		normalized_target.collision_child_pairs, normalized_target.workers,
	);
	return simulation_allocation_sizes_normalize(
		normalized_target, simulation.solve_description,
	);
}

simulation_ensure_capacity :: proc (
	simulation: ^Simulation, target: Simulation_Allocation_Sizes,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	normalized_target, target_status := simulation_capacity_target_normalize(
		simulation, target,
	);
	if target_status != .Ok
	{
		return target_status;
	}
	status := simulation_ensure_worker_capacity(
		simulation, int(normalized_target.workers),
	);
	if status != .Ok
	{
		return status;
	}
	status = bodies_ensure_capacity(
		&simulation.bodies, int(normalized_target.bodies),
		int(normalized_target.inactive_body_sets) + 1,
		int(normalized_target.minimum_constraints_per_body),
	);
	if status != .Ok
	{
		return status;
	}
	status = solver_ensure_capacity(
		&simulation.solver, int(normalized_target.bodies),
		int(normalized_target.constraints),
		int(normalized_target.initial_constraints_per_type_batch),
	);
	if status != .Ok
	{
		return status;
	}
	status = narrow_phase_ensure_capacity(
		&simulation.narrow_phase,
		int(normalized_target.broad_phase_candidates),
		int(normalized_target.pairs),
		int(normalized_target.constraints),
		int(normalized_target.inactive_pairs),
		int(normalized_target.pending_pairs_per_worker),
		int(normalized_target.collision_child_pairs),
	);
	if status != .Ok
	{
		return status;
	}
	status = island_sleeper_ensure_capacity(
		&simulation.sleeper, int(normalized_target.bodies),
		int(normalized_target.constraints),
	);
	if status != .Ok
	{
		return status;
	}
	status = statics_ensure_capacity(
		&simulation.statics, int(normalized_target.statics),
	);
	if status != .Ok
	{
		return status;
	}
	status = shape_registry_ensure_capacity(
		simulation_shape_registry(simulation),
		int(normalized_target.shapes_per_type),
	);
	if status != .Ok
	{
		return status;
	}
	status = broad_phase_ensure_capacity(
		&simulation.broad_phase, int(normalized_target.bodies),
		int(normalized_target.bodies + normalized_target.statics),
		int(normalized_target.broad_phase_candidates),
	);
	if status != .Ok
	{
		return status;
	}
	simulation.allocation_sizes = {
		bodies=max(simulation.allocation_sizes.bodies, normalized_target.bodies),
		statics=max(simulation.allocation_sizes.statics, normalized_target.statics),
		inactive_body_sets=max(
			simulation.allocation_sizes.inactive_body_sets,
			normalized_target.inactive_body_sets,
		),
		shapes_per_type=max(
			simulation.allocation_sizes.shapes_per_type,
			normalized_target.shapes_per_type,
		),
		constraints=max(
			simulation.allocation_sizes.constraints,
			normalized_target.constraints,
		),
		constraint_batches=normalized_target.constraint_batches,
		initial_constraints_per_type_batch=max(
			simulation.allocation_sizes.initial_constraints_per_type_batch,
			normalized_target.initial_constraints_per_type_batch,
		),
		minimum_constraints_per_body=max(
			simulation.allocation_sizes.minimum_constraints_per_body,
			normalized_target.minimum_constraints_per_body,
		),
		broad_phase_candidates=max(
			simulation.allocation_sizes.broad_phase_candidates,
			normalized_target.broad_phase_candidates,
		),
		pairs=max(simulation.allocation_sizes.pairs, normalized_target.pairs),
		collision_child_pairs=max(
			simulation.allocation_sizes.collision_child_pairs,
			normalized_target.collision_child_pairs,
		),
		inactive_pairs=max(
			simulation.allocation_sizes.inactive_pairs,
			normalized_target.inactive_pairs,
		),
		pending_pairs_per_worker=max(
			simulation.allocation_sizes.pending_pairs_per_worker,
			normalized_target.pending_pairs_per_worker,
		),
		workers=max(
			simulation.allocation_sizes.workers, normalized_target.workers,
		),
	};
	return .Ok;
}

simulation_resize :: proc (
	simulation: ^Simulation, target: Simulation_Allocation_Sizes,
) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	normalized_target, target_status := simulation_capacity_target_normalize(
		simulation, target,
	);
	if target_status != .Ok
	{
		return target_status;
	}
	status := simulation_ensure_capacity(simulation, normalized_target);
	if status != .Ok
	{
		return status;
	}
	status = bodies_resize(
		&simulation.bodies, int(normalized_target.bodies),
		int(normalized_target.inactive_body_sets) + 1,
		int(normalized_target.minimum_constraints_per_body),
	);
	if status != .Ok
	{
		return status;
	}
	status = solver_resize(
		&simulation.solver, int(normalized_target.bodies),
		int(normalized_target.constraints),
		int(normalized_target.initial_constraints_per_type_batch),
	);
	if status != .Ok
	{
		return status;
	}
	status = narrow_phase_resize(
		&simulation.narrow_phase,
		int(normalized_target.broad_phase_candidates),
		int(normalized_target.pairs),
		int(normalized_target.constraints),
		int(normalized_target.inactive_pairs),
		int(normalized_target.pending_pairs_per_worker),
		int(normalized_target.collision_child_pairs),
	);
	if status != .Ok
	{
		return status;
	}
	status = island_sleeper_resize(
		&simulation.sleeper, int(normalized_target.bodies),
		int(normalized_target.constraints),
	);
	if status != .Ok
	{
		return status;
	}
	status = statics_resize(&simulation.statics, int(normalized_target.statics));
	if status != .Ok
	{
		return status;
	}
	status = shape_registry_resize(
		simulation_shape_registry(simulation),
		int(normalized_target.shapes_per_type),
	);
	if status != .Ok
	{
		return status;
	}
	status = broad_phase_resize(
		&simulation.broad_phase, int(normalized_target.bodies),
		int(normalized_target.bodies + normalized_target.statics),
		int(normalized_target.broad_phase_candidates),
	);
	if status != .Ok
	{
		return status;
	}
	simulation.allocation_sizes = normalized_target;
	return .Ok;
}
