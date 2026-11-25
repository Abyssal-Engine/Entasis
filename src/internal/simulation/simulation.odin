// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:intrinsics"

Simulation_State :: enum u8
{
	Uninitialized,
	Ready,
	Stepping,
	Disposed,
}

Simulation_Create_Description :: struct
{
	allocation_sizes:      Simulation_Allocation_Sizes,
	solve_description:     Solve_Description,
	narrow_callbacks:      Narrow_Phase_Callbacks,
	pose_callbacks:        Pose_Integrator_Callbacks,
	default_pose_context:  Default_Pose_Integrator_Context,
	use_default_narrow:    Reference_State,
	use_default_pose:      Reference_State,
	timestepper:           Timestepper,
	timestep_callbacks:    Timestep_Callbacks,
	profiling:             Simulation_Profiling_State,
	pool:                  ^memory.Buffer_Pool,
	shape_registry:        ^Shape_Registry,
}

Simulation_Create_Result :: struct
{
	status:             Physics_Status,
	simd_configuration: wide.Simd_Configuration,
}

Simulation :: struct
{
	shapes:              Shape_Registry,
	active_shapes:       ^Shape_Registry,
	shape_registry_ownership: Reference_State,
	bodies:              Bodies,
	statics:             Statics,
	broad_phase:         Broad_Phase,
	solver:              Solver,
	collision_tasks:     Collision_Task_Registry,
	sweep_tasks:         Sweep_Task_Registry,
	narrow_phase:        Narrow_Phase,
	integrator:          Pose_Integrator,
	sleeper:             Island_Sleeper,
	awakener:            Island_Awakener,
	profiler:            Simulation_Profiler,
	query_overlap_batcher: Query_Overlap_Batcher,
	allocation_sizes:    Simulation_Allocation_Sizes,
	solve_description:   Solve_Description,
	default_pose_context: Default_Pose_Integrator_Context,
	timestepper:         Timestepper,
	timestep_callbacks:  Timestep_Callbacks,
	simd_configuration:  wide.Simd_Configuration,
	pool:                ^memory.Buffer_Pool,
	step_index:          u64,
	state:               Simulation_State,
	triggers:            ^Trigger_System,
	trigger_epoch:       u64,
	restitution:         ^Restitution_Storage,
	body_control:        ^Body_Control_Storage,
}

@(private)
simulation_reset_uninitialized :: #force_inline proc "contextless" (
	simulation: ^Simulation,
)
{
	intrinsics.mem_zero(simulation, size_of(Simulation));
}

simulation_create_description_default :: proc "contextless" (
	pool: ^memory.Buffer_Pool,
) -> Simulation_Create_Description
{
	return {
		allocation_sizes=simulation_allocation_sizes_default(),
		solve_description=solve_description_default(),
		default_pose_context={gravity={0, -9.81, 0}, linear_damping=0.01, angular_damping=0.01},
		use_default_narrow=.Present,
		use_default_pose=.Present,
		timestepper=default_timestepper(),
		pool=pool,
	};
}

simulation_release_partial :: proc (simulation: ^Simulation)
{
	if simulation == nil
	{
		return;
	}
	if simulation.body_control != nil
	{
		_ = body_control_destroy(simulation, .Missing);
	}
	if simulation.triggers != nil
	{
		trigger_system_destroy(simulation);
	}
	if simulation.restitution != nil
	{
		_ = restitution_storage_destroy(simulation);
	}
	if simulation.query_overlap_batcher.state == .Ready
	{
		_ = query_overlap_batcher_dispose(&simulation.query_overlap_batcher);
	}
	if simulation.sleeper.state == .Ready
	{
		_ = island_sleeper_dispose(&simulation.sleeper);
	}
	if simulation.integrator.state == .Ready
	{
		_ = pose_integrator_dispose(&simulation.integrator);
	}
	if simulation.narrow_phase.state == .Ready
	{
		_ = narrow_phase_dispose(&simulation.narrow_phase);
	}
	if simulation.solver.state == .Ready
	{
		_ = solver_dispose(&simulation.solver);
	}
	if simulation.broad_phase.state == .Ready
	{
		_ = broad_phase_dispose(&simulation.broad_phase);
	}
	if simulation.statics.state == .Allocated
	{
		_ = statics_dispose(&simulation.statics);
	}
	if simulation.bodies.state == .Allocated
	{
		_ = bodies_dispose(&simulation.bodies);
	}
	if simulation.shape_registry_ownership == .Present &&
	simulation.active_shapes != nil &&
	simulation.active_shapes.state == .Allocated
	{
		_ = shape_registry_dispose(simulation.active_shapes);
	}
}

simulation_shape_registry :: proc "contextless" (
	simulation: ^Simulation,
) -> ^Shape_Registry
{ // borrowed active registry, valid until simulation destruction
	if simulation == nil
	{
		return nil;
	}
	return simulation.active_shapes;
}

simulation_create :: proc (
	simulation: ^Simulation, description: ^Simulation_Create_Description,
) -> Simulation_Create_Result
{
	result: Simulation_Create_Result;
	if simulation == nil || description == nil
	{
		result.status = .Invalid_Description;
		return result;
	}
	sizes := description.allocation_sizes;
	if sizes.collision_child_pairs == 0
	{
		if sizes.pairs <= 0 || sizes.pairs > max(i32) / 16
		{
			result.status = .Invalid_Description;
			return result;
		}
		sizes.collision_child_pairs = sizes.pairs * 16;
	}
	normalized_sizes, sizes_status := simulation_allocation_sizes_normalize(
		sizes, description.solve_description,
	);
	if sizes_status != .Ok
	{
		result.status = sizes_status;
		return result;
	}
	sizes = normalized_sizes;
	if simulation.state != .Uninitialized || description.pool == nil ||
	description.timestepper.step == nil
	{
		result.status = .Invalid_Description;
		return result;
	}
	if description.shape_registry != nil &&
	(description.shape_registry.state != .Allocated ||
		description.shape_registry.pool != description.pool)
	{
			result.status = .Invalid_Description;
			return result;
	}
	configuration, simd_status := wide.host_simd_configuration();
	result.simd_configuration = configuration;
	if simd_status != .Ok
	{
		result.status = .Invalid_Description;
		return result;
	}
	simulation_reset_uninitialized(simulation);
	simulation.allocation_sizes = sizes;
	simulation.solve_description = description.solve_description;
	simulation.default_pose_context = description.default_pose_context;
	simulation.timestepper = description.timestepper;
	simulation.timestep_callbacks = description.timestep_callbacks;
	simulation.simd_configuration = configuration;
	simulation.pool = description.pool;
	simulation.profiler.state = description.profiling;
	status := Physics_Status.Ok;
	if description.shape_registry == nil
	{
		status = shape_registry_initialize(
			&simulation.shapes, int(sizes.shapes_per_type), description.pool,
		);
		if status != .Ok
		{
			simulation_release_partial(simulation);
			simulation_reset_uninitialized(simulation);
			result.status = status;
			return result;
		}
		simulation.active_shapes = &simulation.shapes;
		simulation.shape_registry_ownership = .Present;
	}
	else
	{
		simulation.active_shapes = description.shape_registry;
	}
	shapes := simulation_shape_registry(simulation);
	status = bodies_initialize(
		&simulation.bodies, int(sizes.bodies), int(sizes.inactive_body_sets) + 1,
		int(sizes.minimum_constraints_per_body), description.pool,
	);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = bodies_bind_shape_registry(&simulation.bodies, shapes);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = statics_initialize(&simulation.statics, int(sizes.statics), description.pool);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = statics_bind_shape_registry(&simulation.statics, shapes);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = solver_initialize(
		&simulation.solver, &simulation.bodies, int(sizes.constraints), int(sizes.constraint_batches),
		int(description.solve_description.fallback_batch_threshold), int(sizes.initial_constraints_per_type_batch), description.pool,
	);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = broad_phase_initialize(
		&simulation.broad_phase, int(sizes.bodies), int(sizes.statics + sizes.bodies),
		int(sizes.broad_phase_candidates), int(sizes.workers), description.pool,
	);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = broad_phase_bind_owners(
		&simulation.broad_phase, shapes, &simulation.bodies, &simulation.statics,
	);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = collision_task_registry_initialize(&simulation.collision_tasks);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = sweep_task_registry_initialize(&simulation.sweep_tasks);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	narrow_callbacks := description.narrow_callbacks;
	if description.use_default_narrow == .Present
	{
		narrow_callbacks = narrow_phase_default_callbacks();
	}
	status = narrow_phase_initialize(
		&simulation.narrow_phase, &simulation.broad_phase, &simulation.bodies, &simulation.statics,
		shapes, &simulation.solver, &simulation.collision_tasks, &simulation.sweep_tasks, narrow_callbacks,
		int(sizes.broad_phase_candidates), int(sizes.pairs), int(sizes.constraints),
		int(sizes.inactive_pairs), int(sizes.workers),
		int(sizes.pending_pairs_per_worker), int(sizes.collision_child_pairs), description.pool,
	);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	pose_callbacks := description.pose_callbacks;
	if description.use_default_pose == .Present
	{
		pose_callbacks = pose_integrator_default_callbacks(&simulation.default_pose_context);
	}
	status = pose_integrator_initialize(&simulation.integrator, &simulation.bodies, pose_callbacks);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = solver_bind_integrator(&simulation.solver, &simulation.integrator);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = island_sleeper_initialize(
		&simulation.sleeper, &simulation.bodies, &simulation.broad_phase, &simulation.solver,
		&simulation.narrow_phase.pair_cache, int(sizes.bodies), int(sizes.constraints), int(sizes.workers),
		description.pool,
	);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = island_awakener_initialize(&simulation.awakener, &simulation.sleeper);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = narrow_phase_bind_awakener(&simulation.narrow_phase, &simulation.awakener);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	simulation.state = .Ready;
	status = pose_integrator_activate(&simulation.integrator, simulation);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	status = narrow_phase_activate(&simulation.narrow_phase, simulation);
	if status != .Ok
	{
		simulation_release_partial(simulation);
		simulation_reset_uninitialized(simulation);
		result.status = status;
		return result;
	}
	simulation.shape_registry_ownership = .Present;
	result.status = .Ok;
	return result;
}

Static_Awakening_Filter_Proc :: #type proc "contextless" (
	user_context: rawptr, body: Body_Handle,
) -> Collision_Testing_State;
simulation_clear :: proc (simulation: ^Simulation) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	status := solver_clear(&simulation.solver);
	if status != .Ok
	{
		return status;
	}
	status = bodies_clear(&simulation.bodies);
	if status != .Ok
	{
		return status;
	}
	status = statics_clear(&simulation.statics);
	if status != .Ok
	{
		return status;
	}
	status = shape_registry_clear(simulation_shape_registry(simulation));
	if status != .Ok
	{
		return status;
	}
	status = broad_phase_clear(&simulation.broad_phase);
	if status != .Ok
	{
		return status;
	}
	status = narrow_phase_clear(&simulation.narrow_phase);
	if status != .Ok
	{
		return status;
	}
	status = island_sleeper_clear(&simulation.sleeper);
	if status != .Ok
	{
		return status;
	}
	simulation.step_index = 0;
	return .Ok;
}

simulation_destroy :: proc (simulation: ^Simulation) -> Physics_Status
{
	if simulation == nil || simulation.state != .Ready
	{
		return .Disposed;
	}
	simulation_release_partial(simulation);
	simulation_reset_uninitialized(simulation);
	simulation.state = .Disposed;
	return .Ok;
}
