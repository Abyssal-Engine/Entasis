package pyramid_wall

import "base:runtime"
import physics "entasis:physics"
import observations "entasis_tools:benchmark/quality"

ROWS :: 180;
BODY_COUNT :: ROWS * (ROWS + 1) / 2;

Options :: struct
{
	verify: observations.Verification_Mode,
	steps: int,
	worker_count: int,
	velocity_iterations: int,
	substeps: int,
	timestep_hz: int,
	sample_every: int,
	sleep_threshold: f32,
	friction: f32,
	hertz: f32,
	damping_ratio: f32,
	recovery: f32,
	output: string,
	snapshot: string,
}

Owner_State :: enum u8
{
	Empty,
	Ready,
}

Owner :: struct
{
	world: physics.World,
	policy: physics.Default_Narrow_Policy,
	bodies: []physics.Body_Handle,
	state: Owner_State,
}

wall_position :: proc(index: int) -> physics.Vector3
{
	remaining: int = index;
	row: int;
	width: int = ROWS;
	for remaining >= width
	{
		remaining -= width;
		width -= 1;
		row += 1;
	}
	return {(f32(row) + 1) * 0.5 + f32(remaining) - 0.5 * f32(ROWS), f32(row) + 0.5, 0};
}

owner_create :: proc(owner: ^Owner, pool: ^physics.Buffer_Pool, options: Options) -> physics.Status
{
	allocation_error: runtime.Allocator_Error;
	owner.bodies, allocation_error = make([]physics.Body_Handle, BODY_COUNT);
	if allocation_error != nil
	{
		return .Capacity_Missing;
	}
	owner.policy.material = physics.contact_material(options.friction, options.recovery, physics.spring_settings(options.hertz, options.damping_ratio));
	pairs: i32 = BODY_COUNT * 12;
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {0, -10, 0};
	description.damping = {};
	description.capacity = {
		bodies=BODY_COUNT, statics=1, inactive_body_sets=BODY_COUNT+1, shapes_per_type=4,
		constraints=pairs, initial_constraints_per_type_batch=64, minimum_constraints_per_body=8,
		broad_phase_candidates=pairs, pairs=pairs, collision_child_pairs=i32(options.worker_count),
		inactive_pairs=pairs, pending_pairs_per_worker=4096,
	};
	description.solve = {velocity_iterations=i32(options.velocity_iterations), substeps=i32(options.substeps), fallback_batch_threshold=64};
	description.threading = {worker_count=i32(options.worker_count), worker_pool_block_size=65536};
	description.narrow_callbacks = physics.narrow_policy_default(&owner.policy);
	status: physics.Status = physics.world_init_with_pool(&owner.world, description, pool);
	if status != .Ok
	{
		return status;
	}
	owner.state = .Ready;
	shape: physics.Shape_Handle;
	shape, status = physics.shape_add(&owner.world, physics.box(1, 1, 1));
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_registered_inertia(&owner.world, shape, 1);
	if status != .Ok
	{
		return status;
	}
	for index: int = 0; index < BODY_COUNT; index += 1
	{
		body: physics.Body_Description = physics.body_dynamic(shape, inertia, physics.pose(wall_position(index)), {}, physics.body_activity(options.sleep_threshold, 32));
		body.collidable.continuity.mode = .Discrete;
		owner.bodies[index], status = physics.body_add(&owner.world, body);
		if status != .Ok
		{
			return status;
		}
	}
	floor: physics.Shape_Handle;
	floor, status = physics.shape_add(&owner.world, physics.box(1000, 2, 1000));
	if status != .Ok
	{
		return status;
	}
	floor_handle: physics.Static_Handle;
	floor_handle, status = physics.static_add(&owner.world, physics.static_body(floor, physics.pose({0, -1, 0})));
	_ = floor_handle;
	return status;
}

owner_destroy :: proc(owner: ^Owner)
{
	if owner.state == .Ready
	{
		physics.world_destroy(&owner.world);
	}
	delete(owner.bodies);
	owner^ = {};
}
