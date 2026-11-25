package spatial_queries

import physics "entasis:physics"

benchmark_world_description :: proc(worker_count: int) -> physics.World_Description
{
	description := physics.world_description_default();
	description.gravity = {};
	description.damping = {};
	description.capacity.bodies = 1;
	description.capacity.statics = STATIC_BODY_COUNT;
	description.capacity.shapes_per_type = SHAPES_PER_TYPE;
	description.threading = {
		worker_count=i32(worker_count),
		worker_pool_block_size=WORKER_POOL_BLOCK_SIZE,
	};
	return description;
}

benchmark_build_fixture :: proc(owner: ^Benchmark_Owner) -> Case_Status
{
	if owner == nil || owner.state != .Ready
	{
		return .Invalid_Argument;
	}
	box_shape, box_status := physics.shape_add(
		&owner.world,
		physics.box_half_extents(STATIC_HALF_EXTENT, STATIC_HALF_EXTENT, STATIC_HALF_EXTENT),
	);
	if box_status != .Ok
	{
		return .Fixture_Failed;
	}
	owner.sphere_shape, box_status = physics.shape_add(
		&owner.world,
		physics.sphere(SPHERE_CAST_RADIUS),
	);
	if box_status != .Ok
	{
		return .Fixture_Failed;
	}
	for iy in 0 ..< STATIC_GRID_Y
	{
		for iz in 0 ..< STATIC_GRID_Z
		{
			for ix in 0 ..< STATIC_GRID_X
			{
				position := physics.Vector3{
					centered_grid_coordinate(STATIC_BASE_CENTER_X, STATIC_SPACING, ix, STATIC_GRID_X),
					uncentered_grid_coordinate(STATIC_BASE_CENTER_Y, STATIC_SPACING, iy),
					centered_grid_coordinate(STATIC_BASE_CENTER_Z, STATIC_SPACING, iz, STATIC_GRID_Z),
				};
				_, status := physics.static_add(
					&owner.world,
					physics.static_body(box_shape, physics.pose(position)),
					.None,
				);
				if status != .Ok
				{
					return .Fixture_Failed;
				}
			}
		}
	}
	stats, stats_status := physics.world_stats(&owner.world);
	if stats_status != .Ok || stats.statics != STATIC_BODY_COUNT ||
		stats.active_bodies != 0 || stats.sleeping_bodies != 0
	{
		return .Fixture_Failed;
	}
	return .Ok;
}

benchmark_owner_create :: proc(
	owner: ^Benchmark_Owner,
	pool: ^physics.Buffer_Pool,
	worker_count: int,
	ray_pattern: Ray_Pattern,
) -> Case_Status
{
	if owner == nil || pool == nil || owner.state != .Empty ||
		worker_count <= 0 || worker_count > MAXIMUM_WORKER_COUNT
	{
		return .Invalid_Argument;
	}
	owner.worker_count = worker_count;
	if physics.world_init_with_pool(
		&owner.world,
		benchmark_world_description(worker_count),
		pool,
	) != .Ok
	{
		return .Creation_Failed;
	}
	owner.state = .Ready;
	input_status := query_inputs_create(owner, ray_pattern);
	if input_status != .Ok
	{
		_ = benchmark_owner_destroy(owner);
		return input_status;
	}
	fixture_status := benchmark_build_fixture(owner);
	if fixture_status != .Ok
	{
		_ = benchmark_owner_destroy(owner);
		return fixture_status;
	}
	borrow_status: physics.Status;
	owner.simulation, borrow_status = physics.world_borrow_simulation(&owner.world);
	if borrow_status != .Ok || owner.simulation == nil
	{
		_ = benchmark_owner_destroy(owner);
		return .Creation_Failed;
	}
	owner.owner_pool, borrow_status = physics.world_borrow_pool(&owner.world);
	if borrow_status != .Ok || owner.owner_pool == nil
	{
		_ = benchmark_owner_destroy(owner);
		return .Creation_Failed;
	}
	owner.dispatcher, borrow_status = physics.world_borrow_dispatcher(&owner.world);
	if borrow_status != .Ok ||
		(worker_count == 1 && owner.dispatcher != nil) ||
		(worker_count > 1 && (owner.dispatcher == nil || owner.dispatcher.worker_count != worker_count))
	{
		_ = benchmark_owner_destroy(owner);
		return .Creation_Failed;
	}
	return .Ok;
}

benchmark_owner_destroy :: proc(owner: ^Benchmark_Owner) -> Case_Status
{
	if owner == nil
	{
		return .Invalid_Argument;
	}
	if owner.state == .Released
	{
		return .Release_Failed;
	}
	query_inputs_destroy(owner);
	owner.simulation = nil;
	owner.owner_pool = nil;
	owner.dispatcher = nil;
	if owner.state == .Ready
	{
		if physics.world_destroy(&owner.world) != .Ok
		{
			owner.state = .Released;
			return .Release_Failed;
		}
	}
	owner.state = .Released;
	return .Ok;
}
