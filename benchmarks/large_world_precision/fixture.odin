package large_world_precision

import workload "entasis_tools:benchmark/workload"
import geometry "entasis_tools:benchmark/geometry"

import "core:math"
import physics "entasis:physics"

benchmark_world_description :: proc(owner: ^Benchmark_Owner) -> physics.World_Description
{
	profile := precision_profile(owner.precision_case);
	pairs := max(1, (owner.options.body_count * 96 * 1024 + 9999) / 10000);
	description := physics.world_description_default();
	description.gravity = {0, -10, 0};
	if profile.fixture != .Compact && profile.fixture != .Distributed
	{
		description.gravity = {};
	}
	description.damping = {};
	description.capacity = {
		bodies=i32(max(1, owner.options.body_count)),
		statics=i32(max(1, owner.options.static_count)),
		inactive_body_sets=1,
		shapes_per_type=4,
		constraints=i32(pairs + profile.joint_count),
		initial_constraints_per_type_batch=64,
		minimum_constraints_per_body=8,
		broad_phase_candidates=i32(pairs),
		pairs=i32(pairs),
		collision_child_pairs=i32(owner.options.worker_count),
		inactive_pairs=1,
		pending_pairs_per_worker=4096,
	};
	description.solve = {
		velocity_iterations=i32(owner.options.velocity_iterations),
		substeps=i32(owner.options.substeps),
		fallback_batch_threshold=64,
	};
	description.threading = {
		worker_count=i32(owner.options.worker_count),
		worker_pool_block_size=POOL_MINIMUM_BLOCK_SIZE,
	};
	// primitive fixtures reserve one child slot per worker. compound/mesh
	// holdouts need the existing public automatic child-pair capacity policy
	if owner.precision_case == .Holdout_Mixed
	{
		description.capacity.collision_child_pairs = 0;
	}
	description.narrow_callbacks = physics.narrow_policy_default(&owner.narrow_policy);
	return description;
}

global_from_local_fixture :: #force_inline proc(
	owner: ^Benchmark_Owner,
	local: physics.Vector3,
) -> physics.Global_Position
{
	return physics.global_position(
		owner.frame.origin.x + f64(local.x),
		owner.frame.origin.y + f64(local.y),
		owner.frame.origin.z + f64(local.z),
	);
}

add_static_fixture :: proc(
	owner: ^Benchmark_Owner,
	shape: physics.Shape_Handle,
	logical_position: physics.Vector3,
) -> physics.Status
{
	global: physics.Global_Position = global_from_local_fixture(owner, logical_position);
	_, status := candidate_static_add(owner, shape, global, .Overlaps);
	return status;
}

compact_build_fixture :: proc(owner: ^Benchmark_Owner) -> physics.Status
{
	o := owner.options;
	t := o.layout_scale;
	floor_shape, status := geometry.register_shape(
		&owner.world,
		&owner.shapes,
		o.static_shape,
		{o.container_size[0], t, o.container_size[2]},
	);
	if status != .Ok
	{
		return status;
	}
	side_shape, side_status := geometry.register_shape(
		&owner.world,
		&owner.shapes,
		o.static_shape,
		{t, o.container_size[1], o.container_size[2]},
	);
	if side_status != .Ok
	{
		return side_status;
	}
	front_shape, front_status := geometry.register_shape(
		&owner.world,
		&owner.shapes,
		o.static_shape,
		{o.container_size[0], o.container_size[1], t},
	);
	if front_status != .Ok
	{
		return front_status;
	}
	shape, inertia, shape_status := geometry.register_dynamic(
		&owner.world,
		&owner.shapes,
		o.shape,
		o.shape_size,
		o.density,
	);
	if shape_status != .Ok
	{
		return shape_status;
	}
	shapes := [5]physics.Shape_Handle{floor_shape, side_shape, side_shape, front_shape, front_shape};
	x, y, z := o.container_size[0]/2, (o.container_size[1]-t)/2, o.container_size[2]/2;
	positions := [5]physics.Vector3{{0, -t/2, 0}, {-x, y, 0}, {x, y, 0}, {0, y, -z}, {0, y, z}};
	for position, index in positions
	{
		status = add_static_fixture(owner, shapes[index], position);
		if status != .Ok
		{
			return status;
		}
	}
	description := physics.body_dynamic(
		shape,
		inertia,
		physics.pose(),
		{},
		physics.body_activity(-1, 32),
	);
	description.collidable.maximum_speculative_margin = f32(math.F32_MAX);
	origin_x := -0.5*f32(o.grid[0]-1)*o.spacing[0];
	origin_z := -0.5*f32(o.grid[2]-1)*o.spacing[2];
	index := 0;
	for y_index in 0 ..< o.grid[1]
	{
		for z_index in 0 ..< o.grid[2]
		{
			for x_index in 0 ..< o.grid[0]
			{
				logical := physics.Vector3{
					origin_x + f32(x_index)*o.spacing[0],
					o.spawn_height + f32(y_index)*o.spacing[1],
					origin_z + f32(z_index)*o.spacing[2],
				};
				global := global_from_local_fixture(owner, logical);
				owner.expected_global_positions[index] = global;
				owner.bodies[index], status = candidate_body_add(owner, description, global);
				if status != .Ok
				{
					return status;
				}
				index += 1;
			}
		}
	}
	return .Ok;
}

benchmark_build_fixture :: proc(owner: ^Benchmark_Owner) -> physics.Status
{
	profile := precision_profile(owner.precision_case);
	switch profile.fixture
	{
		case .Compact:
			if owner.precision_case == .Holdout_Mixed
			{
				return holdout_build_mixed(owner);
			}
			return compact_build_fixture(owner);
		case .Crossing: return crossing_build_fixture(owner);
		case .Query_Local: return query_local_build_fixture(owner);
		case .Distributed, .Query_Spanning:
			when PRECISION_NATIVE_GLOBAL
			{
				return distributed_global_build_fixture(owner);
			}
			else
			{
				unreachable();
			}
	}
	unreachable();
}

benchmark_owner_create :: proc(
	owner: ^Benchmark_Owner,
	pool: ^physics.Buffer_Pool,
	options: workload.Options,
	precision_case: Precision_Case,
	memory: ^Precision_Memory = nil,
) -> workload.Benchmark_Result
{
	owner.options = options;
	owner.memory = memory;
	owner.precision_case = precision_case;
	profile := precision_profile(precision_case);
	origin := physics.global_position(precision_case_offset(precision_case), 0, 0);
	frame_status: physics.Status;
	owner.frame, frame_status = physics.origin_frame_at(origin);
	if frame_status != .Ok
	{
		return {status=.Fixture_Failed, physics_status=frame_status};
	}
	benchmark_storage = {};
	owner.bodies = benchmark_storage.bodies[:profile.body_count];
	owner.constraints = benchmark_storage.constraints[:profile.joint_count];
	owner.expected_global_positions = benchmark_storage.expected_global_positions[:profile.body_count];
	owner.exported_global_positions = benchmark_storage.exported_global_positions[:profile.body_count];
	owner.frame_nanoseconds = benchmark_storage.frame_nanoseconds[:];
	owner.sorted_frame_nanoseconds = benchmark_storage.sorted_frame_nanoseconds[:];
	owner.maintenance_nanoseconds = benchmark_storage.maintenance_nanoseconds[:];
	owner.narrow_policy = {
		material=physics.contact_material(0.5, 2, physics.spring_settings(30, 1)),
	};
	status := precision_world_initialize(&owner.world, benchmark_world_description(owner), pool, memory);
	if status != .Ok
	{
		return {status=.Creation_Failed, physics_status=status};
	}
	owner.state = .Ready;
	status = benchmark_build_fixture(owner);
	if status != .Ok
	{
		return {status=.Fixture_Failed, physics_status=status};
	}
	stats, stats_status := physics.world_stats(&owner.world);
	if stats_status != .Ok
	{
		return {status=.Fixture_Failed, physics_status=stats_status};
	}
	owner.registered_shapes = profile.shape_count;
	if stats.active_bodies != profile.body_count || stats.sleeping_bodies != 0 ||
		stats.statics != profile.static_count ||
		stats.registered_shapes != owner.registered_shapes ||
		stats.active_constraints != profile.joint_count
	{
		return {status=.Fixture_Failed};
	}
	if profile.fixture == .Query_Local
	{
		return query_local_prepare(owner);
	}
	result: workload.Benchmark_Result = validate_initial_placement(owner);
	when PRECISION_NATIVE_GLOBAL
	{
		if result.status == .Ok && profile.fixture == .Query_Spanning
		{
			return global_spanning_prepare(owner);
		}
	}
	return result;
}

benchmark_owner_destroy :: proc(owner: ^Benchmark_Owner) -> physics.Status
{
	status := physics.Status.Ok;
	when PRECISION_NATIVE_GLOBAL
	{
		if owner.spanning.state == .Ready
		{
			status = physics.query_context_destroy(&owner.spanning.ctx);
		}
	}
	if owner.query.state == .Ready
	{
		status = query_local_destroy(owner);
	}
	if owner.state == .Ready
	{
		world_status := physics.world_destroy(&owner.world);
		if status == .Ok
		{
			status = world_status;
		}
	}
	owner^ = {};
	return status;
}
