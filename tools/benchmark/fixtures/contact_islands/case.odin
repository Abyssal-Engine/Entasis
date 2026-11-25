package contact_islands_fixture

import workload "entasis_tools:benchmark/workload"
import geometry "entasis_tools:benchmark/geometry"

import "base:runtime"
import "core:math"
import physics "entasis:physics"
import observations "entasis_tools:benchmark/quality"

Case_Status :: workload.Case_Status;
Benchmark_Result :: workload.Benchmark_Result;
Benchmark_Sample :: workload.Benchmark_Sample;
POOL_MINIMUM_BLOCK_SIZE :: 65_536;
Owner_State :: enum u8
{
	Empty,
	Ready,
}
Benchmark_Owner :: struct
{
	world: physics.World,
	narrow_policy: physics.Default_Narrow_Policy,
	bodies: []physics.Body_Handle,
	state: Owner_State,
	options: workload.Options,
	registered_shapes: int,
	shapes: geometry.Shape_Cache,
	final_steps: int,
}

activity :: proc(owner: ^Benchmark_Owner) -> physics.Activity_Description
{
	threshold := f32(-1);
	if owner.options.sleep == .Enabled
	{
		threshold = 0.01;
	}
	return physics.body_activity(threshold, 32);
}

benchmark_world_description :: proc(owner: ^Benchmark_Owner, worker_count: int) -> physics.World_Description
{
	pairs := owner.options.body_count * 12;
	inactive_sets, inactive_pairs := 1, 1;
	if owner.options.sleep == .Enabled
	{
		inactive_sets = owner.options.body_count + 1;
		inactive_pairs = pairs;
	}
	description := physics.world_description_default();
	description.gravity = {0, -10, 0};
	description.damping = {};
	description.capacity = {
		bodies=i32(owner.options.body_count),
		statics=i32(owner.options.static_count),
		inactive_body_sets=i32(inactive_sets),
		shapes_per_type=4,
		constraints=i32(pairs),
		initial_constraints_per_type_batch=64,
		minimum_constraints_per_body=8,
		broad_phase_candidates=i32(pairs),
		pairs=i32(pairs),
		collision_child_pairs=i32(worker_count),
		inactive_pairs=i32(inactive_pairs),
		pending_pairs_per_worker=4096,
	};
	description.solve = {velocity_iterations=i32(owner.options.velocity_iterations), substeps=i32(owner.options.substeps), fallback_batch_threshold=64};
	description.threading = {worker_count=i32(worker_count), worker_pool_block_size=65_536};
	description.narrow_callbacks = physics.narrow_policy_default(&owner.narrow_policy);
	return description;
}

island_origin :: proc "contextless" (coordinate, count: int, spacing: f32) -> f32
{
	return spacing * (f32(coordinate) - 0.5 * f32(count - 1));
}

benchmark_build_fixture :: proc(owner: ^Benchmark_Owner) -> physics.Status
{
	o := owner.options;
	floor_shape, status := geometry.register_shape(&owner.world, &owner.shapes, o.static_shape, o.floor_size);
	if status != .Ok
	{
		return status;
	}
	for group_z in 0 ..< o.island_grid[1]
	{
		for group_x in 0 ..< o.island_grid[0]
		{
			_, status = physics.static_add(&owner.world, physics.static_body(floor_shape, physics.pose({
				island_origin(group_x, o.island_grid[0], o.island_spacing[0]), -o.floor_size[1]/2, island_origin(group_z, o.island_grid[1], o.island_spacing[1]),
			})));
			if status != .Ok
			{
				return status;
			}
		}
	}
	shape, inertia, shape_status := geometry.register_dynamic(&owner.world, &owner.shapes, o.shape, o.shape_size, o.density);
	if shape_status != .Ok
	{
		return shape_status;
	}
	body_index := 0;
	for group_z in 0 ..< o.island_grid[1]
	{
		for group_x in 0 ..< o.island_grid[0]
		{
			origin_x := island_origin(group_x, o.island_grid[0], o.island_spacing[0]);
			origin_z := island_origin(group_z, o.island_grid[1], o.island_spacing[1]);
			for y in 0 ..< o.grid[1]
			{
				for z in 0 ..< o.grid[2]
				{
					for x in 0 ..< o.grid[0]
					{
						position := physics.Vector3{
							origin_x + (f32(x) - 0.5 * f32(o.grid[0] - 1)) * o.spacing[0],
							o.spawn_height + f32(y) * o.spacing[1],
							origin_z + (f32(z) - 0.5 * f32(o.grid[2] - 1)) * o.spacing[2],
						};
						owner.bodies[body_index], status = physics.body_add(&owner.world,
						physics.body_dynamic(shape, inertia, physics.pose(position), {}, activity(owner)),
						);
						if status != .Ok
						{
							return status;
						}
						body_index += 1;
					}
				}
			}
		}
	}
	return .Ok;
}

benchmark_owner_create :: proc(
owner: ^Benchmark_Owner, pool: ^physics.Buffer_Pool, options: workload.Options,
timestepper: physics.Timestepper = {}, timestep_callbacks: physics.Timestep_Callbacks = {},
) -> Benchmark_Result
{
	owner.options = options;
	owner.final_steps = options.steps + options.warmup_steps;
	allocation_error: runtime.Allocator_Error;
	owner.bodies, allocation_error = make([]physics.Body_Handle, owner.options.body_count);
	if allocation_error != nil
	{
		return {status=.Allocation_Failed};
	}
	owner.narrow_policy = {material=physics.contact_material(0.5, 2, physics.spring_settings(30, 1))};
	description: physics.World_Description = benchmark_world_description(owner, options.worker_count);
	description.timestepper = timestepper;
	description.timestep_callbacks = timestep_callbacks;
	status := physics.world_init_with_pool(&owner.world, description, pool);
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
	owner.registered_shapes = owner.shapes.count;
	if stats.active_bodies != owner.options.body_count || stats.sleeping_bodies != 0 ||
	stats.statics != owner.options.static_count || stats.registered_shapes != owner.registered_shapes ||
	stats.active_constraints != 0
	{
		return {status=.Fixture_Failed};
	}
	return {status=.Ok};
}

benchmark_owner_destroy :: proc(owner: ^Benchmark_Owner) -> physics.Status
{
	status := physics.Status.Ok;
	if owner.state == .Ready
	{
		status = physics.world_destroy(&owner.world);
	}
	delete(owner.bodies);
	owner^ = {};
	return status;
}

benchmark_validate :: proc(owner: ^Benchmark_Owner, sample: ^Benchmark_Sample) -> Benchmark_Result
{
	stats, status := physics.world_stats(&owner.world);
	if status != .Ok
	{
		return {status=.Validation_Failed, physics_status=status};
	}
	sample.stats = stats;
	if stats.step_index != u64(owner.final_steps) || stats.active_bodies + stats.sleeping_bodies != owner.options.body_count ||
	stats.statics != owner.options.static_count || stats.registered_shapes != owner.registered_shapes || (owner.options.sleep == .Disabled && stats.sleeping_bodies != 0)
	{
		return {status=.Validation_Failed};
	}

 o := owner.options;
 radius := math.sqrt(o.shape_size[0]*o.shape_size[0]+o.shape_size[1]*o.shape_size[1]+o.shape_size[2]*o.shape_size[2])/2;
 x_extent := f32(o.island_grid[0]-1)*o.island_spacing[0]/2 + max(o.floor_size[0]/2, f32(o.grid[0]-1)*o.spacing[0]/2) + radius;
 z_extent := f32(o.island_grid[1]-1)*o.island_spacing[1]/2 + max(o.floor_size[2]/2, f32(o.grid[2]-1)*o.spacing[2]/2) + radius;
 y_extent := max(o.floor_size[1], math.abs(o.spawn_height)+f32(o.grid[1]-1)*o.spacing[1])+radius;
 // extent counters describe escape from the authored scene. finite poses and
 // population remain acceptance conditions for open islands and pyramid
	for handle in owner.bodies
	{
		body, body_status := physics.body_get(&owner.world, handle);
		if body_status != .Ok
		{
			return {status=.Validation_Failed, physics_status=body_status};
		}
  position := body.pose.position;
  if math.abs(position.x)>x_extent || math.abs(position.z)>z_extent || position.y>2*y_extent
  {
   sample.out_of_bounds_count += 1;
  }
  if position.y < -o.floor_size[1]-radius
  {
   sample.below_floor_count += 1;
  }
		values := [7]f32{
			body.pose.position.x, body.pose.position.y, body.pose.position.z,
			body.pose.orientation.x, body.pose.orientation.y, body.pose.orientation.z, body.pose.orientation.w,
		};
		for value in values
		{
			if transmute(u32)value & 0x7f80_0000 == 0x7f80_0000
			{
				sample.invalid_transform_count += 1;
				break;
			}
		}
	}
	if owner.options.verify == .Off && sample.invalid_transform_count != 0
	{
		return {status=.Validation_Failed};
	}
	return {status=.Ok};
}

benchmark_qualification_configuration :: proc(o: workload.Options) -> observations.Fixture_Configuration
{
	c: observations.Fixture_Configuration = {fixture=.Contact_Islands, half_extent={f64(o.shape_size[0]/2), f64(o.shape_size[1]/2), f64(o.shape_size[2]/2)},
		grid=o.grid, spacing={f64(o.spacing[0]), f64(o.spacing[1]), f64(o.spacing[2])}, island_grid=o.island_grid,
		island_spacing={f64(o.island_spacing[0]), f64(o.island_spacing[1])}, floor_half_size={f64(o.floor_size[0])/2, f64(o.floor_size[2])/2},
		spawn_height=f64(o.spawn_height), rows=o.rows, horizontal_spacing=f64(0.5*o.layout_scale), population=o.population_count,
		body_count=o.body_count, projectile_radius=f64(o.projectile_radius), steps=o.steps, warmup_steps=o.warmup_steps, timestep_hz=o.timestep_hz,
		container_half_size={f64(o.container_size[0]-o.layout_scale)/2, f64(o.container_size[2]-o.layout_scale)/2},
		container_rim=f64(o.container_size[1])-f64(o.layout_scale)/2};
	if o.shape != .Box || (o.static_shape != .Box && o.static_shape != .Hull)
	{
		c.geometry = .Unsupported;
	}
	return c;
}

benchmark_assess :: proc(owner: ^Benchmark_Owner, q: ^observations.Qualification, phase: observations.Assessment_Phase, step: int) -> physics.Status
{
	if q.result.mode == .Off
	{
		return .Ok;
	}
	for handle, index in owner.bodies
	{
		status: physics.Status;
		q.current[index], status = physics.body_get(&owner.world, handle);
		if status != .Ok
		{
			return status;
		}
	}
	previous: observations.Physical_Status = q.result.status;
	if phase == .Construction || phase == .Warmup_Construction
	{
		observations.qualification_bind(q, phase);
	}
	else
	{
		observations.qualification_assess(q, phase, step);
	}
	if previous != .Fail && q.result.status == .Fail
	{
		islands_write_first_failure(owner, q);
	}
	return .Ok;
}
