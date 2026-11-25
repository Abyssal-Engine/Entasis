package query_extensions

import extension_fixtures "entasis_tools:physics/extension_fixtures"
import workload "entasis_tools:benchmark/workload"

import "core:fmt"
@(require)
import "core:math"
import physics "entasis:physics"
import cooking "entasis:cooking"

// fixed sample counts keep route and operation workloads comparable
QUERY_COUNT :: 8192;
WARMUP_COUNT :: 128;
ROUTES: [4]string = {"convex", "compound", "mesh", "native_custom"};
OPERATIONS: [8]string = {"ray_closest", "ray_filtered", "ray_all", "sweep_closest", "sweep_all", "geometric_overlap", "direct_collision", "collision_batch"};

Scene :: struct
{
	world: physics.World,
	query_shape,
	target: physics.Shape_Handle,
	custom_sphere: extension_fixtures.Custom_Sphere,
}

Sample :: struct
{
	status: physics.Status,
	count: int,
	distance: f32,
}

allow_static :: proc "contextless" (_: rawptr, collidable: physics.Collidable_Reference) -> bool
{
	return physics.collidable_mobility(collidable) == .Static;
}

world_description :: proc(workers: int) -> physics.World_Description
{
	desc: physics.World_Description = physics.world_description_default();
	desc.gravity = {};
	desc.threading.worker_count = i32(workers);
	return desc;
}

scene_init :: proc(scene: ^Scene, workers, route: int) -> physics.Status
{
	desc: physics.World_Description = world_description(workers);
	if failure: physics.Status = physics.world_init(&scene.world, desc); failure != .Ok
	{
		return failure;
	}
	status: physics.Status;
	scene.query_shape, status = physics.shape_add(&scene.world, physics.sphere(0.5));
	if status != .Ok
	{
		return status;
	}
	switch route
	{
		case 0:
		scene.target, status = physics.shape_add(&scene.world, physics.sphere(1));
		case 1:
		child: physics.Shape_Handle;
		child_status: physics.Status;
		child, child_status = physics.shape_add(&scene.world, physics.sphere(0.7));
		if child_status != .Ok
		{
			return child_status;
		}
		children: [2]physics.Compound_Child = [2]physics.Compound_Child{
			physics.compound_child(child, physics.pose({-0.4, 0, 0})),
			physics.compound_child(child, physics.pose({0.4, 0, 0})),
		};
		scene.target, status = physics.shape_import_compound(&scene.world, children[:]);
		case 2:
		ctx: cooking.Cooking_Context;
		defer cooking.cooking_context_destroy(&ctx);
		if failure: physics.Status = cooking.cooking_context_init(&ctx); failure != .Ok
		{
			return failure;
		}
		triangles: [2]physics.Triangle = [2]physics.Triangle{
			physics.triangle({-2, 0, -2}, {2, 0, -2}, {2, 0, 2}),
			physics.triangle({-2, 0, -2}, {2, 0, 2}, {-2, 0, 2}),
		};
		mesh: cooking.Cooked_Mesh;
		defer cooking.cooked_mesh_destroy(&mesh);
		cook_status: physics.Status;
		mesh, cook_status = cooking.cook_mesh(&ctx, triangles[:]);
		if cook_status != .Ok
		{
			return cook_status;
		}
		scene.target, status = cooking.cooked_mesh_import(&scene.world, &mesh);
		if failure: physics.Status = cooking.cooked_mesh_destroy(&mesh); failure != .Ok
		{
			return failure;
		}
		if failure: physics.Status = cooking.cooking_context_destroy(&ctx); failure != .Ok
		{
			return failure;
		}
		case 3:
		id: physics.Shape_Type_ID;
		id, status = extension_fixtures.extension_register_sphere(&scene.world);
		if status != .Ok
		{
			return status;
		}
		scene.custom_sphere = {radius=1};
		scene.target, status = physics.custom_shape_add(&scene.world, id, &scene.custom_sphere);
	}
	if status != .Ok
	{
		return status;
	}
	_, status = physics.static_add(&scene.world, physics.static_body(scene.target, physics.pose()), .None);
	if status != .Ok
	{
		return status;
	}
	return .Ok;
}

// store every status/result for untimed validation. do not print or inspect world
// statistics in the measured loops. public entry points own all query execution
run_operation :: proc(scene: ^Scene, operation: int, samples: []Sample)
{
	filter: physics.Query_Filter = physics.Query_Filter{allow=allow_static};
	for &sample, index in samples
	{
		x: f32 = f32(index % 17 - 8) * 0.005;
		ray: physics.Ray = physics.ray({x, 4, 0}, {0, -1, 0}, 8);
		switch operation
		{
			case 0, 1:
			selected: physics.Query_Filter = physics.Query_Filter{};
			if operation == 1
			{
				selected = filter;
			}
			hit: physics.Ray_Hit;
			status: physics.Status;
			hit, status = physics.ray_cast_closest(&scene.world, ray, selected);
			sample = {status=status, count=int(status == .Ok), distance=hit.t};
			case 2:
			hits: [8]physics.Ray_Hit;
			count: int;
			status: physics.Status;
			count, status = physics.ray_cast_all(&scene.world, ray, hits[:], filter);
			sample = {status=status, count=count, distance=hits[0].t};
			case 3:
			hit: physics.Sweep_Hit;
			status: physics.Status;
			hit, status = physics.sweep_closest(&scene.world, scene.query_shape, physics.pose({x, 4, 0}), physics.velocity({0, -5, 0}), 1);
			sample = {status=status, count=int(status == .Ok), distance=hit.sweep.t1};
			case 4:
			hits: [8]physics.Sweep_Hit;
			count: int;
			status: physics.Status;
			count, status = physics.sweep_all(&scene.world, scene.query_shape, physics.pose({x, 4, 0}), physics.velocity({0, -5, 0}), 1, hits[:], filter);
			sample = {status=status, count=count, distance=hits[0].sweep.t1};
			case 5:
			hits: [8]physics.Overlap_Hit;
			count: int;
			status: physics.Status;
			count, status = physics.overlap_all(&scene.world, scene.query_shape, physics.pose({x, 0.25, 0}), hits[:], filter);
			sample = {status=status, count=int(count)};
			case 6:
			manifold: physics.Manifold_Result;
			status: physics.Status;
			manifold, status = physics.collision_query(&scene.world, scene.query_shape, physics.pose({x, 0.25, 0}), scene.target, physics.pose());
			count: i32 = manifold.convex.count;
			if manifold.kind == .Nonconvex
			{
				count = manifold.nonconvex.count;
			}
			sample = {status=status, count=int(count)};
			case 7:
			queries: [2]physics.Collision_Query = [2]physics.Collision_Query{
				{shape_a=scene.query_shape, shape_b=scene.target, pose_a=physics.pose({x, 0.25, 0}), pose_b=physics.pose()},
				{shape_a=scene.query_shape, shape_b=scene.target, pose_a=physics.pose({-x, 0.25, 0}), pose_b=physics.pose()},
			};
			results: [2]physics.Collision_Query_Result;
			status: physics.Status = physics.collision_query_batch(&scene.world, queries[:], results[:]);
			sample = {status=status, count=int(results[0].hit) + int(results[1].hit)};
		}
	}
}

validate :: proc(samples: []Sample, operation, route: int) -> (u64, f64, physics.Status)
{
	hits: u64;
	checksum: f64;
	for sample in samples
	{
		if sample.status != .Ok
		{
			fmt.eprintfln("query_failure route=%s operation=%s status=%v", ROUTES[route], OPERATIONS[operation], sample.status);
			return 0, 0, .Invalid_Argument;
		}
		if sample.count <= 0 || (operation == 7 && sample.count != 2) ||
		sample.distance != sample.distance || sample.distance < 0 || sample.distance > 8
		{
			return 0, 0, .Invalid_Argument;
		}
		hits += u64(sample.count);
		checksum += f64(sample.distance);
	}
	return hits, checksum, .Ok;
}

// distance-query groups are measured separately, after the common queries. their
// total never changes physics_elapsed_ms or any pre-existing timed region
when workload.BENCHMARK_COMPONENTS == "all"
{
	DISTANCE_OPERATIONS: [4]string = {"closest_point", "shape_distance", "depenetration", "overlap_any"};
	run_distance_operation :: proc(scene: ^Scene, operation: int, samples: []Sample)
	{
		// deep smooth custom support needs a larger explicit EPA budget than the
		// API default. no retry or default-policy change occurs inside timing
		settings: physics.Distance_Query_Settings = physics.distance_query_settings_default();
		settings.maximum_iterations = 512;
		for &sample, index in samples
		{
			x: f32 = f32(index % 17 - 8) * 0.005;
			switch operation
			{
				case 0:
				result: physics.Shape_Distance_Result;
				status: physics.Status;
				result, status = physics.shape_closest_point(&scene.world, {x, 4, 0}, scene.target, physics.pose(), settings);
				sample = {status=status, count=int(result.geometry.state != .Unresolved), distance=result.geometry.distance};
				case 1:
				result: physics.Shape_Distance_Result;
				status: physics.Status;
				result, status = physics.shape_distance(&scene.world, scene.query_shape, physics.pose({x, 4, 0}), scene.target, physics.pose(), settings);
				sample = {status=status, count=int(result.geometry.state != .Unresolved), distance=result.geometry.distance};
				case 2:
				result: physics.Shape_Correction_Result;
				status: physics.Status;
				result, status = physics.shape_depenetrate(&scene.world, scene.query_shape, physics.pose({x, 0.25, 0}), scene.target, physics.pose(), settings);
				shift: physics.Vector3 = result.translation;
				sample = {status=status, count=int(result.state != .Unresolved), distance=math.sqrt(shift.x*shift.x+shift.y*shift.y+shift.z*shift.z)};
				case 3:
				state: physics.Overlap_State;
				status: physics.Status;
				state, status = physics.overlap_any(&scene.world, scene.query_shape, physics.pose({x, 0.25, 0}));
				sample = {status=status, count=int(state == .Intersecting)};
			}
		}
	}
	validate_distance :: proc(samples: []Sample, operation, route: int) -> (u64, f64, physics.Status)
	{
		count: u64;
		checksum: f64;
		for &sample in samples
		{
			if sample.status != .Ok || sample.count != 1 || !(sample.distance >= 0 && sample.distance <= 8)
			{
				fmt.eprintfln("distance_failure route=%s operation=%s status=%v count=%d distance=%v", ROUTES[route], DISTANCE_OPERATIONS[operation], sample.status, sample.count, sample.distance);
				return 0, 0, .Invalid_Argument;
			}
			count += u64(sample.count);
			checksum += f64(sample.distance);
		}
		return count, checksum, .Ok;
	}
}
