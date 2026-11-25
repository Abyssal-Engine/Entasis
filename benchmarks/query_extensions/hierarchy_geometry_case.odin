package query_extensions

import math "entasis:math"
import threading "entasis:threading"

import workload "entasis_tools:benchmark/workload"

import "base:runtime"
import "core:fmt"
import core_math "core:math"
import "core:os"
import "core:strings"
import "core:time"
import physics "entasis:physics"
import cooking "entasis:cooking"

Hierarchy_Geometry_Observation :: struct
{
	status: physics.Status,
	count: int,
	shape: physics.Shape_Distance_Result,
	correction: physics.Shape_Correction_Result,
	sweep: physics.Sweep_Hit,
	global_points: [2][3]f64,
}

Hierarchy_Geometry_Case :: struct
{
	world: physics.World,
	target, query: physics.Shape_Handle,
	target_pose: physics.Rigid_Pose,
	contexts: []physics.Query_Context,
	poses: []physics.Rigid_Pose,
	observations: []Hierarchy_Geometry_Observation,
	args: Query_Arguments,
	count, passes: int,
}

hierarchy_geometry_prepare :: proc(fixture: ^Hierarchy_Geometry_Case) -> physics.Status
{
	status: physics.Status;
	fixture.target_pose = physics.pose({16, -8, 32}, {0, 1, 0, 0});
	workload.extension_require(physics.world_init(&fixture.world, world_description(1)), "hierarchy geometry world");
	box, sphere: physics.Shape_Handle;
	box, status = physics.shape_add(&fixture.world, physics.box(1, 1, 1));
	workload.extension_require(status, "hierarchy geometry box");
	sphere, status = physics.shape_add(&fixture.world, physics.sphere(0.25));
	workload.extension_require(status, "hierarchy geometry sphere");
	fixture.target, fixture.query = box, sphere;
	cell: string = fixture.args.query_cell;
	if strings.contains(cell, "mesh128")
	{
		triangles: [128]physics.Triangle;
		for z in 0..<8
		{
			for x in 0..<8
			{
				a: physics.Vector3 = {f32(x), 0, f32(z)};
				b: physics.Vector3 = {f32(x+1), 0, f32(z)};
				c: physics.Vector3 = {f32(x+1), 0, f32(z+1)};
				d: physics.Vector3 = {f32(x), 0, f32(z+1)};
				triangles[2*(8*z+x)] = physics.triangle(a, b, c);
				triangles[2*(8*z+x)+1] = physics.triangle(a, c, d);
			}
		}
		cooker: cooking.Cooking_Context;
		workload.extension_require(cooking.cooking_context_init(&cooker), "hierarchy geometry cooker");
		defer cooking.cooking_context_destroy(&cooker);
		mesh: cooking.Cooked_Mesh;
		mesh, status = cooking.cook_mesh(&cooker, triangles[:]);
		workload.extension_require(status, "hierarchy geometry cook");
		defer cooking.cooked_mesh_destroy(&mesh);
		fixture.target, status = cooking.cooked_mesh_import(&fixture.world, &mesh);
		workload.extension_require(status, "hierarchy geometry mesh");
		wrapper: [1]physics.Compound_Child = {physics.compound_child(fixture.target, physics.pose())};
		fixture.target, status = physics.shape_import_compound(&fixture.world, wrapper[:]);
		workload.extension_require(status, "hierarchy geometry mesh wrapper");
	}
	else if cell != "query-box-1"
	{
		columns, rows: [8]physics.Compound_Child;
		for &child, column in columns
		{
			child = physics.compound_child(box, physics.pose({4*f32(column), 0, 0}));
		}
		row: physics.Shape_Handle;
		row, status = physics.shape_import_big_compound(&fixture.world, columns[:]);
		workload.extension_require(status, "hierarchy geometry row");
		for &child, index in rows
		{
			child = physics.compound_child(row, physics.pose({0, 0, 4*f32(index)}));
		}
		fixture.target, status = physics.shape_import_compound(&fixture.world, rows[:]);
		workload.extension_require(status, "hierarchy geometry grid");
	}
	if cell != "query-box-1" && fixture.args.query_operation == "distance" || strings.has_prefix(cell, "compound4-")
	{
		children: [8]physics.Compound_Child;
		count: int = 4 if strings.has_prefix(cell, "compound4-") else 8;
		spacing: f32 = 1.5 if strings.contains(cell, "mesh128") else 4;
		for &child, index in children[:count]
		{
			child = physics.compound_child(sphere, physics.pose({spacing*f32(index), 0, 0}));
		}
		fixture.query, status = physics.shape_import_compound(&fixture.world, children[:count]);
		workload.extension_require(status, "hierarchy geometry query union");
	}
	_, status = physics.static_add(&fixture.world, physics.static_body(fixture.target, fixture.target_pose), .None);
	workload.extension_require(status, "hierarchy geometry static");
	for &pose, index in fixture.poses
	{
		local: physics.Vector3 = {0, 2+2*f32(index%2), 4*f32((index/2)%8)};
		if fixture.args.query_operation == "closest-point"
		{
			local.x = 4*f32((index/16)%8);
		}
		if fixture.args.query_operation == "depenetration"
		{
			local.y = 0.625 if index%2 == 0 else 2;
		}
		if strings.has_prefix(fixture.args.query_operation, "sweep-")
		{
			local.y = 4;
			if index%2 != 0
			{
				local.z = 40;
			}
		}
		if cell == "query-box-1"
		{
			local.x, local.z = 0, 0 if index%2 == 0 || !strings.has_prefix(fixture.args.query_operation, "sweep-") else 40;
		}
		if strings.contains(cell, "mesh128")
		{
			local.x = 0.75;
			if local.z != 40
			{
				local.z = f32((index/2)%8)+0.25;
			}
		}
		pose = physics.pose(math.vector3_add(fixture.target_pose.position, math.quaternion_transform(local, fixture.target_pose.orientation)), fixture.target_pose.orientation);
	}
	for &query_context in fixture.contexts
	{
		workload.extension_require(physics.query_context_init(&query_context, &fixture.world), "hierarchy geometry context");
		workload.extension_require(physics.distance_query_reserve_with_context(&query_context, {128, 256, 384}), "hierarchy geometry reserve");
	}
	return .Ok;
}

hierarchy_geometry_query :: proc "contextless" (fixture: ^Hierarchy_Geometry_Case, worker, index: int) -> Hierarchy_Geometry_Observation
{
	observation: Hierarchy_Geometry_Observation;
	query_context: ^physics.Query_Context = &fixture.contexts[worker];
	pose: physics.Rigid_Pose = fixture.poses[index];
	if fixture.args.query_case == "global"
	{
		when physics.PRECISION_NAME == "mixed64"
		{
			pose_a: physics.Global_Pose = {position={1e9+f64(pose.position.x), f64(pose.position.y), f64(pose.position.z)}, orientation=pose.orientation};
			pose_b: physics.Global_Pose = {position={1e9+f64(fixture.target_pose.position.x), f64(fixture.target_pose.position.y), f64(fixture.target_pose.position.z)}, orientation=fixture.target_pose.orientation};
			result: physics.Global_Shape_Distance_Result;
			switch fixture.args.query_operation
			{
			case "closest-point":
				result, observation.status = physics.shape_closest_point_global_with_context(query_context, pose_a.position, fixture.target, pose_b);
			case "distance":
				result, observation.status = physics.shape_distance_global_with_context(query_context, fixture.query, pose_a, fixture.target, pose_b);
			case "depenetration":
				observation.correction, observation.status = physics.shape_depenetrate_global_with_context(query_context, fixture.query, pose_a, fixture.target, pose_b);
			}
			observation.shape = {geometry={state=result.geometry.state, normal=result.geometry.normal, distance=result.geometry.distance, depth=result.geometry.depth, iterations=result.geometry.iterations}, child_a=result.child_a, child_b=result.child_b};
			observation.global_points = {{result.geometry.point_a.x, result.geometry.point_a.y, result.geometry.point_a.z}, {result.geometry.point_b.x, result.geometry.point_b.y, result.geometry.point_b.z}};
		}
	}
	else
	{
		switch fixture.args.query_operation
		{
		case "closest-point":
			observation.shape, observation.status = physics.shape_closest_point_with_context(query_context, pose.position, fixture.target, fixture.target_pose);
		case "distance":
			observation.shape, observation.status = physics.shape_distance_with_context(query_context, fixture.query, pose, fixture.target, fixture.target_pose);
		case "depenetration":
			observation.correction, observation.status = physics.shape_depenetrate_with_context(query_context, fixture.query, pose, fixture.target, fixture.target_pose);
		case:
			motion: physics.Body_Velocity = physics.velocity(math.quaternion_transform({0.25, -4, 0.125}, fixture.target_pose.orientation));
			if (fixture.args.query_cell == "compound4-nested64-angular" || fixture.args.query_cell == "compound4-mesh128-angular")
			{
				motion.angular = math.quaternion_transform({1, 0, 0}, fixture.target_pose.orientation);
			}
			switch fixture.args.query_operation
			{
			case "sweep-any":
				state: physics.Query_Hit_State;
				state, observation.status = physics.sweep_any_with_context(query_context, fixture.query, pose, motion, 1);
				observation.count = 1 if state == .Hit else 0;
			case "sweep-closest":
				observation.sweep, observation.status = physics.sweep_closest_with_context(query_context, fixture.query, pose, motion, 1);
				observation.count = 1 if observation.status == .Ok else 0;
			case "sweep-all":
				hits: [1]physics.Sweep_Hit;
				observation.count, observation.status = physics.sweep_all_with_context(query_context, fixture.query, pose, motion, 1, hits[:]);
				observation.sweep = hits[0];
			}
			return observation;
		}
	}
	observation.count = 1 if observation.status == .Ok else 0;
	return observation;
}

hierarchy_geometry_worker :: proc "contextless" (worker: int, dispatcher: ^threading.Thread_Dispatcher_Boundary)
{
	fixture: ^Hierarchy_Geometry_Case = (^Hierarchy_Geometry_Case)(dispatcher.unmanaged_context);
	width: int = HIERARCHY_INPUTS/fixture.args.workers;
	for _ in 0..<fixture.passes
	{
		for offset in 0..<fixture.count
		{
			index: int = worker*width+offset%width;
			fixture.observations[index] = hierarchy_geometry_query(fixture, worker, index);
		}
	}
}

hierarchy_geometry_validate :: proc "contextless" (fixture: ^Hierarchy_Geometry_Case, index: int) -> physics.Status
{
	observation: Hierarchy_Geometry_Observation = fixture.observations[index];
	operation, cell: string = fixture.args.query_operation, fixture.args.query_cell;
	if (operation == "sweep-any" || operation == "sweep-closest" || operation == "sweep-all")
	{
		count: int = 1 if index%2 == 0 else 0;
		status: physics.Status = .Not_Found if count == 0 && operation == "sweep-closest" else .Ok;
		if observation.status != status || observation.count != count
		{
			return .Invalid_Description;
		}
		if count > 0 && operation != "sweep-any"
		{
			expected_t: f32 = 0.9375 if cell == "compound4-mesh128" || cell == "compound4-mesh128-angular" else 0.8125;
			if observation.sweep.sweep.state != .Hit || !(abs(observation.sweep.sweep.t1-expected_t) <= 5e-4) ||
				!(observation.sweep.sweep.t0 <= observation.sweep.sweep.t1 && observation.sweep.sweep.t0 >= 0) ||
				!(abs(observation.sweep.sweep.normal.x) <= 1e-4 && observation.sweep.sweep.normal.y >= 0.999 && observation.sweep.sweep.normal.y <= 1.001 && abs(observation.sweep.sweep.normal.z) <= 1e-4) ||
				!(abs(observation.sweep.sweep.location.x) <= 256 && abs(observation.sweep.sweep.location.y) <= 256 && abs(observation.sweep.sweep.location.z) <= 256)
			{
				return .Invalid_Description;
			}
		}
		return .Ok;
	}
	if observation.status != .Ok || observation.count != 1
	{
		return .Invalid_Description;
	}
	if operation == "depenetration"
	{
		expected: f32 = 0.125 if index%2 == 0 else 0;
		if !(abs(observation.correction.translation.y-expected) <= 1e-4) ||
			!(abs(observation.correction.translation.x) <= 1e-4 && abs(observation.correction.translation.z) <= 1e-4) ||
			(observation.correction.state != .Separated && observation.correction.state != .Touching) ||
			(observation.correction.iterations != 1 && index%2 == 0) || (observation.correction.iterations != 0 && index%2 != 0)
		{
			return .Invalid_Description;
		}
		return .Ok;
	}
	expected_distance: f32 = 1.5+2*f32(index%2);
	if operation == "distance"
	{
		expected_distance -= 0.25;
	}
	geometry: physics.Distance_Query_Geometry = observation.shape.geometry;
	expected_a: i32 = 0 if operation == "distance" && cell != "query-box-1" else -1;
	expected_b: i32 = i32((index/2)%8) if cell != "query-box-1" else -1;
	if geometry.state != .Separated || !(abs(geometry.distance-expected_distance) <= 1e-4) ||
		geometry.depth != 0 || observation.shape.child_a != expected_a || observation.shape.child_b != expected_b ||
		!(abs(geometry.normal.x) <= 1e-4 && abs(geometry.normal.y-1) <= 1e-4 && abs(geometry.normal.z) <= 1e-4)
	{
		return .Invalid_Description;
	}
	point_a: physics.Vector3 = fixture.poses[index].position;
	if operation == "distance"
	{
		point_a.y -= 0.25;
	}
	point_b: physics.Vector3 = point_a;
	point_b.y = fixture.target_pose.position.y+0.5;
	points: [2][3]f64 = {
		{f64(geometry.point_a.x), f64(geometry.point_a.y), f64(geometry.point_a.z)},
		{f64(geometry.point_b.x), f64(geometry.point_b.y), f64(geometry.point_b.z)},
	};
	if fixture.args.query_case == "global"
	{
		points = observation.global_points;
		points[0][0] -= 1e9;
		points[1][0] -= 1e9;
	}
	if operation == "closest-point"
	{
		for expected, side in ([2]physics.Vector3{point_a, point_b})
		{
			for value, axis in ([3]f64{f64(expected.x), f64(expected.y), f64(expected.z)})
			{
				if !(abs(points[side][axis]-value) <= 1e-4)
				{
					return .Invalid_Description;
				}
			}
		}
	}
	else
	{
		// GJK witnesses may move tangentially while satisfying the same surfaces
		center: physics.Vector3 = fixture.poses[index].position;
		dx, dy, dz: f64 = points[0][0]-f64(center.x), points[0][1]-f64(center.y), points[0][2]-f64(center.z);
		sx, sy, sz: f64 = points[0][0]-points[1][0], points[0][1]-points[1][1], points[0][2]-points[1][2];
		if !(abs(core_math.sqrt(dx*dx+dy*dy+dz*dz)-0.25) <= 1e-4) ||
			!(abs(points[1][0]-f64(center.x)) <= 0.5 && abs(points[1][2]-f64(center.z)) <= 0.5) ||
			!(abs(points[1][1]-f64(point_b.y)) <= 1e-4) ||
			!(abs(core_math.sqrt(sx*sx+sy*sy+sz*sz)-f64(expected_distance)) <= 1e-4)
		{
			return .Invalid_Description;
		}
	}
	return .Ok;
}

run_hierarchy_geometry_case :: proc(args: Query_Arguments) -> physics.Status
{
	fixture: Hierarchy_Geometry_Case = {args=args};
	context_error, pose_error, observation_error: runtime.Allocator_Error;
	fixture.contexts, context_error = make([]physics.Query_Context, args.workers);
	defer delete(fixture.contexts);
	fixture.poses, pose_error = make([]physics.Rigid_Pose, HIERARCHY_INPUTS);
	defer delete(fixture.poses);
	fixture.observations, observation_error = make([]Hierarchy_Geometry_Observation, HIERARCHY_INPUTS);
	defer delete(fixture.observations);
	if context_error != nil || pose_error != nil || observation_error != nil
	{
		panic("hierarchy geometry storage");
	}
	defer physics.world_destroy(&fixture.world);
	defer
	{
		for &query_context in fixture.contexts
		{
			physics.query_context_destroy(&query_context);
		}
	}
	workload.extension_require(hierarchy_geometry_prepare(&fixture), "hierarchy geometry prepare");
	dispatcher: threading.Thread_Dispatcher;
	if threading.thread_dispatcher_initialize(&dispatcher, args.workers) != .Ok
	{
		return .Capacity_Missing;
	}
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
	fixture.count, fixture.passes = 128, 1;
	if boundary.dispatch(boundary, hierarchy_geometry_worker, args.workers, &fixture) != .Ok
	{
		return .Invalid_Description;
	}
	fixture.count = HIERARCHY_INPUTS/args.workers;
	if boundary.dispatch(boundary, hierarchy_geometry_worker, args.workers, &fixture) != .Ok
	{
		return .Invalid_Description;
	}
	for index in 0..<HIERARCHY_INPUTS
	{
		workload.extension_require(hierarchy_geometry_validate(&fixture, index), "hierarchy geometry independent oracle");
	}
	fixture.passes = HIERARCHY_PASSES;
	start: time.Tick = time.tick_now();
	dispatch_status: threading.Threading_Status = boundary.dispatch(boundary, hierarchy_geometry_worker, args.workers, &fixture);
	elapsed: f64 = f64(time.tick_diff(start, time.tick_now()))/1e6;
	if dispatch_status != .Ok || !(elapsed > 0 && elapsed < core_math.F64_MAX)
	{
		return .Invalid_Description;
	}
	results: u64;
	for index in 0..<HIERARCHY_INPUTS
	{
		workload.extension_require(hierarchy_geometry_validate(&fixture, index), "hierarchy geometry measured oracle");
		results += u64(fixture.observations[index].count)*HIERARCHY_PASSES;
	}
	file: ^os.File;
	state: workload.Extension_CSV_State;
	file, state = workload.extension_csv_open(args.output);
	if state == .Empty
	{
		if fmt.fprintln(file, "worker_count,case_status,metric_status,physics_elapsed_ms,benchmark_components,precision,query_case,query_operation,query_cell,input_count,passes,query_count,warmup_queries,hit_count,checksum,oracle_queries,benchmark_parameters") <= 0
		{
			panic("hierarchy geometry CSV header");
		}
	}
	if fmt.fprintf(file, "%d,ok,ok,%.9f,all,%s,%s,%s,%s,1536,8,12288,%d,%d,%d,1536,workload=query_extensions;region=dispatch-query-results;case=%s;operation=%s;cell=%s;input-count=1536;passes=8\n", args.workers, elapsed, physics.PRECISION_NAME, args.query_case, args.query_operation, args.query_cell, 128*args.workers, results, results, args.query_case, args.query_operation, args.query_cell) <= 0
	{
		panic("hierarchy geometry CSV row");
	}
	workload.extension_csv_close(file);
	return .Ok;
}
