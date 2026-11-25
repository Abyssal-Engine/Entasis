package queries_tests

import math "entasis:math"
import memory "entasis:memory"

import "core:testing"
import core_math "core:math"
import simulation "entasis:internal/simulation"

@(test)
box_rays_preserve_nonzero_sub_epsilon_axes_and_exact_endpoints :: proc(t: ^testing.T)
{
	box: simulation.Box = {1, 4503599627370496.0, 1};
	pose: simulation.Rigid_Pose = simulation.rigid_pose_identity();
	query: simulation.Wide_Ray_Query = {lane_count=8};
	query.rays[0] = {origin={2, 0, 0}, direction={-4.44089209850062616169452667236328125e-16, 1, 0}, maximum_t=4503599627370496.0};
	query.rays[1] = query.rays[0];
	query.rays[1].maximum_t = 2251799813685248.0;
	query.rays[2] = query.rays[0];
	query.rays[2].maximum_t = core_math.nextafter_f32(2251799813685248.0, 0);
	negative_zero: f32 = transmute(f32)u32(0x80000000);
	for lane in 3..<8
	{
		query.rays[lane] = {origin={1, -2, 0}, direction={0, 1, 0}, maximum_t=4};
		if lane == 4 || lane == 6
		{
			query.rays[lane].direction.x = negative_zero;
		}
		if lane >= 5
		{
			query.rays[lane].origin.x = 2;
		}
	}
	wide: simulation.Wide_Ray_Result = simulation.wide_ray_test_box(box, pose, query);
	for ray, lane in query.rays
	{
		scalar: simulation.Shape_Ray_Hit;
		status: simulation.Physics_Status;
		scalar, status = simulation.box_ray_test(box, pose, ray);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, wide.status[lane], simulation.Physics_Status.Ok);
		expected: simulation.Reference_State = .Missing;
		if lane < 2 || lane == 3 || lane == 4
		{
			expected = .Present;
		}
		testing.expect_value(t, scalar.state, expected);
		testing.expect_value(t, wide.hits[lane].state, expected);
		if lane < 2
		{
			for hit in ([2]simulation.Shape_Ray_Hit{scalar, wide.hits[lane]})
			{
				testing.expect_value(t, hit.t, f32(2251799813685248.0));
				testing.expect_value(t, hit.normal, math.Vector3{1, 0, 0});
				testing.expect_value(t, math.vector3_add(ray.origin, math.vector3_scale(ray.direction, hit.t)), math.Vector3{1, 2251799813685248.0, 0});
			}
		}
	}
}

resolution_custom_ray :: proc "contextless" (
	shape: rawptr, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray,
	registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	_ = registry;
	if ray.maximum_t == 7
	{
		return {}, .Invalid_Description;
	}
	hit, status := simulation.sphere_ray_test((^simulation.Sphere)(shape)^, pose, ray);
	if hit.state == .Present
	{
		hit.child_index = 73;
	}
	return hit, status;
}

@(test)
resolved_ray_dispatch_matches_every_primitive_and_custom_registration :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 8, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	sphere := simulation.Sphere{0.75};
	capsule := simulation.Capsule{0.5, 0.75};
	box := simulation.Box{0.7, 1.0, 0.8};
	cylinder := simulation.Cylinder{0.8, 0.7};
	triangle := simulation.Triangle{{-2, 0, -2}, {0, 0, 2}, {2, 0, -2}};
	points, starts, indices := cube_hull_data();
	hull: simulation.Convex_Hull;
	testing.expect_value(t, simulation.convex_hull_create(
		&hull, &points[0], len(points), &starts[0], len(starts), &indices[0], len(indices), &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.convex_hull_dispose(&hull, &pool);
	shape_indices: [7]simulation.Typed_Index;
	statuses: [7]simulation.Physics_Status;
	shape_indices[0], statuses[0] = simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	shape_indices[1], statuses[1] = simulation.shape_registry_add(&shapes, simulation.CAPSULE_TYPE_ID, &capsule);
	shape_indices[2], statuses[2] = simulation.shape_registry_add(&shapes, simulation.BOX_TYPE_ID, &box);
	shape_indices[3], statuses[3] = simulation.shape_registry_add(&shapes, simulation.CYLINDER_TYPE_ID, &cylinder);
	shape_indices[4], statuses[4] = simulation.shape_registry_add(&shapes, simulation.TRIANGLE_TYPE_ID, &triangle);
	shape_indices[5], statuses[5] = simulation.shape_registry_add(&shapes, simulation.CONVEX_HULL_TYPE_ID, &hull);
	registration := shapes.batches[simulation.SPHERE_TYPE_ID].metadata;
	registration.ray = resolution_custom_ray;
	custom_type, status := simulation.shape_registry_register_custom(&shapes, registration);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	shape_indices[6], statuses[6] = simulation.shape_registry_add(&shapes, int(custom_type), &sphere);
	for shape_status in statuses
	{
		testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	}
	directions := [8]math.Vector3{
		{1, 0.37, 0.21}, {-0.81, 0.46, -0.35}, {0.42, -0.73, 0.54}, {-0.58, -0.31, 0.75},
		{1, 0, 0}, {0, -1, 0}, {0, 0, 1}, {1e-7, -1, 1e-7},
	};
	modes := [2]simulation.Query_Collection_Mode{.Earliest, .All};
	for shape_index, type_slot in shape_indices
	{
		for rotation in 0 ..< 4
		{
			pose := simulation.Rigid_Pose{
				position={f32(type_slot) * 4 - 8, 1.25, -2.5},
				orientation=math.quaternion_from_axis_angle({0.36, 0.48, 0.8}, f32(rotation) * 0.37),
			};
			for direction in directions
			{
				for variant in 0 ..< 4
				{
					local_origin := math.vector3_scale(direction, -4);
					if variant == 1
					{
						local_origin = {};
					}
					else if variant == 2
					{
						local_origin = math.vector3_add(local_origin, {0, 5, 3});
					}
					ray := simulation.Tree_Ray{
						origin=math.vector3_add(pose.position, math.quaternion_transform(local_origin, pose.orientation)),
						direction=math.quaternion_transform(direction, pose.orientation),
						maximum_t=20,
					};
					if variant == 3
					{
						ray.maximum_t = 0.125;
					}
					reference, reference_status := simulation.shape_registry_ray_test(&shapes, shape_index, pose, ray);
					for mode in modes
					{
						hit: simulation.Ray_Query_Hit;
						collector := simulation.Ray_Query_Collector{
							hits={memory=&hit, length=1, id=-1}, mode=mode,
						};
						actual_status := simulation.query_ray_shape(
							&shapes, {shape=shape_index, pose=pose, target_id=i32(type_slot)},
							ray, &collector, &pool,
						);
						testing.expect_value(t, actual_status, reference_status);
						testing.expect_value(t, collector.count > 0, reference.state == .Present);
						if reference.state == .Present
						{
							testing.expect_value(t, hit.t, reference.t);
							testing.expect_value(t, hit.normal, reference.normal);
							testing.expect_value(t, hit.child_index, reference.child_index);
							testing.expect_value(t, hit.target_id, i32(type_slot));
							testing.expect_value(t, hit.ray_id, i32(0));
							testing.expect_value(t, hit.location, math.vector3_add(ray.origin, math.vector3_scale(ray.direction, reference.t)));
						}
					}
				}
			}
		}
	}
}

Resolution_Callback_State :: struct
{
	target_calls: int,
	child_calls:  int,
	hit_calls:    int,
	allow_target: simulation.Query_Filter_Result,
	allow_child:  simulation.Query_Filter_Result,
	hit_status:   simulation.Physics_Status,
}

resolution_allow_target :: proc "contextless" (user_context: rawptr, target_id: i32) -> simulation.Query_Filter_Result
{
	_ = target_id;
	state := (^Resolution_Callback_State)(user_context);
	state.target_calls += 1;
	return state.allow_target;
}

resolution_allow_child :: proc "contextless" (user_context: rawptr, target_id, child_index: i32) -> simulation.Query_Filter_Result
{
	_, _ = target_id, child_index;
	state := (^Resolution_Callback_State)(user_context);
	state.child_calls += 1;
	return state.allow_child;
}

resolution_report_hit :: proc "contextless" (
	user_context: rawptr, ray: simulation.Tree_Ray, hit: ^simulation.Ray_Query_Hit, maximum_t: ^f32,
) -> simulation.Physics_Status
{
	_ = ray;
	state := (^Resolution_Callback_State)(user_context);
	state.hit_calls += 1;
	maximum_t^ = min(maximum_t^, hit.t);
	return state.hit_status;
}

@(test)
resolved_ray_dispatch_preserves_filters_errors_and_custom_child_ids :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 4, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	registration := shapes.batches[simulation.SPHERE_TYPE_ID].metadata;
	registration.ray = resolution_custom_ray;
	custom_type, status := simulation.shape_registry_register_custom(&shapes, registration);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{1};
	shape, add_status := simulation.shape_registry_add(&shapes, int(custom_type), &sphere);
	testing.expect_value(t, add_status, simulation.Physics_Status.Ok);
	target := simulation.Shape_Query_Target{shape=shape, pose=simulation.rigid_pose_identity(), target_id=91};
	ray := simulation.Tree_Ray{origin={-4, 0, 0}, direction={1, 0, 0}, maximum_t=12};
	for variant in 0 ..< 4
	{
		state: Resolution_Callback_State = {
			allow_target=.Allow if variant != 0 else .Reject,
			allow_child=.Allow if variant != 1 else .Reject,
		};
		if variant == 3
		{
			state.hit_status = .Invalid_Description;
		}
		hit: simulation.Ray_Query_Hit;
		collector := simulation.Ray_Query_Collector{
			hits={memory=&hit, length=1, id=-1}, mode=.Earliest,
			callbacks={filter={allow_target=resolution_allow_target, allow_child=resolution_allow_child},
				hit=resolution_report_hit, user_context=&state},
		};
		query_status := simulation.query_ray_shape(&shapes, target, ray, &collector, &pool);
		testing.expect_value(t, query_status, state.hit_status);
		testing.expect_value(t, state.target_calls, 1);
		testing.expect_value(t, state.child_calls, int(variant != 0));
		testing.expect_value(t, state.hit_calls, int(variant >= 2));
		if variant >= 2
		{
			testing.expect_value(t, hit.child_index, i32(73));
		}
	}
	hit: simulation.Ray_Query_Hit;
	collector := simulation.Ray_Query_Collector{hits={memory=&hit, length=1, id=-1}, mode=.Earliest};
	ray.maximum_t = 7;
	testing.expect_value(t, simulation.query_ray_shape(&shapes, target, ray, &collector, &pool), simulation.Physics_Status.Invalid_Description);
	testing.expect_value(t, collector.count, 0);
	testing.expect_value(t, simulation.shape_registry_remove(&shapes, shape), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.query_ray_shape(&shapes, target, ray, &collector, &pool), simulation.Physics_Status.Not_Found);
}

resolution_mesh_scan :: proc "contextless" (mesh: ^simulation.Mesh, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray) -> simulation.Shape_Ray_Hit
{
	inverse: math.Quaternion = math.quaternion_conjugate(pose.orientation);
	origin: math.Vector3 = math.quaternion_transform(math.vector3_subtract(ray.origin, pose.position), inverse);
	direction: math.Vector3 = math.quaternion_transform(ray.direction, inverse);
	best: simulation.Shape_Ray_Hit = simulation.shape_ray_miss();
	limit: f32 = ray.maximum_t;
	for index in 0..<int(mesh.triangles.length)
	{
		triangle: simulation.Triangle = mesh.triangles.memory[index];
		t: f32;
		normal: math.Vector3;
		state: simulation.Reference_State;
		t, normal, state = simulation.triangle_ray_test_local(
			math.vector3_multiply(triangle.a, mesh.scale), math.vector3_multiply(triangle.b, mesh.scale),
			math.vector3_multiply(triangle.c, mesh.scale), origin, direction,
		);
		if state == .Present && t <= limit
		{
			best = {t=t, normal=math.quaternion_transform(normal, pose.orientation), child_index=i32(index), state=.Present};
			limit = t;
		}
	}
	return best;
}

@(test)
direct_and_nested_mesh_rays_preserve_ties_endpoints_scale_and_deep_continuation :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	// cover complete bundles, every scalar remainder and ascending equal-hit publication
	for count in 1..=17
	{
		triangles: [17]simulation.Triangle;
		for &triangle in triangles
		{
			triangle = {{0, 0, 0}, {1, 0, 0}, {1, 0, 1}};
		}
		mesh: simulation.Mesh;
		testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], count, {1, 1, 1}, &pool), simulation.Physics_Status.Ok);
		defer simulation.mesh_dispose(&mesh, &pool);
		for probe in 0..<4
		{
			ray: simulation.Tree_Ray = {origin={0.75, 1, 0.25}, direction={0, -1, 0}, maximum_t=1};
			switch probe
			{
			case 1:
				ray.maximum_t = core_math.nextafter_f32(1, 0);
			case 2:
				ray.origin.x = 2;
			case 3:
				ray.origin.y = -1;
				ray.direction.y = 1;
			}
			reference: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, simulation.rigid_pose_identity(), ray);
			testing.expect_value(t, reference.state, simulation.Reference_State.Present if probe == 0 else simulation.Reference_State.Missing);
			if probe == 0
			{
				testing.expect_value(t, reference.child_index, i32(count-1));
			}
			actual: simulation.Shape_Ray_Hit;
			status: simulation.Physics_Status;
			actual, status = simulation.mesh_ray_test(&mesh, simulation.rigid_pose_identity(), ray);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			testing.expect_value(t, actual, reference);
			testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference.t);
			testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference.normal.x);
			testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference.normal.y);
			testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference.normal.z);
		}
	}
	Mesh_Scan_Probe :: struct
	{
		triangle: simulation.Triangle,
		ray: simulation.Tree_Ray,
		scale: math.Vector3,
	}
	probes: [9]Mesh_Scan_Probe = {
		{triangle={{-1, 0, 0}, {1, 0, 0}, {1, 0, 1}}, ray={origin={core_math.nextafter_f32(1, core_math.F32_MAX), 1, 0.25}, direction={0, -1, 0}, maximum_t=1}, scale={1, 1, 1}},
		{triangle={{-1048576, 0, 0}, {0, 0, 0}, {0, 0, 1}}, ray={origin={0.03125, 1, 0.25}, direction={0, -1, 0}, maximum_t=1}, scale={1, 1, 1}},
		{triangle={{0, 0, 0}, {1, 0, 0}, {1, 0, 1}}, ray={origin={0.75, 1, 0.25}, direction={0, -25, 0}, maximum_t=f32(1)/25}, scale={1, 1, 1}},
		{triangle={{0, 0, 0}, {1, -1, 0}, {-1, -2, 1}}, ray={origin={1, 0.25, 3.25}, direction={-1, -1, -3}, maximum_t=1}, scale={1, 1, 1}},
		{triangle={{0, 0, 0}, {1267650600228229401496703205376, 0, 0}, {0, 0, 1.0/1267650600228229401496703205376}}, ray={origin={1267650600228229401496703205376, 1, 1267650600228229401496703205376}, direction={1267650600228229401496703205376, -1, 1267650600228229401496703205376}, maximum_t=1}, scale={1, 1, 1}},
		{triangle={{0, 0, 0}, {1099511627776, 0, 0}, {0, 0, 1099511627776}}, ray={origin={274877906944, 1, 274877906944}, direction={0, -1, 0}, maximum_t=1}, scale={1, 1, 1}},
		{triangle={{0, 0, 0}, {0, 0, 1}, {0, 1, 0}}, ray={origin={0, 0.25, 0.25}, direction={-1.0/170141183460469231731687303715884105728, 1, 0}, maximum_t=0}, scale={1, 1, 1}},
		{triangle={{0, 0, 0}, {1, 0, 0}, {1, 0, 1}}, ray={origin={0.75/17179869184, 1, 0.25/17179869184}, direction={0, -1, 0}, maximum_t=1}, scale={1.0/17179869184, 1, 1.0/17179869184}},
		{triangle={{0, 0, 0}, {1, 0, 0}, {1, 0, 1}}, ray={origin={0.75/4294967296, 1, 0.25/4294967296}, direction={0, -1, 0}, maximum_t=1}, scale={1.0/4294967296, 1, 1.0/4294967296}},
	};
	// each exceptional input reaches every complete-bundle lane and the last scalar remainder
	for probe, probe_index in probes
	{
		for placement in 0..=8
		{
			count: int = 8 if placement < 8 else 17;
			index: int = placement if placement < 8 else 16;
			triangles: [17]simulation.Triangle;
			for &triangle in triangles
			{
				triangle = {probe.triangle.a, probe.triangle.c, probe.triangle.b};
			}
			triangles[index] = probe.triangle;
			mesh: simulation.Mesh;
			testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], count, probe.scale, &pool), simulation.Physics_Status.Ok);
			defer simulation.mesh_dispose(&mesh, &pool);
			reference: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, simulation.rigid_pose_identity(), probe.ray);
			if probe_index < 6 || probe_index == 8
			{
				testing.expect_value(t, reference.state, simulation.Reference_State.Present);
				testing.expect_value(t, reference.child_index, i32(index));
			}
			if probe_index == 3
			{
				testing.expect_value(t, transmute(u32)reference.normal.z, u32(0x3f678f8b));
			}
			actual: simulation.Shape_Ray_Hit;
			status: simulation.Physics_Status;
			actual, status = simulation.mesh_ray_test(&mesh, simulation.rigid_pose_identity(), probe.ray);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			testing.expect_value(t, actual, reference);
			testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference.t);
			testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference.normal.x);
			testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference.normal.y);
			testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference.normal.z);
		}
	}
	// equal rounded parameters cross both a bundle boundary and the final remainder
	for count in ([3]int{8, 16, 17})
	{
		first: int = 6 if count == 8 else 7 if count == 16 else 15;
		triangles: [17]simulation.Triangle;
		for &triangle in triangles
		{
			triangle = {{0, 0, 0}, {1, 0, 1}, {1, 0, 0}};
		}
		triangles[first] = {{0, 0, 0}, {1, 0, 0}, {1, 0, 1}};
		triangles[first+1] = {{0, -1e-8, 0}, {1, -1e-8, 0}, {1, -1e-8, 1}};
		mesh: simulation.Mesh;
		testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], count, {1, 1, 1}, &pool), simulation.Physics_Status.Ok);
		defer simulation.mesh_dispose(&mesh, &pool);
		ray: simulation.Tree_Ray = {origin={0.75, 1, 0.25}, direction={0, -25, 0}, maximum_t=1};
		reference: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, reference.child_index, i32(first+1));
		actual: simulation.Shape_Ray_Hit;
		status: simulation.Physics_Status;
		actual, status = simulation.mesh_ray_test(&mesh, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, actual, reference);
		testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference.t);
		testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference.normal.x);
		testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference.normal.y);
		testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference.normal.z);
	}
	// a discarded farther hit must not overwrite the closer triangle's different normal
	for order in 0..<2
	{
		triangles: [16]simulation.Triangle;
		for &triangle in triangles
		{
			triangle = {probes[3].triangle.a, probes[3].triangle.c, probes[3].triangle.b};
		}
		triangles[7+order] = probes[3].triangle;
		triangles[8-order] = {{0, 0, 0}, {4, 0, 4}, {0, 0, 4}};
		mesh: simulation.Mesh;
		testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], len(triangles), {1, 1, 1}, &pool), simulation.Physics_Status.Ok);
		defer simulation.mesh_dispose(&mesh, &pool);
		reference: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, simulation.rigid_pose_identity(), probes[3].ray);
		testing.expect_value(t, reference.child_index, i32(8-order));
		testing.expect_value(t, reference.t, f32(0.25));
		actual: simulation.Shape_Ray_Hit;
		status: simulation.Physics_Status;
		actual, status = simulation.mesh_ray_test(&mesh, simulation.rigid_pose_identity(), probes[3].ray);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, actual, reference);
		testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference.t);
		testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference.normal.x);
		testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference.normal.y);
		testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference.normal.z);
	}
	// the scalar predicate can accept a point beyond a parallel geometric face
	{
		triangle: simulation.Triangle = {{-1, 0, 0}, {1, 0, 0}, {1, 0, 1}};
		mesh: simulation.Mesh;
		testing.expect_value(t, simulation.mesh_create(&mesh, &triangle, 1, {1, 1, 1}, &pool), simulation.Physics_Status.Ok);
		defer simulation.mesh_dispose(&mesh, &pool);
		ray: simulation.Tree_Ray = {origin={core_math.nextafter_f32(1, core_math.F32_MAX), 1, 0.25}, direction={0, -1, 0}, maximum_t=1};
		reference: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, reference.state, simulation.Reference_State.Present);
		actual: simulation.Shape_Ray_Hit;
		status: simulation.Physics_Status;
		actual, status = simulation.mesh_ray_test(&mesh, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, actual, reference);
		testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference.t);
		testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference.normal.x);
		testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference.normal.y);
		testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference.normal.z);
	}
	// inclusive f32 endpoints and live equal-hit limits need the same acceptance
	for count in 1..=2
	{
		triangles: [2]simulation.Triangle = {
			{{0, 0, 0}, {1, 0, 0}, {1, 0, 1}},
			{{0, -1e-8, 0}, {1, -1e-8, 0}, {1, -1e-8, 1}},
		};
		mesh: simulation.Mesh;
		testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], count, {1, 1, 1}, &pool), simulation.Physics_Status.Ok);
		defer simulation.mesh_dispose(&mesh, &pool);
		ray: simulation.Tree_Ray = {origin={0.75, 1, 0.25}, direction={0, -25, 0}, maximum_t=f32(1)/25 if count == 1 else 1};
		reference: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, reference.state, simulation.Reference_State.Present);
		testing.expect_value(t, reference.child_index, i32(count-1));
		actual: simulation.Shape_Ray_Hit;
		status: simulation.Physics_Status;
		actual, status = simulation.mesh_ray_test(&mesh, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, actual, reference);
		testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference.t);
		testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference.normal.x);
		testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference.normal.y);
		testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference.normal.z);
	}
	for scale in ([2]math.Vector3{{1, 1, 1}, {-2, 1, 0.5}})
	{
		for count in ([3]int{4, 8, 17})
		{
			triangles: [17]simulation.Triangle;
			for &triangle in triangles
			{
				triangle = {{-1, 0, -1}, {1, 0, -1}, {1, 0, 1}};
			}
			mesh: simulation.Mesh;
			testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], count, scale, &pool), simulation.Physics_Status.Ok);
			for recentered in 0..<2
			{
				if recentered == 1
				{
					testing.expect_value(t, simulation.mesh_recenter(&mesh, {0.25, 0.5, 0.75}), simulation.Physics_Status.Ok);
				}
				pose: simulation.Rigid_Pose = {position={3, -2, 1}, orientation=math.quaternion_from_axis_angle({0, 0, 1}, 0.3)};
				local_origin: math.Vector3 = {0.5*scale.x, 4 if scale.x > 0 else -4, -0.5*scale.z};
				if recentered == 1
				{
					local_origin = math.vector3_subtract(local_origin, {0.25, 0.5, 0.75});
				}
				ray: simulation.Tree_Ray = {origin=math.vector3_add(pose.position, math.quaternion_transform(local_origin, pose.orientation)), direction=math.quaternion_transform({0, -1 if scale.x > 0 else 1, 0}, pose.orientation), maximum_t=8};
				reference: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, pose, ray);
				testing.expect_value(t, reference.state, simulation.Reference_State.Present);
				testing.expect_value(t, reference.child_index, i32(count-1));
				for sample in 0..<64
				{
					nonaxial: simulation.Tree_Ray = {
						origin=math.vector3_add(pose.position, math.quaternion_transform({f32(sample%8)*0.5-2, 4 if scale.x > 0 else -4, f32(sample/8)*0.5-2}, pose.orientation)),
						direction=math.quaternion_transform({0.125, -1 if scale.x > 0 else 1, 0.0625}, pose.orientation), maximum_t=8,
					};
					actual: simulation.Shape_Ray_Hit;
					status: simulation.Physics_Status;
					actual, status = simulation.mesh_ray_test(&mesh, pose, nonaxial);
					testing.expect_value(t, status, simulation.Physics_Status.Ok);
					reference_bits_1: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, pose, nonaxial);
					testing.expect_value(t, actual, reference_bits_1);
					testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference_bits_1.t);
					testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference_bits_1.normal.x);
					testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference_bits_1.normal.y);
					testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference_bits_1.normal.z);
				}
				for endpoint in 0..<3
				{
					bounded: simulation.Tree_Ray = ray;
					bounded.maximum_t = reference.t if endpoint == 1 else core_math.nextafter_f32(reference.t, 0) if endpoint == 2 else 8;
					actual: simulation.Shape_Ray_Hit;
					status: simulation.Physics_Status;
					actual, status = simulation.mesh_ray_test(&mesh, pose, bounded);
					testing.expect_value(t, status, simulation.Physics_Status.Ok);
					reference_bits_2: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, pose, bounded);
					testing.expect_value(t, actual, reference_bits_2);
					testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference_bits_2.t);
					testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference_bits_2.normal.x);
					testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference_bits_2.normal.y);
					testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference_bits_2.normal.z);
				}
			}
			testing.expect_value(t, simulation.mesh_dispose(&mesh, &pool), simulation.Physics_Status.Ok);
		}
	}
	// a non-dyadic recenter must still enclose the actual rounded triangle vertices
	{
		triangle: simulation.Triangle = {{0, 0, 0}, {1, 0, 0}, {1, 0, 1}};
		mesh: simulation.Mesh;
		testing.expect_value(t, simulation.mesh_create(&mesh, &triangle, 1, {1, 1, 1}, &pool), simulation.Physics_Status.Ok);
		defer simulation.mesh_dispose(&mesh, &pool);
		testing.expect_value(t, simulation.mesh_recenter(&mesh, {1e-8, 0, 0}), simulation.Physics_Status.Ok);
		ray: simulation.Tree_Ray = {origin={1, 1, 0.25}, direction={0, -1, 0}, maximum_t=1};
		reference: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, reference.state, simulation.Reference_State.Present);
		actual: simulation.Shape_Ray_Hit;
		status: simulation.Physics_Status;
		actual, status = simulation.mesh_ray_test(&mesh, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, actual, reference);
		testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference.t);
		testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference.normal.x);
		testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference.normal.y);
		testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference.normal.z);
	}
	triangles: [300]simulation.Triangle;
	x: f32 = 1;
	for &triangle, index in triangles
	{
		triangle = {{x, -1, 1}, {x, 1, 1}, {x, 1, -1}};
		if index == 0
		{
			triangle = {{x, -1, -1}, {x, 1, -1}, {x, -1, 1}};
		}
		x *= 0.99;
	}
	mesh: simulation.Mesh;
	testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], len(triangles), {1, 1, 1}, &pool), simulation.Physics_Status.Ok);
	defer simulation.mesh_dispose(&mesh, &pool);
	testing.expect_value(t, simulation.tree_dispose(&mesh.tree), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.tree_initialize(&mesh.tree, len(triangles), &pool), simulation.Physics_Status.Ok);
	for index in 0..<len(triangles)
	{
		leaf: int;
		status: simulation.Physics_Status;
		leaf, status = simulation.tree_add_without_refinement(&mesh.tree, simulation.tree_bounds_from_local(mesh.triangle_bounds.memory[index]));
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, leaf, index);
	}
	depth: int;
	node: int = simulation.tree_leaf_node_index(mesh.tree.leaves.memory[len(triangles)-1]);
	for node >= 0
	{
		depth += 1;
		node = int(mesh.tree.metanodes.memory[node].parent);
	}
	testing.expect(t, depth > simulation.TREE_TRAVERSAL_STACK_CAPACITY);
	ray: simulation.Tree_Ray = {origin={0, -0.125, -0.125}, direction={1, 0, 0}, maximum_t=1};
	actual: simulation.Shape_Ray_Hit;
	status: simulation.Physics_Status;
	actual, status = simulation.mesh_ray_test(&mesh, simulation.rigid_pose_identity(), ray);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	reference_bits_3: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, simulation.rigid_pose_identity(), ray);
	testing.expect_value(t, actual, reference_bits_3);
	testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference_bits_3.t);
	testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference_bits_3.normal.x);
	testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference_bits_3.normal.y);
	testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference_bits_3.normal.z);
	testing.expect_value(t, actual.state, simulation.Reference_State.Present);
	testing.expect_value(t, actual.t, f32(1));
	ray.direction = {25, 0, 0};
	ray.maximum_t = f32(1)/25;
	actual, status = simulation.mesh_ray_test(&mesh, simulation.rigid_pose_identity(), ray);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	reference_bits_4: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, simulation.rigid_pose_identity(), ray);
	testing.expect_value(t, actual, reference_bits_4);
	testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference_bits_4.t);
	testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference_bits_4.normal.x);
	testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference_bits_4.normal.y);
	testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference_bits_4.normal.z);
	ray.direction = {1, 0, 0};
	ray.maximum_t = 1;
	testing.expect_value(t, simulation.mesh_recenter(&mesh, {1e-8, 0, 0}), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.tree_validate(&mesh.tree), simulation.Physics_Status.Ok);
	actual, status = simulation.mesh_ray_test(&mesh, simulation.rigid_pose_identity(), ray);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	reference_bits_5: simulation.Shape_Ray_Hit = resolution_mesh_scan(&mesh, simulation.rigid_pose_identity(), ray);
	testing.expect_value(t, actual, reference_bits_5);
	testing.expect_value(t, transmute(u32)actual.t, transmute(u32)reference_bits_5.t);
	testing.expect_value(t, transmute(u32)actual.normal.x, transmute(u32)reference_bits_5.normal.x);
	testing.expect_value(t, transmute(u32)actual.normal.y, transmute(u32)reference_bits_5.normal.y);
	testing.expect_value(t, transmute(u32)actual.normal.z, transmute(u32)reference_bits_5.normal.z);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 8, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	mesh_index: simulation.Typed_Index;
	mesh_index, status = simulation.shape_registry_add(&shapes, simulation.MESH_TYPE_ID, &mesh);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	children: [2]simulation.Compound_Child = {{local_orientation=math.quaternion_identity(), shape_index=mesh_index}, {local_orientation=math.quaternion_identity(), shape_index=mesh_index}};
	compound: simulation.Compound;
	testing.expect_value(t, simulation.compound_create(&compound, &children[0], len(children), &pool), simulation.Physics_Status.Ok);
	defer simulation.compound_dispose(&compound, &pool);
	compound_index: simulation.Typed_Index;
	compound_index, status = simulation.shape_registry_add(&shapes, simulation.COMPOUND_TYPE_ID, &compound);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	actual, status = simulation.shape_registry_ray_test(&shapes, compound_index, simulation.rigid_pose_identity(), ray);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, actual.child_index, i32(1));
	hits: [4]simulation.Ray_Query_Hit;
	collector: simulation.Ray_Query_Collector = {hits={memory=&hits[0], length=4, id=-1}, mode=.All};
	testing.expect_value(t, simulation.query_ray_shape(&shapes, {shape=compound_index, pose=simulation.rigid_pose_identity(), target_id=7}, ray, &collector, &pool), simulation.Physics_Status.Ok);
	testing.expect_value(t, collector.count, 2);
	for hit, index in hits[:collector.count]
	{
		testing.expect_value(t, hit.child_index, i32(index));
		testing.expect_value(t, hit.t, f32(1));
	}
}

Compound_Ray_Probe_Mode :: enum
{
	Mixed, Miss, Equal,
}

Compound_Ray_Probe_Observation :: struct
{
	pose: [7]u32,
	maximum_t: u32,
	child: int,
}

Compound_Ray_Probe_State :: struct
{
	observations: [34]Compound_Ray_Probe_Observation,
	count, fail_at: int,
	mode: Compound_Ray_Probe_Mode,
}

Compound_Ray_Probe :: struct
{
	sphere: simulation.Sphere,
	state: ^Compound_Ray_Probe_State,
	child: int,
}

resolution_pose_bits :: proc "contextless" (pose: simulation.Rigid_Pose) -> [7]u32
{
	return {
		transmute(u32)pose.position.x, transmute(u32)pose.position.y, transmute(u32)pose.position.z,
		transmute(u32)pose.orientation.x, transmute(u32)pose.orientation.y,
		transmute(u32)pose.orientation.z, transmute(u32)pose.orientation.w,
	};
}

resolution_compound_probe_ray :: proc "contextless" (
	shape: rawptr, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray,
	registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	_ = registry;
	probe: ^Compound_Ray_Probe = (^Compound_Ray_Probe)(shape);
	state: ^Compound_Ray_Probe_State = probe.state;
	index: int = state.count;
	state.observations[index] = {resolution_pose_bits(pose), transmute(u32)ray.maximum_t, probe.child};
	state.count += 1;
	if index == state.fail_at
	{
		return simulation.shape_ray_miss(), .Invalid_Description;
	}
	if state.mode == .Miss || (state.mode == .Mixed && probe.child%3 == 1)
	{
		return simulation.shape_ray_miss(), .Ok;
	}
	return {state=.Present, t=8 if state.mode == .Equal else 32-f32(probe.child/3)*4,
		normal={f32(probe.child+1), 2, 3}, child_index=73}, .Ok;
}

resolution_probe_composite_add :: proc(
	t: ^testing.T, registry: ^simulation.Shape_Registry, children: []simulation.Compound_Child, type_id: int,
) -> simulation.Typed_Index
{
	index: simulation.Typed_Index;
	status: simulation.Physics_Status;
	if type_id == simulation.COMPOUND_TYPE_ID
	{
		compound: simulation.Compound;
		status = simulation.compound_create(&compound, raw_data(children), len(children), registry.pool);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		if status != .Ok
		{
			return {};
		}
		index, status = simulation.shape_registry_add(registry, type_id, &compound);
		if status != .Ok
		{
			_ = simulation.compound_dispose(&compound, registry.pool);
		}
	}
	else
	{
		compound: simulation.Big_Compound;
		status = simulation.big_compound_create(&compound, raw_data(children), len(children), registry, registry.pool);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		if status != .Ok
		{
			return {};
		}
		index, status = simulation.shape_registry_add(registry, type_id, &compound);
		if status != .Ok
		{
			_ = simulation.big_compound_dispose(&compound, registry.pool);
		}
	}
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	return index;
}

@(test)
compound_and_big_compound_rays_preserve_exact_child_poses_order_limits_and_errors :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	registry: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&registry, 32, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&registry);
	registration: simulation.Shape_Type_Registration = registry.batches[simulation.SPHERE_TYPE_ID].metadata;
	registration.size, registration.alignment = size_of(Compound_Ray_Probe), align_of(Compound_Ray_Probe);
	registration.ray = resolution_compound_probe_ray;
	custom_type: i32;
	status: simulation.Physics_Status;
	custom_type, status = simulation.shape_registry_register_custom(&registry, registration);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	state: Compound_Ray_Probe_State;
	negative_zero: f32 = transmute(f32)u32(0x80000000);
	subnormal: f32 = transmute(f32)u32(1);
	orientations: [6]math.Quaternion = {
		math.quaternion_identity(), {negative_zero, 0, negative_zero, 1}, {0.5, -0.5, 0.5, 0.5},
		{0.5, 0.5, 0.5, 0.500002}, {subnormal, -subnormal, 0, 1}, {0.4, 0.6, 0, 0.692820323},
	};
	positions: [6]math.Vector3 = {
		{}, {negative_zero, 0, negative_zero}, {1.25, -2.5, 3.75},
		{1048576, 0.03125, -1048576}, {subnormal, -subnormal, transmute(f32)u32(0x007fffff)},
		{16777216, -16777216, 1048576},
	};
	children: [17]simulation.Compound_Child;
	for &child, index in children
	{
		probe: Compound_Ray_Probe = {sphere={0.5}, state=&state, child=index};
		child.shape_index, status = simulation.shape_registry_add(&registry, int(custom_type), &probe);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		child.local_orientation = orientations[index%len(orientations)];
		child.local_position = positions[index%len(positions)];
	}
	for child_count in ([3]int{1, 8, 17})
	{
		for inner_type in ([2]int{simulation.COMPOUND_TYPE_ID, simulation.BIG_COMPOUND_TYPE_ID})
		{
			inner: simulation.Typed_Index = resolution_probe_composite_add(t, &registry, children[:child_count], inner_type);
			outer_children: [2]simulation.Compound_Child = {
				{local_orientation=orientations[2], local_position=positions[2], shape_index=inner},
				{local_orientation=orientations[4], local_position=positions[4], shape_index=inner},
			};
			outer_type: int = simulation.BIG_COMPOUND_TYPE_ID if inner_type == simulation.COMPOUND_TYPE_ID else simulation.COMPOUND_TYPE_ID;
			outer: simulation.Typed_Index = resolution_probe_composite_add(t, &registry, outer_children[:], outer_type);
			for target, route in ([2]simulation.Typed_Index{inner, outer})
			{
				groups: int = 1 if route == 0 else 2;
				for orientation, pose_index in orientations
				{
					parent: simulation.Rigid_Pose = {orientation=orientation, position=positions[pose_index]};
					testing.expect_value(t, simulation.constraint_unit_quaternion(orientation), simulation.Reference_State.Present);
					for mode in ([3]Compound_Ray_Probe_Mode{.Mixed, .Miss, .Equal})
					{
						for fail_at in ([4]int{-1, 0, groups*child_count/2, groups*child_count-1})
						{
							state = {mode=mode, fail_at=fail_at};
							ray: simulation.Tree_Ray = {origin={2, 3, 4}, direction={0, -1, 0}, maximum_t=64};
							actual: simulation.Shape_Ray_Hit;
							actual, status = simulation.shape_registry_ray_test(&registry, target, parent, ray);
							expected: simulation.Shape_Ray_Hit = simulation.shape_ray_miss();
							maximum_t: f32 = ray.maximum_t;
							expected_calls: int;
							for group in 0..<groups
							{
								group_pose: simulation.Rigid_Pose = parent;
								if route == 1
								{
									child: simulation.Compound_Child = outer_children[group];
									group_pose = simulation.rigid_pose_concatenate({orientation=child.local_orientation, position=child.local_position}, parent);
								}
								for child, index in children[:child_count]
								{
									if fail_at >= 0 && expected_calls > fail_at
									{
										break;
									}
									pose: simulation.Rigid_Pose = simulation.rigid_pose_concatenate({orientation=child.local_orientation, position=child.local_position}, group_pose);
									observation: Compound_Ray_Probe_Observation = state.observations[expected_calls];
									testing.expect_value(t, observation.pose, resolution_pose_bits(pose));
									testing.expect_value(t, observation.maximum_t, transmute(u32)maximum_t);
									testing.expect_value(t, observation.child, index);
									expected_calls += 1;
									if mode != .Miss && (mode != .Mixed || index%3 != 1)
									{
										maximum_t = 8 if mode == .Equal else 32-f32(index/3)*4;
										expected = {state=.Present, t=maximum_t, normal={f32(index+1), 2, 3}, child_index=i32(index) if route == 0 else i32(group)};
									}
								}
							}
							testing.expect_value(t, state.count, expected_calls);
							if fail_at >= 0
							{
								testing.expect_value(t, status, simulation.Physics_Status.Invalid_Description);
								testing.expect_value(t, actual, simulation.shape_ray_miss());
							}
							else
							{
								testing.expect_value(t, status, simulation.Physics_Status.Ok);
								testing.expect_value(t, actual, expected);
							}
						}
					}
				}
			}
		}
	}
	triangle: simulation.Triangle = {{-1048576, 0, 0}, {0, 0, 0}, {0, 0, 1}};
	triangle_index: simulation.Typed_Index;
	triangle_index, status = simulation.shape_registry_add(&registry, simulation.TRIANGLE_TYPE_ID, &triangle);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	triangle_children: [2]simulation.Compound_Child;
	for &child in triangle_children
	{
		child = {local_orientation=math.quaternion_identity(), shape_index=triangle_index};
	}
	for type_id in ([2]int{simulation.COMPOUND_TYPE_ID, simulation.BIG_COMPOUND_TYPE_ID})
	{
		for count in 1..=2
		{
			index: simulation.Typed_Index = resolution_probe_composite_add(t, &registry, triangle_children[:count], type_id);
			hit: simulation.Shape_Ray_Hit;
			hit, status = simulation.shape_registry_ray_test(&registry, index, simulation.rigid_pose_identity(),
				{origin={0.03125, 1, 0.25}, direction={0, -1, 0}, maximum_t=1});
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			testing.expect_value(t, hit.state, simulation.Reference_State.Present);
			testing.expect_value(t, hit.t, f32(1));
			testing.expect_value(t, hit.normal, math.Vector3{0, 1, 0});
			testing.expect_value(t, hit.child_index, i32(count-1));
		}
	}
}

hull_plane_scalar_reference :: proc "contextless" (
	hull: ^simulation.Convex_Hull, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray,
) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	if simulation.shape_ray_valid(ray) != .Ok || simulation.convex_hull_validate(hull) != .Ok
	{
		return simulation.shape_ray_miss(), .Invalid_Argument;
	}
	inverse: math.Quaternion = math.quaternion_conjugate(pose.orientation);
	origin: math.Vector3 = math.quaternion_transform(math.vector3_subtract(ray.origin, pose.position), inverse);
	direction: math.Vector3 = math.quaternion_transform(ray.direction, inverse);
	entry: f32 = -f32(core_math.F32_MAX);
	exit: f32 = f32(core_math.F32_MAX);
	normal: math.Vector3;
	for index in 0 ..< int(hull.face_start_indices.length)
	{
		plane_normal: math.Vector3;
		offset: f32;
		plane_normal, offset = simulation.convex_hull_get_face_plane(hull, index);
		numerator: f32 = offset-((plane_normal.x*origin.x+plane_normal.y*origin.y)+plane_normal.z*origin.z);
		denominator: f32 = (plane_normal.x*direction.x+plane_normal.y*direction.y)+plane_normal.z*direction.z;
		if abs(denominator) <= 1e-14
		{
			if numerator < 0
			{
				return simulation.shape_ray_miss(), .Ok;
			}
			continue;
		}
		parameter: f32 = numerator/denominator;
		if denominator > 0
		{
			exit = min(exit, parameter);
		}
		else if parameter > entry
		{
			entry = parameter;
			normal = plane_normal;
		}
	}
	if exit < 0 || entry > exit
	{
		return simulation.shape_ray_miss(), .Ok;
	}
	parameter: f32 = max(f32(0), entry);
	if parameter < 0 || parameter > ray.maximum_t
	{
		return simulation.shape_ray_miss(), .Ok;
	}
	return {t=parameter, normal=math.quaternion_transform(normal, pose.orientation), child_index=0, state=.Present}, .Ok;
}

hull_plane_expect_exact :: proc(t: ^testing.T, hull: ^simulation.Convex_Hull, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray)
{
	actual, expected: simulation.Shape_Ray_Hit;
	actual_status, expected_status: simulation.Physics_Status;
	actual, actual_status = simulation.convex_hull_ray_test(hull, pose, ray);
	expected, expected_status = hull_plane_scalar_reference(hull, pose, ray);
	testing.expect_value(t, actual_status, expected_status);
	testing.expect_value(t, actual.state, expected.state);
	testing.expect_value(t, actual.child_index, expected.child_index);
	testing.expect_value(t, transmute(u32)actual.t, transmute(u32)expected.t);
	testing.expect_value(t, transmute([3]u32)actual.normal, transmute([3]u32)expected.normal);
}

hull_plane_test_prism :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool, sides: int) -> simulation.Convex_Hull
{
	points: [20]math.Vector3;
	starts: [12]i32;
	indices: [60]i32;
	for index in 0 ..< sides
	{
		angle: f32 = f32(2*core_math.PI)*f32(index)/f32(sides);
		points[index] = {core_math.cos(angle), -1, core_math.sin(angle)};
		points[sides+index] = {points[index].x, 1, points[index].z};
		indices[index] = i32(index);
		indices[sides+index] = i32(2*sides-1-index);
	}
	starts[0], starts[1] = 0, i32(sides);
	for index in 0 ..< sides
	{
		start: int = 2*sides+4*index;
		next: int = (index+1)%sides;
		starts[index+2] = i32(start);
		indices[start], indices[start+1], indices[start+2], indices[start+3] = i32(index), i32(sides+index), i32(sides+next), i32(next);
	}
	hull: simulation.Convex_Hull;
	testing.expect_value(t, simulation.convex_hull_create(&hull, &points[0], 2*sides, &starts[0], sides+2, &indices[0], 6*sides, pool), simulation.Physics_Status.Ok);
	return hull;
}

@(test)
hull_plane_bundles_preserve_scalar_boundaries_and_face_ties :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	poses: [3]simulation.Rigid_Pose = {simulation.rigid_pose_identity(), {position={3, -1.25, 2.5}, orientation=math.quaternion_from_axis_angle({0.36, 0.48, 0.8}, 0.37)}, {position={-4, 2, 1}, orientation={0, 0, 0, 1.00001}}};
	negative_zero: f32 = transmute(f32)u32(0x80000000);
	rays: [11]simulation.Tree_Ray = {
		{origin={0, 3, 0}, direction={0, -1, 0}, maximum_t=8},
		{origin={0, 0, 0}, direction={1, 0, 0}, maximum_t=8},
		{origin={4, 0, 0}, direction={-1, 0, 0}, maximum_t=8},
		{origin={4, 3, 0}, direction={0, -1, 0}, maximum_t=8},
		{origin={0, 1, 0}, direction={1, negative_zero, 0}, maximum_t=8},
		{origin={0, 2, 0}, direction={1, 0, 0}, maximum_t=8},
		{origin={-1, 3, 0.5}, direction={0.31, -1, 0.21}, maximum_t=8},
		{origin={0, 3, 0}, direction={0, -1, 0}, maximum_t=2},
		{origin={0, 3, 0}, direction={negative_zero, -1, 0}, maximum_t=core_math.nextafter_f32(2, 0)},
		{origin={0, 3, 0}, direction={0, -1, 0}, maximum_t=core_math.nextafter_f32(2, core_math.F32_MAX)},
		{origin={0, 3, 0}, direction={0, -1, 0}, maximum_t=-1},
	};
	for sides in 3 ..< 11
	{
		hull: simulation.Convex_Hull = hull_plane_test_prism(t, &pool, sides);
		for pose in poses
		{
			for local in rays
			{
				ray: simulation.Tree_Ray = local;
				ray.origin = math.vector3_add(pose.position, math.quaternion_transform(local.origin, pose.orientation));
				ray.direction = math.quaternion_transform(local.direction, pose.orientation);
				hull_plane_expect_exact(t, &hull, pose, ray);
			}
		}
		testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
	}
	// triangulated cube faces place equal entry planes in different bundles
	for permutation in 0 ..< 2
	{
		points: [8]math.Vector3;
		quad_starts: [6]i32;
		quads: [24]i32;
		points, quad_starts, quads = cube_hull_data();
		starts: [12]i32;
		indices: [36]i32;
		order: [6]int = {0, 1, 2, 3, 4, 5};
		if permutation == 1
		{
			order = {4, 0, 1, 3, 2, 5};
		}
		for quad, index in order
		{
			base: int = int(quad_starts[quad]);
			starts[2*index], starts[2*index+1] = i32(6*index), i32(6*index+3);
			indices[6*index], indices[6*index+1], indices[6*index+2] = quads[base], quads[base+1], quads[base+2];
			indices[6*index+3], indices[6*index+4], indices[6*index+5] = quads[base], quads[base+2], quads[base+3];
		}
		hull: simulation.Convex_Hull;
		testing.expect_value(t, simulation.convex_hull_create(&hull, &points[0], len(points), &starts[0], len(starts), &indices[0], len(indices), &pool), simulation.Physics_Status.Ok);
		ray: simulation.Tree_Ray = {origin={-2, -2, 0}, direction={1, 1, 0}, maximum_t=1};
		hull_plane_expect_exact(t, &hull, simulation.rigid_pose_identity(), ray);
		hit: simulation.Shape_Ray_Hit;
		status: simulation.Physics_Status;
		hit, status = simulation.convex_hull_ray_test(&hull, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, hit.state, simulation.Reference_State.Present);
		testing.expect_value(t, hit.t, f32(1));
		testing.expect_value(t, hit.normal, math.Vector3{-1, 0, 0} if permutation == 0 else math.Vector3{0, -1, 0});
		ray.maximum_t = core_math.nextafter_f32(1, 0);
		hull_plane_expect_exact(t, &hull, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
	}
	// the dominant X direction keeps the ray valid around the Y parallel threshold
	points: [8]math.Vector3;
	starts: [6]i32;
	indices: [24]i32;
	points, starts, indices = cube_hull_data();
	for &point in points
	{
		point.x *= 268435456;
	}
	hull: simulation.Convex_Hull;
	testing.expect_value(t, simulation.convex_hull_create(&hull, &points[0], len(points), &starts[0], len(starts), &indices[0], len(indices), &pool), simulation.Physics_Status.Ok);
	for epsilon, index in ([3]f32{core_math.nextafter_f32(1e-14, 0), 1e-14, core_math.nextafter_f32(1e-14, core_math.F32_MAX)})
	{
		ray: simulation.Tree_Ray = {origin={0, core_math.nextafter_f32(1, core_math.F32_MAX), 0}, direction={1, -epsilon, 0}, maximum_t=1e8};
		hull_plane_expect_exact(t, &hull, simulation.rigid_pose_identity(), ray);
		hit: simulation.Shape_Ray_Hit;
		status: simulation.Physics_Status;
		hit, status = simulation.convex_hull_ray_test(&hull, simulation.rigid_pose_identity(), ray);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, hit.state, simulation.Reference_State.Present if index == 2 else simulation.Reference_State.Missing);
	}
	testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
}
