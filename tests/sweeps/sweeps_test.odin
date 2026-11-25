package sweeps_tests

import math "entasis:math"
import memory "entasis:memory"

import core_math "core:math"
import "core:math/linalg"
import "core:testing"
import simulation "entasis:internal/simulation"

Custom_Sweep_Shape :: struct
{
	radius: f32,
}

prepare_pool :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool)
{
	testing.expect_value(t, memory.buffer_pool_initialize(pool, 128), memory.Memory_Status.Ok);
	for power in 0 ..= 20
	{
		testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(pool, 131072, power), memory.Memory_Status.Ok);
	}
}

custom_sweep_shape_bounds :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	_ = orientation;
	_ = registry;
	radius := (^Custom_Sweep_Shape)(shape).radius;
	if radius <= 0
	{
		return {}, .Invalid_Description;
	}
	extent := math.Vector3{radius, radius, radius};
	return {min=math.vector3_negate(extent), max=extent, maximum_radius=radius}, .Ok;
}

custom_sweep_shape_inertia :: proc "contextless" (
	shape: rawptr, registry: ^simulation.Shape_Registry, mass: f32,
) -> (simulation.Body_Inertia, simulation.Physics_Status)
{
	_ = registry;
	return simulation.sphere_inertia({(^Custom_Sweep_Shape)(shape).radius}, mass);
}

custom_sweep_shape_ray :: proc "contextless" (
	shape: rawptr, pose: simulation.Rigid_Pose, ray: simulation.Tree_Ray,
	registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Ray_Hit, simulation.Physics_Status)
{
	_ = registry;
	return simulation.sphere_ray_test({(^Custom_Sweep_Shape)(shape).radius}, pose, ray);
}

custom_sweep_shape_support :: proc "contextless" (
	shape: rawptr, direction: math.Vector3, registry: ^simulation.Shape_Registry,
) -> (math.Vector3, simulation.Physics_Status)
{
	_ = registry;
	return simulation.sphere_support({(^Custom_Sweep_Shape)(shape).radius}, direction);
}

custom_sweep :: proc "contextless" (
	shape_a, shape_b: rawptr, type_a, type_b: int,
	pose_a, pose_b: simulation.Rigid_Pose, velocity_a, velocity_b: simulation.Body_Velocity,
	maximum_t, minimum_progression, convergence_threshold: f32,
	maximum_iteration_count: int,
	shapes: ^simulation.Shape_Registry, collision_tasks: ^simulation.Collision_Task_Registry,
	filter: simulation.Collision_Child_Filter_Proc, user_context: rawptr,
) -> (simulation.Sweep_Result, simulation.Physics_Status)
{
	_ = shape_a;
	_ = shape_b;
	_ = type_a;
	_ = type_b;
	_ = pose_a;
	_ = pose_b;
	_ = velocity_a;
	_ = velocity_b;
	_ = maximum_t;
	_ = minimum_progression;
	_ = convergence_threshold;
	_ = maximum_iteration_count;
	_ = shapes;
	_ = collision_tasks;
	_ = filter;
	_ = user_context;
	return {state=.Hit, t0=0.24, t1=0.25, normal={0, 1, 0}}, .Ok;
}

custom_child_sweep :: proc "contextless" (
	shape_a, shape_b: rawptr, type_a, type_b: int,
	parent_pose_a, parent_pose_b: simulation.Rigid_Pose,
	local_pose_a, local_pose_b: simulation.Rigid_Pose,
	velocity_a, velocity_b: simulation.Body_Velocity,
	maximum_t, minimum_progression, convergence_threshold: f32,
	maximum_iteration_count: int,
	shapes: ^simulation.Shape_Registry,
	collision_tasks: ^simulation.Collision_Task_Registry,
) -> (simulation.Sweep_Result, simulation.Physics_Status)
{
	expected_parent_a := simulation.rigid_pose_identity();
	expected_parent_b := simulation.rigid_pose_identity();
	expected_parent_b.position = {1, 0, 0};
	expected_local_a := simulation.rigid_pose_identity();
	expected_local_b := simulation.rigid_pose_identity();
	expected_local_b.position = local_pose_b.position;
	expected_velocity_a := simulation.Body_Velocity{linear={1, 2, 3}, angular={4, 5, 6}};
	expected_velocity_b := simulation.Body_Velocity{linear={-1, -2, -3}, angular={0, 2, 0}};
	if shape_a == nil || shape_b == nil || type_a != simulation.SPHERE_TYPE_ID ||
		type_b < simulation.BUILT_IN_SHAPE_TYPE_COUNT ||
		parent_pose_a.position != expected_parent_a.position ||
		parent_pose_a.orientation != expected_parent_a.orientation ||
		parent_pose_b.position != expected_parent_b.position ||
		parent_pose_b.orientation != expected_parent_b.orientation ||
		local_pose_a.position != expected_local_a.position ||
		local_pose_a.orientation != expected_local_a.orientation ||
		local_pose_b.position != expected_local_b.position ||
		local_pose_b.orientation != expected_local_b.orientation ||
		(local_pose_b.position.x != 2 && local_pose_b.position.x != 4) ||
		local_pose_b.position.y != 0 || local_pose_b.position.z != 0 ||
		velocity_a.linear != expected_velocity_a.linear ||
		velocity_a.angular != expected_velocity_a.angular ||
		velocity_b.linear != expected_velocity_b.linear ||
		velocity_b.angular != expected_velocity_b.angular ||
		maximum_t <= 0 || minimum_progression != 1e-5 ||
		convergence_threshold != 1e-5 || maximum_iteration_count != 32 ||
		shapes == nil || collision_tasks == nil
	{
		return {}, .Invalid_Description;
	}
	hit_t := f32(0.4);
	if local_pose_b.position.x == 4
	{
		hit_t = 0.2;
	}
	return {
		state=.Hit, t0=hit_t-0.01, t1=hit_t, normal={0, 1, 0},
		child_a=-1, child_b=-1,
	}, .Ok;
}

Sweep_Filter_Count :: struct
{
	count:          int,
	expected_a:     i32,
	expected_b:     i32,
	mismatch_count: int,
}

Custom_Child_Filter_Context :: struct
{
	compound_side: simulation.Reference_State,
	count:         int,
	seen_mask:     u32,
	mismatch_count: int,
}

custom_child_filter :: proc "contextless" (
	user_context: rawptr, pair_id, child_a, child_b: i32,
) -> simulation.Collision_Testing_State
{
	_ = pair_id;
	filter := (^Custom_Child_Filter_Context)(user_context);
	if filter == nil
	{
		return .Reject;
	}
	filter.count += 1;
	compound_child := child_b;
	if filter.compound_side == .Present
	{
		compound_child = child_a;
		if child_b != 0
		{
			filter.mismatch_count += 1;
		}
	}
	else if child_a != 0
	{
		filter.mismatch_count += 1;
	}
	if compound_child < 0 || compound_child >= 2
	{
		filter.mismatch_count += 1;
		return .Reject;
	}
	filter.seen_mask |= u32(1) << u32(compound_child);
	return .Allow;
}

count_sweep_child_filter :: proc "contextless" (
	user_context: rawptr, pair_id, child_a, child_b: i32,
) -> simulation.Collision_Testing_State
{
	_ = pair_id;
	ctx := (^Sweep_Filter_Count)(user_context);
	ctx.count += 1;
	if child_a != ctx.expected_a || child_b != ctx.expected_b
	{
		ctx.mismatch_count += 1;
	}
	return .Allow;
}

@(test)
sweep_registry_is_dense_complete_and_accepts_caller_tasks :: proc(t: ^testing.T)
{
	registry: simulation.Sweep_Task_Registry;
	testing.expect_value(t, simulation.sweep_task_registry_initialize(&registry), simulation.Physics_Status.Ok);
	testing.expect_value(t, registry.task_count, simulation.BUILT_IN_SWEEP_TASK_COUNT);
	for type_a in 0 ..< simulation.BUILT_IN_SHAPE_TYPE_COUNT
	{
		for type_b in type_a ..< simulation.BUILT_IN_SHAPE_TYPE_COUNT
		{
			_, _, status := simulation.sweep_task_registry_lookup(&registry, type_a, type_b);
			if type_a == simulation.MESH_TYPE_ID && type_b == simulation.MESH_TYPE_ID
			{
				testing.expect_value(t, status, simulation.Physics_Status.Not_Found);
			}
			else
			{
				testing.expect_value(t, status, simulation.Physics_Status.Ok);
				task, _, _ := simulation.sweep_task_registry_lookup(&registry, type_a, type_b);
				if type_b <= simulation.CONVEX_HULL_TYPE_ID
				{
					testing.expect(t, task.test == simulation.sweep_task_test_convex_distance);
				}
				else if type_b == simulation.MESH_TYPE_ID
				{
					if type_a <= simulation.CONVEX_HULL_TYPE_ID
					{
						testing.expect(t, task.test == simulation.sweep_task_test_convex_homogeneous_compound_distance);
					}
					else
					{
						testing.expect(t, task.test == simulation.sweep_task_test_compound_homogeneous_compound_distance);
					}
				}
				else if type_a <= simulation.CONVEX_HULL_TYPE_ID
				{
					testing.expect(t, task.test == simulation.sweep_task_test_convex_compound_distance);
				}
				else
				{
					testing.expect(t, task.test == simulation.sweep_task_test_compound_pair_distance);
				}
			}
		}
	}
	custom_type := simulation.BUILT_IN_SHAPE_TYPE_COUNT;
	_, missing_child_status := simulation.sweep_task_registry_register(
		&registry, custom_type, custom_type, custom_sweep, nil,
	);
	testing.expect_value(t, missing_child_status, simulation.Physics_Status.Invalid_Argument);
	custom_id, custom_status := simulation.sweep_task_registry_register(
		&registry, custom_type, custom_type, custom_sweep, custom_child_sweep,
	);
	testing.expect_value(t, custom_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, custom_id, i32(simulation.BUILT_IN_SWEEP_TASK_COUNT));
	task, _, lookup_status := simulation.sweep_task_registry_lookup(&registry, custom_type, custom_type);
	testing.expect_value(t, lookup_status, simulation.Physics_Status.Ok);
	custom_shape := simulation.Sphere{1};
	result, run_status := task.test(
		&custom_shape, &custom_shape, custom_type, custom_type,
		simulation.rigid_pose_identity(), simulation.rigid_pose_identity(), {}, {},
		1, 1e-4, 1e-4, 32, nil, nil, nil, nil,
	);
	testing.expect_value(t, run_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, result.state, simulation.Sweep_Hit_State.Hit);
	testing.expect_value(t, result.t1, f32(0.25));
}

@(test)
linear_sphere_sweep_reports_source_time_bracket_normal_and_initial_overlap :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 4, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	sphere := simulation.Sphere{1};
	sphere_a, status_a := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	sphere_b, status_b := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, status_a, simulation.Physics_Status.Ok);
	testing.expect_value(t, status_b, simulation.Physics_Status.Ok);
	collisions: simulation.Collision_Task_Registry;
	sweeps: simulation.Sweep_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&collisions), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.sweep_task_registry_initialize(&sweeps), simulation.Physics_Status.Ok);
	pose_a := simulation.rigid_pose_identity();
	pose_b := simulation.rigid_pose_identity();
	pose_b.position = {5, 0, 0};
	velocity_b := simulation.Body_Velocity{linear={-1, 0, 0}};
	result, status := simulation.sweep_task_registry_test(
		&sweeps, sphere_a, sphere_b, pose_a, pose_b, {}, velocity_b,
		10, 1e-5, 1e-5, 64, &shapes, &collisions,
	);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, result.state, simulation.Sweep_Hit_State.Hit);
	testing.expect(t, abs(result.t1 - 3) < 2e-4);
	testing.expect(t, result.t0 <= result.t1);
	testing.expect(t, math.vector3_dot(result.normal, math.Vector3{-1, 0, 0}) > 0.999);

	overlap_pose := pose_b;
	overlap_pose.position = {1, 0, 0};
	overlap, overlap_status := simulation.sweep_task_registry_test(
		&sweeps, sphere_a, sphere_b, pose_a, overlap_pose, {}, {},
		10, 1e-5, 1e-5, 64, &shapes, &collisions,
	);
	testing.expect_value(t, overlap_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, overlap.state, simulation.Sweep_Hit_State.Hit);
	testing.expect_value(t, overlap.t1, f32(0));
}

@(test)
axial_sphere_box_sweep_is_exact_for_faces_edges_motion_and_flipped_order :: proc(t: ^testing.T)
{
	sphere := simulation.Sphere{0.5};
	box := simulation.Box{0.5, 0.5, 0.5};
	sphere_pose := simulation.rigid_pose_identity();
	box_pose := simulation.rigid_pose_identity();
	sphere_pose.position = {-5, 0, 0};

	face, face_handled := simulation.sweep_sphere_box_axial_linear(
		sphere, box, sphere_pose, box_pose, {linear={1, 0, 0}}, {}, 10,
	);
	testing.expect(t, face_handled);
	testing.expect_value(t, face.state, simulation.Sweep_Hit_State.Hit);
	testing.expect(t, abs(face.t1 - 4) < 1e-6);
	testing.expect(t, math.vector3_dot(face.normal, math.Vector3{-1, 0, 0}) > 0.99999);

	edge_pose := sphere_pose;
	edge_pose.position.y = 0.75;
	edge, edge_handled := simulation.sweep_sphere_box_axial_linear(
		sphere, box, edge_pose, box_pose, {linear={1, 0, 0}}, {}, 10,
	);
	testing.expect(t, edge_handled);
	testing.expect_value(t, edge.state, simulation.Sweep_Hit_State.Hit);
	expected_edge_t := f32(4.5) - f32(0.4330127018922193);
	testing.expect(t, abs(edge.t1 - expected_edge_t) < 1e-6);

	miss_pose := sphere_pose;
	miss_pose.position.y = 1.01;
	miss, miss_handled := simulation.sweep_sphere_box_axial_linear(
		sphere, box, miss_pose, box_pose, {linear={1, 0, 0}}, {}, 10,
	);
	testing.expect(t, miss_handled);
	testing.expect_value(t, miss.state, simulation.Sweep_Hit_State.Miss);

	_, diagonal_handled := simulation.sweep_sphere_box_axial_linear(
		sphere, box, sphere_pose, box_pose, {linear={1, 1, 0}}, {}, 10,
	);
	testing.expect(t, !diagonal_handled);

	overlap_pose := sphere_pose;
	overlap_pose.position = {0, 0, 0};
	overlap, overlap_handled := simulation.sweep_sphere_box_axial_linear(
		sphere, box, overlap_pose, box_pose, {}, {}, 10,
	);
	testing.expect(t, overlap_handled);
	testing.expect_value(t, overlap.state, simulation.Sweep_Hit_State.Hit);
	testing.expect_value(t, overlap.t1, f32(0));

	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 4, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	box_index, box_status := simulation.shape_registry_add(&shapes, simulation.BOX_TYPE_ID, &box);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, box_status, simulation.Physics_Status.Ok);
	collisions: simulation.Collision_Task_Registry;
	sweeps: simulation.Sweep_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&collisions), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.sweep_task_registry_initialize(&sweeps), simulation.Physics_Status.Ok);
	forward, forward_status := simulation.sweep_task_registry_test(
		&sweeps, sphere_index, box_index, sphere_pose, box_pose, {linear={1, 0, 0}}, {},
		10, 1e-5, 1e-5, 64, &shapes, &collisions,
	);
	reverse, reverse_status := simulation.sweep_task_registry_test(
		&sweeps, box_index, sphere_index, box_pose, sphere_pose, {}, {linear={1, 0, 0}},
		10, 1e-5, 1e-5, 64, &shapes, &collisions,
	);
	testing.expect_value(t, forward_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, reverse_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, forward.state, simulation.Sweep_Hit_State.Hit);
	testing.expect_value(t, reverse.state, simulation.Sweep_Hit_State.Hit);
	testing.expect(t, abs(forward.t1 - 4) < 1e-6);
	testing.expect(t, abs(reverse.t1 - forward.t1) < 1e-6);
	testing.expect(t, math.vector3_dot(forward.normal, reverse.normal) < -0.99999);
}

@(test)
axial_sphere_box_specialization_matches_generic_convex_reference_grid :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 8, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	collisions: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&collisions), simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{0.6};
	box := simulation.Box{0.75, 0.5, 1.0};
	box_pose := simulation.rigid_pose_identity();
	box_pose.position = {1.25, -0.75, 0.5};
	transverse_values := [7]f32{-1.2, -0.8, -0.4, 0, 0.4, 0.8, 1.2};
	direction_signs := [2]f32{-1, 1};
	for axis in 0 ..< 3
	{
		for direction_sign in direction_signs
		{
			for transverse_a in transverse_values
			{
				for transverse_b in transverse_values
				{
					local_start := math.Vector3{};
					local_velocity := math.Vector3{};
					if axis == 0
					{
						local_start = {-direction_sign * 4, transverse_a, transverse_b};
						local_velocity.x = direction_sign;
					}
					else if axis == 1
					{
						local_start = {transverse_a, -direction_sign * 4, transverse_b};
						local_velocity.y = direction_sign;
					}
					else
					{
						local_start = {transverse_a, transverse_b, -direction_sign * 4};
						local_velocity.z = direction_sign;
					}
					sphere_pose := simulation.rigid_pose_identity();
					sphere_pose.position = math.vector3_add(box_pose.position, local_start);
					velocity := simulation.Body_Velocity{linear=local_velocity};
					fast, handled := simulation.sweep_sphere_box_axial_linear(
						sphere, box, sphere_pose, box_pose, velocity, {}, 10,
					);
					testing.expect(t, handled);
					reference, reference_status := simulation.sweep_task_test_convex_distance(
						&sphere, &box, simulation.SPHERE_TYPE_ID, simulation.BOX_TYPE_ID,
						sphere_pose, box_pose, velocity, {}, 10, 1e-5, 1e-5, 64,
						&shapes, &collisions, nil, nil,
					);
					testing.expect_value(t, reference_status, simulation.Physics_Status.Ok);
					testing.expect_value(t, fast.state, reference.state);
					if fast.state == .Hit
					{
						testing.expect(t, abs(fast.t1 - reference.t1) < 3e-3);
					}
				}
			}
		}
	}
}

@(test)
separating_motion_and_iteration_boundaries_return_explicit_misses_or_rejections :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 4, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	sphere := simulation.Sphere{1};
	a, _ := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	b, _ := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	collisions: simulation.Collision_Task_Registry;
	sweeps: simulation.Sweep_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&collisions), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.sweep_task_registry_initialize(&sweeps), simulation.Physics_Status.Ok);
	pose_a := simulation.rigid_pose_identity();
	pose_b := simulation.rigid_pose_identity();
	pose_b.position = {5, 0, 0};
	miss, miss_status := simulation.sweep_task_registry_test(
		&sweeps, a, b, pose_a, pose_b, {}, {linear={1, 0, 0}},
		10, 1e-5, 1e-5, 64, &shapes, &collisions,
	);
	testing.expect_value(t, miss_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, miss.state, simulation.Sweep_Hit_State.Miss);
	_, invalid_status := simulation.sweep_task_registry_test(
		&sweeps, a, b, pose_a, pose_b, {}, {}, 10, 0, 1e-5, 64, &shapes, &collisions,
	);
	testing.expect_value(t, invalid_status, simulation.Physics_Status.Invalid_Argument);
}

@(test)
specialized_sphere_and_capsule_distance_families_report_source_core_distances :: proc(t: ^testing.T)
{
	identity := simulation.rigid_pose_identity();
	pose_b := identity;
	pose_b.position = {5, 0, 0};
	sphere := simulation.Sphere{1};
	box := simulation.Box{1, 1, 1};
	triangle := simulation.Triangle{{0, -2, -2}, {0, 2, -2}, {0, 0, 2}};
	cylinder := simulation.Cylinder{1, 1};
	capsule := simulation.Capsule{0.5, 1};
	sphere_box := simulation.sweep_sphere_box_distance(sphere, box, identity, pose_b);
	sphere_triangle := simulation.sweep_sphere_triangle_distance(sphere, triangle, identity, pose_b);
	sphere_cylinder := simulation.sweep_sphere_cylinder_distance(sphere, cylinder, identity, pose_b);
	capsule_pair := simulation.sweep_capsule_pair_distance(capsule, capsule, identity, pose_b);
	capsule_box := simulation.sweep_capsule_box_distance(capsule, box, identity, pose_b);
	capsule_cylinder := simulation.sweep_capsule_cylinder_distance(capsule, cylinder, identity, pose_b);
	testing.expect(t, abs(sphere_box.distance-3) < 1e-5);
	testing.expect(t, abs(sphere_triangle.distance-4) < 1e-5);
	testing.expect(t, abs(sphere_cylinder.distance-3) < 1e-5);
	testing.expect(t, abs(capsule_pair.distance-4) < 1e-5);
	testing.expect(t, abs(capsule_box.distance-3.5) < 1e-4);
	testing.expect(t, abs(capsule_cylinder.distance-3.5) < 1e-4);
	results := [6]simulation.Sweep_Distance_Result{
		sphere_box, sphere_triangle, sphere_cylinder, capsule_pair, capsule_box, capsule_cylinder,
	};
	for result in results
	{
		testing.expect_value(t, result.intersected, simulation.Reference_State.Missing);
		testing.expect(t, math.vector3_dot(result.normal, math.Vector3{-1, 0, 0}) > 0.999);
	}
}

@(test)
complete_convex_sweep_matrix_executes_repeatably_in_both_orders :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 8, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	collisions: simulation.Collision_Task_Registry;
	sweeps: simulation.Sweep_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&collisions), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.sweep_task_registry_initialize(&sweeps), simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{1};
	capsule := simulation.Capsule{0.75, 1};
	box := simulation.Box{1, 1, 1};
	triangle := simulation.Triangle{{-2, 0, -2}, {0, 0, 2}, {2, 0, -2}};
	cylinder := simulation.Cylinder{1, 1};
	points := [8]math.Vector3{
		{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
		{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1},
	};
	face_starts := [6]i32{0, 4, 8, 12, 16, 20};
	face_indices := [24]i32{0, 3, 2, 1, 4, 5, 6, 7, 0, 4, 7, 3, 1, 2, 6, 5, 0, 1, 5, 4, 3, 7, 6, 2};
	hull: simulation.Convex_Hull;
	testing.expect_value(t, simulation.convex_hull_create(
		&hull, &points[0], len(points), &face_starts[0], len(face_starts), &face_indices[0], len(face_indices), &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.convex_hull_dispose(&hull, &pool);
	indices: [6]simulation.Typed_Index;
	indices[0], _ = simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	indices[1], _ = simulation.shape_registry_add(&shapes, simulation.CAPSULE_TYPE_ID, &capsule);
	indices[2], _ = simulation.shape_registry_add(&shapes, simulation.BOX_TYPE_ID, &box);
	indices[3], _ = simulation.shape_registry_add(&shapes, simulation.TRIANGLE_TYPE_ID, &triangle);
	indices[4], _ = simulation.shape_registry_add(&shapes, simulation.CYLINDER_TYPE_ID, &cylinder);
	indices[5], _ = simulation.shape_registry_add(&shapes, simulation.CONVEX_HULL_TYPE_ID, &hull);
	pose_a := simulation.rigid_pose_identity();
	pose_b := simulation.rigid_pose_identity();
	pose_b.position = {3.5, 0.2, -0.1};
	pose_b.orientation = math.quaternion_from_axis_angle({0.2, 0.8, 0.1}, 0.17);
	for type_a in 0 ..< len(indices)
	{
		for type_b in type_a ..< len(indices)
		{
			forward, forward_status := simulation.sweep_task_registry_test(
				&sweeps, indices[type_a], indices[type_b], pose_a, pose_b, {}, {linear={-0.5, 0, 0}},
				10, 1e-5, 1e-5, 64, &shapes, &collisions,
			);
			repeated, repeated_status := simulation.sweep_task_registry_test(
				&sweeps, indices[type_a], indices[type_b], pose_a, pose_b, {}, {linear={-0.5, 0, 0}},
				10, 1e-5, 1e-5, 64, &shapes, &collisions,
			);
			reverse, reverse_status := simulation.sweep_task_registry_test(
				&sweeps, indices[type_b], indices[type_a], pose_b, pose_a, {linear={-0.5, 0, 0}}, {},
				10, 1e-5, 1e-5, 64, &shapes, &collisions,
			);
			testing.expect_value(t, forward_status, simulation.Physics_Status.Ok);
			testing.expect_value(t, repeated_status, simulation.Physics_Status.Ok);
			testing.expect_value(t, reverse_status, simulation.Physics_Status.Ok);
			testing.expect_value(t, forward, repeated);
			testing.expect_value(t, forward.state, reverse.state);
			if forward.state == .Hit && reverse.state == .Hit
			{
				testing.expect(t, abs(forward.t1-reverse.t1) < 2e-3);
			}

			// at unit speed the Y crossing is inside (1, 6), a 20-unit X gap cannot close
			known_a: simulation.Rigid_Pose = simulation.rigid_pose_identity();
			known_b: simulation.Rigid_Pose = simulation.rigid_pose_identity();
			known_b.position = {0, -5, 0};
			if type_b == simulation.TRIANGLE_TYPE_ID
			{
				known_b.orientation = math.quaternion_from_axis_angle({1, 0, 0}, 3.14159265);
				if type_a == simulation.TRIANGLE_TYPE_ID
				{
					// a transverse crossing avoids coincident zero-thickness triangles
					known_b.position.x = -0.2;
					known_b.orientation = math.quaternion_from_axis_angle({0, 0, 1}, 1.57079633);
				}
			}
			for separation in ([2]f32{0, 20})
			{
				separated_b: simulation.Rigid_Pose = known_b;
				separated_b.position.x += separation;
				for order in 0 ..< 2
				{
					a: int = type_a if order == 0 else type_b;
					b: int = type_b if order == 0 else type_a;
					first: simulation.Rigid_Pose = known_a if order == 0 else separated_b;
					second: simulation.Rigid_Pose = separated_b if order == 0 else known_a;
					velocity_a: simulation.Body_Velocity;
					velocity_b: simulation.Body_Velocity;
					if order == 0
					{
						velocity_b.linear = {0, 1, 0};
					}
					else
					{
						velocity_a.linear = {0, 1, 0};
					}
					result: simulation.Sweep_Result;
					status: simulation.Physics_Status;
					result, status = simulation.sweep_task_registry_test(
						&sweeps, indices[a], indices[b], first, second, velocity_a, velocity_b,
						10, 1e-5, 1e-5, 64, &shapes, &collisions,
					);
					testing.expect_value(t, status, simulation.Physics_Status.Ok);
					if separation == 0
					{
						testing.expectf(t, result.state == .Hit, "pair %d/%d: expected hit, got %v", a, b, result);
						testing.expectf(t, result.t0 > 1 && result.t0 <= result.t1 && result.t1 < 6,
							"pair %d/%d: time interval %f..%f", a, b, result.t0, result.t1);
						testing.expect(t, abs(math.vector3_dot(result.normal, result.normal)-1) < 1e-3);
						if type_a != simulation.TRIANGLE_TYPE_ID || type_b != simulation.TRIANGLE_TYPE_ID
						{
							direction: f32 = 1 if order == 0 else -1;
							testing.expectf(t, result.normal.y*direction > 0.99, "pair %d/%d: normal %v", a, b, result.normal);
						}
						for component in ([3]f32{result.location.x, result.location.y, result.location.z})
						{
							testing.expect(t, abs(component) < 10);
						}
					}
					else
					{
						testing.expect_value(t, result.state, simulation.Sweep_Hit_State.Miss);
					}
				}
			}
		}
	}
}

@(test)
compound_sweep_selects_the_earliest_child_and_preserves_child_identity :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 6, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	collisions: simulation.Collision_Task_Registry;
	sweeps: simulation.Sweep_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&collisions), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.sweep_task_registry_initialize(&sweeps), simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{1};
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	children := [2]simulation.Compound_Child{
		{local_position={0, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=sphere_index},
		{local_position={4, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=sphere_index},
	};
	compound: simulation.Compound;
	testing.expect_value(
		t,
		simulation.compound_create(&compound, &children[0], len(children), &pool),
		simulation.Physics_Status.Ok
	);
	compound_index, compound_status := simulation.shape_registry_add(&shapes, simulation.COMPOUND_TYPE_ID, &compound);
	testing.expect_value(t, compound_status, simulation.Physics_Status.Ok);
	pose_a := simulation.rigid_pose_identity();
	pose_a.position = {-5, 0, 0};
	result, status := simulation.sweep_task_registry_test(
		&sweeps, sphere_index, compound_index, pose_a, simulation.rigid_pose_identity(), {linear={1, 0, 0}}, {},
		12, 1e-5, 1e-5, 64, &shapes, &collisions,
	);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, result.state, simulation.Sweep_Hit_State.Hit);
	testing.expect_value(t, result.child_b, i32(0));
	testing.expect(t, abs(result.t1-3) < 2e-3);
}

@(test)
big_compound_sweep_uses_tree_overlap_culling_and_preserves_flipped_child_identity :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 12, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	collisions: simulation.Collision_Task_Registry;
	sweeps: simulation.Sweep_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&collisions), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.sweep_task_registry_initialize(&sweeps), simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{1};
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	children: [8]simulation.Compound_Child;
	for child_index in 0 ..< len(children)
	{
		children[child_index] = {
			local_position={0, f32(child_index * 20), 0},
			local_orientation=math.quaternion_identity(), shape_index=sphere_index,
		};
	}
	big_compound: simulation.Big_Compound;
	testing.expect_value(t, simulation.big_compound_create(
		&big_compound, &children[0], len(children), &shapes, &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.big_compound_dispose(&big_compound, &pool);
	compound_index, compound_status := simulation.shape_registry_add(
		&shapes, simulation.BIG_COMPOUND_TYPE_ID, &big_compound,
	);
	testing.expect_value(t, compound_status, simulation.Physics_Status.Ok);
	pose_a := simulation.rigid_pose_identity();
	pose_a.position = {-5, 60, 0};
	filter_context := Sweep_Filter_Count{expected_a=0, expected_b=3};
	forward, forward_status := simulation.sweep_task_registry_test(
		&sweeps, sphere_index, compound_index, pose_a, simulation.rigid_pose_identity(), {linear={1, 0, 0}}, {},
		12, 1e-5, 1e-5, 64, &shapes, &collisions, count_sweep_child_filter, &filter_context,
	);
	testing.expect_value(t, forward_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, forward.state, simulation.Sweep_Hit_State.Hit);
	testing.expect_value(t, forward.child_b, i32(3));
	testing.expect(t, filter_context.count > 0 && filter_context.count < len(children));
	testing.expect_value(t, filter_context.mismatch_count, 0);

	filter_context.count = 0;
	filter_context.expected_a = 3;
	filter_context.expected_b = 0;
	filter_context.mismatch_count = 0;
	reverse, reverse_status := simulation.sweep_task_registry_test(
		&sweeps, compound_index, sphere_index, simulation.rigid_pose_identity(), pose_a, {}, {linear={1, 0, 0}},
		12, 1e-5, 1e-5, 64, &shapes, &collisions, count_sweep_child_filter, &filter_context,
	);
	testing.expect_value(t, reverse_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, reverse.state, simulation.Sweep_Hit_State.Hit);
	testing.expect_value(t, reverse.child_a, i32(3));
	testing.expect(t, abs(forward.t1-reverse.t1) < 2e-4);
	testing.expect(t, math.vector3_dot(forward.normal, reverse.normal) < -0.999);
	testing.expect(t, filter_context.count > 0 && filter_context.count < len(children));
	testing.expect_value(t, filter_context.mismatch_count, 0);
}

@(test)
compound_child_sweep_preserves_custom_local_pose_motion_and_route_identity :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 12, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	custom_registration := simulation.Shape_Type_Registration{
		size=size_of(Custom_Sweep_Shape),
		alignment=align_of(Custom_Sweep_Shape),
		batch_type=.Convex,
		bounds=custom_sweep_shape_bounds,
		inertia=custom_sweep_shape_inertia,
		ray=custom_sweep_shape_ray,
		support=custom_sweep_shape_support,
		sweep_support=custom_sweep_shape_support,
		dispose=simulation.shape_no_dispose,
	};
	custom_type, registration_status := simulation.shape_registry_register_custom(
		&shapes, custom_registration,
	);
	testing.expect_value(t, registration_status, simulation.Physics_Status.Ok);
	missing_type, missing_registration_status := simulation.shape_registry_register_custom(
		&shapes, custom_registration,
	);
	testing.expect_value(t, missing_registration_status, simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{10};
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	custom := Custom_Sweep_Shape{10};
	custom_index, custom_status := simulation.shape_registry_add(&shapes, int(custom_type), &custom);
	missing_custom_index, missing_custom_status := simulation.shape_registry_add(
		&shapes, int(missing_type), &custom,
	);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, custom_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, missing_custom_status, simulation.Physics_Status.Ok);
	children := [2]simulation.Compound_Child{
		{local_position={2, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=custom_index},
		{local_position={4, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=custom_index},
	};
	compound: simulation.Compound;
	testing.expect_value(t, simulation.compound_create(
		&compound, &children[0], len(children), &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.compound_dispose(&compound, &pool);
	compound_index, compound_status := simulation.shape_registry_add(
		&shapes, simulation.COMPOUND_TYPE_ID, &compound,
	);
	testing.expect_value(t, compound_status, simulation.Physics_Status.Ok);
	big_compound: simulation.Big_Compound;
	testing.expect_value(t, simulation.big_compound_create(
		&big_compound, &children[0], len(children), &shapes, &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.big_compound_dispose(&big_compound, &pool);
	big_compound_index, big_compound_status := simulation.shape_registry_add(
		&shapes, simulation.BIG_COMPOUND_TYPE_ID, &big_compound,
	);
	testing.expect_value(t, big_compound_status, simulation.Physics_Status.Ok);
	missing_child := simulation.Compound_Child{
		local_position={2, 0, 0},
		local_orientation=math.quaternion_identity(),
		shape_index=missing_custom_index,
	};
	missing_compound: simulation.Compound;
	testing.expect_value(t, simulation.compound_create(
		&missing_compound, &missing_child, 1, &pool,
	), simulation.Physics_Status.Ok);
	defer simulation.compound_dispose(&missing_compound, &pool);
	missing_compound_index, missing_compound_status := simulation.shape_registry_add(
		&shapes, simulation.COMPOUND_TYPE_ID, &missing_compound,
	);
	testing.expect_value(t, missing_compound_status, simulation.Physics_Status.Ok);
	collisions: simulation.Collision_Task_Registry;
	sweeps: simulation.Sweep_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&collisions), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.sweep_task_registry_initialize(&sweeps), simulation.Physics_Status.Ok);
	_, custom_task_status := simulation.sweep_task_registry_register(
		&sweeps, simulation.SPHERE_TYPE_ID, int(custom_type), custom_sweep, custom_child_sweep,
	);
	testing.expect_value(t, custom_task_status, simulation.Physics_Status.Ok);
	parent_pose_a := simulation.rigid_pose_identity();
	parent_pose_b := simulation.rigid_pose_identity();
	parent_pose_b.position = {1, 0, 0};
	velocity_a := simulation.Body_Velocity{linear={1, 2, 3}, angular={4, 5, 6}};
	velocity_b := simulation.Body_Velocity{linear={-1, -2, -3}, angular={0, 2, 0}};
	targets := [2]simulation.Typed_Index{compound_index, big_compound_index};
	for target in targets
	{
		filter := Custom_Child_Filter_Context{};
		forward, forward_status := simulation.sweep_task_registry_test(
			&sweeps, sphere_index, target, parent_pose_a, parent_pose_b, velocity_a, velocity_b,
			1, 1e-5, 1e-5, 32, &shapes, &collisions, custom_child_filter, &filter, &pool,
		);
		testing.expect_value(t, forward_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, forward.state, simulation.Sweep_Hit_State.Hit);
		testing.expect_value(t, forward.t1, f32(0.2));
		testing.expect_value(t, forward.child_b, i32(1));
		testing.expect_value(t, forward.normal, math.Vector3{0, 1, 0});
		testing.expect(t, filter.count > 0);
		testing.expect(t, (filter.seen_mask & 2) != 0);
		testing.expect_value(t, filter.mismatch_count, 0);

		filter = {compound_side=.Present};
		reverse, reverse_status := simulation.sweep_task_registry_test(
			&sweeps, target, sphere_index, parent_pose_b, parent_pose_a, velocity_b, velocity_a,
			1, 1e-5, 1e-5, 32, &shapes, &collisions, custom_child_filter, &filter, &pool,
		);
		testing.expect_value(t, reverse_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, reverse.state, simulation.Sweep_Hit_State.Hit);
		testing.expect_value(t, reverse.t1, f32(0.2));
		testing.expect_value(t, reverse.child_a, i32(1));
		testing.expect_value(t, reverse.child_b, forward.child_a);
		testing.expect_value(t, reverse.normal, math.Vector3{0, -1, 0});
		testing.expect(t, filter.count > 0);
		testing.expect(t, (filter.seen_mask & 2) != 0);
		testing.expect_value(t, filter.mismatch_count, 0);
	}
	miss, miss_status := simulation.sweep_task_registry_test(
		&sweeps, sphere_index, missing_compound_index,
		parent_pose_a, parent_pose_b, velocity_a, velocity_b,
		1, 1e-5, 1e-5, 32, &shapes, &collisions, nil, nil, &pool,
	);
	testing.expect_value(t, miss_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, miss.state, simulation.Sweep_Hit_State.Miss);
}

@(test)
compound_child_angular_bounds_cover_parent_rotation :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer _ = memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 8, &pool), simulation.Physics_Status.Ok);
	defer _ = simulation.shape_registry_dispose(&shapes);
	sphere: simulation.Sphere = {radius=0.25};
	box: simulation.Box = {half_width=0.5, half_height=1, half_length=0.125};
	offsets: [4]math.Vector3 = {{8, 0, 0}, {}, {-8, 3, 2}, {0.25, -0.5, 0.75}};
	// angular velocities are signed about the selected axes. a zero interval is also valid
	motions: [9][3]f32 = {
		{0, 0, 1}, {core_math.PI, 0, 1}, {0, core_math.PI, 1}, {core_math.PI, -core_math.PI, 1},
		{0.9, -1.8, 1.0 / 60.0}, {2 * core_math.PI, -core_math.PI, 1},
		{7 * core_math.PI, 3 * core_math.PI, 1}, {0, core_math.PI, 1}, {core_math.PI, core_math.PI, 0},
	};
	axes_a: [3]math.Vector3 = {{0, 0, 1}, {0, 0, 1}, {0, 1, 0}};
	axes_b: [3]math.Vector3 = {{0, 0, 1}, {1, 0, 0}, {0, 0, 1}};
	for kind: int = 0; kind < 2; kind += 1
	{
		for offset_index: int = 0; offset_index < len(offsets); offset_index += 1
		{
			for axis: int = 0; axis < len(axes_a); axis += 1
			{
				start_a: f32 = 0.23 * f32(axis);
				start_b: f32 = -0.41 * f32(axis);
				axis_a: linalg.Vector3f64 = {f64(axes_a[axis].x), f64(axes_a[axis].y), f64(axes_a[axis].z)};
				axis_b: linalg.Vector3f64 = {f64(axes_b[axis].x), f64(axes_b[axis].y), f64(axes_b[axis].z)};
				local_rotation: linalg.Matrix3f64 = linalg.matrix3_rotate_f64(f64(f32(-0.17)), axis_a);
				for motion: int = 0; motion < len(motions); motion += 1
				{
					parent_a: simulation.Rigid_Pose = {orientation=math.quaternion_from_axis_angle(axes_a[axis], start_a)};
					parent_b: simulation.Rigid_Pose = {orientation=math.quaternion_from_axis_angle(axes_b[axis], start_b)};
					velocity_a: simulation.Body_Velocity = {angular=math.vector3_scale(axes_a[axis], motions[motion][0])};
					velocity_b: simulation.Body_Velocity = {angular=math.vector3_scale(axes_b[axis], motions[motion][1])};
					if motion >= 4
					{
						parent_a.position = {4, -2, 1};
						parent_b.position = {12, -2, 1};
						velocity_a.linear = {3, -2, 1};
						velocity_b.linear = {-4, 1, -0.5};
					}
					local_pose: simulation.Rigid_Pose = {position=offsets[offset_index], orientation=math.quaternion_from_axis_angle(axes_a[axis], -0.17)};
					child: simulation.Collision_Child = {shape=&sphere, type_id=simulation.SPHERE_TYPE_ID, pose=simulation.rigid_pose_concatenate(local_pose, parent_a)};
					point_count: int = 1;
					extent: f64 = f64(sphere.radius);
					if kind == 1
					{
						child.shape = &box;
						child.type_id = simulation.BOX_TYPE_ID;
						point_count = 8;
						extent = 0;
					}
					dt: f32 = motions[motion][2];
					sweep_bounds: math.Bounding_Box;
					direction: math.Vector3;
					status: simulation.Physics_Status;
					sweep_bounds, direction, status = simulation.sweep_child_bounds_in_compound_space(child, parent_a, velocity_a, parent_b, velocity_b, dt, &shapes);
					testing.expect_value(t, status, simulation.Physics_Status.Ok);
					collision_bounds: math.Bounding_Box;
					collision_bounds, status = simulation.collision_child_bounds_in_parent_space(child, parent_a, parent_b, velocity_a, velocity_b, dt, core_math.F32_MAX, &shapes);
					testing.expect_value(t, status, simulation.Physics_Status.Ok);
					worst_sweep: f64 = 0;
					worst_collision: f64 = 0;
					for sample: int = 0; sample <= 96; sample += 1
					{
						time: f64 = f64(dt) * f64(sample) / 96;
						rotation_a: linalg.Matrix3f64 = linalg.matrix3_rotate_f64(f64(start_a) + f64(motions[motion][0]) * time, axis_a);
						inverse_b: linalg.Matrix3f64 = linalg.matrix3_rotate_f64(-f64(start_b) - f64(motions[motion][1]) * time, axis_b);
						offset: linalg.Vector3f64 = {f64(offsets[offset_index].x), f64(offsets[offset_index].y), f64(offsets[offset_index].z)};
						parent_delta: linalg.Vector3f64 = {f64(parent_a.position.x) - f64(parent_b.position.x), f64(parent_a.position.y) - f64(parent_b.position.y), f64(parent_a.position.z) - f64(parent_b.position.z)};
						linear_delta: linalg.Vector3f64 = {f64(velocity_a.linear.x) - f64(velocity_b.linear.x), f64(velocity_a.linear.y) - f64(velocity_b.linear.y), f64(velocity_a.linear.z) - f64(velocity_b.linear.z)};
						for corner: int = 0; corner < point_count; corner += 1
						{
							point: linalg.Vector3f64;
							if kind == 1
							{
								point = {f64(2 * (corner & 1) - 1) * f64(box.half_width), f64(2 * ((corner >> 1) & 1) - 1) * f64(box.half_height), f64(2 * ((corner >> 2) & 1) - 1) * f64(box.half_length)};
							}
							position: linalg.Vector3f64 = inverse_b * (parent_delta + linear_delta * time + rotation_a * (offset + local_rotation * point));
							sweep_min: [3]f64 = {f64(sweep_bounds.min.x) + f64(direction.x) * time, f64(sweep_bounds.min.y) + f64(direction.y) * time, f64(sweep_bounds.min.z) + f64(direction.z) * time};
							sweep_max: [3]f64 = {f64(sweep_bounds.max.x) + f64(direction.x) * time, f64(sweep_bounds.max.y) + f64(direction.y) * time, f64(sweep_bounds.max.z) + f64(direction.z) * time};
							collision_min: [3]f64 = {f64(collision_bounds.min.x), f64(collision_bounds.min.y), f64(collision_bounds.min.z)};
							collision_max: [3]f64 = {f64(collision_bounds.max.x), f64(collision_bounds.max.y), f64(collision_bounds.max.z)};
							for component: int = 0; component < 3; component += 1
							{
								worst_sweep = max(worst_sweep, sweep_min[component] - position[component] + extent, position[component] + extent - sweep_max[component]);
								worst_collision = max(worst_collision, collision_min[component] - position[component] + extent, position[component] + extent - collision_max[component]);
							}
						}
					}
					testing.expectf(t, worst_sweep <= 2e-4, "sweep kind=%d offset=%d axis=%d motion=%d violation=%g", kind, offset_index, axis, motion, worst_sweep);
					testing.expectf(t, worst_collision <= 2e-4, "collision kind=%d offset=%d axis=%d motion=%d violation=%g", kind, offset_index, axis, motion, worst_collision);
					// the caller's speculative-margin cap remains authoritative, not an interval guarantee
					limited: math.Bounding_Box;
					limited, status = simulation.collision_child_bounds_in_parent_space(child, parent_a, parent_b, velocity_a, velocity_b, dt, 0, &shapes);
					testing.expect_value(t, status, simulation.Physics_Status.Ok);
					static_bounds: math.Bounding_Box;
					static_bounds, status = simulation.collision_child_bounds_in_parent_space(child, parent_a, parent_b, {}, {}, 0, 0, &shapes);
					testing.expect_value(t, status, simulation.Physics_Status.Ok);
					testing.expect_value(t, limited.min, static_bounds.min);
					testing.expect_value(t, limited.max, static_bounds.max);
				}
			}
		}
	}
}
