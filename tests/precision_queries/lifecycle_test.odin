package precision_queries_tests

import math "entasis:math"

import core_math "core:math"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

static_mesh_reference_bounds :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	return simulation.mesh_bounds_proc(shape, orientation, registry);
}

static_mesh_failed_bounds :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^simulation.Shape_Registry,
) -> (simulation.Shape_Bounds, simulation.Physics_Status)
{
	return {}, .Invalid_Argument;
}

expect_static_mesh_ray_recomputation :: proc (
	t: ^testing.T, scene: ^Scene, handle: simulation.Static_Handle,
	segment: simulation.World_Precision_Segment, expected_position: physics.Global_Position,
)
{
	reference: simulation.Collidable_Reference;
	status: physics.Status;
	reference, status = simulation.collidable_reference_static(handle);
	testing.expect_value(t, status, physics.Status.Ok);
	stack: [256]i32;
	closest: [2]physics.Global_Ray_Hit;
	all: [2][4]physics.Global_Ray_Hit;
	counts: [2]int;
	batch: ^simulation.Shape_Batch = &scene.simulation.shapes.batches[simulation.MESH_TYPE_ID];
	for pass in 0 ..< 2
	{
		// the wrapper forces the existing registered-callback route without
		// changing its numerical operations or the target's geometry
		batch.metadata.bounds = simulation.mesh_bounds_proc if pass == 0 else static_mesh_reference_bounds;
		closest[pass], status = physics.ray_cast_global_closest_with_context(&scene.query, segment, stack[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		state: physics.Query_Hit_State;
		state, status = physics.ray_cast_global_any_with_context(&scene.query, segment, stack[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, state, physics.Query_Hit_State.Hit);
		counts[pass], status = physics.ray_cast_global_all_with_context(&scene.query, segment, all[pass][:], stack[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, counts[pass], 1);
	}
	batch.metadata.bounds = simulation.mesh_bounds_proc;
	testing.expect_value(t, closest[0], closest[1]);
	testing.expect_value(t, all[0][0], all[1][0]);
	testing.expect_value(t, closest[0].collidable, reference);
	expect_position(t, closest[0].location, expected_position);
}

@(test)
global_native_static_bounds_reuse_preserves_mutations_and_admission :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene, 8);
	defer scene_dispose(t, &scene);
	triangles: [2]simulation.Triangle = {
		{{-1, 0, -1}, {1, 0, -1}, {-1, 0, 1}},
		{{1, 0, -1}, {1, 0, 1}, {-1, 0, 1}},
	};
	scales: [3]f32 = {1, 2, 4};
	shapes: [3]simulation.Typed_Index;
	status: physics.Status;
	positions: [3]physics.Global_Position = {{1e9+0.125, 1e9+0.25, -1e9-0.375}, {1e9+8.125, 1e9+0.25, -1e9-0.375}, {1e9+16.125, 1e9+0.25, -1e9-0.375}};
	descriptions: [3]physics.Static_Description;
	segments: [3]simulation.World_Precision_Segment;
	expected_positions: [3]physics.Global_Position;
	for scale, index in scales
	{
		mesh: simulation.Mesh;
		testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], len(triangles), {scale, 1, 1}, &scene.pool), simulation.Physics_Status.Ok);
		shapes[index], status = simulation.shape_registry_add(&scene.simulation.shapes, simulation.MESH_TYPE_ID, &mesh);
		testing.expect_value(t, status, physics.Status.Ok);
		descriptions[index] = physics.static_body(shapes[index], physics.pose());
		x: f64 = 0.75*f64(scale);
		segments[index] = translated_segment({start={x, 4, 0.125}, end={x, -4, 0.125}}, positions[index]);
		expected_positions[index] = {positions[index].x+x, positions[index].y, positions[index].z+0.125};
	}
	handles: [3]physics.Static_Handle;
	written: int;
	written, status = physics.static_add_batch_global(&scene.world, descriptions[:], handles[:], positions[:], .None);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, 3);
	for phase in 0 ..< 3
	{
		if phase == 1
		{
			testing.expect_value(t, simulation.statics_ensure_capacity(&scene.simulation.statics, 256), simulation.Physics_Status.Ok);
		}
		if phase == 2
		{
			testing.expect_value(t, simulation.statics_resize(&scene.simulation.statics, 4), simulation.Physics_Status.Ok);
		}
		for handle, index in handles
		{
			expect_static_mesh_ray_recomputation(t, &scene, handle, segments[index], expected_positions[index]);
		}
	}
	testing.expect_value(t, physics.static_remove(&scene.world, handles[0], .None), physics.Status.Ok);
	_, status = physics.static_get_global_pose(&scene.world, handles[0]);
	testing.expect_value(t, status, physics.Status.Not_Found);
	removed_reference: simulation.Collidable_Reference;
	removed_reference, _ = simulation.collidable_reference_static(handles[0]);
	_, _, status = simulation.simulation_query_global_target(scene.simulation, removed_reference);
	testing.expect_value(t, status, physics.Status.Not_Found);
	expect_static_mesh_ray_recomputation(t, &scene, handles[2], segments[2], expected_positions[2]);
	handles[0], status = physics.static_add_global(&scene.world, descriptions[0], positions[0], .None);
	testing.expect_value(t, status, physics.Status.Ok);
	expect_static_mesh_ray_recomputation(t, &scene, handles[0], segments[0], expected_positions[0]);
	rotation: math.Quaternion = math.quaternion_from_axis_angle({0, 1, 0}, 0.5);
	testing.expect_value(t, physics.static_set_global_pose(&scene.world, handles[0], {position=positions[0], orientation=rotation}, .None), physics.Status.Ok);
	point: math.Vector3 = math.quaternion_transform({0.75, 0, 0.75}, rotation);
	segments[0] = translated_segment({start={f64(point.x), 4, f64(point.z)}, end={f64(point.x), -4, f64(point.z)}}, positions[0]);
	expected_positions[0] = {positions[0].x+f64(point.x), positions[0].y, positions[0].z+f64(point.z)};
	expect_static_mesh_ray_recomputation(t, &scene, handles[0], segments[0], expected_positions[0]);
	testing.expect_value(t, physics.static_set_shape(&scene.world, handles[0], shapes[1], .None), physics.Status.Ok);
	point = math.quaternion_transform({1.5, 0, 0.25}, rotation);
	segments[0] = translated_segment({start={f64(point.x), 4, f64(point.z)}, end={f64(point.x), -4, f64(point.z)}}, positions[0]);
	expected_positions[0] = {positions[0].x+f64(point.x), positions[0].y, positions[0].z+f64(point.z)};
	expect_static_mesh_ray_recomputation(t, &scene, handles[0], segments[0], expected_positions[0]);
	index: int;
	index, _ = simulation.statics_resolve(&scene.simulation.statics, handles[0]);
	scene.simulation.statics.statics.memory[index].pose.orientation = math.quaternion_identity();
	testing.expect_value(t, physics.static_update_bounds(&scene.world, handles[0]), physics.Status.Ok);
	segments[0] = translated_segment({start={0.25, 4, 0.125}, end={0.25, -4, 0.125}}, positions[0]);
	expected_positions[0] = {positions[0].x+0.25, positions[0].y, positions[0].z+0.125};
	expect_static_mesh_ray_recomputation(t, &scene, handles[0], segments[0], expected_positions[0]);
	// the failed refresh must discard the old zero-height local bounds
	// even after canonical callback admission is restored
	scene.simulation.statics.statics.memory[index].pose.orientation = math.quaternion_from_axis_angle({1, 0, 0}, 0.5);
	batch: ^simulation.Shape_Batch = &scene.simulation.shapes.batches[simulation.MESH_TYPE_ID];
	batch.metadata.bounds = static_mesh_failed_bounds;
	testing.expect_value(t, physics.static_update_bounds(&scene.world, handles[0]), physics.Status.Invalid_Argument);
	stack: [256]i32;
	_, status = physics.ray_cast_global_closest_with_context(&scene.query, segments[0], stack[:]);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	batch.metadata.bounds = simulation.mesh_bounds_proc;
	expected_positions[0].y = positions[0].y-0.125*core_math.tan(f64(0.5));
	expect_static_mesh_ray_recomputation(t, &scene, handles[0], segments[0], expected_positions[0]);
	testing.expect_value(t, physics.static_update_bounds(&scene.world, handles[0]), physics.Status.Ok);
	testing.expect_value(t, simulation.broad_phase_update_bounds(&scene.simulation.broad_phase), simulation.Physics_Status.Ok);
	expect_static_mesh_ray_recomputation(t, &scene, handles[0], segments[0], expected_positions[0]);
	positions[0].x += 0.125;
	testing.expect_value(t, physics.static_set_global_pose(&scene.world, handles[0], {position=positions[0], orientation=math.quaternion_identity()}, .None), physics.Status.Ok);
	segments[0] = translated_segment({start={0.25, 4, 0.125}, end={0.25, -4, 0.125}}, positions[0]);
	expected_positions[0] = {positions[0].x+0.25, positions[0].y, positions[0].z+0.125};
	expect_static_mesh_ray_recomputation(t, &scene, handles[0], segments[0], expected_positions[0]);
	frame: physics.Origin_Frame;
	testing.expect_value(t, physics.world_shift_origin(&scene.world, &frame, {1e9, 1e9, -1e9}), physics.Status.Ok);
	shift: physics.Global_Position = {-frame.origin.x, -frame.origin.y, -frame.origin.z};
	segments[0] = translated_segment(segments[0], shift);
	expected_positions[0] = {expected_positions[0].x+shift.x, expected_positions[0].y+shift.y, expected_positions[0].z+shift.z};
	expect_static_mesh_ray_recomputation(t, &scene, handles[0], segments[0], expected_positions[0]);
	// warm both paths before checking the reserved repeated-query interval
	allocated: i64 = scene.tracker.current_memory_allocated;
	for _ in 0 ..< 8
	{
		expect_static_mesh_ray_recomputation(t, &scene, handles[0], segments[0], expected_positions[0]);
	}
	testing.expect_value(t, scene.tracker.current_memory_allocated, allocated);
	// low-level detached statics deliberately have no published cache
	testing.expect_value(t, physics.world_clear(&scene.world), physics.Status.Ok);
	shape: simulation.Typed_Index = add_shape(t, &scene, .Mesh);
	description: simulation.Static_Description = {shape=shape, pose={orientation=math.quaternion_identity()}};
	handles[0], status = simulation.statics_add(&scene.simulation.statics, &description);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, simulation.statics_set_global_position(&scene.simulation.statics, handles[0], {0.125, 0.25, -0.375}), simulation.Physics_Status.Ok);
	bounds: simulation.Tree_Bounds;
	bounds, status = simulation.broad_phase_shape_bounds(&scene.simulation.shapes, shape, {0.125, 0.25, -0.375}, math.quaternion_identity());
	testing.expect_value(t, status, physics.Status.Ok);
	reference: simulation.Collidable_Reference;
	reference, _ = simulation.collidable_reference_static(handles[0]);
	_, status = simulation.broad_phase_add_leaf(&scene.simulation.broad_phase, .Static, reference, bounds);
	testing.expect_value(t, status, physics.Status.Ok);
	segments[0] = translated_segment({start={0.25, 4, 0.125}, end={0.25, -4, 0.125}}, {0.125, 0.25, -0.375});
	expect_static_mesh_ray_recomputation(t, &scene, handles[0], segments[0], {0.375, 0.25, -0.25});
}

@(test)
global_query_pose_lifecycle_sleep_compaction_reuse_and_rebase :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	shape: simulation.Typed_Index = add_shape(t, &scene, .Box);
	positions: [4]simulation.Global_Position = {
		{1e9 + 0.125, 1e9 + 0.25, -1e9 - 0.375},
		{1e9 + 0.125, 1e9 + 4.25, -1e9 - 0.375},
		{1e9 + 0.125, 1e9 + 8.25, -1e9 - 0.375},
		{1e9 + 0.125, 1e9 + 12.25, -1e9 - 0.375},
	};
	bodies: [3]simulation.Body_Handle;
	bodies[0] = add_body(t, &scene, shape, positions[0]);
	bodies[1] = add_body(t, &scene, shape, positions[1], .Kinematic);
	bodies[2] = add_body(t, &scene, shape, positions[2]);
	stationary: simulation.Static_Handle = add_static(t, &scene, shape, positions[3]);
	references: [4]simulation.Collidable_Reference;
	for body, index in bodies
	{
		references[index], _ = simulation.collidable_reference_create(.Kinematic if index == 1 else .Dynamic, int(body.value));
	}
	references[3], _ = simulation.collidable_reference_create(.Static, int(stationary.value));
	exported: [4]physics.Global_Pose;
	frame: simulation.Origin_Frame;
	stack: [128]i32;
	for phase in 0 ..< 4
	{
		if phase == 1
		{
			sleep_body(t, &scene, bodies[0]);
			sleep_body(t, &scene, bodies[2]);
		}
		if phase == 2
		{
			testing.expect_value(t, simulation.island_awakener_awaken_body(&scene.simulation.awakener, bodies[0]), simulation.Physics_Status.Ok);
			testing.expect_value(t, physics.world_shift_origin(&scene.world, &frame, {1e9, 1e9, -1e9}), physics.Status.Ok);
		}
		if phase == 3
		{
			testing.expect_value(t, physics.body_remove(&scene.world, bodies[0]), physics.Status.Ok);
			_, removed_status := physics.body_get_global_pose(&scene.world, bodies[0]);
			testing.expect_value(t, removed_status, physics.Status.Not_Found);
			local: simulation.Global_Position = {positions[0].x - frame.origin.x, positions[0].y - frame.origin.y, positions[0].z - frame.origin.z};
			replacement: simulation.Body_Handle = add_body(t, &scene, shape, local);
			testing.expect_value(t, replacement, bodies[0]);
			bodies[0] = replacement;
		}
		count: int;
		status: physics.Status;
		count, status = physics.world_export_global_poses(&scene.world, references[:], exported[:], frame);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, 4);
		for position, index in positions
		{
			expect_position(t, exported[index].position, position, 0);
			local: simulation.Global_Position = {position.x - frame.origin.x, position.y - frame.origin.y, position.z - frame.origin.z};
			segment: simulation.World_Precision_Segment = translated_segment({start={-2, 0, 0}, end={2, 0, 0}}, local);
			hit: physics.Global_Ray_Hit;
			hit, status = physics.ray_cast_global_closest_with_context(&scene.query, segment, stack[:]);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, hit.collidable, references[index]);
			expect_position(t, hit.location, {local.x - 0.5, local.y, local.z}, 0);
		}
	}
	pose: physics.Global_Pose;
	status: physics.Status;
	pose, status = physics.static_get_global_pose(&scene.world, stationary);
	testing.expect_value(t, status, physics.Status.Ok);
	expect_position(t, pose.position, {positions[3].x - frame.origin.x, positions[3].y - frame.origin.y, positions[3].z - frame.origin.z}, 0);
}
