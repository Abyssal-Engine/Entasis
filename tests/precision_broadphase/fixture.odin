package precision_broadphase_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"

import "core:mem"
import "core:os"
import "core:testing"
import sim "entasis:internal/simulation"

Scene :: struct
{
	pool: memory.Buffer_Pool,
	tracker: mem.Tracking_Allocator,
	simulation: ^sim.Simulation,
	storage: memory.Buffer(sim.Simulation),
	shapes: [10]sim.Typed_Index,
}

Custom_Sphere :: struct
{
	radius: f32,
}

custom_bounds :: proc "contextless" (
	shape: rawptr, orientation: math.Quaternion, registry: ^sim.Shape_Registry,
) -> (sim.Shape_Bounds, sim.Physics_Status)
{
	_ = registry;
	return sim.sphere_bounds({(^Custom_Sphere)(shape).radius}, orientation), .Ok;
}

custom_inertia :: proc "contextless" (
	shape: rawptr, registry: ^sim.Shape_Registry, mass: f32,
) -> (sim.Body_Inertia, sim.Physics_Status)
{
	_ = registry;
	return sim.sphere_inertia({(^Custom_Sphere)(shape).radius}, mass);
}

custom_ray :: proc "contextless" (
	shape: rawptr, pose: sim.Rigid_Pose, ray: sim.Tree_Ray, registry: ^sim.Shape_Registry,
) -> (sim.Shape_Ray_Hit, sim.Physics_Status)
{
	_ = registry;
	return sim.sphere_ray_test({(^Custom_Sphere)(shape).radius}, pose, ray);
}

custom_support :: proc "contextless" (
	shape: rawptr, direction: math.Vector3, registry: ^sim.Shape_Registry,
) -> (math.Vector3, sim.Physics_Status)
{
	_ = registry;
	return sim.sphere_support({(^Custom_Sphere)(shape).radius}, direction);
}

scene_initialize :: proc(t: ^testing.T, scene: ^Scene, capacity: i32 = 128, workers: i32 = 4)
{
	mem.tracking_allocator_init(&scene.tracker, os.heap_allocator(), os.heap_allocator());
	testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(
		&scene.pool, mem.tracking_allocator(&scene.tracker), 4096,
	), memory.Memory_Status.Ok);
	memory_status: memory.Memory_Status;
	scene.storage, memory_status = memory.buffer_pool_take_at_least(&scene.pool, sim.Simulation, 1);
	testing.expect_value(t, memory_status, memory.Memory_Status.Ok);
	scene.simulation = &scene.storage.memory[0];
	scene.simulation^ = {};
	description: sim.Simulation_Create_Description = sim.simulation_create_description_default(&scene.pool);
	description.allocation_sizes = {
		bodies=capacity, statics=64, inactive_body_sets=capacity, shapes_per_type=8,
		constraints=capacity * 4, constraint_batches=8, initial_constraints_per_type_batch=16,
		minimum_constraints_per_body=4, broad_phase_candidates=capacity * 16, pairs=capacity * 16,
		inactive_pairs=capacity * 16, pending_pairs_per_worker=capacity * 4, workers=workers,
	};
	description.default_pose_context = {};
	testing.expect_value(t, sim.simulation_create(scene.simulation, &description).status, sim.Physics_Status.Ok);

	registry: ^sim.Shape_Registry = &scene.simulation.shapes;
	status: sim.Physics_Status;
	sphere: sim.Sphere = {0.0625};
	capsule: sim.Capsule = {0.0625, 0.125};
	box: sim.Box = {0.0625, 0.125, 0.25};
	triangle: sim.Triangle = {{-0.125, 0, -0.125}, {0.125, 0, -0.125}, {0, 0, 0.125}};
	cylinder: sim.Cylinder = {0.0625, 0.125};
	scene.shapes[0], status = sim.shape_registry_add(registry, sim.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	scene.shapes[1], status = sim.shape_registry_add(registry, sim.CAPSULE_TYPE_ID, &capsule);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	scene.shapes[2], status = sim.shape_registry_add(registry, sim.BOX_TYPE_ID, &box);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	scene.shapes[3], status = sim.shape_registry_add(registry, sim.TRIANGLE_TYPE_ID, &triangle);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	scene.shapes[4], status = sim.shape_registry_add(registry, sim.CYLINDER_TYPE_ID, &cylinder);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	points: [8]math.Vector3 = {
		{-0.125, -0.125, -0.125}, {0.125, -0.125, -0.125}, {0.125, 0.125, -0.125}, {-0.125, 0.125, -0.125},
		{-0.125, -0.125, 0.125}, {0.125, -0.125, 0.125}, {0.125, 0.125, 0.125}, {-0.125, 0.125, 0.125},
	};
	starts: [6]i32 = {0, 4, 8, 12, 16, 20};
	indices: [24]i32 = {0, 3, 2, 1, 4, 5, 6, 7, 0, 4, 7, 3, 1, 2, 6, 5, 0, 1, 5, 4, 3, 7, 6, 2};
	hull: sim.Convex_Hull;
	testing.expect_value(t, sim.convex_hull_create(
		&hull, &points[0], len(points), &starts[0], len(starts), &indices[0], len(indices), &scene.pool,
	), sim.Physics_Status.Ok);
	scene.shapes[5], status = sim.shape_registry_add(registry, sim.CONVEX_HULL_TYPE_ID, &hull);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	children: [2]sim.Compound_Child = {
		{local_position={-0.25, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=scene.shapes[0]},
		{local_position={0.25, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=scene.shapes[2]},
	};
	compound: sim.Compound;
	testing.expect_value(t, sim.compound_create(&compound, &children[0], len(children), &scene.pool), sim.Physics_Status.Ok);
	scene.shapes[6], status = sim.shape_registry_add(registry, sim.COMPOUND_TYPE_ID, &compound);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	big_compound: sim.Big_Compound;
	testing.expect_value(t, sim.big_compound_create(&big_compound, &children[0], len(children), registry, &scene.pool), sim.Physics_Status.Ok);
	scene.shapes[7], status = sim.shape_registry_add(registry, sim.BIG_COMPOUND_TYPE_ID, &big_compound);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	mesh: sim.Mesh;
	testing.expect_value(t, sim.mesh_create(&mesh, &triangle, 1, {1, 1, 1}, &scene.pool), sim.Physics_Status.Ok);
	scene.shapes[8], status = sim.shape_registry_add(registry, sim.MESH_TYPE_ID, &mesh);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	registration: sim.Shape_Type_Registration = {
		size=size_of(Custom_Sphere), alignment=align_of(Custom_Sphere), batch_type=.Convex,
		bounds=custom_bounds, inertia=custom_inertia, ray=custom_ray, support=custom_support,
		sweep_support=custom_support, dispose=sim.shape_no_dispose,
	};
	custom_type: i32;
	custom_type, status = sim.shape_registry_register_custom(registry, registration);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	custom: Custom_Sphere = {0.0625};
	scene.shapes[9], status = sim.shape_registry_add(registry, int(custom_type), &custom);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
}

scene_dispose :: proc(t: ^testing.T, scene: ^Scene)
{
	testing.expect_value(t, sim.simulation_destroy(scene.simulation), sim.Physics_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_return(&scene.pool, &scene.storage), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_dispose(&scene.pool), memory.Memory_Status.Ok);
	testing.expect_value(t, scene.tracker.current_memory_allocated, i64(0));
	mem.tracking_allocator_destroy(&scene.tracker);
}

body_description :: proc "contextless" (shape: sim.Typed_Index) -> sim.Body_Description
{
	return {
		pose={orientation=math.quaternion_identity()},
		local_inertia={inverse_mass=1, inverse_inertia_tensor={1, 0, 1, 0, 0, 1}},
		collidable={shape=shape, minimum_speculative_margin=0.0625, maximum_speculative_margin=0.0625},
		activity={sleep_threshold=0, minimum_timestep_count_under_threshold=255},
	};
}

add_body :: proc(t: ^testing.T, scene: ^Scene, shape: sim.Typed_Index, position: sim.Global_Position) -> sim.Body_Handle
{
	description: sim.Body_Description = body_description(shape);
	handle: sim.Body_Handle;
	status: sim.Physics_Status;
	handle, status = sim.bodies_add(&scene.simulation.bodies, &description);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	testing.expect_value(t, sim.bodies_set_global_position(&scene.simulation.bodies, handle, position), sim.Physics_Status.Ok);
	if sim.typed_index_state(shape) == .Present
	{
		testing.expect_value(t, sim.broad_phase_add_body(&scene.simulation.broad_phase, handle), sim.Physics_Status.Ok);
	}
	return handle;
}

add_static :: proc(t: ^testing.T, scene: ^Scene, shape: sim.Typed_Index, position: sim.Global_Position) -> sim.Static_Handle
{
	description: sim.Static_Description = {pose={orientation=math.quaternion_identity()}, shape=shape};
	handle: sim.Static_Handle;
	status: sim.Physics_Status;
	handle, status = sim.statics_add(&scene.simulation.statics, &description);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	testing.expect_value(t, sim.statics_set_global_position(&scene.simulation.statics, handle, position), sim.Physics_Status.Ok);
	testing.expect_value(t, sim.broad_phase_add_static(&scene.simulation.broad_phase, handle), sim.Physics_Status.Ok);
	return handle;
}

body_bounds :: proc(t: ^testing.T, scene: ^Scene, handle: sim.Body_Handle) -> sim.Global_Bounds
{
	location: sim.Body_Memory_Location;
	status: sim.Physics_Status;
	location, status = sim.bodies_resolve(&scene.simulation.bodies, handle);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	set: ^sim.Body_Set = &scene.simulation.bodies.sets.memory[location.set_index];
	tree: ^sim.Tree = &scene.simulation.broad_phase.active_tree;
	if location.set_index != 0
	{
		tree = &scene.simulation.broad_phase.static_tree;
	}
	bounds: sim.Global_Bounds;
	bounds, status = sim.tree_get_leaf_bounds(tree, int(set.collidables.memory[location.index].broad_phase_index));
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	return bounds;
}

static_bounds :: proc(t: ^testing.T, scene: ^Scene, handle: sim.Static_Handle) -> sim.Global_Bounds
{
	index: int;
	status: sim.Physics_Status;
	index, status = sim.statics_resolve(&scene.simulation.statics, handle);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	bounds: sim.Global_Bounds;
	bounds, status = sim.tree_get_leaf_bounds(
		&scene.simulation.broad_phase.static_tree, int(scene.simulation.statics.statics.memory[index].broad_phase_index),
	);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	return bounds;
}

// all oracle positions/extents in these tests are within 1 Gm and exactly
// representable in f64. this does not reuse the production outward converter
expect_enclosure :: proc(t: ^testing.T, actual: sim.Global_Bounds, position: sim.Global_Position, local: $Bounds)
{
	testing.expect(t, f64(actual.min.x) <= position.x + f64(local.min.x));
	testing.expect(t, f64(actual.min.y) <= position.y + f64(local.min.y));
	testing.expect(t, f64(actual.min.z) <= position.z + f64(local.min.z));
	testing.expect(t, f64(actual.max.x) >= position.x + f64(local.max.x));
	testing.expect(t, f64(actual.max.y) >= position.y + f64(local.max.y));
	testing.expect(t, f64(actual.max.z) >= position.z + f64(local.max.z));
}

local_bounds :: proc(t: ^testing.T, scene: ^Scene, shape: sim.Typed_Index, orientation: math.Quaternion) -> sim.Shape_Bounds
{
	bounds: sim.Shape_Bounds;
	status: sim.Physics_Status;
	bounds, status = sim.shape_registry_compute_bounds(&scene.simulation.shapes, shape, orientation);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	return bounds;
}

expect_body_geometry :: proc(t: ^testing.T, scene: ^Scene, handle: sim.Body_Handle)
{
	location: sim.Body_Memory_Location;
	location, _ = sim.bodies_resolve(&scene.simulation.bodies, handle);
	set: ^sim.Body_Set = &scene.simulation.bodies.sets.memory[location.set_index];
	local: sim.Shape_Bounds = local_bounds(t, scene, set.collidables.memory[location.index].shape,
		set.dynamics_state.memory[location.index].motion.pose.orientation);
	expect_enclosure(t, body_bounds(t, scene, handle), set.global_positions.memory[location.index], math.Bounding_Box{min=local.min, max=local.max});
	expect_precise_enclosure(t, body_precise_bounds(t, scene, handle), set.global_positions.memory[location.index], math.Bounding_Box{min=local.min, max=local.max});
}

sleep_body :: proc(t: ^testing.T, scene: ^Scene, handle: sim.Body_Handle, dispatcher: ^threading.Thread_Dispatcher_Boundary = nil)
{
	location: sim.Body_Memory_Location;
	location, _ = sim.bodies_resolve(&scene.simulation.bodies, handle);
	scene.simulation.bodies.sets.memory[location.set_index].activity.memory[location.index].sleep_candidate = .Candidate;
	sleeper: ^sim.Island_Sleeper = &scene.simulation.sleeper;
	testing.expect_value(t, sim.island_scaffold_clear(&sleeper.scaffold), sim.Physics_Status.Ok);
	bodies, constraints: int;
	state: sim.Reference_State;
	status: sim.Physics_Status;
	bodies, constraints, state, status = sim.island_sleeper_build_island(sleeper, &sleeper.scaffold, handle);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	testing.expect_value(t, state, sim.Reference_State.Present);
	testing.expect_value(t, sim.island_sleeper_sleep_island(sleeper, &sleeper.scaffold, bodies, constraints, dispatcher), sim.Physics_Status.Ok);
}
