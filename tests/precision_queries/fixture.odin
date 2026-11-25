package precision_queries_tests

import math "entasis:math"
import memory "entasis:memory"

import "core:mem"
import "core:os"
import "core:testing"
import physics "entasis:physics"
import sim "entasis:internal/simulation"

Shape_Kind :: enum u8
{
	Sphere,
	Capsule,
	Box,
	Triangle,
	Cylinder,
	Hull,
	Compound,
	Big_Compound,
	Mesh,
}

Scene :: struct
{
	tracker: mem.Tracking_Allocator,
	pool: memory.Buffer_Pool,
	world: physics.World,
	query: physics.Query_Context,
	simulation: ^sim.Simulation,
}

scene_initialize :: proc(t: ^testing.T, scene: ^Scene, capacity: i32 = 128)
{
	mem.tracking_allocator_init(&scene.tracker, os.heap_allocator(), os.heap_allocator());
	testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(
		&scene.pool, mem.tracking_allocator(&scene.tracker), 4096,
	), memory.Memory_Status.Ok);
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	description.allocator = mem.tracking_allocator(&scene.tracker);
	description.capacity = {
		bodies=capacity, statics=capacity, inactive_body_sets=capacity, shapes_per_type=16,
		constraints=capacity * 4, initial_constraints_per_type_batch=16, minimum_constraints_per_body=8,
		broad_phase_candidates=capacity * 8, pairs=capacity * 8, inactive_pairs=capacity * 8,
		pending_pairs_per_worker=capacity * 4,
	};
	testing.expect_value(t, physics.world_init_with_pool_and_allocation_scope(&scene.world, description, &scene.pool, .All_Owned), physics.Status.Ok);
	status: sim.Physics_Status;
	scene.simulation, status = physics.world_borrow_simulation(&scene.world);
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	testing.expect_value(t, physics.query_context_init(&scene.query, &scene.world), physics.Status.Ok);
}

scene_dispose :: proc(t: ^testing.T, scene: ^Scene)
{
	testing.expect_value(t, physics.query_context_destroy(&scene.query), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&scene.world), physics.Status.Ok);
	testing.expect_value(t, memory.buffer_pool_dispose(&scene.pool), memory.Memory_Status.Ok);
	testing.expect_value(t, scene.tracker.current_memory_allocated, i64(0));
	mem.tracking_allocator_destroy(&scene.tracker);
}

add_shape :: proc(t: ^testing.T, scene: ^Scene, kind: Shape_Kind) -> sim.Typed_Index
{
	registry: ^sim.Shape_Registry = &scene.simulation.shapes;
	shape: sim.Typed_Index;
	status: sim.Physics_Status;
	switch kind
	{
	case .Sphere:
		value: sim.Sphere = {0.5};
		shape, status = sim.shape_registry_add(registry, sim.SPHERE_TYPE_ID, &value);
	case .Capsule:
		value: sim.Capsule = {0.5, 0.25};
		shape, status = sim.shape_registry_add(registry, sim.CAPSULE_TYPE_ID, &value);
	case .Box:
		value: sim.Box = {0.5, 0.5, 0.5};
		shape, status = sim.shape_registry_add(registry, sim.BOX_TYPE_ID, &value);
	case .Triangle:
		value: sim.Triangle = {{-1, 0, -1}, {1, 0, -1}, {-1, 0, 1}};
		shape, status = sim.shape_registry_add(registry, sim.TRIANGLE_TYPE_ID, &value);
	case .Cylinder:
		value: sim.Cylinder = {0.5, 0.5};
		shape, status = sim.shape_registry_add(registry, sim.CYLINDER_TYPE_ID, &value);
	case .Hull:
		points: [8]math.Vector3 = {
			{-0.5, -0.5, -0.5}, {0.5, -0.5, -0.5}, {0.5, 0.5, -0.5}, {-0.5, 0.5, -0.5},
			{-0.5, -0.5, 0.5}, {0.5, -0.5, 0.5}, {0.5, 0.5, 0.5}, {-0.5, 0.5, 0.5},
		};
		starts: [6]i32 = {0, 4, 8, 12, 16, 20};
		indices: [24]i32 = {0, 3, 2, 1, 4, 5, 6, 7, 0, 4, 7, 3, 1, 2, 6, 5, 0, 1, 5, 4, 3, 7, 6, 2};
		value: sim.Convex_Hull;
		testing.expect_value(t, sim.convex_hull_create(
			&value, &points[0], len(points), &starts[0], len(starts), &indices[0], len(indices), &scene.pool,
		), sim.Physics_Status.Ok);
		shape, status = sim.shape_registry_add(registry, sim.CONVEX_HULL_TYPE_ID, &value);
	case .Compound, .Big_Compound:
		leaf: sim.Typed_Index = add_shape(t, scene, .Sphere);
		children: [2]sim.Compound_Child = {
			{local_position={-0.5, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=leaf},
			{local_position={0.5, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=leaf},
		};
		if kind == .Compound
		{
			value: sim.Compound;
			testing.expect_value(t, sim.compound_create(&value, &children[0], len(children), &scene.pool), sim.Physics_Status.Ok);
			shape, status = sim.shape_registry_add(registry, sim.COMPOUND_TYPE_ID, &value);
		}
		else
		{
			value: sim.Big_Compound;
			testing.expect_value(t, sim.big_compound_create(&value, &children[0], len(children), registry, &scene.pool), sim.Physics_Status.Ok);
			shape, status = sim.shape_registry_add(registry, sim.BIG_COMPOUND_TYPE_ID, &value);
		}
	case .Mesh:
		triangles: [2]sim.Triangle = {
			{{-1, 0, -1}, {1, 0, -1}, {-1, 0, 1}},
			{{1, 0, -1}, {1, 0, 1}, {-1, 0, 1}},
		};
		value: sim.Mesh;
		testing.expect_value(t, sim.mesh_create(&value, &triangles[0], len(triangles), {1, 1, 1}, &scene.pool), sim.Physics_Status.Ok);
		shape, status = sim.shape_registry_add(registry, sim.MESH_TYPE_ID, &value);
	}
	testing.expect_value(t, status, sim.Physics_Status.Ok);
	return shape;
}

add_body :: proc(t: ^testing.T, scene: ^Scene, shape: sim.Typed_Index, position: sim.Global_Position,
	mobility: sim.Body_Mobility = .Dynamic) -> sim.Body_Handle
{
	description: sim.Body_Description = {
		pose={orientation=math.quaternion_identity()},
		local_inertia={inverse_mass=1, inverse_inertia_tensor={1, 0, 1, 0, 0, 1}},
		collidable={shape=shape},
		activity={sleep_threshold=0, minimum_timestep_count_under_threshold=255},
	};
	if mobility == .Kinematic
	{
		description.local_inertia = {};
	}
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

expect_position :: proc(t: ^testing.T, actual, expected: sim.Global_Position, tolerance: f64 = 0.000002)
{
	testing.expectf(t, abs(actual.x - expected.x) <= tolerance && abs(actual.y - expected.y) <= tolerance && abs(actual.z - expected.z) <= tolerance,
		"actual %v expected %v tolerance %v", actual, expected, tolerance);
}

translated_segment :: proc "contextless" (segment: sim.World_Precision_Segment, offset: sim.Global_Position) -> sim.World_Precision_Segment
{
	return {
		start={segment.start.x + offset.x, segment.start.y + offset.y, segment.start.z + offset.z},
		end={segment.end.x + offset.x, segment.end.y + offset.y, segment.end.z + offset.z},
	};
}

sleep_body :: proc(t: ^testing.T, scene: ^Scene, handle: physics.Body_Handle)
{
	testing.expect_value(t, physics.bodies_sleep_group(&scene.world, []physics.Body_Handle{handle}), physics.Status.Ok);
}
