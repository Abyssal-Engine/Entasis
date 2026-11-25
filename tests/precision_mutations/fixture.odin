package precision_mutations_tests

import memory "entasis:memory"

import "core:mem"
import "core:os"
import "core:testing"
import physics "entasis:physics"
import sim "entasis:internal/simulation"

Scene :: struct
{
	tracker: mem.Tracking_Allocator,
	pool: memory.Buffer_Pool,
	world: physics.World,
	simulation: ^sim.Simulation,
	sphere, box: physics.Shape_Handle,
}

scene_initialize :: proc(t: ^testing.T, scene: ^Scene, capacity: i32 = 32, substeps: i32 = 1, workers: i32 = 1,
	allocation: mem.Allocator = {}, block_size: int = 4096)
{
	mem.tracking_allocator_init(&scene.tracker, os.heap_allocator(), os.heap_allocator());
	backing: mem.Allocator = allocation;
	if backing.procedure == nil
	{
		backing = mem.tracking_allocator(&scene.tracker);
	}
	testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(
		&scene.pool, backing, block_size,
	), memory.Memory_Status.Ok);
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	description.damping = {};
	description.allocator = backing;
	description.capacity = {
		bodies=capacity, statics=capacity, inactive_body_sets=capacity, shapes_per_type=16,
		constraints=capacity * 4, initial_constraints_per_type_batch=16, minimum_constraints_per_body=8,
		broad_phase_candidates=capacity * 8, pairs=capacity * 8, inactive_pairs=capacity * 8,
		pending_pairs_per_worker=capacity * 4,
	};
	description.solve.substeps = substeps;
	description.threading.worker_count = workers;
	testing.expect_value(t, physics.world_init_with_pool_and_allocation_scope(&scene.world, description, &scene.pool, .All_Owned), physics.Status.Ok);
	status: physics.Status;
	scene.simulation, status = physics.world_borrow_simulation(&scene.world);
	testing.expect_value(t, status, physics.Status.Ok);
	scene.sphere, status = physics.shape_add(&scene.world, physics.sphere(0.5));
	testing.expect_value(t, status, physics.Status.Ok);
	scene.box, status = physics.shape_add(&scene.world, physics.box(1, 1, 1));
	testing.expect_value(t, status, physics.Status.Ok);
}

scene_dispose :: proc(t: ^testing.T, scene: ^Scene)
{
	testing.expect_value(t, physics.world_destroy(&scene.world), physics.Status.Ok);
	testing.expect_value(t, memory.buffer_pool_dispose(&scene.pool), memory.Memory_Status.Ok);
	testing.expect_value(t, scene.tracker.current_memory_allocated, i64(0));
	mem.tracking_allocator_destroy(&scene.tracker);
}

body_description :: proc(shape: physics.Shape_Handle) -> physics.Body_Description
{
	return physics.body_dynamic(shape, {inverse_mass=1, inverse_inertia_tensor={1, 0, 1, 0, 0, 1}},
		physics.pose(), {}, physics.body_activity(-1, 255));
}

add_body :: proc(t: ^testing.T, scene: ^Scene, position: physics.Global_Position, shape: physics.Shape_Handle) -> physics.Body_Handle
{
	handle: physics.Body_Handle;
	status: physics.Status;
	handle, status = physics.body_add_global(&scene.world, body_description(shape), position);
	testing.expect_value(t, status, physics.Status.Ok);
	return handle;
}

add_static :: proc(t: ^testing.T, scene: ^Scene, position: physics.Global_Position) -> physics.Static_Handle
{
	handle: physics.Static_Handle;
	status: physics.Status;
	handle, status = physics.static_add_global(&scene.world, physics.static_body(scene.sphere, physics.pose()), position, .None);
	testing.expect_value(t, status, physics.Status.Ok);
	return handle;
}

expect_body_position :: proc(t: ^testing.T, scene: ^Scene, handle: physics.Body_Handle, expected: physics.Global_Position)
{
	pose: physics.Global_Pose;
	status: physics.Status;
	pose, status = physics.body_get_global_pose(&scene.world, handle);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, pose.position, expected);
	state: physics.Body_State;
	state, status = physics.body_get(&scene.world, handle);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, state.pose.position, physics.Vector3{f32(expected.x), f32(expected.y), f32(expected.z)});
}

expect_static_position :: proc(t: ^testing.T, scene: ^Scene, handle: physics.Static_Handle, expected: physics.Global_Position)
{
	pose: physics.Global_Pose;
	status: physics.Status;
	pose, status = physics.static_get_global_pose(&scene.world, handle);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, pose.position, expected);
	state: physics.Static_State;
	state, status = physics.static_get(&scene.world, handle);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, state.pose.position, physics.Vector3{f32(expected.x), f32(expected.y), f32(expected.z)});
}

sleep_body :: proc(t: ^testing.T, scene: ^Scene, body: physics.Body_Handle)
{
	handles: [1]physics.Body_Handle = {body};
	testing.expect_value(t, physics.bodies_sleep_group(&scene.world, handles[:]), physics.Status.Ok);
	testing.expect(t, scene.simulation.bodies.handle_to_location.memory[body.value].set_index > 0);
}
