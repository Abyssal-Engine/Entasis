// cold setup owns sampled sphere cooking, native registrations and reservations
package destruction_slice

import math "entasis:math"
import memory "entasis:memory"

import core_math "core:math"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import threading "entasis:threading"

case_create :: proc (c: ^Case, workers: int = 1, fragment_collider: Fragment_Collider = .Mesh) -> physics.Status
{
	if c.state != .Empty || workers < 1 || workers > 32
	{
		return .Invalid_Argument;
	}
	when physics.PRECISION_MODE == .Double_Coordinates
	{
		return .Invalid_Argument;
	}
	c^ = {state=.Building, fragment_collider=fragment_collider, floor=physics.body_handle_invalid(),
		floor_shape=physics.shape_handle_invalid(), latest_cut_parent=-1, pending_node=-1};
	for &parent in c.parents
	{
		parent = physics.body_handle_invalid();
	}
	for &shape in c.original_shapes
	{
		shape = physics.shape_handle_invalid();
	}
	c.operation = "source cooking context";
	status: physics.Status = cooking.cooking_context_init_with_allocator(&c.source_context, context.allocator, 4096);
	if status != .Ok
	{
		return status;
	}
	memory_status: memory.Memory_Status = memory.buffer_pool_initialize_with_allocator(&c.storage_pool, context.allocator, 4096);
	if memory_status != .Ok
	{
		return .Capacity_Missing;
	}
	points: [98]physics.Vector3;
	for ring: int = 0; ring < 6; ring += 1
	{
		latitude: f64 = core_math.PI * f64(ring + 1) / 7;
		for vertex: int = 0; vertex < 16; vertex += 1
		{
			longitude: f64 = 2 * core_math.PI * f64(vertex) / 16;
			points[ring * 16 + vertex] = {f32(0.95 * core_math.sin(latitude) * core_math.cos(longitude)),
				f32(0.95 * core_math.cos(latitude)), f32(0.95 * core_math.sin(latitude) * core_math.sin(longitude))};
		}
	}
	points[96], points[97] = {0, 0.95, 0}, {0, -0.95, 0};
	c.operation = "source hulls";
	for root: int = 0; root < ROOT_COUNT; root += 1
	{
		c.roots[root], status = cooking.cook_hull(&c.source_context, points[:]);
		if status != .Ok
		{
			return status;
		}
	}
	c.node_count = ROOT_COUNT;
	c.operation = "world pool";
	status = physics.buffer_pool_init_with_allocator(&c.pool, context.allocator, 4096, 1);
	if status != .Ok
	{
		return status;
	}
	c.description = physics.world_description_default();
	c.description.allocator = context.allocator;
	c.description.gravity = {};
	c.description.threading.worker_count = i32(workers);
	dispatcher: ^threading.Thread_Dispatcher;
	if workers > 1
	{
		if threading.thread_dispatcher_initialize_with_allocator(&c.dispatcher, workers, context.allocator, 4096) != .Ok
		{
			return .Capacity_Missing;
		}
		dispatcher = &c.dispatcher;
		c.description.threading.external_dispatcher = &dispatcher.boundary;
	}
	c.description.solve.substeps = 4;
	c.description.solve.velocity_iterations = 1;
	initial: i32 = 1;
	for initial < ROOT_COUNT+3
	{
		initial *= 2;
	}
	pairs: i32 = initial*16;
	c.description.capacity = {bodies=initial, statics=1, inactive_body_sets=8,
		shapes_per_type=initial, constraints=initial*12,
		initial_constraints_per_type_batch=32, minimum_constraints_per_body=4,
		broad_phase_candidates=pairs, pairs=pairs, collision_child_pairs=64,
		inactive_pairs=pairs, pending_pairs_per_worker=pairs};
	c.operation = "native world";
	status = physics.world_init_with_pool_and_allocation_scope(&c.world, c.description, &c.pool, .All_Owned);
	if status != .Ok
	{
		return status;
	}
	if destruction.session_init(&c.session, {world=&c.world, dispatcher=dispatcher, worker_count=workers,
		allocator=context.allocator, jobs_per_worker=max(int), bytes_per_worker=max(u64)}) != .Ok ||
		destruction.session_reserve(&c.session, ROOT_COUNT + 2, 1, int(c.description.capacity.bodies)) != .Ok
	{
		return .Capacity_Missing;
	}
	c.floor_shape, status = physics.shape_add(&c.world, physics.box(12, 0.4, 4));
	if status == .Ok
	{
		c.floor, status = physics.body_add(&c.world, physics.body_kinematic(c.floor_shape,
			physics.pose(), {}, physics.body_activity(-1)));
	}
	if status != .Ok
	{
		return status;
	}
	orientation: physics.Quaternion = math.quaternion_identity();
	for root: int = 0; root < ROOT_COUNT; root += 1
	{
		c.original_shapes[root], status = physics.shape_import_convex_hull(&c.world, &c.roots[root].hull);
		if status != .Ok
		{
			return status;
		}
		inertia: physics.Body_Inertia;
		inertia, status = physics.shape_registered_inertia(&c.world, c.original_shapes[root], ROOT_MASS);
		if status != .Ok
		{
			return status;
		}
		position: physics.Vector3 = {f32(root % 3) * 3 - 3, f32(root / 3) * 3 + 2, 0};
		center: physics.Vector3 = c.roots[root].center;
		position = math.vector3_add(position, center);
		c.parents[root], status = physics.body_add(&c.world, physics.body_dynamic(c.original_shapes[root],
			inertia, physics.pose(position, orientation), {}, physics.body_activity(-1)));
		if status != .Ok
		{
			return status;
		}
		token: destruction.Fracture_Token;
		registration_status: destruction.Session_Status;
		token, registration_status = destruction.session_register(&c.session, {geometry=&c.roots[root],
			body=c.parents[root], ownership=.Borrowed, material=physics.material_default(), application=u64(root)});
		if registration_status != .Ok
		{
			return .Capacity_Missing;
		}
		geometry: destruction.Session_Geometry;
		geometry, _ = destruction.session_geometry(&c.session, token);
		c.root_nodes[root] = {root=root, parent=-1, pending_next=-1, source=geometry.hull,
			mass=geometry.mass, face_kinds=geometry.faces, body=c.parents[root],
			root_offset=c.roots[root].center, token=token};
	}
	c.initial_bodies[0] = c.floor;
	for parent, index in c.parents
	{
		c.initial_bodies[index+1] = parent;
	}
	c.body_count = ROOT_COUNT+1;
	c.state = .Ready;
	c.operation = "ready";
	return case_check(c);
}
