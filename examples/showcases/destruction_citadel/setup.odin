// cold geometry, physics and contact storage for the eight solid roots
package destruction_citadel

import math "entasis:math"

import "core:mem"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import threading "entasis:threading"

case_create :: proc (c: ^Case, workers: int = 1) -> physics.Status
{
	if c.state != .Empty || workers < 1 || workers > 32
	{
		return .Invalid_Argument;
	}
	when physics.PRECISION_MODE == .Double_Coordinates
	{
		return .Invalid_Argument;
	}
	c^ = {state=.Building, projectile=physics.body_handle_invalid(),
		floor=physics.static_handle_invalid(), impact_root=-1};
	for &parent in c.parents
	{
		parent = physics.body_handle_invalid();
	}
	c.operation = "source cooking context";
	status: physics.Status = cooking.cooking_context_init_with_allocator(&c.source_context, context.allocator, 4096);
	if status != .Ok
	{
		return status;
	}
	c.operation = "architectural geometry";
	for root: int = 0; root < ROOT_COUNT; root += 1
	{
		points: [32]physics.Vector3;
		count: int;
		position: physics.Vector3;
		mass: f32;
		count, position, mass = architecture_points(root, points[:]);
		c.roots[root], status = cooking.cook_hull(&c.source_context, points[:count]);
		if status != .Ok
		{
			return status;
		}
		c.nodes[root] = {root=root, parent=-1, source=&c.roots[root], mass=mass,
			token={object=u64(root + 1), generation=1, revision=1}, body=physics.body_handle_invalid()};
		c.initial_poses[root] = physics.pose(math.vector3_add(position, c.roots[root].center));
		c.root_cut_depth[root] = 3;
	}
	c.node_count = ROOT_COUNT;
	c.current_leaf_count = ROOT_COUNT;
	c.operation = "world pool";
	status = physics.buffer_pool_init_with_allocator(&c.pool, context.allocator, 4096, 1);
	if status != .Ok
	{
		return status;
	}
	c.description = physics.world_description_default();
	c.description.allocator = context.allocator;
	c.description.gravity = {0, -9.81, 0};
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
	c.description.capacity = {bodies=MAX_BODIES + 2, statics=1, inactive_body_sets=8,
		shapes_per_type=ROOT_COUNT + MAX_BODIES + 4, constraints=MAX_BODIES * 12,
		initial_constraints_per_type_batch=32, minimum_constraints_per_body=4,
		broad_phase_candidates=MAX_PAIRS, pairs=MAX_PAIRS, collision_child_pairs=64,
		inactive_pairs=MAX_PAIRS, pending_pairs_per_worker=MAX_PAIRS};
	c.operation = "native world";
	status = physics.world_init_with_pool_and_allocation_scope(&c.world, c.description, &c.pool, .All_Owned);
	if status != .Ok
	{
		return status;
	}
	if destruction.session_init(&c.session, {world=&c.world, dispatcher=dispatcher, worker_count=workers,
		allocator=context.allocator, jobs_per_worker=MAX_CUTS, bytes_per_worker=64 << 20}) != .Ok ||
		destruction.session_reserve(&c.session, ROOT_COUNT + 2, 1, int(c.description.capacity.bodies)) != .Ok
	{
		return .Capacity_Missing;
	}
	c.floor_shape, status = physics.shape_add(&c.world, physics.box(160, 2, 160));
	if status == .Ok
	{
		c.floor, status = physics.static_add(&c.world, physics.static_body(c.floor_shape, physics.pose({0, -1, 0})), .None);
	}
	if status != .Ok
	{
		return status;
	}
	for root: int = 0; root < ROOT_COUNT; root += 1
	{
		c.operation = "solid root registration";
		c.original_shapes[root], status = physics.shape_import_convex_hull(&c.world, &c.roots[root].hull);
		if status != .Ok
		{
			return status;
		}
		inertia: physics.Body_Inertia;
		inertia, status = physics.shape_registered_inertia(&c.world, c.original_shapes[root], c.nodes[root].mass);
		if status != .Ok
		{
			return status;
		}
		c.parents[root], status = physics.body_add(&c.world, physics.body_dynamic(c.original_shapes[root], inertia,
			c.initial_poses[root], {}, physics.body_activity(0.01, 64)));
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
		c.nodes[root].body, c.nodes[root].token, c.nodes[root].face_kinds = c.parents[root], token, geometry.faces;
	}
	// settle the physical stack before the visible projectile is introduced
	c.operation = "initial stack settling";
	for step: int = 0; step < 120; step += 1
	{
		status = physics.world_step(&c.world, TIMESTEP);
		if status != .Ok
		{
			return status;
		}
	}
	for root: int = 0; root < ROOT_COUNT; root += 1
	{
		body: physics.Body_State;
		body, status = physics.body_get(&c.world, c.parents[root]);
		if status != .Ok
		{
			return status;
		}
		c.initial_poses[root] = body.pose;
	}
	c.operation = "projectile";
	sphere: physics.Sphere = physics.sphere(1.5);
	c.projectile_shape, status = physics.shape_add(&c.world, sphere);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_inertia(sphere, 650);
	if status != .Ok
	{
		return status;
	}
	c.projectile, status = physics.body_add(&c.world, physics.body_dynamic(c.projectile_shape, inertia,
		physics.pose({-7, 5, -43}), physics.velocity({0, 4.3, 42}), physics.body_activity(-1, 255)));
	if status != .Ok
	{
		return status;
	}
	c.operation = "contact ownership";
	// keep the exact bounded snapshot off the caller's stack. this backing is
	// allocated once and never grows or moves while the tracker is bound
	c.snapshot_allocator = c.pool.allocator;
	allocation: mem.Allocator_Error;
	c.contact_events, allocation = make([]physics.Contact_Event, 2 * MAX_PAIRS, allocator=c.snapshot_allocator);
	if allocation != nil
	{
		return .Capacity_Missing;
	}
	status = physics.contact_user_table_init(&c.users, MAX_BODIES + 2, 1, context.allocator);
	if status != .Ok
	{
		return status;
	}
	c.contact_owners += {.Users};
	status = physics.contact_tracker_init(&c.tracker, MAX_PAIRS, context.allocator);
	if status != .Ok
	{
		return status;
	}
	c.contact_owners += {.Tracker};
	status = physics.contact_tracker_bind(&c.tracker, &c.world, &c.users);
	if status != .Ok
	{
		return status;
	}
	for root: int = 0; root < ROOT_COUNT; root += 1
	{
		status = physics.contact_user_set_body(&c.users, c.parents[root], NODE_USER_BASE + u64(root));
		if status != .Ok
		{
			return status;
		}
	}
	status = physics.contact_user_set_body(&c.users, c.projectile, PROJECTILE_USER);
	if status == .Ok
	{
		status = physics.contact_user_set_static(&c.users, c.floor, FLOOR_USER);
	}
	if status != .Ok
	{
		return status;
	}
	case_publish_bodies(c);
	c.state = .Ready;
	c.operation = "ready";
	return .Ok;
}
