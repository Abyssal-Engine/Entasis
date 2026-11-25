package destruction_connectivity

import memory "entasis:memory"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import threading "entasis:threading"
import assets "entasis_examples:showcases/destruction_assets"

case_create :: proc(c: ^Case, workers: int = 1, budget_bytes: u64 = max(u64)) -> physics.Status
{
	if c.state != .Empty || workers < 1 || workers > 32
	{
		return .Invalid_Argument;
	}
	c.state, c.operation = .Building, "bridge masonry cooking";
	context.allocator = assets.fracture_allocator_init(&c.allocator, context.allocator, budget_bytes);
	c.contact_allocator = context.allocator;
	c.member_count, c.bond_count = CHUNK_COUNT, assets.BRIDGE_BOND_COUNT;
	body_capacity: int = PROJECTILE_COUNT + 2;
	if case_reserve_rows(c, &c.rows, c.member_count, c.bond_count) != .Ok ||
		case_grow_span(c, &c.motions, body_capacity) != .Ok ||
		case_grow_span(c, &c.commands, c.bond_count) != .Ok
	{
		return .Capacity_Missing;
	}
	status: physics.Status = cooking.cooking_context_init_with_allocator(&c.cooking_context, context.allocator, 128);
	if status != .Ok
	{
		return status;
	}
	points: [len(assets.BRIDGE_HULL_POINTS)]physics.Vector3 = assets.BRIDGE_HULL_POINTS;
	ranges: [assets.BRIDGE_HULL_COUNT]assets.Bridge_Hull_Range = assets.BRIDGE_HULL_RANGES;
	for span, index in ranges
	{
		c.hulls[index], status = cooking.cook_hull(&c.cooking_context, points[span.first:span.first+span.count]);
		if status != .Ok
		{
			return status;
		}
		c.slots[index] = &c.hulls[index];
	}
	chunks: [CHUNK_COUNT]destruction.Chunk = assets.BRIDGE_CHUNKS;
	for &chunk, index in chunks
	{
		chunk.material = physics.material_default();
		c.member_origins[index] = destruction.Chunk_ID(index);
		chunk.local_pose.position = math.vector3_add(chunk.local_pose.position,
			math.quaternion_transform(c.hulls[chunk.shape_slot].center, chunk.local_pose.orientation));
	}
	bonds: [assets.BRIDGE_BOND_COUNT]destruction.Bond = assets.BRIDGE_BONDS;
	ring_ranges := assets.BRIDGE_INTERFACE_RANGES;
	ring_points := assets.BRIDGE_INTERFACE_POINTS;
	interfaces: [assets.BRIDGE_BOND_COUNT]destruction.Bond_Interface;
	for range, index in ring_ranges
	{
		interfaces[index] = {vertices=ring_points[range.first:range.first+range.count]};
		c.bond_origins[index] = destruction.Bond_ID(index);
	}
	asset_status: destruction.Asset_Status;
	c.operation = "bridge compound asset";
	c.asset, asset_status = destruction.asset_create(&c.cooking_context, {chunks=chunks[:], bonds=bonds[:], shape_slots=c.slots[:]});
	if asset_status != .Ok
	{
		return .Invalid_Description;
	}
	c.current_asset = &c.asset;
	case_support_setup(c, interfaces[:]);
	c.operation = "bridge world and session";
	c.description = physics.world_description_default();
	c.description.allocator = context.allocator;
	status = physics.collision_property_init(&c.properties, body_capacity, STATIC_COUNT, context.allocator);
	if status != .Ok
	{
		return status;
	}
	c.contact_owners += {.Properties};
	c.materials[0] = physics.material_default();
	c.materials[0].friction = assets.BRIDGE_MASONRY_FRICTION;
	c.material_rules = physics.layer_matrix_all();
	c.material_policy = physics.layer_material_policy(&c.properties, &c.material_rules, physics.material_table(c.materials[:]));
	c.description.narrow_callbacks = physics.narrow_policy_layers_materials(&c.material_policy);
	c.description.threading.worker_count = i32(workers);
	dispatcher: ^threading.Thread_Dispatcher;
	if workers > 1
	{
		if threading.thread_dispatcher_initialize_with_allocator(&c.dispatcher, workers, context.allocator, 128) != .Ok
		{
			return .Capacity_Missing;
		}
		dispatcher = &c.dispatcher;
		c.description.threading.external_dispatcher = &dispatcher.boundary;
	}
	c.description.capacity.bodies, c.description.capacity.statics = i32(body_capacity), STATIC_COUNT;
	// the landing bed has 521 children. flush a pair of parent collisions
	// before reserving scratch for the next falling masonry section
	c.description.capacity.pending_pairs_per_worker = 2;
	// native collision scratch is split across workers. one can receive the entire falling span batch
	c.description.capacity.collision_child_pairs *= i32(workers);
	status = physics.buffer_pool_init_with_allocator(&c.world_pool, context.allocator, 4096);
	if status != .Ok
	{
		return status;
	}
	status = physics.world_init_with_pool_and_allocation_scope(&c.world, c.description, &c.world_pool, .All_Owned);
	if status != .Ok
	{
		return status;
	}
	backing: memory.Backing_Budget = {available=budget_bytes};
	if destruction.session_init(&c.session, {world=&c.world, dispatcher=dispatcher, worker_count=workers,
		allocator=context.allocator, jobs_per_worker=int(assets.MEMBER_FRACTURE_LIMITS.fragments), bytes_per_worker=64<<20,
		revision_storage=.Current_Material}) != .Ok ||
		destruction.session_reserve(&c.session, body_capacity, 1, body_capacity, &backing) != .Ok
	{
		return .Capacity_Missing;
	}
	if assets.fracture_live_reserve(&c.live, &c.world_pool, body_capacity) != .Ok
	{
		return .Capacity_Missing;
	}
	session_status: destruction.Session_Status;
	c.root, session_status = destruction.session_create_compound(&c.session,
		{asset=&c.asset, interfaces=interfaces[:], pose=physics.pose(),
			material=physics.material_default(), activity=physics.body_activity(0.01, 64)}, pose_frame=.Asset_Origin);
	if session_status != .Ok
	{
		return .Invalid_Description;
	}
	c.tokens[0], c.token_count = c.root, 1;
	c.body_handles[0], _ = destruction.session_body(&c.session, c.root);
	status = case_refresh_members(c);
	if status != .Ok
	{
		return status;
	}
	c.operation = "bridge static geometry";
	status = case_create_statics(c);
	if status != .Ok
	{
		return status;
	}
	c.operation = "bridge projectile creation";
	status = case_create_projectiles(c);
	if status != .Ok
	{
		return status;
	}
	pairs: int = body_capacity + STATIC_COUNT;
	if case_grow_span(c, &c.contact_events, pairs) != .Ok
	{
		return .Capacity_Missing;
	}
	status = physics.contact_user_table_init(&c.users, body_capacity, STATIC_COUNT, context.allocator);
	if status != .Ok
	{
		return status;
	}
	c.contact_owners += {.Users};
	for projectile, index in c.projectiles
	{
		status = physics.contact_user_set_body(&c.users, projectile.body, PROJECTILE_USER+u64(index));
		if status != .Ok
		{
			return status;
		}
	}
	status = physics.contact_user_set_body(&c.users, c.body_handles[0], 2);
	if status != .Ok
	{
		return status;
	}
	for handle in c.static_handles
	{
		status = physics.contact_user_set_static(&c.users, handle, 1);
		if status != .Ok
		{
			return status;
		}
	}
	status = physics.contact_tracker_init(&c.tracker, pairs, context.allocator);
	if status != .Ok
	{
		return status;
	}
	c.contact_owners += {.Tracker};
	status = physics.contact_tracker_bind(&c.tracker, &c.world, &c.users);
	if status == .Ok
	{
		c.state, c.operation = .Ready, "ready";
	}
	return status;
}

case_create_statics :: proc(c: ^Case) -> physics.Status
{
	proxies: [len(assets.BRIDGE_STATIC_PROXIES)]assets.Bridge_Proxy = assets.BRIDGE_STATIC_PROXIES;
	for group, index in assets.BRIDGE_STATICS
	{
		children: [len(assets.BRIDGE_STATIC_PROXIES)]physics.Compound_Child;
		for &proxy, ordinal in proxies[group.first:group.first+group.count]
		{
			cooked: cooking.Cooked_Hull;
			status: physics.Status;
			cooked, status = cooking.cook_hull(&c.cooking_context, proxy.points[:]);
			if status != .Ok
			{
				return status;
			}
			shape: physics.Shape_Handle;
			shape, status = cooking.cooked_hull_import(&c.world, &cooked);
			position: physics.Vector3 = math.vector3_add(proxy.position, cooked.center);
			cleanup: physics.Status = cooking.cooked_hull_destroy(&cooked);
			if status != .Ok
			{
				return status;
			}
			if cleanup != .Ok
			{
				return cleanup;
			}
			children[ordinal] = physics.compound_child(shape, physics.pose(position));
		}
		shape: physics.Shape_Handle;
		status: physics.Status;
		if group.piece == assets.BRIDGE_BED
		{
			shape, status = physics.shape_import_big_compound(&c.world, children[:group.count]);
		}
		else
		{
			shape, status = physics.shape_import_compound(&c.world, children[:group.count]);
		}
		if status != .Ok
		{
			return status;
		}
		handle: physics.Static_Handle;
		handle, status = physics.static_add(&c.world, physics.static_body(shape, physics.pose({})), .None);
		if status != .Ok
		{
			return status;
		}
		c.static_handles[index], c.static_piece_ids[index] = handle, group.piece;
		status = physics.collision_property_set_static(&c.properties, handle,
			{layer=0, mask=physics.LAYER_MASK_ALL, material_id=0});
		if status != .Ok
		{
			return status;
		}
	}
	c.floor = c.static_handles[assets.BRIDGE_BED];
	return .Ok;
}
