package destruction_prefractured

import "core:mem"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

case_create :: proc (
	c: ^Case, scene: Scene = .Free, workers: i32 = 1,
	allocator: mem.Allocator = context.allocator,
) -> physics.Status
{
	if c.state != .Empty || (scene != .Free && scene != .Fixed) || workers <= 0
	{
		return .Invalid_Argument;
	}
	c^ = {state=.Building, scene=scene, observer={backing=allocator},
		original_body=physics.body_handle_invalid(), floor=physics.static_handle_invalid()};
	start: Phase_Start = case_phase_begin(c);
	defer case_phase_end(c, .Setup, start);
	observed: mem.Allocator = {procedure=case_allocator, data=&c.observer};
	status: physics.Status = cooking.cooking_context_init_with_allocator(&c.ctx, observed, 128);
	if status != .Ok
	{
		return case_failure(c, "cooking context", int(status));
	}
	points: [8]physics.Vector3;
	for index: int = 0; index < 8; index += 1
	{
		points[index] = {f32(index & 1) - 0.5, f32((index >> 1) & 1) - 0.5, f32((index >> 2) & 1) - 0.5};
	}
	c.hull, status = cooking.cook_hull(&c.ctx, points[:]);
	if status != .Ok
	{
		return case_failure(c, "cook hull", int(status));
	}
	chunks: [3]destruction.Chunk;
	for index: int = 0; index < 3; index += 1
	{
		chunks[index] = {local_pose=physics.pose({f32(index - 1) * 1.1, 0, 0}), mass=1,
			material=physics.material_default(), parent=destruction.CHUNK_ID_NONE, support=.Support};
	}
	if scene == .Fixed
	{
		chunks[0].anchor = .World;
	}
	bonds: [2]destruction.Bond = {
		{a=0, b=1, normal={1, 0, 0}, centroid={-0.55, 0, 0}, area=1, strength=1},
		{a=1, b=2, normal={1, 0, 0}, centroid={0.55, 0, 0}, area=1, strength=1},
	};
	slots: [1]^cooking.Cooked_Hull = {&c.hull};
	asset_status: destruction.Asset_Status;
	c.asset, asset_status = destruction.asset_create(&c.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=slots[:]});
	if asset_status != .Ok
	{
		return case_failure(c, "asset", int(asset_status));
	}
	instance_status: destruction.Instance_Status;
	c.id, instance_status = destruction.instance_reserve(c.instances[:], 0, &c.ctx, &c.asset);
	if instance_status != .Ok
	{
		return case_failure(c, "instance", int(instance_status));
	}
	split_status: destruction.Split_Status;
	c.mass_data, split_status = destruction.split_mass_prepare(&c.asset, c.mass_backing[:]);
	if split_status != .Ok
	{
		return case_failure(c, "mass", int(split_status));
	}
	damage_status: destruction.Damage_Status;
	c.queue, damage_status = destruction.damage_queue_bind(c.instances[:], c.ring[:]);
	if damage_status != .Ok
	{
		return case_failure(c, "queue", int(damage_status));
	}
	c.graph = {chunk_capacity=3, visited=c.visited[:], members=c.graph_members[:], changes=c.changes[:]};
	c.workspace = {children=c.plan_children[:], members=c.plan_members[:], pieces=c.pieces[:]};
	status = physics.buffer_pool_init_with_allocator(&c.pool, observed, 128, 1);
	if status != .Ok
	{
		return case_failure(c, "pool", int(status));
	}
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {0, -10, 0};
	description.threading.worker_count = workers;
	description.allocator = observed;
	description.capacity.shapes_per_type = 4;
	status = physics.world_init_with_pool_and_allocation_scope(&c.world, description, &c.pool, .All_Owned);
	if status != .Ok
	{
		return case_failure(c, "world", int(status));
	}
	c.original_hull, status = physics.shape_import_convex_hull(&c.world, &c.hull.hull);
	if status != .Ok
	{
		return case_failure(c, "source hull", int(status));
	}
	children: [3]physics.Compound_Child;
	for chunk, index in chunks
	{
		children[index] = physics.compound_child(c.original_hull, chunk.local_pose);
	}
	c.original_shape, status = physics.shape_import_compound(&c.world, children[:]);
	if status != .Ok
	{
		return case_failure(c, "source compound", int(status));
	}
	mass: physics.Compound_Mass_Properties;
	mass, status = physics.compound_mass_properties_precomputed(c.mass_backing[:]);
	if status != .Ok
	{
		return case_failure(c, "source inertia", int(status));
	}
	parent: physics.Body_State = physics.body_dynamic(c.original_shape, mass.inertia, physics.pose({0, 4, 0}),
		physics.velocity({0.4, 0, 0}, {0, 0, 0.05}), physics.body_activity(-1, 255));
	if scene == .Fixed
	{
		parent.local_inertia = {};
		parent.velocity = {};
	}
	c.original_body, status = physics.body_add(&c.world, parent);
	if status != .Ok
	{
		return case_failure(c, "source body", int(status));
	}
	c.floor_shape, status = physics.shape_add(&c.world, physics.box(100, 1, 100));
	if status != .Ok
	{
		return case_failure(c, "floor shape", int(status));
	}
	c.floor, status = physics.static_add(&c.world, physics.static_body(c.floor_shape, physics.pose({0, -0.5, 0})), .None);
	if status != .Ok
	{
		return case_failure(c, "floor", int(status));
	}
	stage_status: destruction.Staging_Status;
	c.cache, stage_status = destruction.shape_cache_bind(&c.world, &c.asset, c.cache_handles[:]);
	if stage_status != .Ok
	{
		return case_failure(c, "shape cache", int(stage_status));
	}
	c.stage = {bodies=c.stage_bodies[:], shapes=c.stage_shapes[:], new_slots=c.stage_slots[:], children=c.stage_children[:]};
	commit_status: destruction.Commit_Status;
	c.mapping, commit_status = destruction.body_map_bind(&c.world, c.instances[:], c.id, c.map_entries[:]);
	if commit_status != .Ok
	{
		return case_failure(c, "body map", int(commit_status));
	}
	commit_status = destruction.body_map_attach(&c.world, &c.mapping, c.instances[:], 0, c.original_body);
	if commit_status != .Ok
	{
		return case_failure(c, "source association", int(commit_status));
	}
	c.transaction.handles = c.added_handles[:];
	c.output = {events=c.events[:], fragments=c.fragments[:]};
	status = physics.contact_user_table_init(&c.users, 16, 4, observed);
	if status != .Ok
	{
		return case_failure(c, "contact users", int(status));
	}
	c.contact_owners += {.Users};
	status = physics.contact_tracker_init(&c.tracker, 32, observed);
	if status != .Ok
	{
		return case_failure(c, "contact tracker", int(status));
	}
	c.contact_owners += {.Tracker};
	status = physics.contact_tracker_bind(&c.tracker, &c.world, &c.users);
	if status != .Ok
	{
		return case_failure(c, "contact binding", int(status));
	}
	status = physics.contact_user_set_body(&c.users, c.original_body, SOURCE_USER);
	if status != .Ok
	{
		return case_failure(c, "source user", int(status));
	}
	status = physics.contact_user_set_static(&c.users, c.floor, FLOOR_USER);
	if status != .Ok
	{
		return case_failure(c, "floor user", int(status));
	}
	c.route.instance = c.id;
	c.route.world = &c.world;
	contact_status: destruction.Contact_Damage_Status;
	c.adapter, contact_status = destruction.contact_damage_bind(&c.tracker, &c.queue, c.contact_commands[:], case_contact_law, &c.route);
	if contact_status != .Ok
	{
		return case_failure(c, "damage adapter", int(contact_status));
	}
	c.state = .Ready;
	return .Ok;
}

// one complete source group for this authored chain. on failure stop the case
// and clean up, rather than replaying already accepted damage or graph changes
