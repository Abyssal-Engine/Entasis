// load saved destruction assets with space for at most 64 hierarchy nodes/slots
// and 256 bonds
package destruction_prefractured

import "core:mem"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

LOADED_NODE_CAPACITY :: 64;
LOADED_BOND_CAPACITY :: 256;

loaded_decode_limits :: proc "contextless" () -> destruction.Asset_Bundle_Decode_Limits
{
	return {chunks=LOADED_NODE_CAPACITY, bonds=LOADED_BOND_CAPACITY, shape_slots=LOADED_NODE_CAPACITY,
		record_bytes=16<<20, live_span_bytes=64<<20, work=200_000_000,
		hull={points=4096, faces=4096, indices=24576, record_bytes=1<<20, live_span_bytes=8<<20, work=100_000_000}};
}

// stable until cleanup finishes. the bundle owns geometry. cache owns imported
// hulls, source_shapes owns original compounds, map owns generated compounds
Loaded_Case :: struct
{
	state: Case_State,
	operation: string,
	ctx: cooking.Cooking_Context,
	bundle: destruction.Loaded_Asset_Bundle,
	instances: [1]destruction.Instance,
	id: destruction.Instance_ID,
	mass: destruction.Split_Mass_Data,
	mass_backing: [LOADED_NODE_CAPACITY]physics.Compound_Mass_Child,
	pool: physics.Buffer_Pool,
	world: physics.World,
	floor: physics.Static_Handle,
	floor_shape: physics.Shape_Handle,
	pending_body: physics.Body_Handle,
	source_shapes: [LOADED_NODE_CAPACITY]physics.Shape_Handle,
	cache: destruction.Shape_Cache,
	cache_handles: [LOADED_NODE_CAPACITY]physics.Shape_Handle,
	mapping: destruction.Body_Map,
	entries: [LOADED_NODE_CAPACITY]destruction.Component_Body,
	stage: destruction.Shape_Stage,
	stage_bodies: [LOADED_NODE_CAPACITY]physics.Body_State,
	stage_shapes: [LOADED_NODE_CAPACITY]physics.Shape_Handle,
	stage_slots: [LOADED_NODE_CAPACITY]i32,
	children: [LOADED_NODE_CAPACITY]physics.Compound_Child,
	physical_children: [LOADED_NODE_CAPACITY]physics.Compound_Mass_Child,
	plan_members: [LOADED_NODE_CAPACITY]destruction.Chunk_ID,
	pieces: [LOADED_NODE_CAPACITY]destruction.Split_Piece,
	queue: destruction.Damage_Queue,
	commands: [LOADED_BOND_CAPACITY]destruction.Damage_Command,
	visited: [1]u64,
	graph_members: [LOADED_NODE_CAPACITY]destruction.Chunk_ID,
	changes: [LOADED_NODE_CAPACITY]destruction.Component_Change,
	transaction: destruction.Replacement_Transaction,
	added: [LOADED_NODE_CAPACITY]physics.Body_Handle,
	output: destruction.Replacement_Output,
	events: [1]destruction.Replacement_Event,
	fragments: [LOADED_NODE_CAPACITY]destruction.Published_Fragment,
	tick, replacements, initial_components: int,
}

loaded_case_create :: proc (
	c: ^Loaded_Case, data: []byte, workers: i32 = 1,
	allocator: mem.Allocator = context.allocator,
) -> physics.Status
{
	if c.state != .Empty || workers < 1
	{
		return .Invalid_Argument;
	}
	c^ = {state=.Building, pending_body=physics.body_handle_invalid(), floor=physics.static_handle_invalid()};
	c.operation = "cooking context";
	status: physics.Status = cooking.cooking_context_init_with_allocator(&c.ctx, allocator, 4096);
	if status != .Ok
	{
		return status;
	}
	c.operation = "bundle decode";
	consumed: int;
	decode_status: destruction.Asset_Bundle_Decode_Status;
	c.bundle, consumed, decode_status = destruction.asset_bundle_decode(&c.ctx, data, loaded_decode_limits());
	if decode_status != .Ok || consumed != len(data)
	{
		return .Invalid_Description;
	}
	asset: ^destruction.Asset = &c.bundle.asset;
	c.operation = "instance";
	instance_status: destruction.Instance_Status;
	c.id, instance_status = destruction.instance_reserve(c.instances[:], 0, &c.ctx, asset);
	if instance_status != .Ok
	{
		return .Capacity_Missing;
	}
	c.initial_components = int(c.instances[0].component_count);
	c.operation = "physical mass";
	split_status: destruction.Split_Status;
	c.mass, split_status = destruction.split_mass_prepare(asset, c.mass_backing[:]);
	if split_status != .Ok
	{
		return .Invalid_Description;
	}
	c.operation = "world pool";
	status = physics.buffer_pool_init_with_allocator(&c.pool, allocator, 4096, 1);
	if status != .Ok
	{
		return status;
	}
	c.operation = "world";
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {0, -10, 0};
	description.threading.worker_count = workers;
	description.allocator = allocator;
	// initial hints follow this asset, not the engine's general-purpose 4096-
	// body defaults. they may grow for contacts. these are not fixed scene caps
	support: i32 = asset.support_chunk_count;
	description.capacity = {
		bodies=2 * support + 1, statics=1, inactive_body_sets=1,
		shapes_per_type=max(8, i32(len(asset.shape_slots)) + support + i32(c.initial_components)),
		constraints=max(32, support * 8), initial_constraints_per_type_batch=8,
		minimum_constraints_per_body=4, broad_phase_candidates=max(32, support * 8),
		pairs=max(32, support * 8), collision_child_pairs=max(64, support * 16),
		inactive_pairs=max(16, support * 4), pending_pairs_per_worker=max(16, support * 4),
	};
	status = physics.world_init_with_pool_and_allocation_scope(&c.world, description, &c.pool, .All_Owned);
	if status != .Ok
	{
		return status;
	}
	c.operation = "shape cache";
	stage_status: destruction.Staging_Status;
	c.cache, stage_status = destruction.shape_cache_bind(&c.world, asset, c.cache_handles[:]);
	if stage_status != .Ok
	{
		return .Capacity_Missing;
	}
	// cold initial imports recorded directly in their explicit owning cache.
	// repeated slot references share a single registration. hierarchy-only
	// geometry is not imported into the World
	for chunk in asset.chunks
	{
		if chunk.support != .Support || c.cache.handles[int(chunk.shape_slot)] != physics.shape_handle_invalid()
		{
			continue;
		}
		slot: int = int(chunk.shape_slot);
		c.cache.handles[slot], status = physics.shape_import_convex_hull(&c.world, &asset.shape_slots[slot].hull);
		if status != .Ok
		{
			return status;
		}
	}
	c.operation = "component body map";
	commit_status: destruction.Commit_Status;
	c.mapping, commit_status = destruction.body_map_bind(&c.world, c.instances[:], c.id, c.entries[:]);
	if commit_status != .Ok
	{
		return .Capacity_Missing;
	}
	for component: int = 0; component < c.initial_components; component += 1
	{
		range: destruction.Component_Range = c.instances[0].components[component];
		members: []destruction.Chunk_ID = c.instances[0].component_members[int(range.start):int(range.start + range.count)];
		anchor: destruction.Chunk_Anchor = .Free;
		for member, index in members
		{
			chunk: destruction.Chunk = asset.chunks[int(member)];
			c.children[index] = physics.compound_child(c.cache.handles[int(chunk.shape_slot)], chunk.local_pose);
			c.physical_children[index] = c.mass.children[int(member)];
			if chunk.anchor == .World
			{
				anchor = .World;
			}
		}
		c.operation = "component mass";
		properties: physics.Compound_Mass_Properties;
		properties, status = physics.compound_mass_properties_precomputed(c.physical_children[:len(members)]);
		if status != .Ok
		{
			return status;
		}
		for &child in c.children[:len(members)]
		{
			child.local_position.x -= properties.center.x;
			child.local_position.y -= properties.center.y;
			child.local_position.z -= properties.center.z;
		}
		c.operation = "original compound import";
		c.source_shapes[component], status = physics.shape_import_compound(&c.world, c.children[:len(members)]);
		if status != .Ok
		{
			return status;
		}
		position: physics.Vector3 = properties.center;
		position.y += 5;
		body: physics.Body_State = physics.body_dynamic(c.source_shapes[component], properties.inertia,
			physics.pose(position), physics.velocity({0.3, 0, 0}, {0, 0.1, 0}), physics.body_activity(-1, 255));
		if anchor == .World
		{
			body.local_inertia = {};
			body.velocity = {};
		}
		c.operation = "original body add";
		c.pending_body, status = physics.body_add(&c.world, body);
		if status != .Ok
		{
			return status;
		}
		commit_status = destruction.body_map_attach(&c.world, &c.mapping, c.instances[:], destruction.Component_ID(component), c.pending_body);
		if commit_status != .Ok
		{
			return .Invalid_Description;
		}
		c.pending_body = physics.body_handle_invalid();
	}
	c.operation = "floor";
	c.floor_shape, status = physics.shape_add(&c.world, physics.box(100, 1, 100));
	if status == .Ok
	{
		c.floor, status = physics.static_add(&c.world, physics.static_body(c.floor_shape, physics.pose({0, -0.5, 0})), .None);
	}
	if status != .Ok
	{
		return status;
	}
	c.operation = "damage queue";
	damage_status: destruction.Damage_Status;
	c.queue, damage_status = destruction.damage_queue_bind(c.instances[:], c.commands[:]);
	if damage_status != .Ok
	{
		return .Invalid_Description;
	}
	c.stage = {bodies=c.stage_bodies[:], shapes=c.stage_shapes[:], new_slots=c.stage_slots[:], children=c.children[:]};
	c.transaction.handles = c.added[:];
	c.output = {events=c.events[:], fragments=c.fragments[:]};
	c.state = .Ready;
	c.operation = "ready";
	return .Ok;
}

// demonstration policy: explicitly break every remaining authored bond once.
// there is no second impact impulse. each complete source group is committed
// before graph scratch or publication buffers are reused
loaded_case_break :: proc (c: ^Loaded_Case) -> physics.Status
{
	if c.state != .Ready
	{
		return .Invalid_Argument;
	}
	c.operation = "bond damage";
	for health, index in c.instances[0].bond_health
	{
		if health <= 0
		{
			continue;
		}
		command: [1]destruction.Damage_Command = {{instance=c.id, bond=destruction.Bond_ID(index), amount=health}};
		if destruction.damage_enqueue(&c.queue, command[:]) != .Ok
		{
			return .Capacity_Missing;
		}
	}
	damage: destruction.Damage_Result = destruction.damage_apply(&c.queue, LOADED_BOND_CAPACITY);
	if damage.status != .Ok
	{
		return .Invalid_Description;
	}
	c.operation = "connectivity";
	graph: destruction.Connectivity_Workspace = {chunk_capacity=LOADED_NODE_CAPACITY, visited=c.visited[:], members=c.graph_members[:], changes=c.changes[:]};
	partition: destruction.Connectivity_Result = destruction.connectivity_update(c.instances[:], c.id, &graph, 100000);
	if partition.status != .Ok
	{
		return .Capacity_Missing;
	}
	workspace: destruction.Split_Plan_Workspace = {children=c.physical_children[:], members=c.plan_members[:], pieces=c.pieces[:]};
	at: int;
	for at < partition.published
	{
		end: int = at + 1;
		for end < partition.published && c.changes[end].source == c.changes[at].source
		{
			end += 1;
		}
		source: destruction.Component_ID = c.changes[at].source;
		parent_handle: physics.Body_Handle = c.mapping.entries[int(source)].body;
		c.operation = "parent capture";
		if physics.body_awaken(&c.world, parent_handle) != .Ok
		{
			return .Invalid_Argument;
		}
		target: destruction.Staging_Target;
		parent: physics.Body_State;
		stage_status: destruction.Staging_Status;
		target, parent, stage_status = destruction.staging_target_capture(&c.world, parent_handle);
		if stage_status != .Ok
		{
			return .Invalid_Argument;
		}
		policy: destruction.Anchor_Policy = .Reject_Anchored;
		if parent.local_inertia.inverse_mass == 0
		{
			policy = .Fixed;
		}
		c.operation = "physical plan";
		plan: destruction.Split_Plan;
		split_status: destruction.Split_Status;
		plan, split_status = destruction.split_plan_prepare(c.instances[:], c.id, c.mass, parent, c.changes[at:end], workspace, policy);
		if split_status != .Ok
		{
			return .Invalid_Description;
		}
		c.operation = "shape staging";
		stage_status = destruction.shape_stage_prepare(&c.world, &c.cache, target, c.instances[:], plan, workspace, &c.stage);
		if stage_status != .Ok
		{
			return .Capacity_Missing;
		}
		c.operation = "replacement commit";
		result: destruction.Commit_Result = destruction.replacement_commit(&c.world, &c.mapping, c.instances[:], plan, workspace, &c.stage, &c.transaction, &c.output);
		if result.status != .Ok
		{
			return .Capacity_Missing;
		}
		c.replacements += 1;
		c.operation = "publication release";
		if destruction.replacement_output_release(&c.world, &c.output) != .Ok
		{
			return .Shape_In_Use;
		}
		at = end;
	}
	c.operation = "fractured";
	return .Ok;
}

loaded_case_step :: proc (c: ^Loaded_Case) -> physics.Status
{
	if c.state != .Ready
	{
		return .Invalid_Argument;
	}
	c.operation = "world step";
	status: physics.Status = physics.world_step(&c.world, TIMESTEP);
	if status == .Ok
	{
		c.tick += 1;
	}
	return status;
}

// also handles every partial setup/transaction. no dependent owner is erased
// after a blocked removal. retry only after removing the external reference
loaded_case_destroy :: proc (c: ^Loaded_Case) -> physics.Status
{
	if c.state == .Empty
	{
		return .Ok;
	}
	if c.queue.count > 0
	{
		_ = destruction.damage_discard(&c.queue, c.queue.count);
	}
	if c.transaction.state != .Empty && destruction.replacement_cleanup(&c.world, &c.transaction) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.stage.state != .Empty && destruction.shape_stage_discard(&c.world, &c.stage) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.mapping.state == .Ready
	{
		for index: int = 0; index < len(c.mapping.entries); index += 1
		{
			handle: physics.Body_Handle = c.mapping.entries[index].body;
			if handle != physics.body_handle_invalid() && physics.body_awaken(&c.world, handle) != .Ok
			{
				return .Invalid_Argument;
			}
			if destruction.body_map_remove(&c.world, &c.mapping, destruction.Component_ID(index)) != .Ok
			{
				return .Shape_In_Use;
			}
		}
	}
	if c.output.event_count > 0 && destruction.replacement_output_release(&c.world, &c.output) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.pending_body != physics.body_handle_invalid()
	{
		if physics.body_remove(&c.world, c.pending_body) != .Ok
		{
			return .Shape_In_Use;
		}
		c.pending_body = physics.body_handle_invalid();
	}
	for &shape in c.source_shapes
	{
		if shape != physics.shape_handle_invalid()
		{
			if physics.shape_remove(&c.world, shape) != .Ok
			{
				return .Shape_In_Use;
			}
			shape = physics.shape_handle_invalid();
		}
	}
	if c.cache.state == .Ready && destruction.shape_cache_destroy(&c.world, &c.cache) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.floor != physics.static_handle_invalid()
	{
		if physics.static_remove(&c.world, c.floor, .None) != .Ok
		{
			return .Shape_In_Use;
		}
		c.floor = physics.static_handle_invalid();
	}
	if c.floor_shape != physics.shape_handle_invalid()
	{
		if physics.shape_remove(&c.world, c.floor_shape) != .Ok
		{
			return .Shape_In_Use;
		}
		c.floor_shape = physics.shape_handle_invalid();
	}
	if c.world != nil && physics.world_destroy(&c.world) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.pool.state == .Ready && physics.buffer_pool_destroy(&c.pool) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.instances[0].state == .Live && destruction.instance_release(c.instances[:], c.id) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.bundle.state == .Ready && destruction.asset_bundle_destroy(&c.bundle) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.ctx.state == .Ready && cooking.cooking_context_destroy(&c.ctx) != .Ok
	{
		return .Shape_In_Use;
	}
	c.state = .Empty;
	return .Ok;
}
