package destruction_connectivity

import "core:time"
import "core:mem"
import collections "entasis:collections"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"
import threading "entasis:threading"
import assets "entasis_examples:showcases/destruction_assets"

STEPS :: 900;
TIMESTEP :: f32(1.0/60.0);
CHUNK_COUNT :: assets.BRIDGE_CHUNK_COUNT;
STATIC_COUNT :: len(assets.BRIDGE_STATICS);

Release_State :: enum u8
{
	Attached, Released,
}
Case_State :: enum u8
{
	Empty, Building, Ready,
}
Contact_Owner :: enum u8
{
	Users, Tracker, Properties,
}
Target_State :: enum u8
{
	Miss, Fixed, Supported, Loose,
}
Hit_Result :: enum u8
{
	None, Miss, Fixed, Damaged, Detached, Released, Fractured,
}
Target :: struct
{
	state: Target_State,
	chunk: destruction.Chunk_ID,
	token: destruction.Fracture_Token,
	body: physics.Body_Handle,
	name: string,
	point, normal, minimum, maximum: physics.Vector3,
	health, maximum_health, integrity: f32,
}
Motion_Snapshot :: struct
{
	body: physics.Body_Handle,
	velocity: physics.Body_Velocity,
}
Case :: struct
{
	state: Case_State,
	operation: string,
	world: physics.World,
	world_pool: memory.Buffer_Pool,
	allocator: assets.Fracture_Allocator,
	backing: ^memory.Backing_Budget,
	backing_checkpoint: ^u64,
	description: physics.World_Description,
	physics_ns, destruction_ns: i64,
	properties: physics.Collision_Property_Table,
	material_rules: physics.Layer_Matrix,
	materials: [1]physics.Material,
	material_policy: physics.Layer_Material_Policy,
	dispatcher: threading.Thread_Dispatcher,
	cooking_context: cooking.Cooking_Context,
	hulls: [assets.BRIDGE_HULL_COUNT]cooking.Cooked_Hull,
	slots: [assets.BRIDGE_HULL_COUNT]^cooking.Cooked_Hull,
	asset: destruction.Asset,
	session: destruction.Session,
	using live: assets.Fracture_Live_Bodies,
	using rows: Bridge_Material_Rows,
	next_rows: Bridge_Material_Rows,
	member_count, bond_count: int,
	clear: assets.Fracture_Clear,
	publication_context: rawptr,
	publication_consumer: proc(user: rawptr, owner: ^Case, change: destruction.Session_Change, predecessor: destruction.Session_Shape_Identity) -> physics.Status,
	root: destruction.Fracture_Token,
	released: Release_State,
	release_tick, tick: u64,
	demo_first_pier: int,
	demo_outer_tick, support_sequence: u64,
	support_faces: [2]f32,
	bearing_load_per_area, approach_load_per_area: [2]f64,
	current_asset: ^destruction.Asset,
	topology_revision: u32,
	payload_body_count, largest_payload_members, supported_payload_members: int,
	arch_body_count, largest_arch_members: int,
	last_hit: Target,
	last_hit_material_point: physics.Vector3,
	stopped_status: physics.Status,
	last_hit_result: Hit_Result,
	projectiles: [PROJECTILE_COUNT]Projectile,
	projectile_shape: physics.Shape_Handle,
	projectile_inertia: physics.Body_Inertia,
	launch_count, shot_impact_count, shot_damage_count: int,
	static_handles: [STATIC_COUNT]physics.Static_Handle,
	static_piece_ids: [STATIC_COUNT]u32,
	floor: physics.Static_Handle,
	users: physics.Contact_User_Table,
	tracker: physics.Contact_Tracker,
	contact_owners: bit_set[Contact_Owner; u8],
	contact_events: []physics.Contact_Event,
	impact_roots: []Impact_Root,
	impact_regions: []physics.Solver_Contact_Data,
	impact_handles: []physics.Constraint_Handle,
	impact_pressure: []f32,
	shot_loads: []Shot_Reaction,
	contact_allocator: mem.Allocator,
	contact_count: int,
	motions: []Motion_Snapshot,
	motion_count: int,
	commands: []destruction.Session_Damage,
	impact_count, impact_begin_count, impact_persist_count: int,
	masonry_impact_count: int,
	cut_proposals: []Cut_Proposal,
	proposal_count: int,
	cut_events: []Bridge_Fracture_Event,
	cut_event_count: int,
	runtime_cut_count, runtime_bisection_count, secondary_cut_count: int,
	zone_fractures: [assets.Bridge_Zone]int,
	admitted_count, no_cut_count, numerical_refusal_count: int,
	collision_children_per_worker: int,
	last_batch_completed, last_batch_no_cuts, last_batch_numerical_refusals: int,
	last_batch_material_limited: collections.Presence_Status,
	cut_tick: u64,
	cut_point, cut_normal: physics.Vector3,
	cut_impulse: f32,
	cut_predecessor: destruction.Session_Shape_Identity,
	cut_token: destruction.Fracture_Token,
	cut_source: destruction.Chunk_ID,
	cut_members: []destruction.Chunk_ID,
	cut_member_count: int,
}

case_storage_bytes :: proc(c: ^Case) -> u64
{
	return c.allocator.retained;
}

case_member_role :: proc(c: ^Case, member: destruction.Chunk_ID) -> assets.Bridge_Role
{
	roles: [CHUNK_COUNT]assets.Bridge_Role = assets.BRIDGE_ROLES;
	return roles[int(c.member_origins[int(member)])];
}

case_member_zone :: proc(c: ^Case, member: destruction.Chunk_ID) -> assets.Bridge_Zone
{
	zones: [CHUNK_COUNT]assets.Bridge_Zone = assets.BRIDGE_ZONES;
	return zones[int(c.member_origins[int(member)])];
}

case_authored_supported :: proc(c: ^Case, origin: destruction.Chunk_ID) -> (collections.Presence_Status, physics.Status)
{
	for current, index in c.member_origins[:c.member_count]
	{
		if current == origin
		{
			body, status := physics.body_get(&c.world, c.member_bodies[index]);
			if status != .Ok
			{
				return .Missing, status;
			}
			if body.local_inertia.inverse_mass == 0
			{
				return .Present, .Ok;
			}
		}
	}
	return .Missing, .Ok;
}

case_step :: proc(c: ^Case, backing: ^memory.Backing_Budget = nil, backing_checkpoint: ^u64 = nil) -> physics.Status
{
	if c.stopped_status != .Ok
	{
		return c.stopped_status;
	}
	c.destruction_ns = -1;
	c.backing, c.backing_checkpoint = backing, backing_checkpoint;
	defer c.backing, c.backing_checkpoint = nil, nil;
	status: physics.Status = case_reserve_collision_children(c);
	if status != .Ok
	{
		return status;
	}
	c.motion_count = c.token_count;
	status = case_projectile_snapshot(c);
	if status != .Ok
	{
		return status;
	}
	for body, index in c.body_handles[:c.token_count]
	{
		snapshot: physics.Body_State;
		snapshot, status = physics.body_get(&c.world, body);
		if status != .Ok
		{
			return status;
		}
		c.motions[index] = {body=body, velocity=snapshot.velocity};
	}
	c.operation = "bridge physics step";
	started: time.Tick = time.tick_now();
	status = physics.world_step(&c.world, TIMESTEP);
	c.physics_ns = i64(time.tick_since(started));
	if status != .Ok
	{
		c.stopped_status = status;
		return status;
	}
	c.tick += 1;
	sequence: u64 = c.session.sequence;
	started = time.tick_now();
	status = case_contact_impacts(c);
	if status != .Ok
	{
		c.stopped_status = status;
		return status;
	}
	status = case_cut_after_contacts(c);
	if status == .Ok
	{
		status = case_support_step(c);
	}
	if c.session.sequence != sequence
	{
		c.destruction_ns = i64(time.tick_since(started));
	}
	// a committed prefix owns its solved impulses even when a later publication
	// fails. apply once against its current bodies before guarding the case
	reaction: physics.Status = case_commit_supported_impacts(c, c.reactions[:c.member_count]);
	if status == .Ok
	{
		status = reaction;
	}
	if status == .Ok
	{
		status = case_projectile_retire(c);
	}
	c.stopped_status = status;
	return status;
}

case_body_handles :: proc(c: ^Case) -> []physics.Body_Handle
{
	return c.body_handles[:c.token_count];
}
