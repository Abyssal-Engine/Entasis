package destruction_blast_cover

import "core:time"
import assets "entasis_examples:showcases/destruction_assets"
import collections "entasis:collections"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"
import threading "entasis:threading"

TIMESTEP :: f32(1.0/60.0);
STEPS :: 900;
SOURCE_COUNT :: 3;
DECK_CHECK_TICK :: 258;

State :: enum u8
{
	Empty, Building, Ready,
}

Blast_Contact :: struct
{
	point, normal: physics.Vector3,
}

Case :: struct
{
	world: physics.World,
	world_pool: memory.Buffer_Pool,
	allocator: assets.Fracture_Allocator,
	description: physics.World_Description,
	contact_policy: physics.Default_Narrow_Policy,
	physics_ns: i64,
	session: destruction.Session,
	dispatcher: threading.Thread_Dispatcher,
	ctx: cooking.Cooking_Context,
	assemblies: [2]assets.Fracture_Assembly,
	initial_decks: [2]assets.Deck_Load,
	using live: assets.Fracture_Live_Bodies,
	clear: assets.Fracture_Clear,
	contacts: memory.Buffer(Blast_Contact),
	contact_count: int,
	charge: physics.Vector3,
	strength: f32,
	last_exposure, last_speed: [SOURCE_COUNT]f32,
	last_impulse: [SOURCE_COUNT]physics.Vector3,
	impulse_count: [SOURCE_COUNT]int,
	same_body_occlusions: int,
	member_fracture_count, successful_member_count, support_release_count, operation_count: int,
	loose_recut_count, no_cut_count, numerical_refusal_count: int,
	event_tick: u64,
	event_point: physics.Vector3,
	event_strength: f32,
	topology_revision, collision_revision: u32,
	tick: u64,
	state: State,
	stop: assets.Fracture_Stop,
	stopped_status: physics.Status,
}

case_storage_bytes :: proc(c: ^Case) -> u64
{
	return c.allocator.retained;
}

case_step :: proc(c: ^Case, backing: ^memory.Backing_Budget = nil) -> physics.Status
{
	if c.stopped_status != .Ok
	{
		return c.stopped_status;
	}
	status: physics.Status = assets.fracture_live_collision_capacity(&c.world, &c.description, &c.session, &c.live,
		&c.collision_revision, c.topology_revision, 0, 0);
	if status != .Ok
	{
		return status;
	}
	started: time.Tick = time.tick_now();
	status = physics.world_step(&c.world, TIMESTEP);
	c.physics_ns = i64(time.tick_since(started));
	if status == .Ok
	{
		c.tick += 1;
	}
	else
	{
		c.stopped_status = status;
	}
	return status;
}

case_scripted_step :: proc(c: ^Case, backing: ^memory.Backing_Budget = nil) -> physics.Status
{
	if c.tick == DECK_CHECK_TICK
	{
		status: physics.Status = case_place_charge(c, assets.COURTYARD_SECOND_CHARGE, c.strength);
		if status != .Ok
		{
			return status;
		}
	}
	if c.tick == 60 || c.tick == DECK_CHECK_TICK
	{
		status: physics.Status = case_detonate(c, backing=backing);
		if status != .Ok
		{
			return status;
		}
	}
	return case_step(c, backing);
}

case_body_handles :: proc(c: ^Case) -> []physics.Body_Handle
{
	return c.body_handles[:c.token_count];
}

case_decks :: proc(c: ^Case) -> ([2]assets.Deck_Load, physics.Status)
{
	decks: [2]assets.Deck_Load;
	for token, i in c.tokens[:c.token_count]
	{
		if c.token_sources[i] == 0
		{
			continue;
		}
		state, status := physics.body_get(&c.world, c.body_handles[i]);
		if status != .Ok
		{
			return {}, status;
		}
		geometry, route := destruction.session_geometry(&c.session, token);
		if route != .Ok
		{
			return {}, assets.fracture_session_status(route);
		}
		for member in geometry.members
		{
			origin: destruction.Chunk_ID = geometry.authored_chunk_ids[member];
			if origin >= 13 && origin <= 15
			{
				assets.deck_load_add(&decks[int(geometry.application)-1], geometry, member, state);
			}
		}
	}
	return decks, .Ok;
}

case_deck_displacement :: proc(c: ^Case) -> (drop, released_fraction: [2]f64, status: physics.Status)
{
	decks, measured := case_decks(c);
	if measured != .Ok
	{
		return {}, {}, measured;
	}
	for deck, index in decks
	{
		drop[index], status = assets.deck_load_drop(c.initial_decks[index], deck);
		if status != .Ok
		{
			return {}, {}, status;
		}
		released_fraction[index] = deck.released_mass/c.initial_decks[index].mass;
	}
	return drop, released_fraction, .Ok;
}

case_decks_displaced :: proc "contextless" (drop, released_fraction: [2]f64) -> collections.Presence_Status
{
	return .Present if released_fraction[0] >= 0.75 && drop[0] >= 0.30 &&
		released_fraction[1] <= 0.25 && drop[1] < 0.10 else .Missing;
}
