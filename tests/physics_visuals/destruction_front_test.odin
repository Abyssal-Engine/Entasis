package physics_visuals

import "core:fmt"
import "core:testing"
import "core:time"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import moving_front "entasis_examples:showcases/destruction_moving_front"

@(test)
visual_moving_front_runtime_fracture_releases_lost_support :: proc(t: ^testing.T)
{
	c: moving_front.Case;
	defer testing.expect_value(t, moving_front.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, moving_front.case_create(&c, 2), physics.Status.Ok) ||
		!testing.expect_value(t, moving_front.case_front_set(&c, -8.10, 1), physics.Status.Ok) ||
		!testing.expect_value(t, moving_front.case_front_reverse(&c), physics.Status.Ok) ||
		!testing.expect_value(t, moving_front.case_front_motion(&c, .Advancing), physics.Status.Ok)
	{
		return;
	}
	clear_position: f32 = c.front_position;
	for _ in 0 ..< 4
	{
		testing.expect_value(t, moving_front.case_step(&c), physics.Status.Ok);
	}
	testing.expect(t, c.front_position < clear_position);
	testing.expect_value(t, c.member_fracture_count, 0);
	testing.expect_value(t, moving_front.case_front_reverse(&c), physics.Status.Ok);
	for c.tick < 180 && c.operation_count == 0
	{
		if !testing.expect_value(t, moving_front.case_step(&c), physics.Status.Ok)
		{
			return;
		}
	}
	if !testing.expectf(t, c.operation_count == 1 && c.contact_count >= 1 && c.event_chips >= 2,
		"Front first contact tick=%d location=%v stop=%v admitted=%d completed=%d chips=%d", c.tick,
		c.event_point, c.stop, c.member_fracture_count, c.operation_count, c.event_chips)
	{
		return;
	}
	testing.expect_value(t, c.support_release_count, 0);
	testing.expect_value(t, c.selected_deck, 0);
	testing.expect_value(t, moving_front.case_front_motion(&c, .Paused), physics.Status.Ok);
	held_x, held_tick, held_revision := c.front_position, c.tick, c.topology_revision;
	head, head_status := physics.body_get(&c.world, c.head_body);
	if !testing.expect_value(t, head_status, physics.Status.Ok)
	{
		return;
	}
	Rubble_Position :: struct
	{
		handle: physics.Body_Handle,
		position: physics.Vector3,
	}
	rubble: [dynamic]Rubble_Position;
	defer delete(rubble);
	for handle in c.body_handles[:c.token_count]
	{
		body, status := physics.body_get(&c.world, handle);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		if body.local_inertia.inverse_mass > 0
		{
			append(&rubble, Rubble_Position{handle, body.pose.position});
		}
	}
	for _ in 0 ..< 24
	{
		if !testing.expect_value(t, moving_front.case_step(&c), physics.Status.Ok)
		{
			return;
		}
	}
	held, held_status := physics.body_get(&c.world, c.head_body);
	if !testing.expect_value(t, held_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, held, head);
	maximum_displacement_squared: f32;
	for chip in rubble
	{
		after, status := physics.body_get(&c.world, chip.handle);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		displacement := math.vector3_subtract(after.pose.position, chip.position);
		maximum_displacement_squared = max(maximum_displacement_squared, math.vector3_dot(displacement, displacement));
	}
	testing.expectf(t, maximum_displacement_squared > 0.015,
		"Front Hold W2 ticks=%d..%d dynamic rubble=%d maximum squared displacement=%g m^2, required > 0.015 m^2",
		held_tick, c.tick, len(rubble), maximum_displacement_squared);
	testing.expect_value(t, c.front_position, held_x);
	testing.expect_value(t, c.tick, held_tick+24);
	testing.expect_value(t, c.topology_revision, held_revision);
	testing.expect_value(t, moving_front.case_front_motion(&c, .Advancing), physics.Status.Ok);
	obstructions: int;
	for c.tick < 600 && moving_front.case_deck_drop(&c) < moving_front.MINIMUM_DECK_DROP
	{
		if !testing.expect_value(t, moving_front.case_step(&c), physics.Status.Ok)
		{
			return;
		}
		obstructions += 1 if c.obstruction != (destruction.Fracture_Token{}) else 0;
	}
	fmt.printfln("Front support releases=%d deck drop=%.3f completed=%d contacts=%d tick=%d stop=%v",
		c.support_release_count, moving_front.case_deck_drop(&c), c.operation_count, c.contact_count, c.tick, c.stop);
	testing.expect(t, c.support_release_count > 0 && moving_front.case_deck_drop(&c) >= moving_front.MINIMUM_DECK_DROP);
	testing.expect_value(t, c.selected_deck, 1);
	testing.expect(t, obstructions > 0);
	protected: int;
	for token in c.tokens[:c.token_count]
	{
		geometry, session_status := destruction.session_geometry(&c.session, token);
		if !testing.expect_value(t, session_status, destruction.Session_Status.Ok)
		{
			return;
		}
		for member in geometry.members
		{
			if geometry.authored_chunk_ids[int(member)] == 10 && geometry.asset.chunks[int(member)].mass == c.assembly.asset.chunks[10].mass
			{
				protected += 1;
			}
		}
	}
	testing.expect_value(t, protected, 1);
	visual_expect_runtime_caps(t, &c.session, c.tokens[:c.token_count]);
	visual_front_reverse_deck(t);
}

visual_front_reverse_deck :: proc(t: ^testing.T)
{
	c: moving_front.Case;
	defer testing.expect_value(t, moving_front.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, moving_front.case_create(&c), physics.Status.Ok) ||
		!testing.expect_value(t, assets.fracture_live_reserve(&c.live, &c.world_pool, c.token_count+2), physics.Status.Ok)
	{
		return;
	}
	change, route := visual_release_showcase_parapet(&c.session, c.tokens[0], 42);
	if !testing.expect_value(t, route, physics.Status.Ok)
	{
		return;
	}
	drop, lowered := visual_lower_showcase_parapet(&c.world, &c.session, change, 42);
	testing.expect(t, drop > 1);
	testing.expect_value(t, lowered, physics.Status.Ok);
	if !testing.expect_value(t, moving_front.case_publish(&c, change), physics.Status.Ok)
	{
		return;
	}
	c.selected_deck = 1;
	testing.expect_value(t, moving_front.case_deck_drop(&c), f32(0));
	c.selected_deck = 0;
	c.front_position = -moving_front.FRONT_START;
	pose := physics.pose({c.front_position, moving_front.HEAD_Y, moving_front.HEAD_Z});
	if !testing.expect_value(t, physics.body_set_pose(&c.world, c.head_body, pose), physics.Status.Ok) ||
		!testing.expect_value(t, moving_front.case_front_reverse(&c), physics.Status.Ok) ||
		!testing.expect_value(t, moving_front.case_front_motion(&c, .Advancing), physics.Status.Ok)
	{
		return;
	}
	for c.tick < 600 && moving_front.case_deck_drop(&c) < moving_front.MINIMUM_DECK_DROP
	{
		if !testing.expect_value(t, moving_front.case_step(&c), physics.Status.Ok)
		{
			return;
		}
	}
	testing.expect_value(t, c.selected_deck, 3);
	testing.expectf(t, moving_front.case_deck_drop(&c) >= moving_front.MINIMUM_DECK_DROP,
		"Reverse Front deck drop=%.3f tick=%d stop=%v", moving_front.case_deck_drop(&c), c.tick, c.stop);
}

@(test)
visual_front_registered_material_and_contacts :: proc(t: ^testing.T)
{
	for workers in 1 ..= 2
	{
		visual_front_registered_history(t, workers);
	}
}

visual_front_registered_history :: proc(t: ^testing.T, workers: int)
{
	started: time.Tick = time.tick_now();
	c: moving_front.Case;
	defer testing.expect_value(t, moving_front.case_destroy(&c), physics.Status.Ok);
	defer fmt.eprintfln("Front registered history=Scripted workers=%d tick=%d/%d", workers, c.tick, moving_front.STEPS);
	overlap: Visual_Material_Overlap;
	defer visual_material_overlap_destroy(&overlap);
	if !testing.expect_value(t, moving_front.case_create(&c, workers), physics.Status.Ok) ||
		visual_material_observe(t, &c.world, &c.session, c.tokens[:c.token_count], &overlap, c.tick, 0, .Initial) != .Ok
	{
		return;
	}
	for c.tick < moving_front.STEPS
	{
		revision: u32 = c.topology_revision;
		status: physics.Status = moving_front.case_scripted_step(&c);
		phase: Visual_Material_Observation_Phase = .After_Step_With_Material if revision != c.topology_revision else .After_Step;
		if !testing.expectf(t, status == .Ok, "Front history=Scripted workers=%d tick=%d status=%v", workers, c.tick, status) ||
			visual_material_observe(t, &c.world, &c.session, c.tokens[:c.token_count], &overlap, c.tick, c.operation_count, phase) != .Ok ||
			!testing.expectf(t, time.tick_since(started) <= VISUAL_INPUT_LIMIT, "Front history=Scripted workers=%d exceeded 120 seconds at tick=%d", workers, c.tick)
		{
			return;
		}
	}
	visual_material_history_result(t, &overlap, "Front", c.tick);
}
