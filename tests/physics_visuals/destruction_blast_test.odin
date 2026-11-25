package physics_visuals

import "core:fmt"
import "core:testing"
import "core:time"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import blast_cover "entasis_examples:showcases/destruction_blast_cover"
import scene "entasis_tools:physics/scene"

@(test)
visual_blast_cover_runtime_fracture_preserves_occlusion :: proc(t: ^testing.T)
{
	c: blast_cover.Case;
	defer testing.expect_value(t, blast_cover.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, blast_cover.case_create(&c, 2), physics.Status.Ok)
	{
		return;
	}
	snapshot: blast_cover.Blast_Snapshot;
	defer blast_cover.case_blast_release_snapshot(&c, &snapshot);
	later_intact: blast_cover.Blast_Snapshot;
	defer blast_cover.case_blast_release_snapshot(&c, &later_intact);
	if !testing.expect_value(t, blast_cover.case_place_charge(&c, assets.COURTYARD_SECOND_CHARGE, 20), physics.Status.Ok) ||
		!testing.expect_value(t, blast_cover.case_blast_snapshot(&c, &later_intact), physics.Status.Ok) ||
		!testing.expect_value(t, blast_cover.case_place_charge(&c, assets.COURTYARD_CHARGE, 20), physics.Status.Ok)
	{
		return;
	}
	if !testing.expect_value(t, blast_cover.case_blast_snapshot(&c, &snapshot), physics.Status.Ok)
	{
		return;
	}
	a, b: physics.Vector3 = physics.rigid_pose_transform(c.assemblies[1].asset.chunks[4].local_pose.position,
		physics.pose(assets.COURTYARD_POSITIONS[1])), physics.rigid_pose_transform(c.assemblies[1].asset.chunks[1].local_pose.position,
		physics.pose(assets.COURTYARD_POSITIONS[2]));
	delta_a, delta_b: physics.Vector3 = math.vector3_subtract(a, c.charge), math.vector3_subtract(b, c.charge);
	testing.expect(t, abs(math.vector3_dot(delta_a, delta_a)-math.vector3_dot(delta_b, delta_b)) < 0.0001);
	if !testing.expect(t, snapshot.exposure[1] > snapshot.exposure[2]) ||
		!testing.expect_value(t, blast_cover.case_detonate(&c), physics.Status.Ok)
	{
		return;
	}
	fmt.printfln("Blast cut requests=%d successful=%d contact surfaces=%d support releases=%d exposure=%v",
		c.member_fracture_count, c.successful_member_count, c.contact_count, c.support_release_count, c.last_exposure);
	testing.expect(t, c.successful_member_count >= 2 && c.contact_count >= 2);
	testing.expect(t, c.support_release_count > 0);
	shards: [blast_cover.SOURCE_COUNT]int;
	for token, index in c.tokens[:c.token_count]
	{
		state, body_status := physics.body_get(&c.world, c.body_handles[index]);
		if !testing.expect_value(t, body_status, physics.Status.Ok) || state.local_inertia.inverse_mass == 0
		{
			continue;
		}
		geometry, status := destruction.session_geometry(&c.session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		source: int = c.token_sources[index];
		wanted: physics.Vector3;
		for member in geometry.members
		{
			origin: destruction.Chunk_ID = geometry.authored_chunk_ids[int(member)];
			sample: blast_cover.Blast_Sample = snapshot.sources[source].samples.memory[int(origin)];
			wanted = math.vector3_add(wanted, math.vector3_scale(sample.impulse, geometry.asset.chunks[int(member)].mass/sample.mass));
		}
		actual: physics.Vector3 = math.vector3_scale(state.velocity.linear, 1/state.local_inertia.inverse_mass);
		delta: physics.Vector3 = math.vector3_subtract(actual, wanted);
		testing.expectf(t, math.vector3_dot(delta, delta) < 0.001, "Blast source=%d token=%v actual=%v expected=%v", source, token, actual, wanted);
		if len(geometry.members) == 1 && geometry.depth > 0
		{
			shards[source] += 1;
		}
	}
	testing.expect(t, shards[0] >= 3 && shards[1] >= 3);
	visual_expect_runtime_caps(t, &c.session, c.tokens[:c.token_count]);
	for _ in 0 ..< 198
	{
		if !testing.expect_value(t, blast_cover.case_step(&c), physics.Status.Ok)
		{
			return;
		}
	}
	drop, released, deck_status := blast_cover.case_deck_displacement(&c);
	testing.expectf(t, deck_status == .Ok && blast_cover.case_decks_displaced(drop, released) == .Present,
		"Blast deck checkpoint drop=%v m released_fraction=%v status=%v", drop, released, deck_status);
	testing.expect_value(t, visual_blast_load_displacement(&c), scene.Availability.Available);
	expected_material := physics.contact_material(1, 2, physics.spring_settings(120, 1));
	testing.expect(t, visual_material_solver_rows(t, &c.world, expected_material, c.tick) > 0);
	if !testing.expect_value(t, blast_cover.case_place_charge(&c, assets.COURTYARD_SECOND_CHARGE, 20), physics.Status.Ok)
	{
		return;
	}
	visible: blast_cover.Blast_Snapshot;
	defer blast_cover.case_blast_release_snapshot(&c, &visible);
	if !testing.expect_value(t, blast_cover.case_blast_snapshot(&c, &visible), physics.Status.Ok)
	{
		return;
	}
	revealed: int;
	before_mask, after_mask: u32;
	for token, index in c.tokens[:c.token_count]
	{
		if c.token_sources[index] != 2
		{
			continue;
		}
		geometry, status := destruction.session_geometry(&c.session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		for member in geometry.members
		{
			origin: destruction.Chunk_ID = geometry.authored_chunk_ids[int(member)];
			if later_intact.sources[2].samples.memory[int(origin)].exposure > 0
			{
				before_mask |= 1 << u32(origin);
			}
			if visible.sources[2].samples.memory[int(member)].exposure > 0
			{
				after_mask |= 1 << u32(origin);
			}
			if later_intact.sources[2].samples.memory[int(origin)].exposure == 0 &&
				visible.sources[2].samples.memory[int(member)].exposure > 0
			{
				revealed += 1;
			}
		}
	}
	testing.expectf(t, revealed > 0, "the damaged cover exposes masonry previously shielded from %v, initial=%08x current=%08x",
		c.charge, before_mask, after_mask);
	if testing.expect_value(t, blast_cover.case_detonate(&c), physics.Status.Ok)
	{
		testing.expect_value(t, c.last_exposure, visible.exposure);
	}
	visual_blast_parapet_only(t);
}

Visual_Blast_Sibling :: struct
{
	token: destruction.Fracture_Token,
	body: physics.Body_Handle,
	member, origin: destruction.Chunk_ID,
	source: int,
	mass: f32,
	shape_slot: i32,
	shape: destruction.Session_Shape_Identity,
}

@(test)
visual_blast_same_origin_recipients :: proc(t: ^testing.T)
{
	c: blast_cover.Case;
	defer testing.expect_value(t, blast_cover.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, blast_cover.case_create(&c), physics.Status.Ok) ||
		!testing.expect_value(t, blast_cover.case_place_charge(&c, c.charge, 32), physics.Status.Ok) ||
		!testing.expect_value(t, blast_cover.case_detonate(&c), physics.Status.Ok)
	{
		return;
	}
	loose: []Visual_Blast_Sibling = make([]Visual_Blast_Sibling, c.token_count);
	defer delete(loose);
	count: int;
	for token, index in c.tokens[:c.token_count]
	{
		geometry, route := destruction.session_geometry(&c.session, token);
		state, read := physics.body_get(&c.world, c.body_handles[index]);
		if !testing.expect_value(t, route, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, read, physics.Status.Ok)
		{
			return;
		}
		if len(geometry.members) == 1 && state.local_inertia.inverse_mass > 0
		{
			member: destruction.Chunk_ID = geometry.members[0];
			shape: i32 = geometry.asset.chunks[int(member)].shape_slot;
			loose[count] = {token, c.body_handles[index], member, geometry.authored_chunk_ids[int(member)], c.token_sources[index],
				geometry.mass, shape, geometry.slot_identities[int(shape)]};
			count += 1;
		}
	}
	chosen: [3]Visual_Blast_Sibling;
	best: f32;
	for first, i in loose[:count]
	{
		for second, j in loose[i+1:count]
		{
			if second.origin != first.origin || second.source != first.source
			{
				continue;
			}
			for third in loose[i+2+j:count]
			{
				if third.origin != first.origin || third.source != first.source
				{
					continue;
				}
				group: [3]Visual_Blast_Sibling = {first, second, third};
				for index in 0 ..< len(group)-1
				{
					if group[index].mass < group[2].mass
					{
						group[index], group[2] = group[2], group[index];
					}
				}
				mass: f32 = min(group[0].mass, group[1].mass);
				if mass > best
				{
					chosen, best = group, mass;
				}
			}
		}
	}
	if !testing.expect(t, best > 0)
	{
		return;
	}
	if chosen[0].member > chosen[1].member
	{
		chosen[0], chosen[1] = chosen[1], chosen[0];
	}
	charge: physics.Vector3 = {0, 1.3, -4.4};
	positions: [3]physics.Vector3 = {{-1.55, 1.3, -4.4}, {1.85, 1.3, -4.4}, {-2.65, 1.3, -4.4}};
	for sibling, i in chosen
	{
		state, read := physics.body_get(&c.world, sibling.body);
		if !testing.expect_value(t, read, physics.Status.Ok)
		{
			return;
		}
		state.pose.position, state.velocity = positions[i], {};
		if !testing.expect_value(t, physics.body_apply(&c.world, sibling.body, state), physics.Status.Ok)
		{
			return;
		}
	}
	snapshot: blast_cover.Blast_Snapshot;
	defer blast_cover.case_blast_release_snapshot(&c, &snapshot);
	if !testing.expect_value(t, blast_cover.case_place_charge(&c, charge, 23), physics.Status.Ok) ||
		!testing.expect_value(t, blast_cover.case_blast_snapshot(&c, &snapshot), physics.Status.Ok)
	{
		return;
	}
	source: int = chosen[0].source;
	routing: ^blast_cover.Blast_Source = &snapshot.sources[source];
	first: int = routing.recipients.memory[int(chosen[0].member)].candidate;
	second: int = routing.recipients.memory[int(chosen[1].member)].candidate;
	shield: int = routing.recipients.memory[int(chosen[2].member)].candidate;
	if !testing.expectf(t, first >= 0 && second > first && shield < 0,
		"same origin=%d dense members=%v candidate ordinals=%v", chosen[0].origin,
		[3]destruction.Chunk_ID{chosen[0].member, chosen[1].member, chosen[2].member}, [3]int{first, second, shield})
	{
		return;
	}
	start: int = c.member_fracture_count;
	pre_shield, _ := physics.body_get(&c.world, chosen[2].body);
	for ordinal, index in ([2]int{first, second})
	{
		member: destruction.Chunk_ID = snapshot.targets.memory[ordinal].member;
		if index == 1
		{
			geometry, status := destruction.session_geometry(&c.session, chosen[index].token);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, member, geometry.members[0])
			{
				return;
			}
			slot: i32 = geometry.asset.chunks[int(member)].shape_slot;
			if !testing.expectf(t, slot != chosen[index].shape_slot, "later target dense shape slot=%d previous=%d", slot, chosen[index].shape_slot) ||
				!testing.expect_value(t, geometry.slot_identities[int(slot)], chosen[index].shape)
			{
				return;
			}
		}
		outcome, status := blast_cover.case_blast_fracture(&c, &snapshot, ordinal, nil, nil);
		if !testing.expectf(t, outcome == .Complete && status == .Ok,
			"same-origin snapshot candidate=%d member=%d mass=%g outcome=%v status=%v", ordinal, member, chosen[index].mass, outcome, status)
		{
			return;
		}
	}
	testing.expect_value(t, c.member_fracture_count, start+2);
	if !testing.expect_value(t, blast_cover.case_blast_apply_impulses(&c, &snapshot, nil), physics.Status.Ok)
	{
		return;
	}
	after_shield, after_read := physics.body_get(&c.world, chosen[2].body);
	testing.expect_value(t, after_read, physics.Status.Ok);
	testing.expect_value(t, after_shield, pre_shield);
	shielded, shield_route := destruction.session_geometry(&c.session, chosen[2].token);
	if !testing.expect_value(t, shield_route, destruction.Session_Status.Ok)
	{
		return;
	}
	shield_slot: i32 = shielded.asset.chunks[int(shielded.members[0])].shape_slot;
	testing.expect_value(t, shielded.slot_identities[int(shield_slot)], chosen[2].shape);
	testing.expect_value(t, shielded.mass, chosen[2].mass);
	mass: [2]f32;
	counts: [2]int;
	for token, index in c.tokens[:c.token_count]
	{
		if c.token_sources[index] != source
		{
			continue;
		}
		state, read := physics.body_get(&c.world, c.body_handles[index]);
		geometry, route := destruction.session_geometry(&c.session, token);
		if !testing.expect_value(t, read, physics.Status.Ok) || !testing.expect_value(t, route, destruction.Session_Status.Ok)
		{
			return;
		}
		for row, ordinal in ([2]int{first, second})
		{
			if math.vector3_length(math.vector3_subtract(state.pose.position, positions[ordinal])) > 0.48
			{
				continue;
			}
			sample: blast_cover.Blast_Sample = snapshot.targets.memory[row].sample;
			expected: physics.Vector3 = math.vector3_scale(sample.impulse, 1/sample.mass);
			delta: physics.Vector3 = math.vector3_subtract(state.velocity.linear, expected);
			testing.expectf(t, math.vector3_dot(delta, delta) < 0.0001,
				"candidate=%d native body=%v expected=%v actual=%v", row, c.body_handles[index], expected, state.velocity.linear);
			counts[ordinal] += 1;
			mass[ordinal] += geometry.mass;
		}
	}
	for ordinal, index in ([2]int{first, second})
	{
		sample: blast_cover.Blast_Sample = snapshot.targets.memory[ordinal].sample;
		testing.expect(t, counts[index] >= 2);
		testing.expectf(t, abs(mass[index]-sample.mass) < 1e-4*max(1, sample.mass),
			"candidate=%d original mass=%g final mass=%g", ordinal, sample.mass, mass[index]);
	}
}

visual_blast_load_displacement :: proc(owner: ^blast_cover.Case) -> scene.Availability
{
	drop, released, status := blast_cover.case_deck_displacement(owner);
	return .Available if status == .Ok && blast_cover.case_decks_displaced(drop, released) == .Present else .Unavailable;
}

visual_blast_parapet_only :: proc(t: ^testing.T)
{
	c: blast_cover.Case;
	defer testing.expect_value(t, blast_cover.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, blast_cover.case_create(&c), physics.Status.Ok)
	{
		return;
	}
	snapshot: blast_cover.Blast_Snapshot;
	defer blast_cover.case_blast_release_snapshot(&c, &snapshot);
	if !testing.expect_value(t, blast_cover.case_blast_snapshot(&c, &snapshot), physics.Status.Ok)
	{
		return;
	}
	if !testing.expect_value(t, assets.fracture_live_reserve(&c.live, &c.world_pool, c.token_count+2), physics.Status.Ok)
	{
		return;
	}
	change, route := visual_release_showcase_parapet(&c.session, c.tokens[1], 16);
	if !testing.expect_value(t, route, physics.Status.Ok)
	{
		return;
	}
	drop, dropped := visual_lower_showcase_parapet(&c.world, &c.session, change, 16);
	testing.expect_value(t, dropped, physics.Status.Ok);
	testing.expect(t, drop > 1);
	testing.expect_value(t, blast_cover.case_publish(&c, &snapshot, 1, change), physics.Status.Ok);
	testing.expect_value(t, visual_blast_load_displacement(&c), scene.Availability.Unavailable);
}

@(test)
visual_blast_registered_material_and_contacts :: proc(t: ^testing.T)
{
	for workers in 1 ..= 2
	{
		visual_blast_registered_history(t, workers);
	}
}

visual_blast_registered_history :: proc(t: ^testing.T, workers: int)
{
	started: time.Tick = time.tick_now();
	c: blast_cover.Case;
	defer testing.expect_value(t, blast_cover.case_destroy(&c), physics.Status.Ok);
	defer fmt.eprintfln("Blast registered history=Scripted workers=%d tick=%d/%d", workers, c.tick, blast_cover.STEPS);
	overlap: Visual_Material_Overlap;
	defer visual_material_overlap_destroy(&overlap);
	if !testing.expect_value(t, blast_cover.case_create(&c, workers), physics.Status.Ok) ||
		visual_material_observe(t, &c.world, &c.session, c.tokens[:c.token_count], &overlap, c.tick, 0, .Initial) != .Ok
	{
		return;
	}
	for c.tick < blast_cover.STEPS
	{
		revision: u32 = c.topology_revision;
		status: physics.Status = blast_cover.case_scripted_step(&c);
		phase: Visual_Material_Observation_Phase = .After_Step_With_Material if revision != c.topology_revision else .After_Step;
		if !testing.expectf(t, status == .Ok, "Blast history=Scripted workers=%d tick=%d status=%v", workers, c.tick, status) ||
			visual_material_observe(t, &c.world, &c.session, c.tokens[:c.token_count], &overlap, c.tick, c.operation_count, phase) != .Ok ||
			!testing.expectf(t, time.tick_since(started) <= VISUAL_INPUT_LIMIT, "Blast history=Scripted workers=%d exceeded 120 seconds at tick=%d", workers, c.tick)
		{
			return;
		}
	}
	visual_material_history_result(t, &overlap, "Blast", c.tick);
}
