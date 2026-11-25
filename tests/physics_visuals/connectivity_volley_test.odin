package physics_visuals

import "core:log"
import "core:testing"
import collections "entasis:collections"
import cooking "entasis:cooking"
import assets "entasis_examples:showcases/destruction_assets"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"

connectivity_test_supported_volley :: proc(t: ^testing.T, c: ^connectivity.Case, order: int)
{
	targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
	last: int : len(assets.BRIDGE_DEMO_TARGETS)/2;
	removed: [len(targets)-1]destruction.Chunk_ID;
	for &member, index in removed
	{
		member = targets[index] if index < last else targets[index+1];
	}
	if !testing.expect_value(t, connectivity_test_free_intact(c, removed[:]), physics.Status.Ok)
	{
		return;
	}
	for member, index in removed
	{
		if !testing.expect_value(t, connectivity_test_member_state(t, c, member), connectivity.Target_State.Loose) ||
			!testing.expect_value(t, physics.body_set_pose(&c.world, c.member_bodies[member], physics.pose({4*f32(index), 2, 40})), physics.Status.Ok)
		{
			return;
		}
	}
	origins: [2]destruction.Chunk_ID = {targets[last], assets.BRIDGE_PAYLOAD_FIRST};
	initial: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, c);
	shots: [2]Connectivity_Test_Contact = connectivity_test_volley(t, c, origins, order);
	defer for shot in shots
	{
		delete(shot.loads);
	}
	testing.expect(t, shots[0].estimate == .Present || shots[1].estimate == .Present);
	if !testing.expect_value(t, c.runtime_cut_count, 0) || !testing.expect_value(t, c.proposal_count, 2)
	{
		return;
	}
	cut_status: physics.Status = connectivity.case_cut_after_contacts(c);
	if !testing.expectf(t, cut_status == .Ok, "supported volley order=%d tick=%d operation=%s requests=%d complete=%d status=%v",
		order, c.tick, c.operation, c.admitted_count, c.runtime_cut_count, cut_status) ||
		!testing.expect_value(t, c.admitted_count, 2) ||
		!testing.expect_value(t, c.runtime_cut_count+c.no_cut_count+c.numerical_refusal_count, 2) ||
		!testing.expect(t, c.runtime_cut_count > 0) || !testing.expect_value(t, c.cut_event_count, c.runtime_cut_count) ||
		!testing.expect(t, c.runtime_bisection_count >= c.runtime_cut_count)
	{
		return;
	}
	cut_source: [2]collections.Presence_Status;
	matched_events: int;
	for shot, index in shots
	{
		matches: int;
		for event in c.cut_events[:c.cut_event_count]
		{
			if event.tick == c.tick && math.vector3_length(math.vector3_subtract(event.point, shot.point)) <= .002 &&
				math.vector3_length(math.vector3_subtract(event.normal, shot.normal)) <= .002 && abs(event.impulse-shot.impulse) <= .01
			{
				matches += 1;
			}
		}
		testing.expect(t, matches <= 1);
		if matches == 1
		{
			cut_source[index] = .Present;
			matched_events += 1;
		}
	}
	testing.expect_value(t, matched_events, c.cut_event_count);
	supported := make([]bool, c.member_count);
	defer delete(supported);
	for origin, member in c.member_origins[:c.member_count]
	{
		if origin == origins[0] || origin == origins[1]
		{
			supported[member] = connectivity_test_member_state(t, c, destruction.Chunk_ID(member)) == .Supported;
		}
	}
	if !testing.expect_value(t, connectivity.case_support_step(c), physics.Status.Ok)
	{
		return;
	}
	before := make([]physics.Body_State, c.token_count);
	defer delete(before);
	for handle, index in c.body_handles[:c.token_count]
	{
		status: physics.Status;
		before[index], status = physics.body_get(&c.world, handle);
		testing.expect_value(t, status, physics.Status.Ok);
	}
	if !testing.expect_value(t, connectivity.case_commit_supported_impacts(c, c.reactions[:c.member_count]), physics.Status.Ok)
	{
		return;
	}
	released_after_support, dynamic_recipients: int;
	for token, index in c.tokens[:c.token_count]
	{
		state: physics.Body_State = before[index];
		geometry, geometry_status := destruction.session_geometry(&c.session, token);
		after, body_status := physics.body_get(&c.world, c.body_handles[index]);
		if !testing.expect_value(t, geometry_status, destruction.Session_Status.Ok) || !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return;
		}
		linear, moment: physics.Vector3;
		for member in geometry.members
		{
			for origin, source in origins
			{
				if c.member_origins[member] != origin || state.local_inertia.inverse_mass == 0
				{
					continue;
				}
				if supported[member] && cut_source[source] == .Present
				{
					released_after_support += 1;
				}
				fraction: f32 = geometry.asset.chunks[member].mass/f32(initial.origin_mass[origin]);
				for load in shots[source].loads[:shots[source].count]
				{
					impulse: physics.Vector3 = math.vector3_scale(load.impulse, fraction);
					linear = math.vector3_add(linear, impulse);
					moment = math.vector3_add(moment, math.vector3_cross(math.vector3_subtract(load.point, state.pose.position), impulse));
				}
			}
		}
		if math.vector3_length(linear) > 0
		{
			dynamic_recipients += 1;
		}
		inertia: math.Symmetric3x3 = math.symmetric3x3_rotation_sandwich(math.matrix3x3_from_quaternion(state.pose.orientation),
			state.local_inertia.inverse_inertia_tensor);
		velocity: physics.Vector3 = math.vector3_add(state.velocity.linear, math.vector3_scale(linear, state.local_inertia.inverse_mass));
		angular: physics.Vector3 = math.vector3_add(state.velocity.angular, math.symmetric3x3_transform(moment, inertia));
		testing.expectf(t, math.vector3_length(math.vector3_subtract(after.velocity.linear, velocity)) < .003,
			"order=%d body=%v linear=%v expected=%v", order, c.body_handles[index], after.velocity.linear, velocity);
		testing.expectf(t, math.vector3_length(math.vector3_subtract(after.velocity.angular, angular)) < .003,
			"order=%d body=%v angular=%v expected=%v", order, c.body_handles[index], after.velocity.angular, angular);
	}
	testing.expectf(t, released_after_support > 0 && dynamic_recipients >= 3,
		"order=%d support released %d struck leaves across %d impulse recipients", order, released_after_support, dynamic_recipients);
	connectivity_test_inventory(t, connectivity_test_snapshot(t, c));
}

Connectivity_Test_Volley_Publications :: struct
{
	parents: [2]destruction.Session_Shape_Identity,
	sequences: [2]u64,
}

connectivity_test_volley_publication :: proc(user: rawptr, _: ^connectivity.Case, change: destruction.Session_Change,
	predecessor: destruction.Session_Shape_Identity) -> physics.Status
{
	results := (^Connectivity_Test_Volley_Publications)(user);
	for parent, index in results.parents
	{
		if parent == predecessor && results.sequences[index] == 0
		{
			results.sequences[index] = change.sequence;
			return .Ok;
		}
	}
	return .Invalid_Description;
}

connectivity_test_dynamic_volley :: proc(t: ^testing.T, c: ^connectivity.Case, order: int)
{
	origins: [2]destruction.Chunk_ID = {assets.BRIDGE_DEMO_TARGETS[len(assets.BRIDGE_DEMO_TARGETS)/2], assets.BRIDGE_PAYLOAD_FIRST};
	current: [2]destruction.Chunk_ID = {destruction.CHUNK_ID_NONE, destruction.CHUNK_ID_NONE};
	victim: destruction.Chunk_ID = destruction.CHUNK_ID_NONE;
	weights: [2]f32;
	for origin in origins
	{
		current, weights = {destruction.CHUNK_ID_NONE, destruction.CHUNK_ID_NONE}, {};
		for token in c.tokens[:c.token_count]
		{
			geometry, status := destruction.session_geometry(&c.session, token);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			if len(geometry.members) != 1
			{
				continue;
			}
			member: destruction.Chunk_ID = geometry.members[0];
			if connectivity_test_member_state(t, c, member) != .Loose
			{
				continue;
			}
			if c.member_origins[member] != origin
			{
				if victim == destruction.CHUNK_ID_NONE || member < victim
				{
					victim = member;
				}
				continue;
			}
			if geometry.mass > weights[0]
			{
				current[1], weights[1] = current[0], weights[0];
				current[0], weights[0] = member, geometry.mass;
			}
			else if geometry.mass > weights[1]
			{
				current[1], weights[1] = member, geometry.mass;
			}
		}
		if current[1] != destruction.CHUNK_ID_NONE
		{
			break;
		}
	}
	if !testing.expectf(t, current[1] != destruction.CHUNK_ID_NONE && victim != destruction.CHUNK_ID_NONE &&
		victim < max(current[0], current[1]), "no two independent same-origin shards above a removable current row: %v, victim %d", current, victim)
	{
		return;
	}
	results: Connectivity_Test_Volley_Publications;
	retired: [3]physics.Body_Handle = {c.member_bodies[victim], c.member_bodies[current[0]], c.member_bodies[current[1]]};
	old_tokens: [3]destruction.Fracture_Token = {c.member_tokens[victim], c.member_tokens[current[0]], c.member_tokens[current[1]]};
	for member, index in current
	{
		results.parents[index] = connectivity_test_identity(t, c, member);
		if !testing.expect_value(t, physics.body_set_pose(&c.world, retired[index+1], physics.pose({8*f32(index), 10, 25})), physics.Status.Ok) ||
			!testing.expect_value(t, physics.body_set_velocity(&c.world, retired[index+1], {}), physics.Status.Ok)
		{
			return;
		}
	}
	if !testing.expect(t, results.parents[0] != results.parents[1]) ||
		!testing.expect_value(t, physics.body_set_pose(&c.world, retired[0], physics.pose({20, 10, 40})), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&c.world, retired[0], {}), physics.Status.Ok) ||
		!testing.expect_value(t, physics.bodies_sleep_group(&c.world, retired[:1]), physics.Status.Ok)
	{
		return;
	}
	cleared, clear_status := connectivity.case_clear_rubble(c);
	if !testing.expect_value(t, clear_status, physics.Status.Ok) || !testing.expect_value(t, cleared.count, 1)
	{
		return;
	}
	moved: int;
	for token, index in old_tokens[1:]
	{
		geometry, status := destruction.session_geometry(&c.session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		member: destruction.Chunk_ID = geometry.members[0];
		if current[index] != member
		{
			moved += 1;
		}
		current[index] = member;
		testing.expect_value(t, connectivity_test_identity(t, c, member), results.parents[index]);
	}
	testing.expect(t, moved > 0);
	testing.expect_value(t, c.member_origins[current[0]], c.member_origins[current[1]]);
	shots: [2]Connectivity_Test_Contact = connectivity_test_volley(t, c, current, order);
	defer for shot in shots
	{
		delete(shot.loads);
	}
	solved: [2]physics.Body_State;
	centers: [2]physics.Vector3;
	for member, index in current
	{
		state, status := physics.body_get(&c.world, c.member_bodies[member]);
		geometry, route := destruction.session_geometry(&c.session, c.member_tokens[member]);
		if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect_value(t, route, destruction.Session_Status.Ok) ||
			!testing.expect(t, shots[index].impulse > 0)
		{
			return;
		}
		solved[index], centers[index] = state, geometry.local_center;
	}
	c.publication_consumer, c.publication_context = connectivity_test_volley_publication, &results;
	defer c.publication_consumer, c.publication_context = nil, nil;
	cut_status: physics.Status = connectivity.case_cut_after_contacts(c);
	if !testing.expectf(t, cut_status == .Ok, "dynamic volley order=%d tick=%d operation=%s selected=%v proposals=%v complete=%d status=%v",
		order, c.tick, c.operation, current, c.cut_proposals[:c.proposal_count], c.runtime_cut_count, cut_status) ||
		!testing.expect_value(t, connectivity.case_support_step(c), physics.Status.Ok) ||
		!testing.expect_value(t, connectivity.case_commit_supported_impacts(c, c.reactions[:c.member_count]), physics.Status.Ok) ||
		!testing.expectf(t, results.sequences[0] != 0 && results.sequences[1] != 0 && results.sequences[0] != results.sequences[1],
			"distinct shard recuts %v for same-origin leaves %v", results.sequences, results.parents)
	{
		return;
	}
	counts: [2]int;
	reused: int;
	for token, index in c.tokens[:c.token_count]
	{
		geometry, route := destruction.session_geometry(&c.session, token);
		body, status := physics.body_get(&c.world, c.body_handles[index]);
		if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect_value(t, route, destruction.Session_Status.Ok)
		{
			return;
		}
		for old_handle, old in retired
		{
			if old_handle == c.body_handles[index]
			{
				testing.expect(t, old_tokens[old] != token);
				reused += 1;
			}
		}
		for member in geometry.members
		{
			identity: destruction.Session_Shape_Identity = geometry.slot_identities[geometry.asset.chunks[member].shape_slot];
			for sequence, source in results.sequences
			{
				if identity.sequence != sequence
				{
					continue;
				}
				delta: physics.Vector3 = math.quaternion_transform(math.vector3_subtract(geometry.local_center, centers[source]),
					solved[source].pose.orientation);
				expected: physics.Vector3 = math.vector3_add(solved[source].velocity.linear, math.vector3_cross(solved[source].velocity.angular, delta));
				testing.expect(t, math.vector3_length(math.vector3_subtract(body.velocity.linear, expected)) < .003);
				testing.expect(t, math.vector3_length(math.vector3_subtract(body.velocity.angular, solved[source].velocity.angular)) < .003);
				counts[source] += 1;
			}
		}
	}
	testing.expectf(t, min(counts[0], counts[1]) >= 3 && reused > 0, "recut children %v, recycled handles %d", counts, reused);
	for token in old_tokens
	{
		_, status := destruction.session_body(&c.session, token);
		testing.expect_value(t, status, destruction.Session_Status.Stale);
	}
}

// two tilted boxes form a shallow trough. an off-center sphere contact gives
// each box its own solved normal and a measurable angular impulse
connectivity_test_seam :: proc(t: ^testing.T, c: ^connectivity.Case, workers: int)
{
	if !testing.expect_value(t, connectivity.case_create(c, workers), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok);
	if !testing.expect_value(t, destruction.session_unregister(&c.session, c.root), destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.asset_destroy(&c.asset), destruction.Asset_Status.Ok) ||
		!testing.expect_value(t, cooking.cooked_hull_destroy(&c.hulls[0]), physics.Status.Ok)
	{
		return;
	}
	points: [8]physics.Vector3;
	for &point, i in points
	{
		point = {.6*f32(2*(i&1)-1), .3*f32(2*((i>>1)&1)-1), .6*f32(2*((i>>2)&1)-1)};
	}
	status: physics.Status;
	c.hulls[0], status = cooking.cook_hull(&c.cooking_context, points[:]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	chunks: [3]destruction.Chunk;
	bonds: [2]destruction.Bond;
	for &chunk in chunks
	{
		chunk = {parent=destruction.CHUNK_ID_NONE, support=.Support, mass=8, material=physics.material_default(), local_pose=physics.pose()};
	}
	chunks[0].anchor, chunks[0].local_pose.position.y = .World, -.6;
	for &joint, side in bonds
	{
		sign: f32 = -1 if side == 0 else 1;
		orientation := math.quaternion_from_axis_angle({0, 0, 1}, sign*.5);
		corner := math.quaternion_transform({-sign*.6, .3, 0}, orientation);
		chunks[side+1].local_pose = physics.pose(math.vector3_scale(corner, -1), orientation);
		joint = {a=0, b=destruction.Chunk_ID(side+1), centroid={sign*.45, -.3, 0}, normal={0, 1, 0}, area=1, strength=1};
		c.member_origins[side+1] = destruction.Chunk_ID(assets.BRIDGE_PAYLOAD_FIRST+side);
	}
	asset_status: destruction.Asset_Status;
	c.asset, asset_status = destruction.asset_create(&c.cooking_context, {chunks=chunks[:], bonds=bonds[:], shape_slots=c.slots[:1]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	location := physics.Vector3{0, 15, 25};
	route: destruction.Session_Status;
	c.root, route = destruction.session_create_compound(&c.session, {asset=&c.asset, pose=physics.pose(location),
		material=physics.material_default(), activity=physics.body_activity(.01, 64)}, pose_frame=.Asset_Origin);
	if !testing.expect_value(t, route, destruction.Session_Status.Ok)
	{
		return;
	}
	c.tokens[0], c.member_count, c.bond_count = c.root, len(chunks), len(bonds);
	c.body_handles[0], route = destruction.session_body(&c.session, c.root);
	if !testing.expect_value(t, route, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, connectivity.case_refresh_members(c), physics.Status.Ok)
	{
		return;
	}
	ray := physics.ray(math.vector3_add(location, {0, 3, .18}), {0, -1, 0}, 6);
	if !testing.expect_value(t, connectivity.case_launch(c, ray, 3), physics.Status.Ok)
	{
		return;
	}
	for _ in 0 ..< 10
	{
		if connectivity_test_solve_contacts(t, c) != .Ok
		{
			return;
		}
		if c.shot_impact_count > 0
		{
			break;
		}
	}
	root, body_status := physics.body_get(&c.world, c.body_handles[0]);
	if !testing.expect_value(t, body_status, physics.Status.Ok) || !testing.expect_value(t, c.shot_impact_count, 1)
	{
		return;
	}
	shot := connectivity_test_solved_shot(t, c, &c.projectiles[0], c.body_handles[0], root.pose.position);
	defer delete(shot.loads);
	if !testing.expectf(t, shot.estimate == .Missing && shot.count >= 2 && shot.positive_normal_dot < connectivity.PROJECTILE_REACTION_NORMAL_ALIGNMENT,
		"W%d trough solved loads=%d normal dot=%f estimate=%v", workers, shot.count, shot.positive_normal_dot, shot.estimate) ||
		!testing.expect(t, c.proposal_count <= 1)
	{
		return;
	}
	// release both test blocks through the ordinary Session publication
	release := [2]destruction.Session_Damage{{bond=0, amount=1}, {bond=1, amount=1}};
	if !testing.expect_value(t, connectivity.case_apply_damage(c, c.root, release[:]), physics.Status.Ok) ||
		!testing.expect_value(t, connectivity.case_support_step(c), physics.Status.Ok) ||
		!testing.expect_value(t, c.token_count, 3)
	{
		return;
	}
	before: [2]physics.Body_State;
	for &body, side in before
	{
		body, status = physics.body_get(&c.world, c.member_bodies[side+1]);
		if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect(t, body.local_inertia.inverse_mass > 0)
		{
			return;
		}
	}
	if !testing.expect_value(t, connectivity.case_commit_supported_impacts(c, c.reactions[:c.member_count]), physics.Status.Ok)
	{
		return;
	}
	for body, side in before
	{
		linear, moment: physics.Vector3;
		for load in shot.loads[:shot.count]
		{
			if (load.point.x < location.x) != (side == 0)
			{
				continue;
			}
			linear = math.vector3_add(linear, load.impulse);
			moment = math.vector3_add(moment, math.vector3_cross(math.vector3_subtract(load.point, body.pose.position), load.impulse));
		}
		after, after_status := physics.body_get(&c.world, c.member_bodies[side+1]);
		inertia := math.symmetric3x3_rotation_sandwich(math.matrix3x3_from_quaternion(body.pose.orientation), body.local_inertia.inverse_inertia_tensor);
		velocity := math.vector3_add(body.velocity.linear, math.vector3_scale(linear, body.local_inertia.inverse_mass));
		angular := math.vector3_add(body.velocity.angular, math.symmetric3x3_transform(moment, inertia));
		testing.expect_value(t, after_status, physics.Status.Ok);
		testing.expect(t, math.vector3_length(linear) > .01 && math.vector3_length(moment) > .01);
		testing.expect(t, math.vector3_length(math.vector3_subtract(after.velocity.linear, velocity)) < .003);
		testing.expect(t, math.vector3_length(math.vector3_subtract(after.velocity.angular, angular)) < .003);
	}
	log.infof("W%d trough received %d solved reactions, minimum positive normal dot %.6f", workers, shot.count, shot.positive_normal_dot);
}

@(test)
connectivity_test_release_volley :: proc(t: ^testing.T)
{
	c: ^connectivity.Case = new(connectivity.Case);
	defer free(c);
	defer testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok);
	for workers in 1 ..= 2
	{
		connectivity_test_seam(t, c, workers);
		for order in 0 ..< 2
		{
			if !testing.expect_value(t, connectivity.case_create(c, workers), physics.Status.Ok)
			{
				return;
			}
			connectivity_test_supported_volley(t, c, order);
			if c.runtime_cut_count > 0
			{
				connectivity_test_dynamic_volley(t, c, order);
			}
			if !testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok)
			{
				return;
			}
		}
	}
}

@(test)
connectivity_test_bank_contacts :: proc(t: ^testing.T)
{
	c: connectivity.Case;
	defer testing.expect_value(t, connectivity.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, connectivity.case_create(&c), physics.Status.Ok)
	{
		return;
	}
	before: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, &c);
	for point in assets.BRIDGE_BANK_PROBES
	{
		focus: f32 : 4;
		origin: physics.Vector3 = math.vector3_add(point, {0, focus, 0});
		ray: physics.Ray = physics.ray(origin, {0, -1, 0}, 12);
		target, target_status := connectivity.case_target(&c, ray);
		if !testing.expect_value(t, target_status, physics.Status.Ok) ||
			!testing.expect_value(t, target.state, connectivity.Target_State.Fixed) ||
			!testing.expectf(t, abs(target.point.y-point.y) <= .002, "bank at z=%f visible=%f native=%f", point.z, point.y, target.point.y)
		{
			return;
		}
		before_impact: int = c.shot_impact_count;
		if !testing.expect_value(t, connectivity.case_launch(&c, ray, focus), physics.Status.Ok) || connectivity_test_flight(t, &c) != .Ok
		{
			return;
		}
		testing.expect_value(t, c.shot_impact_count, before_impact+1);
		testing.expect_value(t, c.last_hit_result, connectivity.Hit_Result.Fixed);
	}
	// expose the two buried foundation faces to a horizontal shot
	floor, floor_status := physics.static_get(&c.world, c.floor);
	if !testing.expect_value(t, floor_status, physics.Status.Ok)
	{
		return;
	}
	floor.pose.position.y -= 7;
	if !testing.expect_value(t, physics.static_set_pose(&c.world, c.floor, floor.pose), physics.Status.Ok)
	{
		return;
	}
	for bearing in assets.BRIDGE_BEARINGS
	{
		point: physics.Vector3 = before.positions[bearing];
		ray: physics.Ray = physics.ray({point.x, point.y, -5}, {0, 0, 1}, 7);
		hit, pick_status := connectivity.case_target(&c, ray);
		if !testing.expect_value(t, pick_status, physics.Status.Ok) || !testing.expect_value(t, hit.state, connectivity.Target_State.Fixed) ||
			!testing.expect_value(t, hit.chunk, bearing) || !testing.expect_value(t, connectivity.case_launch(&c, ray, 3.3), physics.Status.Ok) ||
			connectivity_test_flight(t, &c) != .Ok
		{
			return;
		}
		testing.expect_value(t, c.last_hit_result, connectivity.Hit_Result.Fixed);
	}
	sky: physics.Ray = physics.ray({0, 21, -4}, {0, 1, 0}, 10);
	before_misses: int = c.shot_impact_count;
	started: u64 = c.tick;
	for _ in 0 ..= connectivity.PROJECTILE_COUNT
	{
		if !testing.expect_value(t, connectivity.case_launch(&c, sky, 0), physics.Status.Ok)
		{
			return;
		}
		raw, raw_status := physics.ray_cast_closest(&c.world, sky);
		_, filtered := connectivity.case_target(&c, sky);
		if !testing.expect_value(t, raw_status, physics.Status.Ok) || !testing.expect_value(t, filtered, physics.Status.Not_Found)
		{
			return;
		}
		handle, body_status := physics.collidable_body_handle(raw.collidable);
		matches: int;
		for ball in c.projectiles
		{
			if ball.body == handle && ball.state == .Flight
			{
				matches += 1;
			}
		}
		testing.expect_value(t, body_status, physics.Status.Ok);
		testing.expect_value(t, matches, 1);
	}
	testing.expect_value(t, c.tick, started);
	testing.expect_value(t, connectivity_test_projectile_count(&c, .Flight), connectivity.PROJECTILE_COUNT);
	if !testing.expect_value(t, connectivity.case_step(&c), physics.Status.Ok)
	{
		return;
	}
	for ball in c.projectiles
	{
		body, status := physics.body_get(&c.world, ball.body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, body.pose.position.y > sky.origin.y+connectivity.PROJECTILE_MUZZLE_OFFSET);
	}
	if connectivity_test_flight(t, &c) != .Ok
	{
		return;
	}
	testing.expect_value(t, c.shot_impact_count, before_misses);
	testing.expect_value(t, c.last_hit_result, connectivity.Hit_Result.Miss);
	testing.expect_value(t, c.shot_damage_count, 0);
	testing.expect_value(t, c.runtime_cut_count, 0);
	after: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, &c);
	testing.expect_value(t, after.health, before.health);
}
