package physics_visuals

import "core:log"
import "core:mem"
import "core:testing"
import "core:time"
import collections "entasis:collections"
import assets "entasis_examples:showcases/destruction_assets"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"

connectivity_test_projectile_strength :: proc(t: ^testing.T, c: ^connectivity.Case)
{
	impulses, departure_speeds: [2]f32;
	member: destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS[0];
	ray: physics.Ray = connectivity.case_target_ray(member);
	focus: f32 = math.vector3_dot(math.vector3_subtract(connectivity.case_aim_point(member), ray.origin), ray.direction);
	for sample in 0 ..< len(impulses)
	{
		if !testing.expect_value(t, connectivity.case_create(c), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok);
		if sample == 0
		{
			status: physics.Status;
			c.projectile_inertia, status = physics.shape_registered_inertia(&c.world, c.projectile_shape, 68);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
		}
		original: destruction.Session_Shape_Identity = connectivity_test_identity(t, c, member);
		if !testing.expect_value(t, connectivity.case_launch(c, ray, focus), physics.Status.Ok) ||
			connectivity_test_flight(t, c) != .Ok ||
			!testing.expect_value(t, c.shot_impact_count, 1) ||
			!testing.expect_value(t, c.runtime_cut_count, 1)
		{
			return;
		}
		testing.expect_value(t, c.cut_predecessor, original);
		testing.expect_value(t, c.supported_payload_members, assets.BRIDGE_PAYLOAD_COUNT);
		impulses[sample] = c.cut_impulse;
		momentum, mass: f32;
		for child in c.cut_members[:c.cut_member_count]
		{
			testing.expect_value(t, c.member_origins[child], member);
			body, status := physics.body_get(&c.world, c.member_bodies[child]);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			if body.local_inertia.inverse_mass == 0
			{
				continue;
			}
			child_mass: f32 = c.current_asset.chunks[child].mass;
			momentum += child_mass*math.vector3_dot(body.velocity.linear, ray.direction);
			mass += child_mass;
		}
		if !testing.expect(t, mass > 0)
		{
			return;
		}
		departure_speeds[sample] = momentum/mass;
	}
	testing.expectf(t, impulses[0] > 0 && impulses[1] >= 1.05*impulses[0],
		"solved first-stone impulse control=%f candidate=%f", impulses[0], impulses[1]);
	testing.expectf(t, departure_speeds[0] > 0 && departure_speeds[1] >= 1.05*departure_speeds[0],
		"first-stone mass-weighted departure speed control=%f candidate=%f", departure_speeds[0], departure_speeds[1]);
	log.infof("Watchtower first-hit impulse %f -> %f, rubble departure speed %f -> %f",
		impulses[0], impulses[1], departure_speeds[0], departure_speeds[1]);
}

connectivity_test_roadway_joins :: proc(t: ^testing.T, c: ^connectivity.Case)
{
	center_tracks: [5]f32 = {-0.70, -0.38, 0, 0.37, 0.70};
	threshold_tracks: [3]f32 = {-0.35, 0, 0.35};
	Roadway_Join :: struct
	{
		first, last: int,
		start_y, minimum_y: f32,
		tracks: []f32,
	}
	joins: [2]Roadway_Join = {
		{607, 632, 6.60, 5.82, center_tracks[:]},
		{1548, 1570, 4.00, 3.15, threshold_tracks[:]},
	};
	sides: [2]f32 = {-1, 1};
	for join, index in joins
	{
		for side in sides
		{
			for sample in join.first ..= join.last
			{
				x: f32 = side*f32(sample)/100;
				for z in join.tracks
				{
					target, status := connectivity.case_target(c, physics.ray({x, join.start_y, z}, {0, -1, 0}, 2));
					if !testing.expectf(t, status == .Ok && target.state == .Supported && target.point.y >= join.minimum_y,
						"roadway x=%f z=%f status=%v state=%v y=%f", x, z, status, target.state, target.point.y)
					{
						return;
					}
					role: assets.Bridge_Role = connectivity.case_member_role(c, target.chunk);
					testing.expectf(t, role == .Deck || (index == 1 && role == .Plinth),
						"roadway x=%f z=%f hit %v chunk %d", x, z, role, target.chunk);
				}
			}
		}
	}
}

connectivity_test_crown_probes :: proc() -> [2]destruction.Chunk_ID
{
	probes: [2]destruction.Chunk_ID = {destruction.CHUNK_ID_NONE, destruction.CHUNK_ID_NONE};
	distance_to_crown: [2]f32 = {1, 1};
	roles: [assets.BRIDGE_CHUNK_COUNT]assets.Bridge_Role = assets.BRIDGE_ROLES;
	for chunk, index in assets.BRIDGE_CHUNKS
	{
		point: physics.Vector3 = chunk.local_pose.position;
		side: int = 0 if point.x < 0 else 1;
		if roles[index] == .Deck && abs(point.z) < .10 && abs(point.x) < distance_to_crown[side]
		{
			probes[side], distance_to_crown[side] = destruction.Chunk_ID(index), abs(point.x);
		}
	}
	return probes;
}

connectivity_test_base_joint :: proc(bond: destruction.Bond, a, b, pier: assets.Bridge_Role) -> collections.Presence_Status
{
	return .Present if abs(bond.normal.y) > .95 && ((a == .Plinth && b == pier) || (b == .Plinth && a == pier)) else .Missing;
}

connectivity_test_asymmetric_patches :: proc(t: ^testing.T, c: ^connectivity.Case, side: int)
{
	pier: assets.Bridge_Role = .Left_Pier if side == 0 else .Right_Pier;
	remote_zone: assets.Bridge_Zone = .Right_Approach if side == 0 else .Left_Approach;
	areas, positions, reactions: [2]f64;
	for arm in 0 ..< 2
	{
		if !testing.expect_value(t, connectivity.case_create(c), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok);
		view, route := destruction.session_component_view(&c.session, c.root);
		if !testing.expect_value(t, route, destruction.Session_Status.Ok)
		{
			return;
		}
		remote: destruction.Chunk_ID = destruction.CHUNK_ID_NONE;
		mass, moment: f64;
		for member in view.geometry.members
		{
			chunk: destruction.Chunk = view.geometry.asset.chunks[member];
			if connectivity.case_member_center_payload(c, member) == .Present
			{
				mass += f64(chunk.mass);
				moment += f64(chunk.mass)*f64(chunk.local_pose.position.x);
			}
			if connectivity.case_member_zone(c, member) == remote_zone && connectivity.case_member_role(c, member) == .Deck
			{
				remote = member;
			}
		}
		if !testing.expect(t, remote != destruction.CHUNK_ID_NONE)
		{
			return;
		}
		identity := connectivity_test_identity(t, c, remote);
		base: [2]connectivity.Bearing_Footing;
		roles := [2]assets.Bridge_Role{.Left_Pier, .Right_Pier};
		for bond, index in view.geometry.asset.bonds
		{
			a, b := connectivity.case_member_role(c, bond.a), connectivity.case_member_role(c, bond.b);
			for role, foot in roles
			{
				if connectivity_test_base_joint(bond, a, b, role) == .Present
				{
					connectivity.case_bearing_patch(&base[foot], bond, 1, view.interfaces[index].vertices);
				}
			}
		}
		intact_x: f64 = base[side].weighted[0]/base[side].area;
		opposite_x: f64 = base[1-side].weighted[0]/base[1-side].area;
		intact_load: f64 = (mass*opposite_x-moment)/(opposite_x-intact_x);
		mean: f64 = intact_load/(base[side].area*c.bearing_load_per_area[side]);
		span: f64 = base[side].upper[0]-base[side].lower[0];
		direction: f64 = -1 if side == arm else 1;
		commands: [assets.BRIDGE_BOND_COUNT]destruction.Session_Damage;
		count: int;
		for joint, index in view.geometry.asset.bonds
		{
			if connectivity_test_base_joint(joint, connectivity.case_member_role(c, joint.a), connectivity.case_member_role(c, joint.b), pier) == .Missing
			{
				continue;
			}
			fraction: f64 = mean+direction*.3*(f64(joint.centroid.x)-intact_x)/span;
			commands[count] = {bond=destruction.Bond_ID(index), amount=f32((1-fraction)*f64(joint.strength))};
			count += 1;
		}
		if !testing.expect_value(t, connectivity.case_apply_damage(c, c.root, commands[:count]), physics.Status.Ok)
		{
			return;
		}
		view, route = destruction.session_component_view(&c.session, c.root);
		if !testing.expect_value(t, route, destruction.Session_Status.Ok)
		{
			return;
		}
		base[side] = {};
		first_moment: f64;
		for command in commands[:count]
		{
			joint: destruction.Bond = view.geometry.asset.bonds[command.bond];
			fraction: f64 = f64(view.bond_health[command.bond])/f64(joint.strength);
			areas[arm] += f64(joint.area)*fraction;
			first_moment += f64(joint.area)*fraction*f64(joint.centroid.x);
			connectivity.case_bearing_patch(&base[side], joint, fraction, view.interfaces[command.bond].vertices);
		}
		positions[arm] = first_moment/areas[arm];
		loads := connectivity.case_bearing_reactions(base[0], base[1], mass, moment/mass);
		reactions[arm] = loads[side];
		testing.expect(t, abs(loads[0]+loads[1]-mass) < 1e-8*mass);
		testing.expect(t, abs(loads[side]*positions[arm]+loads[1-side]*opposite_x-moment) < 1e-8*mass);
		testing.expect(t, (loads[side] > areas[arm]*c.bearing_load_per_area[side]) == (arm == 1));
		sequence: u64 = c.session.sequence;
		if !testing.expect_value(t, connectivity.case_support_step(c), physics.Status.Ok)
		{
			return;
		}
		testing.expect(t, (c.session.sequence > sequence) == (arm == 1));
		testing.expect_value(t, connectivity_test_member_state(t, c, remote), connectivity.Target_State.Supported);
		testing.expect_value(t, connectivity_test_identity(t, c, remote), identity);
	}
	testing.expect(t, abs(areas[0]-areas[1]) < 1e-6*areas[0]);
	testing.expect(t, abs(positions[0]-positions[1]) > 1e-3 && reactions[1] > reactions[0]);
}

connectivity_test_support_mutations :: proc(t: ^testing.T, c: ^connectivity.Case, probes: [2]destruction.Chunk_ID)
{
	roles: [assets.BRIDGE_CHUNK_COUNT]assets.Bridge_Role = assets.BRIDGE_ROLES;
	chunks: [assets.BRIDGE_CHUNK_COUNT]destruction.Chunk = assets.BRIDGE_CHUNKS;
	payload_end :: assets.BRIDGE_PAYLOAD_FIRST+assets.BRIDGE_PAYLOAD_COUNT;
	for witness in 0 ..< 2
	{
		if !testing.expect_value(t, connectivity.case_create(c), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok);
		commands: [assets.BRIDGE_BOND_COUNT]destruction.Session_Damage;
		count: int;
		for bond, index in assets.BRIDGE_BONDS
		{
			if witness == 0
			{
				if connectivity_test_base_joint(bond, roles[bond.a], roles[bond.b], .Left_Pier) == .Missing
				{
					continue;
				}
			}
			else if int(bond.a) < assets.BRIDGE_PAYLOAD_FIRST || int(bond.a) >= payload_end ||
				int(bond.b) < assets.BRIDGE_PAYLOAD_FIRST || int(bond.b) >= payload_end ||
				(chunks[bond.a].local_pose.position.x < 0) == (chunks[bond.b].local_pose.position.x < 0)
			{
				continue;
			}
			commands[count] = {bond=destruction.Bond_ID(index), amount=bond.strength};
			count += 1;
		}
		root: destruction.Fracture_Token = c.root;
		tokens: int = c.token_count;
		revision: u32 = c.topology_revision;
		sequence: u64 = c.session.sequence;
		if !testing.expectf(t, count > 0, "support witness %d selected no joints", witness) ||
			!testing.expect_value(t, connectivity.case_apply_damage(c, root, commands[:count]), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, c.root, root);
		testing.expect_value(t, c.token_count, tokens);
		testing.expect_value(t, c.topology_revision, revision);
		testing.expect_value(t, c.session.sequence, sequence+1);
		testing.expect_value(t, c.supported_payload_members, assets.BRIDGE_PAYLOAD_COUNT);
		view: destruction.Session_Component_View;
		view_status: destruction.Session_Status;
		view, view_status = destruction.session_component_view(&c.session, root);
		if !testing.expect_value(t, view_status, destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, view.bond_health[commands[0].bond], f32(0));
		for member in probes
		{
			testing.expect_value(t, c.member_tokens[member], root);
			testing.expect_value(t, c.member_bodies[member], view.body);
			testing.expect_value(t, connectivity_test_member_state(t, c, member), connectivity.Target_State.Supported);
		}
		if !testing.expect_value(t, connectivity.case_step(c), physics.Status.Ok)
		{
			return;
		}
		testing.expectf(t, c.topology_revision > revision && c.token_count > tokens,
			"support witness %d did not partition on the first normal step", witness);
		for member in probes
		{
			routed, route_status := destruction.session_body_identity(&c.session, c.member_bodies[member]);
			testing.expect_value(t, route_status, destruction.Session_Status.Ok);
			testing.expect_value(t, routed, c.member_tokens[member]);
		}
		for member in probes
		{
			testing.expect_value(t, connectivity_test_member_state(t, c, member), connectivity.Target_State.Loose);
		}
		if witness == 1
		{
			for member in assets.BRIDGE_DEMO_TARGETS
			{
				testing.expect_value(t, connectivity_test_member_state(t, c, member), connectivity.Target_State.Supported);
			}
		}
		fixed_point: u64 = c.session.sequence;
		testing.expect_value(t, connectivity.case_support_step(c), physics.Status.Ok);
		testing.expect_value(t, c.session.sequence, fixed_point);

		testing.expect_value(t, c.released, connectivity.Release_State.Released);
		testing.expect_value(t, c.launch_count, 0);
		testing.expect_value(t, c.impact_count, 0);
		connectivity_test_inventory(t, connectivity_test_snapshot(t, c));
	}
}

Connectivity_Test_Aim :: enum
{
	Authored,
	Oblique,
}

connectivity_test_one_bearing :: proc(t: ^testing.T, c: ^connectivity.Case, first: int, aim: Connectivity_Test_Aim)
{
	if !testing.expect_value(t, connectivity.case_create(c, 1), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok);
	material: Visual_Material_Overlap;
	defer visual_material_overlap_destroy(&material);
	started: time.Tick = time.tick_now();
	if visual_material_observe(t, &c.world, &c.session, c.tokens[:c.token_count], &material, c.tick, first, .Initial) != .Ok
	{
		return;
	}
	c.demo_first_pier = first;
	if first == 0
	{
		connectivity_test_roadway_joins(t, c);
	}
	deck: physics.Ray = connectivity.case_deck_probe_ray();
	initial_deck, deck_status := connectivity.case_target(c, deck);
	if !testing.expect_value(t, deck_status, physics.Status.Ok) || !testing.expect_value(t, initial_deck.state, connectivity.Target_State.Supported)
	{
		return;
	}
	probe: destruction.Chunk_ID = c.member_origins[initial_deck.chunk];
	opposite_x: f32 = 6.32 if first == 0 else -6.32;
	vantage: physics.Ray = physics.ray({opposite_x, 6.60, 0}, {0, -1, 0}, 2);
	approach, approach_status := connectivity.case_target(c, vantage);
	if !testing.expect_value(t, approach_status, physics.Status.Ok)
	{
		return;
	}
	remote_origin: destruction.Chunk_ID = c.member_origins[approach.chunk];
	remote_shape: destruction.Session_Shape_Identity = connectivity_test_identity(t, c, approach.chunk);
	initial: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, c);
	connectivity_test_inventory(t, initial);
	testing.expect_value(t, initial.supported_payload, assets.BRIDGE_PAYLOAD_COUNT);
	for _ in 0 ..< 8
	{
		revision: u32 = c.topology_revision;
		if !testing.expect_value(t, connectivity.case_step(c), physics.Status.Ok) ||
			connectivity_test_material_step(t, c, &material, first, revision) != .Ok
		{
			return;
		}
	}
	held: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, c);
	testing.expect_value(t, held.health, initial.health);
	testing.expect_value(t, held.positions, initial.positions);
	testing.expect_value(t, c.runtime_cut_count, 0);
	targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
	first_target: destruction.Chunk_ID = targets[first*len(targets)/2];
	point: physics.Vector3 = connectivity.case_aim_point(first_target);
	ray: physics.Ray = connectivity.case_target_ray(first_target);
	if aim == .Oblique
	{
		eye: physics.Vector3 = {-8, 11, -36};
		ray = physics.ray(eye, math.vector3_normalize(math.vector3_subtract(point, eye)), 60);
	}
	target, target_status := connectivity.case_target(c, ray);
	if !testing.expect_value(t, target_status, physics.Status.Ok) || !testing.expect_value(t, target.state, connectivity.Target_State.Supported)
	{
		return;
	}
	origin: destruction.Chunk_ID = c.member_origins[target.chunk];
	original: destruction.Session_Shape_Identity = connectivity_test_identity(t, c, target.chunk);
	focus: f32 = math.vector3_length(math.vector3_subtract(point, ray.origin));
	revision: u32 = c.topology_revision;
	if !testing.expect_value(t, connectivity.case_launch(c, ray, focus), physics.Status.Ok) ||
		!testing.expect_value(t, connectivity.case_step(c), physics.Status.Ok) ||
		connectivity_test_material_step(t, c, &material, first, revision) != .Ok ||
		!testing.expect_value(t, c.runtime_cut_count, 0) || connectivity_test_flight(t, c, &material, first) != .Ok ||
		!testing.expect_value(t, c.runtime_cut_count, 1) || !testing.expect_value(t, c.cut_predecessor, original)
	{
		return;
	}
	anchored, loose: f32;
	counts: [2]int;
	for member in c.cut_members[:c.cut_member_count]
	{
		testing.expect_value(t, c.member_origins[member], origin);
		if connectivity_test_member_state(t, c, member) == .Supported
		{
			anchored += c.current_asset.chunks[member].mass;
			counts[0] += 1;
		}
		else
		{
			loose += c.current_asset.chunks[member].mass;
			counts[1] += 1;
		}
	}
	testing.expectf(t, anchored > loose && loose > 0 && counts[0] > 0 && counts[1] > 0,
		"first pier=%d aim=%v anchored=%f loose=%f leaves=%v", first, aim, anchored, loose, counts);
	testing.expect_value(t, c.released, connectivity.Release_State.Attached);
	after_bite: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, c);
	testing.expect(t, abs(after_bite.supported_payload_mass-initial.payload_mass) < .01);
	remote, remote_status := connectivity.case_target(c, vantage);
	if !testing.expect_value(t, remote_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, remote.point, approach.point);
	testing.expect_value(t, connectivity_test_identity(t, c, remote.chunk), remote_shape);
	first_cut: u64 = c.cut_tick;
	bearing: assets.Bridge_Role = .Left_Pier if first == 0 else .Right_Pier;
	roles: [assets.BRIDGE_CHUNK_COUNT]assets.Bridge_Role = assets.BRIDGE_ROLES;
	rotation, descent, loss: u64;
	for c.tick < connectivity.STEPS
	{
		if !testing.expectf(t, time.tick_since(started) <= VISUAL_INPUT_LIMIT,
			"Bridge pier=%d aim=%v exceeded the 120-second history bound at tick=%d", first, aim, c.tick)
		{
			return;
		}
		revision = c.topology_revision;
		status: physics.Status = connectivity.case_scripted_step(c);
		if !testing.expectf(t, status == .Ok, "pier=%d aim=%v tick=%d operation=%s status=%v", first, aim, c.tick, c.operation, status) ||
			connectivity_test_material_step(t, c, &material, first, revision) != .Ok
		{
			return;
		}
		if c.released == .Released && loss == 0
		{
			loss = c.tick;
			partition: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, c);
			lost, carried: f32;
			for bond, index in assets.BRIDGE_BONDS
			{
				if connectivity_test_base_joint(bond, roles[bond.a], roles[bond.b], bearing) == .Present
				{
					lost += initial.health[index]-partition.health[index];
				}
				else if connectivity_test_base_joint(bond, roles[bond.a], roles[bond.b], .Right_Pier if first == 0 else .Left_Pier) == .Present
				{
					carried += partition.health[index];
				}
			}
			testing.expectf(t, lost > 0 && carried > 0 && partition.supported_payload_mass < initial.supported_payload_mass,
				"pier=%d lost bearing health=%f remote=%f remaining carried mass=%f", first, lost, carried, partition.supported_payload_mass);
		}
		if loss == 0 || rotation != 0 && descent != 0
		{
			continue;
		}
		for native_origin, member in c.member_origins[:c.member_count]
		{
			if native_origin != probe
			{
				continue;
			}
			body, state_status := physics.body_get(&c.world, c.member_bodies[member]);
			if !testing.expect_value(t, state_status, physics.Status.Ok)
			{
				return;
			}
			if body.local_inertia.inverse_mass == 0
			{
				continue;
			}
			geometry, geometry_status := destruction.session_geometry(&c.session, c.member_tokens[member]);
			if !testing.expect_value(t, geometry_status, destruction.Session_Status.Ok)
			{
				return;
			}
			center: physics.Vector3 = physics.rigid_pose_transform(math.vector3_subtract(geometry.asset.chunks[member].local_pose.position,
				geometry.local_center), body.pose);
			up: physics.Vector3 = math.quaternion_transform({0, 1, 0}, body.pose.orientation);
			if rotation == 0 && up.y < .998
			{
				rotation = c.tick;
			}
			if descent == 0 && center.y < initial.positions[probe].y-.5
			{
				descent = c.tick;
			}
		}
	}
	after: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, c, measure_rest=.Present);
	connectivity_test_inventory(t, after);
	testing.expectf(t, first_cut < loss && loss <= descent && loss <= rotation,
		"pier=%d aim=%v first cut=%d bearing loss=%d descent=%d rotation=%d", first, aim, first_cut, loss, descent, rotation);
	testing.expectf(t, after.settled_payload_mass >= after.payload_mass*.75,
		"pier=%d aim=%v total payload=%f settled=%f anchored=%f loose elevated=%f low unsettled=%f",
		first, aim, after.payload_mass, after.settled_payload_mass, after.supported_payload_mass, after.elevated_payload_mass,
		after.payload_mass-after.supported_payload_mass-after.elevated_payload_mass-after.settled_payload_mass);
	_, deck_status = connectivity.case_masonry_ray(c, deck);
	testing.expect_value(t, deck_status, physics.Status.Not_Found);
	connectivity_test_retained_approach(t, c, vantage, remote_origin);
	testing.expect(t, c.secondary_cut_count > 0);
	log.infof("Bridge pier=%d aim=%v first cut=%d bearing loss=%d descent=%d rotation=%d settled=%f/%f",
		first, aim, first_cut, loss, descent, rotation, after.settled_payload_mass, after.payload_mass);
}

connectivity_test_retained_approach :: proc(t: ^testing.T, c: ^connectivity.Case, ray: physics.Ray, origin: destruction.Chunk_ID)
{
	approach: connectivity.Target;
	status: physics.Status;
	approach, status = connectivity.case_target(c, ray);
	if !testing.expectf(t, status == .Ok, "approach origin=%d tick=%d ray=%v status=%v", origin, c.tick, ray, status)
	{
		return;
	}
	testing.expect_value(t, approach.state, connectivity.Target_State.Supported);
	testing.expect(t, approach.point.y >= 5.82);
	testing.expect_value(t, c.member_origins[approach.chunk], origin);
}

@(test)
visual_connectivity_collapses_after_one_bearing_fails :: proc(t: ^testing.T)
{
	// the expanded Case stays at one heap address throughout the native fixture
	c: ^connectivity.Case = new(connectivity.Case);
	defer free(c);
	defer testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok);
	connectivity_test_projectile_strength(t, c);
	probes: [2]destruction.Chunk_ID = connectivity_test_crown_probes();
	for probe in probes
	{
		if !testing.expect(t, probe != destruction.CHUNK_ID_NONE)
		{
			return;
		}
	}
	connectivity_test_support_mutations(t, c, probes);
	for first in 0 ..< 2
	{
		connectivity_test_asymmetric_patches(t, c, first);
		connectivity_test_one_bearing(t, c, first, .Authored);
	}
}

@(test)
visual_connectivity_oblique_right_bearing_settles :: proc(t: ^testing.T)
{
	c: ^connectivity.Case = new(connectivity.Case);
	defer free(c);
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	{
		context.allocator = mem.tracking_allocator(&tracker);
		connectivity_test_one_bearing(t, c, 1, .Oblique);
	}
	testing.expect_value(t, len(tracker.allocation_map), 0);
}
