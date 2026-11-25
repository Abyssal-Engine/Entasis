package physics_visuals

import core_math "core:math"
import "core:testing"
import "core:time"
import assets "entasis_examples:showcases/destruction_assets"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"

connectivity_test_masonry_partition :: proc(t: ^testing.T)
{
	c: connectivity.Case;
	defer testing.expect_value(t, connectivity.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, connectivity.case_create(&c), physics.Status.Ok)
	{
		return;
	}
	arch: destruction.Chunk_ID = destruction.CHUNK_ID_NONE;
	roles: [assets.BRIDGE_CHUNK_COUNT]assets.Bridge_Role = assets.BRIDGE_ROLES;
	chunks: [assets.BRIDGE_CHUNK_COUNT]destruction.Chunk = assets.BRIDGE_CHUNKS;
	for role, index in roles
	{
		if role == .Arch && abs(chunks[index].local_pose.position.x) < 1
		{
			arch = destruction.Chunk_ID(index);
			break;
		}
	}
	if !testing.expect(t, arch != destruction.CHUNK_ID_NONE)
	{
		return;
	}
	debris: destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS[0];
	arch_members: [1]destruction.Chunk_ID = {arch};
	debris_members: [1]destruction.Chunk_ID = {debris};
	if !testing.expect_value(t, connectivity_test_free_intact(&c, arch_members[:]), physics.Status.Ok) ||
		!testing.expect_value(t, connectivity_test_free_intact(&c, debris_members[:]), physics.Status.Ok)
	{
		return;
	}
	handles: [2]physics.Body_Handle = {c.member_bodies[arch], c.member_bodies[debris]};
	position: physics.Vector3 = {0, 10, 40};
	for body in handles
	{
		if !testing.expect_value(t, physics.body_set_pose(&c.world, body, physics.pose(position)), physics.Status.Ok) ||
			!testing.expect_value(t, physics.body_set_velocity(&c.world, body, {}), physics.Status.Ok)
		{
			return;
		}
	}
	arch_bounds, arch_status := physics.body_bounds(&c.world, handles[0]);
	stone_bounds, stone_status := physics.body_bounds(&c.world, handles[1]);
	if !testing.expect_value(t, arch_status, physics.Status.Ok) || !testing.expect_value(t, stone_status, physics.Status.Ok)
	{
		return;
	}
	position.z -= stone_bounds.max.z-arch_bounds.min.z+0.75;
	position.x += .10;
	if !testing.expect_value(t, physics.body_set_pose(&c.world, handles[1], physics.pose(position)), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&c.world, handles[1], {linear={0, 0, 18}}), physics.Status.Ok)
	{
		return;
	}
	solved_pair, other_solved_pairs: int;
	for _ in 0 ..< 12
	{
		if !testing.expect_value(t, connectivity.case_step(&c), physics.Status.Ok)
		{
			return;
		}
		if c.runtime_cut_count == 0
		{
			continue;
		}
		for root in c.impact_roots[:c.contact_count]
		{
			regions := c.impact_regions[root.first_region:root.end_region];
			if len(regions) == 0
			{
				continue;
			}
			pair := regions[0].body_handles[:regions[0].body_count];
			if pair[0] != handles[0] && (len(pair) != 2 || pair[1] != handles[0])
			{
				continue;
			}
			solved: for &region in regions
			{
				for point in region.contacts[:region.contact_count]
				{
					if point.normal_impulse > 0
					{
						if len(pair) == 2 && (pair[0] == handles[1] || pair[1] == handles[1])
						{
							solved_pair += 1;
						}
						else
						{
							other_solved_pairs += 1;
						}
						break solved;
					}
				}
			}
		}
		break;
	}
	testing.expect(t, solved_pair == 1 && other_solved_pairs == 0);
	testing.expect(t, c.runtime_cut_count >= 1 && c.runtime_cut_count == c.secondary_cut_count);
	generated: int;
	for origin, index in c.member_origins[:c.member_count]
	{
		if origin == arch && connectivity_test_identity(t, &c, destruction.Chunk_ID(index)).sequence > 0
		{
			generated += 1;
		}
	}
	testing.expectf(t, generated >= 2, "solved masonry contact produced %d arch leaves", generated);
	connectivity_test_inventory(t, connectivity_test_snapshot(t, &c));
}

Connectivity_Test_Landing :: struct
{
	before: []Connectivity_Test_Landing_Body,
	floor: physics.Collidable_Reference,
	previous_secondary, center_partitions: int,
	tick: u64,
}

Connectivity_Test_Landing_Body :: struct
{
	handle: physics.Body_Handle,
	state: physics.Body_State,
	origins: [(assets.BRIDGE_CHUNK_COUNT+63)/64]u64,
	payload_members: int,
}

connectivity_test_landing_partition :: proc(user: rawptr, c: ^connectivity.Case, change: destruction.Session_Change,
	_: destruction.Session_Shape_Identity) -> physics.Status
{
	witness := (^Connectivity_Test_Landing)(user);
	if change.asset_revision == nil || c.secondary_cut_count <= witness.previous_secondary
	{
		return .Ok;
	}
	witness.previous_secondary = c.secondary_cut_count;
	if c.released != .Released || len(change.asset_revision.partition.leaves) < 2 || len(change.fracture_chips) == 0
	{
		return .Ok;
	}
	source: destruction.Chunk_ID = change.asset_revision.partition.source;
	origin: int = int(c.member_origins[source]);
	role: assets.Bridge_Role = connectivity.case_member_role(c, source);
	if connectivity.case_member_zone(c, source) != .Center || (role != .Arch && role != .Deck && role != .Parapet)
	{
		return .Ok;
	}
	witness.center_partitions += 1;
	for root, event_index in c.impact_roots[:c.contact_count]
	{
		event := &c.contact_events[event_index];
		for &data in c.impact_regions[root.first_region:root.end_region]
		{
			if data.body_count == 1 && event.a != witness.floor && event.b != witness.floor
			{
				continue;
			}
			for point in data.contacts[:int(data.contact_count)]
			{
				if point.normal_impulse != c.cut_impulse
				{
					continue;
				}
				// a previous same-tick partition can replace the impacted body before
				// this callback. the solved manifold still names its original handle
				pair: [2]^Connectivity_Test_Landing_Body;
				for &prior in witness.before
				{
					for handle, side in data.body_handles[:int(data.body_count)]
					{
						if prior.handle == handle
						{
							pair[side] = &prior;
						}
					}
				}
				if pair[0] == nil || (data.body_count == 2 && pair[1] == nil)
				{
					continue;
				}
				offsets: [2]physics.Vector3 = {point.offset_a, math.vector3_subtract(point.offset_a, data.offset_b)};
				velocities: [2]physics.Vector3;
				for body, index in pair[:int(data.body_count)]
				{
					velocities[index] = math.vector3_add(body.state.velocity.linear,
						math.vector3_cross(body.state.velocity.angular, offsets[index]));
				}
				for prior, side in pair[:int(data.body_count)]
				{
					if prior.state.local_inertia.inverse_mass <= 0 || prior.origins[origin/64] & (u64(1) << u32(origin%64)) == 0
					{
						continue;
					}
					normal: physics.Vector3 = point.normal if side == 0 else math.vector3_scale(point.normal, -1);
					relative: physics.Vector3 = math.vector3_subtract(velocities[side], velocities[1-side]);
					if math.vector3_length(math.vector3_add(c.cut_normal, normal)) <= .002 && velocities[side].y < 0 &&
						-math.vector3_dot(relative, normal) > connectivity.IMPACT_MINIMUM_SPEED
					{
						witness.tick = c.tick;
						return .Ok;
					}
				}
			}
		}
	}
	return .Ok;
}

connectivity_test_supported_rest :: proc(t: ^testing.T, c: ^connectivity.Case)
{
	box: physics.Box = physics.box(0.4, 0.4, 0.4);
	shape, shape_status := physics.shape_add(&c.world, box);
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.shape_remove(&c.world, shape), physics.Status.Ok);
	inertia, inertia_status := physics.shape_inertia(box, 1);
	if !testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}
	guide, guide_status := physics.static_add(&c.world, physics.static_body(shape, physics.pose({-2, 0.799, 5})), .None);
	if !testing.expect_value(t, guide_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.static_remove(&c.world, guide), physics.Status.Ok);
	compounds: [2]physics.Shape_Handle;
	compound_count: int;
	defer for compound in compounds[:compound_count]
	{
		testing.expect_value(t, physics.shape_remove(&c.world, compound), physics.Status.Ok);
	}
	for sign, index in ([2]f32{-1, 1})
	{
		// each compound sits on the other at a different column
		children: [2]physics.Compound_Child = {
			physics.compound_child(shape, physics.pose({-0.3, sign*0.1995, 0})),
			physics.compound_child(shape, physics.pose({0.3, -sign*0.1995, 0})),
		};
		compound_status: physics.Status;
		compounds[index], compound_status = physics.shape_import_compound(&c.world, children[:]);
		if !testing.expect_value(t, compound_status, physics.Status.Ok)
		{
			return;
		}
		compound_count += 1;
	}
	positions: [7]physics.Vector3 = {
		{-4, 0.199, 5}, {-4, 0.598, 5}, {-2, 1.198, 5}, {0, 1.65, 5}, {0, 1.65, 5},
		{2, 0.15, 5}, {4, -3, 5},
	};
	shapes: [len(positions)]physics.Shape_Handle = {shape, shape, shape, compounds[0], compounds[1], shape, shape};
	bodies: [len(positions)]physics.Body_Handle;
	count: int;
	defer for body in bodies[:count]
	{
		testing.expect_value(t, physics.body_remove(&c.world, body), physics.Status.Ok);
	}
	for position, index in positions
	{
		body_status: physics.Status;
		bodies[index], body_status = physics.body_add(&c.world, physics.body_dynamic(shapes[index], inertia, physics.pose(position)));
		if !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return;
		}
		count += 1;
	}
	if !testing.expect_value(t, physics.bodies_sleep_group(&c.world, bodies[:]), physics.Status.Ok)
	{
		return;
	}
	for body in bodies
	{
		sleeping, sleep_status := physics.body_is_sleeping(&c.world, body);
		testing.expectf(t, sleep_status == .Ok && sleeping, "support control body=%v sleep status=%v", body, sleep_status);
	}
	cycle, cycle_status := physics.collision_query(&c.world, compounds[0], physics.pose(positions[3]), compounds[1], physics.pose(positions[4]));
	if !testing.expect_value(t, cycle_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, connectivity.bridge_rest_contact(&cycle),
		bit_set[connectivity.Bridge_Rest_Contact; u8]{.Supports_Query, .Supports_Target});
	states: [len(bodies)]connectivity.Bridge_Rest_State;
	testing.expect_value(t, connectivity.bridge_rest_support(c, bodies[:], states[:]), physics.Status.Ok);
	for state, index in ([len(states)]connectivity.Bridge_Rest_State{
		.Supported, .Supported, .Unsupported, .Unsupported, .Unsupported, .Terrain_Penetration, .Unsupported,
	})
	{
		testing.expectf(t, states[index] == state, "registered support at %v expected=%v actual=%v", positions[index], state, states[index]);
	}
}

@(test)
visual_connectivity_floor_impacts_break_fragments_without_resting_grind :: proc(t: ^testing.T)
{
	connectivity_test_sleeping_pressure(t);
	// retain one stable Case address across both landing fixtures and keep the
	// expanded Case off the Windows test thread stack
	c: ^connectivity.Case = new(connectivity.Case);
	defer free(c);
	defer testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok);
	if !testing.expect_value(t, connectivity.case_create(c, 2), physics.Status.Ok)
	{
		return;
	}
	connectivity_test_supported_rest(t, c);
	material: Visual_Material_Overlap;
	defer visual_material_overlap_destroy(&material);
	started: time.Tick = time.tick_now();
	if visual_material_observe(t, &c.world, &c.session, c.tokens[:c.token_count], &material, c.tick, c.demo_first_pier, .Initial) != .Ok
	{
		return;
	}
	floor_reference: physics.Collidable_Reference;
	reference_status: physics.Status;
	floor_reference, reference_status = physics.static_collidable_reference(&c.world, c.floor);
	if !testing.expect_value(t, reference_status, physics.Status.Ok)
	{
		return;
	}
	before_impact: Connectivity_Test_Snapshot;
	preimpact_tick: u64;
	payload_contact_count: int;
	landing: Connectivity_Test_Landing = {floor=floor_reference};
	c.publication_consumer, c.publication_context = connectivity_test_landing_partition, &landing;
	roles: [assets.BRIDGE_CHUNK_COUNT]assets.Bridge_Role = assets.BRIDGE_ROLES;
	prior: [dynamic]Connectivity_Test_Landing_Body;
	defer delete(prior);
	for _ in 0 ..< connectivity.STEPS
	{
		if !testing.expectf(t, time.tick_since(started) <= VISUAL_INPUT_LIMIT,
			"Bridge landing exceeded the 120-second history bound at tick=%d", c.tick)
		{
			return;
		}
		if !testing.expect(t, resize(&prior, c.token_count) == nil)
		{
			return;
		}
		ground: [1+len(assets.BRIDGE_BEARINGS)]physics.Collidable_Reference;
		ground[0] = floor_reference;
		bearings: [2]destruction.Chunk_ID = assets.BRIDGE_BEARINGS;
		for origin, member in c.member_origins[:c.member_count]
		{
			for bearing, index in bearings
			{
				if origin == bearing
				{
					ground_status: physics.Status;
					ground[index+1], ground_status = physics.body_collidable_reference(&c.world, c.member_bodies[member]);
					testing.expect_value(t, ground_status, physics.Status.Ok);
				}
			}
		}
		for token, index in c.tokens[:c.token_count]
		{
			prior[index] = {handle=c.body_handles[index]};
			geometry: destruction.Session_Geometry;
			status: destruction.Session_Status;
			geometry, status = destruction.session_geometry(&c.session, token);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			body_status: physics.Status;
			prior[index].state, body_status = physics.body_get(&c.world, prior[index].handle);
			if !testing.expect_value(t, body_status, physics.Status.Ok)
			{
				return;
			}
			for member in geometry.members
			{
				origin: int = int(c.member_origins[member]);
				prior[index].origins[origin/64] |= u64(1) << u32(origin%64);
				role: assets.Bridge_Role = roles[origin];
				if connectivity.case_member_zone(c, member) == .Center && (role == .Deck || role == .Arch || role == .Parapet)
				{
					prior[index].payload_members += 1;
				}
			}
		}
		if preimpact_tick == 0 && payload_contact_count == 0
		{
			for &body in prior
			{
				if body.payload_members > 0 && body.state.local_inertia.inverse_mass > 0 && body.state.velocity.linear.y < 0
				{
					before_impact = connectivity_test_snapshot(t, c);
					preimpact_tick = c.tick;
					break;
				}
			}
		}
		previous_impacts: int = c.impact_count;
		previous_cuts: int = c.runtime_cut_count;
		revision: u32 = c.topology_revision;
		landing.before, landing.previous_secondary = prior[:], c.secondary_cut_count;
		step_status: physics.Status = connectivity.case_scripted_step(c);
		if !testing.expectf(t, step_status == .Ok, "scripted tick=%d operation=%s status=%v", c.tick, c.operation, step_status) ||
			connectivity_test_material_step(t, c, &material, c.demo_first_pier, revision) != .Ok
		{
			return;
		}
		for root, event_index in c.impact_roots[:c.contact_count]
		{
			event := &c.contact_events[event_index];
			if root.first_region == root.end_region
			{
				continue;
			}
			other: physics.Collidable_Reference;
			ground_index: int = -1;
			for reference, index in ground
			{
				if event.a == reference || event.b == reference
				{
					ground_index = index;
					other = event.b if event.a == reference else event.a;
					break;
				}
			}
			if ground_index < 0
			{
				continue;
			}
			handle: physics.Body_Handle;
			status: physics.Status;
			handle, status = physics.collidable_body_handle(other);
			if status != .Ok
			{
				continue;
			}
			for &body in prior
			{
				if body.handle != handle || body.payload_members == 0 || body.state.local_inertia.inverse_mass == 0
				{
					continue;
				}
				loaded: for &region in c.impact_regions[root.first_region:root.end_region]
				{
					for point in region.contacts[:int(region.contact_count)]
					{
						offset: physics.Vector3 = point.offset_a;
						normal: physics.Vector3 = point.normal;
						if region.body_handles[0] != handle
						{
							offset = math.vector3_subtract(offset, region.offset_b);
							normal = math.vector3_scale(normal, -1);
						}
						velocity: physics.Vector3 = math.vector3_add(body.state.velocity.linear,
							math.vector3_cross(body.state.velocity.angular, offset));
						if point.normal_impulse > 0 && -math.vector3_dot(velocity, normal) > connectivity.IMPACT_MINIMUM_SPEED
						{
							payload_contact_count += 1;
							break loaded;
						}
					}
				}
			}
		}
		if c.impact_count > previous_impacts || c.runtime_cut_count > previous_cuts
		{
			partition: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, c);
			connectivity_test_inventory(t, partition);
		}
	}
	if !testing.expectf(t, c.released == .Released,
		"scripted span held at tick=%d first pier=%d shots=%d contacts=%d damaging=%d supported=%d",
		c.tick, c.demo_first_pier, c.launch_count, c.shot_impact_count,
		c.shot_damage_count, c.supported_payload_members)
	{
		targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
		targets_per_pier :: len(assets.BRIDGE_DEMO_TARGETS)/2;
		for lane in targets[c.demo_first_pier*targets_per_pier:(c.demo_first_pier+1)*targets_per_pier]
		{
			blocker, status := connectivity.case_target(c, connectivity.case_pier_probe_ray(lane));
			testing.expectf(t, status == .Not_Found,
				"scripted pier lane=%d status=%v blocker=%v chunk=%d body=%v at %v",
				lane, status, blocker.state, blocker.chunk, blocker.body, blocker.point);
		}
		return;
	}
	after_impact: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, c, measure_rest=.Present);
	connectivity_test_inventory(t, after_impact);
	testing.expectf(t, after_impact.settled_payload_mass >= after_impact.payload_mass*.75,
		"scripted landing settled mass=%f total payload=%f", after_impact.settled_payload_mass, after_impact.payload_mass);
	testing.expect(t, preimpact_tick > 0);
	testing.expectf(t, payload_contact_count > 0, "no solved payload contact on the landing bed or bearings after release=%d", c.release_tick);
	testing.expectf(t, landing.tick >= c.release_tick && landing.tick > 0,
		"release=%d solved bed contacts=%d multi-piece center impacts=%d matched falling bed/masonry contact=%d",
		c.release_tick, payload_contact_count, landing.center_partitions, landing.tick);
	testing.expect(t, after_impact.payload_bodies >= 8);
	testing.expectf(t, after_impact.largest_arch_mass <= after_impact.arch_mass/2,
		"largest landed arch section mass=%f of %f", after_impact.largest_arch_mass, after_impact.arch_mass);
	broken_payload_bonds: int;
	for bond, index in assets.BRIDGE_BONDS
	{
		last: int : assets.BRIDGE_PAYLOAD_FIRST+assets.BRIDGE_PAYLOAD_COUNT;
		if assets.BRIDGE_PAYLOAD_FIRST <= int(bond.a) && int(bond.a) < last &&
			assets.BRIDGE_PAYLOAD_FIRST <= int(bond.b) && int(bond.b) < last &&
			after_impact.health[index] < before_impact.health[index]
		{
			broken_payload_bonds += 1;
		}
	}
	testing.expect(t, broken_payload_bonds > 0);
	testing.expect(t, c.shot_damage_count >= 2);
	if !testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok) ||
		!testing.expect_value(t, connectivity.case_create(c), physics.Status.Ok)
	{
		return;
	}

	// establish a quiet floor pair with one actual cut child, away from the falling pier
	targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
	first: destruction.Chunk_ID = targets[0];
	ray: physics.Ray = connectivity.case_target_ray(first);
	focus: f32 = math.vector3_length(math.vector3_subtract(connectivity.case_aim_point(first), ray.origin));
	if !testing.expect_value(t, connectivity.case_launch(c, ray, focus), physics.Status.Ok) ||
		connectivity_test_flight(t, c) != .Ok || !testing.expect_value(t, c.runtime_cut_count, 1)
	{
		return;
	}
	member: destruction.Chunk_ID = destruction.CHUNK_ID_NONE;
	largest_mass: f32;
	for child in c.cut_members[:c.cut_member_count]
	{
		geometry, status := destruction.session_geometry(&c.session, c.member_tokens[child]);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		if len(geometry.members) == 1 && connectivity_test_member_state(t, c, child) == .Loose && geometry.mass > largest_mass
		{
			largest_mass, member = geometry.mass, child;
		}
	}
	if !testing.expect(t, member != destruction.CHUNK_ID_NONE)
	{
		return;
	}
	identity: destruction.Session_Shape_Identity = connectivity_test_identity(t, c, member);
	origin: destruction.Chunk_ID = c.member_origins[member];
	payload: physics.Body_Handle = c.member_bodies[member];
	state, state_status := physics.body_get(&c.world, payload);
	if !testing.expect_value(t, state_status, physics.Status.Ok)
	{
		return;
	}
	state.pose.position = {0, 4, 40};
	testing.expect_value(t, physics.body_set_pose(&c.world, payload, state.pose), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_velocity(&c.world, payload, {}), physics.Status.Ok);
	bounds, bounds_status := physics.body_bounds(&c.world, payload);
	floor, floor_status := physics.static_get(&c.world, c.floor);
	if !testing.expect_value(t, bounds_status, physics.Status.Ok) || !testing.expect_value(t, floor_status, physics.Status.Ok)
	{
		return;
	}
	// the controlled landing is on the central y=0 bed, between the raised headlands
	floor.pose.position = {0, bounds.min.y+.0005, 40};
	testing.expect_value(t, physics.static_set_pose(&c.world, c.floor, floor.pose), physics.Status.Ok);
	floor_reference, reference_status = physics.static_collidable_reference(&c.world, c.floor);
	payload_reference, payload_reference_status := physics.body_collidable_reference(&c.world, payload);
	if !testing.expect_value(t, reference_status, physics.Status.Ok) ||
		!testing.expect_value(t, payload_reference_status, physics.Status.Ok)
	{
		return;
	}
	quiet_persist_contacts: int;
	for _ in 0 ..< 30
	{
		step_status: physics.Status = connectivity.case_step(c);
		if !testing.expectf(t, step_status == .Ok, "quiet floor tick=%d operation=%s status=%v", c.tick, c.operation, step_status)
		{
			return;
		}
		for root, event_index in c.impact_roots[:c.contact_count]
		{
			event := &c.contact_events[event_index];
			if event.kind == .Persist && root.first_region < root.end_region &&
				((event.a == floor_reference && event.b == payload_reference) || (event.b == floor_reference && event.a == payload_reference))
			{
				quiet_persist_contacts += 1;
			}
		}
	}
	testing.expect(t, quiet_persist_contacts > 0);
	testing.expect_value(t, c.member_bodies[member], payload);
	testing.expect_value(t, connectivity_test_identity(t, c, member), identity);
	testing.expect_value(t, physics.body_awaken(&c.world, payload), physics.Status.Ok);
	// allow a full manifold to share the normal reaction on this small shard
	speed: f32 = core_math.sqrt(2*physics.MAXIMUM_SOLVER_CONTACT_COUNT*connectivity.DEBRIS_BREAK_WORK/largest_mass);
	testing.expect_value(t, physics.body_set_velocity(&c.world, payload, {linear={0.6, -speed, 0}, angular={0.4, 0.3, 0.2}}), physics.Status.Ok);
	previous_cut_count: int = c.runtime_cut_count;
	previous_refusals: int = c.no_cut_count+c.numerical_refusal_count;
	if !testing.expect_value(t, connectivity_test_solve_contacts(t, c), physics.Status.Ok)
	{
		return;
	}
	parent, parent_status := physics.body_get(&c.world, payload);
	parent_geometry, geometry_status := destruction.session_geometry(&c.session, c.member_tokens[member]);
	if !testing.expect_value(t, parent_status, physics.Status.Ok) ||
		!testing.expect_value(t, geometry_status, destruction.Session_Status.Ok)
	{
		return;
	}
	parent_center: physics.Vector3 = parent_geometry.local_center;
	peak_work: f32;
	qualified: int;
	for root, event_index in c.impact_roots[:c.contact_count]
	{
		event := &c.contact_events[event_index];
		if event.kind != .Persist ||
			!((event.a == floor_reference && event.b == payload_reference) || (event.b == floor_reference && event.a == payload_reference))
		{
			continue;
		}
		for &region in c.impact_regions[root.first_region:root.end_region]
		{
			for point in region.contacts[:int(region.contact_count)]
			{
				velocity, status := connectivity.case_impact_velocity(c, payload, point.offset_a);
				if !testing.expect_value(t, status, physics.Status.Ok)
				{
					return;
				}
				closing: f32 = -math.vector3_dot(velocity, point.normal);
				work: f32 = .5*point.normal_impulse*closing;
				peak_work = max(peak_work, work);
				if closing > connectivity.IMPACT_MINIMUM_SPEED && point.normal_impulse >= connectivity.DEBRIS_CUT_IMPULSE &&
					work >= connectivity.DEBRIS_BREAK_WORK
				{
					qualified = 1;
				}
			}
		}
	}
	if !testing.expectf(t, peak_work > 0 && c.proposal_count == qualified,
		"persisting shard mass=%f speed=%f measured work=%f eligible=%d proposals=%d", largest_mass, speed, peak_work, qualified, c.proposal_count) ||
		(qualified > 0 && !testing.expect_value(t, c.cut_proposals[0].identity, identity)) ||
		!testing.expect_value(t, connectivity.case_cut_after_contacts(c), physics.Status.Ok)
	{
		return;
	}
	children: []destruction.Chunk_ID;
	if c.runtime_cut_count == previous_cut_count
	{
		testing.expect_value(t, c.no_cut_count+c.numerical_refusal_count, previous_refusals+qualified);
		testing.expect_value(t, connectivity_test_identity(t, c, member), identity);
		unchanged, status := physics.body_get(&c.world, payload);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, unchanged.velocity, parent.velocity);
	}
	else
	{
		testing.expect_value(t, c.runtime_cut_count, previous_cut_count+1);
		testing.expect_value(t, c.cut_predecessor, identity);
		testing.expect(t, c.cut_member_count >= 2);
		testing.expect(t, math.vector3_length(parent.velocity.angular) > 0.02);
		children = c.cut_members[:c.cut_member_count];
	}
	for child_member in children
	{
		testing.expect_value(t, c.member_origins[child_member], origin);
		testing.expect(t, connectivity_test_identity(t, c, child_member).sequence > identity.sequence);
		child, child_status := physics.body_get(&c.world, c.member_bodies[child_member]);
		geometry, child_geometry_status := destruction.session_geometry(&c.session, c.member_tokens[child_member]);
		if !testing.expect_value(t, child_status, physics.Status.Ok) ||
			!testing.expect_value(t, child_geometry_status, destruction.Session_Status.Ok)
		{
			return;
		}
		offset: physics.Vector3 = math.quaternion_transform(math.vector3_subtract(geometry.local_center, parent_center), parent.pose.orientation);
		expected_position: physics.Vector3 = math.vector3_add(parent.pose.position, offset);
		expected_velocity: physics.Vector3 = math.vector3_add(parent.velocity.linear, math.vector3_cross(parent.velocity.angular, offset));
		testing.expect(t, math.vector3_length(math.vector3_subtract(child.pose.position, expected_position)) <= .002);
		testing.expect_value(t, child.pose.orientation, parent.pose.orientation);
		testing.expect(t, math.vector3_length(math.vector3_subtract(child.velocity.linear, expected_velocity)) <= .002);
		testing.expect(t, math.vector3_length(math.vector3_subtract(child.velocity.angular, parent.velocity.angular)) <= .002);
	}
	connectivity_test_inventory(t, connectivity_test_snapshot(t, c));
	testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok);
	connectivity_test_masonry_partition(t);
	connectivity_test_supported_outer_impact(t);
}

connectivity_test_supported_outer_impact :: proc(t: ^testing.T)
{
	connectivity_test_approach_rubble_strikes_tower(t);
	for point in assets.BRIDGE_HEADLAND_PROBES
	{
		connectivity_test_headland_landing(t, point);
	}
}

connectivity_test_contact_impulse :: proc(c: ^connectivity.Case, a, b: physics.Collidable_Reference) -> f32
{
	impulse: f32;
	for &event in c.contact_events[:c.contact_count]
	{
		if event.kind != .End && .Solver_Data_Available in event.flags &&
			((event.a == a && event.b == b) || (event.a == b && event.b == a))
		{
			for point in event.contact_data.contacts[:int(event.contact_data.contact_count)]
			{
				impulse = max(impulse, point.normal_impulse);
			}
		}
	}
	return impulse;
}

connectivity_test_approach_rubble_strikes_tower :: proc(t: ^testing.T)
{
	c: connectivity.Case;
	defer testing.expect_value(t, connectivity.case_destroy(&c), physics.Status.Ok);
	debris_members: [1]destruction.Chunk_ID = {129};
	shaft: destruction.Chunk_ID = 227;
	if !testing.expect_value(t, connectivity.case_create(&c), physics.Status.Ok) ||
		!testing.expect_value(t, connectivity_test_free_intact(&c, debris_members[:]), physics.Status.Ok)
	{
		return;
	}
	debris: destruction.Chunk_ID = debris_members[0];
	testing.expect_value(t, connectivity.case_member_zone(&c, debris), assets.Bridge_Zone.Left_Approach);
	testing.expect_value(t, connectivity.case_member_zone(&c, shaft), assets.Bridge_Zone.Left_Tower);
	testing.expect_value(t, connectivity_test_member_state(t, &c, debris), connectivity.Target_State.Loose);
	point: physics.Vector3 = connectivity.case_aim_point(shaft);
	ray: physics.Ray = physics.ray({point.x, point.y, -6}, {0, 0, 1}, 8);
	target, target_status := connectivity.case_target(&c, ray);
	if !testing.expect_value(t, target_status, physics.Status.Ok) ||
		!testing.expect_value(t, target.chunk, shaft) || !testing.expect_value(t, target.state, connectivity.Target_State.Supported)
	{
		return;
	}
	debris_body: physics.Body_Handle = c.member_bodies[debris];
	debris_state, body_status := physics.body_get(&c.world, debris_body);
	bounds, bounds_status := physics.body_bounds(&c.world, debris_body);
	if !testing.expect_value(t, body_status, physics.Status.Ok) || !testing.expect_value(t, bounds_status, physics.Status.Ok)
	{
		return;
	}
	front_offset: f32 = bounds.max.z-debris_state.pose.position.z;
	pose: physics.Rigid_Pose = {position={point.x, point.y+0.10, target.point.z-front_offset-0.48}, orientation=debris_state.pose.orientation};
	if !testing.expect_value(t, physics.body_set_pose(&c.world, debris_body, pose), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&c.world, debris_body, {linear={0, -3, 22}}), physics.Status.Ok)
	{
		return;
	}
	before: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, &c);
	identities: [2]destruction.Session_Shape_Identity = {connectivity_test_identity(t, &c, debris), connectivity_test_identity(t, &c, shaft)};
	impulse: f32;
	for _ in 0 ..< 12
	{
		// a support update can replace the anchored body's handle while the
		// flying rubble and the original shaft geometry are still intact
		references: [2]physics.Collidable_Reference;
		found: int;
		for origin, row in c.member_origins[:c.member_count]
		{
			if origin != debris && origin != shaft
			{
				continue;
			}
			side: int = 0 if origin == debris else 1;
			if connectivity_test_identity(t, &c, destruction.Chunk_ID(row)) == identities[side]
			{
				status: physics.Status;
				references[side], status = physics.body_collidable_reference(&c.world, c.member_bodies[row]);
				if !testing.expect_value(t, status, physics.Status.Ok)
				{
					return;
				}
				found += 1;
			}
		}
		if !testing.expect_value(t, found, 2) ||
			!testing.expect_value(t, connectivity.case_reserve_collision_children(&c), physics.Status.Ok) ||
			!testing.expect_value(t, connectivity_test_solve_contacts(t, &c), physics.Status.Ok)
		{
			return;
		}
		impulse = max(impulse, connectivity_test_contact_impulse(&c, references[0], references[1]));
		if !testing.expect_value(t, connectivity.case_cut_after_contacts(&c), physics.Status.Ok) ||
			!testing.expect_value(t, connectivity.case_support_step(&c), physics.Status.Ok) ||
			!testing.expect_value(t, connectivity.case_commit_supported_impacts(&c, c.reactions[:c.member_count]), physics.Status.Ok) ||
			!testing.expect_value(t, connectivity.case_projectile_retire(&c), physics.Status.Ok)
		{
			return;
		}
		if impulse >= connectivity.MORTAR_MINIMUM_IMPULSE
		{
			break;
		}
	}
	after: Connectivity_Test_Snapshot = connectivity_test_snapshot(t, &c);
	damaged_bonds: int;
	for bond, index in assets.BRIDGE_BONDS
	{
		if (bond.a == shaft || bond.b == shaft) && after.health[index] < before.health[index]
		{
			damaged_bonds += 1;
		}
	}
	tower_cuts: int = c.zone_fractures[.Left_Tower];
	shards: int;
	for origin, row in c.member_origins[:c.member_count]
	{
		if origin == shaft && connectivity_test_identity(t, &c, destruction.Chunk_ID(row)).sequence > 0
		{
			shards += 1;
		}
	}
	testing.expectf(t, impulse >= connectivity.MORTAR_MINIMUM_IMPULSE && (damaged_bonds > 0 || (tower_cuts > 0 && shards >= 3)),
		"approach rubble hit supported shaft with impulse=%f damaged bonds=%d native tower cuts=%d shaft leaves=%d",
		impulse, damaged_bonds, tower_cuts, shards);
	testing.expect(t, c.masonry_impact_count > 0);
	testing.expect_value(t, c.shot_impact_count, 0);
	testing.expect_value(t, c.supported_payload_members, assets.BRIDGE_PAYLOAD_COUNT);
	connectivity_test_inventory(t, after);
}

connectivity_test_headland_landing :: proc(t: ^testing.T, witness: physics.Vector3)
{
	c: connectivity.Case;
	defer testing.expect_value(t, connectivity.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, connectivity.case_create(&c), physics.Status.Ok)
	{
		return;
	}
	floor, floor_status := physics.static_collidable_reference(&c.world, c.floor);
	down: physics.Vector3 = {0, -1, 0};
	ray: physics.Ray = physics.ray({witness.x, witness.y+3, witness.z}, down, 6);
	hit, ray_status := physics.ray_cast_closest(&c.world, ray);
	if !testing.expect_value(t, floor_status, physics.Status.Ok) || !testing.expect_value(t, ray_status, physics.Status.Ok) ||
		!testing.expect_value(t, hit.collidable, floor) ||
		!testing.expectf(t, abs(hit.location.y-witness.y) <= 0.002, "raised bed x=%f visible=%f native=%f", witness.x, witness.y, hit.location.y)
	{
		return;
	}
	center: destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS[0];
	ray = connectivity.case_target_ray(center);
	focus: f32 = math.vector3_length(math.vector3_subtract(connectivity.case_aim_point(center), ray.origin));
	if !testing.expect_value(t, connectivity.case_launch(&c, ray, focus), physics.Status.Ok) ||
		connectivity_test_flight(t, &c) != .Ok || !testing.expect_value(t, c.runtime_cut_count, 1)
	{
		return;
	}
	drop: physics.Body_Handle;
	largest: f32;
	for member in c.cut_members[:c.cut_member_count]
	{
		if member == destruction.CHUNK_ID_NONE
		{
			continue;
		}
		body: physics.Body_Handle = c.member_bodies[int(member)];
		state, read := physics.body_get(&c.world, body);
		geometry, route := destruction.session_geometry(&c.session, c.member_tokens[int(member)]);
		if !testing.expect_value(t, read, physics.Status.Ok) || !testing.expect_value(t, route, destruction.Session_Status.Ok)
		{
			return;
		}
		if len(geometry.members) == 1 && state.local_inertia.inverse_mass > 0 && geometry.mass > largest
		{
			drop, largest = body, geometry.mass;
		}
	}
	if !testing.expect(t, largest > 0)
	{
		return;
	}
	state, state_status := physics.body_get(&c.world, drop);
	if !testing.expect_value(t, state_status, physics.Status.Ok)
	{
		return;
	}
	state.pose.position = {witness.x, witness.y+1, witness.z+0.60};
	if !testing.expect_value(t, physics.body_set_pose(&c.world, drop, state.pose), physics.Status.Ok)
	{
		return;
	}
	bounds, bounds_status := physics.body_bounds(&c.world, drop);
	if !testing.expect_value(t, bounds_status, physics.Status.Ok)
	{
		return;
	}
	state.pose.position.y += witness.y+0.25-bounds.min.y;
	if !testing.expect_value(t, physics.body_set_pose(&c.world, drop, state.pose), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&c.world, drop, {}), physics.Status.Ok)
	{
		return;
	}
	debris, debris_status := physics.body_collidable_reference(&c.world, drop);
	if !testing.expect_value(t, debris_status, physics.Status.Ok)
	{
		return;
	}
	impulse: f32;
	for _ in 0 ..< 40
	{
		if !testing.expect_value(t, connectivity.case_step(&c), physics.Status.Ok)
		{
			return;
		}
		impulse = connectivity_test_contact_impulse(&c, floor, debris);
		if impulse > 0
		{
			break;
		}
	}
	testing.expectf(t, impulse > 0, "cut child did not land on raised bed at x=%f", witness.x);
}
