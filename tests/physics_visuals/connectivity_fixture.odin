package physics_visuals

import "core:testing"
import collections "entasis:collections"
import assets "entasis_examples:showcases/destruction_assets"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"

Connectivity_Test_Snapshot :: struct
{
	health: [assets.BRIDGE_BOND_COUNT]f32,
	positions: [assets.BRIDGE_CHUNK_COUNT]physics.Vector3,
	origin_mass: [assets.BRIDGE_CHUNK_COUNT]f64,
	payload_bodies, supported_payload: int,
	arch_mass, largest_arch_mass: f64,
	mass, payload_mass, supported_payload_mass, settled_payload_mass, elevated_payload_mass: f64,
}

connectivity_test_snapshot :: proc(t: ^testing.T, c: ^connectivity.Case,
	measure_rest: collections.Presence_Status = .Missing,
) -> Connectivity_Test_Snapshot
{
	snapshot: Connectivity_Test_Snapshot;
	largest: [assets.BRIDGE_CHUNK_COUNT]f32;
	seen := make([]u8, c.member_count);
	defer delete(seen);
	roles: [assets.BRIDGE_CHUNK_COUNT]assets.Bridge_Role = assets.BRIDGE_ROLES;
	for token, index in c.tokens[:c.token_count]
	{
		geometry: destruction.Session_Geometry;
		geometry_status: destruction.Session_Status;
		body: physics.Body_State;
		body_status: physics.Status;
		geometry, geometry_status = destruction.session_geometry(&c.session, token);
		body, body_status = physics.body_get(&c.world, c.body_handles[index]);
		if !testing.expect_value(t, geometry_status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return snapshot;
		}
		object, status := destruction.session_resolve(&c.session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return snapshot;
		}
		snapshot.mass += f64(geometry.mass);
		if body.local_inertia.inverse_mass > 0
		{
			testing.expect(t, abs(f64(body.local_inertia.inverse_mass)*f64(geometry.mass)-1) <= 1e-4);
		}
		payload: int;
		payload_mass, arch_mass: f64;
		for member in geometry.members
		{
			chunk: int = int(member);
			seen[chunk] += 1;
			origin: destruction.Chunk_ID = c.member_origins[chunk];
			if largest[origin] < geometry.asset.chunks[chunk].mass
			{
				largest[origin] = geometry.asset.chunks[chunk].mass;
				snapshot.positions[origin] = math.vector3_add(body.pose.position, math.quaternion_transform(
					math.vector3_subtract(geometry.asset.chunks[chunk].local_pose.position, geometry.local_center), body.pose.orientation));
			}
			snapshot.origin_mass[origin] += f64(geometry.asset.chunks[chunk].mass);
			for edge in destruction.asset_neighbors(geometry.asset, member)
			{
				bond: destruction.Bond = geometry.asset.bonds[edge.bond];
				bond_origin: destruction.Bond_ID = c.bond_origins[edge.bond];
				if bond.a == member && c.member_tokens[bond.b] == token && 0 <= bond_origin && int(bond_origin) < len(snapshot.health)
				{
					snapshot.health[bond_origin] += object.cluster.instances[0].bond_health[edge.bond];
				}
			}
			role: assets.Bridge_Role = roles[origin];
			if connectivity.case_member_zone(c, member) == .Center && (role == .Deck || role == .Arch || role == .Parapet)
			{
				payload += 1;
				payload_mass += f64(geometry.asset.chunks[chunk].mass);
			}
			if connectivity.case_member_zone(c, member) == .Center && role == .Arch
			{
				arch_mass += f64(geometry.asset.chunks[chunk].mass);
			}
		}
		if payload > 0
		{
			snapshot.payload_mass += payload_mass;
			snapshot.payload_bodies += 1;
			if body.local_inertia.inverse_mass == 0
			{
				snapshot.supported_payload += payload;
				snapshot.supported_payload_mass += payload_mass;
			}
			else if body.pose.position.y >= assets.BRIDGE_DECK_PROBE.y/2
			{
				snapshot.elevated_payload_mass += payload_mass;
			}
		}
		snapshot.arch_mass += arch_mass;
		snapshot.largest_arch_mass = max(snapshot.largest_arch_mass, arch_mass);
	}
	for count in seen
	{
		testing.expect_value(t, count, u8(1));
	}
	if measure_rest == .Present
	{
		settled_mass, payload_mass: f32;
		status: physics.Status;
		_, settled_mass, payload_mass, status = connectivity.case_settled_payload(c);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, abs(f64(payload_mass)-snapshot.payload_mass) <= max(0.005, 1e-5*snapshot.payload_mass));
		snapshot.settled_payload_mass = f64(settled_mass);
	}
	return snapshot;
}

connectivity_test_inventory :: proc(t: ^testing.T, snapshot: Connectivity_Test_Snapshot)
{
	expected_mass: f64;
	for chunk, index in assets.BRIDGE_CHUNKS
	{
		expected_mass += f64(chunk.mass);
		testing.expectf(t, abs(snapshot.origin_mass[index]-f64(chunk.mass)) <= max(0.005, 1e-5*f64(chunk.mass)),
			"source stone %d mass=%f expected=%f", index, snapshot.origin_mass[index], chunk.mass);
	}
	testing.expect(t, abs(snapshot.mass-expected_mass) <= max(0.05, 1e-5*expected_mass));
}

connectivity_test_member_state :: proc(t: ^testing.T, c: ^connectivity.Case, member: destruction.Chunk_ID) -> connectivity.Target_State
{
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&c.world, c.member_bodies[member]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return .Miss;
	}
	return .Supported if body.local_inertia.inverse_mass == 0 else .Loose;
}

connectivity_test_projectile_count :: proc(c: ^connectivity.Case, state: connectivity.Shot_State) -> int
{
	count: int;
	for projectile in c.projectiles
	{
		if projectile.state == state
		{
			count += 1;
		}
	}
	return count;
}

connectivity_test_flight :: proc(t: ^testing.T, c: ^connectivity.Case,
	material: ^Visual_Material_Overlap = nil, input: int = -1,
) -> physics.Status
{
	for _ in 0 ..< connectivity.PROJECTILE_LIFETIME
	{
		if connectivity_test_projectile_count(c, .Flight) == 0
		{
			return .Ok;
		}
		revision: u32 = c.topology_revision;
		status: physics.Status = connectivity.case_step(c);
		if !testing.expectf(t, status == .Ok, "ball flight tick=%d operation=%s status=%v", c.tick, c.operation, status)
		{
			return status;
		}
		if material != nil && connectivity_test_material_step(t, c, material, input, revision) != .Ok
		{
			return .Invalid_Description;
		}
	}
	if !testing.expect_value(t, connectivity_test_projectile_count(c, .Flight), 0)
	{
		return .Invalid_Description;
	}
	return .Ok;
}

connectivity_test_material_step :: proc(t: ^testing.T, c: ^connectivity.Case, material: ^Visual_Material_Overlap,
	input: int, previous_revision: u32,
) -> physics.Status
{
	phase: Visual_Material_Observation_Phase = .After_Step_With_Material if previous_revision != c.topology_revision else .After_Step;
	return visual_material_observe(t, &c.world, &c.session, c.tokens[:c.token_count], material, c.tick, input, phase);
}

connectivity_test_solve_contacts :: proc(t: ^testing.T, c: ^connectivity.Case) -> physics.Status
{
	// stop after the production contact phase so the test can sample the solved parent before it is replaced
	c.motion_count = c.token_count;
	status: physics.Status = connectivity.case_projectile_snapshot(c);
	if status != .Ok
	{
		return status;
	}
	for body, index in c.body_handles[:c.token_count]
	{
		state: physics.Body_State;
		state, status = physics.body_get(&c.world, body);
		if status != .Ok
		{
			return status;
		}
		c.motions[index] = {body=body, velocity=state.velocity};
	}
	status = physics.world_step(&c.world, connectivity.TIMESTEP);
	if status != .Ok
	{
		return status;
	}
	c.tick += 1;
	status = connectivity.case_contact_impacts(c);
	testing.expectf(t, status == .Ok, "solved contact tick=%d operation=%s status=%v", c.tick, c.operation, status);
	return status;
}

connectivity_test_free_intact :: proc(c: ^connectivity.Case, targets: []destruction.Chunk_ID) -> physics.Status
{
	commands: [assets.BRIDGE_BOND_COUNT]destruction.Session_Damage;
	count: int;
	for bond, index in assets.BRIDGE_BONDS
	{
		for target in targets
		{
			if bond.a == target || bond.b == target
			{
				commands[count] = {bond=destruction.Bond_ID(index), amount=bond.strength};
				count += 1;
				break;
			}
		}
	}
	return connectivity.case_apply_damage(c, c.root, commands[:count]);
}

Connectivity_Test_Contact :: struct
{
	using region: connectivity.Shot_Contact,
	loads: []connectivity.Shot_Reaction,
	count: int,
	positive_normal_dot: f32,
	estimate: collections.Presence_Status,
}

connectivity_test_solved_shot :: proc(t: ^testing.T, c: ^connectivity.Case, projectile: ^connectivity.Projectile,
	root: physics.Body_Handle, root_position: physics.Vector3) -> Connectivity_Test_Contact
{
	reaction, status := connectivity.case_projectile_reaction(c, projectile);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return {};
	}
	result: Connectivity_Test_Contact = {positive_normal_dot=1};
	matches: int;
	for span in c.impact_roots[:c.contact_count]
	{
		regions := c.impact_regions[span.first_region:span.end_region];
		if len(regions) == 0 || regions[0].body_count != 2
		{
			continue;
		}
		handles := regions[0].body_handles;
		ball_side: int = 0 if handles[0] == projectile.body else 1;
		if handles[ball_side] != projectile.body || handles[1-ball_side] != root
		{
			continue;
		}
		matches += 1;
		if !testing.expect_value(t, matches, 1)
		{
			return result;
		}
		result.loads = make([]connectivity.Shot_Reaction, span.end_point-span.first_point);
		for &region in regions
		{
			for point in region.contacts[:region.contact_count]
			{
				for &peer in regions
				{
					for other in peer.contacts[:peer.contact_count]
					{
						dot: f32 = math.vector3_dot(point.normal, other.normal);
						if point.normal_impulse > 0 && other.normal_impulse > 0
						{
							result.positive_normal_dot = min(result.positive_normal_dot, dot);
						}
						if dot < connectivity.PROJECTILE_REACTION_NORMAL_ALIGNMENT
						{
							reaction = {};
						}
					}
				}
			}
		}
		for &data in regions
		{
			for point in data.contacts[:data.contact_count]
			{
				normal: physics.Vector3 = point.normal if ball_side == 0 else math.vector3_scale(point.normal, -1);
				offset_b := math.vector3_subtract(point.offset_a, data.offset_b);
				location := math.vector3_add(root_position, offset_b if ball_side == 0 else point.offset_a);
				v_a, sa := connectivity.case_impact_velocity(c, data.body_handles[0], point.offset_a);
				v_b, sb := connectivity.case_impact_velocity(c, data.body_handles[1], offset_b);
				if !testing.expect_value(t, sa, physics.Status.Ok) || !testing.expect_value(t, sb, physics.Status.Ok)
				{
					return result;
				}
				if -math.vector3_dot(math.vector3_subtract(v_a, v_b), point.normal) <= connectivity.IMPACT_MINIMUM_SPEED
				{
					continue;
				}
				if point.normal_impulse > 0
				{
					result.loads[result.count] = {point=location, impulse=math.vector3_scale(normal, -point.normal_impulse)};
					result.count += 1;
				}
				projected: f32 = math.vector3_dot(normal, reaction);
				impulse: f32 = max(point.normal_impulse, projected) if projected > connectivity.PROJECTILE_REACTION_IMPULSE_FLOOR else point.normal_impulse;
				if impulse > result.impulse
				{
					result.region = {point=location, normal=normal, impulse=impulse};
				}
			}
		}
		if math.vector3_dot(result.normal, reaction) > connectivity.PROJECTILE_REACTION_IMPULSE_FLOOR
		{
			result.count, result.estimate = 1, .Present;
			result.loads[0] = {point=result.point, impulse=math.vector3_scale(result.normal, -result.impulse)};
		}
	}
	testing.expect_value(t, matches, 1);
	return result;
}

connectivity_test_identity :: proc(t: ^testing.T, c: ^connectivity.Case, member: destruction.Chunk_ID) -> destruction.Session_Shape_Identity
{
	geometry, status := destruction.session_geometry(&c.session, c.member_tokens[member]);
	if !testing.expect_value(t, status, destruction.Session_Status.Ok)
	{
		return {};
	}
	return geometry.slot_identities[geometry.asset.chunks[member].shape_slot];
}

connectivity_test_volley :: proc(t: ^testing.T, c: ^connectivity.Case, members: [2]destruction.Chunk_ID, order: int) -> [2]Connectivity_Test_Contact
{
	contacts: [2]Connectivity_Test_Contact;
	handles: [2]physics.Body_Handle;
	projectiles: [2]^connectivity.Projectile;
	first_launch: int = c.launch_count;
	for shot in 0 ..< 2
	{
		index: int = (order+shot)%2;
		member: destruction.Chunk_ID = members[index];
		geometry, status := destruction.session_geometry(&c.session, c.member_tokens[member]);
		body, body_status := physics.body_get(&c.world, c.member_bodies[member]);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return contacts;
		}
		handles[index] = c.member_bodies[member];
		point: physics.Vector3 = physics.rigid_pose_transform(math.vector3_subtract(geometry.asset.chunks[member].local_pose.position,
			geometry.local_center), body.pose);
		target, target_status := connectivity.case_chunk_target(c, member, point, {0, 0, -1});
		if !testing.expect_value(t, target_status, physics.Status.Ok)
		{
			return contacts;
		}
		focus: f32 : 2.5;
		ray: physics.Ray = physics.ray({point.x, point.y, target.minimum.z-focus}, {0, 0, 1}, 6);
		picked, picked_status := connectivity.case_target(c, ray);
		if !testing.expect_value(t, picked_status, physics.Status.Ok) || !testing.expect_value(t, picked.chunk, member) ||
			!testing.expect_value(t, connectivity.case_launch(c, ray, focus), physics.Status.Ok)
		{
			return contacts;
		}
		for &ball in c.projectiles
		{
			if ball.launch == first_launch+shot+1
			{
				projectiles[index] = &ball;
			}
		}
	}
	impacts: int = c.shot_impact_count;
	for _ in 0 ..< 10
	{
		if connectivity_test_solve_contacts(t, c) != .Ok
		{
			return contacts;
		}
		if c.shot_impact_count != impacts
		{
			break;
		}
	}
	if !testing.expect_value(t, c.shot_impact_count, impacts+2)
	{
		return contacts;
	}
	for handle, index in handles
	{
		body, status := physics.body_get(&c.world, handle);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return contacts;
		}
		contacts[index] = connectivity_test_solved_shot(t, c, projectiles[index], handle, body.pose.position);
		testing.expect(t, contacts[index].impulse >= connectivity.PROJECTILE_BREAK_IMPULSE);
	}
	return contacts;
}
