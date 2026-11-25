package physics_visuals

import "core:fmt"
import "core:testing"
import "core:time"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import scenarios "entasis_tools:physics/scenarios"
import scene "entasis_tools:physics/scene"

connectivity_test_continuous_impacts :: proc(t: ^testing.T)
{
	started: time.Tick = time.tick_now();
	for seed in VISUAL_INPUT_SEEDS
	{
		if connectivity_test_impact_history(t, seed, started) != .Ok
		{
			return;
		}
	}
	connectivity_test_targeted_history(t, started);
}

connectivity_test_impact_history :: proc(t: ^testing.T, seed: u32, started: time.Tick) -> scene.Status
{
	s: scenarios.Session;
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	if visual_input_open(t, &s, .Destruction_Connectivity) != .Ok
	{
		return .Invalid_Data;
	}
	c: ^connectivity.Case = s.owner.(^connectivity.Case);
	origins: [16]destruction.Chunk_ID = {assets.BRIDGE_DEMO_TARGETS[0], assets.BRIDGE_DEMO_TARGETS[1],
		129, 153, 155, 175, 199, 200, 227, 233, 243, 275, 286, 304, 310, 315};
	random: u32 = seed;
	misses, removals: int;
	maximum_depth: u32;
	for attempt in 0 ..< VISUAL_INPUT_ATTEMPTS
	{
		if !testing.expectf(t, time.tick_since(started) <= VISUAL_INPUT_LIMIT, "Bridge seed=%08x attempt=%d deadline", seed, attempt)
		{
			return .Invalid_Data;
		}
		random = visual_input_xorshift(random);
		origin: destruction.Chunk_ID = origins[int(random%u32(len(origins)))];
		ray: physics.Ray = connectivity.case_target_ray(origin);
		aim: physics.Vector3 = connectivity.case_aim_point(origin);
		if attempt%10 == 1
		{
			ray.origin.z = aim.z+3.6;
		}
		else if attempt%10 == 2
		{
			ray.origin.y += 2;
		}
		else if attempt%10 == 3
		{
			ray.origin.x += 0.4;
		}
		aim.x += 0.42*(f32((random>>9)%1024)/1023-0.5);
		aim.y += 0.40*(f32((random>>20)%1024)/1023-0.5);
		if attempt%19 == 18
		{
			aim.y += 10;
		}
		delta: physics.Vector3 = math.vector3_subtract(aim, ray.origin);
		distance: f32 = math.vector3_length(delta);
		ray.direction = math.vector3_scale(delta, 1/distance);
		result: scene.Status = scenarios.session_connectivity_launch(&s, ray, distance);
		if result == .End
		{
			misses += 1;
		}
		else if !testing.expectf(t, result == .Ok, "Bridge seed=%08x action=%d authored=%d ray=%v launch=%v", seed, attempt, origin, ray, result)
		{
			return result;
		}
		for step in 0 ..< 6
		{
			s.state = .Paused if attempt%4 == 0 && step == 0 else .Running;
			status: scene.Status = scenarios.session_step(&s, {mode=.Live});
			if !testing.expectf(t, status == .Ok, "Bridge seed=%08x action=%d substep=%d authored=%d ray=%v status=%v native=%s",
				seed, attempt, step, origin, ray, status, c.operation)
			{
				return status;
			}
		}
		if attempt%8 == 7
		{
			status: scene.Status = scenarios.session_showcase_clear_rubble(&s, max(u64), nil);
			if !testing.expectf(t, status == .Ok, "Bridge seed=%08x action=%d Clear status=%v", seed, attempt, status)
			{
				return status;
			}
			removals += scenarios.session_showcase_clear_result(&s).count;
		}
		packet: ^scene.Scene_Packet = &s.observation.packet;
		if !testing.expect_value(t, scene.frame_admit(&packet.frame, packet.entities[:], packet.geometries[:]), scene.Status.Ok) ||
			!testing.expect(t, !destruction.session_has_outstanding_requests(&c.session))
		{
			return .Invalid_Data;
		}
		for token in c.tokens[:c.token_count]
		{
			geometry, route := destruction.session_geometry(&c.session, token);
			if !testing.expect_value(t, route, destruction.Session_Status.Ok)
			{
				return .Invalid_Data;
			}
			maximum_depth = max(maximum_depth, geometry.depth);
		}
	}
	for _ in 0 ..< 180
	{
		if connectivity.case_projectiles_in_flight(c) == 0
		{
			break;
		}
		status: scene.Status = scenarios.session_step(&s, {mode=.Live});
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return status;
		}
	}
	fmt.printfln("Bridge seed=%08x attempts=%d launches=%d impacts=%d admitted=%d successful=%d no_cut=%d refused=%d missed_launch=%d cleared=%d depth=%d zones=%v",
		seed, VISUAL_INPUT_ATTEMPTS, c.launch_count, c.shot_impact_count, c.admitted_count, c.runtime_cut_count,
		c.no_cut_count, c.numerical_refusal_count, misses, removals, maximum_depth, c.zone_fractures);
	return .Ok;
}

Connectivity_Targeted_Publications :: struct
{
	observer: type_of(connectivity.Case{}.publication_consumer),
	user: rawptr,
	generation: map[u64]int,
	aimed: map[destruction.Session_Shape_Identity]scene.Availability,
	zones: [assets.Bridge_Zone]int,
	maximum_generation, later_outer: int,
}

connectivity_test_targeted_publication :: proc(user: rawptr, c: ^connectivity.Case, change: destruction.Session_Change,
	predecessor: destruction.Session_Shape_Identity) -> physics.Status
{
	probe: ^Connectivity_Targeted_Publications = (^Connectivity_Targeted_Publications)(user);
	status: physics.Status = probe.observer(probe.user, c, change, predecessor);
	if status != .Ok || change.operation != .Member_Fracture || destruction.session_change_outcome(change) != .Complete
	{
		return status;
	}
	parent, found := probe.generation[predecessor.sequence];
	if predecessor.sequence != 0 && !found
	{
		return .Invalid_Description;
	}
	generation := parent;
	if len(change.asset_revision.partition.geometry.steps) > 0
	{
		generation += 1;
	}
	probe.generation[change.sequence] = generation;
	probe.maximum_generation = max(probe.maximum_generation, generation);
	zone: assets.Bridge_Zone = connectivity.case_member_zone(c, c.cut_source);
	if zone != .Center && probe.zones[.Center] >= 49
	{
		probe.later_outer += 1;
	}
	probe.zones[zone] += 1;
	return .Ok;
}

connectivity_test_descendant_ray :: proc(c: ^connectivity.Case, probe: ^Connectivity_Targeted_Publications) -> (physics.Ray, f32, assets.Bridge_Zone, physics.Status)
{
	ray: physics.Ray;
	focus, mass: f32;
	generation: int;
	identity: destruction.Session_Shape_Identity;
	zone: assets.Bridge_Zone;
	for token, object in c.tokens[:c.token_count]
	{
		geometry, owner := destruction.session_geometry(&c.session, token);
		body, status := physics.body_get(&c.world, c.body_handles[object]);
		if owner != .Ok || status != .Ok
		{
			return {}, 0, {}, .Invalid_Description;
		}
		if connectivity.PROJECTILE_SPEED/(1/connectivity.PROJECTILE_MASS+body.local_inertia.inverse_mass) <= connectivity.PROJECTILE_BREAK_IMPULSE
		{
			continue;
		}
		for member in geometry.members
		{
			chunk: destruction.Chunk = geometry.asset.chunks[member];
			id: destruction.Session_Shape_Identity = geometry.slot_identities[chunk.shape_slot];
			level: int = probe.generation[id.sequence];
			if level == 0 || level < generation || (level == generation && chunk.mass <= mass) || probe.aimed[id] == .Available
			{
				continue;
			}
			child: Bridge_Test_Child = {body=c.body_handles[object]};
			connectivity_test_exposed_face(c, token, member, geometry, body, &child);
			if child.chord <= 0
			{
				continue;
			}
			point := physics.rigid_pose_transform(child.point, body.pose);
			normal := math.quaternion_transform(child.normal, body.pose.orientation);
			candidate := physics.ray(math.vector3_add(point, math.vector3_scale(normal, 3)), math.vector3_scale(normal, -1), 5.5);
			swept, distance, check := connectivity_test_sphere_target(c, candidate);
			if check == .Ok && swept == member
			{
				identity, ray, focus, generation, mass = id, candidate, distance, level, chunk.mass;
				zone = connectivity.case_member_zone(c, member);
			}
		}
	}
	if generation == 0
	{
		return {}, 0, {}, .Not_Found;
	}
	probe.aimed[identity] = .Available;
	return ray, focus, zone, .Ok;
}

connectivity_test_targeted_history :: proc(t: ^testing.T, started: time.Tick)
{
	s: scenarios.Session;
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	// the sustained current-material fixture grew to a measured 606,011,744
	// native bytes before accounting for its live observation
	if visual_input_open(t, &s, .Destruction_Connectivity, 768*1024*1024) != .Ok
	{
		return;
	}
	c: ^connectivity.Case = s.owner.(^connectivity.Case);
	probe: Connectivity_Targeted_Publications = {observer=c.publication_consumer, user=c.publication_context};
	defer delete(probe.generation);
	defer delete(probe.aimed);
	c.publication_context, c.publication_consumer = &probe, connectivity_test_targeted_publication;
	targets: [assets.Bridge_Zone]int = {.Center=49, .Left_Approach=13, .Right_Approach=13, .Left_Tower=13, .Right_Tower=13};
	cursors: [assets.Bridge_Zone]int;
	turn: [8]assets.Bridge_Zone = {.Center, .Left_Approach, .Center, .Right_Approach, .Center, .Left_Tower, .Center, .Right_Tower};
	for attempt in 0 ..< 256
	{
		if !testing.expectf(t, time.tick_since(started) <= VISUAL_INPUT_LIMIT,
			"Bridge targeted attempt=%d tick=%d launches=%d outcomes=%v deadline", attempt, c.tick, c.launch_count, c.zone_fractures)
		{
			return;
		}
		zone: assets.Bridge_Zone = turn[attempt%len(turn)];
		for target, next_zone in targets
		{
			if probe.zones[zone] >= targets[zone] && probe.zones[next_zone] < target
			{
				zone = next_zone;
				break;
			}
		}
		if probe.zones[zone] >= targets[zone]
		{
			if probe.later_outer > 0 && probe.maximum_generation >= 3
			{
				break;
			}
			zone = .Right_Tower;
		}
		ray: physics.Ray;
		distance: f32;
		aim: physics.Status = .Not_Found;
		if probe.maximum_generation < 3 && attempt%3 == 2
		{
			deep_zone: assets.Bridge_Zone;
			ray, distance, deep_zone, aim = connectivity_test_descendant_ray(c, &probe);
			if aim == .Ok
			{
				zone = deep_zone;
			}
		}
		if aim == .Not_Found
		{
			ray, distance, aim = connectivity_test_current_material_ray(c, zone, &cursors[zone]);
		}
		if aim == .Not_Found
		{
			continue;
		}
		if !testing.expect_value(t, aim, physics.Status.Ok) ||
			!testing.expect_value(t, scenarios.session_connectivity_launch(&s, ray, distance), scene.Status.Ok)
		{
			return;
		}
		for step in 0 ..< 10
		{
			denial: scenarios.Step_Budget_Denial;
			status: scene.Status = scenarios.session_step(&s, {mode=.Live}, denial=&denial);
			if status != .Ok
			{
				testing.expectf(t, status == .Ok, "Bridge targeted attempt=%d tick=%d zone=%v step=%d ray=%v status=%v operation=%s denial=%v native retained=%d required=%d limit=%d allocation=%v observer required=%d limit=%d bodies=%d members=%d bonds=%d cuts=%v",
					attempt, c.tick, zone, step, ray, status, c.operation, denial, c.allocator.retained, c.allocator.required,
					c.allocator.limit, c.allocator.allocation, s.observation.required_bytes, s.observation.budget, c.token_count, c.member_count, c.bond_count, c.zone_fractures);
				return;
			}
		}
		if c.launch_count%8 == 0 &&
			!testing.expect_value(t, scenarios.session_showcase_clear_rubble(&s, max(u64), nil), scene.Status.Ok)
		{
			return;
		}
	}
	fmt.printfln("Bridge targeted tick=%d launches=%d admitted=%d completed=%d secondary=%d no_cut=%d refused=%d material_generation=%d later_outer=%d zones=%v native_retained=%d",
		c.tick, c.launch_count, c.admitted_count, c.runtime_cut_count, c.secondary_cut_count, c.no_cut_count, c.numerical_refusal_count,
		probe.maximum_generation, probe.later_outer, probe.zones, c.allocator.retained);
	testing.expect_value(t, len(probe.generation), c.runtime_cut_count);
	testing.expect_value(t, probe.zones, c.zone_fractures);
	testing.expect(t, c.tick <= 6000 && c.launch_count <= 256 && c.runtime_cut_count > 96 &&
		probe.maximum_generation >= 3 && probe.later_outer > 0 && time.tick_since(started) <= VISUAL_INPUT_LIMIT);
	for target, zone in targets
	{
		testing.expectf(t, probe.zones[zone] >= target, "targeted zone=%v completed=%d required=%d", zone, probe.zones[zone], target);
	}
}

connectivity_test_current_material_ray :: proc(c: ^connectivity.Case, zone: assets.Bridge_Zone,
	cursor: ^int) -> (physics.Ray, f32, physics.Status)
{
	offsets: [5]physics.Vector3 = {{0, 0.16, -2.85}, {0, 0.18, 2.85}, {0, 2.9, 0}, {2.85, 0.24, -1}, {-2.85, 0.24, -1}};
	for _ in 0 ..< c.member_count
	{
		row: int = cursor^ % c.member_count;
		cursor^ += 1;
		member: destruction.Chunk_ID = destruction.Chunk_ID(row);
		if connectivity.case_member_zone(c, member) != zone || connectivity.case_member_role(c, member) == .Fixed
		{
			continue;
		}
		body, body_status := physics.body_get(&c.world, c.member_bodies[row]);
		geometry, route := destruction.session_geometry(&c.session, c.member_tokens[row]);
		if body_status != .Ok || route != .Ok
		{
			return {}, 0, .Invalid_Description;
		}
		chunk: destruction.Chunk = geometry.asset.chunks[row];
		point: physics.Vector3 = physics.rigid_pose_transform(math.vector3_subtract(chunk.local_pose.position, geometry.local_center), body.pose);
		for offset in offsets
		{
			origin: physics.Vector3 = math.vector3_add(point, offset);
			distance: f32 = math.vector3_length(offset);
			ray: physics.Ray = physics.ray(origin, math.vector3_scale(offset, -1/distance), distance);
			target, status := connectivity.case_target(c, ray);
			if status == .Not_Found
			{
				continue;
			}
			if status != .Ok
			{
				return {}, 0, status;
			}
			if target.chunk == member && (target.state == .Supported || target.state == .Loose)
			{
				swept, focus, sweep_status := connectivity_test_sphere_target(c, ray);
				if sweep_status == .Not_Found
				{
					continue;
				}
				if sweep_status != .Ok
				{
					return {}, 0, sweep_status;
				}
				if swept == member
				{
					return ray, focus, .Ok;
				}
			}
		}
	}
	return {}, 0, .Not_Found;
}
