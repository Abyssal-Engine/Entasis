package physics_visuals

import "core:testing"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import scenarios "entasis_tools:physics/scenarios"
import scene "entasis_tools:physics/scene"

Connectivity_Outer_Witness :: struct
{
	member: destruction.Chunk_ID,
	zone: assets.Bridge_Zone,
	role: assets.Bridge_Role,
	cut: scene.Availability,
}

@(test)
connectivity_test_outer_zones :: proc(t: ^testing.T)
{
	witnesses: [8]Connectivity_Outer_Witness = {
		{153, .Left_Approach, .Arch, .Available},
		{199, .Right_Approach, .Arch, .Available},
		{227, .Left_Tower, .Tower_Shaft, .Available},
		{275, .Right_Tower, .Tower_Shaft, .Available},
		{129, .Left_Approach, .Outer_Pier, .Unavailable},
		{200, .Right_Approach, .Deck, .Unavailable},
		{155, .Left_Approach, .Parapet, .Unavailable},
		{304, .Right_Tower, .Tower_Battlement, .Unavailable},
	};
	for witness in witnesses
	{
		connectivity_test_outer_stone(t, witness);
	}
	connectivity_test_right_approach_release(t);
	if !testing.failed(t)
	{
		connectivity_test_continuous_impacts(t);
	}
}

connectivity_test_outer_stone :: proc(t: ^testing.T, witness: Connectivity_Outer_Witness)
{
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(.Destruction_Connectivity, nil, input=.Live);
	s: scenarios.Session;
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	if !testing.expect_value(t, status, scene.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_create(&s, recipe), scene.Status.Ok)
	{
		return;
	}
	c: ^connectivity.Case = s.owner.(^connectivity.Case);
	member: destruction.Chunk_ID = witness.member;
	testing.expect_value(t, connectivity.case_member_zone(c, member), witness.zone);
	testing.expect_value(t, connectivity.case_member_role(c, member), witness.role);
	point: physics.Vector3 = connectivity.case_aim_point(member);
	ray: physics.Ray = physics.ray({point.x, point.y, min(-3.5, point.z-3.5)}, {0, 0, 1}, 12);
	if witness.role == .Deck
	{
		ray = physics.ray({point.x, point.y+4, point.z}, {0, -1, 0}, 8);
	}
	intact, target_status := connectivity.case_target(c, ray);
	if !testing.expectf(t, target_status == .Ok && intact.state == .Supported && intact.chunk == member,
		"%v %v aim member=%d hit member=%d state=%v status=%v", witness.zone, witness.role, member, intact.chunk, intact.state, target_status)
	{
		return;
	}
	lanes: [25]physics.Ray;
	lane_count: int;
	if witness.role != .Arch && witness.role != .Outer_Pier
	{
		lane_count = connectivity_test_outer_lanes(c, witness, ray, intact, lanes[:]);
		if !testing.expectf(t, lane_count >= 3, "%v %v member=%d has only %d intact course probes", witness.zone, witness.role, member, lane_count)
		{
			return;
		}
	}
	if witness.role == .Tower_Battlement
	{
		// the merlon has one narrow joint. graze its outer face horizontally
		// so the real solved load can dislodge it across the surveyed passage
		center := math.vector3_add(intact.point, math.vector3_scale(intact.normal, connectivity.PROJECTILE_RADIUS));
		tangent := math.vector3_normalize(math.vector3_cross(intact.normal, {0, 1, 0}));
		closing: f32 = (connectivity.IMPACT_MINIMUM_SPEED + connectivity.PROJECTILE_BREAK_IMPULSE/connectivity.PROJECTILE_MASS)/2;
		direction := math.vector3_normalize(math.vector3_subtract(tangent, math.vector3_scale(intact.normal, closing/connectivity.PROJECTILE_SPEED)));
		trial := physics.ray(math.vector3_subtract(center, math.vector3_scale(direction, 3)), direction, 5.5);
		swept, _, check := connectivity_test_sphere_target(c, trial);
		if !testing.expectf(t, check == .Ok && swept == member, "battlement grazing sweep reached %d, expected %d, status=%v ray=%v", swept, member, check, trial) ||
			connectivity_test_visible_hit(t, &s, c, trial, 3) != .Ok
		{
			return;
		}
	}
	// strike distinct sites on both faces of the original course. the probe
	// lanes below stay in the intact frame through any later motion
	offsets: [8][2]f32 = {{0, 0}, {-.22, .12}, {.22, -.12}, {0, 0}, {.14, .14}, {-.14, -.14}, {0, .18}, {0, -.18}};
	span: physics.Vector3 = math.vector3_subtract(intact.maximum, intact.minimum);
	tangent: physics.Vector3 = {1, 0, 0};
	across: physics.Vector3 = {0, 0, 1} if witness.role == .Deck else {0, 1, 0};
	thickness: f32 = abs(math.vector3_dot(span, ray.direction));
	side: f32 = 1 if intact.point.x < 0 else -1;
	for offset, angle in offsets
	{
		if witness.role == .Tower_Battlement
		{
			break;
		}
		rear: int = (angle/3)%2;
		station := math.vector3_add(intact.point, math.vector3_add(
			math.vector3_scale(tangent, offset[0]*min(span.x, 1.2)), math.vector3_scale(across, offset[1]*abs(math.vector3_dot(span, across)))));
		normal := math.vector3_scale(ray.direction, 1-2*f32(rear));
		station = math.vector3_add(station, math.vector3_scale(ray.direction, f32(rear)*thickness));
		direction := math.vector3_normalize(math.vector3_add(normal, math.vector3_scale(tangent, side*(.20 if angle%2 == 0 else -.26))));
		trial := physics.ray(math.vector3_subtract(station, math.vector3_scale(direction, 3)), direction, 5);
		swept_member, _, sweep := connectivity_test_sphere_target(c, trial);
		if sweep == .Not_Found || (sweep == .Ok && c.member_origins[swept_member] != witness.member)
		{
			continue;
		}
		if !testing.expect_value(t, sweep, physics.Status.Ok) || connectivity_test_visible_hit(t, &s, c, trial, 3) != .Ok
		{
			return;
		}
		if lane_count == 0 && c.zone_fractures[witness.zone] > 0
		{
			break;
		}
	}
	if witness.cut == .Available
	{
		leaves: int;
		for origin, row in c.member_origins[:c.member_count]
		{
			if origin == member && connectivity_test_identity(t, c, destruction.Chunk_ID(row)).sequence > 0
			{
				leaves += 1;
			}
		}
		testing.expectf(t, c.zone_fractures[witness.zone] > 0 && leaves >= 3,
			"%v %v member=%d solved=%d current generated leaves=%d admitted=%d no_cut=%d refused=%d", witness.zone, witness.role,
			member, c.shot_impact_count, leaves, c.admitted_count, c.no_cut_count, c.numerical_refusal_count);
	}
	if lane_count > 0
	{
		connectivity_test_outer_opening(t, &s, c, witness, lanes[:lane_count]);
	}
	testing.expect_value(t, c.released, connectivity.Release_State.Attached);
	testing.expect_value(t, c.supported_payload_members, assets.BRIDGE_PAYLOAD_COUNT);
	connectivity_test_inventory(t, connectivity_test_snapshot(t, c));
}

connectivity_test_sphere_target :: proc(c: ^connectivity.Case, ray: physics.Ray) -> (destruction.Chunk_ID, f32, physics.Status)
{
	muzzle: f32 = connectivity.PROJECTILE_MUZZLE_OFFSET;
	start := math.vector3_add(ray.origin, math.vector3_scale(ray.direction, muzzle));
	hit, status := physics.sweep_closest(&c.world, c.projectile_shape, physics.pose(start), physics.velocity(ray.direction),
		ray.maximum_t-muzzle, connectivity.case_masonry_query_filter(c));
	if status != .Ok || hit.sweep.state != .Hit || hit.sweep.t0 <= .03
	{
		return destruction.CHUNK_ID_NONE, 0, .Not_Found if status == .Ok else status;
	}
	body, body_status := physics.collidable_body_handle(hit.collidable);
	if body_status != .Ok
	{
		return destruction.CHUNK_ID_NONE, 0, .Not_Found;
	}
	_, view, route := destruction.session_component_from_body(&c.session, body);
	if route != .Ok
	{
		return destruction.CHUNK_ID_NONE, 0, .Invalid_Description;
	}
	members := view.geometry.members;
	child: int = int(hit.sweep.child_b) if len(members) > 1 else 0;
	if child < 0 || child >= len(members)
	{
		return destruction.CHUNK_ID_NONE, 0, .Not_Found;
	}
	return members[child], muzzle+hit.sweep.t1, .Ok;
}

connectivity_test_outer_opening :: proc(t: ^testing.T, s: ^scenarios.Session, c: ^connectivity.Case,
	witness: Connectivity_Outer_Witness, lanes: []physics.Ray)
{
	cleared: int;
	for round in 0 ..< 12
	{
		for _ in 0 ..< 25
		{
			if !testing.expect_value(t, scenarios.session_step(s, {mode=.Live}), scene.Status.Ok)
			{
				return;
			}
		}
		cleared = 0;
		for lane in lanes
		{
			_, lane_status := connectivity.case_masonry_ray(c, lane);
			if lane_status == .Not_Found
			{
				cleared += 1;
			}
			else if !testing.expect_value(t, lane_status, physics.Status.Ok)
			{
				return;
			}
		}
		if cleared >= 3 || round == 11
		{
			break;
		}
		action: scene.Status = connectivity_test_outer_clearance_hit(t, s, c, witness, lanes, round);
		if action != .Ok && action != .End
		{
			return;
		}
	}
	blocked, blocked_status := connectivity.case_target(c, lanes[0]);
	testing.expectf(t, cleared >= 3, "%v %v member=%d cleared %d/%d probes; first hit state=%v member=%d point=%v status=%v solved=%d cuts=%d no_cut=%d refused=%d",
		witness.zone, witness.role, witness.member, cleared, len(lanes), blocked.state, blocked.chunk, blocked.point, blocked_status,
		c.shot_impact_count, c.zone_fractures[witness.zone], c.no_cut_count, c.numerical_refusal_count);
}

connectivity_test_right_approach_release :: proc(t: ^testing.T)
{
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(.Destruction_Connectivity, nil, input=.Live);
	s: scenarios.Session;
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	if !testing.expect_value(t, status, scene.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_create(&s, recipe), scene.Status.Ok)
	{
		return;
	}
	c: ^connectivity.Case = s.owner.(^connectivity.Case);
	witness: Connectivity_Outer_Witness = {199, .Right_Approach, .Arch, .Unavailable};
	arch_ray: physics.Ray = connectivity.case_target_ray(witness.member);
	intact, target_status := connectivity.case_target(c, arch_ray);
	if !testing.expect_value(t, target_status, physics.Status.Ok) ||
		!testing.expect_value(t, intact.state, connectivity.Target_State.Supported) || !testing.expect_value(t, intact.chunk, witness.member)
	{
		return;
	}
	// the overhead arch sits on a four-stone course. strike both faces of that bearing without aiming at the arch
	lanes: [25]physics.Ray;
	lane_count: int = connectivity_test_outer_lanes(c, witness, arch_ray, intact, lanes[:]);
	if !testing.expect(t, lane_count >= 3)
	{
		return;
	}
	minimum_launches :: 4;
	for member in ([4]destruction.Chunk_ID{175, 176, 177, 178})
	{
		// stop striking bearings once the minimum volley has left the arch loose
		if c.launch_count >= minimum_launches && connectivity_test_member_state(t, c, witness.member) == .Loose
		{
			break;
		}
		point: physics.Vector3 = connectivity.case_aim_point(member);
		side: f32 = -1 if point.z < 0 else 1;
		ray: physics.Ray = physics.ray({point.x, point.y, point.z+side*3.5}, {0, 0, -side}, 7);
		for _ in 0 ..< 2
		{
			launch: physics.Status = connectivity.case_launch(c, ray, 3.5);
			if !testing.expect(t, launch == .Ok || launch == .Not_Found)
			{
				return;
			}
			for _ in 0 ..< 14
			{
				if !testing.expect_value(t, scenarios.session_step(&s, {mode=.Live}), scene.Status.Ok)
				{
					return;
				}
			}
		}
	}
	if !testing.expectf(t, connectivity_test_member_state(t, c, witness.member) == .Loose,
		"right approach arch stayed supported after %d solved bearing strikes", c.shot_impact_count)
	{
		return;
	}
	testing.expectf(t, c.launch_count >= minimum_launches && c.shot_damage_count > 0,
		"right bearing volley launches=%d solved impacts=%d damaging impacts=%d", c.launch_count, c.shot_impact_count, c.shot_damage_count);
	connectivity_test_outer_opening(t, &s, c, witness, lanes[:lane_count]);
	testing.expect_value(t, c.released, connectivity.Release_State.Attached);
	testing.expect_value(t, c.supported_payload_members, assets.BRIDGE_PAYLOAD_COUNT);
	connectivity_test_inventory(t, connectivity_test_snapshot(t, c));
}

connectivity_test_outer_lanes :: proc(c: ^connectivity.Case, witness: Connectivity_Outer_Witness,
	aim: physics.Ray, intact: connectivity.Target, lanes: []physics.Ray) -> int
{
	width: f32 = min(0.14, (intact.maximum.x-intact.minimum.x)*0.18);
	height: f32 = min(0.14, (intact.maximum.y-intact.minimum.y)*0.18);
	count: int;
	for index in 0 ..< len(lanes)
	{
		lane: physics.Ray = aim;
		lane.origin.x += f32(index%5-2)*width;
		if witness.role == .Deck
		{
			lane.origin.z += f32(index/5-2)*width;
		}
		else
		{
			lane.origin.y += f32(index/5-2)*height;
		}
		front, status := connectivity.case_target(c, lane);
		if status != .Ok || front.chunk != witness.member || front.state != .Supported
		{
			continue;
		}
		if witness.role == .Tower_Shaft
		{
			// locate this front wall's real interior face before it moves. the rear wall lies further away
			back_ray: physics.Ray = physics.ray({lane.origin.x, lane.origin.y, intact.maximum.z+0.10}, {0, 0, -1}, 1.2);
			back, back_status := connectivity.case_target(c, back_ray);
			if back_status != .Ok || back.chunk != witness.member || back.state != .Supported
			{
				continue;
			}
			lane.maximum_t = back.point.z-lane.origin.z+0.02;
		}
		else if witness.role == .Deck
		{
			lane.maximum_t = lane.origin.y-front.point.y+0.08;
		}
		else
		{
			if witness.role == .Arch
			{
				// begin at the original arch face to test clearance through the opening
				lane.origin.z = front.point.z-0.04;
			}
			// stop inside the original course, clear of an adjacent back course at the same joint
			lane.maximum_t = intact.maximum.z-lane.origin.z-0.04;
		}
		lanes[count] = lane;
		count += 1;
	}
	return count;
}

connectivity_test_outer_clearance_hit :: proc(t: ^testing.T, s: ^scenarios.Session, c: ^connectivity.Case,
	witness: Connectivity_Outer_Witness, lanes: []physics.Ray, round: int) -> scene.Status
{
	for lane_index in 0 ..< len(lanes)
	{
		lane := lanes[(len(lanes)/2 + round*3 + lane_index)%len(lanes)];
		blocker, status := connectivity.case_target(c, lane);
		if status != .Ok || (blocker.state != .Supported && blocker.state != .Loose) ||
			connectivity.case_member_zone(c, blocker.chunk) != witness.zone
		{
			continue;
		}
		// the lane identifies the blocked surface even on a large compound.
		// shoot it obliquely or across the passage when the surrounding wall admits the ball
		side: f32 = 1 if blocker.point.x < 0 else -1;
		depth: f32 = 1 if blocker.point.z < 0 else -1;
		tangent := math.vector3_normalize(math.vector3_add(blocker.normal, {side*0.26, 0.11, 0}));
		views: [8]physics.Vector3 = {tangent, {side, .19, -.42*depth}, {-side, .24, -.36*depth},
			{0, .31, depth}, {side*.28, .15, -depth}, {-side*.24, 1, .28*depth},
			{side*.42, -.36, depth}, {-side, .05, -.05*depth}};
		for index in 0 ..< len(views)
		{
			view := math.vector3_normalize(views[(index + round)%len(views)]);
			ray := physics.ray(math.vector3_add(blocker.point, math.vector3_scale(view, 3)),
				math.vector3_scale(view, -1), 5.5);
			member, focus, sweep := connectivity_test_sphere_target(c, ray);
			if sweep == .Not_Found
			{
				continue;
			}
			if !testing.expect_value(t, sweep, physics.Status.Ok)
			{
				return .Invalid_Data;
			}
			if member == blocker.chunk
			{
				return connectivity_test_visible_hit(t, s, c, ray, focus);
			}
		}
	}
	return .End;
}
