package destruction_connectivity

import destruction "entasis:destruction"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"

DEMO_OUTER_START_TICK :: 560;

case_demo_outer_step :: proc(c: ^Case) -> physics.Status
{
	if c.released != .Released || c.tick < DEMO_OUTER_START_TICK || c.tick < c.release_tick+244
	{
		return .Ok;
	}
	if c.demo_outer_tick == 0
	{
		_, status := case_masonry_ray(c, case_deck_probe_ray());
		if status == .Ok
		{
			return .Ok;
		}
		if status != .Not_Found
		{
			return status;
		}
		c.demo_outer_tick = c.tick;
	}
	spacing: u64 : 14;
	elapsed: u64 = c.tick-c.demo_outer_tick;
	targets: [len(assets.BRIDGE_OUTER_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_OUTER_DEMO_TARGETS;
	shot: int = int(elapsed/spacing);
	phase: u64 = elapsed%spacing;
	if phase != 0 && (shot < 3*len(targets) || phase != 6)
	{
		return .Ok;
	}
	settling: u64 = 60 if c.demo_first_pier == 1 else spacing;
	if c.tick >= STEPS-settling
	{
		return .Ok;
	}
	point: physics.Vector3;
	forward: physics.Vector3;
	if shot < 3*len(targets)
	{
		// work across the front, side and upper faces of the outer footing.
		// the four dressed base stones expose two different side walls each
		index: int = shot/2 if shot < 2*len(targets) else shot-2*len(targets);
		member: destruction.Chunk_ID = targets[index];
		point = case_aim_point(member);
		side: f32 = -1 if point.x < case_aim_point(assets.BRIDGE_OUTER_DEMO_SECTION).x else 1;
		if shot < 2*len(targets) && shot%2 == 0
		{
			forward.z = 1 if point.z < 0 else -1;
		}
		else
		{
			forward.x = -side;
			point.z *= 0.48;
			point.y += 0.8 if shot >= 2*len(targets) else -0.045;
		}
	}
	else
	{
		// a loose section pushed along the depth ray can still obstruct it.
		// strike across the span to move the actual blocker out of the lane
		lane: physics.Ray = case_demo_outer_section_ray(c);
		blocker, inspection := case_target(c, lane);
		if inspection == .Not_Found || (inspection == .Ok && blocker.state == .Fixed)
		{
			return .Ok;
		}
		if inspection != .Ok
		{
			return inspection;
		}
		return case_outer_clearance_shot(c, lane, blocker);
	}
	if c.demo_first_pier == 1
	{
		// approach the opposite footing from the other side of the gorge
		point.x, point.z = -point.x, -point.z;
		forward.x, forward.z = -forward.x, -forward.z;
	}
	distance: f32 = 3 if abs(forward.x) > 0.99 else 5;
	origin: physics.Vector3 = math.vector3_subtract(point, math.vector3_scale(forward, distance));
	ray: physics.Ray = physics.ray(origin, forward, 2*distance);
	blocker, inspection := case_target(c, ray);
	if inspection == .Not_Found || (inspection == .Ok && blocker.state == .Fixed)
	{
		return .Ok;
	}
	if inspection != .Ok
	{
		return inspection;
	}
	status: physics.Status = case_launch(c, ray, math.vector3_length(math.vector3_subtract(blocker.point, origin)));
	if status != .Ok && status != .Not_Found
	{
		return status;
	}
	// from the far bank, strike the freed parapet before it can lodge
	// in the opening. its footing still receives the same physical volley
	if c.demo_first_pier == 1 && shot%2 == 1
	{
		lane: physics.Ray = case_demo_outer_section_ray(c);
		high: physics.Ray = physics.ray({lane.origin.x, lane.origin.y+3, 1.0}, {0, -1, 0}, 4);
		crest, overhead := case_target(c, high);
		if overhead != .Ok && overhead != .Not_Found
		{
			return overhead;
		}
		if overhead == .Ok && crest.state == .Loose && case_member_role(c, crest.chunk) == .Parapet
		{
			aim: physics.Vector3 = crest.point;
			aim.y -= 0.35*(crest.point.y-crest.minimum.y);
			direction := math.vector3_normalize(physics.Vector3{-0.32, 0.08, -1});
			eye := math.vector3_subtract(aim, math.vector3_scale(direction, 4));
			status = case_launch(c, physics.ray(eye, direction, 8), 4);
		}
	}
	return .Ok if status == .Not_Found else status;
}

case_demo_inner_step :: proc(c: ^Case) -> physics.Status
{
	start: u64 : 30;
	shot_spacing: u64 : 14;
	attempts_per_target: u64 : 2;
	if c.tick < start || (c.tick-start)%shot_spacing != 0
	{
		return .Ok;
	}
	elapsed: u64 = c.tick-start;
	targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
	targets_per_pier: int : len(assets.BRIDGE_DEMO_TARGETS)/2;
	pier_targets: []destruction.Chunk_ID = targets[c.demo_first_pier*targets_per_pier:][:targets_per_pier];
	target: int = int(elapsed/(shot_spacing*attempts_per_target));
	ray: physics.Ray;
	focus: f32;
	if target < targets_per_pier
	{
		chunk: destruction.Chunk_ID = pier_targets[target];
		supported, status := case_authored_supported(c, chunk);
		if status != .Ok || supported == .Missing
		{
			return status;
		}
		ray = case_target_ray(chunk);
		focus = abs(case_aim_point(chunk).z-ray.origin.z);
	}
	else
	{
		follow_up: int = int(elapsed/shot_spacing)-targets_per_pier*int(attempts_per_target);
		if follow_up >= 4*targets_per_pier
		{
			return .Ok;
		}
		if c.released == .Attached
		{
			// the upper courses can still carry the arch after its lower
			// stones have lost material. aim at successive bearing heights
			ray = case_target_ray(pier_targets[follow_up%targets_per_pier]);
			ray.origin.y += 0.55 + 0.46*f32(follow_up/targets_per_pier);
			hit, aimed := case_target(c, ray);
			if aimed == .Not_Found || (aimed == .Ok && hit.state == .Fixed)
			{
				return .Ok;
			}
			if aimed != .Ok
			{
				return aimed;
			}
			status: physics.Status = case_launch(c, ray, math.vector3_length(math.vector3_subtract(hit.point, ray.origin)));
			return .Ok if status == .Not_Found else status;
		}
		if follow_up >= targets_per_pier
		{
			lane: int = follow_up%targets_per_pier;
			status: physics.Status = case_launch_pier_lane_clearance(c, pier_targets[lane]);
			return .Ok if status == .Not_Found else status;
		}
		// sweep loose base stones out of the two exposed depth lanes
		row: int = (follow_up%2)*(targets_per_pier/2);
		chunk: destruction.Chunk_ID = pier_targets[row];
		ray = case_debris_clearance_ray(chunk);
		focus = abs(case_aim_point(chunk).x);
		obstruction, inspection := case_target(c, ray);
		if inspection != .Ok && inspection != .Not_Found
		{
			return inspection;
		}
		if obstruction.state != .Loose && obstruction.state != .Supported
		{
			return .Ok;
		}
	}
	status: physics.Status = case_launch(c, ray, focus);
	return .Ok if status == .Not_Found else status;
}

case_scripted_step :: proc(c: ^Case, backing: ^memory.Backing_Budget = nil, backing_checkpoint: ^u64 = nil) -> (status: physics.Status)
{
	launches: int = c.launch_count;
	defer
	{
		if status != .Ok && c.launch_count != launches
		{
			c.stopped_status = status;
		}
	}
	status = case_demo_inner_step(c);
	if status != .Ok
	{
		return status;
	}
	if c.released == .Released && c.tick >= c.release_tick+100 && c.tick-c.release_tick <= 460 && (c.tick-c.release_tick-100)%18 == 0
	{
		ordinal: int = int((c.tick-c.release_tick-100)/18);
		ray, focus, clearance := case_payload_clearance_ray(c, ordinal);
		if clearance == .Ok
		{
			clearance = case_launch(c, ray, focus);
		}
		if clearance != .Ok && clearance != .Not_Found
		{
			return clearance;
		}
	}
	status = case_demo_outer_step(c);
	return case_step(c, backing, backing_checkpoint) if status == .Ok else status;
}
