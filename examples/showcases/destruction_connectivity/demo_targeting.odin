package destruction_connectivity

import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"

case_aim_point :: proc(chunk: destruction.Chunk_ID) -> physics.Vector3
{
	targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
	points: [len(targets)]physics.Vector3 = assets.BRIDGE_DEMO_POINTS;
	for target, index in targets
	{
		if target == chunk
		{
			return points[index];
		}
	}
	outer_targets: [len(assets.BRIDGE_OUTER_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_OUTER_DEMO_TARGETS;
	outer_points: [len(outer_targets)]physics.Vector3 = assets.BRIDGE_OUTER_DEMO_POINTS;
	for target, index in outer_targets
	{
		if target == chunk
		{
			return outer_points[index];
		}
	}
	chunks: [CHUNK_COUNT]destruction.Chunk = assets.BRIDGE_CHUNKS;
	return chunks[int(chunk)].local_pose.position;
}

case_target_ray :: proc(chunk: destruction.Chunk_ID) -> physics.Ray
{
	point: physics.Vector3 = case_aim_point(chunk);
	start: f32 = assets.BRIDGE_TARGET_DEPTH+6;
	side: f32 = -1 if point.z < 0 else 1;
	return physics.ray({point.x, point.y, side*start}, {0, 0, -side}, 2*start);
}

case_pier_probe_ray :: proc(chunk: destruction.Chunk_ID) -> physics.Ray
{
	point: physics.Vector3 = case_aim_point(chunk);
	depth: f32 = assets.BRIDGE_TARGET_DEPTH+0.03;
	return physics.ray({point.x, point.y, -depth}, {0, 0, 1}, 2*depth);
}

case_pier_opening :: proc(c: ^Case, pier: int) -> physics.Status
{
	targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
	per_pier: int = len(targets)/2;
	first: int = pier*per_pier;
	for target in targets[first:first+per_pier]
	{
		_, status := case_masonry_ray(c, case_pier_probe_ray(target));
		if status == .Ok
		{
			return .Not_Found;
		}
		if status != .Not_Found
		{
			return status;
		}
	}
	return .Ok;
}

case_launch_pier_lane_clearance :: proc(c: ^Case, member: destruction.Chunk_ID) -> physics.Status
{
	blocker, probe := case_target(c, case_pier_probe_ray(member));
	if probe != .Ok
	{
		return probe;
	}
	if blocker.state != .Loose && blocker.state != .Supported
	{
		return .Not_Found;
	}
	// a fragment can overhang the front probe. push it away from the bay along the span
	direction: f32 = -1 if blocker.point.x < 0 else 1;
	origin: physics.Vector3 = blocker.point;
	origin.x -= direction*4;
	ray: physics.Ray = physics.ray(origin, {direction, 0, 0}, 5.6);
	visible, inspection := case_target(c, ray);
	if inspection != .Ok
	{
		return inspection;
	}
	if visible.state != .Loose && visible.state != .Supported
	{
		return .Not_Found;
	}
	return case_launch(c, ray, abs(visible.point.x-ray.origin.x));
}

case_debris_clearance_ray :: proc(chunk: destruction.Chunk_ID) -> physics.Ray
{
	point: physics.Vector3 = case_aim_point(chunk);
	side: f32 = -1 if point.x < 0 else 1;
	return physics.ray({0, point.y, point.z*0.55}, {side, 0, 0}, abs(point.x)+1.4);
}

case_deck_probe_ray :: proc() -> physics.Ray
{
	point: physics.Vector3 = assets.BRIDGE_DECK_PROBE;
	depth: f32 = assets.BRIDGE_DECK_HALF_DEPTH+0.04;
	return physics.ray({point.x, point.y, -depth}, {0, 0, 1}, 2*depth);
}

case_demo_outer_section_ray :: proc(c: ^Case) -> physics.Ray
{
	ray: physics.Ray = case_target_ray(assets.BRIDGE_OUTER_DEMO_SECTION);
	if c.demo_first_pier == 1
	{
		ray.origin.x, ray.origin.z, ray.direction.z = -ray.origin.x, -ray.origin.z, -ray.direction.z;
	}
	return ray;
}

// a transverse shot needs a visible face whose contact normal transfers
// impulse across the old sightline, including when the blocker has rotated
case_outer_clearance_shot :: proc(c: ^Case, lane: physics.Ray, blocker: Target) -> physics.Status
{
	geometry, route := destruction.session_geometry(&c.session, blocker.token);
	if route != .Ok
	{
		return assets.fracture_session_status(route);
	}
	body, status := physics.body_get(&c.world, blocker.body);
	if status != .Ok
	{
		return status;
	}
	velocity := math.vector3_add(body.velocity.linear,
		math.vector3_cross(body.velocity.angular, math.vector3_subtract(blocker.point, body.pose.position)));
	// the far-bank parapet volley leaves moving fragments to land. the
	// near-bank volley keeps striking exposed masonry across the span
	if c.demo_first_pier == 1 && body.local_inertia.inverse_mass > 0 &&
		(math.vector3_length(velocity) > 0.7 || math.vector3_length(body.velocity.angular) > 0.8)
	{
		return .Ok;
	}
	away: f32 = 1 if lane.origin.x-blocker.minimum.x <= blocker.maximum.x-lane.origin.x else -1;
	best, focus: f32;
	ray: physics.Ray;
	zone: assets.Bridge_Zone = case_member_zone(c, blocker.chunk);
	for member in geometry.members
	{
		if case_member_zone(c, member) != zone || case_member_role(c, member) == .Fixed
		{
			continue;
		}
		chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
		hull: ^physics.Convex_Hull = &geometry.asset.shape_slots[int(chunk.shape_slot)].hull;
		for face in 0 ..< int(hull.face_start_indices.length)
		{
			normal, _ := physics.convex_hull_get_face_plane(hull, face);
			normal = math.quaternion_transform(math.quaternion_transform(normal, chunk.local_pose.orientation), body.pose.orientation);
			if -away*normal.x < 0.35
			{
				continue;
			}
			first: int = int(hull.face_start_indices.memory[face]);
			end: int = int(hull.face_vertex_indices.length);
			if face+1 < int(hull.face_start_indices.length)
			{
				end = int(hull.face_start_indices.memory[face+1]);
			}
			center, vector_area: physics.Vector3;
			ring := hull.face_vertex_indices.memory[first:end];
			anchor := physics.convex_hull_get_point(hull, int(ring[0]));
			p := anchor;
			for id in ring
			{
				q := physics.convex_hull_get_point(hull, int(id));
				center = math.vector3_add(center, q);
				vector_area = math.vector3_add(vector_area, math.vector3_cross(math.vector3_subtract(p, anchor), math.vector3_subtract(q, anchor)));
				p = q;
			}
			center = physics.rigid_pose_transform(math.vector3_scale(center, 1/f32(len(ring))), chunk.local_pose);
			center = physics.rigid_pose_transform(math.vector3_subtract(center, geometry.local_center), body.pose);
			if math.vector3_length(math.vector3_subtract(center, blocker.point)) > IMPACT_RADIUS
			{
				continue;
			}
			rank: f32 = abs(normal.x)*math.vector3_length(vector_area)*(1 if member == blocker.chunk else 0.15);
			if rank <= best
			{
				continue;
			}
			for sample in 0 ..< 3
			{
				aim: physics.Vector3 = center;
				if sample != 0
				{
					vertex := physics.convex_hull_get_point(hull, int(ring[(sample-1)*len(ring)/2]));
					vertex = physics.rigid_pose_transform(vertex, chunk.local_pose);
					vertex = physics.rigid_pose_transform(math.vector3_subtract(vertex, geometry.local_center), body.pose);
					aim = math.vector3_add(math.vector3_scale(center, 0.55), math.vector3_scale(vertex, 0.45));
				}
				for depth in ([3]f32{0, 0.65, -0.65})
				{
					look: physics.Vector3 = math.vector3_normalize(math.vector3_add(normal, {0, 0.12, depth}));
					origin: physics.Vector3 = math.vector3_add(aim, math.vector3_scale(look, 3.1));
					trial: physics.Ray = physics.ray(origin, math.vector3_scale(look, -1), 6.2);
					muzzle := math.vector3_add(origin, math.vector3_scale(trial.direction, PROJECTILE_MUZZLE_OFFSET));
					hit, sweep := physics.sweep_closest(&c.world, c.projectile_shape, physics.pose(muzzle),
						physics.velocity(trial.direction), 4, case_masonry_query_filter(c));
					if sweep != .Ok && sweep != .Not_Found
					{
						return sweep;
					}
					if sweep == .Not_Found || hit.sweep.t1 <= 0 || -away*hit.sweep.normal.x < 0.3
					{
						continue;
					}
					handle, found := physics.collidable_body_handle(hit.collidable);
					if found != .Ok
					{
						continue;
					}
					if math.vector3_length(math.vector3_subtract(hit.sweep.location, blocker.point)) > IMPACT_RADIUS
					{
						continue;
					}
					hit_members: []destruction.Chunk_ID = geometry.members;
					weight: f32 = rank*abs(hit.sweep.normal.x);
					if handle != blocker.body
					{
						// the ball can meet a neighboring stone before a thin
						// ray reaches this shard. clear only a loose local prop
						other, owner := case_contact_component(c, handle);
						if owner != .Ok || other.body.local_inertia.inverse_mass <= 0
						{
							continue;
						}
						hit_members = other.view.geometry.members;
						weight *= 0.16;
					}
					index: int = 0 if len(hit_members) == 1 else int(hit.sweep.child_b);
					if index < 0 || index >= len(hit_members)
					{
						continue;
					}
					hit_member: destruction.Chunk_ID = hit_members[index];
					if case_member_zone(c, hit_member) != zone || case_member_role(c, hit_member) == .Fixed
					{
						continue;
					}
					if handle == blocker.body && hit_member != member
					{
						weight *= 0.25;
					}
					if weight > best
					{
						best, ray, focus = weight, trial, PROJECTILE_MUZZLE_OFFSET+hit.sweep.t1;
					}
				}
			}
		}
	}
	if best == 0
	{
		return .Ok;
	}
	status = case_launch(c, ray, focus);
	return .Ok if status == .Not_Found else status;
}

case_payload_clearance_ray :: proc(c: ^Case, ordinal: int) -> (physics.Ray, f32, physics.Status)
{
	minimum_height: f32 = assets.BRIDGE_DECK_PROBE.y/2;
	side: f32 = -1 if c.demo_first_pier == 0 else 1;
	reach: f32 : 8;
	best_mass, focus: f32;
	ray: physics.Ray;
	for token, index in c.tokens[:c.token_count]
	{
		handle: physics.Body_Handle = c.body_handles[index];
		body, status := physics.body_get(&c.world, handle);
		if status != .Ok
		{
			return {}, 0, status;
		}
		if body.local_inertia.inverse_mass == 0 || body.pose.position.y < minimum_height ||
			math.vector3_length(body.velocity.linear) >= 0.7 || math.vector3_length(body.velocity.angular) >= 0.75
		{
			continue;
		}
		geometry, geometry_status := destruction.session_geometry(&c.session, token);
		if geometry_status != .Ok
		{
			return {}, 0, .Invalid_Description;
		}
		mass: f32;
		for member in geometry.members
		{
			if case_member_center_payload(c, member) == .Present
			{
				mass += geometry.asset.chunks[int(member)].mass;
			}
		}
		if mass <= best_mass
		{
			continue;
		}
		// strike one exposed face of the heaviest perched section. continue
		// pushing across the bridge depth from its exposed side
		direction: f32 = 1 if body.pose.position.z < 0 else -1;
		best_member: f32;
		for member in geometry.members
		{
			if case_member_center_payload(c, member) == .Missing
			{
				continue;
			}
			chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
			if chunk.mass <= best_member
			{
				continue;
			}
			point: physics.Vector3 = math.vector3_add(body.pose.position,
				math.quaternion_transform(math.vector3_subtract(chunk.local_pose.position, geometry.local_center), body.pose.orientation));
			if point.y < minimum_height || abs(point.z) >= reach
			{
				continue;
			}
			// a diagonal view from the center bay can reach a face screened
			// by another slab on the straight depth ray
			bias: f32 = 0.36 if ordinal%3 != 0 else 0;
			forward: physics.Vector3 = math.vector3_normalize({side*bias, 0, direction});
			origin: physics.Vector3 = math.vector3_subtract(point, math.vector3_scale(forward, reach));
			candidate: physics.Ray = physics.ray(origin, forward, 2*reach);
			visible, inspection := case_target(c, candidate);
			if inspection != .Ok && inspection != .Not_Found
			{
				return {}, 0, inspection;
			}
			if inspection == .Ok && visible.body == handle
			{
				best_mass, best_member = mass, chunk.mass;
				ray, focus = candidate, math.vector3_length(math.vector3_subtract(visible.point, origin));
			}
		}
	}
	if best_mass == 0
	{
		return {}, 0, .Not_Found;
	}
	return ray, focus, .Ok;
}
