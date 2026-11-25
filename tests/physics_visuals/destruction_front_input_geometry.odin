package physics_visuals

import "core:testing"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import moving_front "entasis_examples:showcases/destruction_moving_front"

Visual_Front_Bays :: bit_set[0..<len(assets.QUARRY_BAY_X)];

visual_input_front_bays :: proc "contextless" (origin: destruction.Chunk_ID) -> Visual_Front_Bays
{
	bays: Visual_Front_Bays;
	for bay in 0 ..< len(assets.QUARRY_BAY_X)
	{
		if moving_front.case_bay_role(int(origin), bay) != .Other
		{
			bays += {bay};
		}
	}
	return bays;
}

Visual_Front_Protection :: enum
{
	Exposed, Pier_Interior, Unreached_Bay,
}

visual_input_front_protection :: proc "contextless" (origins: [2]destruction.Chunk_ID, reached: Visual_Front_Bays) -> Visual_Front_Protection
{
	a, b := visual_input_front_bays(origins[0]), visual_input_front_bays(origins[1]);
	shared: Visual_Front_Bays = a & b;
	if shared == {}
	{
		return .Exposed;
	}
	if ((a + b) & reached) == {}
	{
		return .Unreached_Bay;
	}
	// a bay may share its near support with the head while its far pier
	// survives. bearing release can sever load boundaries and deficient foot
	// bonds. a positive joint inside a single-bay pier is outside both sets
	for bay in shared
	{
		if a == {bay} && b == {bay} && moving_front.case_bay_role(int(origins[0]), bay) == .Pier &&
			moving_front.case_bay_role(int(origins[1]), bay) == .Pier
		{
			return .Pier_Interior;
		}
	}
	return .Exposed;
}

visual_input_member_bounds :: proc "contextless" (geometry: ^destruction.Session_Geometry, member: destruction.Chunk_ID,
	body: physics.Rigid_Pose) -> physics.Bounding_Box
{
	chunk: destruction.Chunk = geometry.asset.chunks[member];
	hull: ^physics.Convex_Hull = &geometry.asset.shape_slots[chunk.shape_slot].hull;
	pose: physics.Rigid_Pose = chunk.local_pose;
	pose.position = vectors.vector3_subtract(pose.position, geometry.local_center);
	bounds: physics.Bounding_Box;
	for i in 0 ..< int(hull.point_count)
	{
		point: physics.Vector3 = physics.rigid_pose_transform(
			physics.rigid_pose_transform(physics.convex_hull_get_point(hull, i), pose), body);
		if i == 0
		{
			bounds = {min=point, max=point};
		}
		else
		{
			bounds.min, bounds.max = vectors.vector3_min(bounds.min, point), vectors.vector3_max(bounds.max, point);
		}
	}
	return bounds;
}

visual_input_front_reach :: proc "contextless" (front: ^moving_front.Case) -> (physics.Bounding_Box, Visual_Front_Bays, physics.Status)
{
	head, status := physics.body_get(&front.world, front.head_body);
	if status != .Ok
	{
		return {}, {}, status;
	}
	shape, shaped := physics.shape_bounds(&front.world, front.tool_shape, head.pose.orientation);
	if shaped != .Ok
	{
		return {}, {}, shaped;
	}
	swept: physics.Bounding_Box = {min=vectors.vector3_add(shape.min, head.pose.position),
		max=vectors.vector3_add(shape.max, head.pose.position)};
	if front.front_motion == .Paused
	{
		return swept, {}, .Ok;
	}
	travel: f32 = f32(front.front_direction)*VISUAL_INPUT_STEPS*moving_front.FRONT_SPEED*moving_front.TIMESTEP;
	swept.min.x += min(0, travel);
	swept.max.x += max(0, travel);
	reached: Visual_Front_Bays;
	// only a cut on anchored material can damage its bays' bearings. a World
	// footing stops the head before it cuts, and a loose hit affects that body
	for token, index in front.tokens[:front.token_count]
	{
		body, read := physics.body_get(&front.world, front.body_handles[index]);
		if read != .Ok
		{
			return {}, {}, read;
		}
		if body.local_inertia.inverse_mass > 0
		{
			continue;
		}
		geometry, route := destruction.session_geometry(&front.session, token);
		if route != .Ok
		{
			return {}, {}, assets.fracture_session_status(route);
		}
		for member in geometry.members
		{
			if geometry.asset.chunks[member].anchor != .World &&
				vectors.bounding_box_intersection_state(swept, visual_input_member_bounds(&geometry, member, body.pose)) == .Intersecting
			{
				reached += visual_input_front_bays(geometry.authored_chunk_ids[member]);
			}
		}
	}
	return swept, reached, .Ok;
}

visual_input_capture_untouched :: proc(t: ^testing.T, live: Visual_Input_Observation, front: ^moving_front.Case,
	untouched: ^Visual_Untouched_Pair) -> physics.Status
{
	reached: Visual_Front_Bays;
	swept: physics.Bounding_Box;
	if front != nil
	{
		status: physics.Status;
		swept, reached, status = visual_input_front_reach(front);
		if status != .Ok
		{
			return status;
		}
	}
	best_token: destruction.Fracture_Token;
	best_origins: [2]destruction.Chunk_ID;
	best_protection: Visual_Front_Protection;
	best_distance: f32;
	for token, index in live.tokens
	{
		body: physics.Body_State;
		if front != nil
		{
			status: physics.Status;
			body, status = physics.body_get(live.world, live.bodies[index]);
			if status != .Ok
			{
				return status;
			}
			if body.local_inertia.inverse_mass > 0
			{
				continue;
			}
		}
		view, read := destruction.session_component_view(live.native, token);
		if read != .Ok
		{
			return assets.fracture_session_status(read);
		}
		asset: ^destruction.Asset = view.geometry.asset;
		for bond, id in asset.bonds
		{
			a, b: int = int(bond.a), int(bond.b);
			if view.component_by_chunk[a] != view.component || view.component_by_chunk[b] != view.component || view.bond_health[id] <= 0
			{
				continue;
			}
			anchors: int = int(asset.chunks[a].anchor == .World) + int(asset.chunks[b].anchor == .World);
			if front == nil && anchors != 2
			{
				continue;
			}
			origins: [2]destruction.Chunk_ID = {view.geometry.authored_chunk_ids[a], view.geometry.authored_chunk_ids[b]};
			if origins[0] == origins[1]
			{
				continue;
			}
			distance: f32;
			protection: Visual_Front_Protection;
			if front != nil
			{
				protection = visual_input_front_protection(origins, reached);
				if protection == .Exposed || protection < best_protection
				{
					continue;
				}
				// keep both complete members beyond the swept head, including its
				// carriage, and prefer the most distant surviving anchored pair
				pair_bounds: physics.Bounding_Box = vectors.bounding_box_merge(
					visual_input_member_bounds(&view.geometry, bond.a, body.pose), visual_input_member_bounds(&view.geometry, bond.b, body.pose));
				distance = max(pair_bounds.min.x-swept.max.x, swept.min.x-pair_bounds.max.x);
				if distance <= 0 || (protection == best_protection && distance <= best_distance)
				{
					continue;
				}
			}
			matches: int;
			for member in view.geometry.members
			{
				origin: destruction.Chunk_ID = view.geometry.authored_chunk_ids[int(member)];
				if origin == origins[0] || origin == origins[1]
				{
					matches += 1;
				}
			}
			if matches == 2
			{
				if front == nil
				{
					return visual_untouched_pair_capture(t, live.native, token, origins, untouched);
				}
				best_token, best_origins, best_protection, best_distance = token, origins, protection, distance;
			}
		}
	}
	return visual_untouched_pair_capture(t, live.native, best_token, best_origins, untouched) if best_distance > 0 else .Not_Found;
}
