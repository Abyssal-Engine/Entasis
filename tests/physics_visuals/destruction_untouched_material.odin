package physics_visuals

import "core:fmt"
import "core:slice"
import "core:testing"
import destruction "entasis:destruction"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"

Visual_Untouched_Member :: struct
{
	origin: destruction.Chunk_ID,
	pose: physics.Rigid_Pose,
	mass: f32,
	points: []physics.Vector3,
	faces: []destruction.Session_Face_Kind,
	starts, indices: []i32,
}

Visual_Untouched_Pair :: struct
{
	members: [2]Visual_Untouched_Member,
	health: f32,
	application: u64,
}

visual_untouched_pair_release :: proc(pair: ^Visual_Untouched_Pair)
{
	for member in pair.members
	{
		delete(member.points);
		delete(member.faces);
		delete(member.starts);
		delete(member.indices);
	}
}

visual_untouched_pair_capture :: proc(t: ^testing.T, session: ^destruction.Session, token: destruction.Fracture_Token,
	origins: [2]destruction.Chunk_ID, pair: ^Visual_Untouched_Pair, damage_fraction: f32 = 0) -> physics.Status
{
	view, read := destruction.session_component_view(session, token);
	if !testing.expect_value(t, read, destruction.Session_Status.Ok)
	{
		return .Invalid_Description;
	}
	pair.application = view.geometry.application;
	ids: [2]destruction.Chunk_ID;
	for origin, index in origins
	{
		ids[index] = destruction.CHUNK_ID_NONE;
		for member in view.geometry.members
		{
			if view.geometry.authored_chunk_ids[int(member)] == origin
			{
				ids[index] = member;
				break;
			}
		}
		if !testing.expect(t, ids[index] != destruction.CHUNK_ID_NONE)
		{
			return .Invalid_Description;
		}
	}
	internal: int = -1;
	for edge in destruction.asset_neighbors(view.geometry.asset, ids[0])
	{
		if edge.neighbor == ids[1] && view.bond_health[int(edge.bond)] > 0
		{
			internal = int(edge.bond);
			break;
		}
	}
	if !testing.expectf(t, internal >= 0, "untouched authored pair=%v must have a positive internal bond", origins)
	{
		return .Invalid_Description;
	}
	if damage_fraction > 0
	{
		authored_strength: f32 = view.geometry.asset.bonds[internal].strength;
		damage: [1]destruction.Session_Damage = {{bond=destruction.Bond_ID(internal), amount=authored_strength*damage_fraction}};
		_, queued := destruction.session_submit_damage(session, token, damage[:]);
		if !testing.expect_value(t, queued, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, assets.fracture_accept(session, nil, nil), physics.Status.Ok)
		{
			return .Invalid_Description;
		}
		changes: []destruction.Session_Change = destruction.session_changes(session);
		if !testing.expect(t, len(changes) == 1 && len(changes[0].children) == 0) ||
			!testing.expect_value(t, destruction.session_acknowledge_changes(session), destruction.Session_Status.Ok)
		{
			return .Invalid_Description;
		}
		view, read = destruction.session_component_view(session, token);
		if !testing.expect_value(t, read, destruction.Session_Status.Ok) ||
			!testing.expectf(t, 0 < view.bond_health[internal] && view.bond_health[internal] < authored_strength,
				"untouched residual bond health=%g authored=%g", view.bond_health[internal], authored_strength)
		{
			return .Invalid_Description;
		}
	}
	pair.health = view.bond_health[internal];
	for member, index in ids
	{
		chunk: destruction.Chunk = view.geometry.asset.chunks[int(member)];
		hull: ^physics.Convex_Hull = &view.geometry.asset.shape_slots[int(chunk.shape_slot)].hull;
		faces, routed := destruction.session_chunk_faces(session, token, member);
		if !testing.expect_value(t, routed, destruction.Session_Status.Ok)
		{
			return .Invalid_Description;
		}
		saved: ^Visual_Untouched_Member = &pair.members[index];
		saved.origin, saved.pose, saved.mass = origins[index], chunk.local_pose, chunk.mass;
		saved.points = make([]physics.Vector3, int(hull.point_count));
		for &point, point_index in saved.points
		{
			point = physics.convex_hull_get_point(hull, point_index);
		}
		saved.faces = slice.clone(faces);
		saved.starts = slice.clone(hull.face_start_indices.memory[:int(hull.face_start_indices.length)]);
		saved.indices = slice.clone(hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)]);
	}
	return .Ok;
}

visual_untouched_pair_match :: proc(t: ^testing.T, session: ^destruction.Session, tokens: []destruction.Fracture_Token,
	pair: ^Visual_Untouched_Pair, anchored_world: ^physics.World = nil) -> physics.Status
{
	for token in tokens
	{
		view, read := destruction.session_component_view(session, token);
		if !testing.expect_value(t, read, destruction.Session_Status.Ok)
		{
			return .Invalid_Description;
		}
		if view.geometry.application != pair.application
		{
			continue;
		}
		ids: [2]destruction.Chunk_ID = {destruction.CHUNK_ID_NONE, destruction.CHUNK_ID_NONE};
		for current in view.geometry.members
		{
			chunk: destruction.Chunk = view.geometry.asset.chunks[int(current)];
			for saved, index in pair.members
			{
				if view.geometry.authored_chunk_ids[int(current)] != saved.origin || chunk.mass != saved.mass || chunk.local_pose != saved.pose
				{
					continue;
				}
				ids[index] = current;
			}
		}
		if ids[0] == destruction.CHUNK_ID_NONE || ids[1] == destruction.CHUNK_ID_NONE
		{
			continue;
		}
		for saved, index in pair.members
		{
			chunk: destruction.Chunk = view.geometry.asset.chunks[int(ids[index])];
			hull: ^physics.Convex_Hull = &view.geometry.asset.shape_slots[int(chunk.shape_slot)].hull;
			faces, routed := destruction.session_chunk_faces(session, token, ids[index]);
			if !testing.expect_value(t, routed, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, len(saved.points), int(hull.point_count)) ||
				!testing.expect(t, slice.equal(saved.faces, faces)) ||
				!testing.expect(t, slice.equal(saved.starts, hull.face_start_indices.memory[:int(hull.face_start_indices.length)])) ||
				!testing.expect(t, slice.equal(saved.indices, hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)]))
			{
				return .Invalid_Description;
			}
			for point, point_index in saved.points
			{
				if !testing.expect_value(t, physics.convex_hull_get_point(hull, point_index), point)
				{
					return .Invalid_Description;
				}
			}
		}
		for edge in destruction.asset_neighbors(view.geometry.asset, ids[0])
		{
			if edge.neighbor == ids[1]
			{
				if anchored_world != nil
				{
					body, status := physics.body_get(anchored_world, view.body);
					if !testing.expectf(t, status == .Ok && body.local_inertia.inverse_mass == 0,
						"Front protected pair=%v/%v body=%v read=%v inverse_mass=%g",
						pair.members[0].origin, pair.members[1].origin, view.body, status, body.local_inertia.inverse_mass)
					{
						return .Invalid_Description;
					}
				}
				return .Ok if testing.expect_value(t, view.bond_health[int(edge.bond)], pair.health) else .Invalid_Description;
			}
		}
	}
	fmt.eprintfln("untouched authored pair %v/%v lost its internal bond", pair.members[0].origin, pair.members[1].origin);
	testing.fail(t);
	return .Invalid_Description;
}
