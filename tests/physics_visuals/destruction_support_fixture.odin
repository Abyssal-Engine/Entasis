package physics_visuals

import destruction "entasis:destruction"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"

visual_release_showcase_parapet :: proc(session: ^destruction.Session, parent: destruction.Fracture_Token,
	origin: destruction.Chunk_ID) -> (destruction.Session_Change, physics.Status)
{
	view, route := destruction.session_component_view(session, parent);
	if route != .Ok
	{
		return {}, assets.fracture_session_status(route);
	}
	for member in view.geometry.members
	{
		if view.geometry.authored_chunk_ids[member] != origin
		{
			continue;
		}
		neighbors := destruction.asset_neighbors(view.geometry.asset, member);
		damage := make([]destruction.Session_Damage, len(neighbors));
		defer delete(damage);
		count: int;
		for edge in neighbors
		{
			if view.component_by_chunk[edge.neighbor] == view.component && view.bond_health[edge.bond] > 0
			{
				bond := view.geometry.asset.bonds[edge.bond];
				damage[count] = {bond=edge.bond, amount=bond.strength};
				count += 1;
			}
		}
		_, queued := destruction.session_submit_damage(session, parent, damage[:count]);
		if queued != .Ok
		{
			return {}, assets.fracture_session_status(queued);
		}
		status := assets.fracture_accept(session, nil, nil);
		return destruction.session_changes(session)[0] if status == .Ok else {}, status;
	}
	return {}, .Not_Found;
}

visual_lower_showcase_parapet :: proc(world: ^physics.World, session: ^destruction.Session, change: destruction.Session_Change,
	origin: destruction.Chunk_ID) -> (f32, physics.Status)
{
	for child, index in change.children
	{
		geometry, route := destruction.session_geometry(session, child);
		if route != .Ok
		{
			return 0, assets.fracture_session_status(route);
		}
		if len(geometry.members) != 1 || geometry.authored_chunk_ids[geometry.members[0]] != origin
		{
			continue;
		}
		body := change.output.fragments[index].body;
		state, status := physics.body_get(world, body);
		if status != .Ok || state.local_inertia.inverse_mass == 0
		{
			return 0, .Invalid_Description;
		}
		lower := state.pose;
		lower.position.y -= 1.1;
		return state.pose.position.y-lower.position.y, physics.body_set_pose(world, body, lower);
	}
	return 0, .Not_Found;
}
