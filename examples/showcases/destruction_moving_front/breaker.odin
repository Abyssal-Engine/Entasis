package destruction_moving_front

import "core:fmt"
import assets "entasis_examples:showcases/destruction_assets"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"

Breaker_Contact :: struct
{
	body: physics.Body_Handle,
	token: destruction.Fracture_Token,
	member: destruction.Chunk_ID,
	origin: destruction.Chunk_ID,
	child: int,
}

case_breaker_target :: proc "contextless" (user: rawptr, collidable: physics.Collidable_Reference) -> bool
{
	c: ^Case = (^Case)(user);
	body: physics.Body_Handle;
	body, _ = physics.collidable_body_handle(collidable);
	return body != c.head_body;
}

// a separating loose piece can be reported first when the sweep starts inside it
case_separating_rubble :: proc "contextless" (hit: physics.Sweep_Hit, direction: f32) -> physics.Status
{
	if hit.sweep.t1 == 0 && hit.sweep.child_b == -1 && hit.sweep.normal.x*direction > 0 &&
		physics.collidable_mobility(hit.collidable) == .Dynamic
	{
		return .Not_Found;
	}
	return .Ok;
}

case_breaker_sweep :: proc(c: ^Case, pose: physics.Rigid_Pose, direction, distance: f32) -> (physics.Sweep_Hit, physics.Status)
{
	filter: physics.Query_Filter = {include=physics.COLLIDABLE_BODIES, allow=case_breaker_target, user_context=c};
	velocity: physics.Body_Velocity = physics.velocity({direction, 0, 0});
	first, status := physics.sweep_closest(&c.world, c.tool_shape, pose, velocity, distance, filter);
	if status != .Ok || case_separating_rubble(first, direction) == .Ok
	{
		return first, status;
	}
	buffer, allocation := memory.buffer_pool_take(&c.world_pool, physics.Sweep_Hit, c.token_count);
	if allocation != .Ok
	{
		return {}, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(&c.world_pool, &buffer);
	count: int;
	count, status = physics.sweep_all(&c.world, c.tool_shape, pose, velocity, distance, buffer.memory[:c.token_count], filter);
	if status != .Ok
	{
		return {}, status;
	}
	closest: physics.Sweep_Hit;
	nearest: f32 = distance;
	status = .Not_Found;
	for hit in buffer.memory[:count]
	{
		if hit.sweep.t1 <= nearest && case_separating_rubble(hit, direction) == .Ok
		{
			closest, nearest, status = hit, hit.sweep.t1, .Ok;
		}
	}
	return closest, status;
}

case_breaker_contact :: proc(c: ^Case, sweep: physics.Sweep_Hit) -> (Breaker_Contact, physics.Status)
{
	target: physics.Body_Handle;
	target, _ = physics.collidable_body_handle(sweep.collidable);
	token: destruction.Fracture_Token;
	view: destruction.Session_Component_View;
	session_status: destruction.Session_Status;
	token, view, session_status = destruction.session_component_from_body(&c.session, target);
	if session_status != .Ok
	{
		return {}, assets.fracture_session_status(session_status);
	}
	part: int = int(sweep.sweep.child_b);
	if part == -1 && len(view.geometry.members) == 1
	{
		part = 0;
	}
	if part < 0 || part >= len(view.geometry.members)
	{
		return {}, .Invalid_Description;
	}
	member: destruction.Chunk_ID = view.geometry.members[part];
	return {body=target, token=token, member=member, origin=view.geometry.authored_chunk_ids[int(member)], child=part}, .Ok;
}

case_breaker_impact :: proc(c: ^Case, contact: Breaker_Contact, state: physics.Body_State, geometry: destruction.Session_Geometry,
	point, normal: physics.Vector3, direction: f32, backing: ^memory.Backing_Budget) -> physics.Status
{
	c.material_limited = .Missing;
	incident: physics.Vector3 = {direction, 0, 0};
	impact: assets.Fracture_Impact;
	status: physics.Status;
	impact, status = assets.fracture_impact(geometry, contact.member, state.pose, point, normal,
		incident, 0.73, 0.46, 1.01);
	if status == .Not_Found
	{
		if impact.precision == .Present
		{
			c.numerical_refusal_count += 1;
		}
		else
		{
			c.no_cut_count += 1;
		}
		stop: assets.Fracture_Stop = .Precision_Limit if impact.precision == .Present && state.local_inertia.inverse_mass == 0 else .Obstruction;
		return case_breaker_obstruct(c, contact, state.local_inertia.inverse_mass, stop);
	}
	if status != .Ok
	{
		fmt.eprintfln("FRONT_ENVELOPE_ERROR tick=%d token=%v member=%v point=%v normal=%v status=%v", c.tick, contact.token, contact.member, point, normal, status);
		return status;
	}
	before: [3]assets.Deck_Load;
	if state.local_inertia.inverse_mass == 0 && c.selected_deck == 0
	{
		before, status = case_decks(c);
		if status != .Ok
		{
			return status;
		}
	}
	status = assets.fracture_publication_reserve(&c.live, &c.world, &c.world_pool, &c.session, &c.description,
		impact.plane_count+impact.site_count, backing);
	if status != .Ok
	{
		return status;
	}
	allocation: ^memory.Memory_Status = &backing.allocation if backing != nil else nil;
	_, session_status := destruction.session_submit_member_fracture(&c.session, contact.token,
		{chunk=contact.member, planes=impact.planes[:impact.plane_count], interior_sites=impact.interior_sites[:impact.site_count],
		plane_id=c.session.sequence+1, cohesion_strength_per_area=32}, assets.MEMBER_FRACTURE_LIMITS, allocation,
		minimum_fragment_diameter=assets.FRACTURE_MINIMUM_FRAGMENT_DIAMETER);
	if session_status != .Ok
	{
		fmt.eprintfln("FRONT_SUBMISSION_ERROR tick=%d token=%v member=%v planes=%d status=%v", c.tick, contact.token, contact.member, impact.plane_count, session_status);
		return assets.fracture_session_status(session_status);
	}
	c.member_fracture_count += 1;
	status = assets.fracture_accept(&c.session, nil, backing);
	if status != .Ok
	{
		fmt.eprintfln("FRONT_COMMIT_ERROR tick=%d token=%v member=%v status=%v", c.tick, contact.token, contact.member, status);
		return status;
	}
	change: destruction.Session_Change = destruction.session_changes(&c.session)[0];
	c.material_limited = change.material_limited;
	outcome := destruction.session_change_outcome(change);
	if outcome == .Complete
	{
		c.stop = .None;
		c.obstruction, c.obstruction_member, c.fixed_obstruction = contact.token, contact.member, .Missing;
		c.operation_count += 1;
		if state.local_inertia.inverse_mass > 0
		{
			c.loose_recut_count += 1;
		}
		c.event_tick, c.event_point, c.event_normal, c.event_chips = c.tick, point, normal, len(change.fracture_chips);
		if len(change.fracture_chips) > 0
		{
			c.last_chip = change.fracture_chips[len(change.fracture_chips)-1];
		}
	}
	status = case_publish(c, change);
	if status == .Not_Found
	{
		if outcome == .Numerical_Refusal
		{
			c.numerical_refusal_count += 1;
		}
		else
		{
			c.no_cut_count += 1;
		}
		stop: assets.Fracture_Stop = .Precision_Limit if outcome == .Numerical_Refusal && state.local_inertia.inverse_mass == 0 else .Obstruction;
		return case_breaker_obstruct(c, contact, state.local_inertia.inverse_mass, stop);
	}
	if status != .Ok
	{
		fmt.eprintfln("FRONT_FRACTURE_ERROR tick=%d token=%v member=%v publication=%v cut=%v clip=%v cook=%v rejection=%v bonds=%v asset=%v case=%v",
			c.tick, contact.token, contact.member, change.publication.status, change.cut_status, change.clip_status, change.cook_status,
			change.cook_rejection, change.bond_status, change.asset_update_status, status);
		return status;
	}
	if state.local_inertia.inverse_mass == 0
	{
		for bay in 0 ..< 3
		{
			if case_bay_role(int(contact.origin), bay) == .Other
			{
				continue;
			}
			status = case_release_unsupported(c, bay, backing);
			if status != .Ok
			{
				fmt.eprintfln("FRONT_BEARING_ERROR tick=%d bay=%d status=%v", c.tick, bay, status);
				return status;
			}
		}
		if c.selected_deck == 0
		{
			after, measured := case_decks(c);
			if measured != .Ok
			{
				return measured;
			}
			for deck, bay in after
			{
				if deck.released_mass > before[bay].released_mass && (c.selected_deck == 0 || direction > 0)
				{
					c.selected_deck = bay+1;
				}
			}
		}
	}
	return .Ok;
}

case_breaker_obstruct :: proc(c: ^Case, contact: Breaker_Contact, inverse_mass: f32, stop: assets.Fracture_Stop) -> physics.Status
{
	if inverse_mass == 0
	{
		status: physics.Status = case_front_motion(c, .Paused);
		if status != .Ok
		{
			return status;
		}
		c.fixed_obstruction = .Present;
	}
	c.stop, c.obstruction, c.obstruction_member = stop, contact.token, contact.member;
	return .Ok;
}

case_bay_role :: proc "contextless" (origin, bay: int) -> assets.Bearing_Role
{
	if origin < 12 && (origin/3 == bay || origin/3 == bay+1)
	{
		return .Foot if origin%3 == 0 else .Pier;
	}
	if (origin >= 12 && origin < 33 && (origin-12)/7 == bay) ||
		(origin >= 33 && origin < 42 && (origin-33)/3 == bay) ||
		(origin >= 42 && (origin-42)/2 == bay)
	{
		return .Load;
	}
	return .Other;
}

case_release_unsupported :: proc(c: ^Case, bay: int, backing: ^memory.Backing_Budget) -> physics.Status
{
	index: int;
	for index < c.token_count
	{
		token: destruction.Fracture_Token = c.tokens[index];
		state, status := physics.body_get(&c.world, c.body_handles[index]);
		if status != .Ok
		{
			return status;
		}
		index += 1;
		if state.local_inertia.inverse_mass > 0
		{
			continue;
		}
		view, session_status := destruction.session_component_view(&c.session, token);
		if session_status != .Ok
		{
			return assets.fracture_session_status(session_status);
		}
		count, submission := case_submit_support(c, &view, token, bay, backing);
		if submission != .Ok
		{
			return submission;
		}
		if count == 0
		{
			continue;
		}
		status = assets.fracture_accept(&c.session, nil, backing);
		if status != .Ok
		{
			return status;
		}
		change: destruction.Session_Change = destruction.session_changes(&c.session)[0];
		if len(change.children) != 0
		{
			index = 0;
		}
		status = case_publish(c, change);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

case_submit_support :: proc(c: ^Case, view: ^destruction.Session_Component_View, token: destruction.Fracture_Token,
	bay: int, backing: ^memory.Backing_Budget) -> (int, physics.Status)
{
	asset: ^destruction.Asset = view.geometry.asset;
	if len(asset.bonds) == 0
	{
		return 0, .Ok;
	}
	role_buffer, role_status := memory.buffer_pool_take(&c.world_pool, assets.Bearing_Role, len(asset.chunks));
	if role_status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(&c.world_pool, &role_buffer);
	roles: []assets.Bearing_Role = role_buffer.memory[:len(asset.chunks)];
	for &role, id in roles
	{
		role = case_bay_role(int(view.geometry.authored_chunk_ids[id]), bay);
	}
	command_buffer, command_status := memory.buffer_pool_take(&c.world_pool, destruction.Session_Damage, len(asset.bonds));
	if command_status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(&c.world_pool, &command_buffer);
	commands: []destruction.Session_Damage = command_buffer.memory[:len(asset.bonds)];
	count, status := assets.fracture_bearing_damage(view, roles, 0.245, commands, &c.world_pool);
	if status != .Ok || count == 0
	{
		return count, status;
	}
	status = assets.fracture_publication_reserve(&c.live, &c.world, &c.world_pool, &c.session, &c.description,
		len(view.geometry.members), backing);
	if status != .Ok
	{
		return 0, status;
	}
	allocation: ^memory.Memory_Status = &backing.allocation if backing != nil else nil;
	_, session_status := destruction.session_submit_damage(&c.session, token, commands[:count], allocation);
	return count, assets.fracture_session_status(session_status);
}

case_publish :: proc(c: ^Case, change: destruction.Session_Change) -> physics.Status
{
	result: physics.Status = assets.fracture_publication_status(change);
	status: physics.Status = assets.fracture_apply_change(change, &c.live, 0);
	if status != .Ok
	{
		return status;
	}
	if len(change.children) > 0
	{
		c.topology_revision += 1;
	}
	for token, i in change.children
	{
		body: physics.Body_Handle = change.output.fragments[i].body;
		state: physics.Body_State;
		state, status = physics.body_get(&c.world, body);
		if status != .Ok
		{
			return status;
		}
		if state.local_inertia.inverse_mass == 0
		{
			continue;
		}
		geometry, session_status := destruction.session_geometry(&c.session, token);
		if session_status != .Ok
		{
			return assets.fracture_session_status(session_status);
		}
		for member in geometry.members
		{
			origin: destruction.Chunk_ID = geometry.authored_chunk_ids[int(member)];
			if origin >= 12 && origin < assets.QUARRY_LOAD_END
			{
				c.support_release_count += 1;
				break;
			}
		}
	}
	status = assets.fracture_session_status(destruction.session_acknowledge_changes(&c.session));
	return result if status == .Ok else status;
}
