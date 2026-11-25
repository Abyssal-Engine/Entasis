package destruction_blast_cover

import "core:fmt"
import core_math "core:math"
import "core:slice"
import cooking "entasis:cooking"
import assets "entasis_examples:showcases/destruction_assets"
import math "entasis:math"
import collections "entasis:collections"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"

BLAST_RADIUS :: f32(10);
BLAST_NEAR_FIELD :: f32(5.5);
BLAST_MINIMUM_STONE_PRESSURE :: f32(0.28);

Blast_Sample :: struct
{
	mass, exposure, distance: f32,
	impulse, point, normal: physics.Vector3,
}

Blast_Target :: struct
{
	source: int,
	member: destruction.Chunk_ID,
	sample: Blast_Sample,
}

Blast_Recipient :: struct
{
	sample: destruction.Chunk_ID,
	candidate: int,
}

Blast_Source :: struct
{
	samples: memory.Buffer(Blast_Sample),
	recipients, next: memory.Buffer(Blast_Recipient),
	count: int,
}

Blast_Snapshot :: struct
{
	sources: [SOURCE_COUNT]Blast_Source,
	targets: memory.Buffer(Blast_Target),
	target_count: int,
	exposure: [SOURCE_COUNT]f32,
}

case_place_charge :: proc(c: ^Case, position: physics.Vector3, strength: f32) -> physics.Status
{
	if c.stop != .Precision_Limit
	{
		c.stop = .None;
	}
	if !(position.x >= -7 && position.x <= 7 && position.y >= 0.5 && position.y <= 3 &&
		position.z >= -5 && position.z <= 1 && strength >= 8 && strength <= 32)
	{
		return .Invalid_Argument;
	}
	c.stop = .None;
	c.charge, c.strength = position, strength;
	return .Ok;
}

case_place_charge_ray :: proc(c: ^Case, ray: physics.Ray) -> physics.Status
{
	if c.stop != .Precision_Limit
	{
		c.stop = .None;
	}
	if ray.direction.y == 0
	{
		return .Not_Found;
	}
	distance: f32 = -ray.origin.y/ray.direction.y;
	if distance < 0 || distance > ray.maximum_t
	{
		return .Not_Found;
	}
	position: physics.Vector3 = {ray.origin.x+ray.direction.x*distance, 0.98, ray.origin.z+ray.direction.z*distance};
	return case_place_charge(c, position, c.strength);
}

case_detonate :: proc(c: ^Case, admitted: ^collections.Presence_Status = nil,
	backing: ^memory.Backing_Budget = nil) -> physics.Status
{
	if c.stopped_status != .Ok
	{
		return c.stopped_status;
	}
	if c.state != .Ready
	{
		return .Invalid_Argument;
	}
	snapshot: Blast_Snapshot;
	defer case_blast_release_snapshot(c, &snapshot);
	status: physics.Status = case_blast_snapshot(c, &snapshot);
	if status != .Ok
	{
		return status;
	}
	if snapshot.target_count > 0 && memory.buffer_pool_resize_to_at_least(&c.world_pool, &c.contacts,
		max(snapshot.target_count, c.contact_count), c.contact_count) != .Ok
	{
		return .Capacity_Missing;
	}
	c.contact_count = 0;
	c.stop = .None;
	refused: collections.Presence_Status;
	committed: collections.Presence_Status;
	affected: [SOURCE_COUNT]collections.Presence_Status;
	defer if committed == .Present && admitted != nil
	{
		admitted^ = .Present;
	}
	for target, ordinal in snapshot.targets.memory[:snapshot.target_count]
	{
		if target.member == destruction.CHUNK_ID_NONE
		{
			continue;
		}
		result: cooking.Cut_Outcome;
		result, status = case_blast_fracture(c, &snapshot, ordinal, &committed, backing);
		if result == .Complete
		{
			affected[target.source] = .Present;
			c.contacts.memory[c.contact_count] = {target.sample.point, target.sample.normal};
			c.contact_count += 1;
			c.event_tick, c.event_point, c.event_strength = c.tick, c.charge, c.strength;
			c.successful_member_count += 1;
		}
		if status == .Not_Found
		{
			if result == .Numerical_Refusal
			{
				refused = .Present;
				c.numerical_refusal_count += 1;
			}
			else
			{
				c.no_cut_count += 1;
			}
			continue;
		}
		if status != .Ok
		{
			fmt.eprintfln("BLAST_TARGET_ERROR tick=%d source=%d member=%v outcome=%v status=%v", c.tick, target.source, target.member, result, status);
			return status;
		}
	}
	for source in 0 ..< SOURCE_COUNT
	{
		if affected[source] == .Missing
		{
			continue;
		}
		status = case_blast_support(c, &snapshot, source, &committed, backing);
		if status != .Ok
		{
			fmt.eprintfln("BLAST_SUPPORT_ERROR tick=%d source=%d status=%v", c.tick, source, status);
			return status;
		}
	}
	status = case_blast_apply_impulses(c, &snapshot, &committed);
	if status == .Ok
	{
		c.last_exposure = snapshot.exposure;
		c.operation_count += 1;
		c.event_tick, c.event_point, c.event_strength = c.tick, c.charge, c.strength;
		if refused == .Present
		{
			c.stop = .Mixed_Precision if committed == .Present else .Precision_Limit;
		}
	}
	return status;
}

case_blast_release_snapshot :: proc(c: ^Case, snapshot: ^Blast_Snapshot)
{
	if snapshot.targets.memory != nil
	{
		_ = memory.buffer_pool_return(&c.world_pool, &snapshot.targets);
	}
	for &source in snapshot.sources
	{
		if source.samples.memory != nil
		{
			_ = memory.buffer_pool_return(&c.world_pool, &source.samples);
		}
		if source.recipients.memory != nil
		{
			_ = memory.buffer_pool_return(&c.world_pool, &source.recipients);
		}
		if source.next.memory != nil
		{
			_ = memory.buffer_pool_return(&c.world_pool, &source.next);
		}
	}
}

case_blast_snapshot :: proc(c: ^Case, snapshot: ^Blast_Snapshot) -> physics.Status
{
	c.same_body_occlusions = 0;
	capacity: int;
	for token, index in c.tokens[:c.token_count]
	{
		source: ^Blast_Source = &snapshot.sources[c.token_sources[index]];
		if source.count != 0
		{
			continue;
		}
		geometry, status := destruction.session_geometry(&c.session, token);
		if status != .Ok
		{
			return assets.fracture_session_status(status);
		}
		source.count = len(geometry.asset.chunks);
		if source.count > max(int)-capacity
		{
			return .Capacity_Missing;
		}
		capacity += source.count;
		if memory.buffer_pool_resize_to_at_least(&c.world_pool, &source.samples, source.count, 0) != .Ok ||
			memory.buffer_pool_resize_to_at_least(&c.world_pool, &source.recipients, source.count, 0) != .Ok
		{
			return .Capacity_Missing;
		}
		for row in 0 ..< source.count
		{
			source.samples.memory[row] = {};
			source.recipients.memory[row] = {destruction.Chunk_ID(row), -1};
		}
	}
	if capacity == 0
	{
		return .Ok;
	}
	if memory.buffer_pool_resize_to_at_least(&c.world_pool, &snapshot.targets, capacity, 0) != .Ok
	{
		return .Capacity_Missing;
	}
	exposure_mass: [SOURCE_COUNT]f32;
	for token, index in c.tokens[:c.token_count]
	{
		source: int = c.token_sources[index];
		body, status := physics.body_get(&c.world, c.body_handles[index]);
		if status != .Ok
		{
			return status;
		}
		geometry, session_status := destruction.session_geometry(&c.session, token);
		if session_status != .Ok
		{
			return assets.fracture_session_status(session_status);
		}
		for member, part in geometry.members
		{
			id: int = int(member);
			chunk: destruction.Chunk = geometry.asset.chunks[id];
			sample: Blast_Sample;
			sample, status = case_blast_sample(c, geometry.local_center, chunk, c.body_handles[index], body, i32(part));
			if status != .Ok
			{
				return status;
			}
			snapshot.sources[source].samples.memory[id] = sample;
			if chunk.anchor == .Free
			{
				snapshot.exposure[source] += sample.exposure*sample.mass;
				exposure_mass[source] += sample.mass;
			}
			if sample.exposure > 0 && chunk.anchor == .Free
			{
				snapshot.targets.memory[snapshot.target_count] = {source, member, sample};
				snapshot.target_count += 1;
			}
		}
	}
	targets: []Blast_Target = snapshot.targets.memory[:snapshot.target_count];
	slice.sort_by_cmp(targets, proc(a, b: Blast_Target) -> slice.Ordering
	{
		if a.sample.distance != b.sample.distance
		{
			return .Less if a.sample.distance < b.sample.distance else .Greater;
		}
		if a.source != b.source
		{
			return .Less if a.source < b.source else .Greater;
		}
		return .Equal if a.member == b.member else (.Less if a.member < b.member else .Greater);
	});
	for target, ordinal in targets
	{
		snapshot.sources[target.source].recipients.memory[int(target.member)].candidate = ordinal;
	}
	for mass, source in exposure_mass
	{
		if mass > 0
		{
			snapshot.exposure[source] /= mass;
		}
	}
	return .Ok;
}

case_blast_sample :: proc(c: ^Case, body_center: physics.Vector3, chunk: destruction.Chunk,
	handle: physics.Body_Handle, body: physics.Body_State, part: i32) -> (Blast_Sample, physics.Status)
{
	sample: Blast_Sample = {mass=chunk.mass, distance=BLAST_RADIUS};
	position: physics.Vector3 = physics.rigid_pose_transform(math.vector3_subtract(chunk.local_pose.position, body_center), body.pose);
	delta: physics.Vector3 = math.vector3_subtract(position, c.charge);
	distance: f32 = core_math.sqrt(math.vector3_dot(delta, delta));
	if distance <= 0 || distance >= BLAST_RADIUS
	{
		return sample, .Ok;
	}
	direction: physics.Vector3 = math.vector3_scale(delta, 1/distance);
	hit: physics.Ray_Hit;
	status: physics.Status;
	hit, status = physics.ray_cast_closest(&c.world, physics.ray(c.charge, direction, distance));
	if status == .Not_Found
	{
		return sample, .Ok;
	}
	if status != .Ok
	{
		return {}, status;
	}
	sample.distance = distance;
	closest: physics.Body_Handle;
	closest, status = physics.collidable_body_handle(hit.collidable);
	if status != .Ok || closest != handle
	{
		return sample, .Ok;
	}
	if hit.child_index != part && !(hit.child_index == -1 && part == 0)
	{
		c.same_body_occlusions += 1;
		return sample, .Ok;
	}
	sample.distance, sample.exposure = hit.t, 1;
	sample.point, sample.normal = hit.location, hit.normal;
	sample.impulse = math.vector3_scale(direction, chunk.mass*c.strength*(1-distance/BLAST_RADIUS));
	return sample, .Ok;
}

case_blast_fracture :: proc(c: ^Case, snapshot: ^Blast_Snapshot, ordinal: int,
	admitted: ^collections.Presence_Status, backing: ^memory.Backing_Budget) -> (cooking.Cut_Outcome, physics.Status)
{
	target: Blast_Target = snapshot.targets.memory[ordinal];
	snapshot.sources[target.source].recipients.memory[int(target.member)].candidate = -1;
	view: destruction.Session_Component_View;
	session_status: destruction.Session_Status;
	index: int;
	for index < c.token_count
	{
		if c.token_sources[index] == target.source
		{
			view, session_status = destruction.session_component_view(&c.session, c.tokens[index]);
			if session_status != .Ok
			{
				return .Failed, assets.fracture_session_status(session_status);
			}
			if view.component_by_chunk[int(target.member)] == view.component
			{
				break;
			}
		}
		index += 1;
	}
	if index == c.token_count
	{
		return .Failed, .Invalid_Description;
	}
	token: destruction.Fracture_Token = c.tokens[index];
	state, status := physics.body_get(&c.world, view.body);
	if status != .Ok
	{
		return .Failed, status;
	}
	part: Blast_Sample = target.sample;
	energy: f32 = (c.strength/20) * (1 - 0.45*part.distance/BLAST_RADIUS);
	falloff: f32 = BLAST_NEAR_FIELD/max(BLAST_NEAR_FIELD, part.distance);
	energy *= falloff*falloff;
	if state.local_inertia.inverse_mass > 0
	{
		// free spalls move under a weaker blast. smaller free pieces
		// intercept less of the shock than load-bearing masonry
		energy *= core_math.sqrt(min(1, part.mass/1.2));
	}
	if energy < BLAST_MINIMUM_STONE_PRESSURE
	{
		return .No_Cut, .Not_Found;
	}
	incident: physics.Vector3 = math.vector3_normalize(math.vector3_subtract(part.point, c.charge));
	impact: assets.Fracture_Impact;
	impact, status = assets.fracture_impact(view.geometry, target.member, state.pose,
		part.point, part.normal, incident, 0.78*energy, 0.67*energy, 0.96*energy);
	if status != .Ok
	{
		if impact.precision == .Present
		{
			return .Numerical_Refusal, status;
		}
		if status != .Not_Found
		{
			fmt.eprintfln("BLAST_ENVELOPE_ERROR tick=%d token=%v member=%v status=%v", c.tick, token, target.member, status);
		}
		return .No_Cut if status == .Not_Found else .Failed, status;
	}
	leaves: int = impact.plane_count + impact.site_count;
	source: ^Blast_Source = &snapshot.sources[target.source];
	if source.count > max(int)-leaves ||
		memory.buffer_pool_resize_to_at_least(&c.world_pool, &source.next, source.count+leaves, 0) != .Ok
	{
		return .Failed, .Capacity_Missing;
	}
	status = assets.fracture_publication_reserve(&c.live, &c.world, &c.world_pool, &c.session, &c.description, leaves, backing);
	if status != .Ok
	{
		return .Failed, status;
	}
	allocation: ^memory.Memory_Status = &backing.allocation if backing != nil else nil;
	_, session_status = destruction.session_submit_member_fracture(&c.session, token,
		{chunk=target.member, planes=impact.planes[:impact.plane_count], interior_sites=impact.interior_sites[:impact.site_count],
		plane_id=c.session.sequence+1, cohesion_strength_per_area=28}, assets.MEMBER_FRACTURE_LIMITS, allocation,
		minimum_fragment_diameter=assets.FRACTURE_MINIMUM_FRAGMENT_DIAMETER);
	if session_status != .Ok
	{
		fmt.eprintfln("BLAST_SUBMISSION_ERROR tick=%d token=%v member=%v planes=%d status=%v",
			c.tick, token, target.member, impact.plane_count, session_status);
		return .Failed, assets.fracture_session_status(session_status);
	}
	c.member_fracture_count += 1;
	status = assets.fracture_accept(&c.session, admitted, backing);
	if status != .Ok
	{
		fmt.eprintfln("BLAST_COMMIT_ERROR tick=%d token=%v member=%v status=%v", c.tick, token, target.member, status);
		return .Failed, status;
	}
	change: destruction.Session_Change = destruction.session_changes(&c.session)[0];
	if change.material_limited == .Present
	{
		c.stop = .Material_Limit;
	}
	if destruction.session_change_outcome(change) == .Failed
	{
		fmt.eprintfln("BLAST_FRACTURE_ERROR tick=%d token=%v member=%v publication=%v cut=%v clip=%v cook=%v rejection=%v bonds=%v asset=%v",
			c.tick, token, target.member, change.publication.status, change.cut_status, change.clip_status, change.cook_status,
			change.cook_rejection, change.bond_status, change.asset_update_status);
	}
	outcome: cooking.Cut_Outcome = destruction.session_change_outcome(change);
	if outcome == .Complete && state.local_inertia.inverse_mass > 0
	{
		c.loose_recut_count += 1;
	}
	return outcome, case_publish(c, snapshot, target.source, change);
}

case_blast_support :: proc(c: ^Case, snapshot: ^Blast_Snapshot, source: int,
	admitted: ^collections.Presence_Status, backing: ^memory.Backing_Budget) -> physics.Status
{
	index: int;
	for index < c.token_count
	{
		binding: int = index;
		index += 1;
		if c.token_sources[binding] != source
		{
			continue;
		}
		state, status := physics.body_get(&c.world, c.body_handles[binding]);
		if status != .Ok
		{
			return status;
		}
		if state.local_inertia.inverse_mass > 0
		{
			continue;
		}
		token: destruction.Fracture_Token = c.tokens[binding];
		view, session_status := destruction.session_component_view(&c.session, token);
		if session_status != .Ok
		{
			return assets.fracture_session_status(session_status);
		}
		count, submission := case_blast_submit_support(c, token, &view, source, backing);
		if submission != .Ok
		{
			return submission;
		}
		if count == 0
		{
			continue;
		}
		status = assets.fracture_accept(&c.session, admitted, backing);
		if status != .Ok
		{
			return status;
		}
		change: destruction.Session_Change = destruction.session_changes(&c.session)[0];
		if len(change.children) > 0
		{
			c.support_release_count += len(change.children)-1;
			index = 0;
		}
		status = case_publish(c, snapshot, source, change);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

case_blast_submit_support :: proc(c: ^Case, token: destruction.Fracture_Token, view: ^destruction.Session_Component_View,
	source: int, backing: ^memory.Backing_Budget) -> (int, physics.Status)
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
		origin: int = int(view.geometry.authored_chunk_ids[id]);
		if source == 0
		{
			role = .Foot if origin < 3 else (.Pier if origin < 6 else .Load);
		}
		else if origin >= 13
		{
			role = .Deck;
		}
		else
		{
			role = .Load if origin >= 6 else (.Foot if origin%3 == 0 else .Pier);
		}
	}
	command_buffer, command_status := memory.buffer_pool_take(&c.world_pool, destruction.Session_Damage, len(asset.bonds));
	if command_status != .Ok
	{
		return 0, .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(&c.world_pool, &command_buffer);
	commands: []destruction.Session_Damage = command_buffer.memory[:len(asset.bonds)];
	// intact footings provide 0.391 m² at the screen and 0.7568 m² at each pier
	// the first blast leaves 0.375/0.380 m² at the two struck screen columns
	// and 0.738 m² at the exposed pier. the sheltered pier keeps its full bearing
	minimum: f32 = 0.385 if source == 0 else 0.75;
	count, status := assets.fracture_bearing_damage(view, roles, minimum, commands, &c.world_pool);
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

case_blast_apply_impulses :: proc(c: ^Case, snapshot: ^Blast_Snapshot, admitted: ^collections.Presence_Status) -> physics.Status
{
	c.last_speed, c.last_impulse = {}, {};
	for handle, index in c.body_handles[:c.token_count]
	{
		state: physics.Body_State;
		status: physics.Status;
		state, status = physics.body_get(&c.world, handle);
		if status != .Ok
		{
			return status;
		}
		if state.local_inertia.inverse_mass <= 0
		{
			continue;
		}
		geometry: destruction.Session_Geometry;
		session_status: destruction.Session_Status;
		geometry, session_status = destruction.session_geometry(&c.session, c.tokens[index]);
		if session_status != .Ok
		{
			return assets.fracture_session_status(session_status);
		}
		source: int = c.token_sources[index];
		impulse: physics.Vector3;
		for member in geometry.members
		{
			id: int = int(member);
			routing: ^Blast_Source = &snapshot.sources[source];
			original: destruction.Chunk_ID = routing.recipients.memory[id].sample;
			sample: Blast_Sample = routing.samples.memory[int(original)];
			if sample.exposure > 0
			{
				impulse = math.vector3_add(impulse, math.vector3_scale(sample.impulse, geometry.asset.chunks[id].mass/sample.mass));
			}
		}
		if impulse == (physics.Vector3{})
		{
			continue;
		}
		status = physics.body_awaken(&c.world, handle);
		if status == .Ok
		{
			status = physics.body_apply_linear_impulse(&c.world, handle, impulse);
		}
		if status != .Ok
		{
			return status;
		}
		if admitted != nil
		{
			admitted^ = .Present;
		}
		c.impulse_count[source] += 1;
		c.last_impulse[source] = math.vector3_add(c.last_impulse[source], impulse);
		speed: f32 = core_math.sqrt(math.vector3_dot(impulse, impulse))*state.local_inertia.inverse_mass;
		c.last_speed[source] = max(c.last_speed[source], speed);
	}
	return .Ok;
}

case_publish :: proc(c: ^Case, snapshot: ^Blast_Snapshot, source: int, change: destruction.Session_Change) -> physics.Status
{
	if change.asset_revision != nil
	{
		routing: ^Blast_Source = &snapshot.sources[source];
		for recipient in routing.recipients.memory[:routing.count]
		{
			if recipient.candidate >= 0
			{
				snapshot.targets.memory[recipient.candidate].member = destruction.CHUNK_ID_NONE;
			}
		}
		for parent, member in change.asset_revision.chunk_parents
		{
			row: Blast_Recipient = routing.recipients.memory[int(parent)];
			routing.next.memory[member] = row;
			if row.candidate >= 0
			{
				target: ^Blast_Target = &snapshot.targets.memory[row.candidate];
				if target.member != destruction.CHUNK_ID_NONE
				{
					return .Invalid_Description;
				}
				target.member = destruction.Chunk_ID(member);
			}
		}
		swap: memory.Buffer(Blast_Recipient) = routing.recipients;
		routing.recipients, routing.next = routing.next, swap;
		routing.count = len(change.asset_revision.chunk_parents);
	}
	result: physics.Status = assets.fracture_publication_status(change);
	status: physics.Status = assets.fracture_apply_change(change, &c.live, source);
	if status != .Ok
	{
		return status;
	}
	if len(change.children) > 0
	{
		c.topology_revision += 1;
	}
	status = assets.fracture_session_status(destruction.session_acknowledge_changes(&c.session));
	return result if status == .Ok else status;
}
