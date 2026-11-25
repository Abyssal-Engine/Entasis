package destruction_connectivity

import core_math "core:math"
import collections "entasis:collections"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"

PROJECTILE_USER :: u64(1)<<63;
PROJECTILE_COUNT :: 8;
PROJECTILE_RADIUS :: f32(0.28);
PROJECTILE_MASS :: f32(74);
PROJECTILE_MUZZLE_OFFSET :: f32(1.35);
PROJECTILE_SPEED :: f32(42);
PROJECTILE_LIFETIME :: 150;
PROJECTILE_BREAK_IMPULSE :: f32(180);
PROJECTILE_REACTION_NORMAL_ALIGNMENT :: f32(0.98);
PROJECTILE_REACTION_IMPULSE_FLOOR :: f32(0.1);

Shot_State :: enum u8
{
	Idle, Flight, Spent,
}

Projectile :: struct
{
	body: physics.Body_Handle,
	state: Shot_State,
	tick: u64,
	launch: int,
	motion_index: int,
}

Shot_Contact :: struct
{
	other: physics.Collidable_Reference,
	point, normal, approach: physics.Vector3,
	impulse, closing: f32,
}

Shot_Reaction :: struct
{
	point, impulse: physics.Vector3,
}

case_projectile_event :: proc(event: ^physics.Contact_Event) -> (int, physics.Collidable_Reference)
{
	if PROJECTILE_USER <= event.user_a && event.user_a < PROJECTILE_USER+PROJECTILE_COUNT
	{
		return int(event.user_a-PROJECTILE_USER), event.b;
	}
	if PROJECTILE_USER <= event.user_b && event.user_b < PROJECTILE_USER+PROJECTILE_COUNT
	{
		return int(event.user_b-PROJECTILE_USER), event.a;
	}
	return -1, {};
}

case_create_projectiles :: proc(c: ^Case) -> physics.Status
{
	status: physics.Status;
	c.projectile_shape, status = physics.shape_add(&c.world, physics.sphere(PROJECTILE_RADIUS));
	if status != .Ok
	{
		return status;
	}
	c.projectile_inertia, status = physics.shape_registered_inertia(&c.world, c.projectile_shape, PROJECTILE_MASS);
	if status != .Ok
	{
		return status;
	}
	for &projectile in c.projectiles
	{
		projectile.body, status = physics.body_add(&c.world, physics.body_shapeless({}, physics.pose()));
		if status != .Ok
		{
			return status;
		}
		status = physics.collision_property_set_body(&c.properties, projectile.body,
			{layer=1, mask=physics.layer_mask(0), material_id=0});
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

case_masonry_query_allow :: proc "contextless" (user_context: rawptr, collidable: physics.Collidable_Reference) -> bool
{
	owner: ^Case = (^Case)(user_context);
	body: physics.Body_Handle;
	status: physics.Status;
	body, status = physics.collidable_body_handle(collidable);
	slot: int = -1;
	if status == .Ok
	{
		for &projectile, index in owner.projectiles
		{
			if projectile.body == body
			{
				slot = index;
				break;
			}
		}
	}
	return slot < 0;
}

case_masonry_query_filter :: proc(c: ^Case) -> physics.Query_Filter
{
	return {allow=case_masonry_query_allow, user_context=c};
}

case_masonry_ray :: proc(c: ^Case, ray: physics.Ray) -> (physics.Ray_Hit, physics.Status)
{
	return physics.ray_cast_closest(&c.world, ray, case_masonry_query_filter(c));
}

case_projectile_release_contacts :: proc(c: ^Case, body: physics.Body_Handle,
	changed: ^collections.Presence_Status = nil) -> physics.Status
{
	count, status := physics.body_constraint_count(&c.world, body);
	if status != .Ok || count == 0
	{
		return status;
	}
	contacts, allocation := memory.buffer_pool_take(&c.world_pool, physics.Constraint_Handle, count);
	if allocation != .Ok
	{
		return .Capacity_Missing;
	}
	defer _ = memory.buffer_pool_return(&c.world_pool, &contacts);
	written: int;
	written, _, status = physics.body_constraints(&c.world, body, contacts.memory[:count]);
	if status != .Ok
	{
		return status;
	}
	for contact in contacts.memory[:written]
	{
		status = physics.constraint_remove(&c.world, contact);
		if status != .Ok
		{
			return status;
		}
		if changed != nil
		{
			changed^ = .Present;
		}
	}
	return .Ok;
}

@(private="file")
case_projectile_slot :: proc(c: ^Case) -> ^Projectile
{
	oldest_flight: ^Projectile = &c.projectiles[0];
	oldest_spent: ^Projectile;
	for &projectile in c.projectiles
	{
		switch projectile.state
		{
		case .Idle:
			return &projectile;
		case .Spent:
			if oldest_spent == nil || projectile.launch < oldest_spent.launch
			{
				oldest_spent = &projectile;
			}
		case .Flight:
			if projectile.launch < oldest_flight.launch
			{
				oldest_flight = &projectile;
			}
		}
	}
	return oldest_spent if oldest_spent != nil else oldest_flight;
}

case_launch :: proc(c: ^Case, ray: physics.Ray, focus_distance: f32,
	changed: ^collections.Presence_Status = nil) -> (result: physics.Status)
{
	mutation: collections.Presence_Status;
	defer if mutation == .Present
	{
		if changed != nil
		{
			changed^ = .Present;
		}
		if result != .Ok
		{
			c.stopped_status = result;
		}
	}
	if c.stopped_status != .Ok
	{
		return c.stopped_status;
	}
	c.operation = "bridge projectile muzzle";
	length: f32 = math.vector3_length(ray.direction);
	if !(0 < length && length <= core_math.F32_MAX && 0 <= focus_distance && focus_distance <= core_math.F32_MAX)
	{
		return .Invalid_Argument;
	}
	direction: physics.Vector3 = math.vector3_scale(ray.direction, 1/length);
	origin: physics.Vector3 = math.vector3_add(ray.origin, math.vector3_scale(direction, PROJECTILE_MUZZLE_OFFSET));
	pose: physics.Rigid_Pose = physics.pose(origin);
	hits: [1]physics.Overlap_Hit;
	count: int;
	status: physics.Status;
	count, status = physics.overlap_all(&c.world, c.projectile_shape, pose, hits[:], case_masonry_query_filter(c));
	if count != 0
	{
		return .Not_Found;
	}
	if status != .Ok
	{
		return status;
	}

	// zero focus distance leaves the barrel pointed straight down the camera ray
	flight: f32 = min(PROJECTILE_LIFETIME*TIMESTEP, max(0, focus_distance-PROJECTILE_MUZZLE_OFFSET)/PROJECTILE_SPEED);
	velocity: physics.Vector3 = math.vector3_subtract(
		math.vector3_scale(direction, PROJECTILE_SPEED),
		math.vector3_scale(c.description.gravity, flight/2));
	description: physics.Body_Description = physics.body_dynamic(c.projectile_shape, c.projectile_inertia,
		pose, physics.velocity(velocity), physics.body_activity(-1, 255));
	description.collidable = physics.collidable(c.projectile_shape, physics.ccd_continuous(), 0, 0.05);
	c.operation = "bridge projectile launch";
	projectile: ^Projectile = case_projectile_slot(c);
	if projectile.state != .Idle
	{
		status = case_projectile_release_contacts(c, projectile.body, &mutation);
		if status != .Ok
		{
			return status;
		}
	}
	status = physics.body_apply(&c.world, projectile.body, description);
	if status == .Ok
	{
		c.launch_count += 1;
		projectile.state, projectile.tick, projectile.launch = .Flight, c.tick, c.launch_count;
		mutation = .Present;
	}
	return status;
}

case_projectile_snapshot :: proc(c: ^Case) -> physics.Status
{
	for &projectile in c.projectiles
	{
		if projectile.state != .Flight
		{
			continue;
		}
		state: physics.Body_State;
		status: physics.Status;
		state, status = physics.body_get(&c.world, projectile.body);
		if status != .Ok
		{
			return status;
		}
		projectile.motion_index = c.motion_count;
		c.motions[c.motion_count] = {body=projectile.body, velocity=state.velocity};
		c.motion_count += 1;
	}
	return .Ok;
}

case_projectile_retire :: proc(c: ^Case) -> physics.Status
{
	for &projectile in c.projectiles
	{
		if projectile.state == .Idle || c.tick-projectile.tick < PROJECTILE_LIFETIME
		{
			continue;
		}
		c.operation = "bridge projectile retire";
		status: physics.Status = case_projectile_release_contacts(c, projectile.body);
		if status != .Ok
		{
			return status;
		}
		status = physics.body_apply(&c.world, projectile.body, physics.body_shapeless({}, physics.pose()));
		if status != .Ok
		{
			return status;
		}
		if projectile.state == .Flight && projectile.launch == c.launch_count
		{
			c.last_hit, c.last_hit_result = {}, .Miss;
		}
		projectile.state = .Idle;
	}
	return .Ok;
}

case_projectile_reaction :: proc(c: ^Case, projectile: ^Projectile) -> (physics.Vector3, physics.Status)
{
	ball: physics.Body_State;
	status: physics.Status;
	ball, status = physics.body_get(&c.world, projectile.body);
	if status != .Ok
	{
		return {}, status;
	}
	substeps: int = int(c.description.solve.substeps);
	interval: f32 = TIMESTEP/f32(substeps);
	damping: f32 = f32(core_math.pow(f64(1-c.description.damping.linear), f64(interval)));
	gravity: physics.Vector3 = math.vector3_scale(c.description.gravity, interval);
	free_velocity: physics.Vector3 = c.motions[projectile.motion_index].velocity.linear;
	for _ in 0 ..< substeps
	{
		free_velocity = math.vector3_scale(math.vector3_add(free_velocity, gravity), damping);
	}
	// the final solver accumulator omits impulses already spent in earlier substeps
	mass: f32 = 1/ball.local_inertia.inverse_mass;
	return math.vector3_scale(math.vector3_subtract(ball.velocity.linear, free_velocity), mass), .Ok;
}

case_projectile_contact_precedes :: proc "contextless" (candidate, current: Shot_Contact) -> collections.Presence_Status
{
	if candidate.impulse <= 0 || (candidate.closing <= IMPACT_MINIMUM_SPEED && current.closing > IMPACT_MINIMUM_SPEED)
	{
		return .Missing;
	}
	return .Present if candidate.impulse > current.impulse ||
		(candidate.closing > IMPACT_MINIMUM_SPEED && current.closing <= IMPACT_MINIMUM_SPEED) else .Missing;
}

case_projectile_contact :: proc(c: ^Case, projectile: ^Projectile, other: physics.Collidable_Reference,
	regions: []physics.Solver_Contact_Data, reaction: physics.Vector3, best: ^Shot_Contact, loads: []Shot_Reaction) -> (int, physics.Status)
{
	primary: ^physics.Solver_Contact_Data = &regions[0];
	// a one-body contact has a protected static counterpart. its point stays anchored on the ball
	target_side: int = 1 if primary.body_count == 2 && primary.body_handles[0] == projectile.body else 0;
	target_body: physics.Body_State;
	status: physics.Status;
	target_body, status = physics.body_get(&c.world, primary.body_handles[target_side]);
	if status != .Ok
	{
		return 0, status;
	}
	aligned_reaction: physics.Vector3 = reaction;
	if reaction != (physics.Vector3{})
	{
		for &region, i in regions
		{
			for point, j in region.contacts[:region.contact_count]
			{
				for &prior, k in regions[:i+1]
				{
					count: int = int(prior.contact_count) if k != i else j;
					for other_point in prior.contacts[:count]
					{
						if math.vector3_dot(point.normal, other_point.normal) < PROJECTILE_REACTION_NORMAL_ALIGNMENT
						{
							aligned_reaction = {};
							break;
						}
					}
					if aligned_reaction == (physics.Vector3{})
					{
						break;
					}
				}
				if aligned_reaction == (physics.Vector3{})
				{
					break;
				}
			}
			if aligned_reaction == (physics.Vector3{})
			{
				break;
			}
		}
	}
	count: int;
	for &data in regions
	{
		for point in data.contacts[:data.contact_count]
		{
			offset_b: physics.Vector3 = math.vector3_subtract(point.offset_a, data.offset_b);
			normal: physics.Vector3 = point.normal if data.body_handles[0] == projectile.body else math.vector3_scale(point.normal, -1);
			impulse: f32 = point.normal_impulse;
			reaction_impulse: f32 = math.vector3_dot(aligned_reaction, normal);
			if reaction_impulse > PROJECTILE_REACTION_IMPULSE_FLOOR
			{
				impulse = max(impulse, reaction_impulse);
			}
			if impulse <= 0
			{
				continue;
			}
			velocity_a, velocity_b: physics.Vector3;
			velocity_a, status = case_impact_velocity(c, data.body_handles[0], point.offset_a);
			if status != .Ok
			{
				return 0, status;
			}
			if data.body_count == 2
			{
				velocity_b, status = case_impact_velocity(c, data.body_handles[1], offset_b);
				if status != .Ok
				{
					return 0, status;
				}
			}
			relative: physics.Vector3 = math.vector3_subtract(velocity_a, velocity_b);
			closing: f32 = -math.vector3_dot(relative, point.normal);
			world_point: physics.Vector3 = math.vector3_add(target_body.pose.position, offset_b if target_side == 1 else point.offset_a);
			if closing > IMPACT_MINIMUM_SPEED && point.normal_impulse > 0
			{
				loads[count] = {point=world_point, impulse=math.vector3_scale(normal, -point.normal_impulse)};
				count += 1;
			}
			candidate: Shot_Contact = {
				other=other,
				point=world_point,
				normal=normal,
				approach=relative if data.body_handles[0] == projectile.body else math.vector3_scale(relative, -1),
				impulse=impulse,
				closing=closing,
			};
			if case_projectile_contact_precedes(candidate, best^) == .Present
			{
				best^ = candidate;
			}
		}
	}
	if best.closing > IMPACT_MINIMUM_SPEED && math.vector3_dot(aligned_reaction, best.normal) > PROJECTILE_REACTION_IMPULSE_FLOOR
	{
		loads[0] = {point=best.point, impulse=math.vector3_scale(best.normal, -best.impulse)};
		count = 1;
	}
	return count, .Ok;
}

case_projectile_loads :: proc(c: ^Case, other: physics.Collidable_Reference, loads: []Shot_Reaction) -> physics.Status
{
	if len(loads) == 0 || physics.collidable_mobility(other) == .Static
	{
		return .Ok;
	}
	body, status := physics.collidable_body_handle(other);
	if status != .Ok
	{
		return status;
	}
	component, component_status := case_contact_component(c, body);
	if component_status != .Ok || component.body.local_inertia.inverse_mass > 0
	{
		return component_status;
	}
	for load in loads
	{
		recipient, lookup := case_impact_target(c, &component, load.point);
		if lookup != .Ok
		{
			return lookup;
		}
		if case_member_role(c, recipient.chunk) != .Fixed
		{
			case_stage_reaction(c, recipient, load.point, load.impulse);
		}
	}
	return .Ok;
}

case_projectile_damage :: proc(c: ^Case, contact: Shot_Contact) -> physics.Status
{
	if physics.collidable_mobility(contact.other) == .Static
	{
		c.last_hit = {state=.Fixed, name="Protected terrain", point=contact.point, normal=contact.normal};
		c.last_hit_result = .Fixed;
		return .Ok;
	}
	body, status := physics.collidable_body_handle(contact.other);
	if status != .Ok
	{
		return status;
	}
	component, component_status := case_contact_component(c, body);
	if component_status != .Ok
	{
		return component_status;
	}
	target, lookup := case_impact_target(c, &component, contact.point);
	if lookup != .Ok
	{
		return lookup;
	}
	c.last_hit = case_describe_chunk(c, &component, target.chunk, contact.point, contact.normal);
	c.last_hit_material_point = target.local_point;
	c.last_hit_result = .Miss;
	if c.last_hit.state == .Fixed
	{
		c.last_hit_result = .Fixed;
		return .Ok;
	}
	if contact.closing <= IMPACT_MINIMUM_SPEED
	{
		return .Ok;
	}
	inward: physics.Vector3 = math.vector3_scale(contact.normal, -1);
	if contact.impulse >= PROJECTILE_BREAK_IMPULSE
	{
		case_propose_cut(c, target, {kind=.Projectile, point=contact.point, inward=inward,
			approach=contact.approach, impulse=contact.impulse});
	}
	else
	{
		load: f32 = IMPACT_MAXIMUM_DAMAGE*contact.impulse/PROJECTILE_BREAK_IMPULSE;
		if case_impact_intents(c, target, load) > 0
		{
			c.shot_damage_count += 1;
			c.last_hit_result = .Damaged;
		}
	}
	return .Ok;
}

case_projectiles_in_flight :: proc(c: ^Case) -> int
{
	flying: int;
	for projectile in c.projectiles
	{
		if projectile.state == .Flight
		{
			flying += 1;
		}
	}
	return flying;
}
