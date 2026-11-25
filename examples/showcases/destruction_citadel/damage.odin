// contact-local damage starts the first cut. lost support drives later failure
package destruction_citadel

import math "entasis:math"

import destruction "entasis:destruction"
import physics "entasis:physics"

case_damage_root :: proc "contextless" (c: ^Case, root: int, impulse: f32)
{
	if c.nodes[root].state != .Whole
	{
		return;
	}
	c.root_damage[root] += impulse;
	if c.root_damage[root] >= 350
	{
		c.nodes[root].state = .Queued;
		c.pending[c.pending_count] = root;
		c.pending_count += 1;
		c.impacted_root_count += 1;
	}
}

case_contact_damage :: proc (c: ^Case) -> physics.Status
{
	c.operation = "contact damage snapshot";
	written, required: int;
	status: physics.Status;
	written, required, status = physics.contact_events_drain(&c.tracker, c.contact_events[:]);
	if status != .Ok
	{
		return status;
	}
	for &event in c.contact_events[:written]
	{
		if .User_A_Available not_in event.flags || .User_B_Available not_in event.flags
		{
			continue;
		}
		availability: destruction.Contact_Damage_Availability = destruction.contact_damage_availability(&event, .Begin_Only);
		if availability == .Invalid_Solver_Data
		{
			return .Invalid_Description;
		}
		if availability != .Eligible
		{
			continue;
		}
		impulse: f32;
		for point in event.contact_data.contacts[:int(event.contact_data.contact_count)]
		{
			impulse += point.normal_impulse;
		}
		if impulse <= 0
		{
			continue;
		}
		target: u64;
		if event.user_a == PROJECTILE_USER && event.user_b >= NODE_USER_BASE
		{
			target = event.user_b;
		}
		else if event.user_b == PROJECTILE_USER && event.user_a >= NODE_USER_BASE
		{
			target = event.user_a;
		}
		if target >= NODE_USER_BASE
		{
			node: int = int(target - NODE_USER_BASE);
			if c.impact_tick == 0
			{
				body_a: physics.Body_State;
				body_a, status = physics.body_get(&c.world, event.contact_data.body_handles[0]);
				if status != .Ok
				{
					return status;
				}
				c.impact_position = math.vector3_add(body_a.pose.position, event.contact_data.contacts[0].offset_a);
				c.impact_normal = event.contact_data.contacts[0].normal;
				c.impact_impulse = impulse;
				c.impact_tick = c.tick;
				c.impact_root = c.nodes[node].root;
				c.root_cut_depth[c.impact_root] = 4;
				c.phase = .Impact;
			}
			case_damage_root(c, c.nodes[node].root, impulse);
		}
		if c.impact_tick != 0 && event.user_a >= NODE_USER_BASE && event.user_b >= NODE_USER_BASE
		{
			a, b: int = int(event.user_a - NODE_USER_BASE), int(event.user_b - NODE_USER_BASE);
			if c.nodes[a].root != c.nodes[b].root
			{
				if c.nodes[a].depth > 0
				{
					case_damage_root(c, c.nodes[b].root, impulse);
				}
				if c.nodes[b].depth > 0
				{
					case_damage_root(c, c.nodes[a].root, impulse);
				}
			}
		}
	}
	return .Ok;
}

case_collapse_damage :: proc (c: ^Case) -> physics.Status
{
	c.operation = "support loss damage";
	for root: int = 0; root < ROOT_COUNT; root += 1
	{
		if c.nodes[root].state != .Whole
		{
			continue;
		}
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&c.world, c.nodes[root].body);
		if status != .Ok
		{
			return status;
		}
		initial: physics.Quaternion = c.initial_poses[root].orientation;
		current: physics.Quaternion = body.pose.orientation;
		rotation: f32 = abs(initial.x * current.x + initial.y * current.y + initial.z * current.z + initial.w * current.w);
		if c.initial_poses[root].position.y - body.pose.position.y > 0.35 || rotation < 0.995
		{
			// the still-whole solid has actually dropped or tipped after support
			// failure. only this root crosses its structural damage threshold
			case_damage_root(c, root, 350);
		}
	}
	return .Ok;
}
