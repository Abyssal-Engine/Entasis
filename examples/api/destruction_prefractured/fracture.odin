package destruction_prefractured

import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"

case_contact_law :: proc "contextless" (
	user: rawptr, sample: destruction.Contact_Damage_Sample,
	output: []destruction.Damage_Command,
) -> destruction.Contact_Damage_Law_Result
{
	route: ^Contact_Route = (^Contact_Route)(user);
	if route.state != .Bond
	{
		return {};
	}
	event: ^physics.Contact_Event = sample.event;
	if !((event.user_a == FLOOR_USER && event.user_b == route.target_user) ||
		(event.user_b == FLOOR_USER && event.user_a == route.target_user))
	{
		return {};
	}
	impulse: f64;
	for handle in route.handles.memory[:route.handle_count]
	{
		data, status := physics.solver_contact_data(route.world, handle);
		if status == .Not_Found
		{
			continue;
		}
		if status != .Ok
		{
			return {status=.Rejected};
		}
		if data.pair_a == event.a && data.pair_b == event.b
		{
			for point in data.contacts[:data.contact_count]
			{
				impulse += f64(point.normal_impulse);
			}
		}
	}
	if impulse <= 0
	{
		return {};
	}
	if len(output) < 1
	{
		return {status=.Capacity_Missing, count=1};
	}
	// demonstration-only calibration. no extra physical impulse is applied
	output[0] = {instance=route.instance, bond=1, amount=f32(100 * impulse)};
	return {status=.Emit, count=1};
}

case_apply_pending :: proc (c: ^Case) -> physics.Status
{
	start: Phase_Start = case_phase_begin(c);
	damage: destruction.Damage_Result = destruction.damage_apply(&c.queue, len(c.ring));
	if damage.status != .Ok
	{
		case_phase_end(c, .Damage_Graph, start);
		return case_failure(c, "damage apply", int(damage.status));
	}
	graph: destruction.Connectivity_Result = destruction.connectivity_update(c.instances[:], c.id, &c.graph, 128);
	case_phase_end(c, .Damage_Graph, start);
	if graph.status != .Ok
	{
		return case_failure(c, "connectivity", int(graph.status));
	}
	if graph.published == 0
	{
		return .Ok;
	}
	start = case_phase_begin(c);
	defer case_phase_end(c, .Prepare_Commit, start);
	source: destruction.Component_ID = c.graph.changes[0].source;
	parent_handle: physics.Body_Handle = c.mapping.entries[int(source)].body;
	status: physics.Status = physics.body_awaken(&c.world, parent_handle);
	if status != .Ok
	{
		return case_failure(c, "source awaken", int(status));
	}
	target: destruction.Staging_Target;
	parent: physics.Body_State;
	stage_status: destruction.Staging_Status;
	target, parent, stage_status = destruction.staging_target_capture(&c.world, parent_handle);
	if stage_status != .Ok
	{
		return case_failure(c, "target capture", int(stage_status));
	}
	policy: destruction.Anchor_Policy = .Reject_Anchored;
	if parent.local_inertia.inverse_mass == 0
	{
		policy = .Fixed;
	}
	plan: destruction.Split_Plan;
	split_status: destruction.Split_Status;
	plan, split_status = destruction.split_plan_prepare(c.instances[:], c.id, c.mass_data,
		parent, c.graph.changes[:graph.published], c.workspace, policy);
	if split_status == .No_Split
	{
		return .Ok;
	}
	if split_status != .Ok
	{
		return case_failure(c, "split plan", int(split_status));
	}
	stage_status = destruction.shape_stage_prepare(&c.world, &c.cache, target, c.instances[:], plan, c.workspace, &c.stage);
	if stage_status != .Ok
	{
		return case_failure(c, "shape stage", int(stage_status));
	}
	commit: destruction.Commit_Result = destruction.replacement_commit(&c.world, &c.mapping, c.instances[:],
		plan, c.workspace, &c.stage, &c.transaction, &c.output);
	if commit.status != .Ok
	{
		return case_failure(c, "replacement", int(commit.status));
	}
	// retire the property before any future allocation reuses this body number
	if parent_handle == c.original_body
	{
		c.original_body = physics.body_handle_invalid();
	}
	status = physics.contact_user_remove_body(&c.users, parent_handle);
	if status != .Ok
	{
		return case_failure(c, "retired user", int(status));
	}
	c.route.state = .None;
	for fragment in c.output.fragments[:int(c.output.fragment_count)]
	{
		user: u64 = FRAGMENT_USER_BASE + u64(fragment.component);
		status = physics.contact_user_set_body(&c.users, fragment.body, user);
		if status != .Ok
		{
			return case_failure(c, "fragment user", int(status));
		}
		if c.instances[0].components[int(fragment.component)].count == 2
		{
			c.route.target_user, c.route.body = user, fragment.body;
			c.route.state = .Bond;
		}
	}
	c.replacements += int(c.output.event_count);
	c.published_fragments += int(c.output.fragment_count);
	commit_status: destruction.Commit_Status = destruction.replacement_output_release(&c.world, &c.output);
	if commit_status != .Ok
	{
		return case_failure(c, "event ownership release", int(commit_status));
	}
	return .Ok;
}

case_damage :: proc (c: ^Case) -> physics.Status
{
	if c.state != .Ready || c.tick != 0 || c.replacements != 0 || c.adapter.state != .Idle
	{
		return .Invalid_Argument;
	}
	commands: [1]destruction.Damage_Command = {{instance=c.id, bond=0, amount=1, sequence=0}};
	status: destruction.Damage_Status = destruction.damage_enqueue(&c.queue, commands[:]);
	if status != .Ok
	{
		return case_failure(c, "explicit damage enqueue", int(status));
	}
	return case_apply_pending(c);
}

case_step :: proc (c: ^Case) -> physics.Status
{
	if c.state != .Ready || c.adapter.state != .Idle || c.transaction.state != .Empty || c.stage.state != .Empty
	{
		return .Invalid_Argument;
	}
	start: Phase_Start = case_phase_begin(c);
	status: physics.Status = physics.world_step(&c.world, TIMESTEP);
	case_phase_end(c, .Physics, start);
	if status != .Ok
	{
		return case_failure(c, "world step", int(status));
	}
	c.tick += 1;
	start = case_phase_begin(c);
	if c.route.state == .Bond
	{
		count: int;
		count, status = physics.body_constraint_count(&c.world, c.route.body);
		if status == .Ok && count > 0
		{
			if memory.buffer_pool_resize_to_at_least(&c.pool, &c.route.handles, count, 0) != .Ok
			{
				status = .Capacity_Missing;
			}
			else
			{
				c.route.handle_count, _, status = physics.body_constraints(&c.world, c.route.body, c.route.handles.memory[:count]);
			}
		}
		else
		{
			c.route.handle_count = 0;
		}
		if status != .Ok
		{
			case_phase_end(c, .Contact_Input, start);
			return case_failure(c, "contact handles", int(status));
		}
	}
	contact: destruction.Contact_Damage_Result = destruction.contact_damage_capture(&c.adapter, c.contact_events[:]);
	if contact.status == .Ok
	{
		contact = destruction.contact_damage_emit(&c.adapter, len(c.contact_events));
		c.contact_commands_enqueued += contact.enqueued;
	}
	case_phase_end(c, .Contact_Input, start);
	if contact.status != .Ok
	{
		return case_failure(c, "contact capture/emission", int(contact.status));
	}
	return case_apply_pending(c);
}

// a blocked owner remains intact for retry. never destroy the World underneath
// an unfinished transaction, live reference or registered-shape obligation
