package physics_visuals

import "core:fmt"
import core_math "core:math"
import "core:testing"
import "core:time"
import collections "entasis:collections"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"
import scene "entasis_tools:physics/scene"

Visual_Breach_History :: enum
{
	Same_Area,
	Fixed_Point,
	Jitter,
	Scripted,
}

@(test)
visual_breach_repeated_area_preserves_material_and_contacts :: proc(t: ^testing.T)
{
	histories: [5]Visual_Breach_History = {.Scripted, .Same_Area, .Fixed_Point, .Jitter, .Fixed_Point};
	for history, index in histories
	{
		workers: int = 2 if index == len(histories)-1 else 1;
		status := visual_breach_history(t, history, workers);
		testing.expectf(t, status == .Ok, "Breach history=%v workers=%d status=%v", history, workers, status);
	}
}

visual_breach_history :: proc(t: ^testing.T, history: Visual_Breach_History, workers: int) -> physics.Status
{
	c: precision_breach.Case;
	defer testing.expect_value(t, precision_breach.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, precision_breach.case_create(&c, workers, scene.DEFAULT_BUDGET), physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	overlap: Visual_Material_Overlap;
	defer visual_material_overlap_destroy(&overlap);
	if visual_material_observe(t, &c.world, &c.session, c.tokens[:c.token_count], &overlap, c.tick, -1, .Initial) != .Ok
	{
		return .Invalid_Description;
	}
	contacts: Visual_Breach_Contact_Observation;
	if visual_breach_contact_bind(t, &c, &contacts) != .Ok
	{
		return .Invalid_Description;
	}
	defer contacts.simulation.timestep_callbacks = {};
	started: time.Tick = time.tick_now();
	random: u32 = 0x51A7E123;
	hits, no_cuts, misses, blocked, refusals: int;
	scripted_strikes := precision_breach.BREACH_DEMO_STRIKES;
	scripted_input: int = -1;
	steps: int = precision_breach.STEPS if history == .Scripted else 60*36+300;
	for step in 0 ..< steps
	{
		input: int = min(step/36, 59);
		if history == .Scripted
		{
			next := scripted_input+1;
			if next < len(scripted_strikes) && c.tick == scripted_strikes[next]
			{
				scripted_input = next;
			}
			input = scripted_input;
		}
		if !testing.expectf(t, time.tick_since(started) <= VISUAL_INPUT_LIMIT,
			"Breach history=%v workers=%d input=%d exceeded 120 seconds at tick=%d, transient peak=%g m",
			history, workers, input, c.tick, overlap.maximum_depth)
		{
			return .Invalid_Description;
		}
		if history != .Scripted && step < 60*36 && step%36 == 0
		{
			x, y: f32;
			switch history
			{
			case .Same_Area:
				x = 0.38 * core_math.cos(f32(input)*2.399963);
				y = 0.34 * core_math.sin(f32(input)*2.399963);
			case .Jitter:
				random = visual_input_xorshift(random);
				x = 0.38 * (f32(random&65535)/65535*2-1);
				random = visual_input_xorshift(random);
				y = 0.34 * (f32(random&65535)/65535*2-1);
			case .Fixed_Point, .Scripted:
			}
			direction: physics.Vector3 = vectors.vector3_normalize({x, (2.45+y)-2.45, 6});
			ray: physics.Ray = physics.ray({0, 2.45, -6}, direction, 14);
			cut_before, refusal_before, no_cut_before := c.operation_count, c.numerical_refusal_count, c.no_cut_count;
			pick, picked := physics.ray_cast_closest(&c.world, ray,
				{allow=precision_breach.case_pick_masonry, user_context=&c});
			body, routed := physics.collidable_body_handle(pick.collidable);
			token: destruction.Fracture_Token;
			before: physics.Body_State;
			anchor: destruction.Chunk_Anchor;
			if picked == .Ok
			{
				view: destruction.Session_Component_View;
				route: destruction.Session_Status;
				token, view, route = destruction.session_component_from_body(&c.session, body);
				read: physics.Status;
				before, read = physics.body_get(&c.world, body);
				part := max(0, int(pick.child_index));
				if !testing.expect(t, routed == .Ok && route == .Ok && read == .Ok && part < len(view.geometry.members))
				{
					return .Invalid_Description;
				}
				anchor = view.geometry.asset.chunks[view.geometry.members[part]].anchor;
			}
			admitted: collections.Presence_Status;
			status: physics.Status = precision_breach.case_hit(&c, ray, &admitted);
			published := c.operation_count > cut_before;
			if !testing.expectf(t, (status == .Ok && admitted == .Present && published) ||
				(status == .Not_Found && admitted == .Missing && !published),
				"Breach history=%v workers=%d hit=%d tick=%d ray=%v status=%v admission=%v publication=%v stop=%v",
				history, workers, input, c.tick, ray, status, admitted, published, c.stop)
			{
				return .Invalid_Description;
			}
			if published
			{
				hits += 1;
				if before.local_inertia.inverse_mass > 0
				{
					_, source_status := destruction.session_body(&c.session, token);
					if !testing.expectf(t, source_status == .Stale && c.last_action_chips > 0,
						"Breach loose source=%v remained current after subdivision at input=%d", token, input)
					{
						return .Invalid_Description;
					}
				}
				if visual_material_observe(t, &c.world, &c.session, c.tokens[:c.token_count],
					&overlap, c.tick, input, .After_Publication) != .Ok
				{
					return .Invalid_Description;
				}
			}
			else if c.numerical_refusal_count > refusal_before
			{
				refusals += 1;
			}
			else if c.no_cut_count > no_cut_before
			{
				no_cuts += 1;
			}
			else
			{
				if !testing.expectf(t, picked == .Not_Found || (picked == .Ok && anchor == .World),
					"Breach history=%v workers=%d input=%d tick=%d unclassified outcome pick=%v anchor=%v",
					history, workers, input, c.tick, picked, anchor)
				{
					return .Invalid_Description;
				}
				misses += 1 if picked == .Not_Found else 0;
				blocked += 1 if picked == .Ok else 0;
			}
			if c.operation_count == cut_before && token.object != 0
			{
				after_token, _, route := destruction.session_component_from_body(&c.session, body);
				after, read := physics.body_get(&c.world, body);
				if !testing.expectf(t, route == .Ok && read == .Ok && after_token == token &&
					after == before,
					"Breach no-publication history=%v input=%d tick=%d status=%v source %v changed to %v",
					history, input, c.tick, status, token, after_token)
				{
					return .Invalid_Description;
				}
			}
		}
		step_status: physics.Status;
		before_scripted: int = c.operation_count;
		if history == .Scripted
		{
			step_status = precision_breach.case_scripted_step(&c);
		}
		else
		{
			step_status = precision_breach.case_step(&c);
		}
		phase: Visual_Material_Observation_Phase = .After_Step_With_Material if c.operation_count != before_scripted || step+1 == steps else .After_Step;
		if visual_breach_contact_check(t, &contacts, input) != .Ok ||
			!testing.expectf(t, step_status == .Ok, "Breach history=%v workers=%d input=%d step=%d status=%v",
				history, workers, input, step, step_status) ||
			visual_material_observe(t, &c.world, &c.session, c.tokens[:c.token_count], &overlap, c.tick, input, phase) != .Ok
		{
			return .Invalid_Description;
		}
	}
	fmt.printfln("Breach history=%v workers=%d ticks=%d published=%d loose_recuts=%d no_cut_actions=%d refused_actions=%d missed_actions=%d blocked_actions=%d no_cut_members=%d refused_members=%d peak_step_depth_m=%g peak_publication_depth_m=%g exterior_anchors=%d ambiguous_anchors=%d",
		history, workers, c.tick, c.operation_count, c.loose_recut_count, no_cuts, refusals, misses, blocked, c.no_cut_count,
		c.numerical_refusal_count, overlap.maximum_depth, overlap.maximum_publication_depth, contacts.certified, contacts.ambiguous);
	visual_material_history_result(t, &overlap, "Breach", c.tick);
	passed := testing.expectf(t, contacts.certified > 0, "Breach history=%v emitted no classifiable exterior compound offsets", history) &&
		testing.expectf(t, c.operation_count > 0, "Breach history=%v did not produce physical fractures", history) &&
		testing.expectf(t, history == .Scripted || hits+no_cuts+misses+blocked+refusals == 60,
			"Breach history=%v did not account for all 60 no-clear input outcomes", history) &&
		testing.expectf(t, history != .Scripted || c.probe_pass_tick > precision_breach.BREACH_DEMO_PROBE,
			"Breach scripted probe did not pass through the wall after fracture") &&
		testing.expect(t, !destruction.session_has_outstanding_requests(&c.session));
	return .Ok if passed else .Invalid_Description;
}
