package physics_visuals

import "core:fmt"
import core_math "core:math"
import "core:slice"
import "core:testing"
import "core:time"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import blast_cover "entasis_examples:showcases/destruction_blast_cover"
import moving_front "entasis_examples:showcases/destruction_moving_front"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

VISUAL_INPUT_LIMIT :: 120*time.Second;

VISUAL_INPUT_SEEDS :: [4]u32{0x00000001, 0x51A7E123, 0x9E3779B9, 0xC001D00D};

VISUAL_INPUT_ATTEMPTS :: 128;

VISUAL_INPUT_STEPS :: 6;

Visual_Input_Control :: enum
{
	Hit, Place, Strength, Detonate, Start, Hold, Reverse,
}

Visual_Input_Witness :: struct
{
	continued, cleared_then_detonated: scene.Availability,
}

@(test)
visual_destruction_material_scale_preserves_live_controls :: proc(t: ^testing.T)
{
	if !testing.expect_value(t, visual_input_plain_failure_controls(t), scene.Status.Ok) ||
		!testing.expect_value(t, visual_input_front_continues(t), physics.Status.Ok)
	{
		return;
	}
	visual_input_breach_material_stop(t);
}

@(test)
visual_destruction_varied_live_input_preserves_sessions :: proc(t: ^testing.T)
{
	started: time.Tick = time.tick_now();
	for scenario in ([3]scenarios.Scenario{.Destruction_Blast_Cover, .Destruction_Moving_Front, .Destruction_Precision_Breach})
	{
		witness: Visual_Input_Witness;
		for seed in VISUAL_INPUT_SEEDS
		{
			if visual_input_history(t, scenario, seed, started, &witness) != .Ok
			{
				return;
			}
		}
		if scenario != .Destruction_Moving_Front && !testing.expectf(t, witness.continued == .Available,
			"%v lacked a qualifying live fracture and recut", scenario)
		{
			return;
		}
		if scenario == .Destruction_Blast_Cover && !testing.expect_value(t, witness.cleared_then_detonated, scene.Availability.Available)
		{
			return;
		}
	}
	elapsed: time.Duration = time.tick_since(started);
	testing.expectf(t, elapsed <= VISUAL_INPUT_LIMIT, "varied live input took %v, limit %v", elapsed, VISUAL_INPUT_LIMIT);
}

visual_input_fixture_pose :: proc "contextless" (transform: int) -> physics.Rigid_Pose
{
	translation: physics.Vector3 = {13, 0, -9} if transform != 0 else {};
	return physics.pose(translation, vectors.quaternion_from_axis_angle({0, 1, 0}, 0.63 if transform == 2 else 0));
}

visual_input_match_impact :: proc(t: ^testing.T, expected, actual: ^assets.Fracture_Impact)
{
	testing.expect_value(t, actual.plane_count, expected.plane_count);
	testing.expect_value(t, actual.event_site_count, expected.event_site_count);
	for site, index in actual.event_sites[:actual.event_site_count]
	{
		distance: f32 = vectors.vector3_length(vectors.vector3_subtract(site, expected.event_sites[index]));
		testing.expectf(t, distance < 0.0002, "reframed event site=%d distance=%g", index, distance);
	}
	for plane in expected.planes[:expected.plane_count]
	{
		matches: int;
		for candidate in actual.planes[:actual.plane_count]
		{
			if vectors.vector3_length(vectors.vector3_subtract(plane.normal, candidate.normal)) < 0.0002 &&
				abs(plane.offset-candidate.offset) < 0.0002
			{
				matches += 1;
			}
		}
		testing.expectf(t, matches == 1, "reframed impact plane=%v matches=%d", plane, matches);
	}
	if !testing.expect_value(t, actual.site_count, expected.site_count)
	{
		return;
	}
	for site, index in actual.interior_sites[:actual.site_count]
	{
		distance: f32 = vectors.vector3_length(vectors.vector3_subtract(site, expected.interior_sites[index]));
		testing.expectf(t, distance < 0.0002, "reframed impact site=%d distance=%g", index, distance);
	}
}

visual_input_open :: proc(t: ^testing.T, session: ^scenarios.Session, scenario: scenarios.Scenario,
	budget: u64 = scene.DEFAULT_BUDGET) -> scene.Status
{
	recipe, admission := scenarios.recipe_admit(scenario, nil, input=.Live, workers=1);
	if !testing.expect_value(t, admission, scene.Status.Ok)
	{
		return admission;
	}
	status: scene.Status = scenarios.session_create(session, recipe, budget, definition_retention=.Current);
	testing.expect_value(t, status, scene.Status.Ok);
	return status;
}

visual_input_xorshift :: proc "contextless" (state: u32) -> u32
{
	next: u32 = state;
	next ~= next << 13;
	next ~= next >> 17;
	next ~= next << 5;
	return next;
}

Visual_Input_Observation :: struct
{
	native: ^destruction.Session,
	world: ^physics.World,
	tokens: []destruction.Fracture_Token,
	bodies: []physics.Body_Handle,
	admitted, completed, loose, no_cuts, numerical_refusals: int,
}

Visual_Input_Body :: struct
{
	token: destruction.Fracture_Token,
	handle: physics.Body_Handle,
	mass: f32,
}

visual_input_live :: proc "contextless" (s: ^scenarios.Session) -> Visual_Input_Observation
{
	#partial switch owner in s.owner
	{
	case ^blast_cover.Case:
		return {&owner.session, &owner.world, owner.tokens[:owner.token_count], owner.body_handles[:owner.token_count],
			owner.member_fracture_count, owner.successful_member_count, owner.loose_recut_count,
			owner.no_cut_count, owner.numerical_refusal_count};
	case ^moving_front.Case:
		return {&owner.session, &owner.world, owner.tokens[:owner.token_count], owner.body_handles[:owner.token_count],
			owner.member_fracture_count, owner.operation_count, owner.loose_recut_count,
			owner.no_cut_count, owner.numerical_refusal_count};
	case ^precision_breach.Case:
		return {&owner.session, &owner.world, owner.tokens[:owner.token_count], owner.body_handles[:owner.token_count],
			owner.member_fracture_count, owner.successful_member_count, owner.loose_recut_count,
			owner.no_cut_count, owner.numerical_refusal_count};
	}
	unreachable();
}

visual_input_observe :: proc(t: ^testing.T, s: ^scenarios.Session, live: Visual_Input_Observation) -> (f64, scene.Status)
{
	packet: ^scene.Scene_Packet = &s.observation.packet;
	if !testing.expect_value(t, packet.frame.tick, u64(s.tick)) ||
		!testing.expect_value(t, scene.frame_admit(&packet.frame, packet.entities[:], packet.geometries[:]), scene.Status.Ok) ||
		!testing.expect(t, !destruction.session_has_outstanding_requests(live.native))
	{
		return 0, .Invalid_Data;
	}
	rows := make(map[i32]int, len(packet.frame.ids));
	defer delete(rows);
	for id, row in packet.frame.ids
	{
		entity: scene.Entity = packet.entities[id];
		if entity.kind == .Body
		{
			if !testing.expectf(t, rows[entity.source_handle] == 0, "duplicate observed body handle=%d", entity.source_handle)
			{
				return 0, .Invalid_Data;
			}
			rows[entity.source_handle] = row+1;
		}
	}
	mass: f64;
	world: ^physics.World = live.world;
	for token, index in live.tokens
	{
		geometry, geometry_status := destruction.session_geometry(live.native, token);
		body, body_status := destruction.session_body(live.native, token);
		if !testing.expect_value(t, geometry_status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, body_status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, body, live.bodies[index])
		{
			return 0, .Invalid_Data;
		}
		state, native_status := physics.body_get(world, body);
		if !testing.expect_value(t, native_status, physics.Status.Ok)
		{
			return 0, .Invalid_Data;
		}
		row: int = rows[body.value];
		if !testing.expectf(t, row > 0, "native body missing from the current frame handle=%v token=%v", body, token) ||
			!testing.expect_value(t, packet.frame.poses[row-1], observation.copy_pose(state.pose))
		{
			return 0, .Invalid_Data;
		}
		mass += f64(geometry.mass);
	}
	return mass, .Ok;
}

visual_input_breach_ray :: proc(owner: ^precision_breach.Case, attempt: int, sample: u32) -> physics.Ray
{
	x: f32 = 3.2*(f32(sample%4096)/4095-0.5);
	y: f32 = 0.8+2.3*f32((sample>>12)%4096)/4095;
	switch attempt%12
	{
	case 0: return precision_breach.case_target_ray();
	case 1: return physics.ray({x, y, 5}, {0, 0, -1}, 12);
	case 2: return physics.ray({-5, y, -0.12}, {1, 0, 0}, 12);
	case 3: return physics.ray({x, 6.5, 0.18}, {0, -1, 0}, 10);
	case 4: return physics.ray({x+1.7, y, -6}, {-0.274721, 0, 0.961524}, 14);
	case 5: return physics.ray({20, 2, -6}, {0, 0, 1}, 14);
	case 6: return precision_breach.case_target_ray(x, 0.18);
	case 7: return physics.ray({x, y, -3.5}, {1, 0, 0}, 12);
	case 8, 9:
		for body in owner.body_handles[:owner.token_count]
		{
			state, status := physics.body_get(&owner.world, body);
			if status == .Ok && state.local_inertia.inverse_mass > 0
			{
				origin: physics.Vector3 = state.pose.position;
				origin.z -= 1;
				return physics.ray(origin, {0, 0, 1}, 2);
			}
		}
	case:
	}
	return precision_breach.case_target_ray(x, y);
}

visual_input_action :: proc(s: ^scenarios.Session, attempt: int, sample: u32) -> (Visual_Input_Control, physics.Ray, scene.Status)
{
	#partial switch owner in s.owner
	{
	case ^precision_breach.Case:
		ray: physics.Ray = visual_input_breach_ray(owner, attempt, sample);
		return .Hit, ray, scenarios.session_breach_hit(s, ray);
	case ^blast_cover.Case:
		x: f32 = 11*(f32(sample%4096)/4095-0.5);
		z: f32 = -4.3+4.9*f32((sample>>12)%4096)/4095;
		ray: physics.Ray = physics.ray({x, 6, z}, {0, -1, 0}, 10);
		switch attempt%8
		{
		case 0, 2, 4, 6: return .Place, ray, scenarios.session_blast_place(s, ray);
		case 1, 3, 5: return .Strength, {}, scenarios.session_blast_strength(s, 12+f32((sample>>24)%17));
		case 7: return .Detonate, {}, scenarios.session_blast_detonate(s);
		}
	case ^moving_front.Case:
		switch attempt%8
		{
		case 0, 4: return .Start, {}, scenarios.session_moving_front_action(s, .Start);
		case 2, 7: return .Hold, {}, scenarios.session_moving_front_action(s, .Pause);
		case 3:
			x: f32 = 15*(f32(sample%4096)/4095-0.5);
			ray: physics.Ray = physics.ray({x, 2.5, -2.1}, {0, -1, 0}, 8);
			return .Place, ray, scenarios.session_front_place(s, ray);
		case 1, 5, 6: return .Reverse, {}, scenarios.session_moving_front_action(s, .Reverse);
		}
	}
	return {}, {}, .Unsupported;
}

visual_input_history :: proc(t: ^testing.T, scenario: scenarios.Scenario, seed: u32, started: time.Tick,
	witness: ^Visual_Input_Witness) -> scene.Status
{
	s: scenarios.Session;
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	if visual_input_open(t, &s, scenario) != .Ok
	{
		return .Invalid_Data;
	}
	baseline, initial := visual_input_observe(t, &s, visual_input_live(&s));
	if initial != .Ok
	{
		return initial;
	}
	intact: []observation.Fracture_Material = slice.clone(s.observation.fracture_materials[:]);
	defer delete(intact);
	random: u32 = seed;
	freed: f64;
	cleared, cleared_then_detonated: scene.Availability;
	misses, budget_failures, oom_failures, dispatch_matches: int;
	front_cut_steps, front_clears, front_clears_with_removals, front_intervals_without_pair: int;
	front, _ := s.owner.(^moving_front.Case);
	controls: [Visual_Input_Control]int;
	initial_tick: int = s.tick;
	prior_bodies: [dynamic]Visual_Input_Body;
	defer delete(prior_bodies);
	for attempt in 0 ..< VISUAL_INPUT_ATTEMPTS
	{
		if !testing.expectf(t, time.tick_since(started) <= VISUAL_INPUT_LIMIT, "%v seed=%08x action=%d exceeded input deadline", scenario, seed, attempt)
		{
			return .Invalid_Data;
		}
		random = visual_input_xorshift(random);
		previous: Visual_Input_Observation = visual_input_live(&s);
		resize(&prior_bodies, len(previous.tokens));
		for token, index in previous.tokens
		{
			geometry, route := destruction.session_geometry(previous.native, token);
			if !testing.expect_value(t, route, destruction.Session_Status.Ok)
			{
				return .Invalid_Data;
			}
			prior_bodies[index] = {token, previous.bodies[index], geometry.mass};
		}
		untouched: Visual_Untouched_Pair;
		defer visual_untouched_pair_release(&untouched);
		if front == nil && !testing.expectf(t, visual_input_capture_untouched(t, previous, nil, &untouched) == .Ok,
			"%v seed=%08x action=%d sample=%08x missing protected pair before dispatch", scenario, seed, attempt, random)
		{
			return .Invalid_Data;
		}
		control, ray, result := visual_input_action(&s, attempt, random);
		controls[control] += 1;
		if control == .Detonate && result == .Ok && cleared == .Available && visual_input_live(&s).completed > previous.completed
		{
			cleared_then_detonated, witness.cleared_then_detonated = .Available, .Available;
		}
		#partial switch result
		{
		case .End: misses += 1;
		case .Budget_Exceeded: budget_failures += 1;
		case .Out_Of_Memory: oom_failures += 1;
		}
		stop: assets.Fracture_Stop = scenarios.session_showcase_stop(&s);
		if !testing.expectf(t, (result == .Ok || result == .End || result == .Budget_Exceeded || result == .Out_Of_Memory) &&
			s.state != .Failed && s.state != .Cleanup_Blocked,
			"%v seed=%08x action=%d control=%v ray=%v sample=%08x status=%v native stop=%v state=%v", scenario, seed, attempt, control, ray, random, result, stop, s.state)
		{
			return .Invalid_Data;
		}
		after: Visual_Input_Observation = visual_input_live(&s);
		front_pair: physics.Status;
		if front != nil
		{
			front_pair = visual_input_capture_untouched(t, after, front, &untouched);
			if !testing.expectf(t, front_pair == .Ok || front_pair == .Not_Found,
				"Front seed=%08x action=%d control=%v ray=%v sample=%08x head=%g snapshot=%v",
				seed, attempt, control, ray, random, front.front_position, front_pair)
			{
				return .Invalid_Data;
			}
			if front_pair == .Not_Found
			{
				front_intervals_without_pair += 1;
			}
		}
		else
		{
			if !testing.expectf(t, visual_untouched_pair_match(t, after.native, after.tokens, &untouched) == .Ok,
				"%v seed=%08x action=%d control=%v ray=%v sample=%08x status=%v untouched origins=%v/%v",
				scenario, seed, attempt, control, ray, random, result, untouched.members[0].origin, untouched.members[1].origin)
			{
				return .Invalid_Data;
			}
			dispatch_matches += 1;
		}
		completed: int = after.completed;
		for step in 0 ..< VISUAL_INPUT_STEPS
		{
			s.state = .Paused if attempt%4 == 0 && step == 0 else .Running;
			status: scene.Status = scenarios.session_step(&s, {mode=.Live});
			if !testing.expectf(t, status == .Ok, "%v seed=%08x action=%d step=%d ray=%v status=%v", scenario, seed, attempt, step, ray, status)
			{
				return status;
			}
			if front != nil && front.operation_count > completed
			{
				if !testing.expectf(t, front_pair == .Ok &&
					visual_untouched_pair_match(t, &front.session, front.tokens[:front.token_count], &untouched, &front.world) == .Ok,
					"Front seed=%08x action=%d control=%v sample=%08x step=%d tick=%d cuts=%d..%d head=%g snapshot=%v origins=%v/%v",
					seed, attempt, control, random, step, s.tick, completed, front.operation_count, front.front_position, front_pair,
					untouched.members[0].origin, untouched.members[1].origin)
				{
					return .Invalid_Data;
				}
				front_cut_steps += 1;
				completed = front.operation_count;
			}
		}
		if attempt%8 == 7
		{
			status: scene.Status = scenarios.session_showcase_clear_rubble(&s, max(u64), nil);
			if !testing.expectf(t, status == .Ok || status == .Budget_Exceeded, "%v seed=%08x action=%d Clear status=%v", scenario, seed, attempt, status)
			{
				return status;
			}
			if status == .Ok
			{
				removed: assets.Fracture_Clear = scenarios.session_showcase_clear_result(&s);
				freed += f64(removed.mass);
				if front != nil
				{
					if !testing.expectf(t, front_pair == .Ok &&
						visual_untouched_pair_match(t, &front.session, front.tokens[:front.token_count], &untouched, &front.world) == .Ok,
						"Front seed=%08x action=%d control=%v sample=%08x tick=%d cleared=%d head=%g snapshot=%v origins=%v/%v",
						seed, attempt, control, random, s.tick, removed.count, front.front_position, front_pair,
						untouched.members[0].origin, untouched.members[1].origin)
					{
						return .Invalid_Data;
					}
					front_clears += 1;
					if removed.count > 0
					{
						front_clears_with_removals += 1;
					}
				}
				if removed.count > 0
				{
					cleared = .Available;
				}
			}
		}
		live: Visual_Input_Observation = visual_input_live(&s);
		mass, observed := visual_input_observe(t, &s, live);
		if observed != .Ok || !testing.expectf(t, abs(mass+freed-baseline) <= 1e-4*max(1, baseline),
			"%v seed=%08x action=%d fracture/clear mass active=%.9g cleared=%.9g initial=%.9g", scenario, seed, attempt, mass, freed, baseline)
		{
			return .Invalid_Data;
		}
		for prior in prior_bodies
		{
			handle, route := destruction.session_body(live.native, prior.token);
			if route == .Stale
			{
				_, stale_geometry := destruction.session_geometry(live.native, prior.token);
				if !testing.expect_value(t, stale_geometry, destruction.Session_Status.Stale)
				{
					return .Invalid_Data;
				}
				continue;
			}
			geometry, geometry_status := destruction.session_geometry(live.native, prior.token);
			if !testing.expect_value(t, route, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, geometry_status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, handle, prior.handle) || !testing.expect_value(t, geometry.mass, prior.mass)
			{
				return .Invalid_Data;
			}
		}
		if live.completed != previous.completed || attempt == 0
		{
			visual_compare_showcase_hulls(t, &s, .First_Chip if live.completed > 0 else .Initial, intact);
		}
	}
	live: Visual_Input_Observation = visual_input_live(&s);
	if live.completed > 0 && live.loose > 0
	{
		witness.continued = .Available;
	}
	ticks: int = s.tick-initial_tick;
	testing.expect_value(t, ticks, VISUAL_INPUT_STEPS*VISUAL_INPUT_ATTEMPTS);
	if front != nil
	{
		testing.expectf(t, front_cut_steps > 0 && front_clears_with_removals > 0,
			"Front seed=%08x compared protected material across %d cut steps and %d Clears with removals",
			seed, front_cut_steps, front_clears_with_removals);
	}
	fmt.printfln("showcase=%v seed=%08x controls=%v physics_ticks=%d idle_intervals=0 dispatch_matches=%d front_cut_step_matches=%d front_clear_matches=%d front_clear_removal_matches=%d front_intervals_without_pair=%d admitted=%d successful=%d loose=%d no_cut=%d numerical=%d returned_end=%d budget=%d oom=%d cleanup=0 removed_mass=%.6g clear_then_cut=%v",
		scenario, seed, controls, ticks, dispatch_matches, front_cut_steps, front_clears, front_clears_with_removals, front_intervals_without_pair,
		live.admitted, live.completed, live.loose, live.no_cuts,
		live.numerical_refusals, misses, budget_failures, oom_failures, freed, cleared_then_detonated);
	return .Ok;
}

visual_input_plain_failure_controls :: proc(t: ^testing.T) -> scene.Status
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, physics.world_description_default()), physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	context_owner: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&context_owner, context.allocator, 4096), physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&context_owner), physics.Status.Ok);
	points: [8]physics.Vector3 = {
		{-1, -1, -1}, {1, -1, -1}, {-1, 1, -1}, {1, 1, -1},
		{-1, -1, 1}, {1, -1, 1}, {-1, 1, 1}, {1, 1, 1},
	};
	hull, hull_status := cooking.cook_hull(&context_owner, points[:]);
	if !testing.expect_value(t, hull_status, physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	defer testing.expect_value(t, cooking.cooked_hull_destroy(&hull), physics.Status.Ok);
	shape, shape_status := cooking.cooked_hull_import(&world, &hull);
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	// the parent's finite inverse mass cannot remain finite after bisection
	inertia: physics.Body_Inertia = {inverse_mass=core_math.F32_MAX, inverse_inertia_tensor={xx=1, yy=1, zz=1}};
	body, body_status := physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose()));
	if !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	native: destruction.Session;
	description: destruction.Session_Description = {world=&world, allocator=context.allocator,
		worker_count=1, jobs_per_worker=4, bytes_per_worker=1<<20};
	if !testing.expect_value(t, destruction.session_init(&native, description), destruction.Session_Status.Ok)
	{
		return .Invalid_Data;
	}
	defer testing.expect_value(t, destruction.session_destroy(&native), destruction.Session_Status.Ok);
	token, registered := destruction.session_register(&native,
		{geometry=&hull, body=body, ownership=.Borrowed, material=physics.material_default()});
	if !testing.expect_value(t, registered, destruction.Session_Status.Ok)
	{
		return .Invalid_Data;
	}
	states: [2]destruction.Fracture_Job_State = {.Failed, .Cancelled};
	for expected, index in states
	{
		sequence, submitted := destruction.session_submit_cut(&native, token, {normal={1, 0, 0}},
			u64(index+1), {points=128, faces=64, indices=384, cut_depth=2, fragments=2,
			output_bytes=128<<10, working_bytes=256<<10});
		if !testing.expect_value(t, submitted, destruction.Session_Status.Ok)
		{
			return .Invalid_Data;
		}
		if expected == .Cancelled &&
			!testing.expect_value(t, destruction.session_cancel(&native, token), destruction.Session_Status.Ok)
		{
			return .Invalid_Data;
		}
		if !testing.expect_value(t, destruction.session_execute(&native, .Caller), destruction.Session_Status.Ok)
		{
			return .Invalid_Data;
		}
		changed, committed := destruction.session_commit(&native, 1);
		if !testing.expect_value(t, committed, destruction.Session_Status.Ok) || !testing.expect_value(t, changed, 1)
		{
			return .Invalid_Data;
		}
		change: destruction.Session_Change = destruction.session_changes(&native)[0];
		testing.expect_value(t, change.sequence, sequence);
		testing.expect_value(t, change.operation, destruction.Session_Operation.Cut);
		testing.expect_value(t, change.publication.state, expected);
		testing.expect_value(t, change.cut_status, destruction.Runtime_Cut_Status.No_Cut);
		testing.expect_value(t, len(change.children), 0);
		if expected == .Failed
		{
			testing.expect_value(t, change.publication.status, destruction.Fracture_Job_Status.Cooking_Failed);
			testing.expect_value(t, change.cook_status, physics.Status.Invalid_Description);
			testing.expect_value(t, change.cook_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
		}
		testing.expect_value(t, destruction.session_change_outcome(change), cooking.Cut_Outcome.Failed);
		testing.expect_value(t, assets.fracture_publication_status(change), physics.Status.Invalid_Description);
		if !testing.expect_value(t, destruction.session_acknowledge_changes(&native), destruction.Session_Status.Ok)
		{
			return .Invalid_Data;
		}
		retained, retained_status := destruction.session_body(&native, token);
		testing.expect_value(t, retained_status, destruction.Session_Status.Ok);
		testing.expect_value(t, retained, body);
	}
	return .Ok;
}
