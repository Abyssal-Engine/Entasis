#+test
package physics_viewer

import "base:intrinsics"
import "core:fmt"
import "core:mem"
import "core:slice"
import "core:testing"
import destruction "entasis:destruction"
import physics "entasis:physics"
import box_pile_batch "entasis_examples:api/box_pile_batch"
import blast_cover "entasis_examples:showcases/destruction_blast_cover"
import moving_front "entasis_examples:showcases/destruction_moving_front"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"
import assets "entasis_examples:showcases/destruction_assets"
import observation "entasis_tools:physics/observation"
import showcase_art "entasis_tools:physics/presentation"
import scenarios "entasis_tools:physics/scenarios"
import scene "entasis_tools:physics/scene"

@(test)
showcase_test_failed_actions_and_reset :: proc(t: ^testing.T)
{
	for scenario in ([3]scenarios.Scenario{.Destruction_Blast_Cover, .Destruction_Moving_Front, .Destruction_Precision_Breach})
	{
		recipe: scenarios.Recipe;
		status: scene.Status;
		recipe, status = scenarios.recipe_admit(scenario, nil, input=.Live);
		v: Viewer = {budget=scene.DEFAULT_BUDGET};
		defer testing.expect_value(t, close_content(&v), scene.Status.Ok);
		_, admitted := admit_live(&v, recipe, .Replace);
		if !testing.expect_value(t, status, scene.Status.Ok) ||
			!testing.expect_value(t, admitted, scene.Status.Ok)
		{
			return;
		}
		s: ^scenarios.Session = v.admitting_live;
		v.live, v.admitting_live = s, nil;
		v.mode, v.count = .Live, 1;
		v.cursor = {count=scenarios.session_frame_count(s), playback=.Paused};
		presentation: showcase_art.Showcase = .Blast_Cover if scenario == .Destruction_Blast_Cover else
			.Moving_Front if scenario == .Destruction_Moving_Front else .Precision_Breach;
		showcase_test_headless_pane(t, &v, s, presentation);
		v.cursor.playback = .Paused;
		v.budget = viewer_content_bytes(&v)-1;
		v.ui.status = viewer_live_publish(&v, .Ok);
		if !testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded) ||
			!testing.expect_value(t, s.state, scenarios.Session_State.Failed)
		{
			return;
		}
		frame: ^scene.Frame = &s.observation.packet.frame;
		retained_frame: scene.Frame = frame^;
		retained_metrics: []scene.Metric = make([]scene.Metric, len(frame.metrics));
		defer delete(retained_metrics);
		intrinsics.mem_copy_non_overlapping(raw_data(retained_metrics), raw_data(frame.metrics[:]), len(retained_metrics)*size_of(scene.Metric));
		retained_pane: Pane = v.panes[0];
		required, available: u64 = v.required_bytes, v.available_bytes;
		cursor: scene.Cursor = v.cursor;
		v.budget = viewer_content_bytes(&v);
		// failed admission returns before the real button owner reaches raygui
		destruction_showcase_actions(&v, {});
		testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
		testing.expect_value(t, transport_play_pause(&v), scene.Status.Budget_Exceeded);
		testing.expect_value(t, select_frame(&v, 1), scene.Status.Budget_Exceeded);
		testing.expect_value(t, v.required_bytes, required);
		testing.expect_value(t, v.available_bytes, available);
		testing.expect_value(t, v.cursor, cursor);
		ground_ray: physics.Ray = physics.ray({-4, 6, -1}, {0, -1, 0}, 20);
		breach_ray: physics.Ray = precision_breach.case_target_ray();
		#partial switch owner in s.owner
		{
		case ^blast_cover.Case:
			charge: physics.Vector3 = owner.charge;
			testing.expect_value(t, scenarios.session_blast_place(s, ground_ray), scene.Status.Invalid_Data);
			testing.expect_value(t, scenarios.session_blast_strength(s, 32), scene.Status.Invalid_Data);
			testing.expect_value(t, scenarios.session_blast_detonate(s), scene.Status.Invalid_Data);
			testing.expect_value(t, owner.charge, charge);
			testing.expect_value(t, owner.strength, f32(20));
			testing.expect_value(t, owner.operation_count, 0);
			testing.expect_value(t, owner.topology_revision, u32(0));
		case ^moving_front.Case:
			head, head_status := physics.body_get(&owner.world, owner.head_body);
			testing.expect_value(t, head_status, physics.Status.Ok);
			testing.expect_value(t, scenarios.session_front_place(s, ground_ray), scene.Status.Invalid_Data);
			testing.expect_value(t, scenarios.session_moving_front_action(s, .Start), scene.Status.Invalid_Data);
			testing.expect_value(t, scenarios.session_moving_front_action(s, .Reverse), scene.Status.Invalid_Data);
			testing.expect_value(t, scenarios.session_moving_front_action(s, .Pause), scene.Status.Invalid_Data);
			testing.expect_value(t, owner.front_position, head.pose.position.x);
			testing.expect_value(t, owner.member_fracture_count, 0);
			testing.expect_value(t, owner.front_direction, i32(1));
			testing.expect_value(t, owner.front_motion, moving_front.Front_Motion.Paused);
		case ^precision_breach.Case:
			handle: physics.Body_Handle = owner.probe_body;
			probe, probe_status := physics.body_get(&owner.world, handle);
			testing.expect_value(t, probe_status, physics.Status.Ok);
			testing.expect_value(t, destruction_showcase_action(&v, .Precision_Breach, 0), scene.Status.Invalid_Data);
			testing.expect_value(t, scenarios.session_breach_hit(s, breach_ray), scene.Status.Invalid_Data);
			testing.expect_value(t, owner.probe_body, handle);
			after, after_status := physics.body_get(&owner.world, handle);
			testing.expect_value(t, after_status, physics.Status.Ok);
			testing.expect_value(t, after.pose, probe.pose);
			testing.expect_value(t, after.velocity, probe.velocity);
			testing.expect_value(t, owner.probe_launch_count, 0);
			testing.expect_value(t, owner.member_fracture_count, 0);
			testing.expect_value(t, owner.loose_recut_count, 0);
			testing.expect_value(t, owner.operation_count, 0);
		}
		testing.expect_value(t, s.state, scenarios.Session_State.Failed);
		testing.expect_value(t, mem.compare_ptrs(frame, &retained_frame, size_of(scene.Frame)), 0);
		testing.expect(t, slice.equal(frame.metrics[:], retained_metrics));
		testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &retained_pane, size_of(Pane)), 0);
		v.budget = scene.DEFAULT_BUDGET;
		showcase_test_reset_admission(t, &v, recipe);
	}
}

@(test)
showcase_test_front_start_refusal :: proc(t: ^testing.T)
{
	recipe, admitted := scenarios.recipe_admit(.Destruction_Moving_Front, nil, workers=1, input=.Live);
	s: scenarios.Session;
	if !testing.expect_value(t, admitted, scene.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_create(&s, recipe, definition_retention=.Current), scene.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	owner: ^moving_front.Case = s.owner.(^moving_front.Case);
	before, read := physics.body_get(&owner.world, owner.head_body);
	denial: scenarios.Step_Budget_Denial;
	if !testing.expect_value(t, read, physics.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_moving_front_action(&s, .Start, 0, &denial), scene.Status.Budget_Exceeded)
	{
		return;
	}
	held, held_status := physics.body_get(&owner.world, owner.head_body);
	testing.expect_value(t, held_status, physics.Status.Ok);
	testing.expect_value(t, denial.scope, scenarios.Step_Budget_Scope.Shared);
	testing.expect(t, denial.required > denial.available);
	testing.expect_value(t, owner.front_motion, moving_front.Front_Motion.Paused);
	testing.expect_value(t, owner.drive, physics.constraint_handle_invalid());
	testing.expect_value(t, held, before);
	testing.expect_value(t, owner.tick, u64(0));
	if !testing.expect_value(t, scenarios.session_moving_front_action(&s, .Start), scene.Status.Ok)
	{
		return;
	}
	drive: physics.Constraint_Handle = owner.drive;
	if !testing.expect_value(t, scenarios.session_moving_front_action(&s, .Start, 0, &denial), scene.Status.Ok) ||
		!testing.expect_value(t, owner.drive, drive) ||
		!testing.expect_value(t, scenarios.session_step(&s, {mode=.Live}), scene.Status.Ok)
	{
		return;
	}
	solved, solved_status := physics.body_get(&owner.world, owner.head_body);
	testing.expect_value(t, solved_status, physics.Status.Ok);
	testing.expect(t, solved.pose.position.x > before.pose.position.x);
	testing.expect_value(t, owner.front_position, solved.pose.position.x);
	packet: ^scene.Scene_Packet = &s.observation.packet;
	poses, metrics: int;
	for id, index in packet.frame.ids
	{
		entity: scene.Entity = packet.entities[id];
		if entity.kind == .Body && entity.source_handle == owner.head_body.value
		{
			testing.expect_value(t, packet.frame.poses[index], observation.copy_pose(solved.pose));
			poses += 1;
		}
	}
	for metric in packet.frame.metrics
	{
		if metric.kind == .Front_Position
		{
			testing.expect_value(t, metric.value, f64(solved.pose.position.x));
			metrics += 1;
		}
	}
	testing.expect_value(t, poses, 1);
	testing.expect_value(t, metrics, 1);
}

@(test)
showcase_test_healthy_replacement :: proc(t: ^testing.T)
{
	recipe, admitted := scenarios.recipe_admit(.Destruction_Precision_Breach, nil, workers=1, input=.Live);
	bridge, bridge_status := scenarios.recipe_admit(.Destruction_Connectivity, nil, workers=1, input=.Live);
	if !testing.expect_value(t, admitted, scene.Status.Ok) || !testing.expect_value(t, bridge_status, scene.Status.Ok)
	{
		return;
	}
	fresh_cap, fresh_available: u64;
	fresh_refusal: scenarios.Step_Budget_Denial;
	for arm in 0 ..< 3
	{
		v: Viewer = {budget=scene.DEFAULT_BUDGET};
		v.ui.visible_runs = make([]int, 512);
		defer delete(v.ui.visible_runs);
		defer testing.expect_value(t, close_content(&v), scene.Status.Ok);
		surviving: u64 = viewer_content_bytes(&v);
		if arm > 0
		{
			predecessor := recipe if arm == 1 else bridge;
			available, status := admit_live(&v, predecessor, .Replace);
			if !testing.expect_value(t, status, scene.Status.Ok) ||
				!testing.expect_value(t, replace_live_session(&v, available), scene.Status.Ok)
			{
				return;
			}
			showcase_test_headless_pane(t, &v, v.live, .Precision_Breach if arm == 1 else .Connectivity);
		}
		held: u64 = viewer_content_bytes(&v);
		available, status := admit_live(&v, recipe, .Reset if arm == 1 else .Replace);
		if !testing.expect_value(t, status, scene.Status.Ok) || !testing.expect_value(t, available, v.budget-held)
		{
			return;
		}
		staged_cap: u64 = v.admitting_live.showcase_native_budget;
		if !testing.expect_value(t, replace_live_session(&v, available), scene.Status.Ok)
		{
			return;
		}
		s: ^scenarios.Session = v.live;
		showcase_test_headless_pane(t, &v, s, .Precision_Breach);
		full := scenarios.session_showcase_backing(s);
		if arm == 0
		{
			fresh_cap, fresh_available = s.showcase_native_budget, full.available;
		}
		else
		{
			testing.expect(t, held-surviving > 64<<20);
			testing.expect_value(t, staged_cap+held-surviving, fresh_cap);
		}
		testing.expect_value(t, s.showcase_native_budget, fresh_cap);
		testing.expect_value(t, full.available, fresh_available);
		denial: scenarios.Step_Budget_Denial;
		ray: physics.Ray = precision_breach.case_target_ray();
		if !testing.expect_value(t, scenarios.session_breach_hit(s, ray, 0, &denial), scene.Status.Budget_Exceeded)
		{
			return;
		}
		if arm == 0
		{
			fresh_refusal = denial;
		}
		testing.expect_value(t, denial, fresh_refusal);
		testing.expect_value(t, denial.scope, scenarios.Step_Budget_Scope.Shared);
		testing.expect(t, denial.required > denial.available);
		spare: u64;
		if !testing.expect_value(t, viewer_live_observation_budget(&v, &spare), scene.Status.Ok) ||
			!testing.expect_value(t, scenarios.session_breach_hit(s, ray, spare), scene.Status.Ok)
		{
			return;
		}
		fmt.printfln("SHOWCASE_REPLACEMENT arm=%d released=%d staged_cap=%d native_cap=%d available=%d refused_required=%d refused_available=%d",
			arm, held-surviving, staged_cap, s.showcase_native_budget, full.available, denial.required, denial.available);
	}
}

@(test)
showcase_test_breach_unclassified_failure :: proc(t: ^testing.T)
{
	recipe, status := scenarios.recipe_admit(.Destruction_Precision_Breach, nil, input=.Live, workers=1);
	s: scenarios.Session;
	if !testing.expect_value(t, status, scene.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_create(&s, recipe), scene.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	v: Viewer = {budget=scene.DEFAULT_BUDGET};
	showcase_test_headless_pane(t, &v, &s, .Precision_Breach);
	defer scene.packet_destroy(&v.panes[0].live_display);
	owner: ^precision_breach.Case = s.owner.(^precision_breach.Case);
	owner.stop = .Material_Limit;
	testing.expect_value(t, showcase_status_text(&v), "This cut reached the 8 cm fragment limit");
	v.ui.status = .End;
	testing.expect_value(t, showcase_status_text(&v), "This cut reached the 8 cm fragment limit");
	v.ui.status = .Invalid_Data;
	testing.expect_value(t, showcase_status_text(&v), "Invalid_Data");
	v.ui.status = .Ok;
	parent, resolved := destruction.session_resolve(&owner.session, owner.tokens[0]);
	if !testing.expect_value(t, resolved, destruction.Session_Status.Ok)
	{
		return;
	}
	// the request reaches real bond layout and rejects a malformed input ring
	interface: ^destruction.Bond_Interface = &parent.cluster.interfaces.memory[0];
	original: []physics.Vector3 = interface.vertices;
	interface.vertices = original[:2];
	v.ui.status = destruction_showcase_pick(&v, precision_breach.case_target_ray(), v.panes[0].camera);
	interface.vertices = original;
	testing.expect_value(t, v.ui.status, scene.Status.Invalid_Data);
	testing.expect_value(t, showcase_status_text(&v), "Invalid_Data");
	testing.expect_value(t, owner.session.sequence, u64(1));
	testing.expect_value(t, owner.topology_revision, u32(0));
	testing.expect_value(t, owner.stop, assets.Fracture_Stop.None);
	testing.expect(t, !destruction.session_has_outstanding_requests(&owner.session));
}

@(test)
showcase_test_clean_decline_clear_then_publish :: proc(t: ^testing.T)
{
	recipe, route := scenarios.recipe_admit(.Destruction_Precision_Breach, nil, input=.Live, workers=1);
	s: scenarios.Session;
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	if !testing.expect_value(t, route, scene.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_create(&s, recipe, definition_retention=.Current), scene.Status.Ok)
	{
		return;
	}
	owner: ^precision_breach.Case = s.owner.(^precision_breach.Case);
	native_budget: u64 = s.showcase_native_budget;
	s.showcase_native_budget = owner.allocator.retained;
	denial: scenarios.Step_Budget_Denial;
	ray: physics.Ray = precision_breach.case_target_ray();
	root: destruction.Fracture_Token = owner.tokens[0];
	body, body_status := destruction.session_body(&owner.session, root);
	before, before_status := physics.body_get(&owner.world, body);
	revision: u32 = owner.topology_revision;
	if !testing.expect_value(t, body_status, destruction.Session_Status.Ok) || !testing.expect_value(t, before_status, physics.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_breach_hit(&s, ray, denial=&denial), scene.Status.Budget_Exceeded)
	{
		return;
	}
	after, after_status := physics.body_get(&owner.world, body);
	testing.expect_value(t, after_status, physics.Status.Ok);
	testing.expect_value(t, after, before);
	testing.expect_value(t, denial.scope, scenarios.Step_Budget_Scope.Native);
	testing.expect(t, denial.required > denial.available);
	testing.expect_value(t, s.state, scenarios.Session_State.Paused);
	testing.expect_value(t, owner.topology_revision, revision);
	testing.expect(t, !destruction.session_has_outstanding_requests(&owner.session));
	s.showcase_native_budget = native_budget;
	if !testing.expect_value(t, scenarios.session_showcase_clear_rubble(&s, max(u64), nil), scene.Status.Ok) ||
		!testing.expect_value(t, owner.clear.count, 0) ||
		!testing.expect_value(t, scenarios.session_breach_hit(&s, ray), scene.Status.Ok)
	{
		return;
	}
	testing.expect(t, owner.topology_revision > revision && owner.last_action_chips >= 3);
	testing.expect_value(t, s.showcase_revision, owner.topology_revision);
	testing.expect(t, !destruction.session_has_outstanding_requests(&owner.session));
}

@(test)
showcase_test_refused_reset_admission :: proc(t: ^testing.T)
{
	recipe, recipe_status := scenarios.recipe_admit(.Destruction_Precision_Breach, nil, frames=240, workers=2);
	if !testing.expect_value(t, recipe_status, scene.Status.Ok)
	{
		return;
	}
	v: Viewer = {budget=scene.DEFAULT_BUDGET};
	defer testing.expect_value(t, close_content(&v), scene.Status.Ok);
	_, admitted := admit_live(&v, recipe, .Replace);
	if !testing.expect_value(t, admitted, scene.Status.Ok)
	{
		return;
	}
	v.live, v.admitting_live = v.admitting_live, nil;
	v.mode, v.count = .Live, 1;
	v.panes[0].cached = .Available;
	select_example_catalog(&v, recipe.scenario);
	selected: i32 = v.ui.catalog_selected[1];
	testing.expect(t, selected >= 0);
	retained: ^scenarios.Session = v.live;
	pane: Pane = v.panes[0];
	v.budget = viewer_content_bytes(&v);
	v.ui.status = open_live(&v, recipe);
	testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
	testing.expect_value(t, v.available_bytes, u64(0));
	testing.expect_value(t, v.ui.catalog_selected[1], selected);
	testing.expect_value(t, v.live, retained);
	testing.expect(t, v.admitting_live == nil);
	testing.expect_value(t, v.mode, Mode.Live);
	testing.expect_value(t, v.count, 1);
	testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &pane, size_of(Pane)), 0);

	v.budget = 1;
	v.ui.status = viewer_live_publish(&v, .Ok);
	testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
	testing.expect_value(t, v.live.state, scenarios.Session_State.Failed);
	v.ui.status = transport_reset(&v);
	testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
	testing.expect_value(t, v.required_bytes, u64(size_of(scenarios.Session)-size_of(physics.Buffer_Pool)+size_of(precision_breach.Case)));
	testing.expect_value(t, v.available_bytes, u64(1));
	testing.expect_value(t, v.budget_scope, scenarios.Step_Budget_Scope.None);
	testing.expect(t, v.live == nil && v.admitting_live == nil);
	testing.expect_value(t, v.mode, Mode.Browser);
	testing.expect_value(t, v.count, 0);
	testing.expect_value(t, v.ui.catalog_selected[1], i32(-1));

	required, available: u64 = v.required_bytes, v.available_bytes;
	scope: scenarios.Step_Budget_Scope = v.budget_scope;
	v.ui.catalog_selected[1] = selected;
	v.ui.status = open_live(&v, recipe);
	testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
	testing.expect_value(t, v.required_bytes, required);
	testing.expect_value(t, v.available_bytes, available);
	testing.expect_value(t, v.budget_scope, scope);
	testing.expect(t, v.live == nil && v.admitting_live == nil);
	testing.expect_value(t, v.mode, Mode.Browser);
	testing.expect_value(t, v.count, 0);
	testing.expect_value(t, v.ui.catalog_selected[1], i32(-1));
}

@(test)
showcase_test_refused_workspace_switch :: proc(t: ^testing.T)
{
	matching: [2]scenarios.Scenario = {.Falling_Box, .Box_Pile_Batch};
	recipe, recipe_status := viewer_example_recipe(matching[0]);
	if !testing.expect_value(t, recipe_status, scene.Status.Ok)
	{
		return;
	}
	v: Viewer = {budget=scene.DEFAULT_BUDGET};
	defer testing.expect_value(t, close_content(&v), scene.Status.Ok);
	_, admitted := admit_live(&v, recipe, .Replace);
	if !testing.expect_value(t, admitted, scene.Status.Ok)
	{
		return;
	}
	v.live, v.admitting_live = v.admitting_live, nil;
	v.mode, v.count = .Live, 1;
	v.cursor = {count=scenarios.session_frame_count(v.live), playback=.Running, speed=3};
	v.panes[0].policy = showcase_policy(.Standard);
	v.panes[0].cached = .Available;
	v.panes[0].renderer.geometry_count = len(v.live.observation.packet.geometries);
	v.panes[0].renderer.entity_count = len(v.live.observation.packet.entities);
	select_example_catalog(&v, matching[0]);
	selected: i32 = v.ui.catalog_selected[1];
	testing.expect_value(t, selected, i32(0));
	testing.expect_value(t, viewer_showcase(&v), scene.Availability.Unavailable);
	retained: ^scenarios.Session = v.live;
	pane: Pane = v.panes[0];
	cursor: scene.Cursor = v.cursor;
	held: u64 = viewer_content_bytes(&v);
	required: u64 = size_of(scenarios.Session)-size_of(physics.Buffer_Pool)+size_of(box_pile_batch.Case);
	for available: u64 = 0; available <= 1; available += 1
	{
		v.budget = held+available;
		if available != 0
		{
			ui_catalog_select_example(&v, matching[:], v.ui.catalog_selected[1]);
			testing.expect_value(t, ui_workspace_display_status(&v.ui), scene.Status.Budget_Exceeded);
			testing.expect_value(t, v.required_bytes, required);
			testing.expect_value(t, v.available_bytes, u64(0));
		}
		previous: i32 = v.ui.catalog_selected[1];
		v.ui.catalog_selected[1] = 1;
		ui_catalog_select_example(&v, matching[:], previous);
		testing.expect_value(t, v.ui.status, scene.Status.Ok);
		testing.expect_value(t, ui_workspace_display_status(&v.ui), scene.Status.Budget_Exceeded);
		testing.expect_value(t, v.required_bytes, required);
		testing.expect_value(t, v.available_bytes, available);
		testing.expect_value(t, v.budget_scope, scenarios.Step_Budget_Scope.None);
		testing.expect_value(t, v.ui.catalog_selected[1], selected);
		testing.expect_value(t, v.live, retained);
		testing.expect(t, v.admitting_live == nil);
		testing.expect_value(t, v.mode, Mode.Live);
		testing.expect_value(t, v.count, 1);
		testing.expect_value(t, v.cursor, cursor);
		testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &pane, size_of(Pane)), 0);
	}
	v.budget = scene.DEFAULT_BUDGET;
	interval: f64 = playback_interval(&v);
	for refusal in ([2]scene.Status{.Budget_Exceeded, .Out_Of_Memory})
	{
		if refusal == .Out_Of_Memory
		{
			pane = v.panes[0];
			cursor = v.cursor;
			viewport_owner: ^scene.Status = &v.panes[0].target_request.status;
			v.ui.viewport_status_owner = viewport_owner;
			previous: i32 = v.ui.catalog_selected[1];
			v.ui.catalog_selected[1] = 1;
			{
				context.allocator = mem.nil_allocator();
				ui_catalog_select_example(&v, matching[:], previous);
			}
			testing.expect_value(t, v.ui.status, scene.Status.Ok);
			testing.expect_value(t, ui_workspace_display_status(&v.ui), refusal);
			testing.expect_value(t, v.ui.viewport_status_owner, viewport_owner);
			testing.expect_value(t, v.ui.catalog_selected[1], selected);
			testing.expect_value(t, v.live, retained);
			testing.expect(t, v.admitting_live == nil);
			testing.expect_value(t, v.mode, Mode.Live);
			testing.expect_value(t, v.count, 1);
			testing.expect_value(t, v.cursor, cursor);
			testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &pane, size_of(Pane)), 0);
		}
		initial_tick: int = v.live.tick;
		for steps in 0 ..= 1
		{
			v.ui.status = transport_advance(&v, interval*0.5, v.ui.status);
			testing.expect_value(t, v.ui.status, scene.Status.Ok);
			testing.expect_value(t, v.cursor.playback, scene.Playback.Running);
			testing.expect_value(t, v.cursor.index, initial_tick+steps);
			testing.expect_value(t, v.live.tick, initial_tick+steps);
			testing.expect_value(t, v.ui.catalog_selected[1], selected);
			testing.expect_value(t, v.live, retained);
			testing.expect_value(t, ui_workspace_display_status(&v.ui), refusal);
			testing.expect_value(t, v.required_bytes, required);
			testing.expect_value(t, v.available_bytes, u64(1));
		}
	}
	v.budget = viewer_content_bytes(&v)-1;
	v.ui.status = transport_advance(&v, interval, v.ui.status);
	testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
	testing.expect_value(t, ui_workspace_display_status(&v.ui), scene.Status.Budget_Exceeded);
	testing.expect_value(t, v.budget_scope, scenarios.Step_Budget_Scope.Shared);
	testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
	testing.expect_value(t, v.live.tick, 2);
	v.ui.status = select_frame(&v, -1);
	testing.expect_value(t, ui_workspace_display_status(&v.ui), scene.Status.Invalid_Data);
	testing.expect_value(t, close_content(&v), scene.Status.Ok);
	testing.expect_value(t, v.ui.example_open_status, scene.Status.Ok);
}

showcase_test_reset_admission :: proc(t: ^testing.T, v: ^Viewer, recipe: scenarios.Recipe)
{
	budget: u64 = v.budget;
	// exercise the production Reset through CPU admission. the desktop case
	// owns renderer creation and display of the replacement
	_, status := admit_live(v, recipe, .Reset);
	if !testing.expect_value(t, status, scene.Status.Ok) || !testing.expect(t, v.admitting_live != nil)
	{
		return;
	}
	testing.expect(t, v.live == nil);
	testing.expect_value(t, v.mode, Mode.Browser);
	testing.expect_value(t, v.ui.catalog_selected[1], i32(-1));
	testing.expect_value(t, v.panes[0].cached, scene.Availability.Unavailable);
	testing.expect_value(t, v.budget, budget);
	testing.expect(t, viewer_content_bytes(v) <= budget);
	s: ^scenarios.Session = v.admitting_live;
	testing.expect_value(t, showcase_fracture_count(s), 0);
	testing.expect_value(t, scenarios.session_showcase_stop(s), scenarios.Showcase_Stop.None);
	testing.expect_value(t, s.observation.pending_bytes, u64(0));
	testing.expect_value(t, s.state, scenarios.Session_State.Paused);
	testing.expect_value(t, s.tick, 0);
	#partial switch owner in s.owner
	{
	case ^blast_cover.Case:
		testing.expect_value(t, owner.token_count, blast_cover.SOURCE_COUNT);
		testing.expect_value(t, owner.topology_revision, u32(0));
		testing.expect_value(t, owner.operation_count, 0);
		testing.expect_value(t, owner.strength, f32(20));
		testing.expect_value(t, scenarios.session_blast_place(s, physics.ray({-4, 6, -1}, {0, -1, 0}, 20)), scene.Status.Ok);
	case ^moving_front.Case:
		testing.expect_value(t, owner.token_count, 1);
		testing.expect_value(t, owner.topology_revision, u32(0));
		testing.expect_value(t, owner.front_motion, moving_front.Front_Motion.Paused);
		testing.expect_value(t, owner.front_direction, i32(1));
		testing.expect_value(t, scenarios.session_moving_front_action(s, .Start), scene.Status.Ok);
	case ^precision_breach.Case:
		testing.expect_value(t, owner.token_count, 1);
		testing.expect_value(t, owner.topology_revision, u32(0));
		testing.expect_value(t, owner.loose_recut_count, 0);
		testing.expect_value(t, owner.probe_launch_count, 0);
		handle: physics.Body_Handle = owner.probe_body;
		parked, parked_status := physics.body_get(&owner.world, handle);
		testing.expect_value(t, parked_status, physics.Status.Ok);
		testing.expect_value(t, parked.pose.position, precision_breach.PROBE_PARKED);
		testing.expect_value(t, parked.velocity, physics.Body_Velocity{});
		testing.expect_value(t, scenarios.session_breach_test_opening(s), scene.Status.Ok);
		testing.expect_value(t, owner.probe_body, handle);
		testing.expect_value(t, owner.probe_launch_count, 1);
	}
	testing.expect_value(t, s.step_timing.availability, scene.Availability.Available);
	testing.expect_value(t, s.step_timing.workers, i32(recipe.workers));
	if testing.expect_value(t, scenarios.session_step(s, {mode=.Live}), scene.Status.Ok)
	{
		testing.expect_value(t, s.step_timing.tick, s.tick);
		testing.expect(t, s.step_timing.physics_ns > 0);
	}
}
