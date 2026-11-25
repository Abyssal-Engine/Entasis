#+test
package physics_viewer

import "core:mem"
import "core:slice"
import "core:testing"
import physics "entasis:physics"
import blast_cover "entasis_examples:showcases/destruction_blast_cover"
import moving_front "entasis_examples:showcases/destruction_moving_front"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"
import observation "entasis_tools:physics/observation"
import showcase_art "entasis_tools:physics/presentation"
import scenarios "entasis_tools:physics/scenarios"
import scene "entasis_tools:physics/scene"

showcase_fracture_count :: proc(s: ^scenarios.Session) -> int
{
	#partial switch owner in s.owner
	{
	case ^blast_cover.Case: return owner.member_fracture_count;
	case ^moving_front.Case: return owner.member_fracture_count;
	case ^precision_breach.Case: return owner.member_fracture_count;
	}
	return 0;
}

showcase_test_live_body :: proc(s: ^scenarios.Session, handle: physics.Body_Handle) -> physics.Status
{
	world: ^physics.World;
	#partial switch owner in s.owner
	{
	case ^blast_cover.Case: world = &owner.world;
	case ^moving_front.Case: world = &owner.world;
	case ^precision_breach.Case: world = &owner.world;
	case: return .Invalid_Argument;
	}
	_, status := physics.body_get(world, handle);
	return status;
}

showcase_test_runtime_advance :: proc(s: ^scenarios.Session) -> scene.Status
{
	#partial switch s.recipe.scenario
	{
	case .Destruction_Blast_Cover: return scenarios.session_blast_detonate(s);
	case .Destruction_Moving_Front: return scenarios.session_step(s, {mode=.Live});
	case .Destruction_Precision_Breach: return scenarios.session_breach_hit(s, precision_breach.case_target_ray());
	}
	return .Unsupported;
}

showcase_test_runtime_control :: proc(t: ^testing.T, recipe: scenarios.Recipe) -> (int, u64, scene.Status)
{
	s: scenarios.Session;
	status: scene.Status = scenarios.session_create(&s, recipe, definition_retention=.Current);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return 0, 0, status;
	}
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	if recipe.scenario == .Destruction_Moving_Front
	{
		status = scenarios.session_moving_front_action(&s, .Start);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return 0, 0, status;
		}
	}
	for _ in 0 ..< 180
	{
		tick: int = s.tick;
		before: u64 = scenarios.session_showcase_storage_bytes(&s);
		status = showcase_test_runtime_advance(&s);
		if !testing.expectf(t, status == .Ok, "runtime control for %v at tick %d returned %v", recipe.scenario, tick, status)
		{
			return 0, 0, status;
		}
		if showcase_fracture_count(&s) > 0
		{
			return tick, scenarios.session_showcase_storage_bytes(&s)-before, .Ok;
		}
	}
	testing.expect(t, showcase_fracture_count(&s) > 0, "showcase did not fracture during the bounded control");
	return 0, 0, .Invalid_Data;
}

showcase_test_runtime_refusal :: proc(t: ^testing.T, recipe: scenarios.Recipe, first_tick: int,
	native_growth: u64, refusal: scenarios.Step_Budget_Scope)
{
	v: Viewer = {budget=scene.DEFAULT_BUDGET};
	defer testing.expect_value(t, close_content(&v), scene.Status.Ok);
	_, status := admit_live(&v, recipe, .Replace);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	s: ^scenarios.Session = v.admitting_live;
	v.live, v.admitting_live = s, nil;
	v.mode, v.count = .Live, 1;
	if recipe.scenario == .Destruction_Moving_Front
	{
		if !testing.expect_value(t, scenarios.session_moving_front_action(s, .Start), scene.Status.Ok)
		{
			return;
		}
		for s.tick < first_tick
		{
			if !testing.expect_value(t, scenarios.session_step(s, {mode=.Live}), scene.Status.Ok)
			{
				return;
			}
		}
	}
	if !testing.expect_value(t, showcase_fracture_count(s), 0)
	{
		return;
	}
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	presentation: showcase_art.Showcase = scene_presentation(catalog[recipe.scenario].id);
	showcase_test_headless_pane(t, &v, s, presentation);
	v.panes[0].renderer.bytes = 1<<20;
	v.cursor.accumulator = 0.01;
	p: ^scene.Scene_Packet = packet(&v, 0);
	retained: Pane = v.panes[0];
	frame: scene.Frame = p.frame;
	ids: []u32 = slice.clone(p.frame.ids[:]);
	defer delete(ids);
	poses: []scene.Pose = slice.clone(p.frame.poses[:]);
	defer delete(poses);
	metrics: []scene.Metric = slice.clone(p.frame.metrics[:]);
	defer delete(metrics);
	retained_tokens: []observation.Fracture_Body = slice.clone(s.observation.fracture_bodies[:]);
	defer delete(retained_tokens);
	observation_before: u64 = observation.observation_bytes(&s.observation);
	native_before: u64 = scenarios.session_showcase_storage_bytes(s);
	total: u64 = viewer_content_bytes(&v);
	initial_state: scenarios.Session_State = s.state;
	initial_cursor: scene.Cursor = v.cursor;
	switch refusal
	{
	case .Native:
		s.showcase_native_budget = native_before;
		v.budget = scene.DEFAULT_BUDGET;
	case .Shared:
		v.budget = total;
	case .Observation:
		s.observation.budget = observation_before;
	case .None:
		unreachable();
	}
	if refusal == .Observation
	{
		// a separately admitted native operation commits before the observation
		// owner requests space for its first new mesh
		status = viewer_live_publish(&v, showcase_test_runtime_advance(s));
	}
	else
	{
		#partial switch recipe.scenario
		{
		case .Destruction_Blast_Cover: status = destruction_showcase_action(&v, presentation, 0);
		case .Destruction_Moving_Front: status = select_frame(&v, first_tick+1);
		case .Destruction_Precision_Breach: status = destruction_showcase_pick(&v, precision_breach.case_target_ray(), v.panes[0].camera);
		case: return;
		}
	}
	if !testing.expectf(t, status == .Budget_Exceeded, "%v %v expected budget refusal, received %v", recipe.scenario, refusal, status)
	{
		return;
	}
	v.ui.status = status;
	testing.expect_value(t, v.budget_scope, refusal);
	switch refusal
	{
	case .Native:
		testing.expect_value(t, showcase_status_text(&v), "Native memory limit reached");
		testing.expect_value(t, showcase_fracture_count(s), 0);
		testing.expect_value(t, scenarios.session_showcase_storage_bytes(s), native_before);
		testing.expect_value(t, v.available_bytes, native_before);
		for binding in retained_tokens
		{
			entity: scene.Entity = p.entities[binding.entity];
			testing.expect_value(t, showcase_test_live_body(s, {entity.source_handle}), physics.Status.Ok);
		}
	case .Shared:
		testing.expect_value(t, showcase_status_text(&v), "Shared memory limit reached");
		testing.expect_value(t, showcase_fracture_count(s), 0);
		testing.expect_value(t, v.available_bytes, total);
		testing.expect(t, viewer_content_bytes(&v) <= v.budget);
	case .Observation:
		testing.expect_value(t, showcase_status_text(&v), "Observation memory limit reached");
		testing.expect(t, showcase_fracture_count(s) > 0);
		testing.expect_value(t, scenarios.session_showcase_storage_bytes(s)-native_before, native_growth);
		testing.expect_value(t, s.observation.budget, observation_before);
		testing.expect_value(t, v.available_bytes, s.observation.budget);
		testing.expect_value(t, v.required_bytes, s.observation.required_bytes);
	case .None:
		unreachable();
	}
	testing.expect(t, v.required_bytes > v.available_bytes);
	testing.expect_value(t, s.observation.pending_bytes, u64(0));
	if refusal == .Observation || recipe.scenario == .Destruction_Moving_Front
	{
		testing.expect_value(t, s.state, scenarios.Session_State.Failed);
		testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
		testing.expect_value(t, v.cursor.accumulator, f64(0));
	}
	else
	{
		testing.expect_value(t, s.state, initial_state);
		testing.expect_value(t, v.cursor, initial_cursor);
	}
	testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &retained, size_of(Pane)), 0);
	testing.expect_value(t, p.frame.tick, frame.tick);
	testing.expect(t, slice.equal(p.frame.ids[:], ids));
	testing.expect(t, slice.equal(p.frame.poses[:], poses));
	testing.expect(t, slice.equal(p.frame.metrics[:], metrics));
	if refusal == .Observation
	{
		testing.expect_value(t, destruction_showcase_clear(&v), scene.Status.Invalid_Data);
	}
}

showcase_test_compaction_preserves_display :: proc(t: ^testing.T)
{
	s: scenarios.Session = {recipe={scenario=.Destruction_Precision_Breach}, state=.Paused,
		observation={budget=scene.DEFAULT_BUDGET, retention=.Current}};
	o: ^observation.Observation = &s.observation;
	defer observation.observation_destroy(o);
	p: ^scene.Scene_Packet = &o.packet;
	p.definition_epoch = 1;
	obsolete: scene.Geometry = {kind=.Triangles, vertices=make([]scene.Vec3, 90), indices=make([]u32, 90)};
	append(&p.geometries, obsolete, scene.Geometry{kind=.Sphere, size={1, 0, 0}});
	children: []scene.Geometry_Child = make([]scene.Geometry_Child, 2);
	children[0], children[1] = {1, 5, scene.IDENTITY}, {1, 7, scene.IDENTITY};
	append(&p.geometries, scene.Geometry{kind=.Compound, children=children});
	append(&p.entities, scene.Entity{kind=.Body, geometry=0}, scene.Entity{kind=.Body, geometry=2},
		scene.Entity{kind=.Body, geometry=1}, scene.Entity{kind=.Static, geometry=1});
	append(&o.lifetimes, scene.Availability.Unavailable, .Available, .Unavailable, .Unavailable);
	append(&p.frame.ids, 1);
	append(&p.frame.poses, scene.IDENTITY);
	append(&p.frame.states, scene.State{});
	append(&p.frame.overlays, scene.Overlay{kind=.Contact, entity_a=1, entity_b=3, part_a=7, part_b=0});
	append(&o.fracture_materials, observation.Fracture_Material{key={sequence=7, ordinal=1}, geometry=1, referenced=.Available});
	parked: [1]u32 = {2};
	v: Viewer = {live=&s, mode=.Live, count=1};
	display: ^scene.Scene_Packet = &v.panes[0].live_display;
	defer scene.packet_destroy(display);
	empty: scene.Scene_Packet;
	required: u64;
	_, staged := display_packet_stage(display, p, &empty, o.budget, &required);
	if !testing.expect_value(t, staged, scene.Status.Ok)
	{
		return;
	}
	o.budget = observation.observation_bytes(o);
	testing.expect_value(t, observation.observation_compact(o, .After_Frame, parked[:]), scene.Status.Budget_Exceeded);
	testing.expect_value(t, p.definition_epoch, u64(1));
	testing.expect_value(t, p.frame.ids[0], u32(1));
	testing.expect_value(t, len(p.geometries[0].vertices), 90);
	o.budget = o.required_bytes;
	if !testing.expect_value(t, observation.observation_compact(o, .After_Frame, parked[:]), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, p.definition_epoch, u64(2));
	testing.expect_value(t, len(p.geometries), 2);
	testing.expect_value(t, parked[0], u32(1));
	testing.expect_value(t, p.frame.ids[0], u32(0));
	testing.expect_value(t, p.frame.overlays[0].entity_b, u32(2));
	testing.expect_value(t, p.frame.overlays[0].part_a, i32(7));
	testing.expect_value(t, p.geometries[1].children[0].geometry, u32(0));
	testing.expect_value(t, p.geometries[1].children[1].geometry, u32(0));
	testing.expect_value(t, o.fracture_materials[0].geometry, u32(0));
	testing.expect_value(t, o.part_capacity, 3);
	testing.expect_value(t, scene.frame_admit(&p.frame, p.entities[:], p.geometries[:]), scene.Status.Ok);
	testing.expect_value(t, display.definition_epoch, u64(1));
	testing.expect_value(t, display.frame.ids[0], u32(1));
	testing.expect_value(t, display.geometries[2].children[1].geometry, u32(1));

	o.budget = scene.DEFAULT_BUDGET;
	o.lifetimes[parked[0]] = .Available;
	append(&p.geometries, scene.Geometry{kind=.Marker});
	_, status := observation.observation_define(o, {kind=.Static, geometry=u32(len(p.geometries)-1)});
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	o.lifetimes[len(o.lifetimes)-1] = .Unavailable;
	testing.expect_value(t, scenarios.session_compact_frame(&s, .After_Frame), scene.Status.Ok);
	testing.expect_value(t, p.definition_epoch, u64(2));
	v.budget = viewer_content_bytes(&v)+u64(len(p.geometries)+len(p.entities))*size_of(u32);
	testing.expect_value(t, viewer_live_publish(&v, .Ok), scene.Status.Budget_Exceeded);
	testing.expect_value(t, v.budget_scope, scenarios.Step_Budget_Scope.Shared);
	testing.expect(t, v.required_bytes > v.available_bytes);
	testing.expect_value(t, p.definition_epoch, u64(3));
	testing.expect_value(t, len(p.geometries), 2);
	testing.expect_value(t, p.frame.ids[0], u32(0));
	testing.expect_value(t, p.frame.overlays[0].entity_b, u32(2));
	testing.expect_value(t, display.definition_epoch, u64(1));
	testing.expect_value(t, display.frame.ids[0], u32(1));
	testing.expect_value(t, s.state, scenarios.Session_State.Failed);
}

@(test)
showcase_runtime_cut_publication_failure_preserves_display :: proc(t: ^testing.T)
{
	showcase_test_compaction_preserves_display(t);
	for scenario in ([3]scenarios.Scenario{.Destruction_Blast_Cover, .Destruction_Moving_Front, .Destruction_Precision_Breach})
	{
		recipe, admitted := scenarios.recipe_admit(scenario, nil, input=.Live);
		if !testing.expect_value(t, admitted, scene.Status.Ok)
		{
			return;
		}
		first_tick, native_growth, status := showcase_test_runtime_control(t, recipe);
		if !testing.expect(t, status == .Ok && native_growth > 0)
		{
			return;
		}
		showcase_test_runtime_refusal(t, recipe, first_tick, native_growth, .Native);
		showcase_test_runtime_refusal(t, recipe, first_tick, native_growth, .Shared);
		showcase_test_runtime_refusal(t, recipe, first_tick, native_growth, .Observation);

	}
}
