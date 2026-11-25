#+test
package physics_viewer

import "core:fmt"
import "core:os"
import "core:testing"
import "core:time"
import replay "entasis_tools:physics/replay"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"
import "core:mem"
import slice_lab "entasis_examples:showcases/destruction_slice"
import physics "entasis:physics"

@(test)
viewer_live_catchup_preserves_debt_and_yields :: proc(t: ^testing.T)
{
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(.Character_Controller, nil, input=.Live);
	session: scenarios.Session;
	defer testing.expect_value(t, scenarios.session_destroy(&session), scene.Status.Ok);
	if !testing.expect_value(t, status, scene.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_create(&session, recipe), scene.Status.Ok)
	{
		return;
	}
	p: ^scene.Scene_Packet = &session.observation.packet;
	v: Viewer = {mode=.Live, count=1, live=&session, budget=scene.DEFAULT_BUDGET, ui={keyboard=.Unavailable},
		cursor={count=scenarios.session_frame_count(&session), speed=3, playback=.Running}};
	// matching definitions let the real step and publication run without a GPU
	v.panes[0].renderer.geometry_count = len(p.geometries);
	v.panes[0].renderer.entity_count = len(p.entities);
	v.panes[0].renderer.definition_epoch = p.definition_epoch;
	interval: f64 = playback_interval(&v);
	Advance :: struct
	{
		elapsed: f64,
		allowance: time.Duration,
		speed, tick: int,
		debt: f64,
	}
	steps: [7]Advance = {
		{0.25, 0, 3, 0, 0.25},
		{3.25, 0, 3, 1, 2.5},
		{0, 0, 3, 2, 1.5},
		{0, time.Minute, 3, 3, 0.5},
		{1, time.Minute, 5, 7, 0.5},
		{3, time.Minute, 5, 15, 4.5},
		{0, time.Minute, 5, 19, 0.5},
	};
	for step in steps
	{
		v.cursor.speed = step.speed;
		testing.expect_value(t, transport_advance(&v, interval*step.elapsed, .Ok, step.allowance), scene.Status.Ok);
		testing.expect_value(t, v.cursor.index, step.tick);
		testing.expect_value(t, session.tick, step.tick);
		testing.expect_value(t, p.frame.tick, u64(step.tick));
		testing.expect_value(t, v.cursor.accumulator, interval*step.debt);
		testing.expect_value(t, v.cursor.playback, scene.Playback.Running);
	}
	v.cursor.playback = .Paused;
	testing.expect_value(t, transport_advance(&v, interval*10, .Ok, 0), scene.Status.Ok);
	testing.expect_value(t, session.tick, 19);
	testing.expect_value(t, v.cursor.accumulator, f64(0));
	// explicit selection still completes the full target in one call
	testing.expect_value(t, select_frame(&v, 21), scene.Status.Ok);
	testing.expect_value(t, v.cursor.index, 21);
	testing.expect_value(t, p.frame.tick, u64(21));
	session.recipe.input = .Scripted;
	v.cursor.playback, v.cursor.speed = .Running, 3;
	testing.expect_value(t, transport_advance(&v, interval*3, .Ok, 0), scene.Status.Ok);
	testing.expect_value(t, session.tick, 24);
	testing.expect_value(t, v.cursor.index, 24);
	session.recipe.input = .Live;
	v.budget = viewer_content_bytes(&v)-1;
	before: scene.Cursor = v.cursor;
	testing.expect_value(t, transport_reset(&v), scene.Status.Budget_Exceeded);
	testing.expect_value(t, v.cursor, before);
	testing.expect_value(t, transport_advance(&v, interval*4, .Ok, time.Minute), scene.Status.Budget_Exceeded);
	testing.expect_value(t, v.budget_scope, scenarios.Step_Budget_Scope.Shared);
	testing.expect_value(t, session.tick, 24);
	testing.expect_value(t, v.cursor.index, 24);
	testing.expect_value(t, v.cursor.accumulator, f64(0));
	testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
	v.budget = scene.DEFAULT_BUDGET;
	testing.expect_value(t, select_frame(&v, session.extent-1), scene.Status.Ok);
	v.cursor.playback = .Running;
	testing.expect_value(t, transport_advance(&v, interval*4, .Ok, time.Minute), scene.Status.Ok);
	testing.expect_value(t, session.state, scenarios.Session_State.Completed);
	testing.expect_value(t, session.tick, session.extent);
	testing.expect_value(t, v.cursor.index, session.extent);
	testing.expect_value(t, p.frame.tick, u64(session.extent));
	testing.expect_value(t, v.cursor.accumulator, f64(0));
	testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
	viewer_transport_test_unbounded_replay(t, p, session.timestep);
}

viewer_transport_test_unbounded_replay :: proc(t: ^testing.T, packet: ^scene.Scene_Packet, timestep: f32)
{
	directory: string;
	error: os.Error;
	directory, error = os.make_directory_temp("", "entasis-viewer-transport-", context.allocator);
	if !testing.expect(t, error == nil)
	{
		return;
	}
	defer delete(directory);
	defer os.remove_all(directory);
	path: string = fmt.aprintf("%s/transport.replay", directory);
	defer delete(path);
	w: replay.Writer;
	defer replay.writer_close(&w);
	if !testing.expect_value(t, replay.writer_open(&w, path,
		{scenario="example/character_controller", axis=.Physics, timestep=timestep}), scene.Status.Ok)
	{
		return;
	}
	// borrow the captured definitions and frame arrays while writing three ticks
	frame: scene.Scene_Packet = packet^;
	for tick in 0 ..< 3
	{
		frame.frame.tick = u64(tick);
		frame.frame.phase = .Active;
		if !testing.expect_value(t, replay.writer_frame(&w, &frame), scene.Status.Ok)
		{
			return;
		}
	}
	v: Viewer = {mode=.Replay, count=1, budget=scene.DEFAULT_BUDGET, cursor={count=3, speed=3, playback=.Running}};
	r: ^replay.Reader = &v.panes[0].reader;
	defer replay.reader_close(r);
	if !testing.expect_value(t, replay.writer_finish(&w, .Prefix), scene.Status.Ok) ||
		!testing.expect_value(t, replay.reader_open(r, path), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, transport_advance(&v, f64(timestep)*2.5, .Ok, 0), scene.Status.Ok);
	testing.expect_value(t, v.cursor.index, 2);
	testing.expect_value(t, r.packet.frame.tick, u64(2));
	testing.expect_value(t, v.cursor.accumulator, f64(timestep)*0.5);
	testing.expect_value(t, transport_reset(&v), scene.Status.Ok);
	testing.expect_value(t, v.cursor.index, 0);
	testing.expect_value(t, r.packet.frame.tick, u64(0));
	testing.expect_value(t, v.cursor.accumulator, f64(0));
	testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
}

@(test)
slice_open_ended_clock_and_catchup_continue_past_former_timer :: proc(t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	{
		context.allocator = mem.tracking_allocator(&tracker);
		recipe: scenarios.Recipe;
		status: scene.Status;
		recipe, status = scenarios.recipe_admit(.Destruction_Slice, nil, input=.Live);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
		session: scenarios.Session;
		defer scenarios.session_destroy(&session);
		if !testing.expect_value(t, scenarios.session_create(&session, recipe), scene.Status.Ok)
		{
			return;
		}
		owner: ^slice_lab.Case;
		#partial switch value in session.owner
		{
		case ^slice_lab.Case: owner = value;
		}
		if !testing.expect(t, owner != nil)
		{
			return;
		}
		testing.expect_value(t, session.extent, 0);
		testing.expect_value(t, scenarios.session_frame_count(&session), max(int));
		// prescribe only the fixture clock, then execute the next real native
		// update instead of spending 36,000 updates reaching the former limit
		owner.tick, session.tick = 36000, 36000;
		if !testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, session.tick, 36001);
		testing.expect_value(t, owner.tick, session.tick);
		testing.expect_value(t, session.step_timing.tick, session.tick);
		testing.expect_value(t, session.observation.packet.frame.tick, u64(session.tick));
		testing.expect_value(t, session.phase, scene.Phase.Active);
		testing.expect_value(t, session.state, scenarios.Session_State.Paused);
		// the same cursor policy used by transport schedules four actual updates
		// for one display interval at 4x, with no graphics ownership fabricated
		cursor: scene.Cursor = {index=session.tick, count=scenarios.session_frame_count(&session),
			speed=5, playback=.Running};
		steps: int = scene.cursor_advance(&cursor, f64(session.timestep), f64(session.timestep), 8);
		testing.expect_value(t, steps, 4);
		testing.expect_value(t, cursor.index, 36005);
		testing.expect_value(t, cursor.playback, scene.Playback.Running);
		for session.tick < cursor.index
		{
			if !testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok)
			{
				return;
			}
			testing.expect_value(t, scene.frame_admit(&session.observation.packet.frame,
				session.observation.packet.entities[:], session.observation.packet.geometries[:]), scene.Status.Ok);
		}
		testing.expect_value(t, session.tick, 36005);
		testing.expect_value(t, owner.tick, session.tick);
		testing.expect_value(t, session.step_timing.tick, session.tick);
		testing.expect_value(t, session.phase, scene.Phase.Active);
		testing.expect_value(t, session.state, scenarios.Session_State.Paused);
		testing.expect_value(t, slice_lab.case_check(owner), physics.Status.Ok);
	}
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.allocation_map), 0);
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}
