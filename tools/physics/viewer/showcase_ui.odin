package physics_viewer

import "core:fmt"
import connectivity_art "entasis_examples:showcases/destruction_connectivity/presentation"
import showcase_art "entasis_tools:physics/presentation"
import slice_presentation "entasis_examples:showcases/destruction_slice/presentation"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

SHOWCASE_TEXT :: rl.Color{236, 242, 248, 255};
SHOWCASE_MUTED :: rl.Color{176, 195, 211, 255};
SHOWCASE_PANEL :: rl.Color{15, 22, 31, 218};
SHOWCASE_RULE :: rl.Color{64, 84, 102, 255};
SHOWCASE_ACCENT :: rl.Color{135, 215, 223, 255};

Showcase_UI_Layout :: struct
{
	scale: f32,
	stats_card, controls_card, details_panel: rl.Rectangle,
	performance_details: Performance_UI_Layout,
	title, mode, stats, hint, aim, examples, details: rl.Rectangle,
	play, step, reset, demo, live, speed, seek, loop, camera, demo_cut: rl.Rectangle,
	clear_rubble: rl.Rectangle,
	native_actions: [3]rl.Rectangle,
}

showcase_ui_layout :: proc(v: ^Viewer) -> Showcase_UI_Layout
{
	ui: ^UI = &v.ui;
	width, height: f32 = ui.body.width, ui.body.height;
	d: f32 = min(ui.dpi, max(0.8, width/960));
	layout: Showcase_UI_Layout = {scale=d};
	presentation: showcase_art.Showcase = v.panes[0].renderer.presentation;
	stats_height: f32 = 18*d*f32(showcase_stats_rows(presentation));
	layout.stats_card = {12*d, 12*d, 330*d, 48*d+stats_height};
	layout.title = {24*d, 16*d, 306*d, 27*d};
	layout.stats = {24*d, 48*d, 306*d, stats_height};

	control_card_width: f32 = min(458*d, width-366*d);
	layout.controls_card = {width-12*d-control_card_width, 12*d, control_card_width, 110*d};
	left: f32 = layout.controls_card.x+12*d;
	right: f32 = width-24*d;
	control_width: f32 = right-left;
	examples_width: f32 = max(94*d, 94);
	layout.examples = {right-examples_width, 18*d, examples_width, 22*d};
	layout.mode = {left, 18*d, control_width-examples_width-8*d, 22*d};
	layout.hint = {left, 40*d, control_width, 18*d};

	bridge_controls: scene.Availability = .Available if presentation == .Connectivity && v.mode == .Live else .Unavailable;
	first: f32 = 44*d if bridge_controls == .Available else 60*d;
	second: f32 = first+30*d;
	third: f32 = second+30*d;
	layout.play = {left, first, 74*d, 26*d};
	layout.step = {left+82*d, first, 74*d, 26*d};
	layout.reset = {left+164*d, first, 74*d, 26*d};
	layout.speed = {left+164*d, second, 74*d, 26*d};
	if v.mode == .Replay
	{
		layout.loop = {left, second, max(74*d, 74), 26*d};
		layout.seek = {left, third+8*d, control_width, 8*d};
		layout.controls_card.height = 140*d;
	}
	else if presentation != .Citadel
	{
		layout.demo = {left, second, 74*d, 26*d};
		layout.live = {left+82*d, second, 74*d, 26*d};
	}
	if bridge_controls == .Available
	{
		layout.controls_card.height = 96*d;
		layout.hint = {};
		if ui.status != .Ok || v.connectivity.shot_blocked == .Available ||
			scenarios.session_showcase_clear_result(v.live).performed == .Present
		{
			layout.controls_card.height = 118*d;
			layout.hint = {left, third, control_width, 18*d};
		}
	}
	if v.mode == .Live && v.live.recipe.input == .Live
	{
		#partial switch presentation
		{
		case .Connectivity:
			layout.aim = {layout.stats.x, layout.stats.y+layout.stats.height, layout.stats.width, 18*d};
			layout.stats_card.height += layout.aim.height;
		case .Slice:
			layout.controls_card.height = 146*d;
			layout.demo_cut = {left, third, 104*d, 26*d};
		case:
		}
	}
	if v.mode == .Live && v.live.recipe.input == .Live && showcase_action_labels(presentation)[0] != nil
	{
		layout.controls_card.height = 146*d;
		action_width: f32 = min(132*d, (control_width-16*d)/3);
		for &bounds, index in layout.native_actions
		{
			bounds = {left+f32(index)*(action_width+8*d), third, action_width, 26*d};
		}
		layout.clear_rubble = {right-132*d, second, 132*d, 26*d};
	}
	if bridge_controls == .Available && v.live.recipe.input == .Live
	{
		layout.clear_rubble = {right-132*d, second, 132*d, 26*d};
	}

	if presentation == .Citadel
	{
		layout.camera = {left+246*d, first, 148*d, 26*d};
		layout.details = {left+246*d, second, 84*d, 26*d};
	}
	if ui.showcase_details == .Available && presentation == .Citadel
	{
		below: f32 = layout.stats_card.y+layout.stats_card.height;
		layout.performance_details = performance_ui_layout(ui, {0, below, width, height-below}, v.performance.snapshot.impact_available);
		layout.details_panel = layout.performance_details.bounds;
	}
	return layout;
}

showcase_ui_input :: proc(layout: ^Showcase_UI_Layout, mouse: rl.Vector2) -> Input_Owner
{
	if rl.CheckCollisionPointRec(mouse, layout.stats_card) || rl.CheckCollisionPointRec(mouse, layout.controls_card) ||
		(layout.details_panel.width > 0 && rl.CheckCollisionPointRec(mouse, layout.details_panel))
	{
		return .Form;
	}
	return .List;
}

showcase_ui :: proc(v: ^Viewer)
{
	ui: ^UI = &v.ui;
	layout: ^Showcase_UI_Layout = &ui.showcase_layout;
	presentation: showcase_art.Showcase = v.panes[0].renderer.presentation;
	if presentation == .Slice
	{
		slice_trail_draw(v, ui.images[0], layout.scale);
	}
	for card in ([2]rl.Rectangle{layout.stats_card, layout.controls_card})
	{
		rl.DrawRectangleRounded(card, 0.08, 6, SHOWCASE_PANEL);
		rl.DrawRectangleRoundedLinesEx(card, 0.08, 6, layout.scale, SHOWCASE_RULE);
	}
	if ui.input == .Dropdown
	{
		rl.GuiLock();
	}
	if layout.details_panel.width > 0
	{
		performance_ui(v, 0, layout.performance_details);
	}
	showcase_stats_draw(v, layout.stats, layout.scale);
	if layout.aim.width > 0
	{
		connectivity_target_ui(v, layout.aim, layout.scale);
	}
	showcase_header(v, layout, presentation);
	showcase_transport_ui(v, layout, presentation);
	rl.GuiUnlock();
	if ui.dropdown != 0
	{
		ui_choice_popup(ui);
	}
}

showcase_header :: proc(v: ^Viewer, layout: ^Showcase_UI_Layout, presentation: showcase_art.Showcase)
{
	ui: ^UI = &v.ui;
	d: f32 = layout.scale;
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	id: scenarios.Scenario;
	status: scene.Status;
	if v.mode == .Replay
	{
		id, status = scenarios.resolve(v.panes[0].reader.metadata.scenario);
	}
	else
	{
		id = v.live.recipe.scenario;
	}
	title: string = catalog[id].title if status == .Ok else "Destruction Showcase";
	if presentation == .Connectivity && v.panes[0].renderer.bridge_style == .Authored
	{
		title = connectivity_art.AUTHORED_TITLE;
	}
	mode: string = "Replay";
	if v.mode == .Live
	{
		mode = "Live" if v.live.recipe.input == .Live else "Demo";
	}
	state: string = "Paused";
	if v.cursor.playback == .Running
	{
		state = "Playing";
	}
	else if v.panes[0].showcase_stats.available == .Available && v.panes[0].showcase_stats.phase == .Completed
	{
		state = "Complete";
	}
	performance_ui_text(ui, layout.title, 17*d, SHOWCASE_TEXT, .Left, "%s", title);
	performance_ui_text(ui, layout.mode, 14*d, SHOWCASE_ACCENT, .Left, "%s  /  %s", mode, state);
	if layout.hint.width > 0
	{
		showcase_hint(v, layout.hint, d, presentation);
	}
	if rl.GuiButton(layout.examples, "Examples")
	{
		ui.status = close_content(v);
		if ui.status == .Ok
		{
			ui.catalog_selected[1] = -1;
		}
	}
}

showcase_status_text :: proc(v: ^Viewer) -> string
{
	if v.mode == .Live && v.live.state == .Cleanup_Blocked
	{
		return "Cleanup blocked. Retry Reset";
	}
	if v.ui.status == .Budget_Exceeded
	{
		switch v.budget_scope
		{
		case .Native: return "Native memory limit reached";
		case .Shared: return "Shared memory limit reached";
		case .Observation: return "Observation memory limit reached";
		case .None:
		}
	}
	if v.mode == .Live && v.live.recipe.input == .Live
	{
		stop: scenarios.Showcase_Stop = scenarios.session_showcase_stop(v.live);
		clear := scenarios.session_showcase_clear_result(v.live);
		if clear.count > 0 && clear.status == .Shape_In_Use
		{
			return fmt.tprintf("Cleared %d pieces (%.1f kg). Cleanup blocked", clear.count, clear.mass);
		}
		if v.ui.status == .Ok || (v.ui.status == .End && stop == .Material_Limit)
		{
			#partial switch stop
			{
			case .Foundation:
				return "Breaker held at foundation. Reverse or move it";
			case .Precision_Limit:
				if v.live.recipe.scenario == .Destruction_Moving_Front
				{
					return "Breaker held at precision limit. Reverse or move it";
				}
				return "Cut reaches the precision limit. Try another spot";
			case .Mixed_Precision: return "Stone broke. Some hits reached the precision limit";
			case .Material_Limit: return "This cut reached the 8 cm fragment limit";
			case .Obstruction: return "Breaker held at an obstruction. Reverse or move it";
			}
			if clear.performed == .Present
			{
				return fmt.tprintf("Cleared %d settled pieces (%.1f kg)", clear.count, clear.mass);
			}
		}
	}
	if v.ui.status != .Ok
	{
		return fmt.tprintf("%v", v.ui.status);
	}
	return "";
}

showcase_hint :: proc(v: ^Viewer, bounds: rl.Rectangle, scale: f32, presentation: showcase_art.Showcase)
{
	hint: string = showcase_status_text(v);
	if len(hint) > 0
	{
		performance_ui_text(&v.ui, bounds, 13*scale, {240, 179, 135, 255}, .Left, "%s", hint);
		return;
	}
	if v.mode == .Replay
	{
		hint = "Seek by dragging. Alt+left drag orbits.";
	}
	else if presentation == .Connectivity
	{
		if v.connectivity.shot_blocked == .Unavailable
		{
			return;
		}
		hint = connectivity_art.BLOCKED_HINT;
	}
	else if presentation == .Slice && v.slice.result != .Ok && v.slice.result != .End && v.slice.state != .Dragging
	{
		hint = slice_presentation.cut_hint(v.slice.result,
			.Available if v.slice.submission == .Waiting_For_Case else .Unavailable);
	}
	else if v.live.recipe.input == .Scripted
	{
		hint = "Alt+left drag to orbit. F to fit.";
	}
	else if presentation == .Slice
	{
		hint = slice_presentation.LIVE_HINT;
	}
	else
	{
		hint = destruction_showcase_hint(presentation);
	}
	performance_ui_text(&v.ui, bounds, 13*scale, SHOWCASE_MUTED, .Left, "%s", hint);
}

showcase_transport_ui :: proc(v: ^Viewer, layout: ^Showcase_UI_Layout, presentation: showcase_art.Showcase)
{
	ui: ^UI = &v.ui;
	if v.count == 0
	{
		return;
	}
	if rl.GuiButton(layout.play, "Pause" if v.cursor.playback == .Running else "Play")
	{
		ui.status = transport_play_pause(v);
	}
	if rl.GuiButton(layout.step, "Step")
	{
		v.cursor.playback, v.cursor.accumulator = .Paused, 0;
		ui.status = select_frame(v, min(v.cursor.index+1, v.cursor.count-1));
	}
	if rl.GuiButton(layout.reset, "Reset")
	{
		ui.status = transport_reset(v);
	}
	if v.mode == .Replay
	{
		index: f32 = f32(v.cursor.index);
		rl.GuiSliderBar(layout.seek, nil, nil, &index, 0, f32(max(1, v.cursor.count-1)));
		target: int = min(int(index), v.cursor.count-1);
		if target != v.cursor.index
		{
			v.cursor.playback, v.cursor.accumulator = .Paused, 0;
			ui.status = select_frame(v, target);
		}
		if rl.GuiButton(layout.loop, "Loop: on" if v.cursor.loop == .On else "Loop: off")
		{
			v.cursor.loop = .Off if v.cursor.loop == .On else .On;
		}
	}
	else if layout.demo.width > 0
	{
		if rl.GuiButton(layout.demo, "Demo")
		{
			destruction_showcase_mode(v, .Scripted);
		}
		if rl.GuiButton(layout.live, "Live")
		{
			destruction_showcase_mode(v, .Live);
		}
	}
	speed: i32 = i32(v.cursor.speed);
	ui_choice_static(ui, 20, layout.speed, []cstring{"0.1x", "0.25x", "0.5x", "1x", "2x", "4x"}, &speed);
	v.cursor.speed = int(speed);
	if layout.details.width > 0 && rl.GuiButton(layout.details, "Hide" if ui.showcase_details == .Available else "Details")
	{
		ui.showcase_details = .Unavailable if ui.showcase_details == .Available else .Available;
	}
	if presentation == .Citadel
	{
		camera: ^Camera = &v.panes[0].camera;
		if rl.GuiButton(layout.camera, "Camera: cinematic" if camera.control == .Scripted else "Camera: free")
		{
			camera.control = .Free if camera.control == .Scripted else .Scripted;
		}
	}
	else if v.mode == .Live && v.live.recipe.input == .Live
	{
		if presentation == .Slice && layout.demo_cut.width > 0 && rl.GuiButton(layout.demo_cut, slice_presentation.DEMO_CUT_LABEL)
		{
			slice_demo_cut(v);
		}
		else
		{
			destruction_showcase_actions(v, layout.native_actions);
			if layout.clear_rubble.width > 0 && v.panes[0].prepare_status == .Ok &&
				v.live.state != .Failed && v.live.state != .Cleanup_Blocked && rl.GuiButton(layout.clear_rubble, "Clear Settled Rubble")
			{
				ui.status = destruction_showcase_clear(v);
			}
		}
	}
}
