package physics_viewer

import "core:fmt"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"

Performance_Detail :: enum
{
	Compact, Expanded,
}

Performance_Text_Alignment :: enum
{
	Left, Right,
}

Performance_UI_Layout :: struct
{
	bounds, button: rl.Rectangle,
	scale: f32,
}

performance_ui_layout :: proc(ui: ^UI, viewport: rl.Rectangle, impact: scene.Availability) -> Performance_UI_Layout
{
	height: f32 = 256;
	if ui.performance_detail == .Expanded
	{
		height = 539 if impact == .Available else 318;
	}
	scale: f32 = min(ui.dpi, viewport.width/420, viewport.height/(height+36));
	bounds: rl.Rectangle = {viewport.x+18*scale, viewport.y+18*scale, 384*scale, height*scale};
	offset: f32 = 22 if ui.performance_detail == .Expanded else 0;
	return {bounds=bounds, button={bounds.x+284*scale, bounds.y+(214+offset)*scale, 84*scale, 28*scale}, scale=scale};
}

performance_ui_text :: proc(ui: ^UI, bounds: rl.Rectangle, size: f32, color: rl.Color,
	alignment: Performance_Text_Alignment, format: string, args: ..any)
{
	position: rl.Vector2 = {bounds.x, bounds.y+(bounds.height-size)/2};
	out: Text_Output = {font=ui.font, position=position, origin=position, size=size, spacing=size*0.009,
		bounds=bounds, limit=bounds.x+bounds.width, color=color, mode=.Label};
	if alignment == .Right
	{
		out.mode = .Measure;
		fmt.wprintf({procedure=ui_text_write, data=&out}, format, ..args);
		// keep the final glyph's spacing inside the clipping edge
		out.position.x = max(bounds.x, bounds.x+bounds.width-out.width-out.spacing);
		out.mode, out.width = .Label, 0;
	}
	fmt.wprintf({procedure=ui_text_write, data=&out}, format, ..args);
}

performance_ui_metric :: proc(ui: ^UI, bounds: rl.Rectangle, scale: f32, label: string,
	metric: Performance_Metric, detail: Performance_Detail)
{
	text: rl.Color = {232, 239, 247, 255};
	muted: rl.Color = {155, 170, 188, 255};
	performance_ui_text(ui, {bounds.x, bounds.y, 106*scale, bounds.height}, 16*scale, muted, .Left, "%s", label);
	values: [3]f64;
	if metric.calls > 0
	{
		values = {f64(metric.last_ns)/1e6, f64(metric.total_ns)/f64(metric.calls)/1e6, f64(metric.worst_ns)/1e6};
	}
	first: int = 1 if detail == .Compact else 0;
	for column in first ..< 3
	{
		cell: rl.Rectangle = {bounds.x+f32(96+62*column)*scale, bounds.y, 62*scale, bounds.height};
		if detail == .Compact
		{
			cell = {bounds.x+f32(136+112*(column-1))*scale, bounds.y, 104*scale, bounds.height};
		}
		color: rl.Color = {151, 201, 228, 255} if column == 2 else text;
		if metric.calls > 0
		{
			performance_ui_text(ui, cell, 16*scale, color, .Right, "%.3f", values[column]);
		}
		else
		{
			performance_ui_text(ui, cell, 16*scale, muted, .Right, "--");
		}
	}
	if detail == .Expanded
	{
		cell: rl.Rectangle = {bounds.x+286*scale, bounds.y, 66*scale, bounds.height};
		if metric.calls > 0
		{
			performance_ui_text(ui, cell, 14*scale, muted, .Right, "%d", metric.worst_tick);
		}
		else
		{
			performance_ui_text(ui, cell, 14*scale, muted, .Right, "--");
		}
	}
}

performance_ui :: proc(v: ^Viewer, side: int, layout: Performance_UI_Layout)
{
	snapshot: ^Performance_Snapshot = &v.performance.snapshot;
	bounds: rl.Rectangle = layout.bounds;
	scale: f32 = layout.scale;
	detail: Performance_Detail = v.ui.performance_detail;
	text: rl.Color = {237, 243, 250, 255};
	muted: rl.Color = {155, 170, 188, 255};
	accent: rl.Color = {151, 201, 228, 255};
	rule: rl.Color = {47, 61, 77, 255};
	rl.DrawRectangleRounded({bounds.x+3*scale, bounds.y+5*scale, bounds.width, bounds.height}, 0.06, 8, {0, 0, 0, 45});
	rl.DrawRectangleRounded(bounds, 0.06, 8, {10, 16, 24, 242});
	rl.DrawRectangleRoundedLinesEx(bounds, 0.06, 8, scale, {44, 57, 73, 215});
	x: f32 = bounds.x+16*scale;
	width: f32 = bounds.width-32*scale;
	if snapshot.frame.calls > 0
	{
		performance_ui_text(&v.ui, {x, bounds.y+10*scale, 170*scale, 36*scale}, 28*scale, text, .Left,
			"%.1f FPS", snapshot.recent_fps);
		performance_ui_text(&v.ui, {x+180*scale, bounds.y+14*scale, 172*scale, 30*scale}, 20*scale, muted, .Right,
			"%.2f ms", f64(snapshot.frame.last_ns)/1e6);
	}
	else
	{
		performance_ui_text(&v.ui, {x, bounds.y+10*scale, 170*scale, 36*scale}, 28*scale, text, .Left, "-- FPS");
		performance_ui_text(&v.ui, {x+180*scale, bounds.y+14*scale, 172*scale, 30*scale}, 20*scale, muted, .Right, "-- ms");
	}
	p: ^scene.Scene_Packet = packet(v, side);
	phase: scene.Phase = p.frame.phase;
	tick: u64 = p.frame.tick;
	if viewer_showcase(v) == .Available
	{
		phase, tick = v.panes[side].showcase_stats.phase, v.panes[side].showcase_stats.tick;
	}
	else
	{
		pieces, cuts: int;
		for id in p.frame.ids
		{
			if p.entities[id].group == 0 || p.entities[id].group == 3
			{
				pieces += 1;
			}
		}
		for metric in p.frame.metrics
		{
			if metric.kind == .Operation_Index
			{
				cuts = int(metric.value);
			}
		}
		performance_ui_text(&v.ui, {x+158*scale, bounds.y+48*scale, 194*scale, 20*scale}, 13*scale, muted, .Right,
			"%d pieces / %d cuts", pieces, cuts);
	}
	state: string = "Paused";
	color: rl.Color = muted;
	if phase == .Completed
	{
		state, color = "Completed", accent;
	}
	else if v.cursor.playback == .Running
	{
		state, color = "Running", {133, 198, 170, 255};
	}
	rl.DrawCircleV({x+3*scale, bounds.y+58*scale}, 3*scale, color);
	if v.mode == .Replay
	{
		performance_ui_text(&v.ui, {x+13*scale, bounds.y+48*scale, 145*scale, 20*scale}, 13*scale, muted, .Left,
			"Replay / %s", state);
	}
	else
	{
		performance_ui_text(&v.ui, {x+13*scale, bounds.y+48*scale, 145*scale, 20*scale}, 13*scale, muted, .Left, "%s", state);
	}
	rl.DrawRectangleRec({x, bounds.y+75*scale, width, scale}, rule);
	performance_ui_text(&v.ui, {x, bounds.y+81*scale, 96*scale, 20*scale}, 12*scale, muted, .Left, "CPU ms");
	if detail == .Compact
	{
		performance_ui_text(&v.ui, {x+136*scale, bounds.y+81*scale, 104*scale, 20*scale}, 12*scale, muted, .Right, "AVG");
		performance_ui_text(&v.ui, {x+248*scale, bounds.y+81*scale, 104*scale, 20*scale}, 12*scale, muted, .Right, "PEAK");
	}
	else
	{
		headers: [4]string = {"NOW", "AVG", "PEAK", "TICK"};
		for header, column in headers
		{
			cell: rl.Rectangle = {x+f32(96+62*column)*scale, bounds.y+81*scale, 62*scale, 20*scale};
			if column == 3
			{
				cell.x, cell.width = x+286*scale, 66*scale;
			}
			performance_ui_text(&v.ui, cell, 12*scale, muted, .Right, "%s", header);
		}
	}
	labels: [4]string = {"Physics", "Fracture", "Mesh prep", "Update"};
	metrics: [4]Performance_Metric = {snapshot.physics, snapshot.cut, snapshot.reconcile, snapshot.simulation};
	for metric, index in metrics
	{
		performance_ui_metric(&v.ui, {x, bounds.y+f32(104+22*index)*scale, width, 22*scale}, scale, labels[index], metric, detail);
	}
	offset: f32;
	if detail == .Expanded
	{
		performance_ui_metric(&v.ui, {x, bounds.y+192*scale, width, 22*scale}, scale, "Input CPU", snapshot.input, detail);
		offset = 22;
	}
	rl.DrawRectangleRec({x, bounds.y+(203+offset)*scale, width, scale}, rule);
	if snapshot.impact_available == .Available
	{
		performance_ui_text(&v.ui, {x, bounds.y+(214+offset)*scale, 96*scale, 28*scale}, 14*scale, muted, .Left, "Impact frame");
		performance_ui_text(&v.ui, {x+96*scale, bounds.y+(214+offset)*scale, 154*scale, 28*scale}, 18*scale, accent, .Left,
			"%.2f ms", f64(snapshot.impact_frame.wall)/1e6);
	}
	else
	{
		status: string = "Awaiting impact";
		if v.mode == .Replay || snapshot.availability != .Available
		{
			status = "Live timing only";
		}
		else if snapshot.impact_tick > 0
		{
			status = "Impact frame unavailable";
		}
		performance_ui_text(&v.ui, {x, bounds.y+(214+offset)*scale, 258*scale, 28*scale}, 14*scale, muted, .Left, "%s", status);
	}
	if v.ui.input != .Modal && v.ui.input != .Dropdown && v.ui.input != .Text
	{
		if rl.GuiButton(layout.button, "Less" if detail == .Expanded else "Details")
		{
			v.ui.performance_detail = .Expanded if detail == .Compact else .Compact;
		}
	}
	else
	{
		performance_ui_text(&v.ui, layout.button, 14*scale, muted, .Right, "Details");
	}
	if detail == .Expanded
	{
		if snapshot.impact_available == .Available
		{
			frame: ^Performance_Frame = &snapshot.impact_frame;
			performance_ui_text(&v.ui, {x, bounds.y+(252+offset)*scale, width, 20*scale}, 13*scale, muted, .Left,
				"Impact sim tick %d / playback frame %d", snapshot.impact_tick, frame.number);
			performance_ui_text(&v.ui, {x, bounds.y+(273+offset)*scale, width, 20*scale}, 13*scale, muted, .Left,
				"Sim ticks %d..%d / updates %d", frame.start_tick+1, frame.tick, frame.step.calls);
			performance_ui_text(&v.ui, {x, bounds.y+(300+offset)*scale, width, 20*scale}, 12*scale, accent, .Left, "IMPACT FRAME / CPU ms");
			stage_labels: [7]string = {"Input CPU", "Physics", "Fracture", "Update", "Mesh prep", "Render CPU", "Present / wait"};
			stages: [7]Performance_Frame_Stage = {frame.input, frame.physics, frame.cut, frame.step, frame.reconcile, frame.render, frame.present};
			for stage, index in stages
			{
				y: f32 = bounds.y+(f32(322+21*index)+offset)*scale;
				performance_ui_text(&v.ui, {x, y, 200*scale, 21*scale}, 16*scale, muted, .Left, "%s", stage_labels[index]);
				performance_ui_text(&v.ui, {x+220*scale, y, 132*scale, 21*scale}, 16*scale, text, .Right,
					"%.3f", f64(stage.total)/1e6);
			}
		}
		footer: f32 = 509 if snapshot.impact_available == .Available else 288;
		y: f32 = bounds.y+footer*scale;
		if snapshot.availability == .Available
		{
			performance_ui_text(&v.ui, {x, y, width, 20*scale}, 13*scale, muted, .Left,
				"Tick %d / workers %d / solver %dx%d", tick, snapshot.workers, snapshot.iterations, snapshot.substeps);
		}
		else
		{
			performance_ui_text(&v.ui, {x, y, width, 20*scale}, 13*scale, muted, .Left, "Tick %d / native timings unavailable", tick);
		}
	}
}
