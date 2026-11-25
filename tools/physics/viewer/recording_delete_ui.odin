package physics_viewer

import "core:fmt"
import "core:os"
import "core:strings"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"

ui_recording_delete_rows :: proc(v: ^Viewer, bounds: rl.Rectangle)
{
	p: ^Recording_Delete = &v.ui.recording_delete;
	d: f32 = v.ui.dpi;
	count: int = len(p.targets)+len(p.exclusions);
	view: rl.Rectangle;
	rl.GuiScrollPanel(bounds, nil, {0, 0, max(bounds.width-20*d, p.detail_width), f32(count)*28*d}, &p.detail_scroll, &view);
	first: int = max(0, int(-p.detail_scroll.y/(28*d)));
	last: int = min(count, first+int(view.height/(28*d))+2);
	rl.BeginScissorMode(i32(view.x), i32(view.y), i32(view.width), i32(view.height));
	for index in first ..< last
	{
		out: Text_Output = {font=v.ui.font, size=16*d, spacing=d, mode=.Draw, color={223, 227, 233, 255},
			position={view.x+4*d+p.detail_scroll.x, view.y+f32(index)*28*d+p.detail_scroll.y+5*d}};
		out.origin = out.position;
		if index >= len(p.targets)
		{
			fmt.wprintf({procedure=ui_text_write, data=&out}, "Excluded | %s", p.exclusions[index-len(p.targets)]);
		}
		else
		{
			target: ^Recording_Delete_Target = &p.targets[index];
			run: ^Recording_Delete_Run = &p.runs[target.run];
			entry: Recording_Target = run.inventory.entries[target.entry];
			if p.phase == .Complete
			{
				fmt.wprintf({procedure=ui_text_write, data=&out}, "%v | %s%s%s / %s / %s | %s/%s", target.outcome,
					strings.string_from_null_terminated_ptr(raw_data(target.diagnostic[:]), 96), " | " if target.outcome == .Failed else "",
					benchmark_label(run.package_name), os.base(run.path), entry.name, run.path, entry.name);
			}
			else
			{
				fmt.wprintf({procedure=ui_text_write, data=&out}, "%s / %s | %d thread%s | Sample %d | %s | %s/%s", benchmark_label(run.package_name), os.base(run.path),
					entry.worker, "" if entry.worker == 1 else "s", entry.sample+1, entry.name, run.path, entry.name);
			}
		}
		p.detail_width = max(p.detail_width, out.width+16*d);
	}
	rl.EndScissorMode();
}

ui_recording_delete :: proc(v: ^Viewer)
{
	p: ^Recording_Delete = &v.ui.recording_delete;
	if p.phase == .Closed
	{
		return;
	}
	d: f32 = v.ui.dpi;
	width: f32 = min((800*d if p.scope == .Workspace else 720*d), f32(rl.GetScreenWidth())-32*d);
	height: f32 = min((600*d if p.scope == .Workspace else 520*d), f32(rl.GetScreenHeight())-32*d);
	area: rl.Rectangle = {(f32(rl.GetScreenWidth())-width)/2, (f32(rl.GetScreenHeight())-height)/2, width, height};
	rl.DrawRectangle(0, 0, rl.GetScreenWidth(), rl.GetScreenHeight(), {0, 0, 0, 96});
	rl.DrawRectangleRec(area, BACKGROUND);
	rl.DrawRectangleLinesEx(area, d, {113, 173, 230, 255});
	x, y: f32 = area.x+16*d, area.y+12*d;
	ui_heading(&v.ui, {x, y, width-32*d, 32*d}, "Delete all recordings in this workspace?" if p.scope == .Workspace else "Delete recordings");
	if p.scope == .Workspace
	{
		ui_cell(&v.ui, {x, y+36*d, width-32*d, 24*d}, "results/ and build/benchmark-results/{windows_amd64,linux_amd64}/");
		ui_cell(&v.ui, {x, y+64*d, width-32*d, 24*d}, "Saved runs only | Excludes pending, failed, partial and unassociated files");
	}
	else
	{
		ui_cell(&v.ui, {x, y+36*d, width-32*d, 28*d}, v.results.path);
		scope: i32 = i32(p.scope);
		if p.phase != .Ready
		{
			rl.GuiDisable();
		}
		rl.GuiToggleGroup({x, y+72*d, (width-40*d)/2, 28*d}, "Selected sample;All recordings in this run", &scope);
		rl.GuiEnable();
		if scope != i32(p.scope)
		{
			recording_delete_preview(v, Recording_Delete_Scope(scope));
		}
	}
	ui_text({x, y+108*d, width-32*d, 28*d}, "%d recording%s | %d run%s | %.2f MiB | %d excluded", len(p.targets),
		"" if len(p.targets) == 1 else "s", p.affected_runs, "" if p.affected_runs == 1 else "s", f64(p.bytes)/(1024*1024), len(p.exclusions));
	top: f32 = y+144*d;
	footer: f32 = area.y+height-(146*d if p.scope == .Workspace else 130*d);
	button_y: f32 = footer+(100*d if p.scope == .Workspace else 72*d);
	ui_recording_delete_rows(v, {x, top, width-32*d, max(28*d, footer-top-8*d)});
	ui_text({x, footer, width-32*d, 24*d}, "Permanent deletion. Measurements and reports are retained");
	message_buffer: [128]u8;
	message: string = strings.string_from_null_terminated_ptr(raw_data(p.message[:]), 512);
	switch p.phase
	{
	case .Scanning: message = fmt.bprintf(message_buffer[:], "Scanning saved runs... %d inspected", len(p.runs));
	case .Rechecking: message = fmt.bprintf(message_buffer[:], "Rechecking saved associations... %d of %d", p.cursor, len(p.runs));
	case .Removing: message = fmt.bprintf(message_buffer[:], "Deleting recordings... %d of %d | %d failed", p.cursor, len(p.targets), p.failed);
	case .Complete: message = strings.string_from_null_terminated_ptr(raw_data(v.ui.recording_message[:]), 512);
	case .Ready:
		if len(p.targets) == 0
		{
			message = "No eligible recordings to delete";
		}
	case .Closed, .Failed:
	}
	ui_cell(&v.ui, {x, footer+28*d, width-32*d, 26*d}, message);
	if p.scope == .Workspace && len(p.exclusions) > 0
	{
		ui_text({x, footer+56*d, width-32*d, 24*d}, "Excluded locations were not cleaned. See details above");
	}
	if p.opened == .Unavailable && rl.IsKeyPressed(.TAB)
	{
		p.focus = 1-p.focus;
	}
	left: cstring = "Cancel";
	if p.phase == .Removing
	{
		left = "Stop";
	}
	else if p.phase == .Complete || p.phase == .Failed || (p.phase == .Ready && len(p.targets) == 0)
	{
		left = "Close";
	}
	if rl.GuiButton({x, button_y, 100*d, 30*d}, left) ||
		(p.opened == .Unavailable && (rl.IsKeyPressed(.ESCAPE) || (p.focus == 0 && rl.IsKeyPressed(.ENTER))))
	{
		if p.phase == .Removing
		{
			recording_delete_finish(v);
		}
		else
		{
			v.cursor.playback = p.playback if v.count > 0 else v.cursor.playback;
			recording_delete_close(p);
		}
		return;
	}
	if p.phase == .Ready && len(p.targets) > 0
	{
		button: rl.Rectangle = {x+width-280*d, button_y, 248*d, 30*d};
		if p.focus == 1
		{
			rl.DrawRectangleLinesEx(button, 2*d, {113, 173, 230, 255});
		}
		label: [64]u8;
		fmt.bprintf(label[:63], "Delete %d recording%s", len(p.targets), "" if len(p.targets) == 1 else "s");
		clicked: scene.Availability = .Available if rl.GuiButton(button, cast(cstring)raw_data(label[:])) else .Unavailable;
		if p.opened == .Unavailable && (clicked == .Available || (p.focus == 1 && rl.IsKeyPressed(.SPACE)))
		{
			p.phase, p.cursor = .Rechecking, 0;
			return;
		}
	}
	p.opened = .Unavailable;
	recording_delete_step(v);
}
