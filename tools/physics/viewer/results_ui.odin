package physics_viewer

import "core:strings"
import support "entasis_tools:benchmark/workload"
import results "entasis_tools:benchmark/results"
import scene "entasis_tools:physics/scene"
import rl "vendor:raylib"

result_unit_label :: proc(unit: results.Unit) -> string
{
	switch unit
	{
	case .Milliseconds: return "ms";
	case .Nanoseconds: return "ns";
	case .Per_Second: return "/s";
	case .Text: return "";
	}
	unreachable();
}

ui_results :: proc(v: ^Viewer, bounds: rl.Rectangle)
{
	d: f32 = v.ui.dpi;
	x, y: f32 = bounds.x, bounds.y;
	// reserve room for both optional summaries and the deletion outcome
	gap: f32 = 4*d if f32(rl.GetScreenHeight()) < bounds.y+488*d else 12*d;
	if rl.GuiButton({x, y, 112*d, 28*d}, "< Saved runs")
	{
		v.ui.results = .Unavailable;
	}
	if v.results.state != .Ready || v.ui.result_status != .Ok
	{
		ui_text({x, y+40*d, bounds.width, 30*d}, "%v: %s", v.ui.result_status, strings.string_from_null_terminated_ptr(raw_data(v.ui.result_diagnostic[:]), 512));
		return;
	}
	y += 30*d+gap;
	ui_heading(&v.ui, {x, y, bounds.width, 32*d}, benchmark_label(result_package(v)));
	y += 36*d;
	for entry in v.ui.runs.entries
	{
		if entry.path == v.results.path
		{
			ui_text({x, y, bounds.width, 28*d}, "%s UTC  |  %s  |  %s", entry.date, entry.title, entry.configuration);
			break;
		}
	}
	y += 26*d+gap;
	labels: ^Result_Labels = &v.ui.result_labels;
	ui_choice(&v.ui, 10, {x, y, 156*d, 28*d}, labels.lanes, &v.ui.result_lane);
	lane: ^results.Lane = &v.results.lanes[v.ui.result_lane];
	v.ui.result_sample = clamp(v.ui.result_sample, 0, i32(len(lane.records)-2));
	ui_choice(&v.ui, 12, {x+168*d, y, 168*d, 28*d}, labels.samples, &v.ui.result_sample);
	y += 30*d+gap;
	selected: i32;
	for column, index in labels.columns
	{
		if i32(column) == v.ui.result_column
		{
			selected = i32(index);
		}
	}
	if len(labels.columns) == 0
	{
		ui_text({x, y, bounds.width, 28*d}, "No timing measurements in this run");
		return;
	}
	ui_text({x, y, 116*d, 28*d}, "Measurement");
	ui_choice(&v.ui, 11, {x+120*d, y, min(360*d, bounds.width-120*d), 28*d}, labels.metrics, &selected);
	v.ui.result_column = i32(labels.columns[selected]);
	column: results.Column = lane.columns[v.ui.result_column];
	component: string = column.name;
	y += 32*d+gap;
	width: f32 = min(bounds.width, 720*d);
	card: rl.Rectangle = {x, y, width, 100*d};
	rl.DrawRectangleRec(card, {39, 43, 49, 255});
	value: results.Value = lane.values[int(v.ui.result_sample)*len(lane.columns)+int(v.ui.result_column)];
	ui_text({x+16*d, y+10*d, width-32*d, 24*d}, "%s", string(labels.metrics[selected]));
	if value.availability == .Available
	{
		ui_heading(&v.ui, {x+16*d, y+40*d, width-32*d, 42*d}, "%.3f %s", value.value, result_unit_label(column.unit));
	}
	else
	{
		ui_heading(&v.ui, {x+16*d, y+40*d, width-32*d, 42*d}, "Unavailable");
	}
	if component == "physics_elapsed_ms" && lane.summary.measured_steps > 0 && value.availability == .Available
	{
		ui_text({x+width*0.55, y+10*d, width*0.45-16*d, 24*d}, "Mean per step");
		ui_heading(&v.ui, {x+width*0.55, y+40*d, width*0.45-16*d, 42*d}, "%.3f ms", value.value/f64(lane.summary.measured_steps));
	}
	y += 100*d+gap;
	ui_cell(&v.ui, {x, y, bounds.width, 28*d}, "Recording: %s | Timing: %v", "Unavailable" if lane.summary.recording_mode == .Legacy else ("On" if lane.summary.recording_mode == .On else "Off"), lane.summary.timing_method);
	y += 32*d;
	if lane.summary.measured_steps > 0
	{
		ui_text({x, y, bounds.width, 28*d}, "Measured across %d steps. Mean = total time / measured steps", lane.summary.measured_steps);
		y += 32*d;
	}
	if column.summary.sample_count > 1
	{
		ui_text({x, y, bounds.width, 28*d}, "Across %d samples: median %.3f %s  |  min %.3f  |  max %.3f",
			column.summary.sample_count, column.summary.median, result_unit_label(column.unit), column.summary.minimum, column.summary.maximum);
		y += 32*d;
	}
	filename: string = results.sample_recording(lane, int(v.ui.result_sample), component);
	index: int = recording_current_index(v);
	file_state: Recording_State = v.ui.recording_inventory.entries[index].state if index < len(v.ui.recording_inventory.entries) else .Failed;
	if len(filename) > 0 && file_state == .Present
	{
		if rl.GuiButton({x, y, 148*d, 32*d}, "Play recording")
		{
			v.ui.status, v.ui.viewport_status_owner = result_open_recording(v, {v.results.path, lane.path, result_package(v), component, int(v.ui.result_sample)}), nil;
		}
	}
	else
	{
		label: string = "Replay unavailable";
		if len(filename) > 0
		{
			label = "Recording missing" if file_state == .Missing else "Recording unavailable";
		}
		else if lane.summary.recording_mode == .Off
		{
			label = "Recording off" if support.recording_supported(result_package(v)) == .Ok else "Replay unsupported";
		}
		else if lane.summary.recording_mode == .On
		{
			label = "Not recorded";
		}
		ui_cell(&v.ui, {x, y, 148*d, 32*d}, label);
	}
	if rl.GuiButton({x+160*d, y, 112*d, 32*d}, "Run again")
	{
		result_run_again(v, lane);
	}
	if rl.GuiButton({x+284*d, y, 112*d, 32*d}, "Open report")
	{
		viewer_open_file(v.results.path, "README.md");
	}
	if v.ui.recording_inventory.present == 0
	{
		rl.GuiDisable();
	}
	if rl.GuiButton({x+408*d, y, 180*d, 32*d}, "Delete recordings...")
	{
		v.ui.recording_message = {};
		recording_delete_preview(v, .Sample if len(filename) > 0 && file_state == .Present else .Run);
	}
	rl.GuiEnable();
	ui_cell(&v.ui, {x, y+38*d, bounds.width, 28*d}, strings.string_from_null_terminated_ptr(raw_data(v.ui.recording_message[:]), 512));
}

ui_saved_runs :: proc(v: ^Viewer, bounds: rl.Rectangle)
{
	d: f32 = v.ui.dpi;
	if v.ui.category != 0
	{
		v.ui.run_pressed = 0;
		ui_text(bounds, "Select an example to open it");
		return;
	}
	ui_heading(&v.ui, {bounds.x, bounds.y, bounds.width-104*d, 32*d}, benchmark_label(benchmark_package(v.launch.package_index)));
	if rl.GuiButton({bounds.x+bounds.width-96*d, bounds.y, 96*d, 28*d}, "Refresh")
	{
		results_refresh(v);
	}
	filter: i32 = i32(v.ui.recording_filter);
	rl.GuiToggleGroup({bounds.x, bounds.y+38*d, min(180*d, (bounds.width-12*d)/3), 28*d}, "All;With recordings;Without recordings", &filter);
	if filter != i32(v.ui.recording_filter)
	{
		v.ui.recording_filter = Recording_Filter(filter);
		results_filter(v);
	}
	ui_text({bounds.x, bounds.y+72*d, bounds.width, 26*d}, "Saved runs  |  %d of %d shown", len(v.ui.visible_runs), len(v.ui.runs.entries));
	ui_text({bounds.x, bounds.y+bounds.height-30*d, bounds.width, 28*d}, "%s",
		strings.string_from_null_terminated_ptr(raw_data(v.launch.diagnostic[:]), 256));
	if len(v.ui.visible_runs) == 0
	{
		v.ui.run_pressed = 0;
		ui_text({bounds.x, bounds.y+114*d, bounds.width, 30*d}, "No saved runs yet. Choose Run new to start" if len(v.ui.runs.entries) == 0 else "No runs match this filter. Select All to show every run");
		return;
	}
	row_height: f32 = 44*d;
	top: f32 = bounds.y+158*d;
	rows: i32 = max(1, i32((bounds.height-198*d)/row_height));
	maximum_scroll: i32 = max(0, i32(len(v.ui.visible_runs))-rows);
	list_bounds: rl.Rectangle = {bounds.x, top, bounds.width, f32(rows)*row_height};
	active: scene.Availability = .Available if v.ui.input == .List && !rl.GuiIsLocked() && rl.IsWindowFocused() else .Unavailable;
	if active == .Unavailable
	{
		v.ui.run_pressed = 0;
	}
	open_index: i32 = -1;
	if active == .Available && rl.CheckCollisionPointRec(rl.GetMousePosition(), list_bounds)
	{
		v.ui.run_scroll = clamp(v.ui.run_scroll-i32(rl.GetMouseWheelMove()*3), 0, maximum_scroll);
	}
	if active == .Available && v.ui.run_focus >= 0
	{
		if rl.IsKeyPressed(.DOWN) || rl.IsKeyPressedRepeat(.DOWN)
		{
			v.ui.run_focus = min(i32(len(v.ui.visible_runs)-1), v.ui.run_focus+1);
		}
		if rl.IsKeyPressed(.UP) || rl.IsKeyPressedRepeat(.UP)
		{
			v.ui.run_focus = max(0, v.ui.run_focus-1);
		}
		if rl.IsKeyPressed(.ENTER)
		{
			open_index = v.ui.run_focus;
		}
		if rl.IsKeyPressed(.DOWN) || rl.IsKeyPressed(.UP)
		{
			v.ui.run_scroll = clamp(v.ui.run_scroll, max(0, v.ui.run_focus-rows+1), v.ui.run_focus);
		}
	}
	date_width: f32 = 200*d;
	build_width: f32 = 128*d;
	run_x: f32 = bounds.x+date_width;
	build_x: f32 = bounds.x+bounds.width-build_width-24*d;
	rl.DrawRectangleRec({bounds.x, top-36*d, bounds.width, 32*d}, {43, 47, 54, 255});
	ui_text({bounds.x+12*d, top-36*d, date_width-12*d, 32*d}, "Date (UTC)");
	ui_text({run_x+12*d, top-36*d, build_x-run_x-24*d, 32*d}, "Run");
	ui_text({build_x+12*d, top-36*d, build_width-12*d, 32*d}, "Build");
	v.ui.run_scroll = clamp(v.ui.run_scroll, 0, maximum_scroll);
	for row in 0 ..< rows
	{
		index: i32 = v.ui.run_scroll+row;
		if int(index) >= len(v.ui.visible_runs)
		{
			break;
		}
		entry: Run_Entry = v.ui.runs.entries[v.ui.visible_runs[index]];
		area: rl.Rectangle = {bounds.x, top+f32(row)*row_height, bounds.width-24*d, row_height-2*d};
		color: rl.Color = {36, 39, 44, 255} if row%2 == 0 else {31, 34, 39, 255};
		if i32(v.ui.visible_runs[index]) == v.ui.run_selected || index == v.ui.run_focus
		{
			color = {51, 69, 87, 255};
		}
		if active == .Available && rl.CheckCollisionPointRec(rl.GetMousePosition(), area)
		{
			color = {64, 78, 95, 255};
			if rl.IsMouseButtonPressed(.LEFT)
			{
				v.ui.run_pressed = v.ui.visible_runs[index]+1;
			}
			if rl.IsMouseButtonReleased(.LEFT) && v.ui.run_pressed == v.ui.visible_runs[index]+1
			{
				open_index, v.ui.run_focus = index, index;
			}
		}
		rl.DrawRectangleRec(area, color);
		ui_cell(&v.ui, {bounds.x+12*d, area.y, date_width-24*d, area.height}, entry.date);
		ui_cell(&v.ui, {run_x+12*d, area.y, build_x-run_x-24*d, area.height}, "%s%s", entry.title, " | recording status unavailable" if entry.recording == .Failed else "");
		ui_cell(&v.ui, {build_x+12*d, area.y, build_width-24*d, area.height}, entry.configuration);
	}
	if maximum_scroll > 0
	{
		track: rl.Rectangle = {bounds.x+bounds.width-18*d, top, 16*d, f32(rows)*row_height};
		thumb_height: f32 = max(24*d, track.height*f32(rows)/f32(len(v.ui.visible_runs)));
		if active == .Available && rl.IsMouseButtonDown(.LEFT) && rl.CheckCollisionPointRec(rl.GetMousePosition(), track)
		{
			fraction: f32 = clamp((rl.GetMousePosition().y-track.y-thumb_height/2)/(track.height-thumb_height), 0, 1);
			v.ui.run_scroll = i32(fraction*f32(maximum_scroll)+0.5);
		}
		rl.DrawRectangleRec(track, {43, 47, 54, 255});
		rl.DrawRectangleRec({track.x, track.y+(track.height-thumb_height)*f32(v.ui.run_scroll)/f32(maximum_scroll), track.width, thumb_height}, {91, 105, 123, 255});
	}
	if active == .Available && v.ui.run_focus < 0 && (rl.IsKeyPressed(.DOWN) || rl.IsKeyPressed(.TAB))
	{
		v.ui.run_focus = v.ui.run_scroll;
	}
	if rl.IsMouseButtonReleased(.LEFT) || open_index >= 0
	{
		v.ui.run_pressed = 0;
	}
	if open_index >= 0
	{
		v.ui.run_selected = i32(v.ui.visible_runs[open_index]);
		v.ui.status, v.ui.viewport_status_owner = open_results(v, v.ui.runs.entries[v.ui.run_selected].path, benchmark_package(v.launch.package_index)), nil;
	}
}
