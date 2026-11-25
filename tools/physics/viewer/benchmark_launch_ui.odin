package physics_viewer

import command_line "entasis_tools:command_line"

import "core:strings"
import rl "vendor:raylib"
import support "entasis_tools:benchmark/workload"
import scene "entasis_tools:physics/scene"

ui_launch :: proc(v: ^Viewer, bounds: rl.Rectangle)
{
	form: ^Benchmark_Launch = &v.launch;
	editing_at_start: i32 = v.ui.text_field;
	d: f32 = v.ui.dpi;
	x: f32 = bounds.x+12*d;
	width: f32 = bounds.width-24*d;
	y: f32 = bounds.y+12*d;
	package_name: string = benchmark_package(form.package_index);
	definitions: [len(BENCHMARKS)]Benchmark_Definition = BENCHMARKS;
	capabilities: bit_set[Benchmark_Capability; u8] = definitions[form.package_index].capabilities;
	rl.DrawRectangleRec(bounds, BACKGROUND);
	if v.ui.dropdown != 0
	{
		rl.GuiLock();
	}
	if !rl.GuiIsLocked() && .Workload_Settings not_in capabilities && rl.IsKeyPressed(.TAB) && v.ui.dropdown == 0
	{
		v.ui.text_field = 11 if v.ui.text_field == 10 else 10;
		v.ui.edit.active = 0;
	}
	ui_text({x, y, width-170*d, 28*d}, "Run %s", package_name);
	if rl.GuiButton({x+width-156*d, y, 156*d, 28*d}, "Reset defaults")
	{
		launch_defaults(v);
	}
	y += 40*d;
	column: f32 = (width-24*d)/3;
	ui_text({x, y, column, 22*d}, "Thread counts");
	ui_workers(v, {x, y+24*d, column, 28*d});
	ui_text({x+column+12*d, y, column, 22*d}, "Repeats");
	ui_edit(&v.ui, 11, {x+column+12*d, y+24*d, column, 28*d}, form.repeats[:]);
	if .Workload_Settings in capabilities
	{
		ui_text({x+2*(column+12*d), y, column, 22*d}, "Shape");
		previous: i32 = form.shape;
		ui_choice_static(&v.ui, 50, {x+2*(column+12*d), y+24*d, column, 28*d}, []cstring{"Box", "Sphere", "Capsule", "Cylinder", "Hull"}, &form.shape);
		if previous != form.shape
		{
			form.fields[2] = {};
			v.ui.status, v.ui.viewport_status_owner = launch_fill_missing(form), nil;
			form.diagnostic = {};
		}
	}
	y += 64*d;
	if support.recording_supported(package_name) == .Ok
	{
		ui_text({x, y, 172*d, 28*d}, "%s", "Save baseline replay" if package_name == "contact_islands" else "Save replay");
		record: i32 = 1 if form.record == .On else 0;
		rl.GuiToggleGroup({x+180*d, y, 52*d, 28*d}, "Off;On", &record);
		form.record = .On if record == 1 else .Off;
		ui_text({x, y+32*d, width, 24*d}, "Saving replay can affect measured timings");
	}
	else
	{
		ui_text({x, y, width, 28*d}, "Numerical results only");
	}
	when ODIN_OS == .Windows
	{
		if .Windows_Components in capabilities
		{
			ui_choice_static(&v.ui, 51, {x+width-220*d, y, 220*d, 28*d}, []cstring{"All components", "Common components"}, &form.components);
		}
	}
	y += 64*d;
	footer: f32 = bounds.y+bounds.height-100*d;
	if .Workload_Settings in capabilities
	{
		ui_launch_fields(v, {x, y, width, max(36*d, footer-y-36*d)});
	}
	else
	{
		ui_text({x, y, width, 28*d}, "This case uses its authored workload defaults");
	}
	if form.missing_settings == .Available
	{
		if rl.GuiButton({x, footer, 320*d, 26*d}, "Use defaults for missing saved values")
		{
			v.ui.status, v.ui.viewport_status_owner = launch_fill_missing(form), nil;
		}
	}
	else
	{
		ui_text({x, footer, width, 26*d}, "Benchmark uses existing binaries; Build and benchmark compiles source first");
	}
	selected_count: int = worker_count(form.workers);
	if selected_count == 0 || form.available_workers < 1
	{
		ui_text({x, footer-28*d, width, 24*d}, "%s", "Cannot determine available CPUs" if form.available_workers < 1 else "Select at least one thread count");
		rl.GuiDisable();
	}
	else
	{
		repeats: int;
		admission: command_line.Admission;
		repeats, admission = command_line.parse_integer(strings.string_from_null_terminated_ptr(raw_data(form.repeats[:]), 16));
		if admission == .Ok && repeats > 0
		{
			ui_text({x, footer-28*d, width, 24*d}, "%d thread count%s, %d repeat%s each", selected_count, "" if selected_count == 1 else "s", repeats, "" if repeats == 1 else "s");
		}
	}
	operation: Launch_Operation = .Benchmark;
	if rl.GuiButton({x, footer+32*d, 188*d, 32*d}, "Build and benchmark")
	{
		operation = .Build_And_Benchmark;
	}
	if rl.GuiButton({x+200*d, footer+32*d, 124*d, 32*d}, "Benchmark") || operation == .Build_And_Benchmark
	{
		form.diagnostic = {};
		request: Launch_Request;
		status: scene.Status;
		request, status = launch_admit(form, operation);
		if status == .Ok
		{
			v.request = request;
			form.state = .Requested;
		}
		else if form.diagnostic[0] == 0
		{
			copy(form.diagnostic[:255], "Check workers (1-64), repeats and workload values");
		}
		v.ui.status, v.ui.viewport_status_owner = status, nil;
	}
	rl.GuiEnable();
	if rl.GuiButton({x+336*d, footer+32*d, 100*d, 32*d}, "Cancel") ||
		(!rl.GuiIsLocked() && editing_at_start == 0 && v.ui.dropdown == 0 && rl.IsKeyPressed(.ESCAPE))
	{
		form.state = .Closed;
		form.diagnostic = {};
		v.ui.status, v.ui.viewport_status_owner = .Ok, nil;
		v.ui.text_field, v.ui.dropdown = 0, 0;
	}
	ui_text({x, footer+70*d, width, 26*d}, "%s", strings.string_from_null_terminated_ptr(raw_data(form.diagnostic[:]), 256));
	rl.GuiUnlock();
}

ui_launch_fields :: proc(v: ^Viewer, bounds: rl.Rectangle)
{
	form: ^Benchmark_Launch = &v.launch;
	d: f32 = v.ui.dpi;
	labels: [26]string = {"Shape", "Static shape", "Shape size (X, Y, Z)", "Density", "Layout scale", "Steps", "Timestep (Hz)", "Warmup steps", "Velocity iterations", "Substeps", "Sleep", "Grid (X, Y, Z)", "Spacing (X, Y, Z)", "Spawn height", "Container size (X, Y, Z)", "Island grid (X, Z)", "Island spacing (X, Z)", "Floor size (X, Y, Z)", "Rows", "Projectile count", "Launch step", "Projectile radius", "Projectile density", "Projectile center (X, Y, Z)", "Projectile spacing (X, Y, Z)", "Projectile velocity (X, Y, Z)"};
	indices: [25]int;
	count: int;
	workload, status := support.workload_from_package(benchmark_package(form.package_index));
	if status != .Ok
	{
		return;
	}
	allowed: [support.Workload]support.Option_Set = support.WORKLOAD_OPTIONS;
	for index in 1 ..< len(labels)
	{
		if index in allowed[workload]
		{
			indices[count] = index;
			count += 1;
		}
	}
	columns: int = 2 if bounds.width >= 600*d else 1;
	column_width: f32 = (bounds.width-24*d)/f32(columns);
	row_height: f32 = 62*d;
	if !rl.GuiIsLocked() && rl.IsKeyPressed(.TAB) && v.ui.dropdown == 0
	{
		order: [28]i32;
		order[0], order[1] = 10, 11;
		order_count: int = 2;
		for index in indices[:count]
		{
			if index != 1 && index != 10
			{
				order[order_count] = i32(100+index);
				order_count += 1;
			}
		}
		current: int = -1;
		for id, index in order[:order_count]
		{
			if id == v.ui.text_field
			{
				current = index;
			}
		}
		direction: int = -1 if rl.IsKeyDown(.LEFT_SHIFT) || rl.IsKeyDown(.RIGHT_SHIFT) else 1;
		v.ui.text_field = order[(current+direction+order_count)%order_count];
		v.ui.edit.active = 0;
		for index, ordinal in indices[:count]
		{
			if i32(100+index) == v.ui.text_field
			{
				form.scroll.y = -f32(ordinal/columns)*row_height;
			}
		}
	}
	view: rl.Rectangle;
	rl.GuiScrollPanel(bounds, nil, {0, 0, bounds.width-18*d, f32((count+columns-1)/columns)*row_height+8*d}, &form.scroll, &view);
	for index, ordinal in indices[:count]
	{
		x: f32 = bounds.x+8*d+f32(ordinal%columns)*column_width;
		y: f32 = bounds.y+8*d+f32(ordinal/columns)*row_height+form.scroll.y;
		if y < view.y || y+52*d > view.y+view.height
		{
			continue;
		}
		ui_text({x, y, column_width-16*d, 22*d}, "%s", labels[index]);
		field: ^[128]u8 = &form.fields[index];
		field_bounds: rl.Rectangle = {x, y+24*d, column_width-16*d, 28*d};
		if index == 1
		{
			shape: support.Shape;
			shape, _ = support.parse_shape(strings.string_from_null_terminated_ptr(raw_data(field[:]), 128));
			selected: i32 = 1 if shape == .Hull else 0;
			ui_choice_static(&v.ui, 52, field_bounds, []cstring{"Box", "Hull"}, &selected);
			names: [2]string = {"box", "hull"};
			field^ = {};
			copy(field[:], names[selected]);
		}
		else if index == 10
		{
			selected: i32 = 1 if field[0] == 'e' else 0;
			ui_choice_static(&v.ui, 53, field_bounds, []cstring{"Disabled", "Enabled"}, &selected);
			field^ = {};
			copy(field[:], "enabled" if selected == 1 else "disabled");
		}
		else
		{
			ui_edit(&v.ui, i32(100+index), field_bounds, field[:]);
		}
	}
}
