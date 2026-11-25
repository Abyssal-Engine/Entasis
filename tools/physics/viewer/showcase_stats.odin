package physics_viewer

import precision_breach_art "entasis_examples:showcases/destruction_precision_breach/presentation"
import moving_front_art "entasis_examples:showcases/destruction_moving_front/presentation"
import blast_cover_art "entasis_examples:showcases/destruction_blast_cover/presentation"
import connectivity_art "entasis_examples:showcases/destruction_connectivity/presentation"
import slice_art "entasis_examples:showcases/destruction_slice/presentation"
import citadel_art "entasis_examples:showcases/destruction_citadel/presentation"
import showcase_art "entasis_tools:physics/presentation"
import "core:fmt"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"

Showcase_Stats :: struct
{
	available: scene.Availability,
	tick: u64,
	physics_available, solver_available: scene.Availability,
	physics_latest_ms, physics_avg_ms, physics_peak_ms: f64,
	destruction: Performance_Metric,
	workers, iterations, substeps: i32,
	phase: scene.Phase,
	values: [7]f64,
	present: bit_set[0..<7; u8],
}

showcase_metrics :: proc(presentation: showcase_art.Showcase) -> showcase_art.Showcase_Metrics
{
	switch presentation
	{
	case .Standard: return {};
	case .Citadel: return citadel_art.METRICS;
	case .Slice: return slice_art.METRICS;
	case .Connectivity: return connectivity_art.METRICS;
	case .Blast_Cover: return blast_cover_art.METRICS;
	case .Moving_Front: return moving_front_art.METRICS;
	case .Precision_Breach: return precision_breach_art.METRICS;
	}
	unreachable();
}

showcase_stats_capture :: proc(v: ^Viewer, pane: ^Pane, frame: ^scene.Frame)
{
	metrics: showcase_art.Showcase_Metrics = showcase_metrics(pane.renderer.presentation);
	pane.showcase_stats = {available=.Available, tick=frame.tick, phase=frame.phase};
	if v.mode == .Live
	{
		pane.showcase_stats.solver_available = v.live.step_timing.availability;
		pane.showcase_stats.workers = v.live.step_timing.workers;
		pane.showcase_stats.iterations = v.live.step_timing.iterations;
		pane.showcase_stats.substeps = v.live.step_timing.substeps;
		physics: ^Performance_Stage = &v.performance.physics;
		if physics.calls > 0
		{
			pane.showcase_stats.physics_available = .Available;
			pane.showcase_stats.physics_latest_ms = f64(physics.last)/1e6;
			pane.showcase_stats.physics_avg_ms = f64(physics.total)/f64(physics.calls)/1e6;
			pane.showcase_stats.physics_peak_ms = f64(physics.worst)/1e6;
		}
		switch metrics.timing
		{
		case .None:
		case .Destruction: pane.showcase_stats.destruction = performance_metric(v.performance.destruction);
		case .Cut: pane.showcase_stats.destruction = performance_metric(v.performance.cut);
		}
	}
	for metric in frame.metrics
	{
		#partial switch metric.kind
		{
		case .Active_Bodies:
			pane.showcase_stats.values[0] = metric.value;
			pane.showcase_stats.present += {0};
		case .Sleeping_Bodies:
			pane.showcase_stats.values[1] = metric.value;
			pane.showcase_stats.present += {1};
		}
		for field, index in metrics.fields[:metrics.field_count]
		{
			if field.kind == metric.kind && (field.format != .Impact || metric.value >= 0)
			{
				pane.showcase_stats.values[index+2] = metric.value;
				pane.showcase_stats.present += {index+2};
				break;
			}
		}
	}
}

showcase_stats_rows :: proc(presentation: showcase_art.Showcase) -> int
{
	metrics: showcase_art.Showcase_Metrics = showcase_metrics(presentation);
	return 5+metrics.row_count+(2 if metrics.timing != .None else 0);
}

showcase_stats_draw :: proc(v: ^Viewer, bounds: rl.Rectangle, scale: f32)
{
	pane: ^Pane = &v.panes[0];
	metrics: showcase_art.Showcase_Metrics = showcase_metrics(pane.renderer.presentation);
	stats: ^Showcase_Stats = &pane.showcase_stats;

	formatted: [7][32]u8;
	values: [7]string;
	for &value in values
	{
		value = "—";
	}
	for slot in 0 ..< 2
	{
		if slot in stats.present
		{
			values[slot] = fmt.bprintf(formatted[slot][:], "%d", int(stats.values[slot]));
		}
	}
	for field, index in metrics.fields[:metrics.field_count]
	{
		slot: int = index+2;
		if slot in stats.present
		{
			values[slot] = showcase_stat_value(formatted[slot][:], field, stats.values[slot]);
		}
	}
	buffer: [64]u8;
	tick: string = "—";
	if stats.available == .Available
	{
		tick = fmt.bprintf(buffer[:], "%d", stats.tick);
	}
	row: rl.Rectangle = {bounds.x, bounds.y, bounds.width, 18*scale};
	showcase_stats_row(&v.ui, &row, scale, "Tick", tick);
	bodies: string = fmt.bprintf(buffer[:], "%s active / %s asleep", values[0], values[1]);
	showcase_stats_row(&v.ui, &row, scale, "Bodies", bodies);
	if stats.physics_available == .Available
	{
		latest: string = fmt.bprintf(buffer[:], "%.3f ms", stats.physics_latest_ms);
		showcase_stats_row(&v.ui, &row, scale, "Physics CPU", latest);
		averages: string = fmt.bprintf(buffer[:], "%.3f / %.3f ms", stats.physics_avg_ms, stats.physics_peak_ms);
		showcase_stats_row(&v.ui, &row, scale, "Avg / peak", averages);
	}
	else
	{
		showcase_stats_row(&v.ui, &row, scale, "Physics CPU", "—");
		showcase_stats_row(&v.ui, &row, scale, "Avg / peak", "—");
	}
	solver: string = "—";
	if stats.solver_available == .Available
	{
		solver = fmt.bprintf(buffer[:], "%d / %dx%d", stats.workers, stats.iterations, stats.substeps);
	}
	showcase_stats_row(&v.ui, &row, scale, "Workers / solver", solver);
	for metric_row in metrics.rows[:metrics.row_count]
	{
		showcase_stats_row(&v.ui, &row, scale, metric_row.label, values[metric_row.slots[0]+2],
			values[metric_row.slots[1]+2] if metric_row.count == 2 else "");
	}
	if metrics.timing != .None
	{
		timing: Performance_Metric = stats.destruction;
		latest, averages: string = "—", "—";
		if timing.calls > 0
		{
			latest = fmt.bprintf(buffer[:], "%.3f ms", f64(timing.last_ns)/1e6);
		}
		showcase_stats_row(&v.ui, &row, scale, "Destruction CPU", latest);
		if timing.calls > 0
		{
			averages = fmt.bprintf(buffer[:], "%.3f / %.3f ms", f64(timing.total_ns)/f64(timing.calls)/1e6, f64(timing.worst_ns)/1e6);
		}
		showcase_stats_row(&v.ui, &row, scale, "Destroy avg / peak", averages);
	}
}

showcase_stats_row :: proc(ui: ^UI, row: ^rl.Rectangle, scale: f32, label, value: string, second: string = "")
{
	size: f32 = 14*scale;
	label_width: f32 = 136*scale;
	value_bounds: rl.Rectangle = {row.x+label_width, row.y, row.width-label_width, row.height};
	performance_ui_text(ui, {row.x, row.y, label_width, row.height}, size, SHOWCASE_MUTED, .Left, "%s", label);
	if second != ""
	{
		separator: f32 = 42*scale;
		performance_ui_text(ui, {value_bounds.x+separator, row.y, 10*scale, row.height}, size, SHOWCASE_MUTED, .Left, "/");
		performance_ui_text(ui, {value_bounds.x+separator+12*scale, row.y, value_bounds.width-separator-12*scale, row.height},
			size, SHOWCASE_TEXT, .Left, "%s", second);
		value_bounds.width = separator;
	}
	performance_ui_text(ui, value_bounds, size, SHOWCASE_TEXT, .Left, "%s", value);
	row.y += row.height;
}

showcase_stat_value :: proc(out: []u8, field: showcase_art.Metric, value: f64) -> string
{
	switch field.format
	{
	case .Count, .Impact: return fmt.bprintf(out, "%d", int(value));
	case .Sources: return fmt.bprintf(out, "%d / %d", int(value), field.denominator);
	case .Percent: return fmt.bprintf(out, "%.0f%%", value*100);
	case .Position: return fmt.bprintf(out, "%+.1f", value);
	case .Direction: return "-X" if value < 0 else "+X";
	case .Advancing: return "Advancing" if value != 0 else "Held";
	case .Span: return "Released" if value != 0 else "Supported";
	}
	unreachable();
}
