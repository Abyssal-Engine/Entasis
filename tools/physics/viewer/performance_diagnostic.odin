package physics_viewer

import "base:runtime"
import "core:fmt"
import "core:os"
import "core:time"
import scene "entasis_tools:physics/scene"

Performance_Diagnostic_State :: enum
{
	Inactive, Collecting, Finished,
}

Performance_Diagnostic_Frame :: struct
{
	frame: Performance_Frame,
	native: scene.Availability,
	gpu: Performance_GPU_Status,
	gpu_ns: u64,
}

Performance_Diagnostic :: struct
{
	state: Performance_Diagnostic_State,
	requested, completed: int,
	rows: []Performance_Diagnostic_Frame,
	output: string,
	graphics: Performance_Graphics,
}

performance_diagnostic_start :: proc(p: ^Performance, count: int, output: string) -> scene.Status
{
	if p.diagnostic.state != .Inactive || count <= 0 || count > 1_000_000 || len(output) == 0
	{
		return .Invalid_Data;
	}
	rows: []Performance_Diagnostic_Frame;
	error: runtime.Allocator_Error;
	rows, error = make([]Performance_Diagnostic_Frame, count);
	if error != nil
	{
		return .Out_Of_Memory;
	}
	p.diagnostic = {state=.Collecting, requested=count, rows=rows, output=output};
	performance_graphics_start(&p.diagnostic.graphics);
	fmt.printf("VIEWER_DIAGNOSTIC requested=%d row_bytes=%d timing_output=%s\n",
		count, u64(count)*size_of(Performance_Diagnostic_Frame), output);
	return .Ok;
}

performance_diagnostic_record_frame :: proc(p: ^Performance, frame: Performance_Frame)
{
	d: ^Performance_Diagnostic = &p.diagnostic;
	if d.state != .Collecting
	{
		return;
	}
	// asynchronous results may already occupy the GPU fields of an earlier row
	// assign only CPU data and preserve the query's independent ownership
	d.rows[d.completed].frame = frame;
	d.rows[d.completed].native = p.native_available;
	d.completed += 1;
}

performance_diagnostic_finish :: proc(p: ^Performance) -> scene.Status
{
	d: ^Performance_Diagnostic = &p.diagnostic;
	if d.state != .Collecting
	{
		return .Ok;
	}
	d.state = .Finished;
	// drain only available results outside the measured frames. unfinished
	// queries remain explicit. no result read or graphics finish forces a stall
	started: time.Tick = time.tick_now();
	for
	{
		performance_graphics_collect(p);
		if d.graphics.pending == {} || time.tick_since(started) >= 200*time.Millisecond
		{
			break;
		}
		time.sleep(time.Millisecond);
	}
	file: ^os.File;
	error: os.Error;
	file, error = os.open(d.output, {.Write, .Create, .Excl});
	if error != nil
	{
		return .File_Error;
	}
	defer os.close(file);
	buffer: [4096]u8;
	line: string = fmt.bprintf(buffer[:], "%s\n", "frame,mode,scenario,start_tick,tick,cuts,wall_ns,native_timing,update_calls,update_ns,physics_calls,physics_ns,cut_calls,cut_ns,reconcile_calls,reconcile_ns,target_prepare_calls,target_prepare_ns,transform_upload_calls,transform_upload_ns,draw_submit_calls,draw_submit_ns,composite_calls,composite_ns,ui_calls,ui_ns,render_calls,render_ns,present_calls,present_ns,gpu_status,gpu_elapsed_ns,draws,visible_instances,culled_instances,transform_upload_bytes,geometry_upload_bytes,live_geometries,retired_geometries,cpu_reserved_bytes,gpu_reserved_bytes,renderer,visibility_status,submitted_instances,indirect_pending_frames,compute_dispatches,gl_errors");
	written: int;
	written, error = os.write(file, buffer[:len(line)]);
	if error != nil || written != len(line)
	{
		return .File_Error;
	}
	scenario: [258]u8;
	scenario_length: int = 1;
	scenario[0] = '"';
	for value in p.scenario[:p.scenario_length]
	{
		scenario[scenario_length] = value;
		scenario_length += 1;
		if value == '"'
		{
			scenario[scenario_length] = value;
			scenario_length += 1;
		}
	}
	scenario[scenario_length] = '"';
	scenario_length += 1;
	for row in d.rows[:d.completed]
	{
		f: Performance_Frame = row.frame;
		gpu_ns: i64 = i64(row.gpu_ns) if row.gpu == .Ready else -1;
		line = fmt.bprintf(buffer[:], "%d,%v,%s,%d,%d,%d,%d,%v,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%v,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%v,%v,%d,%d,%d,%d\n",
			f.number, p.mode, string(scenario[:scenario_length]), f.start_tick, f.tick, f.cuts, i64(f.wall), row.native,
			f.step.calls, i64(f.step.total), f.physics.calls, i64(f.physics.total), f.cut.calls, i64(f.cut.total),
			f.reconcile.calls, i64(f.reconcile.total), f.target_prepare.calls, i64(f.target_prepare.total),
			f.transform_upload.calls, i64(f.transform_upload.total), f.draw_submit.calls, i64(f.draw_submit.total),
			f.composite.calls, i64(f.composite.total), f.ui.calls, i64(f.ui.total), f.render.calls, i64(f.render.total),
			f.present.calls, i64(f.present.total), row.gpu, gpu_ns,
			f.geometry.draws, f.geometry.visible, f.geometry.culled, f.geometry.transform_upload_bytes,
			f.geometry.geometry_upload_bytes, f.geometry.live_geometries, f.geometry.retired_geometries,
			f.geometry.cpu_reserved_bytes, f.geometry.gpu_reserved_bytes, f.geometry.renderer, f.geometry.visibility,
			f.geometry.submitted_instances, f.geometry.pending_frames, f.geometry.compute_dispatches, f.geometry.gl_errors);
		written, error = os.write(file, buffer[:len(line)]);
		if error != nil || written != len(line)
		{
			return .File_Error;
		}
	}
	fmt.printf("VIEWER_DIAGNOSTIC completed=%d requested=%d gpu_submitted=%d gpu_ready=%d gpu_dropped=%d gpu_pending=%d timing_output=%s\n",
		d.completed, d.requested, d.graphics.submitted, d.graphics.ready, d.graphics.dropped,
		card(d.graphics.pending), d.output);
	return .Ok;
}

performance_diagnostic_destroy :: proc(p: ^Performance)
{
	if p.diagnostic.state == .Inactive
	{
		return;
	}
	performance_graphics_destroy(&p.diagnostic.graphics);
	delete(p.diagnostic.rows);
	p.diagnostic = {};
}
