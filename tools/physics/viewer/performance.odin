package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:fmt"
import "core:time"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

Performance_Stage :: struct
{
	calls: u64,
	last, total, worst: time.Duration,
	worst_tick: u64,
	frame_calls: u64,
	frame_total: time.Duration,
}

Performance_Metric :: struct
{
	calls: u64,
	last_ns, total_ns, worst_ns: i64,
	worst_tick: u64,
}

Performance_Snapshot :: struct
{
	availability: scene.Availability,
	input, physics, simulation, cut, reconcile, frame: Performance_Metric,
	recent_fps: f64,
	tick: u64,
	workers, iterations, substeps: i32,
	cuts: int,
	impact_available: scene.Availability,
	impact_tick: u64,
	impact_physics_ns, impact_simulation_ns: i64,
	impact_frame: Performance_Frame,
}

Performance_Frame_Stage :: struct
{
	calls: u64,
	total: time.Duration,
}

Renderer_Frame_Counts :: struct
{
	renderer: rendering.Renderer_Mode,
	visibility: scene.Availability,
	submitted_instances, pending_frames, compute_dispatches, gl_errors: u64,
	draws, visible, culled, transform_upload_bytes, geometry_upload_bytes: u64,
	live_geometries, retired_geometries, cpu_reserved_bytes, gpu_reserved_bytes: u64,
}

Performance_Frame :: struct
{
	number: u64,
	geometry: Renderer_Frame_Counts,
	wall: time.Duration,
	start_tick, tick: u64,
	cuts: int,
	input, physics, cut, step, reconcile, render, present: Performance_Frame_Stage,
	target_prepare, transform_upload, draw_submit, composite, ui: Performance_Frame_Stage,
}

Performance_Live_Progress :: struct
{
	samples, initial_tick, final_tick: int,
	started: time.Tick,
	wall: time.Duration,
	credited, timestep, initial_debt, final_debt: f64,
}

Performance :: struct
{
	collecting, reported: scene.Availability,
	frame_open: scene.Availability,
	native_available: scene.Availability,
	mode: Mode,
	scenario: [128]u8,
	scenario_length: int,
	scenario_truncated: scene.Availability,
	width, height, render_scale: i32,
	speed: int,
	initial_tick, final_tick: u64,
	cuts: int,
	completion: scene.Completion,
	frame_started: time.Tick,
	frame_initial_tick: u64,
	live_progress: Performance_Live_Progress,
	frames, over_16_67, over_33_33, over_100: u64,
	frame_last, frame_total, frame_worst: time.Duration,
	input, step, physics, cut, destruction, reconcile, render, present: Performance_Stage,
	target_prepare, transform_upload, draw_submit, composite, ui: Performance_Stage,
	diagnostic: Performance_Diagnostic,
	workers, iterations, substeps: i32,
	last_cut_count: int,
	impact_available: scene.Availability,
	impact_tick: u64,
	impact_physics_ns, impact_simulation_ns: i64,
	hud_elapsed: time.Duration,
	snapshot: Performance_Snapshot,
	worst_frame, impact_frame: Performance_Frame,
	initial_shader, final_shader, initial_sprite, final_sprite: u32,
	initial_mesh_uploads, mesh_uploads, buffer_growths: u64,
	geometry_count, entity_count: int,
	geometry: Renderer_Frame_Counts,
	previous_geometry_upload_bytes: u64,
}

performance_metric :: proc(stage: Performance_Stage) -> Performance_Metric
{
	return {stage.calls, i64(stage.last), i64(stage.total), i64(stage.worst), stage.worst_tick};
}

performance_publish :: proc(p: ^Performance)
{
	recent_fps: f64 = p.snapshot.recent_fps;
	if p.hud_elapsed > 0
	{
		recent_fps = f64(p.frames-p.snapshot.frame.calls)*f64(time.Second)/f64(p.hud_elapsed);
	}
	p.snapshot = {
		availability=p.native_available, input=performance_metric(p.input), physics=performance_metric(p.physics),
		simulation=performance_metric(p.step), cut=performance_metric(p.cut), reconcile=performance_metric(p.reconcile),
		frame={p.frames, i64(p.frame_last), i64(p.frame_total), i64(p.frame_worst), p.worst_frame.tick},
		recent_fps=recent_fps,
		tick=p.final_tick, workers=p.workers, iterations=p.iterations, substeps=p.substeps, cuts=p.cuts,
		impact_available=p.impact_available, impact_tick=p.impact_tick,
		impact_physics_ns=p.impact_physics_ns, impact_simulation_ns=p.impact_simulation_ns,
		impact_frame=p.impact_frame,
	};
	p.hud_elapsed = 0;
}

performance_reset_values :: proc(p: ^Performance, timing: scenarios.Step_Timing = {})
{
	performance_diagnostic_destroy(p);
	p^ = {native_available=timing.availability, workers=timing.workers, iterations=timing.iterations,
		substeps=timing.substeps, initial_tick=u64(timing.tick), final_tick=u64(timing.tick),
		cuts=timing.cut_count, last_cut_count=timing.cut_count};
	performance_publish(p);
}

performance_start_content :: proc(v: ^Viewer)
{
	performance_report(&v.performance);
	timing: scenarios.Step_Timing;
	if v.mode == .Live
	{
		timing = v.live.step_timing;
	}
	performance_reset_values(&v.performance, timing);
	if v.count == 0 || (v.mode != .Live && v.mode != .Replay)
	{
		return;
	}
	p: ^Performance = &v.performance;
	p.mode, p.speed = v.mode, v.cursor.speed;
	id: string;
	if v.mode == .Live
	{
		catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
		id = catalog[v.live.recipe.scenario].id;
	}
	else
	{
		id = v.panes[v.active_pane].reader.metadata.scenario;
	}
	p.scenario_length = min(len(id), len(p.scenario));
	for index in 0 ..< p.scenario_length
	{
		p.scenario[index] = id[index];
	}
	p.scenario_truncated = .Available if len(id) > len(p.scenario) else .Unavailable;
	p.initial_tick = packet(v, v.active_pane).frame.tick;
	p.final_tick = p.initial_tick;
	p.initial_shader = v.panes[v.active_pane].renderer.shader.id;
	p.initial_sprite = v.panes[v.active_pane].renderer.impact_sprite.id;
	p.initial_mesh_uploads = v.panes[v.active_pane].renderer.mesh_uploads;
	performance_publish(p);
}

performance_begin_sample :: proc(p: ^Performance, tick: u64, playback: scene.Playback, phase: scene.Phase)
{
	p.frame_open = .Available;
	p.collecting = .Available if playback == .Running && phase != .Completed else .Unavailable;
	p.frame_initial_tick = tick;
	p.input.frame_calls, p.input.frame_total = 0, 0;
	p.step.frame_calls, p.step.frame_total = 0, 0;
	p.physics.frame_calls, p.physics.frame_total = 0, 0;
	p.cut.frame_calls, p.cut.frame_total = 0, 0;
	p.reconcile.frame_calls, p.reconcile.frame_total = 0, 0;
	p.render.frame_calls, p.render.frame_total = 0, 0;
	p.present.frame_calls, p.present.frame_total = 0, 0;
	p.target_prepare.frame_calls, p.target_prepare.frame_total = 0, 0;
	p.transform_upload.frame_calls, p.transform_upload.frame_total = 0, 0;
	p.draw_submit.frame_calls, p.draw_submit.frame_total = 0, 0;
	p.composite.frame_calls, p.composite.frame_total = 0, 0;
	p.ui.frame_calls, p.ui.frame_total = 0, 0;
	if phase == .Completed
	{
		p.frame_open = .Unavailable;
	}
}

performance_begin_frame :: proc(v: ^Viewer)
{
	p: ^Performance = &v.performance;
	p.collecting, p.frame_open = .Unavailable, .Unavailable;
	for &pane in v.panes[:v.count]
	{
		pane.renderer.submitted_draws, pane.renderer.upload_bytes = 0, 0;
	}
	if v.count == 0 || (v.mode != .Live && v.mode != .Replay)
	{
		return;
	}
	frame: ^scene.Frame = &packet(v, v.active_pane).frame;
	performance_begin_sample(p, frame.tick, v.cursor.playback, frame.phase);
	p.frame_started = time.tick_now();
	p.width, p.height = rl.GetScreenWidth(), rl.GetScreenHeight();
	p.render_scale = viewport_render_scale(v);
	p.speed = v.cursor.speed;
}

performance_record_live_progress :: proc(v: ^Viewer, elapsed: f64)
{
	p: ^Performance = &v.performance;
	clock: ^Performance_Live_Progress = &p.live_progress;
	speeds: [6]f64 = scene.SPEEDS;
	if v.mode != .Live || v.live.recipe.input != .Live || v.live.axis != .Physics ||
		v.cursor.playback != .Running || speeds[v.cursor.speed] != 1 || p.collecting != .Available
	{
		clock^ = {};
		return;
	}
	if p.frames == 0
	{
		return;
	}
	// GetFrameTime credits the preceding presentation. anchor after consuming
	// the first measured frame so window setup is outside both clock spans
	if clock.samples == 0
	{
		clock.started, clock.initial_tick = p.frame_started, v.live.tick;
		clock.initial_debt, clock.timestep = v.cursor.accumulator, f64(v.live.timestep);
	}
	else
	{
		clock.credited += elapsed;
		clock.wall = time.tick_diff(clock.started, p.frame_started);
	}
	clock.final_tick, clock.final_debt = v.live.tick, v.cursor.accumulator;
	clock.samples += 1;
}

performance_add_stage :: proc(stage: ^Performance_Stage, elapsed: time.Duration, tick: u64, collecting: scene.Availability)
{
	stage.calls += 1;
	stage.last = elapsed;
	stage.total += elapsed;
	if stage.calls == 1 || elapsed > stage.worst
	{
		stage.worst, stage.worst_tick = elapsed, tick;
	}
	if collecting == .Available
	{
		stage.frame_calls += 1;
		stage.frame_total += elapsed;
	}
}

performance_record_step :: proc(p: ^Performance, timing: scenarios.Step_Timing, tick: u64, elapsed: time.Duration)
{
	performance_add_stage(&p.step, elapsed, tick, p.collecting);
	p.final_tick = tick;
	p.native_available = timing.availability;
	if timing.availability != .Available
	{
		return;
	}
	p.workers, p.iterations, p.substeps = timing.workers, timing.iterations, timing.substeps;
	if timing.physics_ns >= 0
	{
		performance_add_stage(&p.physics, time.Duration(timing.physics_ns), u64(timing.tick), p.collecting);
	}
	if timing.cut_count > p.last_cut_count
	{
		performance_add_stage(&p.cut, time.Duration(timing.cut_ns), u64(timing.tick), p.collecting);
	}
	if timing.destruction_sample == .Available
	{
		performance_add_stage(&p.destruction, time.Duration(timing.destruction_ns), u64(timing.tick), .Unavailable);
	}
	p.cuts, p.last_cut_count = timing.cut_count, timing.cut_count;
	if p.impact_tick == 0 && timing.impact_tick > 0 && timing.tick == timing.impact_tick
	{
		p.impact_tick = u64(timing.impact_tick);
		p.impact_physics_ns, p.impact_simulation_ns = timing.physics_ns, i64(elapsed);
	}
}

performance_tick :: proc(p: ^Performance) -> time.Tick
{
	if p.collecting == .Available
	{
		return time.tick_now();
	}
	return {};
}

performance_end_stage :: proc(p: ^Performance, stage: ^Performance_Stage, started: time.Tick)
{
	if p.collecting != .Available
	{
		return;
	}
	performance_add_stage(stage, time.tick_since(started), p.final_tick, .Available);
}

performance_record_frame :: proc(p: ^Performance, elapsed: time.Duration, tick: u64, cuts: int,
	phase: scene.Phase, playback: scene.Playback)
{
	p.frame_open = .Unavailable;
	if p.collecting != .Available
	{
		return;
	}
	p.collecting = .Unavailable;
	p.frames += 1;
	p.frame_last = elapsed;
	p.frame_total += elapsed;
	p.final_tick, p.cuts = tick, cuts;
	if phase == .Completed
	{
		p.completion = .Completed;
	}
	if elapsed > 16_670_000
	{
		p.over_16_67 += 1;
	}
	if elapsed > 33_330_000
	{
		p.over_33_33 += 1;
	}
	if elapsed > 100_000_000
	{
		p.over_100 += 1;
	}
	frame: Performance_Frame = {
		number=p.frames, geometry=p.geometry, wall=elapsed, start_tick=p.frame_initial_tick, tick=p.final_tick, cuts=p.cuts,
		input={calls=p.input.frame_calls, total=p.input.frame_total},
		physics={calls=p.physics.frame_calls, total=p.physics.frame_total},
		cut={calls=p.cut.frame_calls, total=p.cut.frame_total},
		step={calls=p.step.frame_calls, total=p.step.frame_total},
		reconcile={calls=p.reconcile.frame_calls, total=p.reconcile.frame_total},
		render={calls=p.render.frame_calls, total=p.render.frame_total},
		present={calls=p.present.frame_calls, total=p.present.frame_total},
		target_prepare={calls=p.target_prepare.frame_calls, total=p.target_prepare.frame_total},
		transform_upload={calls=p.transform_upload.frame_calls, total=p.transform_upload.frame_total},
		draw_submit={calls=p.draw_submit.frame_calls, total=p.draw_submit.frame_total},
		composite={calls=p.composite.frame_calls, total=p.composite.frame_total},
		ui={calls=p.ui.frame_calls, total=p.ui.frame_total},
	};
	performance_diagnostic_record_frame(p, frame);
	if elapsed > p.frame_worst
	{
		p.frame_worst = elapsed;
		p.worst_frame = frame;
	}
	impact_completed: scene.Availability = .Unavailable;
	// finalize the impact after CPU mesh preparation and EndDrawing, keeping
	// every update covered by that display frame
	if p.impact_available != .Available && p.impact_tick > frame.start_tick && p.impact_tick <= frame.tick
	{
		p.impact_frame = frame;
		p.impact_available, impact_completed = .Available, .Available;
	}
	p.hud_elapsed += elapsed;
	if p.snapshot.frame.calls == 0 || p.hud_elapsed >= 250*time.Millisecond ||
		phase == .Completed || playback != .Running || impact_completed == .Available
	{
		performance_publish(p);
	}
}

performance_end_frame :: proc(v: ^Viewer)
{
	p: ^Performance = &v.performance;
	if p.collecting != .Available || v.count == 0 || (v.mode != .Live && v.mode != .Replay)
	{
		p.frame_open = .Unavailable;
		return;
	}
	frame: ^scene.Frame = &packet(v, v.active_pane).frame;
	r: ^rendering.Renderer = &v.panes[v.active_pane].renderer;
	p.final_shader, p.final_sprite = r.shader.id, r.impact_sprite.id;
	p.mesh_uploads, p.buffer_growths = r.mesh_uploads, r.buffer_growths;
	p.geometry_count, p.entity_count = r.geometry_count, r.entity_count;
	p.geometry = {renderer=r.mode, visibility=.Available if r.mode == .Instanced else .Unavailable,
		submitted_instances=r.visible_instances + r.culled_instances,
		pending_frames=r.indirect.pending_frames, compute_dispatches=r.indirect.dispatches, gl_errors=r.indirect.errors,
		draws=r.submitted_draws, visible=r.visible_instances if r.mode == .Instanced else 0, culled=r.culled_instances if r.mode == .Instanced else 0,
		transform_upload_bytes=r.upload_bytes,
		geometry_upload_bytes=r.geometry_upload_bytes - min(r.geometry_upload_bytes, p.previous_geometry_upload_bytes),
		live_geometries=r.live_geometries, retired_geometries=r.retired_geometries,
		cpu_reserved_bytes=r.bytes - r.gpu_bytes, gpu_reserved_bytes=r.gpu_bytes};
	p.previous_geometry_upload_bytes = r.geometry_upload_bytes;
	for metric in frame.metrics
	{
		if metric.kind == .Operation_Index
		{
			p.cuts = int(metric.value);
		}
	}
	performance_record_frame(p, time.tick_since(p.frame_started), frame.tick, p.cuts, frame.phase, v.cursor.playback);
	if p.completion == .Completed
	{
		performance_report(p);
	}
}

performance_stage_average :: proc(stage: Performance_Stage) -> f64
{
	return f64(stage.total)/f64(stage.calls)/f64(time.Millisecond) if stage.calls > 0 else 0;
}

performance_report :: proc(p: ^Performance)
{
	if p.frames == 0 || p.reported == .Available
	{
		return;
	}
	p.reported = .Available;
	speeds: [6]f64 = scene.SPEEDS;
	average: f64 = f64(p.frame_total)/f64(p.frames)/f64(time.Millisecond);
	fmt.printf("VIEWER_PERF mode=%v scenario=%s scenario_truncated=%v window=%dx%d render_scale=%d frames=%d initial_tick=%d final_tick=%d completion=%v cuts=%d speed=%.2fx\n",
		p.mode, string(p.scenario[:p.scenario_length]), p.scenario_truncated, p.width, p.height, p.render_scale,
		p.frames, p.initial_tick, p.final_tick, p.completion, p.cuts, speeds[p.speed]);
	clock: Performance_Live_Progress = p.live_progress;
	if clock.samples > 1
	{
		fmt.printf("VIEWER_PERF live_clock_samples=%d initial_tick=%d final_tick=%d timestep_s=%.12f credited_s=%.12f wall_s=%.12f initial_debt_s=%.12f final_debt_s=%.12f frame_worst_ns=%d physics_worst_ns=%d\n",
			clock.samples, clock.initial_tick, clock.final_tick, clock.timestep, clock.credited, f64(clock.wall)/f64(time.Second),
			clock.initial_debt, clock.final_debt, i64(p.frame_worst), i64(p.physics.worst));
	}
	fmt.printf("VIEWER_PERF frame_avg_ms=%.3f frame_worst_ms=%.3f average_fps=%.3f running_ms=%.3f over_16_67_ms=%d over_33_33_ms=%d over_100_ms=%d\n",
		average, f64(p.frame_worst)/f64(time.Millisecond), 1000/average, f64(p.frame_total)/f64(time.Millisecond),
		p.over_16_67, p.over_33_33, p.over_100);
	fmt.printf("VIEWER_PERF input_calls=%d input_total_ms=%.3f input_avg_ms=%.3f input_worst_ms=%.3f input_worst_tick=%d\n",
		p.input.calls, f64(p.input.total)/f64(time.Millisecond), performance_stage_average(p.input),
		f64(p.input.worst)/f64(time.Millisecond), p.input.worst_tick);
	fmt.printf("VIEWER_PERF cpu_step_calls=%d step_total_ms=%.3f step_avg_ms=%.3f step_worst_ms=%.3f reconcile_calls=%d reconcile_total_ms=%.3f reconcile_avg_ms=%.3f reconcile_worst_ms=%.3f render_calls=%d render_total_ms=%.3f render_avg_ms=%.3f render_worst_ms=%.3f present_calls=%d present_total_ms=%.3f present_avg_ms=%.3f present_worst_ms=%.3f\n",
		p.step.calls, f64(p.step.total)/f64(time.Millisecond), performance_stage_average(p.step), f64(p.step.worst)/f64(time.Millisecond),
		p.reconcile.calls, f64(p.reconcile.total)/f64(time.Millisecond), performance_stage_average(p.reconcile), f64(p.reconcile.worst)/f64(time.Millisecond),
		p.render.calls, f64(p.render.total)/f64(time.Millisecond), performance_stage_average(p.render), f64(p.render.worst)/f64(time.Millisecond),
		p.present.calls, f64(p.present.total)/f64(time.Millisecond), performance_stage_average(p.present), f64(p.present.worst)/f64(time.Millisecond));
	fmt.printf("VIEWER_PERF worst_frame_start_tick=%d worst_frame_tick=%d worst_frame_cuts=%d worst_frame_ms=%.3f worst_frame_step_calls=%d worst_frame_step_total_ms=%.3f worst_frame_reconcile_calls=%d worst_frame_reconcile_total_ms=%.3f worst_frame_render_calls=%d worst_frame_render_total_ms=%.3f worst_frame_present_calls=%d worst_frame_present_total_ms=%.3f\n",
		p.worst_frame.start_tick, p.worst_frame.tick, p.worst_frame.cuts, f64(p.frame_worst)/f64(time.Millisecond),
		p.worst_frame.step.calls, f64(p.worst_frame.step.total)/f64(time.Millisecond),
		p.worst_frame.reconcile.calls, f64(p.worst_frame.reconcile.total)/f64(time.Millisecond),
		p.worst_frame.render.calls, f64(p.worst_frame.render.total)/f64(time.Millisecond),
		p.worst_frame.present.calls, f64(p.worst_frame.present.total)/f64(time.Millisecond));
	fmt.printf("VIEWER_PERF worst_frame_input_calls=%d worst_frame_input_total_ms=%.3f\n",
		p.worst_frame.input.calls, f64(p.worst_frame.input.total)/f64(time.Millisecond));
	fmt.printf("VIEWER_RENDER_COUNTS renderer=%v visibility=%v submitted_instances=%d visible=%d culled=%d draws=%d pending_frames=%d compute_dispatches=%d gl_errors=%d cpu_reserved_bytes=%d gpu_reserved_bytes=%d\n",
		p.geometry.renderer, p.geometry.visibility, p.geometry.submitted_instances, p.geometry.visible, p.geometry.culled,
		p.geometry.draws, p.geometry.pending_frames, p.geometry.compute_dispatches, p.geometry.gl_errors, p.geometry.cpu_reserved_bytes, p.geometry.gpu_reserved_bytes);
	fmt.printf("VIEWER_PERF shader_initial_id=%d shader_final_id=%d sprite_initial_id=%d sprite_final_id=%d mesh_uploads_initial=%d mesh_uploads_final=%d instance_buffer_growths=%d geometry_count=%d entity_count=%d\n",
		p.initial_shader, p.final_shader, p.initial_sprite, p.final_sprite, p.initial_mesh_uploads,
		p.mesh_uploads, p.buffer_growths, p.geometry_count, p.entity_count);
	fmt.printf("VIEWER_PERF native_timing=%v workers=%d iterations=%d substeps=%d physics_calls=%d physics_avg_ms=%.3f physics_worst_ms=%.3f physics_worst_tick=%d simulation_worst_tick=%d cut_calls=%d cut_avg_ms=%.3f cut_worst_ms=%.3f cut_worst_tick=%d impact_available=%v impact_tick=%d impact_physics_ms=%.3f impact_simulation_ms=%.3f\n",
		p.native_available, p.workers, p.iterations, p.substeps, p.physics.calls,
		performance_stage_average(p.physics), f64(p.physics.worst)/f64(time.Millisecond), p.physics.worst_tick,
		p.step.worst_tick, p.cut.calls, performance_stage_average(p.cut), f64(p.cut.worst)/f64(time.Millisecond),
		p.cut.worst_tick, p.impact_available, p.impact_tick,
		f64(p.impact_physics_ns)/f64(time.Millisecond), f64(p.impact_simulation_ns)/f64(time.Millisecond));
	impact: Performance_Frame = p.impact_frame;
	fmt.printf("VIEWER_PERF impact_frame_available=%v impact_frame_number=%d impact_frame_start_tick=%d impact_frame_tick=%d impact_frame_ms=%.3f impact_frame_physics_calls=%d impact_frame_physics_ms=%.3f impact_frame_cut_calls=%d impact_frame_cut_ms=%.3f impact_frame_update_calls=%d impact_frame_update_ms=%.3f impact_frame_mesh_calls=%d impact_frame_mesh_ms=%.3f impact_frame_render_ms=%.3f impact_frame_present_wait_ms=%.3f\n",
		p.impact_available, impact.number, impact.start_tick, impact.tick, f64(impact.wall)/f64(time.Millisecond),
		impact.physics.calls, f64(impact.physics.total)/f64(time.Millisecond),
		impact.cut.calls, f64(impact.cut.total)/f64(time.Millisecond),
		impact.step.calls, f64(impact.step.total)/f64(time.Millisecond),
		impact.reconcile.calls, f64(impact.reconcile.total)/f64(time.Millisecond),
		f64(impact.render.total)/f64(time.Millisecond), f64(impact.present.total)/f64(time.Millisecond));
}
