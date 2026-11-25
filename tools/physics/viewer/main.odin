package physics_viewer

import showcase_art "entasis_tools:physics/presentation"
import rendering "entasis_tools:physics/viewer/rendering"
import "core:fmt"
import "core:os"
import "core:time"
import rl "vendor:raylib"
import replay "entasis_tools:physics/replay"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"
import results "entasis_tools:benchmark/results"

CONFIGURATION :: #config(ENTASIS_VISUAL_CONFIGURATION, "development");
COMPONENTS :: #config(ENTASIS_BENCHMARK_COMPONENTS, "all");
BACKGROUND :: rl.Color{30, 31, 34, 255};
Pane :: struct
{
	reader: replay.Reader,
	live_display: scene.Scene_Packet,
	renderer: rendering.Renderer,
	policy: showcase_art.Showcase_Policy,
	camera: Camera,
	texture: rl.RenderTexture,
	data_dirty, cached: scene.Availability,
	publication_prepared: scene.Availability,
	publication_filter: rendering.View_Filter,
	cached_camera: Camera,
	cached_filter: rendering.View_Filter,
	showcase_stats: Showcase_Stats,
	target_request: Viewport_Target_Request,
	prepare_status: scene.Status,
	displayed_index: int,
}
Viewer :: struct
{
	panes: [2]Pane,
	live, admitting_live: ^scenarios.Session,
	mode: Mode,
	count: int,
	cursor: scene.Cursor,
	budget, required_bytes, available_bytes: u64,
	budget_scope: scenarios.Step_Budget_Scope,
	ui: UI,
	pairs: [][2]int,
	synchronization: Synchronization,
	camera_link: Camera_Link,
	active_pane: int,
	results: results.Dataset,
	launch: Benchmark_Launch,
	request: Launch_Request,
	benchmark: Benchmark_Run,
	performance: Performance,
	fxaa: Viewport_FXAA,
	slice: Slice_Gesture,
	connectivity: Connectivity_Interaction,
	renderer_mode: rendering.Renderer_Mode,
}
Mode :: enum
{
	Browser, Live, Replay,
}

run :: proc(options: Options, root: string) -> (result: int)
{
	r: scenarios.Recipe;
	status: scene.Status;
	if len(options.scenario)>0 || len(options.recipe)>0
	{
		if len(options.recipe)>0
		{
			bytes: []u8;
			error: os.Error;
			bytes, error = os.read_entire_file(options.recipe, context.allocator);
			if error != nil
			{
				return 2;
			}
			r, status = scenarios.recipe_parse(bytes);
			delete(bytes);
			catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
			if status == .Ok && .Visualization not_in catalog[r.scenario].capabilities
			{
				status = .Unsupported;
			}
		}
		else
		{
			id: scenarios.Scenario;
			if len(options.scenario)>0
			{
				id, status = scenarios.resolve(options.scenario);
			}
			if status == .Ok
			{
				r, status = viewer_example_recipe(id, options.input, options.workers);
			}
		}
		if status != .Ok
		{
			fmt.eprintfln("scenario admission: %v", status);
			return 2;
		}
		if options.diagnostic_frames > 0
		{
			r.input = .Scripted;
		}
	}
	rl.SetTraceLogLevel(.WARNING);
	if options.frame_pacing == .Capped
	{
		rl.SetConfigFlags({.WINDOW_RESIZABLE, .VSYNC_HINT, .MSAA_4X_HINT});
	}
	else
	{
		rl.SetConfigFlags({.WINDOW_RESIZABLE, .MSAA_4X_HINT});
	}
	window_started: time.Tick = time.tick_now();
	rl.InitWindow(options.width, options.height, "Entasis | Examples and benchmark replay");
	window_elapsed: time.Duration = time.tick_since(window_started);
	if !rl.IsWindowReady()
	{
		return 1;
	}
	rl.SetWindowMinSize(640, 480);
	defer rl.CloseWindow();
	rl.SetExitKey(rl.KeyboardKey(0));
	rl.SetTargetFPS(60 if options.frame_pacing == .Capped else 0);
	api: rendering.Renderer_GL;
	capabilities: rendering.Renderer_Capabilities = rendering.renderer_capabilities(&api, options.renderer);
	if options.renderer == .Indirect && capabilities.indirect != .Available
	{
		fmt.eprintln("renderer admission: Unsupported (explicit indirect)");
		return 2;
	}
	v: Viewer = {budget=options.budget, renderer_mode=options.renderer};
	defer viewport_fxaa_close(&v.fxaa);
	v.ui.catalog_selected = {-1, -1};
	v.ui.hovered_pane, v.ui.focused_pane, v.ui.drag_pane = -1, -1, -1;
	v.launch = {package_index=1};
	defer benchmark_run_close(&v.benchmark);
	defer launch_request_close(&v.request);
	defer results.dataset_close(&v.results);
	defer ui_destroy(&v.ui);
	defer
	{
		if (v.live != nil && v.live.state == .Cleanup_Blocked) ||
			(v.admitting_live != nil && v.admitting_live.state == .Cleanup_Blocked)
		{
			fmt.eprintln("viewer shutdown: native cleanup remains blocked");
			result = 1;
		}
		else if close_content(&v) != .Ok
		{
			fmt.eprintln("viewer shutdown: native cleanup failed");
			result = 1;
		}
	}
	defer performance_diagnostic_destroy(&v.performance);
	defer if v.performance.diagnostic.state == .Collecting
	{
		partial_status: scene.Status = performance_diagnostic_finish(&v.performance);
		if partial_status != .Ok
		{
			fmt.eprintfln("diagnostic partial export: %v", partial_status);
		}
	}
	defer performance_report(&v.performance);
	font_started: time.Tick = time.tick_now();
	status = ui_style(&v.ui);
	font_elapsed: time.Duration = time.tick_since(font_started);
	if status != .Ok
	{
		fmt.eprintfln("UI font: %v", status);
		return 1;
	}
	content_started: time.Tick = time.tick_now();
	if len(options.replay)>0
	{
		status=open_replays(&v, options.replay, options.compare);
	}
	else if len(options.scenario)>0 || len(options.recipe)>0
	{
		status=open_live(&v, r);
	}
	else if len(options.results) > 0
	{
		status = open_results(&v, options.results, options.package_name);
	}
	if status != .Ok
	{
		fmt.eprintfln("open: %v", status);
		return 1;
	}
	if v.count>0
	{
		status=select_frame(&v, options.frame);
		if len(options.screenshot) > 0 && status == .Ok
		{
			v.ui.fit = .Available;
			v.cursor.playback = .Paused;
		}
	}
	if status != .Ok
	{
		fmt.eprintfln("frame: %v", status);
		return 2;
	}
	content_elapsed: time.Duration = time.tick_since(content_started);
	results_refresh(&v);
	if options.diagnostic_frames > 0
	{
		if options.diagnostic_frames > v.cursor.count
		{
			fmt.eprintln("diagnostic frame count exceeds the selected content");
			return 2;
		}
		v.cursor.playback, v.cursor.speed = .Running, 3;
		status = performance_diagnostic_start(&v.performance, options.diagnostic_frames, options.timing_output);
		if status != .Ok
		{
			fmt.eprintfln("diagnostic initialization: %v", status);
			return 1;
		}
		fmt.printf("VIEWER_DIAGNOSTIC_STARTUP window_ns=%d font_ns=%d content_ns=%d frame_pacing=%v logical_timestep=%.9f\n",
			i64(window_elapsed), i64(font_elapsed), i64(content_elapsed), options.frame_pacing, playback_interval(&v));
	}
	rendered_frames: int;
	for
	{
		if rl.WindowShouldClose()
		{
			if options.diagnostic_frames > 0
			{
				fmt.eprintln("diagnostic window closed before its frame bound");
				return 1;
			}
			if v.launch.state == .Running || v.launch.state == .Preparing
			{
				benchmark_run_cancel(&v);
			}
			break;
		}
		if options.diagnostic_frames > 0
		{
			// trial resets pause interactive playback. finite diagnostics own their
			// deterministic progression across those observations
			v.cursor.playback = .Running;
		}
		performance_begin_frame(&v);
		free_all(context.temp_allocator);
		if v.launch.state == .Running
		{
			benchmark_run_poll(&v);
		}
		rl.BeginDrawing();
		rl.ClearBackground(BACKGROUND);
		if options.diagnostic_frames > 0
		{
			rl.GuiLock();
		}
		layout_started: time.Tick;
		if options.diagnostic_frames > 0
		{
			layout_started = performance_tick(&v.performance);
		}
		ui_layout(&v);
		if options.diagnostic_frames > 0
		{
			performance_end_stage(&v.performance, &v.performance.ui, layout_started);
		}
		if v.ui.fit == .Available && v.ui.image_count > 0
		{
			viewer_camera_fit(&v);
			v.ui.fit = .Unavailable;
		}
		if v.launch.state != .Preparing && v.launch.state != .Running && v.launch.state != .Finished
		{
			if options.diagnostic_frames > 0
			{
				if v.performance.diagnostic.completed > 0
				{
					status = select_frame(&v, v.performance.diagnostic.completed);
				}
			}
			else
			{
				status = viewer_shortcuts(&v, v.ui.status);
				viewer_camera_update(&v);
				v.ui.status = status;
				input_started: time.Tick = performance_tick(&v.performance);
				slice_input(&v);
				destruction_showcase_input(&v);
				performance_end_stage(&v.performance, &v.performance.input, input_started);
				status = v.ui.status;
				elapsed: f64 = f64(rl.GetFrameTime());
				status = transport_advance(&v, elapsed, status);
				performance_record_live_progress(&v, elapsed);
			}
			v.ui.status = status;
			if options.diagnostic_frames > 0 && status != .Ok
			{
				fmt.eprintfln("diagnostic frame advance: %v", status);
				return 1;
			}
			performance_graphics_begin(&v.performance);
			render_started: time.Tick = performance_tick(&v.performance);
			render_status: scene.Status = viewport_render(&v);
			if render_status != .Ok
			{
				performance_end_stage(&v.performance, &v.performance.render, render_started);
				fmt.eprintfln("viewport render target: %v", render_status);
				return 1;
			}
			if options.diagnostic_frames > 0 && v.panes[v.active_pane].renderer.mode == .Indirect &&
				v.panes[v.active_pane].renderer.indirect.phase == .Pending
			{
				fmt.eprintln("diagnostic viewport admission: indirect GPU slot pending, displayed frame would be stale");
				return 1;
			}
			if options.diagnostic_frames > 0 && v.ui.status != .Ok
			{
				fmt.eprintfln("diagnostic viewport admission: %v", v.ui.status);
				return 1;
			}
			composite_started: time.Tick;
			if options.diagnostic_frames > 0
			{
				composite_started = performance_tick(&v.performance);
			}
			viewport_composite(&v);
			connectivity_interaction_update(&v, rl.GetFrameTime());
			connectivity_interaction_draw(&v);
			if options.diagnostic_frames > 0
			{
				performance_end_stage(&v.performance, &v.performance.composite, composite_started);
			}
			performance_end_stage(&v.performance, &v.performance.render, render_started);
		}
		ui_started: time.Tick;
		if options.diagnostic_frames > 0
		{
			ui_started = performance_tick(&v.performance);
		}
		ui_workspace(&v);
		if options.diagnostic_frames > 0
		{
			performance_end_stage(&v.performance, &v.performance.ui, ui_started);
		}
		performance_graphics_end(&v.performance);
		present_started: time.Tick = performance_tick(&v.performance);
		rl.EndDrawing();
		performance_end_stage(&v.performance, &v.performance.present, present_started);
		performance_end_frame(&v);
		if options.diagnostic_frames > 0 && v.performance.diagnostic.completed == v.performance.diagnostic.requested
		{
			status = performance_diagnostic_finish(&v.performance);
			if status != .Ok
			{
				fmt.eprintfln("diagnostic completion: %v", status);
				return 1;
			}
			return 0;
		}
		if v.launch.state == .Preparing
		{
			benchmark_run_start(&v, root);
		}
		else if v.launch.state == .Requested
		{
			benchmark_run_prepare(&v, root);
		}
		rendered_frames += 1;
		if len(options.screenshot)>0 && rendered_frames >= 3
		{
			status=save_screenshot(options.screenshot);
			if status!=.Ok
			{
				return 1;
			}
			fmt.printfln("SCREENSHOT_OK path=%s", options.screenshot);
			return 0;
		}
	}
	return 0;
}

main :: proc()
{
	o: Options;
	status: scene.Status;
	o, status=parse_options(os.args[1:]);
	if status!=.Ok
	{
		fmt.eprintfln("viewer arguments: %v", status);
		os.exit(2);
	}
	root: string;
	root_error: os.Error;
	root, root_error = os.get_absolute_path(".", context.allocator);
	if root_error != nil
	{
		os.exit(1);
	}
	result: int = run(o, root);
	delete(root);
	os.exit(result);
}
