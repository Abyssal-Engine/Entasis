package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:fmt"
import replay "entasis_tools:physics/replay"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"
import results "entasis_tools:benchmark/results"
import observation "entasis_tools:physics/observation"

viewer_budget_failure :: proc(v: ^Viewer, required, available: u64,
	scope: scenarios.Step_Budget_Scope = .None) -> scene.Status
{
	v.ui.viewport_status_owner = nil;
	v.required_bytes, v.available_bytes = required, available;
	v.budget_scope = scope;
	fmt.eprintfln("VISUAL_BUDGET_EXCEEDED required_bytes=%d available_bytes=%d scope=%v", required, available, scope);
	return .Budget_Exceeded;
}

pane_close :: proc(pane: ^Pane)
{
	rendering.renderer_destroy(&pane.renderer);
	replay.reader_close(&pane.reader);
	scene.packet_destroy(&pane.live_display);
	viewport_release(pane);
	pane^ = {};
}

close_content :: proc(v: ^Viewer) -> scene.Status
{
	v.ui.viewport_status_owner = nil;
	// keep native owners and the displayed packet alive until cleanup succeeds
	if v.admitting_live != nil
	{
		status: scene.Status = scenarios.session_destroy(v.admitting_live);
		if status != .Ok
		{
			v.cursor.playback, v.cursor.accumulator = .Paused, 0;
			return status;
		}
		free(v.admitting_live);
		v.admitting_live = nil;
	}
	if v.live != nil
	{
		status: scene.Status = scenarios.session_destroy(v.live);
		if status != .Ok
		{
			v.cursor.playback, v.cursor.accumulator = .Paused, 0;
			return status;
		}
		free(v.live);
		v.live = nil;
	}
	performance_report(&v.performance);
	performance_reset_values(&v.performance);
	for &pane in v.panes
	{
		pane_close(&pane);
	}
	delete(v.pairs);
	v.pairs = nil;
	v.synchronization = .Independent;
	v.camera_link = .Independent;
	v.active_pane = 0;
	v.cursor = {speed=3};
	v.ui.drag = .None;
	slice_gesture_destroy(&v.slice);
	v.connectivity = {};
	v.ui.dropdown, v.ui.text_field = 0, 0;
	v.ui.choice, v.ui.edit = {}, {};
	v.ui.focused_pane = -1;
	v.ui.fit = .Available;
	v.ui.filter = {};
	v.ui.example_open_status = .Ok;
	v.count = 0;
	v.mode = .Browser;
	return .Ok;
}

viewer_content_bytes :: proc(v: ^Viewer) -> u64
{
	return viewer_non_stroke_bytes(v)+slice_gesture_bytes(&v.slice);
}

viewer_non_stroke_bytes :: proc(v: ^Viewer) -> u64
{
	bytes: u64 = u64(len(v.pairs))*size_of([2]int)+results.dataset_bytes(&v.results)+
		v.ui.runs.owned_bytes+v.ui.recordings.owned_bytes+v.ui.result_labels.owned_bytes+v.ui.recording_inventory.owned_bytes+v.ui.recording_delete.owned_bytes+u64(len(v.ui.visible_runs))*size_of(int);
	if v.live != nil
	{
		bytes += scenarios.session_bytes(v.live);
	}
	if v.admitting_live != nil
	{
		bytes += scenarios.session_bytes(v.admitting_live);
	}
	for &pane in v.panes
	{
		bytes += pane.renderer.bytes+pane.reader.owned_bytes+scene.packet_bytes(&pane.live_display)+viewport_target_bytes(&pane);
	}
	return bytes;
}

viewer_live_observation_budget :: proc(v: ^Viewer, available: ^u64 = nil) -> scene.Status
{
	total: u64 = viewer_content_bytes(v);
	if total > v.budget
	{
		return viewer_budget_failure(v, total, v.budget, .Shared);
	}
	spare: u64 = v.budget-total;
	v.live.observation.budget = spare+observation.observation_bytes(&v.live.observation);
	if available != nil
	{
		available^ = spare;
	}
	return .Ok;
}

viewer_replay_budget :: proc(v: ^Viewer)
{
	if v.mode != .Replay
	{
		return;
	}
	used: u64 = viewer_content_bytes(v);
	spare: u64 = (v.budget-min(v.budget, used))/u64(v.count);
	for side in 0 ..< v.count
	{
		v.panes[side].reader.budget = v.panes[side].reader.owned_bytes+spare;
	}
}

Live_Admission :: enum
{
	Replace, Reset,
}

// preserve ordinary replacement admission. an explicit Reset can release a
// failed Session whose retained storage prevents admitting its replacement
admit_live :: proc(v: ^Viewer, recipe: scenarios.Recipe, admission: Live_Admission) -> (u64, scene.Status)
{
	v.ui.viewport_status_owner = nil;
	if admission == .Reset && v.live != nil && (v.live.state == .Failed || v.live.state == .Cleanup_Blocked)
	{
		#partial switch v.live.recipe.scenario
		{
		case .Destruction_Connectivity, .Destruction_Blast_Cover, .Destruction_Moving_Front, .Destruction_Precision_Breach:
			status: scene.Status = close_content(v);
			if status != .Ok
			{
				return 0, status;
			}
			v.ui.catalog_selected[1] = -1;
		}
	}
	if v.admitting_live != nil
	{
		return 0, .Invalid_Data;
	}
	held: u64 = viewer_content_bytes(v);
	if held > v.budget
	{
		return 0, viewer_budget_failure(v, held, v.budget, .Shared);
	}
	candidate: ^scenarios.Session = new(scenarios.Session);
	if candidate == nil
	{
		return 0, .Out_Of_Memory;
	}
	v.admitting_live = candidate;
	retention: observation.Definition_Retention = .Append_Only;
	#partial switch recipe.scenario
	{
	case .Destruction_Connectivity, .Destruction_Blast_Cover, .Destruction_Moving_Front, .Destruction_Precision_Breach: retention = .Current;
	}
	status: scene.Status = scenarios.session_create(candidate, recipe, v.budget-held, retention);
	if status != .Ok
	{
		// session_create already attempted its partial cleanup exactly once
		if candidate.state != .Cleanup_Blocked
		{
			required: u64 = candidate.required_bytes;
			free(candidate);
			v.admitting_live = nil;
			if status == .Budget_Exceeded
			{
				return 0, viewer_budget_failure(v, required, v.budget-held);
			}
		}
		return 0, status;
	}
	return v.budget-held, .Ok;
}

open_live :: proc(v: ^Viewer, recipe: scenarios.Recipe, admission: Live_Admission = .Replace,
	candidate_refusal: ^scene.Status = nil) -> (status: scene.Status)
{
	previous_teardown: scene.Availability = .Unavailable;
	defer if candidate_refusal != nil
	{
		candidate_refusal^ = status if admission == .Replace && previous_teardown == .Unavailable &&
			v.admitting_live == nil else .Ok;
	}
	defer if status != .Ok && v.mode == .Browser && v.count == 0
	{
		v.ui.catalog_selected[1] = -1;
	}
	available: u64;
	available, status = admit_live(v, recipe, admission);
	if status != .Ok
	{
		return status;
	}
	candidate: ^scenarios.Session = v.admitting_live;
	renderer: rendering.Renderer;
	display: scene.Scene_Packet;
	defer if status != .Ok
	{
		scene.packet_destroy(&display);
		rendering.renderer_destroy(&renderer);
		cleanup: scene.Status = scenarios.session_destroy(candidate);
		if cleanup == .Ok
		{
			free(candidate);
			v.admitting_live = nil;
		}
		else
		{
			v.admitting_live = candidate;
			status = cleanup;
		}
	}
	used: u64 = scenarios.session_bytes(candidate);
	if used > available
	{
		status = viewer_budget_failure(v, used, available);
		return status;
	}
	if candidate.observation.retention == .Current
	{
		empty: scene.Scene_Packet;
		required: u64;
		_, status = display_packet_stage(&display, &candidate.observation.packet, &empty, available-used, &required);
		if status == .Budget_Exceeded
		{
			return viewer_budget_failure(v, used+required, available, .Shared);
		}
		if status != .Ok
		{
			return status;
		}
		used += scene.packet_bytes(&display);
	}
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	status = rendering.renderer_create(&renderer, &candidate.observation.packet, available-used,
		showcase=scene_presentation(catalog[recipe.scenario].id), mode=v.renderer_mode);
	if status != .Ok
	{
		if status == .Budget_Exceeded
		{
			return viewer_budget_failure(v, renderer.required_bytes, available-used);
		}
		return status;
	}
	camera: Camera = camera_fit(&candidate.observation.packet, &renderer, 1);
	previous_teardown = .Available;
	status = replace_live_session(v, available);
	if status != .Ok
	{
		return status;
	}
	v.panes[0].live_display = display;
	v.panes[0].renderer, v.panes[0].camera = renderer, camera;
	v.panes[0].policy = showcase_policy(renderer.presentation);
	v.mode, v.count = .Live, 1;
	select_example_catalog(v, candidate.recipe.scenario);
	v.ui.status = .Ok;
	v.cursor = {count=scenarios.session_frame_count(candidate), speed=3};
	v.cursor.playback = v.panes[0].policy.initial_playback;
	performance_start_content(v);
	return .Ok;
}

replace_live_session :: proc(v: ^Viewer, available: u64) -> scene.Status
{
	candidate: ^scenarios.Session = v.admitting_live;
	v.admitting_live = nil;
	status: scene.Status = close_content(v);
	if status != .Ok
	{
		return status;
	}
	#partial switch candidate.recipe.scenario
	{
	case .Destruction_Connectivity, .Destruction_Blast_Cover, .Destruction_Moving_Front, .Destruction_Precision_Breach:
		// the candidate kept its fixed creation costs. only the predecessor's
		// released storage now becomes available to native operations
		candidate.showcase_native_budget += (v.budget-viewer_content_bytes(v))-available;
	}
	v.live = candidate;
	return .Ok;
}


select_example_catalog :: proc(v: ^Viewer, scenario: scenarios.Scenario)
{
	v.ui.category = 1;
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	v.ui.example_kind = 0 if catalog[scenario].purpose == .Showcase else 1;
	visible_index: i32;
	for descriptor, id in catalog
	{
		if .Visualization in descriptor.capabilities && descriptor.purpose == catalog[scenario].purpose
		{
			if id == scenario
			{
				v.ui.catalog_selected[1] = visible_index;
				if showcase_policy(scene_presentation(descriptor.id)).catalog_focus == .Available
				{
					v.ui.catalog_focus[1] = visible_index;
					v.ui.catalog_scroll[1] = max(0, visible_index-6);
				}
				break;
			}
			visible_index += 1;
		}
	}
}

open_replays :: proc(v: ^Viewer, path, compare: string) -> scene.Status
{
	v.ui.viewport_status_owner = nil;
	held: u64 = viewer_content_bytes(v);
	if held > v.budget
	{
		return viewer_budget_failure(v, held, v.budget);
	}
	candidate: Viewer = {budget=v.budget-held, renderer_mode=v.renderer_mode};
	status: scene.Status = prepare_replays(&candidate, path, compare);
	if status != .Ok
	{
		if status == .Budget_Exceeded
		{
			v.required_bytes, v.available_bytes = candidate.required_bytes, candidate.available_bytes;
		}
		close_content(&candidate);
		return status;
	}
	status = close_content(v);
	if status != .Ok
	{
		close_content(&candidate);
		return status;
	}
	v.mode, v.count = candidate.mode, candidate.count;
	v.cursor, v.pairs = candidate.cursor, candidate.pairs;
	v.synchronization, v.active_pane = candidate.synchronization, candidate.active_pane;
	v.camera_link = candidate.camera_link;
	for side in 0 ..< v.count
	{
		v.panes[side].reader = candidate.panes[side].reader;
		v.panes[side].renderer = candidate.panes[side].renderer;
		v.panes[side].policy = candidate.panes[side].policy;
		v.panes[side].camera = candidate.panes[side].camera;
	}
	if v.panes[0].policy.catalog_focus == .Available
	{
		scenario, resolved := scenarios.resolve(v.panes[0].reader.metadata.scenario);
		if resolved == .Ok
		{
			select_example_catalog(v, scenario);
		}
	}
	viewer_replay_budget(v);
	performance_start_content(v);
	return .Ok;
}

replay_static_surface :: proc(scenario: string) -> rendering.Surface
{
	return .Outline if scenario == "benchmark/container" else .Filled;
}

open_comparison :: proc(v: ^Viewer, path: string) -> (status: scene.Status)
{
	v.ui.viewport_status_owner = nil;
	held: u64 = viewer_content_bytes(v);
	if held > v.budget
	{
		return viewer_budget_failure(v, held, v.budget);
	}
	available: u64 = v.budget-held;
	candidate: Pane;
	pairs: [][2]int;
	defer if status != .Ok
	{
		pane_close(&candidate);
		delete(pairs);
	}
	status = replay.reader_open(&candidate.reader, path, available);
	if status != .Ok
	{
		if status == .Budget_Exceeded
		{
			return viewer_budget_failure(v, candidate.reader.required_bytes, available);
		}
		return status;
	}
	pairs, status = replay.comparison_index(&v.panes[0].reader, &candidate.reader, available-candidate.reader.owned_bytes);
	if status != .Ok
	{
		if status == .Budget_Exceeded
		{
			return viewer_budget_failure(v, v.panes[0].reader.required_bytes, available-candidate.reader.owned_bytes);
		}
		return status;
	}
	paired_index: int = -1;
	for pair, index in pairs
	{
		if pair[0] == v.panes[0].reader.selected
		{
			paired_index = index;
			break;
		}
	}
	pair_bytes: u64 = u64(len(pairs))*size_of([2]int);
	candidate.reader.budget = available-pair_bytes;
	status = replay.reader_seek(&candidate.reader, pairs[paired_index][1] if paired_index >= 0 else 0);
	if status != .Ok
	{
		if status == .Budget_Exceeded
		{
			return viewer_budget_failure(v, candidate.reader.required_bytes, candidate.reader.budget);
		}
		return status;
	}
	available -= pair_bytes+candidate.reader.owned_bytes;
	status = rendering.renderer_create(&candidate.renderer, &candidate.reader.packet, available,
		replay_static_surface(candidate.reader.metadata.scenario),
		scene_presentation(candidate.reader.metadata.scenario), v.renderer_mode);
	if status != .Ok
	{
		if status == .Budget_Exceeded
		{
			return viewer_budget_failure(v, candidate.renderer.required_bytes, available);
		}
		return status;
	}
	candidate.camera = v.panes[0].camera;
	candidate.policy = showcase_policy(candidate.renderer.presentation);
	pane_close(&v.panes[1]);
	delete(v.pairs);
	v.panes[1], v.pairs = candidate, pairs;
	v.count, v.active_pane = 2, 0;
	v.camera_link = .Linked;
	v.synchronization = .Linked if paired_index >= 0 else .Independent;
	v.cursor.index = paired_index if paired_index >= 0 else v.panes[0].reader.selected;
	v.cursor.count = len(pairs) if paired_index >= 0 else len(v.panes[0].reader.index);
	v.cursor.playback, v.cursor.accumulator = .Paused, 0;
	viewer_replay_budget(v);
	performance_start_content(v);
	return .Ok;
}

close_comparison :: proc(v: ^Viewer)
{
	if v.ui.viewport_status_owner == &v.panes[1].prepare_status ||
		v.ui.viewport_status_owner == &v.panes[1].target_request.status
	{
		v.ui.status, v.ui.viewport_status_owner = .Ok, nil;
		v.required_bytes, v.available_bytes = 0, 0;
	}
	pane_close(&v.panes[1]);
	delete(v.pairs);
	v.pairs = nil;
	v.count, v.active_pane = 1, 0;
	v.synchronization, v.camera_link = .Independent, .Independent;
	v.cursor.index, v.cursor.count = v.panes[0].reader.selected, len(v.panes[0].reader.index);
	v.cursor.playback, v.cursor.accumulator = .Paused, 0;
	viewer_replay_budget(v);
	performance_start_content(v);
}

prepare_replays :: proc(v: ^Viewer, path, compare: string) -> scene.Status
{
	v.mode, v.count = .Replay, 1;
	v.ui.results = .Unavailable;
	if len(compare)>0
	{
		v.count=2;
	}
	paths: [2]string = {path, compare};
	v.cursor = {speed=3, count=max(int)};
	for side in 0 ..< v.count
	{
		pane: ^Pane = &v.panes[side];
		status: scene.Status = replay.reader_open(&pane.reader, paths[side], v.budget/u64(v.count));
		if status != .Ok
		{
			if status == .Budget_Exceeded
			{
				return viewer_budget_failure(v, pane.reader.required_bytes, pane.reader.budget);
			}
			return status;
		}
		status = replay.reader_seek(&pane.reader, 0);
		if status != .Ok
		{
			if status == .Budget_Exceeded
			{
				return viewer_budget_failure(v, pane.reader.required_bytes, pane.reader.budget);
			}
			return status;
		}
		status = rendering.renderer_create(&pane.renderer, &pane.reader.packet, v.budget/u64(v.count)-pane.reader.owned_bytes,
			replay_static_surface(pane.reader.metadata.scenario),
			scene_presentation(pane.reader.metadata.scenario), v.renderer_mode);
		if status != .Ok
		{
			if status == .Budget_Exceeded
			{
				return viewer_budget_failure(v, pane.renderer.required_bytes, v.budget/u64(v.count)-pane.reader.owned_bytes);
			}
			return status;
		}
		pane.reader.budget = v.budget/u64(v.count)-pane.renderer.bytes;
		pane.policy = showcase_policy(pane.renderer.presentation);
		pane.camera = camera_fit(&pane.reader.packet, &pane.renderer, v.count);
		v.cursor.count = min(v.cursor.count, len(pane.reader.index));
	}
	if v.count==2
	{
		v.camera_link = .Linked;
		v.panes[1].camera = v.panes[0].camera;
		used: u64;
		for side in 0 ..< v.count
		{
			used+=v.panes[side].reader.owned_bytes+v.panes[side].renderer.bytes;
		}
		if used>v.budget
		{
			return viewer_budget_failure(v, used, v.budget);
		}
		status: scene.Status;
		v.pairs, status = replay.comparison_index(&v.panes[0].reader, &v.panes[1].reader, v.budget-used);
		if status!=.Ok
		{
			if status == .Budget_Exceeded
			{
				return viewer_budget_failure(v, v.panes[0].reader.required_bytes, v.budget-used);
			}
			return status;
		}
		if status==.Ok
		{
			v.synchronization = .Linked;
			v.cursor.count=len(v.pairs);
			for side in 0 ..< v.count
			{
				v.panes[side].reader.budget-=u64(len(v.pairs))*size_of([2]int)/2;
			}
			return select_frame(v, 0);
		}
		v.cursor.count=len(v.panes[0].reader.index);
	}
	return .Ok;
}

@(private)
packet :: proc(v: ^Viewer, side: int) -> ^scene.Scene_Packet
{
	if v.mode == .Live
	{
		if v.live.observation.retention == .Current
		{
			return &v.panes[0].live_display;
		}
		return &v.live.observation.packet;
	}
	return &v.panes[side].reader.packet;
}
