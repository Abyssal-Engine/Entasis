package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:time"
import "core:fmt"
import slice_lab "entasis_examples:showcases/destruction_slice"
import slice_presentation "entasis_examples:showcases/destruction_slice/presentation"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"
import observation "entasis_tools:physics/observation"
import replay "entasis_tools:physics/replay"

playback_interval :: proc(v: ^Viewer) -> f64
{
	if v.mode == .Live
	{
		return 0.5 if v.live.axis == .Operation else f64(v.live.timestep);
	}
	if v.mode == .Replay
	{
		side: int = v.active_pane if v.synchronization == .Independent else 0;
		metadata: scene.Metadata = v.panes[side].reader.metadata;
		return 0.5 if metadata.axis == .Operation else f64(metadata.timestep);
	}
	return 0.5;
}

transport_toggle_link :: proc(v: ^Viewer) -> scene.Status
{
	v.ui.viewport_status_owner = nil;
	v.cursor.playback, v.cursor.accumulator = .Paused, 0;
	if v.synchronization == .Linked
	{
		v.synchronization = .Independent;
		v.cursor.count = len(v.panes[v.active_pane].reader.index);
		v.cursor.index = v.panes[v.active_pane].reader.selected;
		return .Ok;
	}
	if len(v.pairs) == 0
	{
		return .Unsupported;
	}
	previous: scene.Cursor = v.cursor;
	v.synchronization, v.cursor.count = .Linked, len(v.pairs);
	status: scene.Status = select_frame(v, 0);
	if status != .Ok
	{
		v.synchronization, v.cursor = .Independent, previous;
	}
	return status;
}

Synchronization :: enum
{
	Independent, Linked,
}

viewer_live_publish :: proc(v: ^Viewer, observed: scene.Status,
	denial: scenarios.Step_Budget_Denial = {}) -> scene.Status
{
	if observed != .Ok
	{
		if v.live.state == .Failed
		{
			v.cursor.playback, v.cursor.accumulator = .Paused, 0;
		}
		if observed == .Budget_Exceeded
		{
			if v.live.observation.retention == .Current
			{
				pane: ^Pane = &v.panes[0];
				native: u64 = scenarios.session_showcase_storage_bytes(v.live);
				observed_bytes: u64 = observation.observation_bytes(&v.live.observation);
				display: u64 = scene.packet_bytes(&pane.live_display);
				target: u64 = viewport_target_bytes(pane);
				total: u64 = viewer_content_bytes(v);
				failure := denial;
				if failure.scope == .None
				{
					failure = {.Observation, v.live.observation.required_bytes, v.live.observation.budget};
				}
				fmt.eprintfln("SHOWCASE_STEP_BUDGET scope=%v required_bytes=%d available_bytes=%d native_bytes=%d observation_bytes=%d pending_bytes=%d display_bytes=%d renderer_bytes=%d target_bytes=%d other_bytes=%d viewer_budget=%d",
					failure.scope, failure.required, failure.available, native, observed_bytes, v.live.observation.pending_bytes,
					display, pane.renderer.bytes, target, total-native-observed_bytes-display-pane.renderer.bytes-target, v.budget);
			}
			switch denial.scope
			{
			case .Native:
				return viewer_budget_failure(v, denial.required, denial.available, .Native);
			case .Shared:
				retained: u64 = v.budget-min(v.budget, denial.available);
				return viewer_budget_failure(v, retained+denial.required, v.budget, .Shared);
			case .None, .Observation:
				return viewer_budget_failure(v, v.live.observation.required_bytes, v.live.observation.budget, .Observation);
			}
		}
		return observed;
	}
	total: u64 = viewer_content_bytes(v);
	used: u64 = total-v.panes[0].renderer.bytes;
	status: scene.Status;
	if total > v.budget
	{
		status = viewer_budget_failure(v, total, v.budget, .Shared);
	}
	else
	{
		reconcile_started: time.Tick = performance_tick(&v.performance);
		pane: ^Pane = &v.panes[0];
		source: ^scene.Scene_Packet = &v.live.observation.packet;
		if v.live.observation.retention == .Current
		{
			required: u64;
			status = viewer_current_publish(v, source, total, &required);
			topology_changed: scene.Availability = .Available if pane.live_display.definition_epoch != source.definition_epoch ||
				len(pane.live_display.geometries) != len(source.geometries) || len(pane.live_display.entities) != len(source.entities) else .Unavailable;
			if status == .Budget_Exceeded && topology_changed == .Available
			{
				o: ^observation.Observation = &v.live.observation;
				epoch: u64 = source.definition_epoch;
				budget: u64 = o.budget;
				o.budget = min(budget, observation.observation_bytes(o)+(v.budget-total));
				compacted: scene.Status = scenarios.session_compact_frame(v.live, .Before_Display_Growth);
				o.budget = budget;
				if compacted == .Ok && source.definition_epoch != epoch
				{
					total = viewer_content_bytes(v);
					status = viewer_current_publish(v, source, total, &required);
				}
				else if compacted != .Ok && compacted != .Budget_Exceeded
				{
					status = compacted;
				}
			}
			if status == .Budget_Exceeded
			{
				viewer_budget_failure(v, required, v.budget, .Shared);
			}
		}
		else
		{
			status = rendering.renderer_reconcile(&pane.renderer, source, v.budget-used);
		}
		performance_end_stage(&v.performance, &v.performance.reconcile, reconcile_started);
	}
	if status != .Ok
	{
		if status == .Budget_Exceeded && total <= v.budget && v.live.observation.retention != .Current
		{
			viewer_budget_failure(v, v.panes[0].renderer.required_bytes, v.budget-used);
		}
		v.live.state = .Failed;
		v.cursor.playback, v.cursor.accumulator = .Paused, 0;
		fmt.eprintf("VIEWER_RECONCILE_ERROR scenario=%v tick=%d status=%v geometries=%d entities=%d\n",
			v.live.recipe.scenario, v.live.tick, status, len(v.live.observation.packet.geometries), len(v.live.observation.packet.entities));
		return status;
	}
	v.panes[0].data_dirty = .Available;
	return .Ok;
}

select_frame :: proc(v: ^Viewer, index: int, sampled_input: ^scene.Input = nil) -> scene.Status
{
	if v.mode == .Live && (v.live.state == .Failed || v.live.state == .Cleanup_Blocked)
	{
		return v.ui.status if v.ui.status != .Ok else .Invalid_Data;
	}
	if v.mode == .Live && v.panes[0].prepare_status != .Ok
	{
		return v.ui.status if v.ui.status != .Ok else v.panes[0].prepare_status;
	}
	v.ui.viewport_status_owner = nil;
	target: int = index;
	if target < 0 || target >= v.cursor.count
	{
		return .Invalid_Data;
	}
	if v.mode == .Replay
	{
		viewer_replay_budget(v);
		if v.synchronization == .Linked
		{
			for side in 0 ..< v.count
			{
				status: scene.Status = replay.reader_prepare(&v.panes[side].reader, v.pairs[target][side]);
				if status != .Ok
				{
					if status == .Budget_Exceeded
					{
						return viewer_budget_failure(v, v.panes[side].reader.required_bytes, v.panes[side].reader.budget);
					}
					return status;
				}
			}
			for side in 0 ..< v.count
			{
				replay.reader_commit(&v.panes[side].reader);
			}
		}
		else
		{
			status: scene.Status = replay.reader_seek(&v.panes[v.active_pane].reader, target);
			if status != .Ok
			{
				if status == .Budget_Exceeded
				{
					return viewer_budget_failure(v, v.panes[v.active_pane].reader.required_bytes, v.panes[v.active_pane].reader.budget);
				}
				return status;
			}
		}
	}
	else
	{
		if target < v.live.tick
		{
			return .Unsupported;
		}
		for v.live.tick < target
		{
			spare: u64;
			status: scene.Status = viewer_live_observation_budget(v, &spare);
			if status != .Ok
			{
				return status;
			}
			if v.performance.frame_open == .Available && v.cursor.playback == .Running
			{
				v.performance.collecting = .Available;
			}
			step_started: time.Tick = time.tick_now();
			denial: scenarios.Step_Budget_Denial;
			input: scene.Input = sampled_input^ if sampled_input != nil else viewer_input(v);
			status = scenarios.session_step(v.live, input, spare, &denial);
			step_elapsed: time.Duration = time.tick_since(step_started);
			if status != .Ok
			{
				if v.live.state == .Failed
				{
					v.cursor.playback, v.cursor.accumulator = .Paused, 0;
				}
				if status == .Budget_Exceeded
				{
					return viewer_live_publish(v, status, denial);
				}
				fmt.eprintf("VIEWER_STEP_ERROR scenario=%v tick=%d status=%v\n", v.live.recipe.scenario, v.live.tick, status);
				#partial switch owner in v.live.owner
				{
				case ^slice_lab.Case:
					slice_presentation.report_cut_error(owner);
				}
				return status;
			}
			performance_record_step(&v.performance, v.live.step_timing, u64(v.live.tick), step_elapsed);
			if v.live.phase == .Reset
			{
				target = v.live.tick;
				v.cursor.playback, v.cursor.accumulator = .Paused, 0;
			}
			v.cursor.count = scenarios.session_frame_count(v.live);
			target = min(target, v.cursor.count-1);
			status = viewer_live_publish(v, status);
			if status != .Ok
			{
				return status;
			}
		}
	}
	for side in 0 ..< v.count
	{
		if v.mode != .Replay || v.synchronization == .Linked || side == v.active_pane
		{
			v.panes[side].data_dirty = .Available;
		}
	}
	previous_index: int = v.cursor.index;
	v.cursor.index=target;
	if v.mode == .Replay && (target == 0 || target < previous_index)
	{
		performance_start_content(v);
	}
	else if v.cursor.playback == .Paused
	{
		performance_publish(&v.performance);
	}
	return .Ok;
}

transport_advance :: proc(v: ^Viewer, elapsed: f64, previous_status: scene.Status,
	live_allowance: time.Duration = time.Second/60) -> scene.Status
{
	if v.mode == .Live && (v.live.state == .Failed || v.live.state == .Cleanup_Blocked)
	{
		return previous_status;
	}
	if v.mode == .Live && v.panes[0].prepare_status != .Ok
	{
		v.cursor.playback, v.cursor.accumulator = .Paused, 0;
		return previous_status;
	}
	maximum_steps :: 8;
	steps_per_selection: int = maximum_steps;
	selections: int = 1;
	started: time.Tick;
	if live_diagnostic(v) == .Available
	{
		v.cursor.playback = .Paused;
	}
	else if v.mode == .Live && v.live.recipe.input == .Live && v.cursor.playback == .Running
	{
		steps_per_selection, selections = 1, maximum_steps;
		started = time.tick_now();
	}
	status: scene.Status = previous_status;
	interval: f64 = playback_interval(v);
	new_elapsed: f64 = elapsed;
	input: scene.Input;
	for selection in 0 ..< selections
	{
		if selection > 0 && time.tick_since(started) >= live_allowance
		{
			break;
		}
		next: scene.Cursor = v.cursor;
		previous_index: int = v.cursor.index;
		steps: int = scene.cursor_advance(&next, new_elapsed, interval, steps_per_selection);
		new_elapsed = 0;
		if next.index != previous_index
		{
			if steps_per_selection == 1 && selection == 0
			{
				input = viewer_input(v);
			}
			status = select_frame(v, next.index, &input if steps_per_selection == 1 else nil);
		}
		if status != .Ok
		{
			v.cursor.playback, v.cursor.accumulator = .Paused, 0;
			return status;
		}
		if v.mode == .Live
		{
			next.count = scenarios.session_frame_count(v.live);
			next.index = v.live.tick;
			if v.cursor.playback == .Paused && next.index != previous_index
			{
				next.playback, next.accumulator = .Paused, 0;
			}
			if v.live.state == .Completed
			{
				next.playback, next.accumulator = .Paused, 0;
			}
		}
		v.cursor = next;
		if steps == 0 || v.cursor.playback != .Running
		{
			break;
		}
	}
	return status;
}

transport_reset :: proc(v: ^Viewer) -> scene.Status
{
	if v.mode == .Live
	{
		recipe: scenarios.Recipe = v.live.recipe;
		return open_live(v, recipe, .Reset);
	}
	v.cursor.playback, v.cursor.accumulator = .Paused, 0;
	status: scene.Status = select_frame(v, 0);
	if citadel_showcase(v) == .Available
	{
		v.panes[0].camera.control = .Scripted;
	}
	return status;
}

live_diagnostic :: proc(v: ^Viewer) -> scene.Availability
{
	if v.mode != .Live
	{
		return .Unavailable;
	}
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	return .Available if catalog[v.live.recipe.scenario].presentation == .Diagnostic else .Unavailable;
}

transport_play_pause :: proc(v: ^Viewer) -> scene.Status
{
	if v.mode == .Live && (v.live.state == .Failed || v.live.state == .Cleanup_Blocked)
	{
		return v.ui.status if v.ui.status != .Ok else .Invalid_Data;
	}
	if v.mode == .Live && v.panes[0].prepare_status != .Ok
	{
		return v.ui.status if v.ui.status != .Ok else v.panes[0].prepare_status;
	}
	v.ui.viewport_status_owner = nil;
	if v.cursor.playback != .Running && v.mode == .Replay && v.cursor.index == v.cursor.count-1
	{
		status: scene.Status = select_frame(v, 0);
		if status != .Ok
		{
			return status;
		}
	}
	v.cursor.playback = .Paused if v.cursor.playback == .Running else .Running;
	v.cursor.accumulator = 0;
	if v.cursor.playback == .Running && v.performance.frame_open == .Available
	{
		v.performance.collecting = .Available;
	}
	else if v.cursor.playback == .Paused
	{
		performance_publish(&v.performance);
	}
	return .Ok;
}
