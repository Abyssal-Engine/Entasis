package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import command_line "entasis_tools:command_line"

import "core:os"
import character_controller "entasis_examples:api/character_controller"
import tank_controller "entasis_examples:api/tank_controller"
import physics "entasis:physics"
import replay_format "entasis_tools:physics/replay"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"
import rl "vendor:raylib"

viewer_keyboard_control :: proc(v: ^Viewer) -> scene.Availability
{
	if v.mode != .Live || v.live.recipe.input != .Live || v.cursor.playback != .Running
	{
		return .Unavailable;
	}
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	return .Available if .Keyboard_Input in catalog[v.live.recipe.scenario].capabilities else .Unavailable;
}

viewer_input :: proc(v: ^Viewer) -> scene.Input
{
	input: scene.Input = {mode=v.live.recipe.input};
	if input.mode != .Live || v.ui.keyboard == .Unavailable || v.cursor.playback != .Running ||
		!rl.IsWindowFocused() || v.ui.input != .Scene
	{
		return input;
	}
	forward, turn: f32;
	if rl.IsKeyDown(.W)
	{
		forward += 1;
	}
	if rl.IsKeyDown(.S)
	{
		forward -= 1;
	}
	if rl.IsKeyDown(.D)
	{
		turn += 1;
	}
	if rl.IsKeyDown(.A)
	{
		turn -= 1;
	}
	#partial switch v.live.recipe.scenario
	{
	case .Character_Controller:
		movement: physics.Vector2 = character_controller.movement_from_input(v.panes[0].camera.yaw, forward, turn);
		input.x, input.y = movement.x, movement.y;
	case .Vehicle:
		input.x, input.y = forward, turn;
	case .Tank_Controller:
		tracks: physics.Vector2 = tank_controller.tracks_from_input(forward, turn);
		input.x, input.y = tracks.x, tracks.y;
	}
	return input;
}

Frame_Pacing :: enum
{
	Capped, Uncapped,
}

Options :: struct
{
	scenario, recipe, replay, compare, screenshot, results, package_name: string,
	frame: int,
	budget: u64,
	width, height: i32,
	diagnostic_frames: int,
	timing_output: string,
	frame_pacing: Frame_Pacing,
	renderer: rendering.Renderer_Mode,
	input: Scenario_Input,
	workers: int,
}

parse_options :: proc(arguments: []string) -> (Options, scene.Status)
{
	o: Options = {budget=replay_format.DEFAULT_BUDGET, width=1600, height=900};
	seen: bit_set[0..<20];
	for argument in arguments
	{
		key, value: string;
		found: command_line.Admission;
		key, value, found = command_line.split_once(argument, '=');
		if found != .Ok || len(value) == 0
		{
			return {}, .Invalid_Data;
		}
		index: int;
		switch key
		{
		case "--scenario": index=0;
		o.scenario=value;
		case "--recipe": index=1;
		o.recipe=value;
		case "--input":
			index = 18;
			switch value
			{
			case "live": o.input = .Live;
			case "scripted": o.input = .Scripted;
			case: return {}, .Invalid_Data;
			}
		case "--workers":
			index = 19;
			admission: command_line.Admission;
			o.workers, admission = command_line.parse_integer(value);
			if admission != .Ok || o.workers < 1 || o.workers > 32
			{
				return {}, .Invalid_Data;
			}
		case "--replay": index=2;
		o.replay=value;
		case "--compare": index=3;
		o.compare=value;
		case "--screenshot": index=4;
		o.screenshot=value;
		case "--frame", "--memory-mib":
			number: int;
			admission: command_line.Admission;
			number, admission = command_line.parse_integer(value);
			if admission != .Ok
			{
				return {}, .Invalid_Data;
			}
			if key == "--frame"
			{
				index=5;
				if number < 0 || number > 1_000_000
				{
					return {}, .Invalid_Data;
				}
				o.frame=number;
			}
			else
			{
				index=6;
				if number < 64 || number > 16384
				{
					return {}, .Invalid_Data;
				}
				o.budget=u64(number)*1024*1024;
			}
		case "--window-size":
			index=7;
			dimensions: [2]int;
			if command_line.parse_positive_integers(value, dimensions[:]) != .Ok || dimensions.x < 640 || dimensions.x > 7680 || dimensions.y < 480 || dimensions.y > 4320
			{
				return {}, .Invalid_Data;
			}
			o.width, o.height = i32(dimensions.x), i32(dimensions.y);
		case "--results": index=12;
		o.results=value;
		case "--package": index=13;
		o.package_name=value;
		case "--diagnostic-frames":
			index = 14;
			admission: command_line.Admission;
			o.diagnostic_frames, admission = command_line.parse_integer(value);
			if admission != .Ok || o.diagnostic_frames < 2 || o.diagnostic_frames > 10000
			{
				return {}, .Invalid_Data;
			}
		case "--timing-output":
			index = 15;
			o.timing_output = value;
		case "--renderer":
			index = 17;
			switch value
			{
			case "instanced": o.renderer = .Instanced;
			case "indirect": o.renderer = .Indirect;
			case: return {}, .Invalid_Data;
			}
		case "--frame-pacing":
			index = 16;
			switch value
			{
			case "capped": o.frame_pacing = .Capped;
			case "uncapped": o.frame_pacing = .Uncapped;
			case: return {}, .Invalid_Data;
			}
		case: return {}, .Invalid_Data;
		}
		if index in seen
		{
			return {}, .Invalid_Data;
		}
		seen += {index};
	}
	selections: int;
	selection_options: [4]int = {0, 1, 2, 12};
	for index in selection_options
	{
		if index in seen
		{
			selections+=1;
		}
	}
	if selections>1 || (3 in seen && 2 not_in seen) || (13 in seen && 12 not_in seen) ||
		(5 in seen && 2 not_in seen && (4 not_in seen || (0 not_in seen && 1 not_in seen))) ||
		(18 in seen && (0 not_in seen || 14 in seen || 15 in seen)) || (19 in seen && 0 not_in seen)
	{
		return {}, .Invalid_Data;
	}
	if len(o.screenshot)>0 && (os.exists(o.screenshot) || !os.is_dir(os.dir(o.screenshot)))
	{
		return {}, .File_Error;
	}
	if (14 in seen) != (15 in seen) || (16 in seen && 14 not_in seen)
	{
		return {}, .Invalid_Data;
	}
	if o.diagnostic_frames > 0
	{
		if selections != 1 || 12 in seen || 3 in seen || 4 in seen || 5 in seen
		{
			return {}, .Invalid_Data;
		}
		if os.exists(o.timing_output) || !os.is_dir(os.dir(o.timing_output))
		{
			return {}, .File_Error;
		}
	}
	return o, .Ok;
}

viewer_shortcuts :: proc(v: ^Viewer, previous_status: scene.Status) -> scene.Status
{
	status: scene.Status = previous_status;
	if rl.IsWindowFocused() && v.ui.selection_action == .None && v.ui.recording_delete.phase == .Closed &&
		v.launch.state == .Closed && v.ui.dropdown == 0 && v.ui.text_field == 0 && rl.IsKeyPressed(.ESCAPE)
	{
		status = close_content(v);
		if status == .Ok
		{
			v.ui.catalog_selected[1] = -1;
		}
		return status;
	}
	if v.ui.keyboard == .Available
	{
		if v.count>0 && rl.IsKeyPressed(.SPACE)
		{
			status = .Ok;
			if live_diagnostic(v) == .Available
			{
				v.cursor.playback = .Paused;
				status = select_frame(v, min(v.cursor.index+1, v.cursor.count-1));
			}
			else
			{
				status = transport_play_pause(v);
			}
			v.cursor.accumulator=0;
		}
		if rl.IsKeyPressed(.RIGHT)
		{
			v.cursor.playback=.Paused;
			status=select_frame(v, min(v.cursor.index+1, v.cursor.count-1));
		}
		if rl.IsKeyPressed(.LEFT) && v.mode==.Replay
		{
			v.cursor.playback=.Paused;
			status=select_frame(v, max(0, v.cursor.index-1));
		}
		if rl.IsKeyPressed(.END) && v.mode == .Replay
		{
			v.cursor.playback, v.cursor.accumulator = .Paused, 0;
			status = select_frame(v, v.cursor.count-1);
		}
		if rl.IsKeyPressed(.F)
		{
			viewer_camera_fit(v);
		}
		if rl.IsKeyPressed(.R) || rl.IsKeyPressed(.HOME)
		{
			v.cursor.playback, v.cursor.accumulator = .Paused, 0;
			status = transport_reset(v) if v.mode == .Live else select_frame(v, 0);
		}
	}
	return status;
}
