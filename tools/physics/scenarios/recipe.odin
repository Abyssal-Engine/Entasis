package scenarios

import "core:encoding/json"
import scene "entasis_tools:physics/scene"

Recipe :: struct
{
	scenario: Scenario,
	input: scene.Input_Mode,
	frames: int,
	workers: int,
}

recipe_admit :: proc(scenario: Scenario, settings: []string, frames: int = 0, input: scene.Input_Mode = .Scripted, workers: int = 0) -> (Recipe, scene.Status)
{
	catalog: [Scenario]Descriptor = CATALOG;
	if frames < 0 || frames > 1_000_000 || (input == .Live && .Input not_in catalog[scenario].capabilities)
	{
		return {}, .Invalid_Data;
	}
	if workers != 0 && (workers < 1 || workers > 32 ||
		.Configurable_Workers not_in catalog[scenario].capabilities)
	{
		return {}, .Invalid_Data;
	}
	r: Recipe = {scenario=scenario, frames=frames, input=input, workers=1 if workers == 0 else workers};
	if len(settings) != 0
	{
		return {}, .Invalid_Data;
	}
	return r, .Ok;
}

recipe_parse :: proc(data: []u8) -> (Recipe, scene.Status)
{
	value: json.Value;
	error: json.Error;
	value, error = json.parse(data, spec=.JSON, parse_integers=true);
	if error != .None
	{
		return {}, .Invalid_Data;
	}
	defer json.destroy_value(value);
	object, is_object := value.(json.Object);
	if !is_object
	{
		return {}, .Invalid_Data;
	}
	for key in object
	{
		if key != "scenario" && key != "settings" && key != "input" && key != "frames"
		{
			return {}, .Invalid_Data;
		}
	}
	id, is_string := object["scenario"].(json.String);
	if !is_string
	{
		return {}, .Invalid_Data;
	}
	scenario: Scenario;
	status: scene.Status;
	scenario, status = resolve(id);
	if status != .Ok
	{
		return {}, status;
	}
	frames: int;
	if f, present := object["frames"]; present
	{
		count, is_integer := f.(json.Integer);
		if !is_integer || count <= 0 || count > 1_000_000
		{
			return {}, .Invalid_Data;
		}
		frames = int(count);
	}
	input: scene.Input_Mode;
	if i, present := object["input"]; present
	{
		mode, is_mode := i.(json.String);
		if !is_mode || (mode != "scripted" && mode != "live")
		{
			return {}, .Invalid_Data;
		}
		if mode == "live"
		{
			input = .Live;
		}
	}
	workers: int;
	if s, present := object["settings"]; present
	{
		entries, is_settings := s.(json.Object);
		if !is_settings
		{
			return {}, .Invalid_Data;
		}
		for key, setting in entries
		{
			count, is_integer := setting.(json.Integer);
			if !is_integer
			{
				return {}, .Invalid_Data;
			}
			switch key
			{
			case "workers":
				if count < 1 || count > 32
				{
					return {}, .Invalid_Data;
				}
				workers = int(count);
			case:
				return {}, .Invalid_Data;
			}
		}
	}
	return recipe_admit(scenario, nil, frames, input, workers);
}
