package scenarios

import "core:encoding/json"
import scene "entasis_tools:physics/scene"

Recipe_Settings_JSON :: struct
{
	workers: json.Value `json:"workers,omitempty"`,
}

Recipe_JSON :: struct
{
	frames: json.Value `json:"frames,omitempty"`,
	input, scenario: string,
	settings: Recipe_Settings_JSON,
}

recipe_encode :: proc(recipe: Recipe) -> ([]u8, scene.Status)
{
	catalog: [Scenario]Descriptor = CATALOG;
	object: Recipe_JSON = {scenario=catalog[recipe.scenario].id,
		input="live" if recipe.input == .Live else "scripted"};
	if recipe.frames > 0
	{
		object.frames = json.Integer(recipe.frames);
	}
	if .Configurable_Workers in catalog[recipe.scenario].capabilities
	{
		object.settings.workers = json.Integer(max(1, recipe.workers));
	}
	bytes: []u8;
	error: json.Marshal_Error;
	bytes, error = json.marshal(object, {pretty=true});
	if error != nil
	{
		return nil, .Invalid_Data;
	}
	return bytes, .Ok;
}
