package physics_viewer

import precision_breach_art "entasis_examples:showcases/destruction_precision_breach/presentation"
import moving_front_art "entasis_examples:showcases/destruction_moving_front/presentation"
import blast_cover_art "entasis_examples:showcases/destruction_blast_cover/presentation"
import connectivity_art "entasis_examples:showcases/destruction_connectivity/presentation"
import slice_art "entasis_examples:showcases/destruction_slice/presentation"
import citadel_art "entasis_examples:showcases/destruction_citadel/presentation"
import showcase_art "entasis_tools:physics/presentation"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

showcase_policy :: proc(presentation: showcase_art.Showcase) -> showcase_art.Showcase_Policy
{
	switch presentation
	{
	case .Standard: return {.Workspace, 2, {39, 41, 45, 255}, .Scripted, .Paused, 0, .Unavailable};
	case .Citadel: return citadel_art.POLICY;
	case .Slice: return slice_art.POLICY;
	case .Connectivity: return connectivity_art.POLICY;
	case .Blast_Cover: return blast_cover_art.POLICY;
	case .Moving_Front: return moving_front_art.POLICY;
	case .Precision_Breach: return precision_breach_art.POLICY;
	}
	unreachable();
}

scene_presentation :: proc(id: string) -> showcase_art.Showcase
{
	scenario: scenarios.Scenario;
	status: scene.Status;
	scenario, status = scenarios.resolve(id);
	if status != .Ok
	{
		return .Standard;
	}
	if scenario == .Destruction_Citadel
	{
		return .Citadel;
	}
	#partial switch scenario
	{
	case .Destruction_Connectivity: return .Connectivity;
	case .Destruction_Blast_Cover: return .Blast_Cover;
	case .Destruction_Moving_Front: return .Moving_Front;
	case .Destruction_Precision_Breach: return .Precision_Breach;
	case:
	}
	_, status = scenarios.slice_configuration(scenario);
	if status == .Ok
	{
		return .Slice;
	}
	return .Standard;
}


Scenario_Input :: enum
{
	Default, Live, Scripted,
}

viewer_example_recipe :: proc(id: scenarios.Scenario, input: Scenario_Input = .Default, workers: int = 0) -> (scenarios.Recipe, scene.Status)
{
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	if .Visualization not_in catalog[id].capabilities
	{
		return {}, .Unsupported;
	}
	presentation: showcase_art.Showcase = scene_presentation(catalog[id].id);
	mode: scene.Input_Mode = showcase_policy(presentation).default_input;
	switch input
	{
	case .Default:
	case .Live: mode = .Live;
	case .Scripted: mode = .Scripted;
	}
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(id, nil, input=mode, workers=workers);
	if status == .Ok && input != .Default
	{
		recipe = showcase_recipe_input(recipe, mode);
	}
	return recipe, status;
}

showcase_recipe_input :: proc(recipe: scenarios.Recipe, input: scene.Input_Mode) -> scenarios.Recipe
{
	r: scenarios.Recipe = recipe;
	r.input = input;
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	policy: showcase_art.Showcase_Policy = showcase_policy(scene_presentation(catalog[r.scenario].id));
	if policy.scripted_frames > 0
	{
		r.frames = policy.scripted_frames if input == .Scripted else 0;
	}
	return r;
}

viewer_showcase :: proc(v: ^Viewer) -> scene.Availability
{
	return .Available if v.count == 1 && v.panes[0].policy.layout == .Full_Window else .Unavailable;
}

slice_showcase :: proc(v: ^Viewer) -> scene.Availability
{
	return .Available if v.count == 1 && v.panes[0].renderer.presentation == .Slice else .Unavailable;
}
