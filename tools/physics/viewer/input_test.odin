#+test
package physics_viewer

import "core:fmt"
import "core:os"
import "core:testing"
import showcase_art "entasis_tools:physics/presentation"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
viewer_scenario_input_override_preserves_startup_policy :: proc(t: ^testing.T)
{
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	for scenario in ([4]scenarios.Scenario{.Falling_Box, .Destruction_Slice,
		.Destruction_Slice_Fruits_Mesh, .Destruction_Slice_Fruits_Convex_Compound})
	{
		selection: string = fmt.tprintf("--scenario=%s", catalog[scenario].id);
		options: Options;
		status: scene.Status;
		options, status = parse_options([]string{selection});
		testing.expect_value(t, status, scene.Status.Ok);
		testing.expect_value(t, options.input, Scenario_Input.Default);
		recipe: scenarios.Recipe;
		recipe, status = viewer_example_recipe(scenario, options.input);
		testing.expect_value(t, status, scene.Status.Ok);
		policy: showcase_art.Showcase_Policy = showcase_policy(scene_presentation(catalog[scenario].id));
		testing.expect_value(t, recipe.input, policy.default_input);
		testing.expect_value(t, recipe.frames, 0);
		testing.expect_value(t, recipe.workers, 1);
		options, status = parse_options([]string{selection, "--input=scripted"});
		testing.expect_value(t, status, scene.Status.Ok);
		recipe, status = viewer_example_recipe(scenario, options.input);
		testing.expect_value(t, status, scene.Status.Ok);
		testing.expect_value(t, recipe.input, scene.Input_Mode.Scripted);
		testing.expect_value(t, recipe.frames, policy.scripted_frames);
		options, status = parse_options([]string{selection, "--input=live"});
		testing.expect_value(t, status, scene.Status.Ok);
		recipe, status = viewer_example_recipe(scenario, options.input);
		if scenario == .Falling_Box
		{
			testing.expect_value(t, status, scene.Status.Invalid_Data);
		}
		else
		{
			testing.expect_value(t, status, scene.Status.Ok);
			testing.expect_value(t, recipe.input, scene.Input_Mode.Live);
			testing.expect_value(t, recipe.frames, 0);
		}
	}
	for arguments in ([9][]string{
		{"--input=scripted"},
		{"--scenario=example/destruction_slice", "--input=unknown"},
		{"--scenario=example/destruction_slice", "--input=live", "--input=scripted"},
		{"--recipe=unused.json", "--input=scripted"},
		{"--replay=unused.epr", "--input=scripted"},
		{"--results=unused", "--input=scripted"},
		{"--scenario=example/destruction_slice", "--input=scripted", "--diagnostic-frames=3", "--timing-output=unused.csv"},
		{"--scenario=example/destruction_slice", "--input=scripted", "--timing-output=unused.csv"},
		{"--scenario=example/destruction_slice", "--input=live", "--recipe=unused.json"},
	})
	{
		status: scene.Status;
		_, status = parse_options(arguments);
		testing.expect_value(t, status, scene.Status.Invalid_Data);
	}
}

@(test)
viewer_scenario_workers_follow_session_recipe :: proc(t: ^testing.T)
{
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	for descriptor, scenario in catalog
	{
		if .Configurable_Workers not_in descriptor.capabilities
		{
			continue;
		}
		selection: string = fmt.tprintf("--scenario=%s", descriptor.id);
		for workers in ([3]int{1, 8, 32})
		{
			options: Options;
			status: scene.Status;
			options, status = parse_options([]string{selection, fmt.tprintf("--workers=%d", workers)});
			testing.expect_value(t, status, scene.Status.Ok);
			testing.expect_value(t, options.workers, workers);
			recipe: scenarios.Recipe;
			recipe, status = viewer_example_recipe(scenario, options.input, options.workers);
			testing.expect_value(t, status, scene.Status.Ok);
			testing.expect_value(t, recipe.workers, workers);
			for input in ([2]scene.Input_Mode{.Scripted, .Live})
			{
				recipe = showcase_recipe_input(recipe, input);
				testing.expect_value(t, recipe.workers, workers);
			}
		}
	}
	for arguments in ([13][]string{
		{"--workers=8"},
		{"--recipe=unused.json", "--workers=8"},
		{"--replay=unused.epr", "--workers=8"},
		{"--results=unused", "--workers=8"},
		{"--scenario=example/destruction_connectivity", "--workers=0"},
		{"--scenario=example/destruction_connectivity", "--workers=-1"},
		{"--scenario=example/destruction_connectivity", "--workers=33"},
		{"--scenario=example/destruction_connectivity", "--workers=8.0"},
		{"--scenario=example/destruction_connectivity", "--workers=many"},
		{"--scenario=example/destruction_connectivity", "--workers="},
		{"--scenario=example/destruction_connectivity", "--workers=99999999999999999999"},
		{"--scenario=example/destruction_connectivity", "--workers=8", "--workers=8"},
		{"--scenario=example/destruction_connectivity", "--workers=8", "--recipe=unused.json"},
	})
	{
		status: scene.Status;
		_, status = parse_options(arguments);
		testing.expect_value(t, status, scene.Status.Invalid_Data);
	}
	status: scene.Status;
	_, status = viewer_example_recipe(.Falling_Box, workers=8);
	testing.expect_value(t, status, scene.Status.Invalid_Data);
}

@(test)
viewer_diagnostics_reject_ambiguous_or_unbounded_inputs :: proc(t: ^testing.T)
{
	directory: string;
	error: os.Error;
	directory, error = os.make_directory_temp("", "entasis-viewer-arguments-", context.allocator);
	if !testing.expect_value(t, error, nil)
	{
		return;
	}
	defer delete(directory);
	defer os.remove(directory);
	output: string = fmt.tprintf("--timing-output=%s/timing.csv", directory);
	selection: string = "--scenario=example/destruction_slice";
	valid: []string = {selection, "--workers=8", "--diagnostic-frames=540", output, "--frame-pacing=capped"};
	options: Options;
	status: scene.Status;
	options, status = parse_options(valid);
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, options.diagnostic_frames, 540);
	testing.expect_value(t, options.workers, 8);
	testing.expect_value(t, options.frame_pacing, Frame_Pacing.Capped);
	invalid: [9][]string = {
		{selection, "--diagnostic-frames=540"},
		{selection, output},
		{selection, "--frame-pacing=uncapped"},
		{selection, "--diagnostic-frames=1", output},
		{selection, "--diagnostic-frames=10001", output},
		{selection, "--diagnostic-frames=540", output, "--frame=1"},
		{selection, "--diagnostic-frames=540", output, "--screenshot=unused.png"},
		{"--results=unused", "--diagnostic-frames=540", output},
		{selection, "--diagnostic-frames=540", output, "--frame-pacing=fast"},
	};
	for arguments in invalid
	{
		_, status = parse_options(arguments);
		testing.expect(t, status != .Ok);
	}
}
