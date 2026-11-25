#+test
package physics_viewer

import "core:testing"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
showcase_layout_preserves_control_hit_regions :: proc(t: ^testing.T)
{
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(.Destruction_Connectivity, nil, input=.Live);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	s: scenarios.Session;
	if !testing.expect_value(t, scenarios.session_create(&s, recipe, scene.DEFAULT_BUDGET, .Current), scene.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	viewer: Viewer = {budget=scene.DEFAULT_BUDGET};
	v: ^Viewer = &viewer;
	showcase_test_headless_pane(t, v, &s, .Connectivity);
	defer scene.packet_destroy(&v.panes[0].live_display);
	v.ui.dpi = 1;
	for size in ([2]rl.Vector2{{640, 480}, {1600, 900}})
	{
		v.ui.body = {width=size.x, height=size.y};
		layout: Showcase_UI_Layout = showcase_ui_layout(v);
		testing.expect_value(t, layout.hint.width, f32(0));
		testing.expect_value(t, layout.aim.y, layout.stats.y+layout.stats.height);
		testing.expect(t, layout.stats_card.x+layout.stats_card.width < layout.controls_card.x);
		for point in ([2]rl.Vector2{{layout.aim.x, layout.aim.y}, {layout.aim.x+layout.aim.width, layout.aim.y+layout.aim.height}})
		{
			testing.expect(t, rl.CheckCollisionPointRec(point, layout.stats_card));
			testing.expect_value(t, showcase_ui_input(&layout, point), Input_Owner.Form);
		}
		v.connectivity.shot_blocked = .Available;
		blocked: Showcase_UI_Layout = showcase_ui_layout(v);
		v.connectivity.shot_blocked = .Unavailable;
		testing.expect_value(t, blocked.aim, layout.aim);
		testing.expect_value(t, blocked.play, layout.play);
		testing.expect(t, blocked.hint.width > 0 && blocked.hint.y >= blocked.speed.y+blocked.speed.height);
	}
}
