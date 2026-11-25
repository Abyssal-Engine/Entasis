#+test
package physics_viewer

import "core:testing"
import showcase_art "entasis_tools:physics/presentation"
import scenarios "entasis_tools:physics/scenarios"
import scene "entasis_tools:physics/scene"

showcase_test_headless_pane :: proc(t: ^testing.T, v: ^Viewer, s: ^scenarios.Session, presentation: showcase_art.Showcase)
{
	p: ^scene.Scene_Packet = &s.observation.packet;
	v.live, v.admitting_live = s, nil;
	v.mode, v.count = .Live, 1;
	v.cursor = {count=scenarios.session_frame_count(s), index=s.tick, playback=.Running, speed=3};
	v.panes[0] = {renderer={presentation=presentation, geometry_count=len(p.geometries), entity_count=len(p.entities), definition_epoch=p.definition_epoch},
		cached=.Available, displayed_index=s.tick};
	showcase_test_display(t, &v.panes[0], p, v.budget);
	showcase_stats_capture(v, &v.panes[0], &p.frame);
}

showcase_test_display :: proc(t: ^testing.T, pane: ^Pane, p: ^scene.Scene_Packet, budget: u64)
{
	pane.renderer.definition_epoch = p.definition_epoch;
	if p.definition_epoch != 0
	{
		empty: scene.Scene_Packet;
		required: u64;
		_, status := display_packet_stage(&pane.live_display, p, &empty, budget, &required);
		testing.expect_value(t, status, scene.Status.Ok);
	}
}
