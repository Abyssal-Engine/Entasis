package destruction_connectivity_presentation

import authored "entasis_examples:showcases/destruction_connectivity"
import scene "entasis_tools:physics/scene"

BRIDGE_FRAME_METRIC_CAPACITY :: 11;
CUT_OVERLAY_TICKS :: 60;

metrics :: proc(c: ^authored.Case) -> [6]scene.Metric
{
	return {
		{.Operation_Index, f64(c.launch_count)},
		{.Bridge_Shots_Fired, f64(c.launch_count)},
		{.Bridge_Ball_Contacts, f64(c.shot_impact_count)},
		{.Bridge_Balls_In_Flight, f64(authored.case_projectiles_in_flight(c))},
		{.Bridge_Runtime_Cuts, f64(c.runtime_cut_count)},
		{.Bridge_Span_Released, 1 if c.released == .Released else 0},
	};
}

observe_recent_cuts :: proc(c: ^authored.Case, frame: ^scene.Frame)
{
	if c.cut_event_count == 0 || frame.tick-c.cut_tick >= CUT_OVERLAY_TICKS
	{
		return;
	}
	append(&frame.metrics, scene.Metric{.Impact_Tick, f64(c.cut_tick)});
	for event in c.cut_events[:c.cut_event_count]
	{
		point: scene.Vec3 = {event.point.x, event.point.y, event.point.z};
		normal: scene.Vec3 = {event.normal.x, event.normal.y, event.normal.z};
		append(&frame.overlays, scene.Overlay{kind=.Contact_Impulse,
			entity_a=scene.NO_ENTITY, entity_b=scene.NO_ENTITY, part_a=-1, part_b=-1,
			a=point, b=point+normal*event.impulse, value=event.impulse});
	}
}
