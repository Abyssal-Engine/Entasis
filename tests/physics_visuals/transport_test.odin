package physics_visuals

import observation "entasis_tools:physics/observation"
import "core:testing"
import "core:strings"
import "core:mem"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"
import replay "entasis_tools:physics/replay"

@(test)
visual_transport_comparison_and_budget :: proc(t: ^testing.T)
{
	metadata: scene.Metadata = {settings="workers=1", settings_state=.Available, configuration="release", components="all"};
	other: scene.Metadata = metadata;
	testing.expect_value(t, scene.comparison_admit(metadata, other), scene.Status.Unsupported);
	metadata.scenario, other.scenario = "example/a", "example/b";
	testing.expect_value(t, scene.comparison_admit(metadata, other), scene.Status.Unsupported);
	other.scenario = metadata.scenario;
	testing.expect_value(t, scene.comparison_admit(metadata, other), scene.Status.Ok);

	testing.expect_value(t, scene.comparison_configuration(metadata, other), scene.Configuration_Comparison.Matching);
	other.settings = "workers=2";
	testing.expect_value(t, scene.comparison_configuration(metadata, other), scene.Configuration_Comparison.Different);
	other = metadata;
	other.configuration = "development";
	testing.expect_value(t, scene.comparison_configuration(metadata, other), scene.Configuration_Comparison.Different);
	other = metadata;
	other.components = "common";
	testing.expect_value(t, scene.comparison_configuration(metadata, other), scene.Configuration_Comparison.Different);
	other.settings_state = .Unavailable;
	testing.expect_value(t, scene.comparison_configuration(metadata, other), scene.Configuration_Comparison.Unavailable);
	testing.expect_value(t, scene.comparison_configuration(other, metadata), scene.Configuration_Comparison.Unavailable);
	r: scenarios.Recipe;
	admission: scene.Status;
	r, admission = scenarios.recipe_admit(.Convex_Hulls, nil);
	testing.expect_value(t, admission, scene.Status.Ok);
	session: scenarios.Session;
	defer scenarios.session_destroy(&session);
	failed_status: scene.Status;
	{
		context.allocator = mem.nil_allocator();
		failed_status = scenarios.session_create(&session, r);
	}
	testing.expect_value(t, failed_status, scene.Status.Out_Of_Memory);
	testing.expect(t, session.owner == nil);
	testing.expect_value(t, scenarios.session_create(&session, r, 1), scene.Status.Budget_Exceeded);
	testing.expect(t, session.required_bytes > 1);
	testing.expect_value(t, scenarios.session_create(&session, r, scenarios.session_bytes(&session)+1), scene.Status.Budget_Exceeded);
	testing.expect_value(t, scenarios.session_create(&session, r, scene.DEFAULT_BUDGET), scene.Status.Ok);
	testing.expect_value(t, scenarios.session_step(&session), scene.Status.Ok);
	testing.expect_value(t, scene.frame_admit(&session.observation.packet.frame, session.observation.packet.entities[:], session.observation.packet.geometries[:]), scene.Status.Ok);
	testing.expect_value(t, session.observation.pending_bytes, u64(0));
	testing.expect(t, scenarios.session_bytes(&session) <= scene.DEFAULT_BUDGET);
	visual_slice_initial_observation_budget(t);
	a, b: replay.Reader;
	a.metadata = {scenario=strings.clone("example/test"), axis=.Physics, timestep=1.0/60};
	b.metadata = a.metadata;
	b.metadata.scenario = strings.clone(a.metadata.scenario);
	a.index = make([]replay.Index_Entry, 5);
	b.index = make([]replay.Index_Entry, 4);
	defer replay.reader_close(&a);
	defer replay.reader_close(&b);
	for &entry, index in a.index
	{
		entry.tick = u64(index);
		entry.phase = .Active;
	}
	for &entry, index in b.index
	{
		entry.tick = u64(index+2);
		entry.phase = .Active;
	}
	b.index[1].phase = .Warmup;
	pairs: [][2]int;
	status: scene.Status;
	pairs, status = replay.comparison_index(&a, &b, 1024);
	defer delete(pairs);
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, len(pairs), 2);
	testing.expect_value(t, pairs[0], [2]int{2, 0});
	testing.expect_value(t, pairs[1], [2]int{4, 2});
	a.selected, b.selected = 2, 1;
	a.packet.frame.tick, b.packet.frame.tick = 2, 3;
	a.required_bytes = 0;
	left_metadata, right_metadata: scene.Metadata = a.metadata, b.metadata;
	left_index, right_index: rawptr = raw_data(a.index), raw_data(b.index);
	left_selected, right_selected: int = a.selected, b.selected;
	failed_pairs: [][2]int;
	pair_probe: Slice_Allocation_Probe = {backing=context.allocator, fail_at=1};
	{
		context.allocator = {procedure=visual_slice_fail_allocator, data=&pair_probe};
		failed_pairs, status = replay.comparison_index(&a, &b, 1024);
	}
	defer delete(failed_pairs);
	testing.expect_value(t, status, scene.Status.Out_Of_Memory);
	testing.expect_value(t, pair_probe.requests, 1);
	testing.expect_value(t, len(failed_pairs), 0);
	testing.expect_value(t, a.required_bytes, u64(len(pairs))*size_of([2]int));
	testing.expect_value(t, a.metadata, left_metadata);
	testing.expect_value(t, b.metadata, right_metadata);
	testing.expect_value(t, rawptr(raw_data(a.index)), left_index);
	testing.expect_value(t, rawptr(raw_data(b.index)), right_index);
	testing.expect_value(t, a.selected, left_selected);
	testing.expect_value(t, b.selected, right_selected);
	testing.expect_value(t, a.packet.frame.tick, u64(2));
	testing.expect_value(t, b.packet.frame.tick, u64(3));
	testing.expect_value(t, len(a.index), 5);
	testing.expect_value(t, len(b.index), 4);
	_, status = replay.comparison_index(&a, &b, 1);
	testing.expect_value(t, status, scene.Status.Budget_Exceeded);
	b.metadata.timestep = 1.0/30;
	_, status = replay.comparison_index(&a, &b, 1024);
	testing.expect_value(t, status, scene.Status.Unsupported);
	cursor: scene.Cursor = {count=5, speed=3, playback=.Running};
	testing.expect_value(t, scene.cursor_advance(&cursor, 1, 1.0/60, 2), 2);
	testing.expect_value(t, cursor.index, 2);
	testing.expect(t, cursor.accumulator>0.9);
	testing.expect_value(t, scene.cursor_seek(&cursor, 4), scene.Status.Ok);
	testing.expect_value(t, cursor.accumulator, f64(0));
}

visual_slice_initial_observation_budget :: proc(t: ^testing.T)
{
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(.Destruction_Slice, nil);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	s: scenarios.Session;
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	if !testing.expect_value(t, scenarios.session_create(&s, recipe), scene.Status.Ok)
	{
		return;
	}
	retained: u64 = scenarios.session_bytes(&s);
	reserved: u64 = retained-observation.observation_bytes(&s.observation);
	minimum: u64 = reserved+size_of(observation.Observation);
	testing.expect_value(t, s.observation.budget, scene.DEFAULT_BUDGET-reserved);
	if !testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, scenarios.session_create(&s, recipe, minimum-1), scene.Status.Budget_Exceeded);
	testing.expect_value(t, s.required_bytes, minimum);
	testing.expect(t, s.owner == nil && len(s.observation.packet.geometries) == 0);
	testing.expect_value(t, scenarios.session_create(&s, recipe, minimum), scene.Status.Budget_Exceeded);
	testing.expect(t, s.required_bytes > minimum && s.required_bytes <= retained);
	testing.expect(t, s.owner == nil && len(s.observation.packet.geometries) == 0);
	if !testing.expect_value(t, scenarios.session_create(&s, recipe), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, scenarios.session_bytes(&s), retained);
	testing.expect_value(t, s.observation.packet.frame.tick, u64(0));
	testing.expect(t, len(s.observation.packet.geometries) > 0);
}
