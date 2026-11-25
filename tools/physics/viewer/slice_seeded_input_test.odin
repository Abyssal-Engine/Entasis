#+test
package physics_viewer

import "core:fmt"
import "core:math"
import "core:testing"
import "core:time"
import rl "vendor:raylib"
import destruction "entasis:destruction"
import slice_lab "entasis_examples:showcases/destruction_slice"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

slice_spam_seed_unit :: proc "contextless" (state: ^u32) -> f32
{
	state^ ~= state^ << 13;
	state^ ~= state^ >> 17;
	state^ ~= state^ << 5;
	return f32(state^ >> 8) / 16777216;
}

slice_spam_seeded_stroke :: proc(t: ^testing.T, f: ^Slice_Crossing_Test_Fixture, points: []rl.Vector2,
	idle_steps: int, observation: ^Slice_Spam_Observation) -> scene.Status
{
	for point, sample in points
	{
		observation.sample, observation.frame = sample, 0;
		action: Slice_Pointer_Action = .Pressed if sample == 0 else .Held;
		status: scene.Status = slice_spam_sample_step(t, f, action, point, observation);
		if status != .Ok
		{
			return status;
		}
	}
	end: rl.Vector2 = points[len(points)-1];
	observation.sample = len(points);
	status: scene.Status = slice_spam_sample_step(t, f, .Released, end, observation);
	if status != .Ok
	{
		return status;
	}
	observation.sample += 1;
	for drain in 0..<48
	{
		if f.owner.pending_head >= f.owner.pending_count &&
			f.viewer.slice.stroke.pending_count == 0 && !destruction.session_has_outstanding_requests(&f.owner.session)
		{
			break;
		}
		observation.frame = drain;
		status = slice_spam_sample_step(t, f, .Up, end, observation);
		if status != .Ok
		{
			return status;
		}
	}
	if !testing.expect_value(t, f.owner.pending_head, f.owner.pending_count) ||
		!testing.expect_value(t, f.owner.path.state, slice_lab.Path_Cut_State.Empty) ||
		!testing.expect_value(t, f.viewer.slice.stroke.pending_count, 0) ||
		!testing.expect(t, !destruction.session_has_outstanding_requests(&f.owner.session))
	{
		return .Invalid_Data;
	}
	observation.sample += 1;
	for frame in 0..<idle_steps
	{
		observation.frame = frame;
		status = slice_spam_sample_step(t, f, .Up, end, observation);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

slice_spam_seeded_history :: proc(t: ^testing.T, scenario: scenarios.Scenario, seed: u32, started: time.Tick) -> (status: scene.Status)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	target_root :: 6;
	stroke: int;
	defer if status != .Ok
	{
		fmt.eprintfln("SLICE_SEEDED_HISTORY_FAILURE scenario=%v seed=%#x stroke=%d status=%v", scenario, seed, stroke, status);
	}
	if !testing.expect_value(t, slice_crossing_test_create(&f, scenario), scene.Status.Ok) ||
		!testing.expect_value(t, f.owner.description.threading.worker_count, i32(1)) ||
		slice_spam_fit_camera(t, &f) != .Ok || slice_spam_seeded_frame(t, &f) != .Ok
	{
		return .Invalid_Data;
	}
	observation: Slice_Spam_Observation = {started=started, wall_limit=60*time.Second, mode=.Seeded,
		seed=seed, target_root=target_root, request_target=-1, target_policy=.Registered_Root};
	defer delete(observation.target_snapshot.material);
	state: u32 = seed;
	idle: [3]int = {0, 1, 25};
	for stroke = 0; stroke < 16; stroke += 1
	{
		selected, center, radius := slice_spam_project_target(t, &f, target_root);
		if !testing.expectf(t, selected >= 0, "no visible Slice descendant at tick %d", f.owner.tick)
		{
			return .Invalid_Data;
		}
		angle: f32 = 0;
		bend: f32 = 15 if scenario != .Destruction_Slice else 0;
		if stroke == 1
		{
			angle, bend = math.PI/2, 0;
		}
		else if stroke > 1
		{
			angle = slice_spam_seed_unit(&state)*f32(math.PI);
			bend = radius*(slice_spam_seed_unit(&state)-0.5)*0.3;
		}
		direction: rl.Vector2 = {math.cos(angle), math.sin(angle)};
		perpendicular: rl.Vector2 = {-direction.y, direction.x};
		if stroke > 1
		{
			center += perpendicular*(slice_spam_seed_unit(&state)-0.5)*radius*0.25;
		}
		points: [4]rl.Vector2 = {center-direction*radius, center-direction*(radius*0.33)+perpendicular*bend,
			center+direction*(radius*0.33)+perpendicular*bend, center+direction*radius};
		observation.stroke = stroke;
		status = slice_spam_seeded_stroke(t, &f, points[:], idle[stroke%len(idle)], &observation);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return status;
		}
		if stroke == 0 &&
			(!testing.expect_value(t, f.owner.root_nodes[target_root].state, slice_lab.Node_State.Retired) ||
			!testing.expect(t, (scenario == .Destruction_Slice && observation.hull_two_ray > 0 && observation.hull_publications > 0) ||
				(scenario == .Destruction_Slice_Fruits_Mesh && observation.hull_curved > 0 && observation.mesh_publications > 0) ||
				(scenario == .Destruction_Slice_Fruits_Convex_Compound && observation.hull_curved > 0 && observation.convex_publications > 0)))
		{
			return .Invalid_Data;
		}
		if stroke == 1 &&
			(!testing.expect_value(t, slice_lab.case_node(f.owner, selected).state, slice_lab.Node_State.Retired) ||
			!testing.expect(t, observation.descendant_publications > 0) ||
			!testing.expect(t, scenario == .Destruction_Slice ||
				(scenario == .Destruction_Slice_Fruits_Mesh && observation.mesh_two_ray > 0) ||
				(scenario == .Destruction_Slice_Fruits_Convex_Compound && observation.convex_two_ray > 0)))
		{
			return .Invalid_Data;
		}
	}
	fmt.printfln("SLICE_SEEDED_HISTORY scenario=%v seed=%#x strokes=%d ticks=%d hull=%d mesh=%d convex=%d recuts=%d refused=%d",
		scenario, seed, stroke, f.owner.tick, observation.hull_publications, observation.mesh_publications,
		observation.convex_publications, observation.descendant_publications, observation.refusals);
	return .Ok;
}

@(test)
slice_crossing_seeded_live_inputs_preserve_all_backends :: proc(t: ^testing.T)
{
	started: time.Tick = time.tick_now();
	for scenario in ([3]scenarios.Scenario{.Destruction_Slice, .Destruction_Slice_Fruits_Convex_Compound, .Destruction_Slice_Fruits_Mesh})
	{
		for seed in ([2]u32{0x75319531, 0x9e3779b9})
		{
			if !testing.expect_value(t, slice_spam_seeded_history(t, scenario, seed, started), scene.Status.Ok)
			{
				return;
			}
		}
	}
}
