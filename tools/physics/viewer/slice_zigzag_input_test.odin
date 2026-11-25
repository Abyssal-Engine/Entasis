#+test
package physics_viewer

import "core:math"
import "core:testing"
import "core:time"
import rl "vendor:raylib"
import physics "entasis:physics"
import slice_lab "entasis_examples:showcases/destruction_slice"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

Slice_Spam_Pacing :: enum
{
	Settled,
	Continuous,
}

// target the current visible descendant after real motion between zigzag strokes
slice_spam_run_late_zigzag_prefix :: proc(t: ^testing.T, started: time.Tick, scenario: scenarios.Scenario,
	pacing: Slice_Spam_Pacing = .Settled)
{
	target_root: int = 6;
	mode: Slice_Spam_Mode = .Curved_Spam;
	target_steps: int = 2050 if pacing == .Settled else 48*18;
	idle_ticks: int = 52 if pacing == .Settled else 0;
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, scenario), scene.Status.Ok)
	{
		return;
	}
	if !testing.expect_value(t, f.owner.description.threading.worker_count, i32(1)) ||
		!testing.expect_value(t, f.owner.description.solve.velocity_iterations, i32(1)) ||
		!testing.expect_value(t, f.owner.description.solve.substeps, i32(4)) ||
		!testing.expect_value(t, f.owner.body_count, slice_lab.ROOT_COUNT+1)
	{
		return;
	}
	if slice_spam_fit_camera(t, &f) != .Ok
	{
		return;
	}
	center: rl.Vector2;
	radius: f32;
	angles: [4]f32 = {0, math.PI/2, math.PI/4, 3*math.PI/4};
	// the stroke follows the selected root, and the viewer can admit other objects it crosses
	observation: Slice_Spam_Observation = {started=started, wall_limit=90*time.Second, mode=mode,
		target_root=target_root, request_target=-1, target_policy=.Registered_Root};
	defer delete(observation.target_snapshot.material);
	point: rl.Vector2;
	for stroke: int = 0; stroke < 48 && f.owner.tick < target_steps; stroke += 1
	{
		selected_node: int;
		selected_node, center, radius = slice_spam_project_target(t, &f, target_root);
		if !testing.expect(t, selected_node >= 0)
		{
			return;
		}
		angle: f32 = angles[stroke%len(angles)];
		direction: rl.Vector2 = {math.cos(angle), math.sin(angle)};
		perpendicular: rl.Vector2 = {-direction.y, direction.x};
		observation.stroke = stroke;
		phase: f32 = 1 if stroke%2 == 0 else -1;
		station_scale: f32 = radius/142;
		bend: rl.Vector2 = perpendicular*(28*phase*station_scale);
		zigzag_points: [9]rl.Vector2 = {
			center-direction*radius,
			center-direction*(72*station_scale)+bend,
			center-direction*(48*station_scale)-bend,
			center-direction*(24*station_scale)+bend,
			center-bend,
			center+direction*(24*station_scale)+bend,
			center+direction*(48*station_scale)-bend,
			center+direction*(72*station_scale)+bend,
			center+direction*radius,
		};
		points: []rl.Vector2 = zigzag_points[:];
		for sample, index in points
		{
			point = sample;
			frames: int = 1 if index == 0 else 2;
			for frame: int = 0; frame < frames; frame += 1
			{
				observation.sample, observation.frame = index, frame;
				action: Slice_Pointer_Action = .Pressed if index == 0 else .Held;
				status: scene.Status = slice_spam_sample_step(t, &f, action, point, &observation);
				if !testing.expect_value(t, status, scene.Status.Ok)
				{
					return;
				}
			}
		}
		observation.sample, observation.frame = len(points), 0;
		status: scene.Status = slice_spam_sample_step(t, &f, .Released, point, &observation);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
		for idle_frame: int = 0; idle_frame < idle_ticks && f.owner.tick < target_steps; idle_frame += 1
		{
			observation.sample, observation.frame = len(points)+1, idle_frame;
			status = slice_spam_sample_step(t, &f, .Up, point, &observation);
			if !testing.expect_value(t, status, scene.Status.Ok)
			{
				return;
			}
		}
	}
	testing.expect_value(t, f.owner.tick, target_steps);
	testing.expect_value(t, observation.steps, target_steps);
	if f.owner.fragment_collider == .Mesh
	{
		testing.expect_value(t, f.owner.cut_count, 44);
		testing.expect_value(t, f.owner.mesh_body_count, 47);
		testing.expect_value(t, observation.hull_curved, 3);
		testing.expect_value(t, observation.mesh_publications, 44);
		testing.expect(t, observation.target_mesh_recuts > 0);
		triangles: int;
		for index: int = 0; index < f.owner.node_count; index += 1
		{
			node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, index);
			if node.state == .Live && node.geometry == .Mesh
			{
				triangles += (len(node.proxy.exterior)+len(node.proxy.interior))/3;
			}
		}
		testing.expect_value(t, triangles, 33_166);
	}
	else
	{
		testing.expect(t, f.owner.cut_count > 0);
		testing.expect_value(t, f.owner.mesh_body_count, 0);
		testing.expect_value(t, observation.mesh_publications, 0);
		testing.expect(t, observation.convex_publications > 0);
		testing.expect_value(t, observation.convex_publications+observation.hull_publications, f.owner.cut_count);
		if pacing == .Settled
		{
			if observation.first_decline_tick > 0
			{
				testing.expect(t, observation.continued_ticks > 0);
				testing.expect(t, observation.publications_after_decline > 0);
			}
			if observation.first_root_decline_tick > 0
			{
				testing.expect(t, observation.publications_after_root_decline > 0);
			}
			if observation.first_recenter_decline_tick > 0
			{
				testing.expect(t, observation.recenter_continued_ticks > 0);
				testing.expect(t, observation.publications_after_recenter_decline > 0);
				testing.expect_value(t, observation.recenter_continued_ticks, target_steps-observation.first_recenter_decline_tick);
			}
		}
		else
		{
			testing.expect_value(t, observation.stroke, 47);
			if observation.first_inverse_decline_tick > 0
			{
				testing.expect(t, observation.inverse_continued_ticks > 0);
				testing.expect_value(t, observation.inverse_continued_ticks, target_steps-observation.first_inverse_decline_tick);
			}
		}
	}
	testing.expect_value(t, slice_lab.case_check(f.owner), physics.Status.Ok);
	admissions, publications: int;
	for root: int = 0; root < slice_lab.ROOT_COUNT; root += 1
	{
		admissions += observation.root_admissions[root];
		publications += observation.root_publications[root];
		testing.expect(t, observation.root_publications[root] <= observation.root_admissions[root]);
		if observation.root_admissions[root] == 0
		{
			testing.expect_value(t, f.owner.root_nodes[root].state, slice_lab.Node_State.Live);
		}
	}
	testing.expect_value(t, admissions, observation.hull_two_ray+observation.hull_curved+
		observation.mesh_two_ray+observation.mesh_curved+observation.convex_two_ray+observation.convex_curved);
	testing.expect_value(t, publications, f.owner.cut_count);
}

@(test)
slice_crossing_sphere_late_zigzag_prefix_keeps_simulation_running :: proc(t: ^testing.T)
{
	slice_spam_run_late_zigzag_prefix(t, time.tick_now(), .Destruction_Slice_Fruits_Mesh);
}

@(test)
slice_crossing_convex_sphere_late_zigzag_prefix_keeps_simulation_running :: proc(t: ^testing.T)
{
	slice_spam_run_late_zigzag_prefix(t, time.tick_now(), .Destruction_Slice_Fruits_Convex_Compound);
}

@(test)
slice_crossing_convex_sphere_dense_zigzags_keep_simulation_running :: proc(t: ^testing.T)
{
	slice_spam_run_late_zigzag_prefix(t, time.tick_now(), .Destruction_Slice_Fruits_Convex_Compound, .Continuous);
}
