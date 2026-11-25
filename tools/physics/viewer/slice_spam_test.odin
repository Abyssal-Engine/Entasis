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

// every classification history owns a fresh complete scene and its real physics
slice_spam_run_mode :: proc(t: ^testing.T, scenario: scenarios.Scenario, target_root: int,
	mode: Slice_Spam_Mode, started: time.Tick)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, scenario), scene.Status.Ok)
	{
		return;
	}
	if slice_spam_fit_camera(t, &f) != .Ok
	{
		return;
	}
	body: physics.Body_State;
	body_status: physics.Status;
	body, body_status = physics.body_get(&f.owner.world, f.owner.root_nodes[target_root].body);
	if !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return;
	}
	center: rl.Vector2 = slice_crossing_test_pixel(&f, {body.pose.position.x, body.pose.position.y, body.pose.position.z});
	radius: f32 = 130;
	if scenario == .Destruction_Slice_Fruits_Mesh
	{
		node: ^slice_lab.Fracture_Node = &f.owner.root_nodes[target_root];
		bounds: [2]physics.Vector3 = slice_lab.slice_crossing_visual_bounds(node);
		for corner: int = 0; corner < 8; corner += 1
		{
			point: physics.Vector3 = {
				bounds[0].x if corner&1 == 0 else bounds[1].x,
				bounds[0].y if corner&2 == 0 else bounds[1].y,
				bounds[0].z if corner&4 == 0 else bounds[1].z,
			};
			pixel: rl.Vector2 = slice_path_test_root_pixel(&f, node.root_offset, body.pose, point);
			radius = max(radius, math.ceil(rl.Vector2Distance(center, pixel)+24));
		}
	}
	angles: [4]f32 = {0, math.PI/2, math.PI/4, 3*math.PI/4};
	observation: Slice_Spam_Observation = {started=started, wall_limit=60*time.Second, mode=mode,
		target_root=target_root, request_target=-1};
	point: rl.Vector2;
	for stroke: int = 0; stroke < 48; stroke += 1
	{
		angle: f32 = angles[stroke%len(angles)];
		direction: rl.Vector2 = {math.cos(angle), math.sin(angle)};
		perpendicular: rl.Vector2 = {-direction.y, direction.x};
		offset: f32 = 15 if mode == .Curved_Spam || (mode == .Curve_Then_Straight && stroke == 0) else 0;
		observation.stroke = stroke;
		points: [4]rl.Vector2 = {center-direction*radius, center-direction*45+perpendicular*offset,
			center+direction*45+perpendicular*offset, center+direction*radius};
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
		observation.sample, observation.frame = 4, 0;
		status: scene.Status = slice_spam_sample_step(t, &f, .Released, point, &observation);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
	}
	for frame: int = 0; frame < 1800; frame += 1
	{
		observation.stroke, observation.sample, observation.frame = 48, 5, frame;
		status: scene.Status = slice_spam_sample_step(t, &f, .Up, point, &observation);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
	}
	testing.expect(t, f.owner.cut_count >= 2);
	if mode == .Fresh_Straight
	{
		testing.expect_value(t, f.owner.mesh_body_count, 0);
		testing.expect(t, observation.hull_two_ray > 0 && observation.hull_publications > 0);
		testing.expect_value(t, observation.mesh_publications, 0);
	}
	else
	{
		testing.expect(t, f.owner.mesh_body_count >= 2);
		testing.expect(t, observation.hull_curved > 0 && observation.mesh_publications > 0);
		if mode == .Curve_Then_Straight
		{
			testing.expect(t, observation.mesh_two_ray > 0);
		}
	}
	testing.expect_value(t, slice_lab.case_check(f.owner), physics.Status.Ok);
	for root: int = 0; root < slice_lab.ROOT_COUNT; root += 1
	{
		if root != target_root
		{
			testing.expect_value(t, f.owner.root_nodes[root].state, slice_lab.Node_State.Live);
		}
	}
}

// classify exact straight input separately from straight recuts of curved meshes
@(test)
slice_crossing_sphere_spam_keeps_simulation_running :: proc(t: ^testing.T)
{
	started: time.Tick = time.tick_now();
	for scenario in ([1]scenarios.Scenario{.Destruction_Slice_Fruits_Mesh})
	{
		target_root: int = 6;
		for mode in ([3]Slice_Spam_Mode{.Fresh_Straight, .Curve_Then_Straight, .Curved_Spam})
		{
			slice_spam_run_mode(t, scenario, target_root, mode, started);
		}
	}
}
