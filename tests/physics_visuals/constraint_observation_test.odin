package physics_visuals

import observation "entasis_tools:physics/observation"
import "core:testing"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"
import ragdoll "entasis_examples:api/ragdoll"

expect_visual_point :: proc(t: ^testing.T, actual, expected: scene.Vec3)
{
	for lane in 0 ..< len(actual)
	{
		testing.expect(t, abs(actual[lane]-expected[lane]) < 0.00001);
	}
}

@(test)
visual_constraint_overlays_use_authored_targets :: proc(t: ^testing.T)
{
	for id in ([2]scenarios.Scenario{.Constraints, .Substepping})
	{
		r: scenarios.Recipe;
		status: scene.Status;
		r, status = scenarios.recipe_admit(id, nil);
		testing.expect_value(t, status, scene.Status.Ok);
		s: scenarios.Session;
		defer scenarios.session_destroy(&s);
		status = scenarios.session_create(&s, r);
		testing.expect_value(t, status, scene.Status.Ok);
		if status != .Ok
		{
			return;
		}
		frame: ^scene.Frame = &s.observation.packet.frame;
		seen_cycles: bit_set[0..<2];
		for _ in 0 ..= s.extent
		{
			testing.expect_value(t, len(frame.overlays), 1);
			overlay: scene.Overlay = frame.overlays[0];
			testing.expect_value(t, overlay.kind, scene.Overlay_Kind.Constraint);
			testing.expect_value(t, overlay.value, f32(2) if id == .Constraints else f32(1));
			expect_visual_point(t, overlay.a, frame.poses[0].position);
			expect_visual_point(t, overlay.b, frame.poses[1].position);
			if id == .Substepping
			{
				testing.expect(t, frame.cycle <= 1);
				seen_cycles += {int(frame.cycle)};
				substep_metrics: int;
				for metric in frame.metrics
				{
					if metric.kind == .Substeps
					{
						substep_metrics += 1;
						testing.expect_value(t, metric.value, f64(1) if frame.cycle == 0 else f64(4));
					}
				}
				testing.expect_value(t, substep_metrics, 1);
			}
			if s.state != .Completed
			{
				status = scenarios.session_step(&s);
				testing.expect_value(t, status, scene.Status.Ok);
				if status != .Ok
				{
					return;
				}
			}
		}
		if id == .Substepping
		{
			testing.expect(t, 0 in seen_cycles && 1 in seen_cycles);
		}
	}
	r: scenarios.Recipe;
	status: scene.Status;
	r, status = scenarios.recipe_admit(.Ragdoll, nil);
	testing.expect_value(t, status, scene.Status.Ok);
	s: scenarios.Session;
	defer scenarios.session_destroy(&s);
	status = scenarios.session_create(&s, r);
	testing.expect_value(t, status, scene.Status.Ok);
	if status != .Ok
	{
		return;
	}
	testing.expect_value(t, scenarios.session_step(&s), scene.Status.Ok);
	owner: ^ragdoll.Case = s.owner.(^ragdoll.Case);
	frame: ^scene.Frame = &s.observation.packet.frame;
	testing.expect_value(t, len(frame.overlays), 10);
	for link, index in ragdoll.LINKS
	{
		a, b: physics.Body_State;
		native_status: physics.Status;
		a, native_status = physics.body_get(&owner.world, owner.bodies[link[0]]);
		testing.expect_value(t, native_status, physics.Status.Ok);
		b, native_status = physics.body_get(&owner.world, owner.bodies[link[1]]);
		testing.expect_value(t, native_status, physics.Status.Ok);
		anchor, centers: scene.Overlay = frame.overlays[index*2], frame.overlays[index*2+1];
		testing.expect_value(t, anchor.kind, scene.Overlay_Kind.Constraint);
		testing.expect_value(t, centers.kind, scene.Overlay_Kind.Line);
		testing.expect_value(t, anchor.entity_a, frame.ids[link[0]]);
		testing.expect_value(t, anchor.entity_b, frame.ids[link[1]]);
		testing.expect_value(t, centers.entity_a, anchor.entity_a);
		testing.expect_value(t, centers.entity_b, anchor.entity_b);
		expect_visual_point(t, anchor.a, observation.copy_vector(a.pose.position)+observation.copy_vector(ragdoll.rotate_vector(a.pose.orientation, owner.offsets_a[index])));
		expect_visual_point(t, anchor.b, observation.copy_vector(b.pose.position)+observation.copy_vector(ragdoll.rotate_vector(b.pose.orientation, owner.offsets_b[index])));
		expect_visual_point(t, centers.a, observation.copy_vector(a.pose.position));
		expect_visual_point(t, centers.b, observation.copy_vector(b.pose.position));
	}
}
