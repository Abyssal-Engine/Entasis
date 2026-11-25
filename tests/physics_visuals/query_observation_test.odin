package physics_visuals

import "base:intrinsics"
import observation "entasis_tools:physics/observation"
import "core:testing"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"
import sweep_queries "entasis_examples:api/sweep_queries"

@(test)
visual_operations_preserve_queries_and_events :: proc(t: ^testing.T)
{
	ids: [5]scenarios.Scenario = {.Direct_Collision_Queries, .Overlap_And_Events, .Impulses_Solver_Contacts, .Triggers, .Sweep_Queries};
	for id in ids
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
		if id == .Sweep_Queries
		{
			initial: ^scene.Frame = &s.observation.packet.frame;
			testing.expect_value(t, len(initial.overlays), 1);
			testing.expect_value(t, initial.overlays[0].kind, scene.Overlay_Kind.Query_Path);
			expect_visual_point(t, initial.overlays[0].a, {});
			expect_visual_point(t, initial.overlays[0].b, {10, 0, 0});
			testing.expect(t, .Query in initial.states[1]);
			testing.expect_value(t, initial.poses[1], scene.IDENTITY);
		}
		if id == .Triggers
		{
			testing.expect(t, .Sensor in s.observation.packet.frame.states[1]);
		}
		enters, exits, parts, impulses, misses, hits, paths, impulse_arrows: int;
		for step in 0 ..< s.extent
		{
			testing.expect_value(t, scenarios.session_step(&s), scene.Status.Ok);
			frame: ^scene.Frame = &s.observation.packet.frame;
			observations: [64]scene.Overlay;
			testing.expect(t, len(frame.overlays) <= len(observations));
			count: int = min(len(observations), len(frame.overlays));
			intrinsics.mem_copy_non_overlapping(raw_data(observations[:count]), raw_data(frame.overlays[:count]), count*size_of(scene.Overlay));
			for overlay in frame.overlays
			{
				#partial switch overlay.kind
				{
				case .Enter: enters += 1;
				case .Exit: exits += 1;
				case .Contact_Impulse:
					impulses += 1;
					testing.expect(t, overlay.value > 0);
				case .Ray_Miss: misses += 1;
				case .Ray_Hit:
					hits += 1;
					if id == .Sweep_Queries
					{
						owner: ^sweep_queries.Case = s.owner.(^sweep_queries.Case);
						expect_visual_point(t, overlay.a, observation.copy_vector(owner.hit.sweep.location));
						expect_visual_point(t, overlay.b, overlay.a+observation.copy_vector(owner.hit.sweep.normal));
						testing.expect_value(t, overlay.value, owner.hit.sweep.t0);
						expect_visual_point(t, frame.poses[1].position, {10*overlay.value, 0, 0});
					}
				case .Query_Path:
					if id == .Direct_Collision_Queries
					{
						paths += 1;
						testing.expect_value(t, frame.tick, u64(3));
						expect_visual_point(t, overlay.a, {0, 3, 0});
						expect_visual_point(t, overlay.b, {0, -2, 0});
						testing.expect_value(t, overlay.value, f32(1));
					}
					else if id == .Sweep_Queries
					{
						paths += 1;
						testing.expect_value(t, frame.tick, u64(1));
						expect_visual_point(t, overlay.a, {});
						expect_visual_point(t, overlay.b, {10, 0, 0});
						testing.expect_value(t, overlay.value, f32(1));
					}
				case .Line:
					if id == .Impulses_Solver_Contacts
					{
						impulse_arrows += 1;
						testing.expect_value(t, frame.tick, u64(2));
						expect_visual_point(t, overlay.a, frame.poses[0].position+scene.Vec3{1, 0, 0});
						expect_visual_point(t, overlay.b, overlay.a+scene.Vec3{0, 2, 0});
						testing.expect_value(t, overlay.value, f32(2));
					}
				case .Part_State:
					parts += 1;
					testing.expect_value(t, overlay.part_a, i32(1));
					testing.expect_value(t, overlay.value, f32(1));
				}
			}
			testing.expect_value(t, scenarios.session_observe(&s), scene.Status.Ok);
			testing.expect_value(t, scenarios.session_observe(&s), scene.Status.Ok);
			testing.expect_value(t, s.tick, step+1);
			testing.expect_value(t, len(frame.overlays), count);
			for overlay, index in frame.overlays
			{
				testing.expect_value(t, overlay, observations[index]);
			}
		}
		#partial switch id
		{
		case .Direct_Collision_Queries:
			testing.expect_value(t, misses, 1);
			testing.expect_value(t, hits, 1);
			testing.expect_value(t, paths, 1);
			testing.expect_value(t, s.axis, scene.Time_Axis.Operation);
		case .Overlap_And_Events:
			testing.expect_value(t, enters, 1);
			testing.expect_value(t, exits, 1);
		case .Impulses_Solver_Contacts:
			testing.expect_value(t, enters, 1);
			testing.expect_value(t, impulses, 1);
			testing.expect_value(t, impulse_arrows, 1);
		case .Sweep_Queries:
			testing.expect_value(t, paths, 1);
			testing.expect_value(t, hits, 1);
		case .Triggers:
			testing.expect_value(t, enters, 4);
			testing.expect_value(t, exits, 1);
			testing.expect_value(t, parts, 2);
			testing.expect_value(t, s.observation.packet.frame.cycle, u32(1));
		case: unreachable();
		}
	}
}
