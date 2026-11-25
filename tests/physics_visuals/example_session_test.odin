package physics_visuals

import observation "entasis_tools:physics/observation"
import "core:testing"
import "core:strings"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"
import character_controller "entasis_examples:api/character_controller"
import tank_controller "entasis_examples:api/tank_controller"
import vehicle "entasis_examples:api/vehicle"

@(test)
visual_examples_complete_reset_and_release :: proc(t: ^testing.T)
{
	for entry, index in scenarios.CATALOG
	{
		if .Visualization not_in entry.capabilities
		{
			continue;
		}
		s: scenarios.Session;
		cleanup_status: scene.Status = .Ok;
		for cycle: int = 1; cycle <= 2 && cleanup_status == .Ok; cycle += 1
		{
			defer
			{
				cleanup_status = scenarios.session_destroy(&s);
				testing.expectf(t, cleanup_status == .Ok, "%s cycle %d session teardown returned %v",
					entry.id, cycle, cleanup_status);
			}
			r: scenarios.Recipe;
			status: scene.Status;
			r, status = scenarios.recipe_admit(scenarios.Scenario(index), nil);
			testing.expect_value(t, status, scene.Status.Ok);
			status = scenarios.session_create(&s, r);
			testing.expect_value(t, status, scene.Status.Ok);
			if status != .Ok
			{
				return;
			}
			testing.expect_value(t, s.state, scenarios.Session_State.Paused);
			settings_buffer: [4096]u8;
			settings: string;
			availability: scene.Availability;
			settings, availability, status = scenarios.session_settings(&s, settings_buffer[:]);
			testing.expect_value(t, status, scene.Status.Ok);
			testing.expect_value(t, availability, scene.Availability.Available);
			testing.expect(t, strings.contains(settings, entry.id));
			_, _, status = scenarios.session_settings(&s, settings_buffer[:8]);
			testing.expect_value(t, status, scene.Status.Invalid_Data);
			previous_cycle: u32;
			previous_tick: u64;
			steps: int = s.extent if s.extent > 0 else 3;
			for _ in 0 ..< steps
			{
				status = scenarios.session_step(&s);
				testing.expect_value(t, status, scene.Status.Ok);
				if status != .Ok
				{
					return;
				}
				frame: ^scene.Frame = &s.observation.packet.frame;
				testing.expect(t, frame.cycle > previous_cycle || (frame.cycle == previous_cycle && frame.tick > previous_tick), entry.id);
				testing.expect_value(t, scene.frame_admit(frame, s.observation.packet.entities[:], s.observation.packet.geometries[:]), scene.Status.Ok);
				previous_cycle, previous_tick = frame.cycle, frame.tick;
			}
			if s.extent > 0
			{
				testing.expect_value(t, s.state, scenarios.Session_State.Completed);
			}
			else
			{
				testing.expect_value(t, s.state, scenarios.Session_State.Paused);
				testing.expect_value(t, s.phase, scene.Phase.Active);
			}
			testing.expect_value(t, s.tick, steps);
		}
		if cleanup_status != .Ok
		{
			return;
		}
	}
}

@(test)
visual_input_applies_once_at_tick_boundary :: proc(t: ^testing.T)
{
	r: scenarios.Recipe;
	status: scene.Status;
	r, status = scenarios.recipe_admit(.Character_Controller, nil, input=.Live);
	testing.expect_value(t, status, scene.Status.Ok);
	s: scenarios.Session;
	defer scenarios.session_destroy(&s);
	testing.expect_value(t, scenarios.session_create(&s, r), scene.Status.Ok);
	initial: scene.Pose = s.observation.packet.frame.poses[0];
	testing.expect_value(t, s.tick, 0);
	testing.expect_value(t, scenarios.session_step(&s, {mode=.Live, x=2}), scene.Status.Invalid_Data);
	testing.expect_value(t, s.tick, 0);
	testing.expect_value(t, s.observation.packet.frame.poses[0], initial);
	testing.expect_value(t, scenarios.session_step(&s, {mode=.Live, y=1}), scene.Status.Ok);
	testing.expect_value(t, s.tick, 1);
	testing.expect_value(t, s.observation.packet.frame.input, scene.Input{mode=.Live, y=1});
	testing.expect(t, abs(s.observation.packet.frame.poses[0].position.z-initial.position.z-0.1) < 0.00001);
	paused: scene.Pose = s.observation.packet.frame.poses[0];
	testing.expect_value(t, scenarios.session_observe(&s), scene.Status.Ok);
	testing.expect_value(t, scenarios.session_observe(&s), scene.Status.Ok);
	testing.expect_value(t, s.tick, 1);
	testing.expect_value(t, s.observation.packet.frame.poses[0], paused);
	testing.expect_value(t, scenarios.session_step(&s, {mode=.Live}), scene.Status.Ok);
	testing.expect_value(t, s.tick, 2);
	testing.expect_value(t, s.observation.packet.frame.poses[0].position, paused.position);
	testing.expect_value(t, scenarios.session_step(&s), scene.Status.Ok);
	testing.expect_value(t, s.observation.packet.frame.input, scene.Input{x=1});
	testing.expect(t, abs(s.observation.packet.frame.poses[0].position.x-paused.position.x-0.1) < 0.00001);
	before_diagonal: scene.Pose = s.observation.packet.frame.poses[0];
	testing.expect_value(t, scenarios.session_step(&s, {mode=.Live, x=1, y=1}), scene.Status.Ok);
	testing.expect_value(t, s.observation.packet.frame.input, scene.Input{mode=.Live, x=1, y=1});
	horizontal_paths, ground_paths: int;
	for overlay in s.observation.packet.frame.overlays
	{
		if overlay.kind == .Query_Path && overlay.b.y == overlay.a.y
		{
			horizontal_paths += 1;
			testing.expect_value(t, overlay.value, f32(0.1));
			testing.expect(t, abs(overlay.b.x-overlay.a.x-0.07071068) < 0.00001);
			testing.expect(t, abs(overlay.b.z-overlay.a.z-0.07071068) < 0.00001);
			testing.expect_value(t, overlay.a, before_diagonal.position);
		}
		else if overlay.kind == .Query_Path
		{
			ground_paths += 1;
			testing.expect_value(t, overlay.value, f32(0.08));
			expect_visual_point(t, overlay.a, before_diagonal.position);
			expect_visual_point(t, overlay.b, before_diagonal.position+scene.Vec3{0, -0.08, 0});
		}
	}
	testing.expect_value(t, horizontal_paths, 1);
	testing.expect_value(t, ground_paths, 1);
	after_diagonal: scene.Pose = s.observation.packet.frame.poses[0];
	testing.expect(t, abs(after_diagonal.position.x-before_diagonal.position.x-0.07071068) < 0.00001);
	testing.expect(t, abs(after_diagonal.position.z-before_diagonal.position.z-0.07071068) < 0.00001);
	movement: physics.Vector2 = character_controller.movement_from_input(0, -1, -1);
	testing.expect(t, abs(movement.x-0.70710678) < 0.00001);
	testing.expect(t, abs(movement.y-0.70710678) < 0.00001);
	input: scene.Input = {mode=.Live, x=movement.x, y=movement.y};
	testing.expect_value(t, scenarios.session_step(&s, input), scene.Status.Ok);
	testing.expect_value(t, s.observation.packet.frame.input, input);
}

@(test)
visual_controller_inputs_and_suspension_match_native_controls :: proc(t: ^testing.T)
{
	for id in ([2]scenarios.Scenario{.Vehicle, .Tank_Controller})
	{
		r: scenarios.Recipe;
		status: scene.Status;
		r, status = scenarios.recipe_admit(id, nil, frames=2);
		testing.expect_value(t, status, scene.Status.Ok);
		s: scenarios.Session;
		defer scenarios.session_destroy(&s);
		status = scenarios.session_create(&s, r);
		testing.expect_value(t, status, scene.Status.Ok);
		if status != .Ok
		{
			return;
		}
		status = scenarios.session_step(&s);
		testing.expect_value(t, status, scene.Status.Ok);
		if status != .Ok
		{
			return;
		}
		frame: ^scene.Frame = &s.observation.packet.frame;
		mounts: []physics.Vector3;
		vehicle_mounts: [4]physics.Vector3 = vehicle.MOUNTS;
		policy: string;
		#partial switch owner in s.owner
		{
		case ^vehicle.Case:
			testing.expect_value(t, frame.input, scene.Input{mode=.Scripted, x=1, y=0.3});
			testing.expect_value(t, owner.steering, f32(0.18));
			testing.expect_value(t, owner.throttle, f32(1));
			testing.expect_value(t, owner.control, vehicle.Control.Authored);
			mounts = vehicle_mounts[:];
			policy = ";policy=layer-material;deny=vehicle-vehicle;material=1.4,2,30,1;wheels=4;input=throttle,steering;";
		case ^tank_controller.Case:
			testing.expect_value(t, frame.input, scene.Input{mode=.Scripted, x=1, y=0.4});
			testing.expect_value(t, owner.tracks, physics.Vector2{1, 0.4});
			testing.expect_value(t, owner.control, tank_controller.Control.Authored);
			mounts = owner.mounts[:];
			policy = ";policy=layer-material;deny=tank-tank;wheels=6;input=left-track,right-track;";
		}
		testing.expect_value(t, len(frame.overlays), len(mounts));
		for mount, index in mounts
		{
			overlay: scene.Overlay = frame.overlays[index];
			testing.expect_value(t, overlay.kind, scene.Overlay_Kind.Constraint);
			testing.expect_value(t, overlay.value, f32(0.5));
			testing.expect_value(t, overlay.entity_a, frame.ids[0]);
			testing.expect_value(t, overlay.entity_b, frame.ids[index+1]);
			expect_visual_point(t, overlay.a, scene.pose_transform(frame.poses[0], observation.copy_vector(mount)));
			expect_visual_point(t, overlay.b, frame.poses[index+1].position);
		}
		buffer: [4096]u8;
		settings: string;
		availability: scene.Availability;
		settings, availability, status = scenarios.session_settings(&s, buffer[:]);
		testing.expect_value(t, status, scene.Status.Ok);
		testing.expect_value(t, availability, scene.Availability.Available);
		testing.expect(t, strings.contains(settings, policy));
		_, _, status = scenarios.session_settings(&s, buffer[:8]);
		testing.expect_value(t, status, scene.Status.Invalid_Data);
	}
}
