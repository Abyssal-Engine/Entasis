#+test
package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:testing"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
viewer_keyboard_ownership_preserves_pointer_scene_camera_controls :: proc(t: ^testing.T)
{
	session: scenarios.Session = {recipe={scenario=.Destruction_Slice, input=.Live}};
	v: Viewer = {mode=.Live, live=&session, cursor={playback=.Running}};
	testing.expect_value(t, viewer_keyboard_control(&v), scene.Availability.Unavailable);
	for scenario in ([3]scenarios.Scenario{.Character_Controller, .Vehicle, .Tank_Controller})
	{
		session.recipe.scenario = scenario;
		testing.expect_value(t, viewer_keyboard_control(&v), scene.Availability.Available);
	}
	session.recipe.scenario = .Vehicle;
	v.cursor.playback = .Paused;
	testing.expect_value(t, viewer_keyboard_control(&v), scene.Availability.Unavailable);
	v.cursor.playback = .Running;
	session.recipe.input = .Scripted;
	testing.expect_value(t, viewer_keyboard_control(&v), scene.Availability.Unavailable);
	session.recipe.input = .Live;
	v.live = nil;
	for mode in ([2]Mode{.Replay, .Browser})
	{
		v.mode = mode;
		testing.expect_value(t, viewer_keyboard_control(&v), scene.Availability.Unavailable);
	}
}

@(test)
citadel_scripted_cameras_preserve_linking_and_rejected_topology :: proc(t: ^testing.T)
{
	v: Viewer = {mode=.Replay, count=2, camera_link=.Independent};
	defer scene.packet_destroy(&v.panes[0].reader.packet);
	defer scene.packet_destroy(&v.panes[1].reader.packet);
	v.ui.image_count = 2;
	offsets: [2][3]int = {{0, 1, 2}, {0, 1, 2}};
	roles: [2][2]rendering.Part_Role;
	for &pane, side in v.panes
	{
		p: ^scene.Scene_Packet = &pane.reader.packet;
		append(&p.geometries, scene.Geometry{kind=.Box, size={24, 26, 12}, minimum={-12, 0, -6}, maximum={12, 26, 6}});
		append(&p.entities, scene.Entity{kind=.Body, geometry=0, group=0}, scene.Entity{kind=.Body, geometry=0, group=1});
		append(&p.frame.ids, 0, 1);
		append(&p.frame.poses, scene.IDENTITY,
			scene.Pose{position={-7, 5, -35 if side == 0 else -5}, orientation=quaternion128(1)});
		append(&p.frame.states, scene.State{}, scene.State{});
		p.frame.tick = u64(side*90);
		pane.reader.metadata.timestep = 1.0/60.0;
		pane.renderer = {presentation=.Citadel, geometry_count=1, entity_count=2,
			part_offsets=offsets[side][:], part_roles=roles[side][:],
			subject_minimum={-12, 0, -6}, subject_maximum={12, 26, 6}};
		v.ui.images[side] = {f32(side*968), 0, 960, 1009};
		testing.expect_value(t, scene.frame_admit(&p.frame, p.entities[:], p.geometries[:]), scene.Status.Ok);
	}

	// different incoming projectile positions must remain independent when asked
	viewer_camera_direct(&v);
	approach: [2]Camera = {v.panes[0].camera, v.panes[1].camera};
	testing.expect(t, approach[0] != approach[1]);
	testing.expect(t, approach[0].distance > 0 && approach[1].distance > 0);
	v.camera_link = .Linked;
	for active in 0 ..< 2
	{
		v.active_pane = active;
		viewer_camera_direct(&v);
		testing.expect_value(t, v.panes[0].camera, approach[active]);
		testing.expect_value(t, v.panes[1].camera, approach[active]);
	}

	// post-impact direction follows the selected packet's actual tick and bounds
	for &pane, side in v.panes
	{
		p: ^scene.Scene_Packet = &pane.reader.packet;
		p.frame.tick = u64(54+side*120);
		p.frame.poses[0].position = {f32(side*6), 0, 0};
		append(&p.frame.metrics, scene.Metric{kind=.Impact_Tick, value=52});
		append(&p.frame.overlays, scene.Overlay{kind=.Contact_Impulse, a={-7, 5, -4}, b={-7, 5, -5}, value=1000});
		testing.expect_value(t, scene.frame_admit(&p.frame, p.entities[:], p.geometries[:]), scene.Status.Ok);
	}
	v.camera_link = .Independent;
	viewer_camera_direct(&v);
	after: [2]Camera = {v.panes[0].camera, v.panes[1].camera};
	testing.expect(t, after[0] != after[1]);
	testing.expect(t, after[0] != approach[0] && after[1] != approach[1]);
	v.camera_link = .Linked;
	for active in 0 ..< 2
	{
		v.active_pane = active;
		viewer_camera_direct(&v);
		testing.expect_value(t, v.panes[0].camera, after[active]);
		testing.expect_value(t, v.panes[1].camera, after[active]);
	}

	// rejecting either pane must retain both previous linked cameras, including
	// when the unadmitted packet is the inactive comparison source
	v.active_pane = 0;
	v.panes[0].camera = approach[0];
	v.panes[1].camera = approach[1];
	for rejected in 0 ..< 2
	{
		v.panes[rejected].renderer.geometry_count = 0;
		viewer_camera_direct(&v);
		testing.expect_value(t, v.panes[0].camera, approach[0]);
		testing.expect_value(t, v.panes[1].camera, approach[1]);
		v.panes[rejected].renderer.geometry_count = 1;
	}
	v.camera_link = .Independent;
	v.panes[0].renderer.entity_count = 1;
	viewer_camera_direct(&v);
	testing.expect_value(t, v.panes[0].camera, approach[0]);
	testing.expect_value(t, v.panes[1].camera, after[1]);
	v.panes[0].renderer.entity_count = 2;

	// an active free camera remains user-owned while linked to its comparison
	v.camera_link = .Linked;
	v.panes[0].camera = {target={3, 4, 5}, yaw=0.2, pitch=0.3, distance=40, control=.Free};
	free: Camera = v.panes[0].camera;
	viewer_camera_direct(&v);
	testing.expect_value(t, v.panes[0].camera, free);
	testing.expect_value(t, v.panes[1].camera, free);
}
