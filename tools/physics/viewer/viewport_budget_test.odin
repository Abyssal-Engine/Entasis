#+test
package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:mem"
import "core:testing"
import scene "entasis_tools:physics/scene"

@(test)
viewport_rejected_topology_retains_cached_image :: proc (t: ^testing.T)
{
	packet: scene.Scene_Packet;
	defer scene.packet_destroy(&packet);
	append(&packet.geometries,
		scene.Geometry{kind=.Box, size={1, 1, 1}, minimum={-0.5, -0.5, -0.5}, maximum={0.5, 0.5, 0.5}},
		scene.Geometry{kind=.Box, size={2, 2, 2}, minimum={-1, -1, -1}, maximum={1, 1, 1}});
	append(&packet.entities, scene.Entity{kind=.Body, geometry=0}, scene.Entity{kind=.Body, geometry=1});
	append(&packet.frame.ids, 1);
	append(&packet.frame.poses, scene.IDENTITY);
	append(&packet.frame.states, scene.State{});
	testing.expect_value(t, scene.frame_admit(&packet.frame, packet.entities[:], packet.geometries[:]), scene.Status.Ok);
	offsets: [2]int = {0, 1};
	roles: [1]rendering.Part_Role = {.Solid};
	v: Viewer = {mode=.Replay, count=1};
	v.ui.image_count = 1;
	v.ui.images[0] = {0, 0, 1600, 1000};
	v.panes[0] = {
		reader={packet=packet},
		renderer={geometry_count=1, entity_count=1, part_offsets=offsets[:], part_roles=roles[:],
			shader={id=51}, impact_sprite={id=52}, marker_scale=2, presentation=.Citadel},
		camera={target={3, 4, 5}, yaw=0.2, pitch=0.3, distance=20},
		texture={id=53, texture={id=54, width=3200, height=2000}},
		cached=.Available, data_dirty=.Available,
	};
	before: Pane = v.panes[0];
	testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
	testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &before, size_of(Pane)), 0);
	testing.expect_value(t, roles[0], rendering.Part_Role.Solid);
	testing.expect_value(t, offsets, [2]int{0, 1});
}

@(test)
viewport_resize_budget_rejection_preserves_cached_target :: proc (t: ^testing.T)
{
	fixture: Renderer_Resource_Test_Fixture;
	renderer_resource_test_init(&fixture);
	defer scene.packet_destroy(&fixture.packet);
	scene.geometry_destroy(&fixture.packet.geometries[2]);
	resize(&fixture.packet.geometries, 1);
	resize(&fixture.packet.entities, 1);
	resize(&fixture.packet.frame.ids, 1);
	resize(&fixture.packet.frame.poses, 1);
	resize(&fixture.packet.frame.states, 1);
	fixture.packet.frame.ids[0] = 0;
	testing.expect_value(t, scene.frame_admit(&fixture.packet.frame, fixture.packet.entities[:], fixture.packet.geometries[:]), scene.Status.Ok);
	v: Viewer = {mode=.Replay, count=1};
	v.ui.image_count = 1;
	v.ui.images[0] = {0, 0, 640, 480};
	v.cursor = {playback=.Running, accumulator=0.5};
	v.panes[0] = {
		reader={packet=fixture.packet, owned_bytes=scene.packet_bytes(&fixture.packet)},
		renderer=fixture.renderer,
		camera={target={3, 4, 5}, yaw=0.2, pitch=0.3, distance=20, control=.Free},
		texture={id=53, texture={id=54, width=1600, height=900}, depth={id=55, width=1600, height=900}},
		cached=.Available,
	};
	v.panes[0].renderer.presentation = .Standard;
	v.panes[0].cached_camera = v.panes[0].camera;
	held_bytes: u64 = viewer_content_bytes(&v);
	v.budget = held_bytes;
	target_bytes: u64 = 8*1600*900;
	testing.expect_value(t, viewport_target_bytes(&v.panes[0]), target_bytes);
	testing.expect_value(t, v.budget, fixture.renderer.bytes+v.panes[0].reader.owned_bytes+target_bytes);
	before: Pane = v.panes[0];
	tracking: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracking, context.allocator);
	defer mem.tracking_allocator_destroy(&tracking);
	{
		context.allocator = mem.tracking_allocator(&tracking);
		// the old target fits exactly. the actual resize admission must retain it
		// while rejecting the complete new-target peak before any graphics call
		for attempt: int = 0; attempt < 2; attempt += 1
		{
			testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
			testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
			testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
			testing.expect_value(t, v.cursor.accumulator, f64(0));
			testing.expect_value(t, v.required_bytes, v.budget+u64(8)*1280*960);
			testing.expect_value(t, v.available_bytes, v.budget);
			testing.expect_value(t, v.panes[0].target_request, Viewport_Target_Request{1280, 960, .Budget_Exceeded});
			before.target_request = v.panes[0].target_request;
			testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &before, size_of(Pane)), 0);
			testing.expect_value(t, viewport_positional_ready(&v), scene.Availability.Unavailable);
		}
		// returning to the retained size requires no GL work. it clears
		// only the resize error and leaves playback paused for the user's choice
		v.ui.images[0] = {0, 0, 800, 450};
		testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
		testing.expect_value(t, v.ui.status, scene.Status.Ok);
		testing.expect_value(t, v.panes[0].target_request, Viewport_Target_Request{1600, 900, .Ok});
		testing.expect_value(t, v.panes[0].texture, before.texture);
		testing.expect_value(t, v.panes[0].cached, scene.Availability.Available);
		testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
		testing.expect_value(t, viewport_positional_ready(&v), scene.Availability.Available);

		// a later report with identical values does not belong to the resize
		v.ui.images[0] = {0, 0, 640, 480};
		testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
		required, available: u64 = v.required_bytes, v.available_bytes;
		v.ui.status = viewer_budget_failure(&v, required, available);
		testing.expect_value(t, v.ui.viewport_status_owner, nil);
		v.ui.images[0] = {0, 0, 800, 450};
		testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
		testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
		testing.expect_value(t, v.required_bytes, required);
		testing.expect_value(t, v.available_bytes, available);
		v.ui.status = .Ok;

		// a new replay packet may already be selected while the pane retains its
		// former image. keep the statistics with the last successful pane draw
		pane: ^Pane = &v.panes[0];
		pane.renderer.presentation = .Connectivity;
		pane.policy = showcase_policy(.Connectivity);
		v.performance.physics = {calls=1, last=1_000_000, total=1_000_000, worst=1_000_000};
		v.performance.destruction = {calls=1, last=2_000_000, total=2_000_000, worst=2_000_000};
		showcase_stats_capture(&v, pane, &pane.reader.packet.frame);
		old_stats: Showcase_Stats = pane.showcase_stats;
		testing.expect_value(t, old_stats.available, scene.Availability.Available);
		testing.expect_value(t, old_stats.physics_available, scene.Availability.Unavailable);
		testing.expect_value(t, old_stats.destruction.calls, u64(0));
		testing.expect_value(t, old_stats.solver_available, scene.Availability.Unavailable);
		pane.reader.packet.frame.tick += 1;
		v.ui.images[0] = {0, 0, 1600, 1000};
		testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
		testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
		testing.expect_value(t, pane.texture, before.texture);
		testing.expect_value(t, pane.showcase_stats, old_stats);

		// the new target fits. the visible style would grow past the combined
		// old-target, new-target and renderer allowance, before any GL target exists
		v.budget = held_bytes+u64(8)*1600*1000;
		v.cursor.playback, v.cursor.accumulator = .Running, 0.5;
		v.ui.status = .Ok;
		pane.camera = {distance=20, control=.Free};
		pane.renderer.batches[0].transforms = nil;
		testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
		testing.expect(t, pane.renderer.required_bytes > pane.renderer.bytes);
		testing.expect_value(t, v.required_bytes, v.budget+2*4*size_of([16]f32));
		testing.expect_value(t, v.available_bytes, v.budget);
		testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
		testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
		testing.expect_value(t, v.cursor.accumulator, f64(0));
		testing.expect_value(t, pane.texture, before.texture);
		testing.expect_value(t, pane.cached, scene.Availability.Available);
		testing.expect_value(t, pane.cached_camera, before.cached_camera);
		testing.expect_value(t, pane.cached_filter, before.cached_filter);
		testing.expect_value(t, pane.showcase_stats, old_stats);
		testing.expect_value(t, viewport_target_bytes(pane), target_bytes);

		pane.renderer.mode = .Indirect;
		pane.renderer.indirect.api.wait = renderer_indirect_test_wait;
		previous_request: Viewport_Target_Request = pane.target_request;
		pane.renderer.indirect.frames[0].fence = rawptr(uintptr(0x911D));
		testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
		testing.expect_value(t, v.ui.status, scene.Status.Unsupported);
		testing.expect_value(t, pane.renderer.indirect.errors, u64(1));
		testing.expect_value(t, pane.target_request, previous_request);
		testing.expect_value(t, pane.texture, before.texture);
		testing.expect_value(t, pane.showcase_stats, old_stats);

		// a busy ring at the same requested size still reaches renderer preparation
		v.cursor.playback, v.cursor.accumulator = .Running, 0.5;
		v.ui.status = .Ok;
		for &frame in pane.renderer.indirect.frames
		{
			frame.fence = rawptr(uintptr(0x911B));
		}
		testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
		testing.expect_value(t, pane.renderer.indirect.phase, rendering.Renderer_Indirect_Phase.Pending);
		testing.expect_value(t, pane.renderer.indirect.pending_frames, u64(1));
		testing.expect_value(t, v.ui.status, scene.Status.Ok);
		testing.expect_value(t, v.cursor.playback, scene.Playback.Running);
		testing.expect_value(t, pane.texture, before.texture);
		testing.expect_value(t, pane.cached, scene.Availability.Available);
		testing.expect_value(t, pane.cached_camera, before.cached_camera);
		testing.expect_value(t, pane.cached_filter, before.cached_filter);
		testing.expect_value(t, pane.showcase_stats, old_stats);
		testing.expect_value(t, viewport_target_bytes(pane), target_bytes);
		testing.expect_value(t, viewport_positional_ready(&v), scene.Availability.Unavailable);

		v.ui.images[0] = {0, 0, 1600, 900};
		pane.camera = pane.cached_camera;
		pane.reader.packet.frame.tick = old_stats.tick;
		testing.expect_value(t, viewport_positional_ready(&v), scene.Availability.Unavailable);
		pane.renderer.indirect.phase = .Ready;
		testing.expect_value(t, viewport_positional_ready(&v), scene.Availability.Available);
		pane.data_dirty = .Available;
		testing.expect_value(t, viewport_positional_ready(&v), scene.Availability.Unavailable);
		pane.data_dirty = .Unavailable;
		pane.camera.yaw += 0.25;
		testing.expect_value(t, viewport_positional_ready(&v), scene.Availability.Unavailable);
		pane.camera = pane.cached_camera;
		v.ui.filter.hidden += {.Statics};
		testing.expect_value(t, viewport_positional_ready(&v), scene.Availability.Unavailable);
		v.ui.filter = pane.cached_filter;
		testing.expect_value(t, viewport_positional_ready(&v), scene.Availability.Available);

		// the dirty packet needs its first style buffer while the target stays at its current size
		v.ui.status = .Ok;
		v.required_bytes, v.available_bytes = 101, 100;
		v.budget = viewer_content_bytes(&v);
		v.cursor.playback, v.cursor.accumulator = .Running, 0.5;
		pane.camera = {distance=20, control=.Free};
		pane.renderer.mode = .Instanced;
		pane.data_dirty = .Available;
		pane.target_request = {1600, 900, .Ok};
		previous_request = pane.target_request;
		testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
		testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
		testing.expect_value(t, v.required_bytes, v.budget+2*4*size_of([16]f32));
		testing.expect_value(t, v.available_bytes, v.budget);
		testing.expect_value(t, len(pane.renderer.batches[0].transforms), 0);
		testing.expect_value(t, pane.target_request, previous_request);
		testing.expect_value(t, pane.texture, before.texture);
		testing.expect_value(t, pane.cached, scene.Availability.Available);
		testing.expect_value(t, pane.cached_camera, before.cached_camera);
		testing.expect_value(t, pane.showcase_stats, old_stats);
		testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
		testing.expect_value(t, v.cursor.accumulator, f64(0));

		// camera-only refusal recovers by returning to the unchanged cached view
		pane.data_dirty = .Unavailable;
		testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
		testing.expect_value(t, pane.prepare_status, scene.Status.Budget_Exceeded);
		pane.camera = pane.cached_camera;
		testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
		testing.expect_value(t, pane.prepare_status, scene.Status.Ok);
		testing.expect_value(t, v.ui.status, scene.Status.Ok);
		testing.expect_value(t, v.required_bytes, u64(0));
		testing.expect_value(t, v.available_bytes, u64(0));
		testing.expect_value(t, v.ui.viewport_status_owner, nil);

		// the cached filter excludes this body, while the requested filter needs storage
		pane.cached_camera, pane.camera = {distance=20, control=.Free}, {distance=20, control=.Free};
		pane.cached_filter = {group=2};
		for report in 0 ..< 3
		{
			v.ui.filter = {};
			testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
			testing.expect_value(t, pane.prepare_status, scene.Status.Budget_Exceeded);
			testing.expect_value(t, v.ui.viewport_status_owner, &pane.prepare_status);
			required, available = v.required_bytes, v.available_bytes;
			if report == 1
			{
				v.ui.status = viewer_budget_failure(&v, required, available);
			}
			else if report == 2
			{
				v.ui.status = viewport_target_budget_failure(&v, &v.panes[1], 1280, 960, required);
			}
			v.ui.filter = pane.cached_filter;
			testing.expect_value(t, viewport_render(&v), scene.Status.Ok);
			testing.expect_value(t, pane.prepare_status, scene.Status.Ok);
			testing.expect_value(t, v.ui.status, scene.Status.Ok if report == 0 else scene.Status.Budget_Exceeded);
			testing.expect_value(t, pane.texture, before.texture);
			testing.expect_value(t, pane.showcase_stats, old_stats);
			if report > 0
			{
				testing.expect_value(t, v.required_bytes, required);
				testing.expect_value(t, v.available_bytes, available);
			}
			if report == 2
			{
				testing.expect_value(t, v.ui.viewport_status_owner, &v.panes[1].target_request.status);
				viewport_target_accept(&v, &v.panes[1], 1280, 960);
				testing.expect_value(t, v.ui.status, scene.Status.Ok);
				testing.expect_value(t, v.ui.viewport_status_owner, nil);
			}
		}
	}
	testing.expect_value(t, viewer_content_bytes(&v), held_bytes);
	testing.expect_value(t, tracking.current_memory_allocated, i64(0));
	testing.expect_value(t, tracking.total_allocation_count, i64(0));
	testing.expect_value(t, len(tracking.bad_free_array), 0);
}
