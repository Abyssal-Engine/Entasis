#+test
package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:math"
import "core:mem"
import "core:testing"
import rl "vendor:raylib"
import slice_lab "entasis_examples:showcases/destruction_slice"
import memory "entasis:memory"
import physics "entasis:physics"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
slice_demo_test_pending_draw :: proc(t: ^testing.T)
{
	for size in ([2]i32{8, 16})
	{
		f: Slice_Crossing_Test_Fixture;
		defer slice_crossing_test_destroy(&f);
		if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice), scene.Status.Ok)
		{
			return;
		}
		slice_demo_test_cached_pane(&f);
		pane: ^Pane = &f.viewer.panes[0];
		pane.camera = {target={0, 5, 0}, distance=20, yaw=-f32(math.PI/2), control=.Free};
		pane.cached_camera = pane.camera;
		f.viewer.ui.image_count = 1;
		f.viewer.ui.images[0] = {width=8, height=8};
		f.viewer.cursor.playback, f.viewer.cursor.accumulator = .Paused, 0;
		packet: ^scene.Scene_Packet = &f.session.observation.packet;
		// reserve the real packet's CPU headers without uploading its geometry
		plan: rendering.Renderer_Resource_Plan;
		empty: rendering.Renderer;
		defer rendering.renderer_resources_discard(&plan, &empty);
		pane.renderer = {presentation=.Slice};
		if !testing.expect_value(t, rendering.renderer_resources_plan(&plan, &pane.renderer, packet, f.viewer.budget, 0), scene.Status.Ok)
		{
			return;
		}
		rendering.renderer_resources_commit(&plan, &pane.renderer, packet);
		if !testing.expect_value(t, select_frame(&f.viewer, 1), scene.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, f.owner.tick, 1);
		testing.expect_value(t, f.session.tick, 1);
		testing.expect_value(t, f.viewer.cursor.index, 1);
		testing.expect_value(t, pane.displayed_index, 0);

		// retain a real completed crossing without submitting it to the native queue
		start: rl.Vector2 = slice_crossing_test_pixel(&f, {-1.5, 5, 0});
		end: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5, 5, 0});
		f.viewer.slice.camera, f.viewer.slice.bounds, f.viewer.slice.end = f.camera, f.bounds, start;
		if !testing.expect_value(t, slice_crossings_begin(&f.viewer), scene.Status.Ok) ||
			!testing.expect_value(t, slice_crossings_motion(&f.viewer, start, end), scene.Status.Ok) ||
			!testing.expect_value(t, f.viewer.slice.stroke.pending_count, 1)
		{
			return;
		}
		slice_crossings_finish(&f.viewer.slice);
		gesture: Slice_Gesture = f.viewer.slice;
		request: slice_lab.Slice_Request = f.owner.request;
		f.viewer.ui.images[0] = {width=f32(size), height=f32(size)};
		replacement_bytes: u64 = 8*u64(size)*u64(size) if size != 8 else 0;
		f.viewer.budget = viewer_content_bytes(&f.viewer)+replacement_bytes;
		texture: rl.RenderTexture = pane.texture;
		if !testing.expect_value(t, viewport_render(&f.viewer), scene.Status.Ok) ||
			!testing.expect_value(t, pane.prepare_status, scene.Status.Budget_Exceeded)
		{
			return;
		}
		required, available: u64 = f.viewer.required_bytes, f.viewer.available_bytes;
		testing.expect(t, required > available);
		testing.expect_value(t, f.viewer.ui.viewport_status_owner,
			&pane.prepare_status if size == 8 else &pane.target_request.status);
		testing.expect_value(t, select_frame(&f.viewer, 2), scene.Status.Budget_Exceeded);
		testing.expect_value(t, transport_play_pause(&f.viewer), scene.Status.Budget_Exceeded);
		f.viewer.cursor.playback = .Running;
		testing.expect_value(t, transport_advance(&f.viewer, f64(f.session.timestep), f.viewer.ui.status), scene.Status.Budget_Exceeded);
		slice_demo_cut(&f.viewer);
		testing.expect_value(t, slice_crossings_flush(&f.viewer), scene.Status.Budget_Exceeded);
		testing.expect_value(t, mem.compare_ptrs(&f.viewer.slice, &gesture, size_of(Slice_Gesture)), 0);
		testing.expect_value(t, f.owner.request, request);
		testing.expect_value(t, f.owner.pending_count, 0);
		testing.expect_value(t, f.owner.cut_count, 0);
		testing.expect_value(t, f.owner.tick, 1);
		testing.expect_value(t, f.session.tick, 1);
		testing.expect(t, f.session.state != .Failed);
		testing.expect_value(t, f.viewer.cursor.index, 1);
		testing.expect_value(t, pane.displayed_index, 0);
		testing.expect_value(t, pane.texture, texture);
		testing.expect_value(t, pane.cached, scene.Availability.Available);
		testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Paused);
		testing.expect_value(t, f.viewer.required_bytes, required);
		testing.expect_value(t, f.viewer.available_bytes, available);
		testing.expect_value(t, f.viewer.ui.viewport_status_owner,
			&pane.prepare_status if size == 8 else &pane.target_request.status);
		// the Reset control still attempts candidate admission while the rejected draw is pending
		testing.expect_value(t, transport_reset(&f.viewer), scene.Status.Budget_Exceeded);
		testing.expect_value(t, f.viewer.live, &f.session);
		testing.expect_value(t, f.viewer.admitting_live, nil);
		testing.expect_value(t, f.viewer.ui.viewport_status_owner, nil);
		testing.expect_value(t, pane.prepare_status, scene.Status.Budget_Exceeded);
	}
}

@(test)
slice_demo_test_mesh_budget :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Mesh), scene.Status.Ok) ||
		!testing.expect_value(t, slice_crossing_test_isolate(&f, 6), physics.Status.Ok)
	{
		return;
	}
	first: [3]physics.Vector3 = {{-1.5, 0, 20}, {0, 0.3, 20}, {1.5, 0, 20}};
	if !testing.expect_value(t, slice_lab.case_request_path(f.owner, 6, {0, 0, -20}, first[:]), physics.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok) ||
		!testing.expect_value(t, f.owner.cut_count, 1)
	{
		return;
	}
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, f.owner.latest_cut_children[0]);
	sibling: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, f.owner.latest_cut_children[1]);
	if !testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Mesh) ||
		!testing.expect_value(t, physics.body_set_pose(&f.owner.world, node.body, {position={0, 2, 0}, orientation={w=1}}), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_pose(&f.owner.world, sibling.body, {position={120, 2, 0}, orientation={w=1}}), physics.Status.Ok)
	{
		return;
	}
	// borrow warmed backing and the free slots so this real Mesh requires a new pool block
	faces: int = 12*(len(node.proxy.exterior)/3+len(node.proxy.interior)/3);
	power: int;
	status: memory.Memory_Status;
	power, status = memory.buffer_pool_power_for_count(slice_lab.Case_Proxy_Face, faces);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return;
	}
	pool: ^memory.Buffer_Pool = &f.owner.storage_pool;
	available: int;
	available, status = memory.buffer_pool_available_slot_count(pool, power);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return;
	}
	backing: memory.Buffer(slice_lab.Case_Proxy_Face) = f.owner.path.proxy_faces;
	f.owner.path.proxy_faces = {};
	defer
	{
		if f.owner.path.proxy_faces.memory != nil
		{
			memory.buffer_pool_return(pool, &f.owner.path.proxy_faces);
		}
		f.owner.path.proxy_faces = backing;
	}
	held: []memory.Buffer(slice_lab.Case_Proxy_Face) = make([]memory.Buffer(slice_lab.Case_Proxy_Face), available);
	defer delete(held);
	defer for &buffer in held
	{
		if buffer.memory != nil
		{
			memory.buffer_pool_return(pool, &buffer);
		}
	}
	for &buffer in held
	{
		buffer, status = memory.buffer_pool_take(pool, slice_lab.Case_Proxy_Face, faces);
		if !testing.expect_value(t, status, memory.Memory_Status.Ok)
		{
			return;
		}
	}
	cursor: scene.Cursor = {playback=.Paused, accumulator=0.004};
	f.viewer.cursor = cursor;
	f.viewer.budget = viewer_content_bytes(&f.viewer);
	request: slice_lab.Slice_Request = f.owner.request;
	scratch: u64 = slice_lab.case_path_admitted_bytes(f.owner);
	pending, head, target: int = f.owner.pending_count, f.owner.pending_head, f.owner.pending_node;
	slice_demo_cut(&f.viewer);
	testing.expect_value(t, f.viewer.slice.result, scene.Status.Budget_Exceeded);
	testing.expect_value(t, f.viewer.slice.submission, Slice_Submission.Resolved);
	testing.expect_value(t, f.viewer.slice.demo_ordinal, 0);
	testing.expect_value(t, f.viewer.cursor, cursor);
	testing.expect_value(t, f.owner.pending_count, pending);
	testing.expect_value(t, f.owner.pending_head, head);
	testing.expect_value(t, f.owner.pending_node, target);
	testing.expect_value(t, f.owner.request, request);
	testing.expect_value(t, node.pending_next, -1);
	testing.expect_value(t, f.owner.path.proxy_faces.memory, nil);
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(f.owner), scratch);
	testing.expect_value(t, slice_lab.case_path_limit(f.owner), u64(0));

	// prospective backing fits, but its allocator refuses the actual take
	f.viewer.budget += 4<<20;
	{
		allocator: mem.Allocator = pool.allocator;
		defer pool.allocator = allocator;
		pool.allocator = mem.nil_allocator();
		slice_demo_cut(&f.viewer);
	}
	testing.expect_value(t, f.viewer.slice.result, scene.Status.Out_Of_Memory);
	testing.expect_value(t, f.viewer.slice.submission, Slice_Submission.Resolved);
	testing.expect_value(t, f.viewer.cursor, cursor);
	testing.expect_value(t, f.viewer.slice.demo_ordinal, 0);
	testing.expect_value(t, f.owner.pending_count, pending);
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(f.owner), scratch);

	// the exact-fit budget still permits a valid miss once the intersecting piece moves away
	f.viewer.budget = viewer_content_bytes(&f.viewer);
	if !testing.expect_value(t, physics.body_set_pose(&f.owner.world, node.body,
		{position={130, 2, 0}, orientation={w=1}}), physics.Status.Ok)
	{
		return;
	}
	slice_demo_cut(&f.viewer);
	testing.expect_value(t, f.viewer.slice.result, scene.Status.End);
	testing.expect_value(t, f.viewer.slice.demo_ordinal, 1);
	testing.expect_value(t, f.viewer.cursor, cursor);

	// run the same admitted allocation through the scripted intake due at tick 30
	for f.session.tick < 29
	{
		if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
	}
	if !testing.expect_value(t, physics.body_set_pose(&f.owner.world, node.body,
		{position={0, 2, 0}, orientation={w=1}}), physics.Status.Ok)
	{
		return;
	}
	f.session.recipe.input = .Scripted;
	slice_demo_test_cached_pane(&f);
	retained: Pane = f.viewer.panes[0];
	f.viewer.budget = viewer_content_bytes(&f.viewer)+(4<<20);
	scratch = slice_lab.case_path_admitted_bytes(f.owner);
	body: physics.Body_Handle = node.body;
	{
		allocator: mem.Allocator = pool.allocator;
		defer pool.allocator = allocator;
		pool.allocator = mem.nil_allocator();
		denial: slice_lab.Case_Admission;
		request = f.owner.request;
		pending, head, target = f.owner.pending_count, f.owner.pending_head, f.owner.pending_node;
		testing.expect_value(t, slice_lab.case_scripted_step(f.owner, admission=&denial), physics.Status.Capacity_Missing);
		testing.expect_value(t, denial.outcome, slice_lab.Case_Admission_Outcome.Out_Of_Memory);
		testing.expect_value(t, f.owner.tick, 29);
		testing.expect_value(t, f.owner.scripted_ordinal, 0);
		testing.expect_value(t, f.owner.pending_count, pending);
		testing.expect_value(t, f.owner.pending_head, head);
		testing.expect_value(t, f.owner.pending_node, target);
		testing.expect_value(t, f.owner.request, request);
		testing.expect_value(t, f.owner.cut_count, 1);
		testing.expect_value(t, node.body, body);
		testing.expect_value(t, node.state, slice_lab.Node_State.Live);
		testing.expect_value(t, slice_lab.case_path_admitted_bytes(f.owner), scratch);
		testing.expect_value(t, select_frame(&f.viewer, 30), scene.Status.Out_Of_Memory);
	}
	testing.expect_value(t, f.owner.scripted_ordinal, 0);
	testing.expect_value(t, f.owner.tick, 29);
	testing.expect_value(t, f.session.tick, 29);
	testing.expect_value(t, f.session.state, scenarios.Session_State.Failed);
	testing.expect_value(t, f.owner.cut_count, 1);
	testing.expect_value(t, f.owner.pending_head, f.owner.pending_count);
	testing.expect_value(t, node.body, body);
	testing.expect_value(t, node.state, slice_lab.Node_State.Live);
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(f.owner), scratch);
	testing.expect_value(t, f.viewer.cursor.index, 29);
	testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Paused);
	testing.expect_value(t, mem.compare_ptrs(&f.viewer.panes[0], &retained, size_of(Pane)), 0);
	// the legacy unbounded call without diagnostics still consumes an exhausted attempt
	{
		allocator: mem.Allocator = pool.allocator;
		defer pool.allocator = allocator;
		pool.allocator = mem.nil_allocator();
		testing.expect_value(t, slice_lab.case_scripted_step(f.owner), physics.Status.Ok);
	}
	testing.expect_value(t, f.owner.tick, 30);
	testing.expect_value(t, f.owner.scripted_ordinal, 1);
	testing.expect_value(t, f.owner.cut_count, 1);
	testing.expect_value(t, f.owner.pending_count, pending);
	testing.expect_value(t, f.owner.pending_head, head);
	testing.expect_value(t, node.body, body);
	testing.expect_value(t, node.state, slice_lab.Node_State.Live);
}

slice_demo_test_cached_pane :: proc(f: ^Slice_Crossing_Test_Fixture)
{
	f.viewer.count = 1;
	f.viewer.cursor.count = scenarios.session_frame_count(&f.session);
	f.viewer.cursor.index = f.session.tick;
	f.viewer.panes[0] = {cached=.Available, policy=showcase_policy(.Slice),
		texture={id=53, texture={id=54, width=8, height=8}, depth={id=55, width=8, height=8}},
		renderer={presentation=.Slice, bytes=16<<10, shader={id=42},
			geometry_count=len(f.session.observation.packet.geometries), entity_count=len(f.session.observation.packet.entities)}};
}

@(test)
slice_demo_test_late_record_budget :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice), scene.Status.Ok)
	{
		return;
	}
	records: int;
	record_status: physics.Status;
	records, record_status = slice_lab.case_record_block_requirement(f.owner);
	if !testing.expect_value(t, record_status, physics.Status.Ok) || !testing.expect(t, records > 0)
	{
		return;
	}
	power: int;
	power_status: memory.Memory_Status;
	power, power_status = memory.buffer_pool_power_for_count(slice_lab.Cut_Record, records);
	if !testing.expect_value(t, power_status, memory.Memory_Status.Ok)
	{
		return;
	}
	free: int;
	available_status: memory.Memory_Status;
	free, available_status = memory.buffer_pool_available_slot_count(&f.owner.storage_pool, power);
	if !testing.expect_value(t, available_status, memory.Memory_Status.Ok) || !testing.expect_value(t, free, 0)
	{
		return;
	}
	record_bytes: u64 = u64(f.owner.storage_pool.pools[power].block_size);
	slice_demo_test_cached_pane(&f);
	slice_demo_cut(&f.viewer);
	if !testing.expect_value(t, f.viewer.slice.result, scene.Status.Ok) ||
		!testing.expect(t, f.owner.pending_count > 1)
	{
		return;
	}
	retained: Pane = f.viewer.panes[0];
	parent: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, f.owner.pending_node);
	body: physics.Body_Handle = parent.body;
	pool_bytes: u64 = slice_lab.case_path_admitted_bytes(f.owner);
	ceiling: u64 = slice_lab.case_path_limit(f.owner);
	f.viewer.budget = viewer_content_bytes(&f.viewer)+record_bytes-1;
	testing.expect_value(t, select_frame(&f.viewer, 1), scene.Status.Budget_Exceeded);
	testing.expect_value(t, f.viewer.required_bytes, record_bytes);
	testing.expect_value(t, f.viewer.available_bytes, record_bytes-1);
	testing.expect_value(t, f.session.state, scenarios.Session_State.Failed);
	testing.expect_value(t, f.session.tick, 0);
	testing.expect_value(t, f.owner.pending_head, 0);
	testing.expect_value(t, f.owner.cut_count, 0);
	testing.expect_value(t, parent.body, body);
	testing.expect_value(t, parent.state, slice_lab.Node_State.Live);
	testing.expect_value(t, slice_lab.case_path_limit(f.owner), ceiling);
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(f.owner), pool_bytes);
	testing.expect_value(t, f.viewer.cursor.index, 0);
	testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Paused);
	testing.expect_value(t, f.viewer.cursor.accumulator, f64(0));
	testing.expect_value(t, mem.compare_ptrs(&f.viewer.panes[0], &retained, size_of(Pane)), 0);
}

@(test)
slice_demo_test_publication_budget :: proc(t: ^testing.T)
{
	native_growth: [2]u64;
	observation_slack, reset_minimum: u64;
	for phase in 0 ..< 4
	{
		f: Slice_Crossing_Test_Fixture;
		defer slice_crossing_test_destroy(&f);
		if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice), scene.Status.Ok)
		{
			return;
		}
		slice_demo_test_cached_pane(&f);
		slice_demo_cut(&f.viewer);
		if !testing.expect_value(t, f.viewer.slice.result, scene.Status.Ok) ||
			!testing.expect(t, f.owner.pending_count > 1)
		{
			return;
		}
		if phase == 0
		{
			obs_before: u64 = observation.observation_bytes(&f.session.observation);
			reset_minimum = scenarios.session_bytes(&f.session)-obs_before+size_of(observation.Observation);
			for &growth, step in native_growth
			{
				before: u64 = slice_lab.case_storage_bytes(f.owner);
				if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
				{
					return;
				}
				growth = slice_lab.case_storage_bytes(f.owner)-before;
				if step == 0
				{
					observation_slack = max(observation.observation_bytes(&f.session.observation),
						f.session.observation.required_bytes)-obs_before;
				}
			}
			continue;
		}
		if phase == 2
		{
			// the second target gets the new allowance after the first publication
			if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
			{
				return;
			}
			slice_demo_test_cached_pane(&f);
		}
		if phase == 3
		{
			// no uploaded mesh tables are needed to reach the renderer byte check
			f.viewer.panes[0].renderer.geometry_count = 0;
			f.viewer.panes[0].renderer.entity_count = 0;
		}
		retained: Pane = f.viewer.panes[0];
		before: u64 = slice_lab.case_storage_bytes(f.owner);
		observed_before: u64 = observation.observation_bytes(&f.session.observation);
		displayed: int = f.viewer.cursor.index;
		ceiling: u64 = slice_lab.case_path_limit(f.owner);
		f.viewer.budget = viewer_content_bytes(&f.viewer)+native_growth[displayed];
		if phase == 3
		{
			f.viewer.budget += observation_slack;
		}
		if !testing.expect_value(t, select_frame(&f.viewer, displayed+1), scene.Status.Budget_Exceeded)
		{
			return;
		}
		testing.expect_value(t, f.owner.cut_count, displayed+1);
		testing.expect_value(t, f.owner.tick, displayed+1);
		testing.expect_value(t, slice_lab.case_storage_bytes(f.owner), before+native_growth[displayed]);
		testing.expect_value(t, slice_lab.case_path_limit(f.owner), ceiling);
		testing.expect_value(t, f.session.state, scenarios.Session_State.Failed);
		testing.expect_value(t, f.viewer.cursor.index, displayed);
		testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Paused);
		testing.expect_value(t, f.viewer.cursor.accumulator, f64(0));
		testing.expect(t, viewer_content_bytes(&f.viewer) <= f.viewer.budget);
		if phase != 3
		{
			testing.expect_value(t, f.session.tick, displayed);
			testing.expect_value(t, f.session.observation.budget, observed_before);
			testing.expect_value(t, f.viewer.required_bytes, f.session.observation.required_bytes);
			testing.expect_value(t, f.viewer.available_bytes, f.session.observation.budget);
		}
		else
		{
			testing.expect_value(t, f.session.tick, displayed+1);
			testing.expect_value(t, f.viewer.required_bytes, f.viewer.panes[0].renderer.required_bytes);
			retained.renderer.required_bytes = f.viewer.panes[0].renderer.required_bytes;
			required, available: u64 = f.viewer.required_bytes, f.viewer.available_bytes;
			f.viewer.ui.status = .Budget_Exceeded;
			f.viewer.ui.status = transport_play_pause(&f.viewer);
			testing.expect_value(t, f.viewer.ui.status, scene.Status.Budget_Exceeded);
			testing.expect_value(t, select_frame(&f.viewer, displayed+1), scene.Status.Budget_Exceeded);
			testing.expect_value(t, transport_advance(&f.viewer, f64(f.session.timestep), .Budget_Exceeded), scene.Status.Budget_Exceeded);
			testing.expect_value(t, transport_advance(&f.viewer, f64(f.session.timestep), .Ok), scene.Status.Ok);
			testing.expect_value(t, f.viewer.required_bytes, required);
			testing.expect_value(t, f.viewer.available_bytes, available);
			testing.expect_value(t, f.viewer.cursor.index, displayed);
			testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Paused);
			testing.expect_value(t, f.viewer.cursor.accumulator, f64(0));

			// the retained Case must be affordable before the reset can construct its observation
			cursor: scene.Cursor = f.viewer.cursor;
			f.viewer.budget = viewer_content_bytes(&f.viewer)+reset_minimum-1;
			testing.expect_value(t, transport_reset(&f.viewer), scene.Status.Budget_Exceeded);
			testing.expect_value(t, f.viewer.required_bytes, reset_minimum);
			testing.expect_value(t, f.viewer.available_bytes, reset_minimum-1);
			testing.expect_value(t, f.viewer.admitting_live, nil);
			testing.expect_value(t, f.viewer.live, &f.session);
			testing.expect_value(t, f.viewer.cursor, cursor);
			testing.expect_value(t, f.session.state, scenarios.Session_State.Failed);
		}
		testing.expect_value(t, mem.compare_ptrs(&f.viewer.panes[0], &retained, size_of(Pane)), 0);
	}
}

@(test)
slice_demo_test_scripted_budget :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice), scene.Status.Ok)
	{
		return;
	}
	f.session.recipe.input = .Scripted;
	slice_demo_test_cached_pane(&f);
	if !testing.expect_value(t, select_frame(&f.viewer, 29), scene.Status.Ok)
	{
		return;
	}
	retained: Pane = f.viewer.panes[0];
	bytes: u64 = viewer_content_bytes(&f.viewer);
	f.viewer.budget = bytes;
	testing.expect_value(t, select_frame(&f.viewer, 30), scene.Status.Budget_Exceeded);
	testing.expect_value(t, f.owner.scripted_ordinal, 0);
	testing.expect_value(t, f.owner.pending_count, 0);
	testing.expect_value(t, f.owner.cut_count, 0);
	testing.expect_value(t, f.owner.tick, 29);
	testing.expect_value(t, f.session.tick, 29);
	testing.expect_value(t, f.viewer.cursor.index, 29);
	testing.expect_value(t, viewer_content_bytes(&f.viewer), bytes);
	testing.expect_value(t, mem.compare_ptrs(&f.viewer.panes[0], &retained, size_of(Pane)), 0);
}

@(test)
slice_demo_test_idle_collision_budget :: proc(t: ^testing.T)
{
	for fit in ([2]int{0, 1})
	{
		f: Slice_Crossing_Test_Fixture;
		defer slice_crossing_test_destroy(&f);
		if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Mesh), scene.Status.Ok)
		{
			return;
		}
		rays: [3]physics.Vector3 = {{-1.5, 0, 20}, {0, 0.25, 20}, {1.5, 0, 20}};
		if !testing.expect_value(t, slice_lab.case_request_path(f.owner, 4, {0, 0, -20}, rays[:]), physics.Status.Ok) ||
			!testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok) ||
			!testing.expect_value(t, f.owner.cut_count, 1) ||
			!testing.expect_value(t, f.owner.pending_head, f.owner.pending_count)
		{
			return;
		}
		power, power_status := memory.buffer_pool_power_for_count(slice_lab.Slice_Collision_Body, f.owner.body_count);
		if !testing.expect_value(t, power_status, memory.Memory_Status.Ok)
		{
			return;
		}
		free, slot_status := memory.buffer_pool_available_slot_count(&f.owner.storage_pool, power);
		if !testing.expect_value(t, slot_status, memory.Memory_Status.Ok) ||
			!testing.expect_value(t, free, 0)
		{
			return;
		}
		block: u64 = u64(f.owner.storage_pool.pools[power].block_size);
		slice_demo_test_cached_pane(&f);
		retained: Pane = f.viewer.panes[0];
		bytes: u64 = viewer_content_bytes(&f.viewer);
		pool_bytes: u64 = slice_lab.case_path_admitted_bytes(f.owner);
		f.viewer.budget = bytes+block-1+u64(fit);
		expected: scene.Status = .Budget_Exceeded if fit == 0 else .Ok;
		testing.expect_value(t, select_frame(&f.viewer, 2), expected);
		testing.expect_value(t, f.owner.tick, 1+fit);
		testing.expect_value(t, f.session.tick, 1+fit);
		testing.expect_value(t, f.viewer.cursor.index, 1+fit);
		testing.expect_value(t, slice_lab.case_path_admitted_bytes(f.owner), pool_bytes+block*u64(fit));
		testing.expect_value(t, viewer_content_bytes(&f.viewer), bytes+block*u64(fit));
		testing.expect_value(t, len(f.session.observation.packet.geometries), retained.renderer.geometry_count);
		testing.expect_value(t, len(f.session.observation.packet.entities), retained.renderer.entity_count);
		if fit == 0
		{
			testing.expect_value(t, f.owner.operation, "mesh collision capacity");
			testing.expect_value(t, f.viewer.required_bytes, block);
			testing.expect_value(t, f.viewer.available_bytes, block-1);
			testing.expect_value(t, mem.compare_ptrs(&f.viewer.panes[0], &retained, size_of(Pane)), 0);
		}
		else
		{
			// unchanged topology still owes the retained renderer at final publication
			retained = f.viewer.panes[0];
			f.viewer.budget -= 1;
			testing.expect_value(t, viewer_live_publish(&f.viewer, .Ok), scene.Status.Budget_Exceeded);
			testing.expect_value(t, f.viewer.required_bytes, bytes+block);
			testing.expect_value(t, f.viewer.available_bytes, f.viewer.budget);
			testing.expect_value(t, f.session.state, scenarios.Session_State.Failed);
			testing.expect_value(t, f.viewer.cursor.index, 2);
			testing.expect_value(t, mem.compare_ptrs(&f.viewer.panes[0], &retained, size_of(Pane)), 0);
		}
	}
}
