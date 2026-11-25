#+test
package physics_viewer

import showcase_art "entasis_tools:physics/presentation"
import "core:math"
import "core:testing"
import rl "vendor:raylib"
import slice_lab "entasis_examples:showcases/destruction_slice"
import memory "entasis:memory"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
slice_demo_cut_respects_busy_state_and_budget :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice), scene.Status.Ok)
	{
		return;
	}
	cursor: scene.Cursor = {count=scenarios.session_frame_count(&f.session), playback=.Paused, accumulator=0.004};
	f.viewer.cursor = cursor;
	total: u64 = viewer_content_bytes(&f.viewer);
	scratch: u64 = slice_lab.case_path_admitted_bytes(f.owner);
	f.viewer.budget = total-1;
	f.session.state = .Failed;
	slice_demo_cut(&f.viewer);
	testing.expect_value(t, f.viewer.slice.result, scene.Status.Invalid_Data);
	f.session.state = .Paused;
	slice_demo_cut(&f.viewer);
	testing.expect_value(t, f.viewer.slice.result, scene.Status.Budget_Exceeded);
	testing.expect_value(t, f.viewer.slice.submission, Slice_Submission.Resolved);
	testing.expect_value(t, f.viewer.required_bytes, total);
	testing.expect_value(t, f.viewer.available_bytes, total-1);
	testing.expect_value(t, f.viewer.cursor, cursor);
	testing.expect_value(t, f.viewer.slice.demo_ordinal, 0);
	testing.expect_value(t, f.owner.pending_count, 0);
	testing.expect_value(t, slice_lab.case_path_limit(f.owner), u64(0));
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(f.owner), scratch);

	records, record_status := slice_lab.case_record_block_requirement(f.owner);
	if !testing.expect_value(t, record_status, physics.Status.Ok) || !testing.expect(t, records > 0)
	{
		return;
	}
	power, power_status := memory.buffer_pool_power_for_count(slice_lab.Cut_Record, records);
	if !testing.expect_value(t, power_status, memory.Memory_Status.Ok)
	{
		return;
	}
	free, available_status := memory.buffer_pool_available_slot_count(&f.owner.storage_pool, power);
	if !testing.expect_value(t, available_status, memory.Memory_Status.Ok) || !testing.expect_value(t, free, 0)
	{
		return;
	}
	allowance: u64 = u64(f.owner.storage_pool.pools[power].block_size);
	for extra in ([2]u64{0, allowance-1})
	{
		f.viewer.budget = total+extra;
		slice_demo_cut(&f.viewer);
		testing.expect_value(t, f.viewer.slice.result, scene.Status.Budget_Exceeded);
		testing.expect_value(t, f.viewer.slice.submission, Slice_Submission.Resolved);
		testing.expect_value(t, f.viewer.cursor, cursor);
		testing.expect_value(t, f.viewer.slice.demo_ordinal, 0);
		testing.expect_value(t, f.owner.pending_count, 0);
		testing.expect_value(t, f.owner.path.scratch_byte_limit, u64(0));
		testing.expect_value(t, slice_lab.case_path_admitted_bytes(f.owner), scratch);
	}
	f.viewer.budget = total+(4<<20);
	slice_demo_cut(&f.viewer);
	if !testing.expect_value(t, f.viewer.slice.result, scene.Status.Ok) ||
		!testing.expect(t, f.owner.pending_count > 1)
	{
		return;
	}
	ceiling: u64 = scratch+(f.viewer.budget-total);
	pending: int = f.owner.pending_count;
	node: int = f.owner.pending_node;
	testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Running);
	testing.expect_value(t, f.viewer.slice.demo_ordinal, 1);
	testing.expect_value(t, slice_lab.case_path_limit(f.owner), ceiling);
	f.viewer.cursor = cursor;
	slice_demo_cut(&f.viewer);
	testing.expect_value(t, f.viewer.slice.result, scene.Status.Budget_Exceeded);
	testing.expect_value(t, f.viewer.slice.submission, Slice_Submission.Waiting_For_Case);
	testing.expect_value(t, f.viewer.cursor, cursor);
	testing.expect_value(t, f.viewer.slice.demo_ordinal, 1);
	testing.expect_value(t, f.owner.pending_count, pending);
	testing.expect_value(t, f.owner.pending_head, 0);
	testing.expect_value(t, f.owner.pending_node, node);
	testing.expect_value(t, slice_lab.case_path_limit(f.owner), ceiling);
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(f.owner), scratch);

	for step in 1 ..= pending
	{
		if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, f.owner.pending_head, step);
		expected: u64 = ceiling if step < pending else 0;
		testing.expect_value(t, slice_lab.case_path_limit(f.owner), expected);
		testing.expect(t, slice_lab.case_path_admitted_bytes(f.owner) <= ceiling);
	}
	testing.expect_value(t, f.owner.cut_count, pending);
}

@(test)
slice_swipe_cuts_while_held_and_retains_busy_release_tail :: proc(t: ^testing.T)
{
	slice_crossing_row_case(t, .Destruction_Slice);
}

@(test)
slice_sphere_swipes_cut_while_held_and_retain_busy_tail :: proc(t: ^testing.T)
{
	slice_crossing_row_case(t, .Destruction_Slice_Fruits_Mesh);
}

@(test)
slice_drag_projects_finite_camera_aligned_planes :: proc(t: ^testing.T)
{
	cameras: [4]rl.Camera3D = {
		{position={0, 5, -20}, target={0, 5, 0}, up={0, 1, 0}, fovy=45},
		{position={18, 9, -15}, target={0, 5, 0}, up={0, 1, 0}, fovy=45},
		{position={-12, 15, 8}, target={0, 5, 0}, up={0, 1, 0}, fovy=45},
		{position={-8, 14, 16}, target={2, 4, 0}, up={0.2, 1, 0.15}, fovy=60},
	};
	viewports: [4]rl.Rectangle = {
		{0, 0, 640, 480}, {120, 80, 1000, 700}, {73, 41, 1440, 540}, {20, 30, 480, 800},
	};
	strokes: [4][2]rl.Vector2 = {
		{{0.18, 0.31}, {0.82, 0.31}}, {{0.67, 0.13}, {0.67, 0.85}},
		{{0.17, 0.20}, {0.86, 0.74}}, {{0.27, 0.88}, {0.68, 0.16}},
	};
	depths: [4]f32 = {0.6, 3, 20, 70};
	fractions: [7]f32 = {-0.2, 0, 0.2, 0.5, 0.8, 1, 1.2};
	different_rays: int;
	for camera in cameras
	{
		forward: rl.Vector3 = rl.Vector3Normalize(camera.target-camera.position);
		right: rl.Vector3 = rl.Vector3Normalize(rl.Vector3CrossProduct(forward, camera.up));
		up: rl.Vector3 = rl.Vector3CrossProduct(right, forward);
		height: f32 = math.tan(camera.fovy*f32(math.PI/360));
		for bounds in viewports
		{
			projection: slice_lab.Slice_Crossing_Projection = slice_crossing_projection(camera, bounds);
			testing.expect_value(t, projection.forward, [3]f64{f64(forward.x), f64(forward.y), f64(forward.z)});
			testing.expect_value(t, projection.right, [3]f64{f64(right.x), f64(right.y), f64(right.z)});
			testing.expect_value(t, projection.up, [3]f64{f64(up.x), f64(up.y), f64(up.z)});
			testing.expect_value(t, projection.half_height, height);
			for stroke in strokes
			{
				start: rl.Vector2 = {bounds.x+stroke[0].x*bounds.width, bounds.y+stroke[0].y*bounds.height};
				end: rl.Vector2 = {bounds.x+stroke[1].x*bounds.width, bounds.y+stroke[1].y*bounds.height};
				for fraction in fractions
				{
					pixel: rl.Vector2 = start+(end-start)*fraction;
					reversed: rl.Vector2 = end+(start-end)*(1-fraction);
					ray: physics.Vector3 = slice_lab.slice_stroke_ray(&projection, pixel);
					reverse: physics.Vector3 = slice_lab.slice_stroke_ray(&projection, reversed);
					direction: rl.Vector3 = {ray.x, ray.y, ray.z};
					local: rl.Vector2 = pixel-rl.Vector2{bounds.x, bounds.y};
					previous: rl.Vector3 = rl.Vector3Normalize(forward+
						right*((2*local.x/bounds.width-1)*height*bounds.width/bounds.height)+
						up*((1-2*local.y/bounds.height)*height));
					if direction != previous
					{
						different_rays += 1;
					}
					testing.expect(t, abs(rl.Vector3Length(direction)-1) < 1e-6);
					testing.expect(t, rl.Vector3Distance(direction, {reverse.x, reverse.y, reverse.z}) < 1e-6);
					for depth in depths
					{
						distance: f32 = depth/rl.Vector3DotProduct(forward, direction);
						point: rl.Vector3 = camera.position+direction*distance;
						projected: rl.Vector2 = rl.GetWorldToScreenEx(point, camera, i32(bounds.width), i32(bounds.height));
						testing.expect(t, rl.Vector2Distance(projected, pixel-rl.Vector2{bounds.x, bounds.y}) < 0.01);
					}
				}
			}
		}
	}
	testing.expect_value(t, different_rays, 0);
	degenerate: slice_lab.Slice_Crossing_Projection = slice_crossing_projection({up={0, 1, 0}, fovy=45}, viewports[0]);
	testing.expect_value(t, slice_lab.slice_stroke_ray(&degenerate, {100, 100}), physics.Vector3{});
}

@(test)
slice_automation_bounds_preserve_native_extent_and_transport :: proc(t: ^testing.T)
{
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	for scenario in ([2]scenarios.Scenario{.Destruction_Slice_Fruits_Mesh, .Destruction_Slice_Fruits_Convex_Compound})
	{
		testing.expect_value(t, scene_presentation(catalog[scenario].id), showcase_art.Showcase.Slice);
		selected: scenarios.Recipe;
		status: scene.Status;
		selected, status = viewer_example_recipe(scenario);
		testing.expect_value(t, status, scene.Status.Ok);
		testing.expect_value(t, selected.input, scene.Input_Mode.Live);
		testing.expect_value(t, selected.frames, 0);
		selected = showcase_recipe_input(selected, .Scripted);
		testing.expect_value(t, selected.frames, 540);
		selected = showcase_recipe_input(selected, .Live);
		testing.expect_value(t, selected.frames, 0);
	}

	recipe: scenarios.Recipe = {scenario=.Destruction_Slice, input=.Live};
	automated: scenarios.Recipe = showcase_recipe_input(recipe, .Scripted);
	testing.expect_value(t, automated.input, scene.Input_Mode.Scripted);
	testing.expect_value(t, automated.frames, 540);
	testing.expect_value(t, showcase_policy(.Standard).scripted_frames, 0);
	testing.expect_value(t, showcase_policy(.Citadel).scripted_frames, 0);
	session: scenarios.Session = {recipe=automated, extent=0, tick=539,
		state=.Paused, phase=.Active, timestep=1.0/60};
	frames: [5]int = {0, 1, 3, 540, 40000};
	counts: [5]int = {max(int), 1, 3, 540, 40000};
	for frame_count, index in frames
	{
		session.recipe.frames = frame_count;
		testing.expect_value(t, scenarios.session_frame_count(&session), counts[index]);
		testing.expect_value(t, session.extent, 0);
	}
	session.recipe = automated;
	// the visible prefix has ended. transport must not call the absent native
	// owner or turn this display limit into full native completion
	viewer: Viewer = {mode=.Live, count=1, live=&session,
		cursor={index=539, count=540, speed=3, playback=.Running}};
	testing.expect_value(t, transport_advance(&viewer, f64(session.timestep), .Ok), scene.Status.Ok);
	testing.expect_value(t, viewer.cursor.count, 540);
	testing.expect_value(t, viewer.cursor.index, 539);
	testing.expect_value(t, viewer.cursor.playback, scene.Playback.Completed);
	testing.expect_value(t, transport_advance(&viewer, 1, .Ok), scene.Status.Ok);
	testing.expect_value(t, session.tick, 539);
	testing.expect_value(t, session.extent, 0);
	testing.expect_value(t, session.phase, scene.Phase.Active);
	testing.expect_value(t, session.state, scenarios.Session_State.Paused);
	interactive: scenarios.Recipe = showcase_recipe_input(automated, .Live);
	testing.expect_value(t, interactive.input, scene.Input_Mode.Live);
	testing.expect_value(t, interactive.frames, 0);
	session.recipe = interactive;
	testing.expect_value(t, scenarios.session_frame_count(&session), max(int));
	// finite native scenes retain their terminal observation independently of
	// whether the visible recipe asks for a shorter or longer prefix
	session.extent = 600;
	testing.expect_value(t, scenarios.session_frame_count(&session), 601);
	session.recipe.frames = 17;
	testing.expect_value(t, scenarios.session_frame_count(&session), 17);
	session.recipe.frames = 900;
	testing.expect_value(t, scenarios.session_frame_count(&session), 601);
	for scenario in ([2]scenarios.Scenario{.Falling_Box, .Destruction_Citadel})
	{
		bounded: scenarios.Recipe = {scenario=scenario, input=.Scripted, frames=17};
		bounded = showcase_recipe_input(bounded, .Scripted);
		testing.expect_value(t, bounded.frames, 17);
	}
}
