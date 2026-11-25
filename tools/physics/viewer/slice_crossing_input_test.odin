#+test
package physics_viewer

import "core:math"
import "core:fmt"
import "core:testing"
import rl "vendor:raylib"
import native_math "entasis:math"
import physics "entasis:physics"
import slice_lab "entasis_examples:showcases/destruction_slice"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"
import rendering "entasis_tools:physics/viewer/rendering"

Slice_Crossing_Test_Fixture :: struct
{
	session: scenarios.Session,
	viewer: Viewer,
	owner: ^slice_lab.Case,
	camera: rl.Camera3D,
	bounds: rl.Rectangle,
}

slice_crossing_test_create :: proc(f: ^Slice_Crossing_Test_Fixture, scenario: scenarios.Scenario) -> scene.Status
{
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(scenario, nil, input=.Live);
	if status != .Ok
	{
		return status;
	}
	status = scenarios.session_create(&f.session, recipe);
	if status != .Ok
	{
		return status;
	}
	#partial switch owner in f.session.owner
	{
	case ^slice_lab.Case: f.owner = owner;
	}
	f.viewer = {mode=.Live, live=&f.session, budget=scene.DEFAULT_BUDGET,
		cursor={playback=.Running, accumulator=0.004}};
	f.camera = {position={0, 5, -20}, target={0, 5, 0}, up={0, 1, 0}, fovy=45};
	f.bounds = {0, 0, 640, 480};
	return .Ok;
}

slice_crossing_test_destroy :: proc(f: ^Slice_Crossing_Test_Fixture)
{
	slice_gesture_destroy(&f.viewer.slice);
	scenarios.session_destroy(&f.session);
}

slice_crossing_test_pixel :: proc(f: ^Slice_Crossing_Test_Fixture, point: rl.Vector3) -> rl.Vector2
{
	return rl.GetWorldToScreenEx(point, f.camera, i32(f.bounds.width), i32(f.bounds.height));
}

slice_crossing_test_sample :: proc(f: ^Slice_Crossing_Test_Fixture, action: Slice_Pointer_Action, point: rl.Vector2)
{
	slice_gesture_sample(&f.viewer, action, point, f.camera, f.bounds, .Available);
}

slice_crossing_test_failure :: proc(f: ^Slice_Crossing_Test_Fixture, status: scene.Status)
{
	fmt.eprintfln("SLICE_CROSSING_FAILURE scenario=%v operation=%q step=%v session=%v phase=%v gesture=%v result=%v cuts=%d cut_status=%v clip_status=%v path=%v target=%d native_pending=%d/%d viewer_pending=%d",
		f.session.recipe.scenario, f.owner.operation, status, f.session.state, f.session.phase,
		f.viewer.slice.state, f.viewer.slice.result, f.owner.cut_count, f.owner.last_cut_status,
		f.owner.last_clip_status, f.owner.path.state, f.owner.pending_node,
		f.owner.pending_head, f.owner.pending_count, f.viewer.slice.stroke.pending_count);
}

// completed crossings can wait for earlier native publications without changing targets
slice_crossing_test_complete :: proc(t: ^testing.T, f: ^Slice_Crossing_Test_Fixture,
	action: Slice_Pointer_Action, point: rl.Vector2, expected: int)
{
	for frame: int = 0; frame < 48; frame += 1
	{
		slice_crossing_test_sample(f, action, point);
		status: scene.Status = scenarios.session_step(&f.session, {mode=.Live});
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			slice_crossing_test_failure(f, status);
			return;
		}
		if f.owner.cut_count >= expected && f.owner.pending_head >= f.owner.pending_count && f.owner.session.queued == 0
		{
			break;
		}
	}
	if !testing.expect_value(t, f.owner.cut_count, expected)
	{
		slice_crossing_test_failure(f, .Ok);
	}
	for frame: int = 0; frame < 4; frame += 1
	{
		slice_crossing_test_sample(f, action, point);
		status: scene.Status = scenarios.session_step(&f.session, {mode=.Live});
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			slice_crossing_test_failure(f, status);
			return;
		}
	}
	if !testing.expect_value(t, f.owner.cut_count, expected)
	{
		slice_crossing_test_failure(f, .Ok);
	}
	testing.expect_value(t, slice_lab.case_check(f.owner), physics.Status.Ok);
}

// center the selected sphere in the fixed gesture camera and isolate its siblings
slice_crossing_test_isolate :: proc(f: ^Slice_Crossing_Test_Fixture, target: int) -> physics.Status
{
	for root: int = 0; root < slice_lab.ROOT_COUNT; root += 1
	{
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&f.owner.world, f.owner.parents[root]);
		if status != .Ok
		{
			return status;
		}
		body.pose.position = physics.Vector3{0, 5, 0} if root == target else {100+f32(root)*5, 0, 0};
		status = physics.body_set_pose(&f.owner.world, f.owner.parents[root], body.pose);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

slice_crossing_row_case :: proc(t: ^testing.T, scenario: scenarios.Scenario)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, scenario), scene.Status.Ok)
	{
		return;
	}
	row: f32 = 8 if (scenario == .Destruction_Slice_Fruits_Mesh || scenario == .Destruction_Slice_Fruits_Convex_Compound) else 5;
	start: rl.Vector2 = slice_crossing_test_pixel(&f, {-4.5, row, 0});
	end: rl.Vector2 = slice_crossing_test_pixel(&f, {4.5, row, 0});
	slice_crossing_test_sample(&f, .Pressed, start);
	slice_crossing_test_sample(&f, .Held, end);
	if !testing.expect(t, f.owner.pending_head < f.owner.pending_count)
	{
		return;
	}
	testing.expect_value(t, f.viewer.cursor.accumulator, f64(0.004));
	if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
	{
		return;
	}
	// the first actual cut completes while the pointer remains held
	testing.expect_value(t, f.owner.cut_count, 1);
	testing.expect_value(t, f.viewer.slice.state, Slice_Gesture_State.Dragging);
	slice_crossing_test_sample(&f, .Released, end);
	slice_crossing_test_complete(t, &f, .Up, end, 3);
	first_root: int = 6 if (scenario == .Destruction_Slice_Fruits_Mesh || scenario == .Destruction_Slice_Fruits_Convex_Compound) else 3;
	for root: int = 0; root < slice_lab.ROOT_COUNT; root += 1
	{
		expected: slice_lab.Node_State = .Retired if root >= first_root && root < first_root+3 else .Live;
		testing.expect_value(t, f.owner.root_nodes[root].state, expected);
	}
}

@(test)
slice_crossing_waits_for_exit_and_ignores_inside_start :: proc(t: ^testing.T)
{
	for scenario in ([3]scenarios.Scenario{.Destruction_Slice, .Destruction_Slice_Fruits_Mesh, .Destruction_Slice_Fruits_Convex_Compound})
	{
		for cycle: int = 0; cycle < 2; cycle += 1
		{
			f: Slice_Crossing_Test_Fixture;
			defer slice_crossing_test_destroy(&f);
			if !testing.expect_value(t, slice_crossing_test_create(&f, scenario), scene.Status.Ok) ||
				!testing.expect_value(t, slice_crossing_test_isolate(&f, 4), physics.Status.Ok)
			{
				return;
			}
			start: rl.Vector2 = slice_crossing_test_pixel(&f, {-1.5, 5, 0});
			middle: rl.Vector2 = slice_crossing_test_pixel(&f, {0, 5, 0});
			end: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5, 5, 0});
			f.viewer.cursor.playback = .Paused;
			if cycle == 0
			{
				slice_crossing_test_sample(&f, .Pressed, start);
				slice_crossing_test_sample(&f, .Held, middle);
				testing.expect_value(t, f.owner.cut_count, 0);
				testing.expect_value(t, f.owner.pending_count, 0);
				testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Paused);
				slice_crossing_test_sample(&f, .Held, end);
				testing.expect(t, f.owner.pending_head < f.owner.pending_count);
				testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Running);
				slice_crossing_test_complete(t, &f, .Held, end, 1);
			}
			else
			{
				slice_crossing_test_sample(&f, .Pressed, middle);
				slice_crossing_test_sample(&f, .Held, end);
				testing.expect_value(t, f.owner.pending_count, 0);
				if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
				{
					return;
				}
				testing.expect_value(t, f.owner.cut_count, 0);
				// after the ignored exit, the same held gesture can make a fresh crossing
				slice_crossing_test_sample(&f, .Held, start);
				slice_crossing_test_complete(t, &f, .Held, start, 1);
			}
			testing.expect_value(t, f.owner.latest_cut_parent, 4);
			if cycle == 0 && f.owner.cut_count == 1
			{
				for child in f.owner.latest_cut_children
				{
					testing.expect_value(t, slice_lab.case_node(f.owner, child).geometry, slice_lab.Node_Geometry.Hull);
				}
			}
			testing.expect_value(t, f.viewer.slice.state, Slice_Gesture_State.Dragging);
		}
	}
}

@(test)
slice_crossing_fast_offcenter_sweeps_cut_once_and_allow_reentry :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Mesh), scene.Status.Ok) ||
		!testing.expect_value(t, slice_crossing_test_isolate(&f, 6), physics.Status.Ok)
	{
		return;
	}
	start: rl.Vector2 = slice_crossing_test_pixel(&f, {-1.5, 5.5, 0});
	end: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5, 5.5, 0});
	slice_crossing_test_sample(&f, .Pressed, start);
	slice_crossing_test_sample(&f, .Held, end);
	for frame: int = 0; frame < 16 && f.owner.cut_count == 0; frame += 1
	{
		if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
	}
	if !testing.expect_value(t, f.owner.cut_count, 1)
	{
		return;
	}
	first: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, f.owner.latest_cut_children[0]);
	second: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, f.owner.latest_cut_children[1]);
	testing.expect(t, first.mass > 0 && second.mass > 0);
	testing.expect(t, abs(first.mass-second.mass) > slice_lab.ROOT_MASS*0.2);
	// these children have not yet received a fully outside sample after publication
	continued: rl.Vector2 = slice_crossing_test_pixel(&f, {-1.5, 5, 0});
	slice_crossing_test_sample(&f, .Held, continued);
	slice_crossing_test_complete(t, &f, .Held, continued, 1);
	target: int = f.owner.latest_cut_children[0] if first.mass >= second.mass else f.owner.latest_cut_children[1];
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, target);
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&f.owner.world, node.body);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	body.pose.position = {0, 11, 0};
	if !testing.expect_value(t, physics.body_set_pose(&f.owner.world, node.body, body.pose), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&f.owner.world, node.body, {}), physics.Status.Ok)
	{
		return;
	}
	// route through empty space while retaining the same held gesture and camera
	slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, {-3, 5, 0}));
	slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, {-3, 11, 0}));
	minimum: f32 = math.F32_MAX;
	maximum: f32 = -math.F32_MAX;
	visual: mesh_cut.Mesh;
	defer mesh_cut.destroy(&visual);
	visual, status = slice_lab.case_path_hull_mesh(node);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	for vertex in visual.vertices
	{
		local: physics.Vector3 = {vertex.position.x-node.root_offset.x,
			vertex.position.y-node.root_offset.y, vertex.position.z-node.root_offset.z};
		world: physics.Vector3 = native_math.vector3_add(body.pose.position,
			native_math.quaternion_transform(local, body.pose.orientation));
		pixel: rl.Vector2 = slice_crossing_test_pixel(&f, {world.x, world.y, world.z});
		minimum, maximum = min(minimum, pixel.x), max(maximum, pixel.x);
	}
	center: rl.Vector2 = slice_crossing_test_pixel(&f, {body.pose.position.x, body.pose.position.y, body.pose.position.z});
	entry: rl.Vector2 = {maximum+12, center.y};
	exit: rl.Vector2 = {minimum-12, center.y};
	slice_crossing_test_sample(&f, .Held, entry);
	slice_crossing_test_sample(&f, .Held, center);
	testing.expect_value(t, f.owner.cut_count, 1);
	slice_crossing_test_sample(&f, .Held, exit);
	slice_crossing_test_complete(t, &f, .Held, exit, 2);
	testing.expect_value(t, f.owner.latest_cut_parent, target);
	testing.expect_value(t, f.viewer.slice.state, Slice_Gesture_State.Dragging);
}

@(test)
slice_crossing_stationary_outside_sample_arms_new_children :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Mesh), scene.Status.Ok) ||
		!testing.expect_value(t, slice_crossing_test_isolate(&f, 6), physics.Status.Ok)
	{
		return;
	}
	start: rl.Vector2 = slice_crossing_test_pixel(&f, {-1.5, 5.5, 0});
	end: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5, 5.5, 0});
	slice_crossing_test_sample(&f, .Pressed, start);
	slice_crossing_test_sample(&f, .Held, end);
	// publish the children without giving them an intervening pointer sample
	for frame: int = 0; frame < 16 && f.owner.cut_count == 0; frame += 1
	{
		if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
	}
	if !testing.expect_value(t, f.owner.cut_count, 1)
	{
		return;
	}
	children: [2]int = f.owner.latest_cut_children;
	first: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, children[0]);
	second: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, children[1]);
	target: int = children[0] if first.mass >= second.mass else children[1];
	trail_count: int = f.viewer.slice.trail_count;
	// a held sample at the same outside point witnesses clearance without a new trail
	slice_crossing_test_sample(&f, .Held, end);
	testing.expect_value(t, f.owner.cut_count, 1);
	testing.expect_value(t, f.viewer.slice.trail_count, trail_count);
	testing.expect(t, f.owner.pending_head >= f.owner.pending_count);
	// this diagonal crosses the larger child below the original cut
	exit: rl.Vector2 = slice_crossing_test_pixel(&f, {-1.5, 4.5, 0});
	slice_crossing_test_sample(&f, .Held, exit);
	testing.expect(t, f.owner.pending_head < f.owner.pending_count);
	slice_crossing_test_complete(t, &f, .Held, exit, 2);
	testing.expect_value(t, f.owner.latest_cut_parent, target);
	testing.expect_value(t, f.viewer.slice.state, Slice_Gesture_State.Dragging);
}

@(test)
slice_crossing_failed_session_pending_work_stays_paused :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Convex_Compound), scene.Status.Ok)
	{
		return;
	}
	start: rl.Vector2 = slice_crossing_test_pixel(&f, {-4.5, 8, 0});
	end: rl.Vector2 = slice_crossing_test_pixel(&f, {4.5, 8, 0});
	slice_crossing_test_sample(&f, .Pressed, start);
	slice_crossing_test_sample(&f, .Held, end);
	if !testing.expect(t, f.owner.pending_head < f.owner.pending_count) ||
		!testing.expect_value(t, f.owner.path.state, slice_lab.Path_Cut_State.Requested) ||
		!testing.expect_value(t, f.owner.path.ray_count, 2) ||
		!testing.expect(t, f.viewer.slice.stroke.pending_count > 0)
	{
		return;
	}
	request: slice_lab.Slice_Request = f.owner.request;
	path: slice_lab.Path_Cut = f.owner.path;
	rays: [2]physics.Vector3 = {path.rays.memory[0], path.rays.memory[1]};
	pending_node, pending_head, pending_count: int = f.owner.pending_node, f.owner.pending_head, f.owner.pending_count;
	pending_next: int = slice_lab.case_node(f.owner, pending_node).pending_next;
	queued, cut_count, node_count: int = f.owner.session.queued, f.owner.cut_count, f.owner.node_count;
	session_tick, case_tick: int = f.session.tick, f.owner.tick;
	// retain the native request as transport does when a cut fails, without
	// manufacturing invalid geometry or stepping a terminal Session
	f.session.state = .Failed;
	f.viewer.cursor.playback, f.viewer.cursor.accumulator = .Paused, 0.004;
	for attempt: int = 0; attempt < 3; attempt += 1
	{
		slice_submit(&f.viewer, pending_node, {path.origin.x, path.origin.y, path.origin.z}, rays[:]);
		testing.expect_value(t, f.viewer.slice.result, scene.Status.Invalid_Data);
		testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Paused);
		testing.expect_value(t, f.viewer.cursor.accumulator, f64(0.004));
		if attempt == 0
		{
			// the already completed sibling crossings retry the busy native path
			slice_crossing_test_sample(&f, .Held, end);
			testing.expect_value(t, f.viewer.slice.result, scene.Status.Invalid_Data);
		}
		slice_crossing_test_sample(&f, .Pressed, start);
		slice_crossing_test_sample(&f, .Held, end);
		testing.expect_value(t, f.viewer.slice.result, scene.Status.Invalid_Data);
		slice_crossing_test_sample(&f, .Released, end);
		testing.expect_value(t, f.viewer.slice.result, scene.Status.Invalid_Data);
		testing.expect_value(t, f.session.state, scenarios.Session_State.Failed);
		testing.expect_value(t, f.session.tick, session_tick);
		testing.expect_value(t, f.owner.tick, case_tick);
		testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Paused);
		testing.expect_value(t, f.viewer.cursor.accumulator, f64(0.004));
		testing.expect_value(t, f.owner.pending_node, pending_node);
		testing.expect_value(t, f.owner.pending_head, pending_head);
		testing.expect_value(t, f.owner.pending_count, pending_count);
		testing.expect_value(t, slice_lab.case_node(f.owner, pending_node).pending_next, pending_next);
		testing.expect_value(t, f.owner.session.queued, queued);
		testing.expect_value(t, f.owner.cut_count, cut_count);
		testing.expect_value(t, f.owner.node_count, node_count);
		testing.expect_value(t, f.owner.request, request);
		testing.expect_value(t, f.owner.path.state, path.state);
		testing.expect_value(t, f.owner.path.origin, path.origin);
		testing.expect_value(t, f.owner.path.ray_count, path.ray_count);
		testing.expect_value(t, f.owner.path.scratch_byte_limit, path.scratch_byte_limit);
		testing.expect_value(t, f.owner.path.rays.id, path.rays.id);
		testing.expect_value(t, f.owner.path.rays.memory, path.rays.memory);
		for ray, index in rays
		{
			testing.expect_value(t, f.owner.path.rays.memory[index], ray);
		}
	}
	testing.expect_value(t, slice_lab.case_check(f.owner), physics.Status.Ok);
}

@(test)
slice_crossing_busy_completion_and_view_change_preserve_targets :: proc(t: ^testing.T)
{
	{
		f: Slice_Crossing_Test_Fixture;
		defer slice_crossing_test_destroy(&f);
		if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice), scene.Status.Ok)
		{
			return;
		}
		start: rl.Vector2 = slice_crossing_test_pixel(&f, {-4.5, 5, 0});
		end: rl.Vector2 = slice_crossing_test_pixel(&f, {4.5, 5, 0});
		slice_crossing_test_sample(&f, .Pressed, start);
		slice_crossing_test_sample(&f, .Held, end);
		first_request: slice_lab.Slice_Request = f.owner.request;
		slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, {4.5, 9.5, 0}));
		slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, {3, 9.5, 0}));
		end = slice_crossing_test_pixel(&f, {3, 6.5, 0});
		slice_crossing_test_sample(&f, .Held, end);
		testing.expect_value(t, f.owner.request, first_request);
		slice_crossing_test_sample(&f, .Released, end);
		// completed crossings keep their original world planes after the camera moves
		f.camera.position.x += 1;
		slice_crossing_test_complete(t, &f, .Up, end, 4);
		for root: int = 3; root < 6; root += 1
		{
			testing.expect_value(t, f.owner.root_nodes[root].state, slice_lab.Node_State.Retired);
		}
		testing.expect_value(t, f.owner.root_nodes[8].state, slice_lab.Node_State.Retired);
	}
	{
		f: Slice_Crossing_Test_Fixture;
		defer slice_crossing_test_destroy(&f);
		if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice), scene.Status.Ok)
		{
			return;
		}
		start: rl.Vector2 = slice_crossing_test_pixel(&f, {-1.5, 5, 0});
		middle: rl.Vector2 = slice_crossing_test_pixel(&f, {0, 5, 0});
		end: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5, 5, 0});
		slice_crossing_test_sample(&f, .Pressed, start);
		slice_crossing_test_sample(&f, .Held, middle);
		f.camera.position.x += 1;
		slice_crossing_test_sample(&f, .Held, end);
		testing.expect_value(t, f.viewer.slice.state, Slice_Gesture_State.Idle);
		if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, f.owner.cut_count, 0);
	}
	{
		f: Slice_Crossing_Test_Fixture;
		defer slice_crossing_test_destroy(&f);
		if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice), scene.Status.Ok)
		{
			return;
		}
		// a real native request leaves the central crossing independently queued
		native_request: slice_lab.Slice_Request;
		status: physics.Status;
		native_request, status = slice_path_test_block_native(&f);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		start: rl.Vector2 = slice_crossing_test_pixel(&f, {-1.5, 5, 0});
		end: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5, 5, 0});
		slice_crossing_test_sample(&f, .Pressed, start);
		slice_crossing_test_sample(&f, .Held, end);
		if !testing.expect_value(t, f.viewer.slice.stroke.pending_count, 1) ||
			!testing.expect_value(t, f.viewer.slice.stroke.pending_head, 4) ||
			!testing.expect_value(t, f.viewer.slice.stroke.crossings[4].state, slice_lab.Slice_Crossing_State.Queued) ||
			!testing.expect_value(t, len(f.viewer.slice.stroke.crossings[4].rays), 2)
		{
			return;
		}
		frozen_origin: [3]u32 = transmute([3]u32)f.viewer.slice.stroke.crossings[4].origin;
		frozen_rays: [2][3]u32 = {
			transmute([3]u32)f.viewer.slice.stroke.crossings[4].rays[0],
			transmute([3]u32)f.viewer.slice.stroke.crossings[4].rays[1],
		};
		frozen_ray_memory: [^]physics.Vector3 = raw_data(f.viewer.slice.stroke.crossings[4].rays);
		frozen_completion: f64 = f.viewer.slice.stroke.crossings[4].completion;
		native_pending_node, native_pending_head, native_pending_count: int = f.owner.pending_node, f.owner.pending_head, f.owner.pending_count;
		native_pending_next: int = slice_lab.case_node(f.owner, native_pending_node).pending_next;
		native_queued, node_count, cut_count: int = f.owner.session.queued, f.owner.node_count, f.owner.cut_count;
		native_path_state: slice_lab.Path_Cut_State = f.owner.path.state;
		initial_history_capacity: int = cap(f.viewer.slice.stroke.history);
		expected_bytes: u64 = slice_gesture_bytes(&f.viewer.slice);
		for phase: int = 0; phase < 8; phase += 1
		{
			switch phase
			{
			case 0:
				// outside-only actual samples force history growth while the queue is busy
				for index: int = 1; index <= initial_history_capacity+1; index += 1
				{
					point: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5+0.5*f32(index)/f32(initial_history_capacity+1), 5, 0});
					slice_crossing_test_sample(&f, .Held, point);
				}
				testing.expect(t, cap(f.viewer.slice.stroke.history) > initial_history_capacity);
				expected_bytes += u64(cap(f.viewer.slice.stroke.history)-initial_history_capacity)*size_of(physics.Vector3);
			case 1:
				slice_crossing_test_sample(&f, .Released, slice_crossing_test_pixel(&f, {2, 5, 0}));
				testing.expect_value(t, len(f.viewer.slice.stroke.history), 0);
			case 2:
				slice_crossing_test_sample(&f, .Pressed, slice_crossing_test_pixel(&f, {2, 5, 0}));
				testing.expect_value(t, len(f.viewer.slice.stroke.history), 1);
			case 3:
				slice_crossings_cancel(&f.viewer.slice);
				testing.expect_value(t, len(f.viewer.slice.stroke.history), 0);
			case 4:
				slice_crossing_test_sample(&f, .Pressed, slice_crossing_test_pixel(&f, {2, 5, 0}));
				f.camera.position.x += 1;
				slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, {2, 5, 0}));
				testing.expect_value(t, len(f.viewer.slice.stroke.history), 0);
			case 5:
				v: ^Viewer = &f.viewer;
				pane: ^Pane = &v.panes[0];
				v.count, v.ui.image_count = 1, 1;
				pane.renderer.presentation = .Slice;
				pane.policy = showcase_policy(pane.renderer.presentation);
				pane.cached = .Available;
				pane.texture = {id=53, texture={id=54, width=640, height=480}};
				v.ui.images[0] = f.bounds;
				point: rl.Vector2 = slice_crossing_test_pixel(&f, {2, 5, 0});
				testing.expect_value(t, viewport_positional_ready(v), scene.Availability.Available);
				slice_gesture_sample(v, .Pressed, point, f.camera, f.bounds, viewport_positional_ready(v));
				testing.expect_value(t, len(v.slice.stroke.history), 1);
				v.ui.images[0].width = 800;
				slice_gesture_sample(v, .Held, point, f.camera, v.ui.images[0], viewport_positional_ready(v));
				testing.expect_value(t, v.slice.state, Slice_Gesture_State.Pending);
				testing.expect_value(t, len(v.slice.stroke.history), 0);
				slice_gesture_sample(v, .Pressed, point, f.camera, v.ui.images[0], viewport_positional_ready(v));
				testing.expect_value(t, len(v.slice.stroke.history), 0);
				pane.texture.texture.width = 800;
				slice_gesture_sample(v, .Held, point, f.camera, v.ui.images[0], viewport_positional_ready(v));
				testing.expect_value(t, len(v.slice.stroke.history), 0);
				slice_gesture_sample(v, .Pressed, point, f.camera, v.ui.images[0], viewport_positional_ready(v));
				testing.expect_value(t, len(v.slice.stroke.history), 1);
				slice_crossings_cancel(&v.slice);
			case 6:
				// history replacement must include both the retained span and new span
				slice_crossing_test_sample(&f, .Pressed, slice_crossing_test_pixel(&f, {1.5, 5, 0}));
				history_capacity: int = cap(f.viewer.slice.stroke.history);
				fill_count: int = history_capacity-len(f.viewer.slice.stroke.history);
				for index: int = 1; index <= fill_count; index += 1
				{
					point: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5+0.1*f32(index)/f32(fill_count+1), 5, 0});
					slice_crossing_test_sample(&f, .Held, point);
				}
				if !testing.expect_value(t, len(f.viewer.slice.stroke.history), history_capacity)
				{
					return;
				}
				history_memory: [^]physics.Vector3 = raw_data(f.viewer.slice.stroke.history);
				history_held: u64 = viewer_content_bytes(&f.viewer);
				history_replacement: u64 = u64(max(8, history_capacity*2))*size_of(physics.Vector3);
				f.viewer.budget = history_held+history_replacement-1;
				slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, {1.7, 5, 0}));
				testing.expect_value(t, f.viewer.slice.result, scene.Status.Budget_Exceeded);
				testing.expect_value(t, f.viewer.required_bytes, history_held+history_replacement);
				testing.expect_value(t, f.viewer.available_bytes, f.viewer.budget);
				testing.expect_value(t, len(f.viewer.slice.stroke.history), 0);
				testing.expect_value(t, cap(f.viewer.slice.stroke.history), history_capacity);
				testing.expect_value(t, raw_data(f.viewer.slice.stroke.history), history_memory);
				testing.expect_value(t, viewer_content_bytes(&f.viewer), history_held);
				f.viewer.budget = scene.DEFAULT_BUDGET;
			case 7:
				// completion needs its own selected-span capacity despite spare history capacity
				slice_crossing_test_sample(&f, .Pressed, slice_crossing_test_pixel(&f, {1.5, 5, 0}));
				slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, {3, 5, 0}));
				if !testing.expect_value(t, f.viewer.slice.stroke.crossings[5].state, slice_lab.Slice_Crossing_State.Inside) ||
					!testing.expect_value(t, cap(f.viewer.slice.stroke.crossings[5].rays), 0) ||
					!testing.expect(t, len(f.viewer.slice.stroke.history)+1 <= cap(f.viewer.slice.stroke.history))
				{
					return;
				}
				payload_held: u64 = viewer_content_bytes(&f.viewer);
				payload_replacement: u64 = 8*size_of(physics.Vector3);
				f.viewer.budget = payload_held+payload_replacement-1;
				slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, {4.5, 5, 0}));
				testing.expect_value(t, f.viewer.slice.result, scene.Status.Budget_Exceeded);
				testing.expect_value(t, f.viewer.required_bytes, payload_held+payload_replacement);
				testing.expect_value(t, f.viewer.available_bytes, f.viewer.budget);
				testing.expect_value(t, len(f.viewer.slice.stroke.history), 0);
				testing.expect_value(t, cap(f.viewer.slice.stroke.crossings[5].rays), 0);
				testing.expect_value(t, len(f.viewer.slice.stroke.crossings[5].rays), 0);
				testing.expect_value(t, viewer_content_bytes(&f.viewer), payload_held);
				f.viewer.budget = scene.DEFAULT_BUDGET;
			}
			crossing: ^slice_lab.Slice_Crossing = &f.viewer.slice.stroke.crossings[4];
			testing.expect_value(t, crossing.state, slice_lab.Slice_Crossing_State.Queued);
			testing.expect_value(t, transmute([3]u32)crossing.origin, frozen_origin);
			testing.expect_value(t, raw_data(crossing.rays), frozen_ray_memory);
			if !testing.expect_value(t, len(crossing.rays), 2)
			{
				return;
			}
			for ray, index in crossing.rays
			{
				testing.expect_value(t, transmute([3]u32)ray, frozen_rays[index]);
			}
			testing.expect_value(t, crossing.completion, frozen_completion);
			testing.expect_value(t, crossing.next, -1);
			testing.expect_value(t, crossing.history_start, -1);
			testing.expect_value(t, crossing.history_entry_segment, -1);
			testing.expect_value(t, f.viewer.slice.stroke.pending_head, 4);
			testing.expect_value(t, f.viewer.slice.stroke.pending_tail, 4);
			testing.expect_value(t, f.viewer.slice.stroke.pending_count, 1);
			testing.expect_value(t, slice_gesture_bytes(&f.viewer.slice), expected_bytes);
			testing.expect_value(t, f.owner.request, native_request);
			testing.expect_value(t, f.owner.pending_node, native_pending_node);
			testing.expect_value(t, f.owner.pending_head, native_pending_head);
			testing.expect_value(t, f.owner.pending_count, native_pending_count);
			testing.expect_value(t, slice_lab.case_node(f.owner, native_pending_node).pending_next, native_pending_next);
			testing.expect_value(t, f.owner.session.queued, native_queued);
			testing.expect_value(t, f.owner.path.state, native_path_state);
			testing.expect_value(t, f.owner.node_count, node_count);
			testing.expect_value(t, f.owner.cut_count, cut_count);
		}
		retained: u64 = slice_gesture_bytes(&f.viewer.slice);
		content_without_gesture: u64 = viewer_content_bytes(&f.viewer)-retained;
		slice_gesture_destroy(&f.viewer.slice);
		testing.expect_value(t, slice_gesture_bytes(&f.viewer.slice), u64(0));
		testing.expect_value(t, cap(f.viewer.slice.stroke.history), 0);
		testing.expect_value(t, raw_data(f.viewer.slice.stroke.history), nil);
		testing.expect_value(t, viewer_content_bytes(&f.viewer), content_without_gesture);
		testing.expect_value(t, slice_lab.case_check(f.owner), physics.Status.Ok);
	}
}

slice_spam_fit_camera :: proc(t: ^testing.T, f: ^Slice_Crossing_Test_Fixture) -> scene.Status
{
	f.bounds = {0, 0, 1600, 900};
	packet: ^scene.Scene_Packet = &f.session.observation.packet;
	renderer: rendering.Renderer = {presentation=.Slice};
	offsets: [slice_lab.ROOT_COUNT+2]int;
	roles: [slice_lab.ROOT_COUNT*2+1]rendering.Part_Role;
	parts: int;
	for entity, index in packet.entities
	{
		offsets[index] = parts;
		parts += max(1, len(packet.geometries[entity.geometry].children));
	}
	if !testing.expect(t, parts <= len(roles) && len(packet.entities)+1 <= len(offsets))
	{
		return .Invalid_Data;
	}
	offsets[len(packet.entities)] = parts;
	renderer.part_offsets, renderer.part_roles = offsets[:len(packet.entities)+1], roles[:parts];
	f.camera = camera_value(camera_fit(packet, &renderer, 1, source_bounds=f.bounds));
	return .Ok;
}

slice_spam_project_target :: proc(t: ^testing.T, f: ^Slice_Crossing_Test_Fixture,
	target_root: int) -> (int, rl.Vector2, f32)
{
	center: rl.Vector2;
	radius: f32;
	selected_node: int = -1;
	selected_mass: f32 = -1;
	camera_forward: rl.Vector3 = rl.Vector3Normalize(f.camera.target-f.camera.position);
	for node_index: int = 0; node_index < f.owner.node_count; node_index += 1
	{
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, node_index);
		if node.state != .Live || node.root != target_root || node.mass <= selected_mass
		{
			continue;
		}
		candidate_body: physics.Body_State;
		body_status: physics.Status;
		candidate_body, body_status = physics.body_get(&f.owner.world, node.body);
		if !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return -1, {}, 0;
		}
		local_bounds: physics.Shape_Bounds;
		bounds_status: physics.Status;
		local_bounds, bounds_status = physics.shape_bounds(&f.owner.world, candidate_body.collidable.shape, {w=1});
		if !testing.expect_value(t, bounds_status, physics.Status.Ok)
		{
			return -1, {}, 0;
		}
		minimum: rl.Vector2 = {math.F32_MAX, math.F32_MAX};
		maximum: rl.Vector2 = {-math.F32_MAX, -math.F32_MAX};
		pixels: [8]rl.Vector2;
		front_corners: int;
		for corner: int = 0; corner < 8; corner += 1
		{
			local: physics.Vector3 = {
				local_bounds.min.x if corner&1 == 0 else local_bounds.max.x,
				local_bounds.min.y if corner&2 == 0 else local_bounds.max.y,
				local_bounds.min.z if corner&4 == 0 else local_bounds.max.z,
			};
			world: physics.Vector3 = native_math.vector3_add(candidate_body.pose.position,
				native_math.quaternion_transform(local, candidate_body.pose.orientation));
			relative: rl.Vector3 = {world.x-f.camera.position.x, world.y-f.camera.position.y, world.z-f.camera.position.z};
			if rl.Vector3DotProduct(relative, camera_forward) <= 0
			{
				continue;
			}
			front_corners += 1;
			pixels[corner] = slice_crossing_test_pixel(f, {world.x, world.y, world.z});
			minimum = {min(minimum.x, pixels[corner].x), min(minimum.y, pixels[corner].y)};
			maximum = {max(maximum.x, pixels[corner].x), max(maximum.y, pixels[corner].y)};
		}
		candidate_center: rl.Vector2 = (minimum+maximum)*0.5;
		if front_corners != len(pixels) || maximum.x < 0 || maximum.y < 0 ||
			minimum.x > f.bounds.width || minimum.y > f.bounds.height ||
			candidate_center.x < 0 || candidate_center.x > f.bounds.width ||
			candidate_center.y < 0 || candidate_center.y > f.bounds.height
		{
			continue;
		}
		candidate_radius: f32 = 24;
		for pixel in pixels
		{
			candidate_radius = max(candidate_radius, math.ceil(rl.Vector2Distance(candidate_center, pixel)+24));
		}
		selected_node, selected_mass = node_index, node.mass;
		center, radius = candidate_center, candidate_radius;
	}
	return selected_node, center, radius;
}
