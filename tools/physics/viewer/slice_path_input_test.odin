#+test
package physics_viewer

import "core:math"
import "core:testing"
import rl "vendor:raylib"
import native_math "entasis:math"
import physics "entasis:physics"
import slice_lab "entasis_examples:showcases/destruction_slice"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

slice_path_test_distance_squared :: proc(point, a, b: rl.Vector2) -> f32
{
	direction: rl.Vector2 = b-a;
	fraction: f32 = clamp(((point.x-a.x)*direction.x+(point.y-a.y)*direction.y)/
		(direction.x*direction.x+direction.y*direction.y), 0, 1);
	delta: rl.Vector2 = point-(a+direction*fraction);
	return delta.x*delta.x+delta.y*delta.y;
}

slice_path_test_root_pixel :: proc(f: ^Slice_Crossing_Test_Fixture, root_offset: physics.Vector3,
	pose: physics.Rigid_Pose, point: physics.Vector3) -> rl.Vector2
{
	world: physics.Vector3 = native_math.vector3_add(pose.position,
		native_math.quaternion_transform(native_math.vector3_subtract(point, root_offset), pose.orientation));
	return slice_crossing_test_pixel(f, {world.x, world.y, world.z});
}

// keep path admission busy with an oblique cut through the blocker's actual pose
slice_path_test_block_native :: proc(f: ^Slice_Crossing_Test_Fixture) -> (slice_lab.Slice_Request, physics.Status)
{
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&f.owner.world, f.owner.parents[0]);
	if status != .Ok
	{
		return {}, status;
	}
	normal: physics.Vector3 = native_math.vector3_normalize({1, 0.271, 0.183});
	tangent: physics.Vector3 = native_math.vector3_normalize(native_math.vector3_cross(normal, {0, 1, 0}));
	projection: f32 = native_math.vector3_dot(tangent, body.pose.position);
	request: slice_lab.Slice_Request = {normal=normal, tangent=tangent,
		offset=f64(normal.x)*f64(body.pose.position.x)+f64(normal.y)*f64(body.pose.position.y)+
			f64(normal.z)*f64(body.pose.position.z)+0.137,
		minimum=projection-2, maximum=projection+2};
	return request, slice_lab.case_request_slice(f.owner, &request, 0);
}

@(test)
slice_crossing_curved_swipe_retains_samples_while_busy :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Mesh), scene.Status.Ok) ||
		!testing.expect_value(t, slice_crossing_test_isolate(&f, 6), physics.Status.Ok)
	{
		return;
	}
	// an unrelated real native request keeps the curved crossing in the viewer queue
	request: slice_lab.Slice_Request;
	status: physics.Status;
	request, status = slice_path_test_block_native(&f);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	start: rl.Vector2 = slice_crossing_test_pixel(&f, {-1.5, 5, 0});
	end: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5, 5, 0});
	samples: [65]rl.Vector2;
	slice_crossing_test_sample(&f, .Pressed, start);
	for &pixel, index in samples
	{
		fraction: f32 = f32(index)/f32(len(samples)-1);
		x: f32 = -0.7+1.4*fraction;
		y: f32 = 5.1+0.4*(1-(2*fraction-1)*(2*fraction-1));
		pixel = slice_crossing_test_pixel(&f, {x, y, 0});
		pixel.y += 0.6 if index%2 == 0 else -0.6;
		slice_crossing_test_sample(&f, .Held, pixel);
	}
	testing.expect_value(t, f.owner.cut_count, 0);
	testing.expect_value(t, f.viewer.slice.stroke.pending_count, 0);
	slice_crossing_test_sample(&f, .Held, end);
	if !testing.expect_value(t, f.viewer.slice.stroke.pending_count, 1)
	{
		return;
	}
	crossing: ^slice_lab.Slice_Crossing = &f.viewer.slice.stroke.crossings[6];
	if !testing.expect(t, len(crossing.rays) >= 3 && len(crossing.rays) < len(samples)+2)
	{
		return;
	}
	testing.expect_value(t, crossing.state, slice_lab.Slice_Crossing_State.Queued);
	frozen: [67]physics.Vector3;
	projected: [67]rl.Vector2;
	frozen_count: int = len(crossing.rays);
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, 6);
	body: physics.Body_State;
	body, status = physics.body_get(&f.owner.world, node.body);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	origin: physics.Vector3 = crossing.origin;
	for ray, index in crossing.rays
	{
		frozen[index] = ray;
		point: physics.Vector3 = native_math.vector3_add({origin.x, origin.y, origin.z}, native_math.vector3_scale(ray, 20));
		projected[index] = slice_path_test_root_pixel(&f, node.root_offset, body.pose, point);
	}
	projection: slice_lab.Slice_Crossing_Projection = slice_crossing_projection(f.camera, f.bounds);
	if !testing.expect_value(t, slice_lab.slice_crossing_intervals(node, body.pose, &projection,
		start, samples[0], &f.viewer.slice.stroke.crossing_work), slice_lab.Stroke_Status.Ok) ||
		!testing.expect(t, len(f.viewer.slice.stroke.crossing_work.intervals) > 0)
	{
		return;
	}
	entry: rl.Vector2 = start+(samples[0]-start)*f32(f.viewer.slice.stroke.crossing_work.intervals[0].enter);
	if !testing.expect_value(t, slice_lab.slice_crossing_intervals(node, body.pose, &projection,
		samples[len(samples)-1], end, &f.viewer.slice.stroke.crossing_work), slice_lab.Stroke_Status.Ok) ||
		!testing.expect(t, len(f.viewer.slice.stroke.crossing_work.intervals) > 0)
	{
		return;
	}
	exit: rl.Vector2 = samples[len(samples)-1]+(end-samples[len(samples)-1])*
		f32(f.viewer.slice.stroke.crossing_work.intervals[0].exit);
	testing.expect(t, rl.Vector2Distance(projected[0], entry) < 0.001);
	testing.expect(t, rl.Vector2Distance(projected[frozen_count-1], exit) < 0.001);
	for pixel in samples
	{
		nearest: f32 = math.F32_MAX;
		for segment: int = 0; segment+1 < frozen_count; segment += 1
		{
			nearest = min(nearest, slice_path_test_distance_squared(pixel, projected[segment], projected[segment+1]));
		}
		testing.expect(t, nearest <= 1.001);
	}
	bending: f32;
	for pixel in projected[:frozen_count]
	{
		bending = max(bending, slice_path_test_distance_squared(pixel, projected[0], projected[frozen_count-1]));
	}
	testing.expect(t, bending > 36);
	testing.expect(t, slice_gesture_bytes(&f.viewer.slice) >= u64(cap(crossing.rays))*size_of(physics.Vector3));
	// fading the display trail and starting another view cannot replace this path
	slice_trail_advance(&f.viewer.slice, SLICE_TRAIL_LIFETIME+1);
	testing.expect_value(t, f.viewer.slice.trail_count, 0);
	slice_crossing_test_sample(&f, .Released, end);
	f.camera.position.x += 1;
	slice_crossing_test_sample(&f, .Pressed, start);
	crossing = &f.viewer.slice.stroke.crossings[6];
	testing.expect_value(t, crossing.origin, origin);
	if !testing.expect_value(t, len(crossing.rays), frozen_count)
	{
		return;
	}
	for ray, index in crossing.rays
	{
		testing.expect_value(t, ray, frozen[index]);
	}
	testing.expect_value(t, f.owner.request, request);
	slice_crossing_test_complete(t, &f, .Up, start, 2);
	testing.expect_value(t, f.owner.root_nodes[6].state, slice_lab.Node_State.Retired);
}

@(test)
slice_crossing_rejected_path_preserves_other_completed_targets :: proc(t: ^testing.T)
{
	for phase in 0 ..< 2
	{
		f: Slice_Crossing_Test_Fixture;
		defer slice_crossing_test_destroy(&f);
		if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Mesh), scene.Status.Ok) ||
			!testing.expect_value(t, slice_crossing_test_isolate(&f, 6), physics.Status.Ok)
		{
			return;
		}
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&f.owner.world, f.owner.parents[8]);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		body.pose.position = {0, 8, 0};
		if !testing.expect_value(t, physics.body_set_pose(&f.owner.world, f.owner.parents[8], body.pose), physics.Status.Ok)
		{
			return;
		}
		body, status = physics.body_get(&f.owner.world, f.owner.parents[4]);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		body.pose.position = {0, 11, 0};
		if !testing.expect_value(t, physics.body_set_pose(&f.owner.world, f.owner.parents[4], body.pose), physics.Status.Ok)
		{
			return;
		}
		_, status = slice_path_test_block_native(&f);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		// the distinct endpoints retain a deliberate reversal outside the graph domain
		loop: [5]rl.Vector3 = {{-1.5, 5, 0}, {-0.5, 5, 0}, {0.4, 5.4, 0}, {-0.5, 5, 0}, {1.5, 5, 0}};
		for point, index in loop
		{
			action: Slice_Pointer_Action = .Pressed if index == 0 else .Held;
			slice_crossing_test_sample(&f, action, slice_crossing_test_pixel(&f, point));
		}
		testing.expect_value(t, f.viewer.slice.stroke.pending_count, 1);
		slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, {-1.5, 8.137, 0}));
		end: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5, 8.137, 0});
		slice_crossing_test_sample(&f, .Held, end);
		testing.expect_value(t, f.viewer.slice.stroke.pending_count, 2);
		if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
		if phase == 1
		{
			stroke: ^slice_lab.Slice_Stroke = &f.viewer.slice.stroke;
			node: int = stroke.pending_head;
			if !testing.expect_value(t, node, 6) ||
				!testing.expect_value(t, stroke.pending_count, 2) ||
				!testing.expect_value(t, slice_lab.case_path_admission(f.owner), physics.Status.Ok)
			{
				return;
			}
			sibling: int = stroke.crossings[node].next;
			testing.expect_value(t, sibling, 8);
			// exercise scratch admission with a longer frozen path than the fresh pool holds
			head: ^slice_lab.Slice_Crossing = &stroke.crossings[node];
			resize(&head.rays, 1<<15);
			for &ray, index in head.rays
			{
				ray = {-0.3+0.6*f32(index)/f32(len(head.rays)-1), 0, 1};
			}
			paused: scene.Cursor = f.viewer.cursor;
			paused.playback, paused.accumulator = .Paused, 0.004;
			f.viewer.cursor = paused;
			f.viewer.budget = viewer_content_bytes(&f.viewer);
			admitted: u64 = slice_lab.case_path_admitted_bytes(f.owner);
			slice_crossing_test_sample(&f, .Held, end);
			testing.expect_value(t, f.viewer.slice.result, scene.Status.Budget_Exceeded);
			testing.expect_value(t, f.viewer.slice.submission, Slice_Submission.Resolved);
			testing.expect_value(t, f.viewer.cursor, paused);
			testing.expect_value(t, slice_lab.case_path_admitted_bytes(f.owner), admitted);
			testing.expect_value(t, slice_lab.case_path_admission(f.owner), physics.Status.Ok);
			testing.expect_value(t, f.owner.path.state, slice_lab.Path_Cut_State.Empty);
			testing.expect_value(t, len(head.rays), 0);
			testing.expect_value(t, stroke.pending_count, 1);
			testing.expect_value(t, stroke.pending_head, sibling);
			testing.expect_value(t, stroke.crossings[sibling].state, slice_lab.Slice_Crossing_State.Queued);

			f.viewer.budget = scene.DEFAULT_BUDGET;
			slice_crossing_test_sample(&f, .Held, end);
			testing.expect_value(t, f.owner.pending_node, sibling);
			testing.expect_value(t, f.owner.path.state, slice_lab.Path_Cut_State.Requested);
			testing.expect_value(t, stroke.pending_count, 0);
			testing.expect_value(t, f.viewer.slice.result, scene.Status.Budget_Exceeded);
			testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Running);
			testing.expect_value(t, f.owner.root_nodes[node].state, slice_lab.Node_State.Live);
			continue;
		}
		// the local rejection drains its completed sibling without ending Held capture
		slice_crossing_test_complete(t, &f, .Held, end, 2);
		testing.expect_value(t, f.owner.root_nodes[6].state, slice_lab.Node_State.Live);
		testing.expect_value(t, f.owner.root_nodes[8].state, slice_lab.Node_State.Retired);
		testing.expect(t, f.viewer.slice.result == .Ok || f.viewer.slice.result == .End);
		testing.expect_value(t, f.viewer.slice.stroke.pending_count, 0);
		testing.expect_value(t, f.viewer.slice.state, Slice_Gesture_State.Dragging);
		slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, {3, 11.137, 0}));
		end = slice_crossing_test_pixel(&f, {-1.5, 11.137, 0});
		slice_crossing_test_sample(&f, .Held, end);
		slice_crossing_test_complete(t, &f, .Held, end, 3);
		testing.expect_value(t, f.owner.root_nodes[4].state, slice_lab.Node_State.Retired);
		testing.expect_value(t, f.owner.latest_cut_parent, 4);
		testing.expect_value(t, f.viewer.slice.state, Slice_Gesture_State.Dragging);
	}
}

@(test)
slice_crossing_moving_curves_complete_and_recut_while_held :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Mesh), scene.Status.Ok) ||
		!testing.expect_value(t, slice_crossing_test_isolate(&f, 6), physics.Status.Ok)
	{
		return;
	}
	start: rl.Vector2 = slice_crossing_test_pixel(&f, {-1.5, 5.25, 0});
	end: rl.Vector2 = slice_crossing_test_pixel(&f, {1.5, 5.25, 0});
	slice_crossing_test_sample(&f, .Pressed, start);
	slice_crossing_test_sample(&f, .Held, end);
	testing.expect_value(t, f.owner.path.ray_count, 2);
	first_plane: slice_lab.Slice_Request = f.owner.request;
	slice_crossing_test_complete(t, &f, .Held, end, 1);
	children: [2]int = f.owner.latest_cut_children;
	first: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, children[0]);
	second: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, children[1]);
	target: int = children[0] if first.mass >= second.mass else children[1];
	sibling: int = children[1] if target == children[0] else children[0];
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, target);
	if !testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Hull)
	{
		return;
	}
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&f.owner.world, slice_lab.case_node(f.owner, sibling).body);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	body.pose.position = {150, 11, 0};
	if !testing.expect_value(t, physics.body_set_pose(&f.owner.world,
		slice_lab.case_node(f.owner, sibling).body, body.pose), physics.Status.Ok)
	{
		return;
	}
	body, status = physics.body_get(&f.owner.world, node.body);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	body.pose.position = {0, 11, 0};
	body.velocity.linear.x -= 4;
	if !testing.expect_value(t, physics.body_set_pose(&f.owner.world, node.body, body.pose), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&f.owner.world, node.body, body.velocity), physics.Status.Ok)
	{
		return;
	}
	minimum: rl.Vector2 = {math.F32_MAX, math.F32_MAX};
	maximum: rl.Vector2 = {-math.F32_MAX, -math.F32_MAX};
	visual: mesh_cut.Mesh;
	defer mesh_cut.destroy(&visual);
	visual, status = slice_lab.case_path_hull_mesh(node);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	for vertex in visual.vertices
	{
		position: [3]f32 = vertex.position;
		pixel: rl.Vector2 = slice_path_test_root_pixel(&f, node.root_offset, body.pose, {position.x, position.y, position.z});
		minimum = {min(minimum.x, pixel.x), min(minimum.y, pixel.y)};
		maximum = {max(maximum.x, pixel.x), max(maximum.y, pixel.y)};
	}
	center: rl.Vector2 = (minimum+maximum)*0.5;
	start, end = {minimum.x-24, center.y}, {maximum.x+24, center.y};
	projection: slice_lab.Slice_Crossing_Projection = slice_crossing_projection(f.camera, f.bounds);
	if !testing.expect_value(t, slice_lab.slice_crossing_intervals(node, body.pose, &projection,
		start, end, &f.viewer.slice.stroke.crossing_work), slice_lab.Stroke_Status.Ok) ||
		!testing.expect_value(t, len(f.viewer.slice.stroke.crossing_work.intervals), 1)
	{
		return;
	}
	interval: slice_lab.Slice_Crossing_Interval = f.viewer.slice.stroke.crossing_work.intervals[0];
	entry: rl.Vector2 = start+(end-start)*f32(interval.enter);
	exit: rl.Vector2 = start+(end-start)*f32(interval.exit);
	raw: [5]rl.Vector2 = {start, entry+(exit-entry)*0.005,
		(entry+exit)*0.5+rl.Vector2{0, -4}, entry+(exit-entry)*0.88, end};
	// approach through empty space, retaining the same pressed gesture
	slice_crossing_test_sample(&f, .Held, {start.x, f.viewer.slice.end.y});
	slice_crossing_test_sample(&f, .Held, raw[0]);
	slice_crossing_test_sample(&f, .Held, raw[1]);
	if !testing.expect_value(t, f.viewer.slice.stroke.crossings[target].state, slice_lab.Slice_Crossing_State.Inside) ||
		!testing.expect_value(t, len(f.viewer.slice.stroke.crossings[target].rays), 0) ||
		!testing.expect(t, f.viewer.slice.stroke.crossings[target].history_entry_segment >= f.viewer.slice.stroke.crossings[target].history_start &&
			f.viewer.slice.stroke.crossings[target].history_entry_segment+1 < len(f.viewer.slice.stroke.history))
	{
		return;
	}
	anchor: physics.Vector3 = slice_lab.slice_stroke_ray(&projection, raw[0]);
	testing.expect_value(t, f.viewer.slice.stroke.history[f.viewer.slice.stroke.crossings[target].history_entry_segment],
		physics.Vector3{anchor.x, anchor.y, anchor.z});
	before_motion: physics.Rigid_Pose = body.pose;
	for sample: int = 1; sample < len(raw)-1; sample += 1
	{
		if sample > 1
		{
			slice_crossing_test_sample(&f, .Held, raw[sample]);
		}
		if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
		if sample == 1
		{
			body, status = physics.body_get(&f.owner.world, node.body);
			if !testing.expect_value(t, status, physics.Status.Ok) ||
				!testing.expect_value(t, slice_lab.slice_crossing_intervals(node, body.pose, &projection,
					raw[1], raw[1], &f.viewer.slice.stroke.crossing_work), slice_lab.Stroke_Status.Ok)
			{
				return;
			}
			testing.expect_value(t, len(f.viewer.slice.stroke.crossing_work.intervals), 0);
			testing.expect(t, body.pose != before_motion && native_math.vector3_length_squared(body.velocity.linear) > 0);
		}
	}
	body, status = physics.body_get(&f.owner.world, node.body);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	exit_pose: physics.Rigid_Pose = body.pose;
	root_offset: physics.Vector3 = node.root_offset;
	// the earlier inside point is outside at completion, so exit-pose clipping
	// must recover its entry from the retained next segment
	if !testing.expect_value(t, slice_lab.slice_crossing_intervals(node, exit_pose, &projection,
		raw[1], raw[2], &f.viewer.slice.stroke.crossing_work), slice_lab.Stroke_Status.Ok) ||
		!testing.expect_value(t, len(f.viewer.slice.stroke.crossing_work.intervals), 1)
	{
		return;
	}
	interval = f.viewer.slice.stroke.crossing_work.intervals[0];
	testing.expect(t, interval.enter > 0 && interval.exit == 1);
	entry = raw[1]+(raw[2]-raw[1])*f32(interval.enter);
	if !testing.expect_value(t, slice_lab.slice_crossing_intervals(node, exit_pose, &projection,
		raw[3], raw[4], &f.viewer.slice.stroke.crossing_work), slice_lab.Stroke_Status.Ok) ||
		!testing.expect_value(t, len(f.viewer.slice.stroke.crossing_work.intervals), 1)
	{
		return;
	}
	interval = f.viewer.slice.stroke.crossing_work.intervals[0];
	testing.expect(t, interval.enter == 0 && interval.exit < 1);
	exit = raw[3]+(raw[4]-raw[3])*f32(interval.exit);
	_, status = slice_path_test_block_native(&f);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	slice_crossing_test_sample(&f, .Held, raw[4]);
	if !testing.expect_value(t, f.viewer.slice.stroke.pending_count, 1) ||
		!testing.expect_value(t, f.viewer.slice.stroke.crossings[target].state, slice_lab.Slice_Crossing_State.Queued)
	{
		return;
	}
	crossing: ^slice_lab.Slice_Crossing = &f.viewer.slice.stroke.crossings[target];
	if !testing.expect(t, len(crossing.rays) >= 3 && len(crossing.rays) <= len(raw))
	{
		return;
	}
	frozen_origin: physics.Vector3 = crossing.origin;
	frozen_rays: [5]physics.Vector3;
	frozen_pixels: [5]rl.Vector2;
	frozen_count: int = len(crossing.rays);
	for ray, index in crossing.rays
	{
		frozen_rays[index] = ray;
		point: physics.Vector3 = native_math.vector3_add({frozen_origin.x, frozen_origin.y, frozen_origin.z},
			native_math.vector3_scale(ray, 20));
		frozen_pixels[index] = slice_path_test_root_pixel(&f, root_offset, exit_pose, point);
	}
	testing.expect(t, rl.Vector2Distance(frozen_pixels[0], entry) < 0.001);
	testing.expect(t, rl.Vector2Distance(frozen_pixels[frozen_count-1], exit) < 0.001);
	body.pose.position = native_math.vector3_add(body.pose.position, {1.75, 0.5, 0.4});
	body.pose.orientation = native_math.quaternion_concatenate(body.pose.orientation,
		native_math.quaternion_from_axis_angle({0, 0, 1}, 0.33));
	if !testing.expect_value(t, physics.body_set_pose(&f.owner.world, node.body, body.pose), physics.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, f.owner.cut_count, 2);
	testing.expect_value(t, crossing.origin, frozen_origin);
	for ray, index in crossing.rays
	{
		testing.expect_value(t, ray, frozen_rays[index]);
	}
	slice_crossing_test_sample(&f, .Held, raw[4]);
	testing.expect_value(t, f.owner.pending_node, target);
	testing.expect_value(t, f.owner.path.origin, physics.Vector3{frozen_origin.x, frozen_origin.y, frozen_origin.z});
	slice_crossing_test_complete(t, &f, .Held, raw[4], 3);
	if !testing.expect_value(t, f.owner.latest_cut_parent, target)
	{
		return;
	}
	new_cap_triangles: int;
	for child in f.owner.latest_cut_children
	{
		child_node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, child);
		testing.expect_value(t, child_node.geometry, slice_lab.Node_Geometry.Mesh);
		for index: int = 0; index < len(child_node.visual.interior); index += 3
		{
			triangle: [3]rl.Vector2;
			old_plane_distance: f64;
			for corner: int = 0; corner < 3; corner += 1
			{
				position: [3]f32 = child_node.visual.vertices[child_node.visual.interior[index+corner]].position;
				old_plane_distance = max(old_plane_distance, abs(f64(first_plane.normal.x)*f64(position.x)+
					f64(first_plane.normal.y)*f64(position.y)+f64(first_plane.normal.z)*f64(position.z)-first_plane.offset));
				triangle[corner] = slice_path_test_root_pixel(&f, root_offset, exit_pose, {position.x, position.y, position.z});
			}
			if old_plane_distance <= 0.0001
			{
				continue;
			}
			new_cap_triangles += 1;
			nearest: f32 = math.F32_MAX;
			for segment: int = 0; segment+1 < frozen_count; segment += 1
			{
				furthest: f32;
				for pixel in triangle
				{
					furthest = max(furthest, slice_path_test_distance_squared(pixel,
						frozen_pixels[segment], frozen_pixels[segment+1]));
				}
				nearest = min(nearest, furthest);
			}
			testing.expect(t, nearest < 0.01);
		}
	}
	testing.expect(t, new_cap_triangles > 0);
	children = f.owner.latest_cut_children;
	first, second = slice_lab.case_node(f.owner, children[0]), slice_lab.case_node(f.owner, children[1]);
	target = children[0] if first.mass >= second.mass else children[1];
	node = slice_lab.case_node(f.owner, target);
	body, status = physics.body_get(&f.owner.world, node.body);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	testing.expect(t, native_math.vector3_length_squared(body.velocity.linear) > 0);
	body.pose.position = {0, 8, 0};
	if !testing.expect_value(t, physics.body_set_pose(&f.owner.world, node.body, body.pose), physics.Status.Ok)
	{
		return;
	}
	minimum, maximum = {math.F32_MAX, math.F32_MAX}, {-math.F32_MAX, -math.F32_MAX};
	for vertex in node.visual.vertices
	{
		position: [3]f32 = vertex.position;
		pixel: rl.Vector2 = slice_path_test_root_pixel(&f, node.root_offset, body.pose, {position.x, position.y, position.z});
		minimum = {min(minimum.x, pixel.x), min(minimum.y, pixel.y)};
		maximum = {max(maximum.x, pixel.x), max(maximum.y, pixel.y)};
	}
	center = (minimum+maximum)*0.5;
	recut: [5]rl.Vector2 = {{center.x, minimum.y-16}, {center.x+2, minimum.y+(maximum.y-minimum.y)*0.25},
		{center.x-2, center.y}, {center.x+2, maximum.y-(maximum.y-minimum.y)*0.25}, {center.x, maximum.y+16}};
	slice_crossing_test_sample(&f, .Held, {raw[4].x, recut[0].y});
	for pixel in recut
	{
		slice_crossing_test_sample(&f, .Held, pixel);
	}
	slice_crossing_test_complete(t, &f, .Held, recut[len(recut)-1], 4);
	testing.expect_value(t, f.owner.latest_cut_parent, target);
	testing.expect_value(t, f.viewer.slice.state, Slice_Gesture_State.Dragging);
	slice_path_test_engulfed_upper_entry(t);
}

// moving the fragment over its witnessed entry requires clipping from the earlier outside sample
slice_path_test_engulfed_upper_entry :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Convex_Compound), scene.Status.Ok) ||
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
	target: int = f.owner.latest_cut_children[0];
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, target);
	sibling: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, f.owner.latest_cut_children[1]);
	entry_pose: physics.Rigid_Pose = {position={0, 6, 0}, orientation={w=1}};
	if !testing.expect_value(t, physics.body_set_pose(&f.owner.world, node.body, entry_pose), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_pose(&f.owner.world, sibling.body, {position={120, 6, 0}, orientation={w=1}}), physics.Status.Ok)
	{
		return;
	}
	projection: slice_lab.Slice_Crossing_Projection = slice_crossing_projection(f.camera, f.bounds);
	center: rl.Vector2 = slice_crossing_test_pixel(&f, {0, 6, 0});
	left, right: rl.Vector2 = center+{-120, 0}, center+{120, 0};
	work: ^slice_lab.Slice_Crossing_Workspace = &f.viewer.slice.stroke.crossing_work;
	if !testing.expect_value(t, slice_lab.slice_crossing_intervals(node, entry_pose, &projection, left, right, work), slice_lab.Stroke_Status.Ok) ||
		!testing.expect_value(t, len(work.intervals), 1)
	{
		return;
	}
	enter: f32 = left.x+(right.x-left.x)*f32(work.intervals[0].enter);
	exit: f32 = left.x+(right.x-left.x)*f32(work.intervals[0].exit);
	span: f32 = exit-enter;
	recut: [6]rl.Vector2 = {{enter-0.8*span, center.y}, {enter-0.10*span, center.y},
		{enter+0.16*span, center.y}, {enter+0.45*span, center.y-2}, {enter+0.65*span, center.y}, {exit+0.35*span, center.y}};
	for index: int = 0; index < len(recut)-1; index += 1
	{
		slice_crossing_test_sample(&f, .Pressed if index == 0 else .Held, recut[index]);
	}
	crossing: ^slice_lab.Slice_Crossing = &f.viewer.slice.stroke.crossings[target];
	if !testing.expect_value(t, crossing.state, slice_lab.Slice_Crossing_State.Inside) ||
		!testing.expect_value(t, crossing.history_start, 0) ||
		!testing.expect_value(t, crossing.history_entry_segment, 1)
	{
		return;
	}
	pixel_per_world: f32 = slice_crossing_test_pixel(&f, {1, 6, 0}).x-center.x;
	exit_pose: physics.Rigid_Pose = entry_pose;
	exit_pose.position.x -= 0.22*span/pixel_per_world;
	if !testing.expect_value(t, physics.body_set_pose(&f.owner.world, node.body, exit_pose), physics.Status.Ok) ||
		!testing.expect_value(t, slice_lab.slice_crossing_intervals(node, exit_pose, &projection, recut[1], recut[1], work), slice_lab.Stroke_Status.Ok) ||
		!testing.expect_value(t, len(work.intervals), 1)
	{
		return;
	}
	if !testing.expect_value(t, slice_crossings_motion(&f.viewer, recut[4], recut[5]), scene.Status.Ok) ||
		!testing.expect_value(t, f.viewer.slice.stroke.pending_count, 1) ||
		!testing.expect_value(t, f.viewer.slice.stroke.pending_head, target)
	{
		return;
	}
	old_anchor_status: slice_lab.Stroke_Status;
	_, old_anchor_status = slice_lab.slice_crossing_clip_path(node, exit_pose, &projection, f.viewer.slice.stroke.history[1:], 0, work);
	testing.expect_value(t, old_anchor_status, slice_lab.Stroke_Status.No_Crossing);
	testing.expect_value(t, crossing.state, slice_lab.Slice_Crossing_State.Queued);
	testing.expect(t, len(crossing.rays) > 2);
	world_rays: [len(recut)]physics.Vector3;
	if !testing.expect(t, len(crossing.rays) <= len(world_rays))
	{
		return;
	}
	for ray, index in crossing.rays
	{
		world_rays[index] = ray;
	}
	testing.expect_value(t, slice_lab.slice_crossing_normalized_section(node, exit_pose, &projection,
		world_rays[:len(crossing.rays)], work), slice_lab.Stroke_Status.Ok);
	slice_crossings_finish(&f.viewer.slice);
	testing.expect_value(t, len(f.viewer.slice.stroke.history), 0);
	testing.expect_value(t, crossing.state, slice_lab.Slice_Crossing_State.Queued);
	testing.expect_value(t, f.owner.cut_count, 1);
}

@(test)
slice_crossing_curved_swipe_follows_sampled_arc :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Mesh), scene.Status.Ok) ||
		!testing.expect_value(t, slice_crossing_test_isolate(&f, 6), physics.Status.Ok)
	{
		return;
	}
	world_points: [7]rl.Vector3 = {
		{-1.5, 5, 0}, {-0.7, 5.15, 0}, {-0.4, 5.4, 0}, {0, 5.55, 0},
		{0.4, 5.4, 0}, {0.7, 5.15, 0}, {1.5, 5, 0},
	};
	stroke: [7]rl.Vector2;
	for point, index in world_points
	{
		stroke[index] = slice_crossing_test_pixel(&f, point);
		action: Slice_Pointer_Action = .Pressed if index == 0 else .Held;
		slice_crossing_test_sample(&f, action, stroke[index]);
		if index < len(world_points)-1
		{
			testing.expect_value(t, f.owner.cut_count, 0);
			testing.expect_value(t, f.owner.pending_count, 0);
		}
	}
	for frame: int = 0; frame < 16 && f.owner.cut_count == 0; frame += 1
	{
		status: scene.Status = scenarios.session_step(&f.session, {mode=.Live});
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			slice_crossing_test_failure(&f, status);
			return;
		}
	}
	if !testing.expect_value(t, f.owner.cut_count, 1)
	{
		return;
	}
	for child in f.owner.latest_cut_children
	{
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, child);
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&f.owner.world, node.body);
		if !testing.expect_value(t, status, physics.Status.Ok) ||
			!testing.expect(t, len(node.visual.interior) > 0)
		{
			return;
		}
		bending: f32;
		for index: int = 0; index < len(node.visual.interior); index += 3
		{
			triangle: [4]rl.Vector2;
			centroid: physics.Vector3;
			for corner: int = 0; corner < 3; corner += 1
			{
				position: [3]f32 = node.visual.vertices[node.visual.interior[index+corner]].position;
				local: physics.Vector3 = {position.x-node.root_offset.x,
					position.y-node.root_offset.y, position.z-node.root_offset.z};
				world: physics.Vector3 = native_math.vector3_add(body.pose.position,
					native_math.quaternion_transform(local, body.pose.orientation));
				centroid = native_math.vector3_add(centroid, native_math.vector3_scale(world, 1.0/3.0));
				triangle[corner] = slice_crossing_test_pixel(&f, {world.x, world.y, world.z});
				bending = max(bending, slice_path_test_distance_squared(triangle[corner], stroke[0], stroke[len(stroke)-1]));
			}
			triangle[3] = slice_crossing_test_pixel(&f, {centroid.x, centroid.y, centroid.z});
			// each cap triangle belongs to one finite ray sector of the sampled arc
			nearest: f32 = math.F32_MAX;
			for segment: int = 0; segment+1 < len(stroke); segment += 1
			{
				furthest: f32;
				for point in triangle
				{
					furthest = max(furthest, slice_path_test_distance_squared(point, stroke[segment], stroke[segment+1]));
				}
				nearest = min(nearest, furthest);
			}
			testing.expect(t, nearest < 0.01);
		}
		testing.expect(t, bending > 36);
	}
	slice_crossing_test_complete(t, &f, .Held, stroke[len(stroke)-1], 1);
}
