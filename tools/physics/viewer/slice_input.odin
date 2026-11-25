package physics_viewer

import rl "vendor:raylib"
import physics "entasis:physics"
import slice_lab "entasis_examples:showcases/destruction_slice"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

Slice_Gesture_State :: enum
{
	Idle, Dragging, Pending, Trail,
}

Slice_Pointer_Action :: enum
{
	Up, Pressed, Held, Released,
}

Slice_Submission :: enum
{
	Resolved, Waiting_For_Case,
}

SLICE_TRAIL_LIFETIME :: f32(0.18);

Slice_Trail_Segment :: struct
{
	start, end: rl.Vector2,
	age: f32,
}

Slice_Gesture :: struct
{
	state: Slice_Gesture_State,
	start, end: rl.Vector2,
	camera: rl.Camera3D,
	bounds: rl.Rectangle,
	trail: [32]Slice_Trail_Segment,
	trail_count: int,
	result: scene.Status,
	submission: Slice_Submission,
	demo_ordinal: int,
	stroke: slice_lab.Slice_Stroke,
}

slice_submit :: proc(v: ^Viewer, target: int, origin: physics.Vector3, rays: []physics.Vector3) -> Slice_Submission
{
	v.slice.submission = .Resolved;
	if v.live.state != .Paused && v.live.state != .Running
	{
		v.slice.result = .Invalid_Data;
		return .Resolved;
	}
	owner: ^slice_lab.Case = slice_crossing_owner(v);
	if slice_lab.case_path_admission(owner) != .Ok
	{
		v.slice.result = .Budget_Exceeded;
		v.slice.submission = .Waiting_For_Case;
	}
	else
	{
		held: u64 = viewer_content_bytes(v);
		if held > v.budget
		{
			v.slice.result = viewer_budget_failure(v, held, v.budget);
			return .Resolved;
		}
		admission: slice_lab.Case_Admission;
		v.slice.result = scenarios.session_slice_path(v.live,
			target, {origin.x, origin.y, origin.z}, rays, v.budget-held, &admission);
		if v.slice.result == .Budget_Exceeded && admission.outcome == .Budget_Exceeded
		{
			viewer_budget_failure(v, admission.required, admission.available);
		}
	}
	if (v.slice.result == .Ok || v.slice.submission == .Waiting_For_Case) && v.cursor.playback != .Running
	{
		v.cursor.playback, v.cursor.accumulator = .Running, 0;
	}
	return v.slice.submission;
}

slice_demo_cut :: proc(v: ^Viewer)
{
	if v.panes[0].prepare_status != .Ok
	{
		return;
	}
	v.slice.submission = .Resolved;
	if v.live == nil || (v.live.state != .Paused && v.live.state != .Running)
	{
		v.slice.result = .Invalid_Data;
		return;
	}
	owner: ^slice_lab.Case = slice_crossing_owner(v);
	if slice_lab.case_path_admission(owner) != .Ok
	{
		v.slice.result, v.slice.submission = .Budget_Exceeded, .Waiting_For_Case;
		return;
	}
	held: u64 = viewer_content_bytes(v);
	if held > v.budget
	{
		v.slice.result = viewer_budget_failure(v, held, v.budget);
		return;
	}
	admission: slice_lab.Case_Admission;
	v.slice.result = scenarios.session_slice_demo(v.live, v.slice.demo_ordinal, v.budget-held, &admission);
	if v.slice.result == .Budget_Exceeded && admission.outcome == .Budget_Exceeded
	{
		viewer_budget_failure(v, admission.required, admission.available);
	}
	if v.slice.result == .Ok || v.slice.result == .End
	{
		v.slice.demo_ordinal += 1;
	}
	if v.slice.result == .Ok
	{
		v.cursor.playback, v.cursor.accumulator = .Running, 0;
	}
}

slice_trail_advance :: proc(g: ^Slice_Gesture, elapsed: f32)
{
	count: int;
	for index in 0 ..< g.trail_count
	{
		segment: Slice_Trail_Segment = g.trail[index];
		segment.age += elapsed;
		if segment.age < SLICE_TRAIL_LIFETIME
		{
			g.trail[count] = segment;
			count += 1;
		}
	}
	g.trail_count = count;
	if g.state == .Trail && count == 0
	{
		g.state = .Idle;
	}
}

// complete a visible traversal before publishing its frozen target and sampled path
slice_gesture_sample :: proc(
	v: ^Viewer, action: Slice_Pointer_Action, position: rl.Vector2,
	camera: rl.Camera3D, bounds: rl.Rectangle, view: scene.Availability,
)
{
	g: ^Slice_Gesture = &v.slice;
	if view == .Unavailable
	{
		if g.state == .Dragging || g.trail_count != 0
		{
			slice_crossings_cancel(g);
		}
		return;
	}
	if action == .Pressed
	{
		g.state, g.start, g.end = .Dragging, position, position;
		g.camera, g.bounds = camera, bounds;
		g.trail_count, g.result, g.submission = 0, .Ok, .Resolved;
		g.result = slice_crossings_begin(v);
		if g.result != .Ok
		{
			slice_crossings_cancel(g);
		}
		return;
	}
	if g.state != .Dragging && g.state != .Pending
	{
		return;
	}
	// a view change invalidates unfinished screen-space traversal
	if g.camera != camera || g.bounds != bounds
	{
		slice_crossings_cancel(g);
		slice_crossings_flush(v);
		return;
	}
	flushed: scene.Status = slice_crossings_flush(v);
	if g.state == .Dragging
	{
		if g.end != position
		{
			if g.trail_count == len(g.trail)
			{
				for index in 1 ..< g.trail_count
				{
					g.trail[index-1] = g.trail[index];
				}
				g.trail_count -= 1;
			}
			g.trail[g.trail_count] = {start=g.end, end=position};
			g.trail_count += 1;
		}
		g.start = g.end;
		g.end = position;
		status: scene.Status = slice_crossings_motion(v, g.start, g.end);
		if status != .Ok
		{
			g.result, g.submission = status, .Resolved;
			slice_crossings_cancel(g);
			return;
		}
		if flushed == .Ok
		{
			slice_crossings_flush(v);
		}
	}
	if g.state == .Dragging && (action == .Released || action == .Up)
	{
		slice_crossings_finish(g);
	}
	if g.state == .Pending && g.stroke.pending_count == 0
	{
		g.state = .Trail;
	}
}

slice_input :: proc(v: ^Viewer)
{
	g: ^Slice_Gesture = &v.slice;
	slice_trail_advance(g, rl.GetFrameTime());
	if slice_showcase(v) == .Unavailable || v.mode != .Live || v.live.recipe.input != .Live
	{
		slice_crossings_cancel(g);
		return;
	}
	if g.submission == .Waiting_For_Case && g.stroke.pending_count == 0 &&
		slice_lab.case_path_admission(slice_crossing_owner(v)) == .Ok
	{
		g.result, g.submission = .Ok, .Resolved;
	}
	if !rl.IsWindowFocused() || v.ui.input != .Scene || v.ui.drag != .None ||
		rl.IsKeyDown(.LEFT_ALT) || rl.IsKeyDown(.RIGHT_ALT)
	{
		if g.state == .Dragging || g.state == .Pending
		{
			slice_crossings_cancel(g);
		}
		return;
	}
	action: Slice_Pointer_Action = .Up;
	if rl.IsMouseButtonPressed(.LEFT)
	{
		action = .Pressed;
	}
	else if rl.IsMouseButtonDown(.LEFT)
	{
		action = .Held;
	}
	else if rl.IsMouseButtonReleased(.LEFT)
	{
		action = .Released;
	}
	slice_gesture_sample(v, action, rl.GetMousePosition(), camera_value(v.panes[0].camera), v.ui.images[0], viewport_positional_ready(v));
}
