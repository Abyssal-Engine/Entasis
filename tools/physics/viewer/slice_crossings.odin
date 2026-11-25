package physics_viewer

import rl "vendor:raylib"
import gl "vendor:raylib/rlgl"
import physics "entasis:physics"
import slice_lab "entasis_examples:showcases/destruction_slice"
import scene "entasis_tools:physics/scene"

slice_gesture_bytes :: proc(g: ^Slice_Gesture) -> u64
{
	return slice_lab.slice_stroke_bytes(&g.stroke);
}

slice_gesture_destroy :: proc(g: ^Slice_Gesture)
{
	slice_lab.slice_stroke_destroy(&g.stroke);
	g^ = {};
}

slice_crossings_finish :: proc(g: ^Slice_Gesture)
{
	slice_lab.slice_stroke_finish(&g.stroke);
	g.state = .Pending if g.stroke.pending_count > 0 else .Trail;
}

// cancel unfinished motion while retaining completed root-space cut intents
slice_crossings_cancel :: proc(g: ^Slice_Gesture)
{
	slice_lab.slice_stroke_finish(&g.stroke);
	g.state = .Pending if g.stroke.pending_count > 0 else .Idle;
	g.trail_count = 0;
}

slice_crossing_projection :: proc(camera: rl.Camera3D, bounds: rl.Rectangle) -> slice_lab.Slice_Crossing_Projection
{
	return slice_lab.slice_stroke_projection(
		{camera.position.x, camera.position.y, camera.position.z},
		{camera.target.x, camera.target.y, camera.target.z},
		{camera.up.x, camera.up.y, camera.up.z},
		camera.fovy, {bounds.x, bounds.y, bounds.width, bounds.height}, f64(gl.CULL_DISTANCE_NEAR));
}

@(private)
slice_crossing_owner :: proc(v: ^Viewer) -> ^slice_lab.Case
{
	#partial switch owner in v.live.owner
	{
	case ^slice_lab.Case: return owner;
	}
	unreachable();
}

@(private)
slice_stroke_result :: proc(v: ^Viewer, status: slice_lab.Stroke_Status, other, required_peak: u64) -> scene.Status
{
	switch status
	{
	case .Ok: return .Ok;
	case .No_Crossing: return .End;
	case .Invalid_Data: return .Invalid_Data;
	case .Byte_Limit:
		return viewer_budget_failure(v, other+min(required_peak, max(u64)-other), v.budget);
	case .Out_Of_Memory: return .Out_Of_Memory;
	}
	unreachable();
}

slice_crossings_begin :: proc(v: ^Viewer) -> scene.Status
{
	g: ^Slice_Gesture = &v.slice;
	projection: slice_lab.Slice_Crossing_Projection = slice_crossing_projection(g.camera, g.bounds);
	owner: ^slice_lab.Case = slice_crossing_owner(v);
	required_peak: u64;
	other: u64;
	status: slice_lab.Stroke_Status = slice_lab.slice_stroke_begin(
		&g.stroke, owner, &projection, g.end, 0, &required_peak);
	if status == .Byte_Limit
	{
		other = viewer_non_stroke_bytes(v);
		status = slice_lab.slice_stroke_begin(
			&g.stroke, owner, &projection, g.end, v.budget-min(other, v.budget), &required_peak);
	}
	return slice_stroke_result(v, status, other, required_peak);
}

slice_crossings_motion :: proc(v: ^Viewer, start, end: rl.Vector2) -> scene.Status
{
	g: ^Slice_Gesture = &v.slice;
	projection: slice_lab.Slice_Crossing_Projection = slice_crossing_projection(g.camera, g.bounds);
	owner: ^slice_lab.Case = slice_crossing_owner(v);
	motion: slice_lab.Slice_Stroke_Motion;
	required_peak: u64;
	other: u64;
	status: slice_lab.Stroke_Status = slice_lab.slice_stroke_motion(
		&g.stroke, owner, &projection, start, end, &motion, nil, &required_peak);
	if status == .Byte_Limit
	{
		other = viewer_non_stroke_bytes(v);
		allowance: u64 = v.budget-min(other, v.budget);
		status = slice_lab.slice_stroke_motion(
			&g.stroke, owner, &projection, start, end, &motion, &allowance, &required_peak);
	}
	return slice_stroke_result(v, status, other, required_peak);
}

slice_crossings_flush :: proc(v: ^Viewer) -> scene.Status
{
	if v.panes[0].prepare_status != .Ok
	{
		return v.panes[0].prepare_status;
	}
	g: ^Slice_Gesture = &v.slice;
	for g.stroke.pending_count > 0
	{
		target: int;
		origin: physics.Vector3;
		rays: []physics.Vector3;
		target, origin, rays = slice_lab.slice_stroke_pending(&g.stroke);
		previous: scene.Status = g.result;
		previous_submission: Slice_Submission = g.submission;
		submission: Slice_Submission = slice_submit(v, target, origin, rays);
		result: scene.Status = g.result;
		// completed siblings can drain without erasing a rejected path's status
		if previous != .Ok && previous != .End && previous_submission == .Resolved &&
			(result == .Ok || result == .End || submission == .Waiting_For_Case)
		{
			g.result, g.submission = previous, .Resolved;
		}
		if submission == .Waiting_For_Case
		{
			return result;
		}
		slice_lab.slice_stroke_consume(&g.stroke);
		if result == .Budget_Exceeded
		{
			return result;
		}
		if result != .Ok && result != .End
		{
			slice_crossings_cancel(g);
			return result;
		}
	}
	return .Ok;
}
