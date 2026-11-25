package destruction_slice

import physics "entasis:physics"
import entasis_math "entasis:math"

Stroke_Status :: enum
{
	Ok,
	No_Crossing,
	Invalid_Data,
	Byte_Limit,
	Out_Of_Memory,
}

Slice_Stroke :: struct
{
	history: [dynamic]physics.Vector3,
	crossings: [dynamic]Slice_Crossing,
	crossing_work: Slice_Crossing_Workspace,
	pending_head, pending_tail, pending_count: int,
}

Slice_Stroke_Motion_Phase :: enum
{
	Begin, Scan_Candidates, Reserve_Rays,
}

Slice_Stroke_Motion :: struct
{
	phase: Slice_Stroke_Motion_Phase,
	candidate, previous_history: int,
	completed_head, completed_tail, completed_count: int,
	pose: physics.Rigid_Pose,
	interval: Slice_Crossing_Path_Interval,
}

Slice_Crossing_State :: enum
{
	Blocked,
	Ready,
	Inside,
	Queued,
}

// node indices remain stable across native handle reuse and descendant publication
Slice_Crossing :: struct
{
	state: Slice_Crossing_State,
	origin: physics.Vector3,
	rays: [dynamic]physics.Vector3,
	bounds: [2]physics.Vector3,
	completion: f64,
	next: int,
	history_start, history_entry_segment: int,
}

slice_stroke_bytes :: proc(g: ^Slice_Stroke) -> u64
{
	bytes: u64 = u64(cap(g.crossings))*size_of(Slice_Crossing)+slice_crossing_workspace_bytes(&g.crossing_work)+
		u64(cap(g.history))*size_of(physics.Vector3);
	for crossing in g.crossings
	{
		bytes += u64(cap(crossing.rays))*size_of(physics.Vector3);
	}
	return bytes;
}

slice_stroke_destroy :: proc(g: ^Slice_Stroke)
{
	for &crossing in g.crossings
	{
		delete(crossing.rays);
	}
	delete(g.crossings);
	delete(g.history);
	slice_crossing_workspace_destroy(&g.crossing_work);
	g^ = {};
}

slice_stroke_finish :: proc(g: ^Slice_Stroke)
{
	for &crossing in g.crossings
	{
		crossing.history_start, crossing.history_entry_segment = -1, -1;
		if crossing.state != .Queued
		{
			crossing.state = .Blocked;
			clear(&crossing.rays);
		}
	}
	clear(&g.history);
}

// return the new peak with the existing backing retained across reserve
@(private="file")
slice_stroke_admit :: proc(held, growth, budget: u64, required_peak: ^u64) -> Stroke_Status
{
	peak: u64 = held+min(growth, max(u64)-held);
	if peak > budget
	{
		required_peak^ = peak;
		return .Byte_Limit;
	}
	return .Ok;
}

// reserve by actual published geometry before processing any pointer movement
@(private="file")
slice_crossings_prepare :: proc(
	g: ^Slice_Stroke, owner: ^Case, budget: u64, required_peak: ^u64,
) -> (result: Stroke_Status)
{
	if owner.node_count == len(g.crossings)
	{
		return .Ok;
	}
	if owner.node_count > cap(g.crossings)
	{
		maximum: int = max(int)/size_of(Slice_Crossing);
		if owner.node_count > maximum
		{
			required_peak^ = max(u64);
			return .Byte_Limit;
		}
		capacity: int = max(owner.node_count, max(16, min(maximum, cap(g.crossings)*2)));
		status: Stroke_Status = slice_stroke_admit(slice_stroke_bytes(g),
			u64(capacity)*size_of(Slice_Crossing), budget, required_peak);
		if status != .Ok
		{
			return status;
		}
		if reserve(&g.crossings, capacity) != nil
		{
			return .Out_Of_Memory;
		}
	}
	previous: int = len(g.crossings);
	resize(&g.crossings, owner.node_count);
	defer
	{
		if result != .Ok
		{
			resize(&g.crossings, previous);
		}
	}
	triangles: int;
	for &crossing, offset in g.crossings[previous:]
	{
		crossing = {state=.Blocked, next=-1, history_start=-1, history_entry_segment=-1};
		node: ^Fracture_Node = case_node(owner, previous+offset);
		if node.state != .Live
		{
			continue;
		}
		crossing.bounds = slice_crossing_visual_bounds(node);
		triangles = max(triangles, slice_crossing_triangle_count(node));
	}
	if 4*triangles <= cap(g.crossing_work.events) && max(1, 2*triangles) <= cap(g.crossing_work.intervals)
	{
		return .Ok;
	}
	held: u64 = slice_stroke_bytes(g)-slice_crossing_workspace_bytes(&g.crossing_work);
	workspace_peak: u64;
	status: Stroke_Status = slice_crossing_workspace_reserve(
		&g.crossing_work, triangles, budget-min(held, budget), &workspace_peak);
	if status == .Byte_Limit
	{
		required_peak^ = held+min(workspace_peak, max(u64)-held);
	}
	return status;
}

slice_stroke_begin :: proc(
	g: ^Slice_Stroke, owner: ^Case, projection: ^Slice_Crossing_Projection, pixel: [2]f32,
	budget: u64, required_peak: ^u64,
) -> Stroke_Status
{
	status: Stroke_Status = slice_crossings_prepare(g, owner, budget, required_peak);
	if status != .Ok
	{
		return status;
	}
	clear(&g.history);
	status = slice_gesture_history_append(g, slice_stroke_ray(projection, pixel), budget, required_peak);
	if status != .Ok
	{
		return status;
	}
	for index: int = 0; index < owner.node_count; index += 1
	{
		crossing: ^Slice_Crossing = &g.crossings[index];
		if crossing.state == .Queued
		{
			continue;
		}
		crossing.state = .Blocked;
		crossing.history_start, crossing.history_entry_segment = -1, -1;
		clear(&crossing.rays);
		node: ^Fracture_Node = case_node(owner, index);
		if node.state != .Live
		{
			continue;
		}
		body: physics.Body_State;
		native_status: physics.Status;
		body, native_status = physics.body_get(&owner.world, node.body);
		if native_status != .Ok
		{
			return .Invalid_Data;
		}
		status = slice_crossing_candidate_intervals(node, crossing.bounds, body.pose,
			projection, pixel, pixel, &g.crossing_work);
		if status != .Ok
		{
			return status;
		}
		if len(g.crossing_work.intervals) == 0
		{
			crossing.state = .Ready;
			crossing.history_start = 0;
		}
	}
	return .Ok;
}

// tooling paths retain geometric growth capacity until the gesture owner is destroyed
@(private="file")
slice_gesture_history_append :: proc(
	g: ^Slice_Stroke, ray: physics.Vector3, budget: u64, required_peak: ^u64,
) -> Stroke_Status
{
	if len(g.history) > 0 && g.history[len(g.history)-1] == ray
	{
		return .Ok;
	}
	if len(g.history) == cap(g.history)
	{
		maximum: int = max(int)/size_of(physics.Vector3);
		if len(g.history) == maximum
		{
			required_peak^ = max(u64);
			return .Byte_Limit;
		}
		capacity: int = max(8, cap(g.history)*2 if cap(g.history) <= maximum/2 else maximum);
		admission: Stroke_Status = slice_stroke_admit(slice_stroke_bytes(g),
			u64(capacity)*size_of(physics.Vector3), budget, required_peak);
		if admission != .Ok
		{
			return admission;
		}
		if reserve(&g.history, capacity) != nil
		{
			return .Out_Of_Memory;
		}
	}
	append(&g.history, ray);
	return .Ok;
}

// freeze completed pointer intent before any queued native work or physics movement
@(private="file")
slice_crossing_complete :: proc(
	g: ^Slice_Stroke, node: ^Fracture_Node, pose: physics.Rigid_Pose, projection: ^Slice_Crossing_Projection,
	crossing: ^Slice_Crossing, interval: Slice_Crossing_Path_Interval, budget: u64, required_peak: ^u64,
) -> Stroke_Status
{
	count: int = interval.last-interval.first+1;
	if count > cap(crossing.rays)
	{
		maximum: int = max(int)/size_of(physics.Vector3);
		capacity: int = max(count, max(8, cap(crossing.rays)*2 if cap(crossing.rays) <= maximum/2 else maximum));
		admission: Stroke_Status = slice_stroke_admit(slice_stroke_bytes(g),
			u64(capacity)*size_of(physics.Vector3), budget, required_peak);
		if admission != .Ok
		{
			return admission;
		}
		if reserve(&crossing.rays, capacity) != nil
		{
			return .Out_Of_Memory;
		}
	}
	crossing.completion = interval.completion if interval.last == len(g.history)-1 else 0;
	resize(&crossing.rays, count);
	for ray, index in g.history[interval.first:interval.last+1]
	{
		crossing.rays[index] = ray;
	}
	for pixel, index in ([2][2]f64{interval.start, interval.end})
	{
		crossing.rays[0 if index == 0 else count-1] = slice_stroke_ray(projection, {f32(pixel.x), f32(pixel.y)});
	}
	slice_crossing_reduce_path(crossing.rays[:], projection);
	count = 0;
	for ray in crossing.rays
	{
		if ray != (physics.Vector3{})
		{
			crossing.rays[count] = ray;
			count += 1;
		}
	}
	resize(&crossing.rays, count);
	status: Stroke_Status = slice_crossing_normalized_section(node, pose, projection, crossing.rays[:], &g.crossing_work);
	if status != .Ok
	{
		return status;
	}
	inverse: physics.Quaternion = entasis_math.quaternion_conjugate(pose.orientation);
	crossing.origin = entasis_math.vector3_add(node.root_offset,
		entasis_math.quaternion_transform(entasis_math.vector3_subtract(crossing.origin, pose.position), inverse));
	for &ray in crossing.rays
	{
		ray = entasis_math.quaternion_transform(ray, inverse);
	}
	return .Ok;
}

@(private="file")
slice_crossing_sample :: proc(
	g: ^Slice_Stroke, owner: ^Case, node: ^Fracture_Node, crossing: ^Slice_Crossing,
	projection: ^Slice_Crossing_Projection, start, end: [2]f32, previous_index, current_index: int,
) -> (physics.Rigid_Pose, Stroke_Status)
{
	if crossing.state == .Queued
	{
		return {}, .No_Crossing;
	}
	if node.state != .Live
	{
		crossing.state = .Blocked;
		crossing.history_start, crossing.history_entry_segment = -1, -1;
		return {}, .No_Crossing;
	}
	if start == end && crossing.state == .Ready
	{
		return {}, .No_Crossing;
	}
	body: physics.Body_State;
	native_status: physics.Status;
	body, native_status = physics.body_get(&owner.world, node.body);
	if native_status != .Ok
	{
		return {}, .Invalid_Data;
	}
	status: Stroke_Status = slice_crossing_candidate_intervals(node, crossing.bounds, body.pose,
		projection, start, end, &g.crossing_work);
	if status != .Ok
	{
		return {}, status;
	}
	intervals: []Slice_Crossing_Interval = g.crossing_work.intervals[:];
	if crossing.state == .Blocked
	{
		if len(intervals) == 0 || intervals[len(intervals)-1].exit < 1
		{
			crossing.state = .Ready;
			crossing.history_start = current_index;
			crossing.history_entry_segment = -1;
		}
		return {}, .No_Crossing;
	}
	if crossing.state == .Ready
	{
		if len(intervals) == 0
		{
			return {}, .No_Crossing;
		}
		if intervals[0].enter <= 0
		{
			crossing.state = .Blocked if intervals[len(intervals)-1].exit >= 1 else .Ready;
			crossing.history_start = current_index if crossing.state == .Ready else -1;
			crossing.history_entry_segment = -1;
			return {}, .No_Crossing;
		}
		clear(&crossing.rays);
		crossing.origin = {f32(projection.origin.x), f32(projection.origin.y), f32(projection.origin.z)};
		crossing.history_entry_segment = previous_index;
		crossing.state = .Inside;
	}
	if len(intervals) > 0 && intervals[len(intervals)-1].exit >= 1
	{
		return {}, .No_Crossing;
	}
	return body.pose, .Ok;
}

// retain the current sample when a reserve needs the caller's byte allowance.
// complete the sample's exit order before appending to older pending crossings
slice_stroke_motion :: proc(
	g: ^Slice_Stroke, owner: ^Case, projection: ^Slice_Crossing_Projection, start, end: [2]f32,
	motion: ^Slice_Stroke_Motion, budget: ^u64, required_peak: ^u64,
) -> (result: Stroke_Status)
{
	allowance: u64 = budget^ if budget != nil else 0;
	status: Stroke_Status;
	if motion.phase == .Begin
	{
		status = slice_crossings_prepare(g, owner, allowance, required_peak);
		if status != .Ok
		{
			return status;
		}
		motion.previous_history = len(g.history)-1;
		status = slice_gesture_history_append(g, slice_stroke_ray(projection, end), allowance, required_peak);
		if status != .Ok
		{
			return status;
		}
		motion.phase = .Scan_Candidates;
		motion.completed_head, motion.completed_tail = -1, -1;
	}
	current_index: int = len(g.history)-1;
	defer
	{
		if motion.completed_count > 0 && (result != .Byte_Limit || budget != nil)
		{
			if g.pending_count > 0
			{
				g.crossings[g.pending_tail].next = motion.completed_head;
			}
			else
			{
				g.pending_head = motion.completed_head;
			}
			g.pending_tail = motion.completed_tail;
			g.pending_count += motion.completed_count;
		}
	}
	for index: int = motion.candidate; index < owner.node_count; index += 1
	{
		crossing: ^Slice_Crossing = &g.crossings[index];
		node: ^Fracture_Node = case_node(owner, index);
		pose: physics.Rigid_Pose;
		interval: Slice_Crossing_Path_Interval;
		if motion.phase == .Reserve_Rays
		{
			pose, interval, status = motion.pose, motion.interval, .Ok;
			motion.phase = .Scan_Candidates;
		}
		else
		{
			pose, status = slice_crossing_sample(g, owner, node, crossing,
				projection, start, end, motion.previous_history, current_index);
			if status == .No_Crossing
			{
				continue;
			}
			if status != .Ok
			{
				return status;
			}
			interval, status = slice_crossing_clip_path(node, pose, projection,
				g.history[crossing.history_start:], crossing.history_entry_segment-crossing.history_start, &g.crossing_work);
			if status == .Ok
			{
				interval.first += crossing.history_start;
				interval.last += crossing.history_start;
			}
		}
		if status == .Ok
		{
			status = slice_crossing_complete(g, node, pose, projection, crossing, interval, allowance, required_peak);
			if status == .Byte_Limit && budget == nil
			{
				motion.phase, motion.candidate = .Reserve_Rays, index;
				motion.pose, motion.interval = pose, interval;
			}
		}
		if status == .No_Crossing
		{
			crossing.state = .Ready;
			crossing.history_start, crossing.history_entry_segment = current_index, -1;
			clear(&crossing.rays);
			continue;
		}
		if status != .Ok
		{
			return status;
		}
		crossing.state, crossing.next = .Queued, -1;
		crossing.history_start, crossing.history_entry_segment = -1, -1;
		previous, cursor: int = -1, motion.completed_head;
		for cursor >= 0 && g.crossings[cursor].completion <= crossing.completion
		{
			previous, cursor = cursor, g.crossings[cursor].next;
		}
		crossing.next = cursor;
		if previous < 0
		{
			motion.completed_head = index;
		}
		else
		{
			g.crossings[previous].next = index;
		}
		if cursor < 0
		{
			motion.completed_tail = index;
		}
		motion.completed_count += 1;
	}
	return .Ok;
}

// the caller borrows the oldest completed path while attempting native submission
slice_stroke_pending :: proc(g: ^Slice_Stroke) -> (target: int, origin: physics.Vector3, rays: []physics.Vector3)
{
	target = g.pending_head;
	crossing: ^Slice_Crossing = &g.crossings[target];
	return target, crossing.origin, crossing.rays[:];
}

slice_stroke_consume :: proc(g: ^Slice_Stroke)
{
	crossing: ^Slice_Crossing = &g.crossings[g.pending_head];
	g.pending_head = crossing.next;
	g.pending_count -= 1;
	crossing.state, crossing.next = .Blocked, -1;
	crossing.history_start, crossing.history_entry_segment = -1, -1;
	clear(&crossing.rays);
}
