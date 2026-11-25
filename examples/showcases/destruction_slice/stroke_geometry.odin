package destruction_slice

import "core:math"
import "core:math/linalg"
import "core:slice"
import physics "entasis:physics"
import entasis_math "entasis:math"

Slice_Crossing_Interval :: struct
{
	enter, exit: f64,
}

Slice_Crossing_Event :: struct
{
	t: f64,
	left, right: i32,
}

Slice_Crossing_Workspace :: struct
{
	events: [dynamic]Slice_Crossing_Event,
	intervals: [dynamic]Slice_Crossing_Interval,
}

Slice_Crossing_Projection :: struct
{
	origin, right, up, forward: [3]f64,
	center: [2]f64,
	focal, near: f64,
	viewport: [4]f32,
	half_height: f32,
}

Slice_Crossing_Side :: enum
{
	Left, Right,
}

Slice_Crossing_Sides :: bit_set[Slice_Crossing_Side; u8];

Slice_Crossing_Candidate :: enum
{
	Disjoint, Possible,
}

Slice_Crossing_Path_Interval :: struct
{
	first, last: int,
	start, end: [2]f64,
	completion: f64,
}

slice_crossing_workspace_bytes :: proc(work: ^Slice_Crossing_Workspace) -> u64
{
	return u64(cap(work.events))*size_of(Slice_Crossing_Event)+
		u64(cap(work.intervals))*size_of(Slice_Crossing_Interval);
}

slice_crossing_workspace_destroy :: proc(work: ^Slice_Crossing_Workspace)
{
	delete(work.events);
	delete(work.intervals);
	work^ = {};
}

// one near-clipped triangle produces at most two projected triangles
@(private)
slice_crossing_workspace_reserve :: proc(
	work: ^Slice_Crossing_Workspace, triangles: int, budget: u64 = max(u64), required_peak: ^u64 = nil,
) -> Stroke_Status
{
	if triangles < 0 || triangles > max(int)/4
	{
		return .Invalid_Data;
	}
	events: int = cap(work.events);
	intervals: int = cap(work.intervals);
	if events < 4*triangles
	{
		events = max(4*triangles, 64, events*2 if events <= max(int)/2 else max(int));
	}
	if intervals < max(1, 2*triangles)
	{
		intervals = max(1, 2*triangles, 32, intervals*2 if intervals <= max(int)/2 else max(int));
	}
	if events > max(int)/size_of(Slice_Crossing_Event) || intervals > max(int)/size_of(Slice_Crossing_Interval)
	{
		if required_peak != nil
		{
			required_peak^ = max(u64);
		}
		return .Byte_Limit;
	}
	event_bytes: u64 = u64(events)*size_of(Slice_Crossing_Event);
	interval_bytes: u64 = u64(intervals)*size_of(Slice_Crossing_Interval);
	peak: u64 = event_bytes+interval_bytes;
	if events != cap(work.events)
	{
		peak = max(peak, slice_crossing_workspace_bytes(work)+event_bytes);
	}
	if intervals != cap(work.intervals)
	{
		intermediate: u64 = event_bytes+u64(cap(work.intervals))*size_of(Slice_Crossing_Interval);
		peak = max(peak, intermediate+interval_bytes);
	}
	if peak > budget
	{
		if required_peak != nil
		{
			required_peak^ = peak;
		}
		return .Byte_Limit;
	}
	if events != cap(work.events) && reserve(&work.events, events) != nil
	{
		return .Out_Of_Memory;
	}
	if intervals != cap(work.intervals) && reserve(&work.intervals, intervals) != nil
	{
		return .Out_Of_Memory;
	}
	return .Ok;
}

slice_stroke_projection :: proc "contextless" (
	origin, target, camera_up: physics.Vector3, fovy: f32, viewport: [4]f32, near: f64,
) -> Slice_Crossing_Projection
{
	forward: [3]f32 = linalg.normalize0([3]f32{target.x, target.y, target.z}-[3]f32{origin.x, origin.y, origin.z});
	right: [3]f32 = linalg.normalize0(linalg.cross(forward, [3]f32{camera_up.x, camera_up.y, camera_up.z}));
	up: [3]f32 = linalg.cross(right, forward);
	height: f32 = math.tan(fovy*f32(math.PI/360));
	return {
		origin={f64(origin.x), f64(origin.y), f64(origin.z)},
		right={f64(right.x), f64(right.y), f64(right.z)},
		up={f64(up.x), f64(up.y), f64(up.z)},
		forward={f64(forward.x), f64(forward.y), f64(forward.z)},
		center={f64(viewport[0])+f64(viewport[2])/2, f64(viewport[1])+f64(viewport[3])/2},
		focal=f64(viewport[3])/(2*f64(height)), near=near, viewport=viewport, half_height=height,
	};
}

slice_stroke_ray :: proc "contextless" (projection: ^Slice_Crossing_Projection, pixel: [2]f32) -> physics.Vector3
{
	bounds: [4]f32 = projection.viewport;
	local: [2]f32 = pixel-[2]f32{bounds[0], bounds[1]};
	forward: [3]f32 = {f32(projection.forward.x), f32(projection.forward.y), f32(projection.forward.z)};
	right: [3]f32 = {f32(projection.right.x), f32(projection.right.y), f32(projection.right.z)};
	up: [3]f32 = {f32(projection.up.x), f32(projection.up.y), f32(projection.up.z)};
	ray: [3]f32 = linalg.normalize0(forward+right*((2*local.x/bounds[2]-1)*projection.half_height*bounds[2]/bounds[3])+
		up*((1-2*local.y/bounds[3])*projection.half_height));
	return {ray.x, ray.y, ray.z};
}

@(private)
slice_crossing_triangle_count :: proc(node: ^Fracture_Node) -> int
{
	if node.geometry != .Hull
	{
		return (len(node.visual.exterior)+len(node.visual.interior))/3;
	}
	return int(node.source.hull.face_vertex_indices.length)-2*int(node.source.hull.face_start_indices.length);
}

// these bounds are derived once in the immutable original-root coordinate system
slice_crossing_visual_bounds :: proc(node: ^Fracture_Node) -> [2]physics.Vector3
{
	bounds: [2]physics.Vector3 = {{max(f32), max(f32), max(f32)}, {-max(f32), -max(f32), -max(f32)}};
	if node.geometry == .Hull
	{
		hull: ^physics.Convex_Hull = &node.source.hull;
		for index: int = 0; index < int(hull.point_count); index += 1
		{
			point: physics.Vector3 = entasis_math.vector3_add(physics.convex_hull_get_point(hull, index), node.root_offset);
			bounds[0] = {min(bounds[0].x, point.x), min(bounds[0].y, point.y), min(bounds[0].z, point.z)};
			bounds[1] = {max(bounds[1].x, point.x), max(bounds[1].y, point.y), max(bounds[1].z, point.z)};
		}
	}
	else
	{
		for vertex in node.visual.vertices
		{
			point: [3]f32 = vertex.position;
			bounds[0] = {min(bounds[0].x, point.x), min(bounds[0].y, point.y), min(bounds[0].z, point.z)};
			bounds[1] = {max(bounds[1].x, point.x), max(bounds[1].y, point.y), max(bounds[1].z, point.z)};
		}
	}
	return bounds;
}

// a near-plane crossing has no finite rejecting rectangle
@(private="file")
slice_crossing_bound_candidate :: proc(bounds: [2]physics.Vector3, root_offset: physics.Vector3,
	pose: physics.Rigid_Pose, projection: ^Slice_Crossing_Projection, start, end: [2]f32) -> Slice_Crossing_Candidate
{
	minimum: [2]f64 = {max(f64), max(f64)};
	maximum: [2]f64 = {-max(f64), -max(f64)};
	for corner: int = 0; corner < 8; corner += 1
	{
		point: physics.Vector3 = {
			bounds[corner&1].x-root_offset.x,
			bounds[(corner>>1)&1].y-root_offset.y,
			bounds[(corner>>2)&1].z-root_offset.z,
		};
		camera: [3]f64 = slice_crossing_camera_point(point, pose, projection);
		if camera.z <= projection.near
		{
			return .Possible;
		}
		pixel: [2]f64 = projection.center+[2]f64{camera.x, -camera.y}*(projection.focal/camera.z);
		minimum = {min(minimum.x, pixel.x), min(minimum.y, pixel.y)};
		maximum = {max(maximum.x, pixel.x), max(maximum.y, pixel.y)};
	}
	// one screen pixel conservatively covers f32 transform/projection rounding
	if f64(max(start.x, end.x)) < minimum.x-1 || f64(min(start.x, end.x)) > maximum.x+1 ||
		f64(max(start.y, end.y)) < minimum.y-1 || f64(min(start.y, end.y)) > maximum.y+1
	{
		return .Disjoint;
	}
	return .Possible;
}

@(private)
slice_crossing_candidate_intervals :: proc(node: ^Fracture_Node,
	bounds: [2]physics.Vector3, pose: physics.Rigid_Pose, projection: ^Slice_Crossing_Projection,
	start, end: [2]f32, work: ^Slice_Crossing_Workspace) -> Stroke_Status
{
	if slice_crossing_bound_candidate(bounds, node.root_offset, pose, projection, start, end) == .Disjoint
	{
		clear(&work.events);
		clear(&work.intervals);
		return .Ok;
	}
	return slice_crossing_intervals(node, pose, projection, start, end, work);
}

@(private="file")
slice_crossing_camera_point :: proc(point: physics.Vector3, pose: physics.Rigid_Pose, projection: ^Slice_Crossing_Projection) -> [3]f64
{
	world: physics.Vector3 = entasis_math.vector3_add(entasis_math.quaternion_transform(point, pose.orientation), pose.position);
	delta: [3]f64 = {f64(world.x)-projection.origin.x, f64(world.y)-projection.origin.y, f64(world.z)-projection.origin.z};
	return {
		delta.x*projection.right.x+delta.y*projection.right.y+delta.z*projection.right.z,
		delta.x*projection.up.x+delta.y*projection.up.y+delta.z*projection.up.z,
		delta.x*projection.forward.x+delta.y*projection.forward.y+delta.z*projection.forward.z,
	};
}

// canonical edge arithmetic makes adjoining triangles agree at shared crossings
@(private="file")
slice_crossing_edge :: proc(a, b, point: [2]f64) -> f64
{
	return (b.x-a.x)*(point.y-a.y)-(b.y-a.y)*(point.x-a.x);
}

@(private="file")
slice_crossing_triangle_events :: proc(triangle: [3][2]f64, start, end: [2]f64, work: ^Slice_Crossing_Workspace)
{
	if slice_crossing_edge(triangle[0], triangle[1], triangle[2]) == 0
	{
		return;
	}
	interval: Slice_Crossing_Interval = {0, 1};
	sides: Slice_Crossing_Sides = {.Left, .Right};
	for edge: int = 0; edge < 3; edge += 1
	{
		a, b: [2]f64 = triangle[edge], triangle[(edge+1)%3];
		third: [2]f64 = triangle[(edge+2)%3];
		if b.x < a.x || (b.x == a.x && b.y < a.y)
		{
			a, b = b, a;
		}
		d0: f64 = slice_crossing_edge(a, b, start);
		d1: f64 = slice_crossing_edge(a, b, end);
		if slice_crossing_edge(a, b, third) < 0
		{
			d0, d1 = -d0, -d1;
		}
		if d0 < 0 && d1 < 0
		{
			return;
		}
		if d0 < 0
		{
			interval.enter = max(interval.enter, d0/(d0-d1));
		}
		else if d1 < 0
		{
			interval.exit = min(interval.exit, d0/(d0-d1));
		}
		else if d0 == 0 && d1 == 0 && start != end
		{
			sides = {.Left} if slice_crossing_edge(start, end, third) > 0 else {.Right};
		}
	}
	if interval.enter >= interval.exit
	{
		return;
	}
	if start == end
	{
		if len(work.intervals) == 0
		{
			append(&work.intervals, interval);
		}
		return;
	}
	left: i32 = 1 if .Left in sides else 0;
	right: i32 = 1 if .Right in sides else 0;
	append(&work.events, Slice_Crossing_Event{interval.enter, left, right}, Slice_Crossing_Event{interval.exit, -left, -right});
}

@(private="file")
slice_crossing_projected_triangle :: proc(triangle: [3][3]f64, projection: ^Slice_Crossing_Projection, start, end: [2]f64, work: ^Slice_Crossing_Workspace)
{
	clipped: [4][3]f64;
	count: int;
	for edge: int = 0; edge < 3; edge += 1
	{
		a, b: [3]f64 = triangle[edge], triangle[(edge+1)%3];
		if a.z >= projection.near
		{
			clipped[count], count = a, count+1;
		}
		if (a.z < projection.near && b.z > projection.near) || (b.z < projection.near && a.z > projection.near)
		{
			if a.z > b.z
			{
				a, b = b, a;
			}
			point: [3]f64 = a+(b-a)*((projection.near-a.z)/(b.z-a.z));
			point.z = projection.near;
			clipped[count], count = point, count+1;
		}
	}
	if count < 3
	{
		return;
	}
	projected: [4][2]f64;
	for point, index in clipped[:count]
	{
		projected[index] = projection.center+[2]f64{point.x, -point.y}*(projection.focal/point.z);
	}
	for index: int = 1; index+1 < count; index += 1
	{
		slice_crossing_triangle_events({projected[0], projected[index], projected[index+1]}, start, end, work);
	}
}

@(private="file")
slice_crossing_event_order :: proc(a, b: Slice_Crossing_Event) -> slice.Ordering
{
	return slice.cmp(a.t, b.t);
}

// coverage on both sides admits internal mesh seams and rejects outer tangencies
@(private="file")
slice_crossing_events_union :: proc(work: ^Slice_Crossing_Workspace)
{
	slice.sort_by_cmp(work.events[:], slice_crossing_event_order);
	left, right: i32;
	previous: f64;
	index: int;
	for index < len(work.events)
	{
		t: f64 = work.events[index].t;
		if previous < t && left > 0 && right > 0
		{
			last: int = len(work.intervals)-1;
			if last >= 0 && work.intervals[last].exit == previous
			{
				work.intervals[last].exit = t;
			}
			else
			{
				append(&work.intervals, Slice_Crossing_Interval{previous, t});
			}
		}
		for index < len(work.events) && work.events[index].t == t
		{
			left += work.events[index].left;
			right += work.events[index].right;
			index += 1;
		}
		previous = t;
	}
}

// visual vertices remain in their original root frame across every recut
slice_crossing_intervals :: proc(
	node: ^Fracture_Node, body_pose: physics.Rigid_Pose,
	projection: ^Slice_Crossing_Projection, start, end: [2]f32, work: ^Slice_Crossing_Workspace,
	budget: u64 = max(u64), required_peak: ^u64 = nil,
) -> Stroke_Status
{
	return slice_crossing_pixel_intervals(node, body_pose, projection,
		{f64(start.x), f64(start.y)}, {f64(end.x), f64(end.y)}, work, budget, required_peak);
}

@(private="file")
slice_crossing_pixel_intervals :: proc(
	node: ^Fracture_Node, body_pose: physics.Rigid_Pose,
	projection: ^Slice_Crossing_Projection, start, end: [2]f64, work: ^Slice_Crossing_Workspace,
	budget: u64 = max(u64), required_peak: ^u64 = nil,
) -> Stroke_Status
{
	clear(&work.events);
	clear(&work.intervals);
	status: Stroke_Status = slice_crossing_workspace_reserve(work, slice_crossing_triangle_count(node), budget, required_peak);
	if status != .Ok
	{
		return status;
	}
	if node.geometry == .Hull
	{
		hull: ^physics.Convex_Hull = &node.source.hull;
		for face: int = 0; face < int(hull.face_start_indices.length); face += 1
		{
			first: int = int(hull.face_start_indices.memory[face]);
			last: int = int(hull.face_start_indices.memory[face+1]) if face+1 < int(hull.face_start_indices.length) else int(hull.face_vertex_indices.length);
			for index: int = first+1; index+1 < last; index += 1
			{
				triangle: [3][3]f64;
				for slot, corner in ([3]int{first, index, index+1})
				{
					point: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[slot]));
					triangle[corner] = slice_crossing_camera_point(point, body_pose, projection);
				}
				slice_crossing_projected_triangle(triangle, projection, start, end, work);
			}
		}
	}
	else
	{
		for indices in ([2][]u32{node.visual.exterior, node.visual.interior})
		{
			for index: int = 0; index < len(indices); index += 3
			{
				triangle: [3][3]f64;
				for corner: int = 0; corner < 3; corner += 1
				{
					position: [3]f32 = node.visual.vertices[indices[index+corner]].position;
					point: physics.Vector3 = entasis_math.vector3_subtract({position.x, position.y, position.z}, node.root_offset);
					triangle[corner] = slice_crossing_camera_point(point, body_pose, projection);
				}
				slice_crossing_projected_triangle(triangle, projection, start, end, work);
			}
		}
	}
	if start != end
	{
		slice_crossing_events_union(work);
	}
	return .Ok;
}

@(private="file")
slice_crossing_ray_pixel :: proc(ray: physics.Vector3, projection: ^Slice_Crossing_Projection) -> [2]f64
{
	x: f64 = f64(ray.x)*projection.right.x+f64(ray.y)*projection.right.y+f64(ray.z)*projection.right.z;
	y: f64 = f64(ray.x)*projection.up.x+f64(ray.y)*projection.up.y+f64(ray.z)*projection.up.z;
	z: f64 = f64(ray.x)*projection.forward.x+f64(ray.y)*projection.forward.y+f64(ray.z)*projection.forward.z;
	return projection.center+[2]f64{x, -y}*(projection.focal/z);
}

// select the first complete interval whose exit reaches the witnessed traversal
slice_crossing_clip_path :: proc(node: ^Fracture_Node,
	pose: physics.Rigid_Pose, projection: ^Slice_Crossing_Projection, rays: []physics.Vector3,
	minimum_exit_segment: int, work: ^Slice_Crossing_Workspace) -> (Slice_Crossing_Path_Interval, Stroke_Status)
{
	result: Slice_Crossing_Path_Interval = {first=-1, last=-1};
	for index: int = 0; index+1 < len(rays); index += 1
	{
		a: [2]f64 = slice_crossing_ray_pixel(rays[index], projection);
		b: [2]f64 = slice_crossing_ray_pixel(rays[index+1], projection);
		status: Stroke_Status = slice_crossing_pixel_intervals(node, pose, projection, a, b, work);
		if status != .Ok
		{
			return {}, status;
		}
		for interval in work.intervals
		{
			if interval.enter > 0
			{
				result.first, result.start = index, a+(b-a)*interval.enter;
			}
			if interval.exit < 1 && result.first >= 0
			{
				if index < minimum_exit_segment
				{
					result.first = -1;
					continue;
				}
				result.last, result.end, result.completion = index+1, a+(b-a)*interval.exit, interval.exit;
				return result, .Ok;
			}
		}
		if len(work.intervals) == 0 || work.intervals[len(work.intervals)-1].exit < 1
		{
			result.first = -1;
		}
	}
	return {}, .No_Crossing;
}

// mark removed interiors only after measuring every original sample in this range
// recurse on the smaller range so even an adversarial stroke uses logarithmic stack
@(private)
slice_crossing_reduce_path :: proc(rays: []physics.Vector3, projection: ^Slice_Crossing_Projection)
{
	first, last: int = 0, len(rays)-1;
	for last > first+1
	{
		a: [2]f64 = slice_crossing_ray_pixel(rays[first], projection);
		b: [2]f64 = slice_crossing_ray_pixel(rays[last], projection);
		direction: [2]f64 = b-a;
		length_squared: f64 = direction.x*direction.x+direction.y*direction.y;
		maximum: f64 = 1;
		split: int = -1;
		peak: f64;
		peak_index: int = first;
		for index: int = first+1; index < last; index += 1
		{
			point: [2]f64 = slice_crossing_ray_pixel(rays[index], projection);
			fraction: f64 = 0;
			if length_squared > 0
			{
				fraction = ((point.x-a.x)*direction.x+(point.y-a.y)*direction.y)/length_squared;
			}
			delta: [2]f64 = point-(a+direction*clamp(fraction, 0, 1));
			error_squared: f64 = delta.x*delta.x+delta.y*delta.y;
			if error_squared > maximum
			{
				maximum, split = error_squared, index;
			}
			if fraction > peak
			{
				peak, peak_index = fraction, index;
			}
			// retain reversals larger than the capture error, including collinear ones
			if split < 0 && peak_index > first && (peak-fraction)*(peak-fraction)*length_squared > 1
			{
				split = peak_index;
			}
		}
		if split < 0
		{
			for index: int = first+1; index < last; index += 1
			{
				rays[index] = {};
			}
			return;
		}
		if split-first < last-split
		{
			slice_crossing_reduce_path(rays[first:split+1], projection);
			first = split;
		}
		else
		{
			slice_crossing_reduce_path(rays[split:last+1], projection);
			last = split;
		}
	}
}

// endpoint roundoff is limited to f32 ray storage, not a geometric hit tolerance
slice_crossing_normalized_section :: proc(node: ^Fracture_Node,
	pose: physics.Rigid_Pose, projection: ^Slice_Crossing_Projection, rays: []physics.Vector3,
	work: ^Slice_Crossing_Workspace) -> Stroke_Status
{
	for index: int = 0; index+1 < len(rays); index += 1
	{
		a: [2]f64 = slice_crossing_ray_pixel(rays[index], projection);
		b: [2]f64 = slice_crossing_ray_pixel(rays[index+1], projection);
		status: Stroke_Status = slice_crossing_pixel_intervals(node, pose, projection, a, b, work);
		if status != .Ok
		{
			return status;
		}
		if len(work.intervals) != 1
		{
			return .No_Crossing;
		}
		interval: Slice_Crossing_Interval = work.intervals[0];
		pixel_roundoff: f64 = 16*1.1920928955078125e-7*(projection.focal+abs(a.x)+abs(a.y)+abs(b.x)+abs(b.y));
		length: f64 = math.sqrt((b.x-a.x)*(b.x-a.x)+(b.y-a.y)*(b.y-a.y));
		if (interval.enter > 0 && (index != 0 || interval.enter*length > pixel_roundoff)) ||
			(interval.exit < 1 && (index+2 != len(rays) || (1-interval.exit)*length > pixel_roundoff))
		{
			return .No_Crossing;
		}
	}
	return .Ok;
}
