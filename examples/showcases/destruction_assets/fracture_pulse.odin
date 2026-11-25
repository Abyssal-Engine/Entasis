package destruction_assets

import core_math "core:math"
import collections "entasis:collections"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"
import threading "entasis:threading"

Fracture_Stop :: enum u8
{
	None, Foundation, Precision_Limit, Mixed_Precision, Obstruction, Material_Limit,
}

MEMBER_FRACTURE_LIMITS :: destruction.Fracture_Limits{
	points=192, faces=128, indices=768, cut_depth=max(u32), fragments=24,
	output_bytes=4<<20, working_bytes=32<<20,
};
fracture_plane_coordinate :: proc "contextless" (normal, point: physics.Vector3) -> f64
{
	return f64(normal.x)*f64(point.x)+f64(normal.y)*f64(point.y)+f64(normal.z)*f64(point.z);
}

FRACTURE_MINIMUM_FRAGMENT_DIAMETER :: f32(0.080);

Fracture_Impact :: struct
{
	planes: [6]cooking.Convex_Clip_Plane,
	interior_sites, event_sites: [3]physics.Vector3,
	plane_count, site_count, event_site_count: int,
	precision: collections.Presence_Status,
}

fracture_impact_tangent :: proc "contextless" (normal, incident: physics.Vector3) -> physics.Vector3
{
	tangent: physics.Vector3 = math.vector3_subtract(incident, math.vector3_scale(normal, math.vector3_dot(incident, normal)));
	// within one degree of a face normal, use the material axes. the
	// projected direction there is sensitive to small contact motion
	if math.vector3_dot(tangent, tangent) <= 0.00030459 * math.vector3_dot(incident, incident)
	{
		axis: physics.Vector3;
		if abs(normal.x) <= abs(normal.y) && abs(normal.x) <= abs(normal.z)
		{
			axis.x = 1;
		}
		else if abs(normal.y) <= abs(normal.z)
		{
			axis.y = 1;
		}
		else
		{
			axis.z = 1;
		}
		tangent = math.vector3_subtract(axis, math.vector3_scale(normal, math.vector3_dot(axis, normal)));
	}
	return math.vector3_normalize(tangent);
}

fracture_impact_depth :: proc "contextless" (hull: ^physics.Convex_Hull, point, inward: physics.Vector3) -> f32
{
	chord: f64 = max(f64);
	for face in 0 ..< int(hull.face_start_indices.length)
	{
		normal, offset := physics.convex_hull_get_face_plane(hull, face);
		rate: f64 = fracture_plane_coordinate(normal, inward);
		if rate > 1e-6
		{
			chord = min(chord, (f64(offset) - fracture_plane_coordinate(normal, point)) / rate);
		}
	}
	return f32(chord);
}

@(private)
fracture_impact_add_site :: proc "contextless" (sites: ^[3]physics.Vector3, count: ^int, site: physics.Vector3)
{
	if !(abs(site.x) <= core_math.F32_MAX && abs(site.y) <= core_math.F32_MAX && abs(site.z) <= core_math.F32_MAX)
	{
		return;
	}
	for previous in sites[:count^]
	{
		if previous == site
		{
			return;
		}
	}
	sites[count^] = site;
	count^ += 1;
}

fracture_impact :: proc "contextless" (
	geometry: destruction.Session_Geometry, member: destruction.Chunk_ID,
	body_pose: physics.Rigid_Pose, hit_point, outward, incident: physics.Vector3,
	half_width, half_height, reach: f32, incident_depth: f32 = 0,
) -> (Fracture_Impact, physics.Status)
{
	if !(half_width > 0 && half_width <= core_math.F32_MAX && half_height > 0 && half_height <= core_math.F32_MAX &&
		reach > 0 && reach <= core_math.F32_MAX && incident_depth >= 0 && incident_depth <= 1)
	{
		return {}, .Invalid_Argument;
	}
	chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
	hull: ^physics.Convex_Hull = &geometry.asset.shape_slots[int(chunk.shape_slot)].hull;
	body_inverse: math.Quaternion = math.quaternion_conjugate(body_pose.orientation);
	chunk_inverse: math.Quaternion = math.quaternion_conjugate(chunk.local_pose.orientation);
	center: physics.Vector3 = math.vector3_subtract(chunk.local_pose.position, geometry.local_center);
	point: physics.Vector3 = math.quaternion_transform(math.vector3_subtract(
		math.quaternion_transform(math.vector3_subtract(hit_point, body_pose.position), body_inverse), center), chunk_inverse);
	normal: physics.Vector3 = math.quaternion_transform(math.quaternion_transform(outward, body_inverse), chunk_inverse);
	direction: physics.Vector3 = math.quaternion_transform(math.quaternion_transform(incident, body_inverse), chunk_inverse);
	right: physics.Vector3 = fracture_impact_tangent(normal, direction);
	up: physics.Vector3 = math.vector3_cross(normal, right);
	inward: physics.Vector3 = math.vector3_scale(normal, -1);
	if incident_depth > 0
	{
		if math.vector3_dot(direction, inward) <= 1e-6
		{
			return {}, .Not_Found;
		}
		inward = math.vector3_normalize(math.vector3_add(math.vector3_scale(inward, 1-incident_depth),
			math.vector3_scale(direction, incident_depth)));
	}
	chord: f32 = fracture_impact_depth(hull, point, inward);
	if !(chord > 0 && chord <= core_math.F32_MAX)
	{
		return {}, .Not_Found;
	}
	// a directed penetration uses the full stroke, while the sites stay within the measured chord
	depth: f64 = f64(reach) if incident_depth == 1 else min(f64(reach), f64(chord) + 0.18*f64(reach));
	rotation: [3][3]f64 = destruction.asset_cut_rotation(chunk.local_pose.orientation);
	frame: Fracture_Envelope_Frame = {
		origin=fracture_widen_vector(center) + fracture_rotate_vector64(rotation, fracture_widen_vector(point)),
		right=fracture_rotate_vector64(rotation, fracture_widen_vector(right)),
		up=fracture_rotate_vector64(rotation, fracture_widen_vector(up)),
		stroke=fracture_rotate_vector64(rotation, fracture_widen_vector(inward)),
	};
	frame.dual = fracture_envelope_dual(frame.right, frame.up, frame.stroke);
	impact: Fracture_Impact;
	fracture_build_envelope(&impact, geometry, hull, rotation, fracture_widen_vector(center), frame,
		f64(half_width), f64(half_height), -0.22*f64(reach), depth);
	for site in FRACTURE_EVENT_SITES
	{
		body: [3]f64 = fracture_envelope_point(frame, site.x*f64(half_width), site.y*f64(half_height), site.z*min(f64(chord), depth));
		fracture_impact_add_site(&impact.event_sites, &impact.event_site_count, {f32(body.x), f32(body.y), f32(body.z)});
	}
	status: physics.Status = fracture_impact_prepare_member(&impact, geometry, member);
	return impact, status;
}

fracture_impact_reframe :: proc "contextless" (impact: ^Fracture_Impact, from, to: physics.Rigid_Pose) -> Fracture_Impact
{
	local: Fracture_Impact = impact^;
	inverse: math.Quaternion = math.quaternion_conjugate(to.orientation);
	delta: physics.Vector3 = math.vector3_subtract(from.position, to.position);
	for &plane in local.planes[:local.plane_count]
	{
		world_normal: physics.Vector3 = math.quaternion_transform(plane.normal, from.orientation);
		plane = {math.quaternion_transform(world_normal, inverse), plane.offset+fracture_plane_coordinate(world_normal, delta)};
	}
	local.site_count, local.event_site_count = 0, 0;
	for site in impact.interior_sites[:impact.site_count]
	{
		fracture_impact_add_site(&local.interior_sites, &local.site_count,
			math.quaternion_transform(math.vector3_add(math.quaternion_transform(site, from.orientation), delta), inverse));
	}
	for site in impact.event_sites[:impact.event_site_count]
	{
		fracture_impact_add_site(&local.event_sites, &local.event_site_count,
			math.quaternion_transform(math.vector3_add(math.quaternion_transform(site, from.orientation), delta), inverse));
	}
	return local;
}

fracture_impact_prepare_member :: proc "contextless" (
	impact: ^Fracture_Impact, geometry: destruction.Session_Geometry, member: destruction.Chunk_ID,
) -> physics.Status
{
	chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
	hull: ^physics.Convex_Hull = &geometry.asset.shape_slots[int(chunk.shape_slot)].hull;
	rotation: [3][3]f64 = destruction.asset_cut_rotation(chunk.local_pose.orientation);
	center: [3]f64 = cooking.convex_clip_relative64(chunk.local_pose.position, geometry.local_center, 1);
	low, high: [3]f64 = max(f64), -max(f64);
	for index in 0 ..< int(hull.point_count)
	{
		vertex: [3]f64 = fracture_widen_vector(physics.convex_hull_get_point(hull, index));
		body: [3]f64 = center + fracture_rotate_vector64(rotation, vertex);
		if fracture_impact_contains_body_point(impact, body) == .Missing
		{
			impact.interior_sites, impact.site_count = impact.event_sites, impact.event_site_count;
			return .Ok;
		}
		for coordinate, axis in vertex
		{
			low[axis], high[axis] = min(low[axis], coordinate), max(high[axis], coordinate);
		}
	}
	axis: int;
	width: [3]f64 = high-low;
	for candidate in 1 ..< len(width)
	{
		if width[candidate] > width[axis]
		{
			axis = candidate;
		}
	}

	span: [2]f64 = {-max(f64), max(f64)};
	for face in 0 ..< int(hull.face_start_indices.length)
	{
		normal, offset := physics.convex_hull_get_face_plane(hull, face);
		fracture_impact_clip_chord(&span, f64(offset), fracture_widen_vector(normal)[axis]);
	}
	half_site_spacing: f64 = 0.5*min(-span[0], span[1]);
	impact.site_count = 0;
	if half_site_spacing > 0
	{
		delta: [3]f64;
		delta[axis] = half_site_spacing;
		body_delta: [3]f64 = fracture_rotate_vector64(rotation, delta);
		for point in ([2][3]f64{center-body_delta, center+body_delta})
		{
			site: physics.Vector3 = {f32(point.x), f32(point.y), f32(point.z)};
			if fracture_centered_site_interior(site, impact, hull, rotation, center) == .Present
			{
				fracture_impact_add_site(&impact.interior_sites, &impact.site_count, site);
			}
		}
	}
	if impact.site_count != 2
	{
		impact.precision = .Present;
		return .Not_Found;
	}
	return .Ok;
}

fracture_impact_contains_point :: proc "contextless" (
	impact: ^Fracture_Impact, pose: physics.Rigid_Pose, point: physics.Vector3,
) -> collections.Presence_Status
{
	rotation: [3][3]f64 = destruction.asset_cut_rotation(pose.orientation);
	relative: [3]f64 = cooking.convex_clip_relative64(point, pose.position, 1);
	body: [3]f64 = relative.x*rotation[0] + relative.y*rotation[1] + relative.z*rotation[2];
	return fracture_impact_contains_body_point(impact, body);
}

fracture_member_reaches_impact :: proc "contextless" (geometry: destruction.Session_Geometry,
	member: destruction.Chunk_ID, impact: ^Fracture_Impact) -> collections.Presence_Status
{
	chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
	hull: ^physics.Convex_Hull = &geometry.asset.shape_slots[int(chunk.shape_slot)].hull;
	center: [3]f64 = cooking.convex_clip_relative64(chunk.local_pose.position, geometry.local_center, 1);
	rotation: [3][3]f64 = destruction.asset_cut_rotation(chunk.local_pose.orientation);
	for plane in impact.planes[:impact.plane_count]
	{
		normal: [3]f64 = fracture_widen_vector(plane.normal);
		local: [3]f64 = normal.x*rotation[0] + normal.y*rotation[1] + normal.z*rotation[2];
		offset: f64 = plane.offset-cooking.convex_clip_dot64(normal, center);
		reached: collections.Presence_Status;
		for index in 0 ..< int(hull.point_count)
		{
			if cooking.convex_clip_dot64(local, fracture_widen_vector(physics.convex_hull_get_point(hull, index))) < offset
			{
				reached = .Present;
				break;
			}
		}
		if reached == .Missing
		{
			return .Missing;
		}
	}
	return .Present;
}

fracture_scene_init :: proc(world: ^physics.World, world_pool: ^memory.Buffer_Pool,
	dispatcher: ^threading.Thread_Dispatcher, session: ^destruction.Session, description: ^physics.World_Description,
	live: ^Fracture_Live_Bodies, workers, body_capacity, static_capacity: int, budget_bytes: u64,
	collision_parent_batch: i32 = FRACTURE_COLLISION_PARENT_BATCH, narrow_callbacks: physics.Narrow_Callbacks = {},
) -> physics.Status
{
	description^ = physics.world_description_default();
	description.allocator = context.allocator;
	description.threading.worker_count = i32(workers);
	description.solve.substeps = 4;
	description.narrow_callbacks = narrow_callbacks;
	description.capacity.bodies, description.capacity.statics = i32(body_capacity), i32(static_capacity);
	description.capacity.pending_pairs_per_worker = collision_parent_batch;
	description.capacity.collision_child_pairs *= i32(workers);
	worker_dispatcher: ^threading.Thread_Dispatcher;
	if workers > 1
	{
		if threading.thread_dispatcher_initialize_with_allocator(dispatcher, workers, context.allocator, 4096) != .Ok
		{
			return .Capacity_Missing;
		}
		worker_dispatcher = dispatcher;
		description.threading.external_dispatcher = &dispatcher.boundary;
	}
	status: physics.Status = physics.buffer_pool_init_with_allocator(world_pool, context.allocator, 4096);
	if status != .Ok
	{
		return status;
	}
	status = physics.world_init_with_pool_and_allocation_scope(world, description^, world_pool, .All_Owned);
	if status != .Ok
	{
		return status;
	}
	if destruction.session_init(session, {world=world, dispatcher=worker_dispatcher, worker_count=workers,
		allocator=context.allocator, jobs_per_worker=int(MEMBER_FRACTURE_LIMITS.fragments), bytes_per_worker=64<<20,
		revision_storage=.Current_Material}) != .Ok
	{
		return .Capacity_Missing;
	}
	backing: memory.Backing_Budget = {available=budget_bytes};
	if destruction.session_reserve(session, body_capacity, 1, body_capacity, &backing) != .Ok
	{
		return .Capacity_Missing;
	}
	return fracture_live_reserve(live, world_pool, body_capacity);
}

fracture_session_status :: proc "contextless" (status: destruction.Session_Status) -> physics.Status
{
	switch status
	{
	case .Ok: return .Ok;
	case .Capacity_Missing: return .Capacity_Missing;
	case .Cleanup_Blocked: return .Shape_In_Use;
	case .Stale: return .Not_Found;
	case .Invalid_Argument, .Busy, .Pending, .Invalid_World: return .Invalid_Description;
	}
	return .Invalid_Description;
}

fracture_accept :: proc(session: ^destruction.Session, admitted: ^collections.Presence_Status,
	backing: ^memory.Backing_Budget) -> physics.Status
{
	status: destruction.Session_Status = destruction.session_execute(session, .Mailbox);
	if status == .Ok
	{
		_, status = destruction.session_commit(session, 1, backing=backing);
	}
	changes: []destruction.Session_Change = destruction.session_changes(session);
	if admitted != nil && ((status != .Ok && destruction.session_has_outstanding_requests(session)) ||
		(len(changes) != 0 && (len(changes[0].children) != 0 || changes[0].operation == .Damage)))
	{
		admitted^ = .Present;
	}
	return fracture_session_status(status);
}

fracture_publication_status :: proc "contextless" (change: destruction.Session_Change) -> physics.Status
{
	if change.cut_status == .Cleanup_Blocked || change.publication.status == .Cleanup_Failed
	{
		return .Shape_In_Use;
	}
	if change.cut_status == .Capacity_Missing || change.publication.status == .Capacity_Missing ||
		change.cook_status == .Capacity_Missing
	{
		return .Capacity_Missing;
	}
	switch destruction.session_change_outcome(change)
	{
	case .Complete: return .Ok;
	case .No_Cut, .Numerical_Refusal: return .Not_Found;
	case .Failed: return .Invalid_Description;
	}
	unreachable();
}

fracture_chip_impulse :: proc(world: ^physics.World, session: ^destruction.Session,
	chip: destruction.Fracture_Token, speed: physics.Vector3) -> physics.Status
{
	body: physics.Body_Handle;
	session_status: destruction.Session_Status;
	body, session_status = destruction.session_body(session, chip);
	if session_status != .Ok
	{
		return fracture_session_status(session_status);
	}
	state: physics.Body_State;
	status: physics.Status;
	state, status = physics.body_get(world, body);
	if status != .Ok
	{
		return status;
	}
	return physics.body_apply_linear_impulse(world, body, math.vector3_scale(speed, 1/state.local_inertia.inverse_mass));
}

fracture_apply_change :: proc(change: destruction.Session_Change, live: ^Fracture_Live_Bodies, source: int) -> physics.Status
{
	if len(change.children) == 0
	{
		return .Ok;
	}
	index: int;
	for index < live.token_count && live.tokens[index] != change.parent
	{
		index += 1;
	}
	if index == live.token_count || live.token_count-1+len(change.children) > len(live.tokens)
	{
		return .Invalid_Description;
	}
	fracture_remove_binding(live, index);
	for child, i in change.children
	{
		live.tokens[live.token_count], live.body_handles[live.token_count] = child, change.output.fragments[i].body;
		live.token_sources[live.token_count] = source;
		live.token_count += 1;
	}
	return .Ok;
}

fracture_scene_destroy :: proc(world: ^physics.World, world_pool: ^memory.Buffer_Pool, session: ^destruction.Session,
	dispatcher: ^threading.Thread_Dispatcher, live: ^Fracture_Live_Bodies) -> physics.Status
{
	if destruction.session_destroy(session) != .Ok
	{
		return .Shape_In_Use;
	}
	if world^ != nil && physics.world_destroy(world) != .Ok
	{
		return .Shape_In_Use;
	}
	if dispatcher.lifecycle == u32(threading.Dispatcher_Lifecycle.Ready) && threading.thread_dispatcher_shutdown(dispatcher) != .Ok
	{
		return .Shape_In_Use;
	}
	if fracture_live_destroy(live, world_pool) != .Ok
	{
		return .Shape_In_Use;
	}
	if world_pool.state == .Ready && physics.buffer_pool_destroy(world_pool) != .Ok
	{
		return .Shape_In_Use;
	}
	return .Ok;
}
