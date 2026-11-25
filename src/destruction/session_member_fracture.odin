// bounded local fracture of one flat support member
package destruction

import "base:intrinsics"
import "core:math"
import collections "entasis:collections"
import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"

Session_Member_Fracture :: struct
{
	chunk: Chunk_ID,
	planes: []cooking.Convex_Clip_Plane,
	plane_id: u64,
	cohesion_strength_per_area: f32,
	interior_sites: []physics.Vector3,
}

Session_Member_Region :: enum u8
{
	Envelope,
	Interior,
}

Session_Member_Branch :: struct
{
	node, first, end: int,
}

@(private)
Session_Member_Fracture_Run :: enum u8
{
	Pending,
	Ready,
	No_Cut,
	Material_Limited,
	Failed,
	Cancelled,
}

@(private)
Session_Member_Fracture_Work :: struct
{
	partition: Asset_Member_Partition,
	// used ranges borrow the revision's interface workspace until retirement
	prepared_bonds: Cut_Bonds_Result,
	storage: memory.Buffer(u64),
	planes: []cooking.Convex_Clip_Plane,
	sites, site_scratch: []physics.Vector3,
	branches: []Session_Member_Branch,
	chip_tokens: []Fracture_Token,
	cursor, active_node, pending, leaf_count: int,
	region: Session_Member_Region,
	header_bytes: u64,
	body_center: physics.Vector3,
	cohesion: f32,
	minimum_fragment_diameter: f32,
	limits: Fracture_Limits,
	depth: u32,
	anchor_policy: Anchor_Policy,
	run: Session_Member_Fracture_Run,
	job_status: Fracture_Job_Status,
	clip_status: cooking.Convex_Clip_Status,
	inside: ^cooking.Cooked_Hull,
	output_bytes, retained_bytes: u64,
	revision_bytes, cluster_bytes: u64,
}

// the sizing pass and the binding pass use the same aligned offsets. even a
// cut with no binary jobs needs its root leaf and one publication token slot
session_member_column :: proc "contextless" (
	data: [^]u8, used: ^int, $T: typeid, count: int,
) -> []T
{
	span: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	offset: int = (used^ + align_of(T) - 1) & ~int(align_of(T) - 1);
	if used^ < 0 || count > (span - offset) / size_of(T)
	{
		used^ = -1;
		return nil;
	}
	used^ = offset + count * size_of(T);
	if data == nil || count == 0
	{
		return nil;
	}
	return ([^]T)(&data[offset])[:count];
}

session_member_storage :: proc "contextless" (
	work: ^Session_Member_Fracture_Work, data: [^]u8, planes, sites, splits: int,
) -> int
{
	used: int;
	work.planes = session_member_column(data, &used, cooking.Convex_Clip_Plane, planes);
	work.sites = session_member_column(data, &used, physics.Vector3, sites);
	work.site_scratch = session_member_column(data, &used, physics.Vector3, sites);
	work.branches = session_member_column(data, &used, Session_Member_Branch, max(1, min(sites, splits + 1)));
	work.partition.publications = session_member_column(data, &used, Fracture_Publication, splits);
	work.partition.geometry.nodes = session_member_column(data, &used, cooking.Fracture_Recipe_Node, 1 + 2 * splits);
	work.partition.geometry.steps = session_member_column(data, &used, cooking.Fracture_Recipe_Step, splits);
	work.partition.geometry.cuts = session_member_column(data, &used, ^cooking.Cooked_Cut, splits);
	work.partition.leaves = session_member_column(data, &used, i32, splits + 1);
	work.chip_tokens = session_member_column(data, &used, Fracture_Token, max(1, min(sites, splits + 1)));
	return (used + 7) / 8 if used >= 0 else -1;
}

session_member_has_site :: proc "contextless" (
	point: physics.Vector3, planes: []cooking.Convex_Clip_Plane, hull: ^physics.Convex_Hull,
	center: physics.Vector3, pose: physics.Rigid_Pose,
) -> collections.Presence_Status
{
	body_point: [3]f64 = {f64(point.x), f64(point.y), f64(point.z)};
	for plane in planes
	{
		normal: [3]f64 = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
		if cooking.convex_clip_dot64(normal, body_point) > plane.offset
		{
			return .Missing;
		}
	}
	relative: [3]f64 = body_point + [3]f64{f64(center.x) - f64(pose.position.x),
		f64(center.y) - f64(pose.position.y), f64(center.z) - f64(pose.position.z)};
	rotation: [3][3]f64 = asset_cut_rotation(pose.orientation);
	local: [3]f64 = relative[0] * rotation[0] + relative[1] * rotation[1] + relative[2] * rotation[2];
	for face: int = 0; face < int(hull.face_start_indices.length); face += 1
	{
		normal: physics.Vector3;
		offset: f32;
		normal, offset = physics.convex_hull_get_face_plane(hull, face);
		if cooking.convex_clip_dot64({f64(normal.x), f64(normal.y), f64(normal.z)}, local) > f64(offset)
		{
			return .Missing;
		}
	}
	return .Present;
}

// planes use the current body-local frame. admission copies them and prepares
// the first actual split before returning. later splits share the same lane
// fragments bounds the final frontier. output and working bytes bound the
// complete operation in addition to the per-job and worker limits
// a positive minimum_fragment_diameter in meters requires a COM-centered core
// in every new final hull. zero disables this authored material limit
session_submit_member_fracture :: proc (
	session: ^Session, token: Fracture_Token, request: Session_Member_Fracture,
	limits: Fracture_Limits, allocation: ^memory.Memory_Status = nil,
	minimum_fragment_diameter: f32 = 0,
) -> (u64, Session_Status)
{
	if allocation != nil
	{
		allocation^ = .Ok;
	}
	object, status := session_resolve(session, token);
	if status != .Ok
	{
		return 0, status;
	}
	if object.cluster == nil || len(request.planes) < 4 ||
		!(request.cohesion_strength_per_area > 0 && request.cohesion_strength_per_area <= math.F32_MAX) ||
		!(minimum_fragment_diameter >= 0 && minimum_fragment_diameter <= math.F32_MAX)
	{
		return 0, .Invalid_Argument;
	}
	if object.state != .Live || object.cluster.phase != .Idle || session.committed != 0 ||
		session.change_count != 0 || session.cut.state != .Empty
	{
		return 0, .Busy;
	}
	instance: ^Instance = &object.cluster.instances[0];
	asset: ^Asset = instance.asset;
	if request.chunk < 0 || int(request.chunk) >= len(asset.chunks) ||
		instance.component_by_chunk[int(request.chunk)] != object.component ||
		int(object.cluster.interfaces.length) < len(asset.bonds)
	{
		return 0, .Invalid_Argument;
	}
	for chunk in asset.chunks
	{
		if chunk.support != .Support || chunk.parent != CHUNK_ID_NONE
		{
			return 0, .Invalid_Argument;
		}
	}
	selected: Chunk = asset.chunks[int(request.chunk)];
	if selected.anchor != .Free
	{
		return 0, .Invalid_Argument;
	}
	parent, physics_status := physics.body_get(session.description.world, object.body);
	if physics_status != .Ok
	{
		return 0, .Stale;
	}
	range: Component_Range = instance.components[int(object.component)];
	anchor_policy: Anchor_Policy = .Reject_Anchored;
	if parent.local_inertia.inverse_mass == 0
	{
		if parent.velocity.linear != (physics.Vector3{}) || parent.velocity.angular != (physics.Vector3{})
		{
			return 0, .Invalid_Argument;
		}
		for member in instance.component_members[int(range.start):int(range.start + range.count)]
		{
			if asset.chunks[int(member)].anchor == .World
			{
				anchor_policy = .Fixed;
				break;
			}
		}
		if anchor_policy != .Fixed
		{
			return 0, .Invalid_Argument;
		}
	}

	work: Session_Member_Fracture_Work = {
		partition={source=request.chunk, plane_id=request.plane_id},
		body_center=object.geometry.local_center,
		cohesion=request.cohesion_strength_per_area, limits=limits,
		minimum_fragment_diameter=minimum_fragment_diameter,
		depth=object.cluster.surfaces.memory[int(request.chunk)].depth, anchor_policy=anchor_policy,
		inside=asset.shape_slots[int(selected.shape_slot)],
	};
	span: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if len(request.planes) > span / size_of(cooking.Convex_Clip_Plane) || len(request.interior_sites) > span / size_of(physics.Vector3)
	{
		return 0, .Capacity_Missing;
	}
	for plane in request.planes
	{
		normal: [3]f64 = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
		length: f64 = math.sqrt(cooking.convex_clip_dot64(normal, normal));
		if !(length > 0 && length <= math.F64_MAX) || !(abs(plane.offset / length) <= math.F64_MAX)
		{
			return 0, .Invalid_Argument;
		}
	}
	usable: int;
	for site, index in request.interior_sites
	{
		if !(abs(site.x) <= math.F32_MAX && abs(site.y) <= math.F32_MAX && abs(site.z) <= math.F32_MAX)
		{
			return 0, .Invalid_Argument;
		}
		for previous in request.interior_sites[:index]
		{
			if previous == site
			{
				return 0, .Invalid_Argument;
			}
		}
		if session_member_has_site(site, request.planes, &work.inside.hull, work.body_center, selected.local_pose) == .Present
		{
			usable += 1;
		}
	}
	splits: int = min(len(request.planes) + max(0, usable - 1), max(0, int(limits.fragments) - 1));
	words: int = session_member_storage(&work, nil, len(request.planes), usable, splits);
	if words < 0 || splits > span / size_of(Session_Cut_Job)
	{
		return 0, .Capacity_Missing;
	}
	children: int = int(range.count) + splits;
	work.header_bytes = fracture_span_bytes(size_of(Session_Revision)) + fracture_span_bytes(words * size_of(u64)) +
		fracture_span_bytes(children * size_of(int));
	if splits > 0
	{
		work.header_bytes += fracture_span_bytes(splits * size_of(Session_Cut_Job));
	}
	work.retained_bytes = work.header_bytes;
	if work.retained_bytes > limits.working_bytes
	{
		return 0, .Capacity_Missing;
	}
	if session.sequence == max(u64) || session.queued == max(int) ||
		children > max(int) - session.object_count
	{
		return 0, .Capacity_Missing;
	}
	backing: memory.Backing_Budget = {available=max(u64)};
	status = session_reserve(session, session.object_count + children, session.queued + 1, 0,
		&backing if allocation != nil else nil);
	if status != .Ok
	{
		memory.record_allocator_refusal(backing.allocation, allocation);
		return 0, status;
	}
	if object.revision.memory != nil
	{
		return 0, .Busy;
	}
	status = session_member_fracture_admit(session, object, splits, words, allocation);
	if status != .Ok
	{
		if session_revision_release(session, &object.revision) != .Ok
		{
			return 0, .Cleanup_Blocked;
		}
		return 0, status;
	}
	revision: ^Session_Revision = object.revision.memory;
	revision.sequence, revision.plane_id = session.sequence + 1, request.plane_id;
	work.partition.sequence = revision.sequence;
	work.storage = revision.member.storage;
	_ = session_member_storage(&work, ([^]u8)(work.storage.memory), len(request.planes), usable, splits);
	intrinsics.mem_copy_non_overlapping(raw_data(work.planes), raw_data(request.planes), len(request.planes) * size_of(cooking.Convex_Clip_Plane));
	written: int;
	for site in request.interior_sites
	{
		if session_member_has_site(site, work.planes, &work.inside.hull, work.body_center, selected.local_pose) == .Present
		{
			work.sites[written] = site;
			written += 1;
		}
	}
	work.partition.geometry.nodes[0] = {hull=&work.inside.hull, local_pose=selected.local_pose,
		mass=selected.mass, parent=-1, first_child=-1, created_by=-1};
	revision.member = work;

	lane: int;
	for index: int = 1; index < session.description.worker_count; index += 1
	{
		if session.workers.memory[index].work < session.workers.memory[lane].work
		{
			lane = index;
		}
	}
	worker: ^Session_Worker = &session.workers.memory[lane];
	object.job_allocation = .Ok;
	session_member_fracture_prepare_next(revision, &worker.fracture, token, &object.job_allocation);
	if revision.member.run == .Failed &&
		(revision.member.job_status == .Capacity_Missing || revision.member.job_status == .Invalid_Argument)
	{
		status = .Capacity_Missing if revision.member.job_status == .Capacity_Missing else .Invalid_Argument;
		memory.record_allocator_refusal(object.job_allocation, allocation);
		if session_revision_release(session, &object.revision) != .Ok
		{
			return 0, .Cleanup_Blocked;
		}
		return 0, status;
	}
	status = session_reserve_child_slots(session, object, children, allocation);
	if status != .Ok
	{
		if session_revision_release(session, &object.revision) != .Ok
		{
			return 0, .Cleanup_Blocked;
		}
		return 0, status;
	}
	object.cluster.phase = .Admitted;
	object.operation = .Member_Fracture;
	hull: ^physics.Convex_Hull = &work.inside.hull;
	session_enqueue_object(session, object, lane, u64(hull.point_count) + u64(hull.face_vertex_indices.length));
	return revision.sequence, .Ok;
}

@(private)
session_member_plane :: proc "contextless" (
	work: ^Session_Member_Fracture_Work, pose: physics.Rigid_Pose, plane: cooking.Convex_Clip_Plane,
) -> cooking.Convex_Clip_Plane
{
	normal: [3]f64 = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
	length: f64 = math.sqrt(cooking.convex_clip_dot64(normal, normal));
	normal /= length;
	rotation: [3][3]f64 = asset_cut_rotation(pose.orientation);
	local: [3]f32;
	for axis: int = 0; axis < 3; axis += 1
	{
		local[axis] = f32(normal[0] * rotation[0][axis] + normal[1] * rotation[1][axis] + normal[2] * rotation[2][axis]);
	}
	position: [3]f64 = {f64(pose.position.x) - f64(work.body_center.x),
		f64(pose.position.y) - f64(work.body_center.y), f64(pose.position.z) - f64(work.body_center.z)};
	translation: [3]f64 = normal * position;
	offset: f64 = ((plane.offset / length - translation[0]) - translation[1]) - translation[2];
	return {normal={local[0], local[1], local[2]}, offset=offset};
}

// farthest-pair ties retain input order. the stable partition preserves that
// order in each child. the back child owns points on the bisector
session_member_bisector :: proc "contextless" (
	sites, scratch: []physics.Vector3,
) -> (cooking.Convex_Clip_Plane, int)
{
	farthest: f64 = -1;
	direction, midpoint: [3]f64;
	for a, index in sites
	{
		first: [3]f64 = {f64(a.x), f64(a.y), f64(a.z)};
		for b in sites[index + 1:]
		{
			second: [3]f64 = {f64(b.x), f64(b.y), f64(b.z)};
			delta: [3]f64 = first - second;
			distance: f64 = cooking.convex_clip_dot64(delta, delta);
			if distance > farthest
			{
				farthest = distance;
				direction, midpoint = delta, 0.5 * (first + second);
			}
		}
	}
	direction /= math.sqrt(farthest);
	plane: cooking.Convex_Clip_Plane = {normal={f32(direction[0]), f32(direction[1]), f32(direction[2])}};
	direction = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
	plane.offset = cooking.convex_clip_dot64(direction, midpoint);
	front, back: int = 0, len(sites);
	for site in sites
	{
		point: [3]f64 = {f64(site.x), f64(site.y), f64(site.z)};
		if cooking.convex_clip_dot64(direction, point - midpoint) > 0
		{
			scratch[front] = site;
			front += 1;
		}
		else
		{
			back -= 1;
			scratch[back] = site;
		}
	}
	intrinsics.mem_copy_non_overlapping(raw_data(sites), raw_data(scratch), front * size_of(physics.Vector3));
	for index: int = front; index < len(sites); index += 1
	{
		sites[index] = scratch[len(sites) - 1 - (index - front)];
	}
	return plane, front;
}

session_member_fracture_start_split :: proc (
	revision: ^Session_Revision, worker: ^Fracture_Worker, token: Fracture_Token,
	node_id: int, plane: cooking.Convex_Clip_Plane, allocation: ^memory.Memory_Status,
)
{
	work: ^Session_Member_Fracture_Work = &revision.member;
	geometry: Asset_Partition_Geometry = work.partition.geometry;
	node: ^cooking.Fracture_Recipe_Node = &geometry.nodes[node_id];
	hull: ^physics.Convex_Hull = node.hull;
	source: ^cooking.Cooked_Hull = work.inside;
	if node_id != 0
	{
		cut: ^cooking.Cooked_Cut = geometry.cuts[int(node.created_by)];
		source = &cut.front.cooked if i32(node_id) == geometry.nodes[int(node.parent)].first_child else &cut.back.cooked;
	}
	layout: Fracture_Job_Layout;
	status: Fracture_Job_Status;
	layout, status = fracture_job_layout(int(hull.point_count), int(hull.face_start_indices.length),
		int(hull.face_vertex_indices.length), work.depth, work.limits);
	if status != .Ok
	{
		work.run, work.job_status = .Failed, status;
		return;
	}
	if revision.job_count >= len(geometry.steps) ||
		layout.output_bytes > work.limits.output_bytes - work.output_bytes ||
		layout.working_bytes > work.limits.working_bytes - work.retained_bytes
	{
		work.run, work.job_status = .Failed, .Capacity_Missing;
		return;
	}
	item: ^Session_Cut_Job = &revision.jobs.memory[revision.job_count];
	request: Fracture_Request = {token=token, sequence=revision.sequence, plane_id=revision.plane_id,
		plane=plane, mass=node.mass, source_depth=work.depth};
	status = fracture_job_prepare(worker, &item.job, source, request, work.limits, allocation);
	if status != .Ok
	{
		work.run, work.job_status = .Failed, status;
		return;
	}
	geometry.steps[revision.job_count] = {node=i32(node_id), plane=plane, plane_id=revision.plane_id};
	revision.job_count += 1;
	work.output_bytes += layout.output_bytes;
	work.retained_bytes += fracture_span_bytes(layout.byte_count) + layout.output_bytes;
}

session_member_fracture_material_limit :: proc "contextless" (
	work: ^Session_Member_Fracture_Work,
) -> collections.Presence_Status
{
	radius: f64 = f64(work.minimum_fragment_diameter) * 0.5;
	for leaf in work.partition.leaves[:work.leaf_count]
	{
		hull: ^physics.Convex_Hull = work.partition.geometry.nodes[int(leaf)].hull;
		for face: int = 0; face < int(hull.face_start_indices.length); face += 1
		{
			normal: physics.Vector3;
			offset: f32;
			normal, offset = physics.convex_hull_get_face_plane(hull, face);
			wide_normal: [3]f64 = {f64(normal.x), f64(normal.y), f64(normal.z)};
			if f64(offset) < radius * math.sqrt(cooking.convex_clip_dot64(wide_normal, wide_normal))
			{
				return .Present;
			}
		}
	}
	return .Missing;
}

@(private)
session_member_fracture_prepare_next :: proc (
	revision: ^Session_Revision, worker: ^Fracture_Worker, token: Fracture_Token,
	allocation: ^memory.Memory_Status,
)
{
	work: ^Session_Member_Fracture_Work = &revision.member;
	partition: ^Asset_Member_Partition = &work.partition;
	nodes: []cooking.Fracture_Recipe_Node = partition.geometry.nodes;
	if work.region == .Envelope
	{
		node: ^cooking.Fracture_Recipe_Node = &nodes[work.active_node];
		for work.cursor < len(work.planes)
		{
			plane: cooking.Convex_Clip_Plane = session_member_plane(work, node.local_pose, work.planes[work.cursor]);
			work.cursor += 1;
			kind, clip_status := cooking.convex_clip_hull_classify(node.hull, plane);
			if clip_status != .Ok || kind == .Coplanar
			{
				work.run, work.job_status = .Failed, .Geometry_Rejected;
				work.clip_status = .Ambiguous_Cut if clip_status == .Ok else clip_status;
				return;
			}
			if kind == .Front
			{
				work.run = .No_Cut;
				return;
			}
			if kind == .Back
			{
				continue;
			}
			if revision.job_count == 0
			{
				for following in work.planes[work.cursor:]
				{
					side, classification := cooking.convex_clip_hull_classify(node.hull, session_member_plane(work, node.local_pose, following));
					if classification != .Ok || side == .Coplanar
					{
						break;
					}
					if side == .Front
					{
						work.run = .No_Cut;
						return;
					}
				}
			}
			session_member_fracture_start_split(revision, worker, token, work.active_node, plane, allocation);
			return;
		}
		work.region = .Interior;
		work.branches[0] = {node=work.active_node, end=len(work.sites)};
		work.pending = 1;
	}
	for work.pending > 0
	{
		work.pending -= 1;
		branch: Session_Member_Branch = work.branches[work.pending];
		if branch.end - branch.first < 2
		{
			partition.leaves[work.leaf_count] = i32(branch.node);
			work.leaf_count += 1;
			continue;
		}
		plane: cooking.Convex_Clip_Plane;
		front: int;
		plane, front = session_member_bisector(work.sites[branch.first:branch.end], work.site_scratch[branch.first:branch.end]);
		if front == 0 || front == branch.end - branch.first
		{
			work.run, work.job_status, work.clip_status = .Failed, .Geometry_Rejected, .Ambiguous_Cut;
			return;
		}
		node: ^cooking.Fracture_Recipe_Node = &nodes[branch.node];
		plane = session_member_plane(work, node.local_pose, plane);
		kind, clip_status := cooking.convex_clip_hull_classify(node.hull, plane);
		if clip_status != .Ok || kind != .Split
		{
			work.run, work.job_status = .Failed, .Geometry_Rejected;
			work.clip_status = .Ambiguous_Cut if clip_status == .Ok else clip_status;
			return;
		}
		first_child: int = 2 * revision.job_count + 1;
		session_member_fracture_start_split(revision, worker, token, branch.node, plane, allocation);
		if work.run == .Pending
		{
			work.branches[work.pending] = {first_child + 1, branch.first + front, branch.end};
			work.branches[work.pending + 1] = {first_child, branch.first, branch.first + front};
			work.pending += 2;
		}
		return;
	}
	work.run = .Ready;
	if revision.job_count == 0
	{
		instance: ^Instance = &revision.source.instances[0];
		component: Component_ID = instance.component_by_chunk[int(partition.source)];
		if instance.components[int(component)].count == 1
		{
			work.run = .No_Cut;
		}
		else if work.limits.fragments == 0
		{
			work.run, work.job_status = .Failed, .Capacity_Missing;
		}
	}
	if work.run == .Ready && work.minimum_fragment_diameter > 0 && session_member_fracture_material_limit(work) == .Present
	{
		work.run = .Material_Limited;
	}
}

session_member_fracture_execute :: proc (object: ^Session_Object, worker: ^Session_Worker)
{
	revision: ^Session_Revision = object.revision.memory;
	work: ^Session_Member_Fracture_Work = &revision.member;
	geometry: Asset_Partition_Geometry = work.partition.geometry;
	for work.run == .Pending
	{
		stage: int = revision.job_count - 1;
		job: ^Fracture_Job = &revision.jobs.memory[stage].job;
		status, count := fracture_job_advance(job, 4, &object.job_allocation);
		worker.last_phase_operations += int(count);
		if job.state != .Ready
		{
			work.run = .Cancelled if job.state == .Cancelled else .Failed;
			work.job_status, work.clip_status = status, job.clip_status;
			return;
		}
		parent_id: i32 = geometry.steps[stage].node;
		parent: ^cooking.Fracture_Recipe_Node = &geometry.nodes[int(parent_id)];
		first: int = 2 * stage + 1;
		parent.first_child = i32(first);
		geometry.cuts[stage] = &job.result;
		halves: [2]^cooking.Cooked_Cut_Half = {&job.result.front, &job.result.back};
		for half, side in halves
		{
			pose, pose_status := cooking.fracture_child_pose(parent.hull, parent.local_pose, half.cooked.center);
			if pose_status != .Ok
			{
				revision.asset_update_status = .Physical_Rejected;
				work.run, work.job_status, work.clip_status = .Failed, .Geometry_Rejected, .Numerical_Failure;
				return;
			}
			geometry.nodes[first + side] = {hull=&half.cooked.hull, local_pose=pose, mass=half.mass,
				parent=parent_id, first_child=-1, created_by=i32(stage)};
		}
		if work.region == .Envelope
		{
			work.partition.leaves[work.leaf_count] = i32(first);
			work.leaf_count += 1;
			work.partition.outside_count += 1;
			work.active_node = first + 1;
		}
		session_member_fracture_prepare_next(revision, &worker.fracture, object.token, &object.job_allocation);
	}
}

session_member_fracture_collect :: proc (object: ^Session_Object) -> Session_Status
{
	revision: ^Session_Revision = object.revision.memory;
	work: ^Session_Member_Fracture_Work = &revision.member;
	switch work.run
	{
		case .Pending: return .Pending;
		case .Cancelled: revision.phase = .Cancelled;
		case .Failed: revision.phase = .Failed;
		case .No_Cut, .Material_Limited: revision.phase = .No_Cut;
		case .Ready:
			current: [1]Fracture_Token = {object.token};
			for index: int = 0; index < revision.job_count; index += 1
			{
				item: ^Session_Cut_Job = &revision.jobs.memory[index];
				if item.publication.sequence == 0
				{
					collection: Fracture_Collection = fracture_jobs_collect(([^]Fracture_Job)(&item.job)[:1],
						current[:], 0, work.partition.publications[index:index + 1], 1);
					if collection.count != 1
					{
						return .Pending if collection.status == .Pending else .Cleanup_Blocked;
					}
					item.publication = work.partition.publications[index];
				}
			}
			work.partition.publications = work.partition.publications[:revision.job_count];
			work.partition.leaves = work.partition.leaves[:work.leaf_count];
			work.partition.geometry.nodes = work.partition.geometry.nodes[:2 * revision.job_count + 1];
			work.partition.geometry.steps = work.partition.geometry.steps[:revision.job_count];
			work.partition.geometry.cuts = work.partition.geometry.cuts[:revision.job_count];
			revision.phase = .Collected;
	}
	return .Ok;
}
