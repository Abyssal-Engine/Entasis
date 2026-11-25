// gesture admission and one captured target per native idle boundary
package destruction_slice

import collections "entasis:collections"
import math "entasis:math"
import memory "entasis:memory"

import core_math "core:math"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import mesh_cut "mesh_cut"

// rejected admission preserves the pending gesture. no new children enter a
// captured gesture. target -1 retains native all-piece demo admission
// a completed pointer crossing names one stable node and never its descendants
case_request_slice :: proc (
	c: ^Case, request: ^Slice_Request, target: int = -1, scratch_budget: u64 = max(u64), admission: ^Case_Admission = nil,
) -> physics.Status
{
	case_admission_clear(admission);
	if c.state != .Ready || request == nil || target < -1 || target >= c.node_count
	{
		return .Invalid_Argument;
	}
	if case_path_admission(c) != .Ok
	{
		return .Capacity_Missing;
	}
	for value in ([6]f32{request.normal.x, request.normal.y, request.normal.z,
		request.tangent.x, request.tangent.y, request.tangent.z})
	{
		if !(abs(value) <= core_math.F32_MAX)
		{
			return .Invalid_Argument;
		}
	}
	if !(abs(request.offset) <= core_math.F64_MAX) || u8(request.extent) > u8(Slice_Extent.Perspective) ||
		abs(f64(math.vector3_dot(request.normal, request.normal)) - 1) > 1e-4 ||
		abs(f64(math.vector3_dot(request.tangent, request.tangent)) - 1) > 1e-4 ||
		abs(math.vector3_dot(request.normal, request.tangent)) > 1e-4
	{
		return .Invalid_Argument;
	}
	if request.extent == .Perspective
	{
		if slice_perspective_validate(request) != .Ok
		{
			return .Invalid_Argument;
		}
	}
	else if !(abs(request.minimum) <= core_math.F32_MAX) || !(abs(request.maximum) <= core_math.F32_MAX) ||
		request.minimum >= request.maximum
	{
		return .Invalid_Argument;
	}
	head, tail: int = -1, -1;
	count: int;
	maximum_proxy_triangles: int;
	published: collections.Presence_Status = .Missing;
	defer if published == .Missing
	{
		for head >= 0
		{
			node: ^Fracture_Node = case_node(c, head);
			head = node.pending_next;
			node.pending_next = -1;
		}
	}
	first, limit: int = 0, c.node_count;
	if target >= 0
	{
		first, limit = target, target+1;
	}
	for index: int = first; index < limit; index += 1
	{
		node: ^Fracture_Node = case_node(c, index);
		if node.state != .Live
		{
			continue;
		}
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&c.world, node.body);
		if status != .Ok
		{
			return status;
		}
		if node.geometry == .Convex_Compound
		{
			if case_convex_request_section(node, body.pose, request) == .Missing
			{
				continue;
			}
		}
		else if node.geometry == .Mesh
		{
			if case_mesh_request_section(node, body.pose, request) == .Missing
			{
				continue;
			}
		}
		else if request.extent == .Perspective
		{
			if slice_perspective_section(&node.source.hull, body.pose, request) == .Missing
			{
				continue;
			}
		}
		else
		{
			inverse: physics.Quaternion = math.quaternion_conjugate(body.pose.orientation);
			normal: physics.Vector3 = math.quaternion_transform(request.normal, inverse);
			tangent: physics.Vector3 = math.quaternion_transform(request.tangent, inverse);
			offset: f64 = request.offset - (f64(request.normal.x) * f64(body.pose.position.x) +
				f64(request.normal.y) * f64(body.pose.position.y) + f64(request.normal.z) * f64(body.pose.position.z));
			projection_origin: f64 = f64(request.tangent.x) * f64(body.pose.position.x) +
				f64(request.tangent.y) * f64(body.pose.position.y) + f64(request.tangent.z) * f64(body.pose.position.z);
			lower, upper: f64 = core_math.F64_MAX, -core_math.F64_MAX;
			tangent_lower, tangent_upper: f64 = core_math.F64_MAX, -core_math.F64_MAX;
			hull: ^physics.Convex_Hull = &node.source.hull;
			// project the actual plane section, not the larger silhouette of the hull.
			// native face rings already own every closed edge, with no new scratch
			for face: int = 0; face < int(hull.face_start_indices.length); face += 1
			{
				start: int = int(hull.face_start_indices.memory[face]);
				end: int = int(hull.face_start_indices.memory[face + 1]) if face + 1 < int(hull.face_start_indices.length) else int(hull.face_vertex_indices.length);
				for edge: int = start; edge < end; edge += 1
				{
					next: int = edge + 1 if edge + 1 < end else start;
					a: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[edge]));
					b: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[next]));
					da: f64 = f64(normal.x) * f64(a.x) + f64(normal.y) * f64(a.y) + f64(normal.z) * f64(a.z) - offset;
					db: f64 = f64(normal.x) * f64(b.x) + f64(normal.y) * f64(b.y) + f64(normal.z) * f64(b.z) - offset;
					lower, upper = min(lower, da), max(upper, da);
					if (da <= 0 && db >= 0) || (da >= 0 && db <= 0)
					{
						pa: f64 = projection_origin + f64(tangent.x) * f64(a.x) + f64(tangent.y) * f64(a.y) + f64(tangent.z) * f64(a.z);
						pb: f64 = projection_origin + f64(tangent.x) * f64(b.x) + f64(tangent.y) * f64(b.y) + f64(tangent.z) * f64(b.z);
						if da == db
						{
							tangent_lower = min(tangent_lower, min(pa, pb));
							tangent_upper = max(tangent_upper, max(pa, pb));
						}
						else
						{
							projection: f64 = pa + (pb - pa) * (da / (da - db));
							tangent_lower, tangent_upper = min(tangent_lower, projection), max(tangent_upper, projection);
						}
					}
				}
			}
			if lower >= 0 || upper <= 0 || tangent_upper < f64(request.minimum) || tangent_lower > f64(request.maximum)
			{
				continue;
			}
		}
		if node.geometry == .Mesh
		{
			maximum_proxy_triangles = max(maximum_proxy_triangles,
				len(node.proxy.exterior)/3+len(node.proxy.interior)/3);
		}
		if tail >= 0
		{
			case_node(c, tail).pending_next = index;
		}
		else
		{
			head = index;
		}
		node.pending_next = -1;
		tail = index;
		count += 1;
	}
	if count == 0
	{
		return .Not_Found;
	}
	before: u64 = case_path_admitted_bytes(c);
	byte_limit: u64 = case_byte_limit(before, scratch_budget);
	budget: Case_Budget = {pool_limit=byte_limit, step_limit=max(u64), admission=admission};
	step_slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	if maximum_proxy_triangles > max(int)/12 ||
		case_path_next_step_slots(c, step_slots[:]) != .Ok ||
		case_path_scratch_admit(c, 0, {}, budget, 12*maximum_proxy_triangles, step_slots) != .Ok
	{
		return .Capacity_Missing;
	}
	c.path.scratch_byte_limit = byte_limit;
	c.pending_node = head;
	c.pending_head = 0;
	c.pending_count = count;
	c.request = request^;
	c.last_cut_status = .Ok;
	c.last_clip_status = .Ok;
	published = .Present;
	return .Ok;
}

case_cut_next :: proc (c: ^Case, budget: Case_Budget = UNBOUNDED_CASE_BUDGET) -> physics.Status
{
	index: int = c.pending_node;
	node: ^Fracture_Node = case_node(c, index);
	if node.geometry == .Convex_Compound || (c.fragment_collider == .Convex_Compound && c.path.ray_count > 2)
	{
		return case_convex_cut_next(c, budget);
	}
	if c.path.ray_count > 2 || node.geometry == .Mesh
	{
		return case_path_cut_next(c, budget);
	}
	c.last_clip_status = .Ok;
	status: physics.Status;
	if !destruction.session_has_outstanding_requests(&c.session)
	{
		parent: physics.Body_State;
		parent, status = physics.body_get(&c.world, node.body);
		if status != .Ok
		{
			return status;
		}
		section_pose: physics.Rigid_Pose = parent.pose;
		if c.path.ray_count > 0
		{
			section_pose = {position=node.root_offset, orientation={w=1}};
		}
		if c.request.extent == .Perspective && slice_perspective_section(&node.source.hull, section_pose, &c.request) == .Missing
		{
			c.last_cut_status = .Ok;
			c.operation = "perspective target miss";
			case_path_clear_request(c);
			return .Ok;
		}
		normal: physics.Vector3 = math.quaternion_transform(c.request.normal, math.quaternion_conjugate(section_pose.orientation));
		offset: f64 = c.request.offset - (f64(c.request.normal.x) * f64(section_pose.position.x) +
			f64(c.request.normal.y) * f64(section_pose.position.y) + f64(c.request.normal.z) * f64(section_pose.position.z));
		c.operation = "cut capacity preflight";
		limits: destruction.Fracture_Limits;
		limits, status = case_cut_capacity(c, node, budget);
		if status != .Ok
		{
			return status;
		}
		c.operation = "cut admission";
		submit_status: destruction.Session_Status;
		allocation: memory.Memory_Status;
		_, submit_status = destruction.session_submit_cut(&c.session, node.token, {normal=normal, offset=offset}, u64(c.cut_count + 1), limits,
			&allocation if budget.admission != nil else nil);
		if submit_status != .Ok
		{
			_ = case_allocation_status(allocation, budget.admission);
			return .Capacity_Missing if submit_status == .Capacity_Missing else .Invalid_Description;
		}
	}
	c.operation = "clip and cook";
	if c.session.cut.state == .Empty && destruction.session_execute(&c.session, .Mailbox) != .Ok
	{
		return .Invalid_Description;
	}
	c.operation = "physical cut commit";
	commit_status: destruction.Session_Status;
	backing: memory.Backing_Budget = case_backing_budget(c, budget);
	_, commit_status = destruction.session_commit(&c.session, 1,
		backing=&backing if backing.available != max(u64) || budget.admission != nil else nil);
	if commit_status != .Ok
	{
		case_admission_backing(budget.admission, backing);
		#partial switch commit_status
		{
		case .Capacity_Missing: return .Capacity_Missing;
		case .Cleanup_Blocked: return .Shape_In_Use;
		}
		return .Invalid_Description;
	}
	change: destruction.Session_Change = destruction.session_changes(&c.session)[0];
	c.last_cut_status, c.last_clip_status = change.publication.status, change.clip_status;
	outcome: cooking.Cut_Outcome = destruction.session_change_outcome(change);
	if outcome != .Complete
	{
		if destruction.session_acknowledge_changes(&c.session) != .Ok ||
			change.cut_status == .Cleanup_Blocked || change.publication.status == .Cleanup_Failed
		{
			return .Shape_In_Use;
		}
		if change.cut_status == .Capacity_Missing || change.publication.status == .Capacity_Missing ||
			change.cook_status == .Capacity_Missing || backing.allocation == .Out_Of_Memory
		{
			case_admission_backing(budget.admission, backing);
			return .Capacity_Missing;
		}
		if outcome == .No_Cut || outcome == .Numerical_Refusal
		{
			case_path_clear_request(c);
			return .Ok;
		}
		return .Invalid_Description;
	}
	record: ^Cut_Record = case_cut_record(c, c.cut_count);
	node.state = .Retired;
	if node.depth == 0
	{
		c.parents[node.root] = physics.body_handle_invalid();
	}
	c.latest_cut_parent = index;
	c.latest_cut_children = {c.node_count, c.node_count + 1};
	for token, side in change.children
	{
		geometry: destruction.Session_Geometry;
		geometry_status: destruction.Session_Status;
		geometry, geometry_status = destruction.session_geometry(&c.session, token);
		body: physics.Body_Handle = change.output.fragments[side].body;
		if geometry_status != .Ok
		{
			return .Invalid_Description;
		}
		child: ^Fracture_Node = &record.nodes[side];
		child^ = {root=node.root, parent=index, depth=geometry.depth, source=geometry.hull,
			mass=geometry.mass, body=body, face_kinds=geometry.faces, pending_next=-1,
			root_offset=math.vector3_add(node.root_offset, geometry.hull.center), token=token};
		c.node_count += 1;
		// the blade response remains scene policy, applied once to inherited motion
		sign: f32 = 1 if side == 0 else -1;
		state: physics.Body_State;
		state, status = physics.body_get(&c.world, body);
		if status == .Ok
		{
			normal_world, tangent_world: physics.Vector3 = c.request.normal, c.request.tangent;
			if c.path.ray_count > 0
			{
				normal_world = math.quaternion_transform(normal_world, state.pose.orientation);
				tangent_world = math.quaternion_transform(tangent_world, state.pose.orientation);
			}
			impulse: physics.Vector3 = math.vector3_scale(normal_world, sign * geometry.mass * 0.35);
			state.velocity.linear = math.vector3_add(state.velocity.linear,
				math.vector3_scale(impulse, state.local_inertia.inverse_mass));
			state.velocity.angular = math.vector3_add(state.velocity.angular, math.vector3_scale(tangent_world, sign * 0.45));
			status = physics.body_set_velocity(&c.world, body, state.velocity);
		}
		if status != .Ok
		{
			return status;
		}
	}
	mesh_cut.destroy(&node.visual);
	c.operation = "retire cut source";
	if destruction.session_acknowledge_changes(&c.session) != .Ok
	{
		return .Shape_In_Use;
	}
	if node.depth == 0
	{
		status = physics.shape_remove(&c.world, c.original_shapes[node.root]);
		if status != .Ok
		{
			return status;
		}
		c.original_shapes[node.root] = physics.shape_handle_invalid();
	}
	case_path_clear_request(c);
	c.cut_count += 1;
	c.topology_revision += 1;
	c.body_count += 1;
	c.operation = "ready";
	return .Ok;
}
