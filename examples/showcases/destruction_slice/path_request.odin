// immutable root-space pointer paths target exactly one retained piece
package destruction_slice

import collections "entasis:collections"
import math "entasis:math"
import memory "entasis:memory"

import core_math "core:math"
import cooking "entasis:cooking"
import physics "entasis:physics"
import mesh_cut "mesh_cut"

Path_Cut_State :: enum u8
{
	Empty,
	Requested,
	Preparing,
	Added,
	Retirement_Blocked,
}

Path_Cut :: struct
{
	state: Path_Cut_State,
	origin: physics.Vector3,
	rays: memory.Buffer(physics.Vector3),
	coordinates: memory.Buffer([3]f32),
	points: memory.Buffer(mesh_cut.Path_Point),
	positions: memory.Buffer([3]f32),
	seams: memory.Buffer(mesh_cut.Path_Seam),
	cap_indices: memory.Buffer(int),
	proxy_vertices: memory.Buffer(Case_Proxy_Vertex),
	proxy_faces: memory.Buffer(Case_Proxy_Face),
	proxy_links: memory.Buffer(Case_Proxy_Link),
	proxy_identities: memory.Buffer(i32),
	ray_count: int,
	scratch_byte_limit: u64,
	proxies: [2]mesh_cut.Mesh,
	cooked: [2]cooking.Cooked_Mesh,
	shapes: [2]physics.Shape_Handle,
	bodies: [2]physics.Body_Handle,
	masses: [2]f32,
	centers: [2]physics.Vector3,
	descriptions: [2]physics.Body_Description,
	added: int,
}

// count new simultaneous slots before any pool growth can move a scratch view
case_path_scratch_slot :: proc(buffer: memory.Buffer($T), required: int,
	slots: []int) -> physics.Status
{
	if required < 0 || required > (1<<memory.MAXIMUM_SPAN_SIZE_POWER)/size_of(T)
	{
		return .Capacity_Missing;
	}
	if required <= int(buffer.length)
	{
		return .Ok;
	}
	power: int;
	status: memory.Memory_Status;
	power, status = memory.buffer_pool_power_for_count(T, required);
	if status != .Ok
	{
		return .Capacity_Missing;
	}
	slots[power] += 1;
	return .Ok;
}

case_path_admit_slots :: proc(c: ^Case, slots: []int, budget: Case_Budget) -> physics.Status
{
	return convex_partition_admit_slots(&c.storage_pool, &c.source_context.pool, slots,
		case_convex_backing_limit(c, budget), budget.admission);
}

case_path_next_step_slots :: proc(c: ^Case, slots: []int) -> physics.Status
{
	records: int;
	status: physics.Status;
	records, status = case_record_block_requirement(c);
	if status != .Ok || case_path_scratch_slot(memory.Buffer(Cut_Record){}, records, slots) != .Ok
	{
		return .Capacity_Missing;
	}
	return case_collision_scratch_slots(c, slots);
}

// the existing storage pool owns backing and accounts retained blocks, including
// old buffers while replacements are acquired. no view survives this boundary
case_path_scratch_admit :: proc(c: ^Case, rays: int, required: mesh_cut.Path_Workspace_Counts,
	budget: Case_Budget, proxy_faces: int = 0, step_slots: [memory.BUFFER_POOL_POWER_COUNT]int = {}) -> physics.Status
{
	if proxy_faces < 0 || proxy_faces > max(int)/6
	{
		return .Capacity_Missing;
	}
	proxy_vertices: int = proxy_faces*3;
	proxy_identities: int = proxy_faces*6;
	coordinates: int = rays if required.points > 0 else 0;
	slots: [memory.BUFFER_POOL_POWER_COUNT]int = step_slots;
	if case_path_scratch_slot(c.path.rays, rays, slots[:]) != .Ok ||
		case_path_scratch_slot(c.path.coordinates, coordinates, slots[:]) != .Ok ||
		case_path_scratch_slot(c.path.points, required.points, slots[:]) != .Ok ||
		case_path_scratch_slot(c.path.positions, required.positions, slots[:]) != .Ok ||
		case_path_scratch_slot(c.path.seams, required.seams, slots[:]) != .Ok ||
		case_path_scratch_slot(c.path.cap_indices, required.cap_indices, slots[:]) != .Ok ||
		case_path_scratch_slot(c.path.proxy_vertices, proxy_vertices, slots[:]) != .Ok ||
		case_path_scratch_slot(c.path.proxy_faces, proxy_faces, slots[:]) != .Ok ||
		case_path_scratch_slot(c.path.proxy_links, proxy_vertices, slots[:]) != .Ok ||
		case_path_scratch_slot(c.path.proxy_identities, proxy_identities, slots[:]) != .Ok
	{
		return .Capacity_Missing;
	}
	if case_path_admit_slots(c, slots[:], budget) != .Ok
	{
		return .Capacity_Missing;
	}
	if rays > int(c.path.rays.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.path.rays, rays, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if coordinates > int(c.path.coordinates.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.path.coordinates, coordinates, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if required.points > int(c.path.points.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.path.points, required.points, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if required.positions > int(c.path.positions.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.path.positions, required.positions, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if required.seams > int(c.path.seams.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.path.seams, required.seams, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if required.cap_indices > int(c.path.cap_indices.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.path.cap_indices, required.cap_indices, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if proxy_vertices > int(c.path.proxy_vertices.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.path.proxy_vertices, proxy_vertices, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if proxy_faces > int(c.path.proxy_faces.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.path.proxy_faces, proxy_faces, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if proxy_vertices > int(c.path.proxy_links.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.path.proxy_links, proxy_vertices, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if proxy_identities > int(c.path.proxy_identities.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(&c.storage_pool, &c.path.proxy_identities, proxy_identities, 0), budget.admission) != .Ok
	{
		return .Capacity_Missing;
	}
	return .Ok;
}

case_path_admission :: proc(c: ^Case) -> physics.Status
{
	return .Capacity_Missing if c.pending_head < c.pending_count || c.path.state != .Empty else .Ok;
}

case_request_path :: proc (
	c: ^Case, target: int, origin: physics.Vector3, rays: []physics.Vector3,
	scratch_budget: u64 = max(u64), admission: ^Case_Admission = nil,
) -> physics.Status
{
	case_admission_clear(admission);
	if c.state != .Ready || target < 0 || target >= c.node_count || len(rays) < 2 ||
		len(rays) > (1<<memory.MAXIMUM_SPAN_SIZE_POWER)/size_of(physics.Vector3)
	{
		return .Invalid_Argument;
	}
	busy: physics.Status = case_path_admission(c);
	if busy != .Ok
	{
		return busy;
	}
	for value in ([3]f32{origin.x, origin.y, origin.z})
	{
		if !(abs(value) <= core_math.F32_MAX)
		{
			return .Invalid_Argument;
		}
	}
	for ray in rays
	{
		length_squared: f64;
		for value in ([3]f32{ray.x, ray.y, ray.z})
		{
			if !(abs(value) <= core_math.F32_MAX)
			{
				return .Invalid_Argument;
			}
			length_squared += f64(value)*f64(value);
		}
		if length_squared == 0
		{
			return .Invalid_Argument;
		}
	}
	node: ^Fracture_Node = case_node(c, target);
	if node.state != .Live
	{
		return .Not_Found;
	}
	first: physics.Vector3 = case_path_unit_ray(rays[0]);
	last: physics.Vector3 = case_path_unit_ray(rays[len(rays)-1]);
	cross: physics.Vector3 = math.vector3_cross(first, last);
	if math.vector3_length_squared(cross) <= 1e-16
	{
		return .Not_Found;
	}
	normal: physics.Vector3 = math.vector3_normalize(cross);
	request: Slice_Request = {normal=normal, tangent=math.vector3_normalize(math.vector3_subtract(last, first)),
		offset=f64(normal.x)*f64(origin.x)+f64(normal.y)*f64(origin.y)+f64(normal.z)*f64(origin.z),
		extent=.Perspective, origin=origin,
		boundaries={math.vector3_normalize(math.vector3_cross(normal, first)),
			math.vector3_normalize(math.vector3_cross(last, normal))}};
	if len(rays) == 2 && node.geometry == .Hull &&
		slice_perspective_section(&node.source.hull,
			{position=node.root_offset, orientation={w=1}}, &request) == .Missing
	{
		return .Not_Found;
	}
	before: u64 = case_path_admitted_bytes(c);
	limit: u64 = case_byte_limit(before, scratch_budget);
	budget: Case_Budget = {pool_limit=limit, step_limit=max(u64), admission=admission};
	requirements: mesh_cut.Path_Workspace_Counts;
	if len(rays) > 2 || node.geometry != .Hull
	{
		requirements.points = len(rays);
	}
	step_slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	if requirements.points == 0 && case_path_next_step_slots(c, step_slots[:]) != .Ok
	{
		return .Capacity_Missing;
	}
	if case_path_scratch_admit(c, len(rays), requirements, budget, step_slots=step_slots) != .Ok
	{
		return .Capacity_Missing;
	}
	for ray, index in rays
	{
		unit: physics.Vector3 = case_path_unit_ray(ray);
		c.path.rays.memory[index] = unit;
		if requirements.points > 0
		{
			c.path.coordinates.memory[index] = {unit.x, unit.y, unit.z};
		}
	}
	if len(rays) > 2
	{
		frame_status: mesh_cut.Status;
		_, frame_status = mesh_cut.path_frame({origin.x, origin.y, origin.z},
			c.path.coordinates.memory[:len(rays)], c.path.points.memory[:len(rays)]);
		if frame_status == .Unsupported_Path || frame_status == .No_Cut
		{
			return .Not_Found;
		}
		if frame_status != .Ok
		{
			return .Capacity_Missing if frame_status == .Out_Of_Memory else .Invalid_Argument;
		}
	}
	if requirements.points > 0 && case_path_next_step_slots(c, step_slots[:]) != .Ok
	{
		return .Capacity_Missing;
	}
	if requirements.points > 0 && c.fragment_collider == .Convex_Compound
	{
		vertices, triangles: int = len(node.visual.vertices), len(node.visual.exterior)/3+len(node.visual.interior)/3;
		if node.geometry == .Hull
		{
			triangles = int(node.source.hull.face_vertex_indices.length)-2*int(node.source.hull.face_start_indices.length);
			if triangles > max(int)/3
			{
				return .Capacity_Missing;
			}
			vertices = 3*triangles;
		}
		frame_status: mesh_cut.Status;
		requirements, frame_status = mesh_cut.path_workspace_requirements(vertices, triangles, len(rays));
		if frame_status != .Ok
		{
			return .Capacity_Missing;
		}
		if case_path_scratch_admit(c, len(rays), requirements, budget, step_slots=step_slots) != .Ok
		{
			return .Capacity_Missing;
		}
		count: int = node.cell_count if node.geometry == .Convex_Compound else 1;
		if convex_partition_workspace_reserve(&c.convex, &c.storage_pool, count, len(rays)-1,
			case_convex_backing_limit(c, budget), &c.source_context, admission) != .Ok ||
			case_path_admit_slots(c, step_slots[:], budget) != .Ok
		{
			return .Capacity_Missing;
		}
	}
	else if requirements.points > 0
	{
		vertices, triangles: int = len(node.proxy.vertices), (len(node.proxy.exterior)+len(node.proxy.interior))/3;
		if node.geometry == .Hull
		{
			triangles = int(node.source.hull.face_vertex_indices.length)-2*int(node.source.hull.face_start_indices.length);
			if triangles > max(int)/3
			{
				return .Capacity_Missing;
			}
			vertices = 3*triangles;
		}
		// reserve the unarranged proxy estimate now. exact arranged output is
		// admitted before repair under this same request growth budget
		if triangles > max(int)/12/(len(rays)-1)
		{
			return .Capacity_Missing;
		}
		proxy_faces: int = 12*triangles*(len(rays)-1);
		if node.geometry == .Mesh
		{
			vertices = max(vertices, len(node.visual.vertices));
			triangles = max(triangles, (len(node.visual.exterior)+len(node.visual.interior))/3);
		}
		frame_status: mesh_cut.Status;
		requirements, frame_status = mesh_cut.path_workspace_requirements(vertices, triangles, len(rays));
		if frame_status != .Ok
		{
			return .Capacity_Missing;
		}
		if case_path_scratch_admit(c, len(rays), requirements, budget, proxy_faces, step_slots) != .Ok
		{
			return .Capacity_Missing;
		}
	}
	c.path.scratch_byte_limit = limit;
	c.path.origin, c.path.ray_count, c.path.state = origin, len(rays), .Requested;
	c.pending_node, c.pending_head, c.pending_count = target, 0, 1;
	node.pending_next = -1;
	c.request = request;
	c.last_cut_status, c.last_clip_status = .Ok, .Ok;
	return .Ok;
}

case_path_unit_ray :: proc "contextless" (ray: physics.Vector3) -> physics.Vector3
{
	length: f64 = core_math.sqrt(f64(ray.x)*f64(ray.x)+f64(ray.y)*f64(ray.y)+f64(ray.z)*f64(ray.z));
	return {f32(f64(ray.x)/length), f32(f64(ray.y)/length), f32(f64(ray.z)/length)};
}

// clip each actual proxy section segment, retaining concave gaps between triangles
case_mesh_request_section :: proc "contextless" (
	node: ^Fracture_Node, pose: physics.Rigid_Pose, request: ^Slice_Request,
) -> collections.Presence_Status
{
	lower, upper: f64 = core_math.F64_MAX, -core_math.F64_MAX;
	hit: collections.Presence_Status = .Missing;
	for indices in ([2][]u32{node.proxy.exterior, node.proxy.interior})
	{
		for index: int = 0; index < len(indices); index += 3
		{
			points: [3][3]f64;
			distances: [3]f64;
			for corner: int = 0; corner < 3; corner += 1
			{
				position: [3]f32 = node.proxy.vertices[indices[index+corner]].position;
				world: physics.Vector3 = physics.rigid_pose_transform(math.vector3_subtract({position.x, position.y, position.z}, node.root_offset), pose);
				points[corner] = {f64(world.x), f64(world.y), f64(world.z)};
				distances[corner] = f64(request.normal.x)*points[corner].x+
					f64(request.normal.y)*points[corner].y+f64(request.normal.z)*points[corner].z-request.offset;
				lower, upper = min(lower, distances[corner]), max(upper, distances[corner]);
			}
			segment: [2][3]f64;
			count: int;
			for edge: int = 0; edge < 3; edge += 1
			{
				next: int = (edge+1)%3;
				a, b: f64 = distances[edge], distances[next];
				if (a <= 0 && b >= 0) || (a >= 0 && b <= 0)
				{
					point: [3]f64 = points[edge];
					if a != b
					{
						point += (points[next]-points[edge])*(a/(a-b));
					}
					if count == 0 || (count == 1 && point != segment[0])
					{
						segment[count] = point;
						count += 1;
					}
				}
			}
			if count == 0
			{
				continue;
			}
			if count == 1
			{
				segment[1] = segment[0];
			}
			minimum, maximum: f64 = 0, 1;
			for side: int = 0; side < 2; side += 1
			{
				normal: physics.Vector3 = request.boundaries[side];
				offset: f64 = f64(normal.x)*f64(request.origin.x)+f64(normal.y)*f64(request.origin.y)+f64(normal.z)*f64(request.origin.z);
				if request.extent == .Parallel
				{
					normal, offset = request.tangent, f64(request.minimum);
					if side == 1
					{
						normal, offset = math.vector3_negate(normal), -f64(request.maximum);
					}
				}
				a: f64 = f64(normal.x)*segment[0].x+f64(normal.y)*segment[0].y+f64(normal.z)*segment[0].z-offset;
				b: f64 = f64(normal.x)*segment[1].x+f64(normal.y)*segment[1].y+f64(normal.z)*segment[1].z-offset;
				if a < 0 && b < 0
				{
					maximum = -1;
					break;
				}
				if a < 0
				{
					minimum = max(minimum, a/(a-b));
				}
				else if b < 0
				{
					maximum = min(maximum, a/(a-b));
				}
			}
			if minimum <= maximum
			{
				hit = .Present;
			}
		}
	}
	return hit if lower < 0 && upper > 0 else .Missing;
}
