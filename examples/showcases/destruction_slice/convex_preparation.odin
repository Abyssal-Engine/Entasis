// root-frame cells are partitioned before native copies or successor bodies exist
package destruction_slice

import math "entasis:math"
import core_math "core:math"
import cooking "entasis:cooking"
import physics "entasis:physics"
import mesh_cut "mesh_cut"
import collections "entasis:collections"

// finite legacy sections use actual cells at the current pose
case_convex_request_section :: proc "contextless" (node: ^Fracture_Node,
	pose: physics.Rigid_Pose, request: ^Slice_Request) -> collections.Presence_Status
{
	for &cell in node.cells.memory[:node.cell_count]
	{
		cell_pose: physics.Rigid_Pose = {
			position=math.vector3_add(pose.position, math.quaternion_transform(
				math.vector3_subtract(cell.root_center, node.root_offset), pose.orientation)), orientation=pose.orientation};
		if request.extent == .Perspective
		{
			if slice_perspective_section(&cell.cooked.hull, cell_pose, request) == .Present
			{
				return .Present;
			}
			continue;
		}
		lower, upper: f64 = core_math.F64_MAX, -core_math.F64_MAX;
		minimum, maximum: f64 = core_math.F64_MAX, -core_math.F64_MAX;
		hull := &cell.cooked.hull;
		for face: int = 0; face < int(hull.face_start_indices.length); face += 1
		{
			start: int = int(hull.face_start_indices.memory[face]);
			end: int = int(hull.face_vertex_indices.length);
			if face+1 < int(hull.face_start_indices.length)
			{
				end = int(hull.face_start_indices.memory[face+1]);
			}
			for edge: int = start; edge < end; edge += 1
			{
				next: int = start if edge+1 == end else edge+1;
				a: physics.Vector3 = math.vector3_add(cell_pose.position, math.quaternion_transform(
					physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[edge])), cell_pose.orientation));
				b: physics.Vector3 = math.vector3_add(cell_pose.position, math.quaternion_transform(
					physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[next])), cell_pose.orientation));
				da: f64 = f64(request.normal.x)*f64(a.x)+f64(request.normal.y)*f64(a.y)+f64(request.normal.z)*f64(a.z)-request.offset;
				db: f64 = f64(request.normal.x)*f64(b.x)+f64(request.normal.y)*f64(b.y)+f64(request.normal.z)*f64(b.z)-request.offset;
				lower, upper = min(lower, da), max(upper, da);
				if (da <= 0 && db >= 0) || (da >= 0 && db <= 0)
				{
					pa: f64 = f64(request.tangent.x)*f64(a.x)+f64(request.tangent.y)*f64(a.y)+f64(request.tangent.z)*f64(a.z);
					pb: f64 = f64(request.tangent.x)*f64(b.x)+f64(request.tangent.y)*f64(b.y)+f64(request.tangent.z)*f64(b.z);
					if da == db
					{
						minimum, maximum = min(minimum, pa, pb), max(maximum, pa, pb);
					}
					else
					{
						value: f64 = pa+(pb-pa)*(da/(da-db));
						minimum, maximum = min(minimum, value), max(maximum, value);
					}
				}
			}
		}
		if lower < 0 && upper > 0 && maximum >= f64(request.minimum) && minimum <= f64(request.maximum)
		{
			return .Present;
		}
	}
	return .Missing;
}

// use all retained physical cell vertices, without replacing the visible silhouette
case_convex_extend_endpoints :: proc(sources: []Convex_Partition_Source, origin: physics.Vector3,
	rays: [][3]f32, points: []mesh_cut.Path_Point) -> physics.Status
{
	frame: mesh_cut.Path_Frame;
	status: mesh_cut.Status;
	frame, status = mesh_cut.path_frame({origin.x, origin.y, origin.z}, rays, points);
	if status != .Ok
	{
		return case_path_mesh_status(status);
	}
	minimum, maximum: f64 = frame.points[0].u, frame.points[len(frame.points)-1].u;
	for source in sources
	{
		for vertex: int = 0; vertex < int(source.hull.point_count); vertex += 1
		{
			p: physics.Vector3 = math.vector3_add(source.root_center, physics.convex_hull_get_point(source.hull, vertex));
			point: [3]f64 = {f64(p.x)-frame.origin.x, f64(p.y)-frame.origin.y, f64(p.z)-frame.origin.z};
			depth: f64 = mesh_cut.path_dot(point, frame.forward);
			if depth <= 0
			{
				return .Not_Found;
			}
			progress: f64 = mesh_cut.path_dot(point, frame.u)/depth;
			minimum, maximum = min(minimum, progress), max(maximum, progress);
		}
	}
	margin: f64 = 64*f64(core_math.F32_EPSILON)*max(1, abs(minimum), abs(maximum));
	for side: int = 0; side < 2; side += 1
	{
		segment: int = 0 if side == 0 else len(frame.points)-2;
		a, b: mesh_cut.Path_Point = frame.points[segment], frame.points[segment+1];
		progress: f64 = minimum-margin if side == 0 else maximum+margin;
		slope: f64 = (b.v-a.v)/(b.u-a.u);
		value: f64 = a.v+slope*(progress-a.u);
		ray: [3]f64 = frame.u*progress+frame.v*value+frame.forward;
		index: int = 0 if side == 0 else len(rays)-1;
		rays[index] = {f32(ray.x), f32(ray.y), f32(ray.z)};
	}
	return .Ok;
}

case_convex_native_capacity :: proc(c: ^Case) -> physics.Status
{
	leaves: i64 = i64(c.convex.output_count)+2;
	for index: int = 0; index < c.node_count; index += 1
	{
		node: ^Fracture_Node = case_node(c, index);
		if node.state == .Live
		{
			leaves += i64(node.leaf_count) if node.geometry == .Convex_Compound else 1;
			leaves += 1;
		}
	}
	if leaves > i64(max(i32))
	{
		return .Capacity_Missing;
	}
	if leaves <= i64(c.description.capacity.shapes_per_type)
	{
		return .Ok;
	}
	hints: physics.Capacity_Hints = c.description.capacity;
	hints.shapes_per_type = i32(max(leaves, min(i64(max(i32)), 2*i64(hints.shapes_per_type))));
	status: physics.Status = physics.world_ensure_capacity(&c.world, hints);
	if status == .Ok
	{
		c.description.capacity = hints;
	}
	return status;
}

case_convex_prepare :: proc(c: ^Case, node: ^Fracture_Node, parent: physics.Body_State,
	budget: Case_Budget = UNBOUNDED_CASE_BUDGET) -> physics.Status
{
	c.convex.last_rejection = .None;
	c.convex.last_cooking_rejection = .None;
	p: ^Path_Cut = &c.path;
	p.state = .Preparing;
	for side: int = 0; side < 2; side += 1
	{
		p.shapes[side], p.bodies[side] = physics.shape_handle_invalid(), physics.body_handle_invalid();
	}
	status: physics.Status = case_cut_storage_prepare(c, node, budget);
	if status != .Ok
	{
		return status;
	}
	count: int = node.cell_count if node.geometry == .Convex_Compound else 1;
	segments: int = max(1, p.ray_count-1);
	status = convex_partition_workspace_reserve(&c.convex, &c.storage_pool, count, segments,
		case_convex_backing_limit(c, budget), &c.source_context, budget.admission);
	if status != .Ok
	{
		return status;
	}
	sources: []Convex_Partition_Source = c.convex.sources.memory[:count];
	if node.geometry == .Hull
	{
		tensor: physics.Symmetric3x3;
		tensor, status = convex_cell_tensor(parent.local_inertia.inverse_inertia_tensor);
		if status != .Ok
		{
			return status;
		}
		sources[0] = {hull=&node.source.hull, root_center=node.root_offset,
			volume=cooking.fracture_recipe_volume(&node.source.hull), mass=node.mass, tensor=tensor};
	}
	else
	{
		for &cell, index in node.cells.memory[:count]
		{
			sources[index] = {hull=&cell.cooked.hull, root_center=cell.root_center,
				volume=cell.volume, mass=cell.mass, tensor=cell.tensor};
		}
	}
	normal: physics.Vector3 = c.request.normal;
	offset: f64 = c.request.offset;
	origin: physics.Vector3 = p.origin;
	frame: mesh_cut.Path_Frame;
	plane_points: [2]mesh_cut.Path_Point = {{u=-1}, {u=1}};
	rays: [][3]f32;
	workspace: mesh_cut.Path_Workspace;
	extent: Convex_Partition_Extent = .Perspective;
	endpoints: [2][3]f32;
	if p.ray_count > 0
	{
		rays = p.coordinates.memory[:p.ray_count];
		for ray, index in p.rays.memory[:p.ray_count]
		{
			rays[index] = {ray.x, ray.y, ray.z};
		}
		workspace = {points=p.points.memory[:p.ray_count], positions=p.positions.memory[:p.positions.length],
			seams=p.seams.memory[:p.seams.length], cap_indices=p.cap_indices.memory[:p.cap_indices.length]};
		endpoints = {rays[0], rays[len(rays)-1]};
		status = case_convex_extend_endpoints(sources, origin, rays, workspace.points);
		if status != .Ok
		{
			if status == .Not_Found
			{
				c.operation = "convex endpoint target miss";
			}
			return status;
		}
		frame_status: mesh_cut.Status;
		frame, frame_status = mesh_cut.path_frame({origin.x, origin.y, origin.z}, rays, workspace.points);
		if frame_status != .Ok
		{
			return case_path_mesh_status(frame_status);
		}
	}
	else
	{
		extent = .Plane;
		normal = math.quaternion_transform(c.request.normal, math.quaternion_conjugate(parent.pose.orientation));
		offset = c.request.offset-f64(c.request.normal.x)*f64(parent.pose.position.x)-
			f64(c.request.normal.y)*f64(parent.pose.position.y)-f64(c.request.normal.z)*f64(parent.pose.position.z)+
			f64(normal.x)*f64(node.root_offset.x)+f64(normal.y)*f64(node.root_offset.y)+f64(normal.z)*f64(node.root_offset.z);
		axis: physics.Vector3 = {x=1};
		if abs(normal.x) > 0.8
		{
			axis = {y=1};
		}
		u: physics.Vector3 = math.vector3_normalize(math.vector3_cross(axis, normal));
		forward: physics.Vector3 = math.vector3_cross(u, normal);
		frame = {origin={f64(normal.x)*offset, f64(normal.y)*offset, f64(normal.z)*offset},
			u={f64(u.x), f64(u.y), f64(u.z)}, v={f64(normal.x), f64(normal.y), f64(normal.z)},
			forward={f64(forward.x), f64(forward.y), f64(forward.z)}, points=plane_points[:]};
	}
	kind: cooking.Convex_Cut_Kind;
	kind, status = convex_partition_prepare(&c.convex, sources, &frame, &c.source_context, &c.storage_pool,
		case_convex_backing_limit(c, budget), extent, budget.admission);
	c.last_clip_status = c.convex.last_clip_status;
	if status == .Not_Found
	{
		if c.convex.last_cooking_rejection != .None
		{
			c.operation = "convex cooking representation decline";
		}
		else if c.convex.last_rejection == .Root_Center_Not_Representable
		{
			c.operation = "convex root center not representable decline";
		}
		else
		{
			c.operation = "convex coplanar target miss" if kind == .Coplanar else "convex target miss";
		}
	}
	if p.ray_count > 0
	{
		rays[0], rays[len(rays)-1] = endpoints[0], endpoints[1];
	}
	if status != .Ok
	{
		return status;
	}
	if kind != .Split
	{
		return .Not_Found;
	}
	for output in c.convex.outputs.memory[:c.convex.output_count]
	{
		if node.geometry == .Hull && c.convex.rows.memory[output.row_index].source_index >= 0
		{
			return .Not_Found;
		}
	}
	c.operation = "convex visual split";
	status = case_path_visual_prepare(c, node, nil, normal, offset, origin, rays, &workspace, budget);
	if status != .Ok
	{
		return status;
	}
	status = case_convex_publication_reserve(c, budget);
	if status != .Ok
	{
		return status;
	}
	status = case_convex_native_capacity(c);
	if status != .Ok
	{
		return status;
	}
	publication: ^Convex_Publication = &c.convex_publication;
	for side: int = 0; side < 2; side += 1
	{
		properties: physics.Compound_Mass_Properties;
		p.shapes[side], properties, publication.leaf_count[side], status = convex_partition_import(&c.world,
			&c.convex, sources, mesh_cut.Side(side), publication.leaves[side].memory[:publication.cell_count[side]],
			publication.children.memory[:publication.children.length], publication.masses.memory[:publication.masses.length]);
		if status != .Ok
		{
			return status;
		}
		p.masses[side], p.centers[side] = properties.mass, properties.center;
		p.descriptions[side] = case_path_body_description(c, node, parent, side, properties.inertia);
	}
	if abs(f64(p.masses[0])+f64(p.masses[1])-f64(node.mass)) > 1e-4*f64(node.mass)
	{
		return .Invalid_Description;
	}
	return .Ok;
}
