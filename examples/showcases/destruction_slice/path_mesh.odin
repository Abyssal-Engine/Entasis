// curved physical pieces retain a closed triangle proxy rather than a convex envelope
package destruction_slice

import math "entasis:math"
import memory "entasis:memory"

import core_math "core:math"
import cooking "entasis:cooking"
import physics "entasis:physics"
import mesh_cut "mesh_cut"

case_path_mesh_status :: proc "contextless" (status: mesh_cut.Status,
	admission: ^Case_Admission = nil, output: mesh_cut.Output_Budget = {}) -> physics.Status
{
	switch status
	{
	case .Ok: return .Ok;
	case .No_Cut: return .Not_Found;
	case .Unsupported_Path: return .Not_Found;
	case .Invalid_Geometry: return .Invalid_Description;
	case .Out_Of_Memory:
		if output.allocation != nil
		{
			return case_allocation_status(.Out_Of_Memory, admission);
		}
		return .Capacity_Missing;
	case .Budget_Exceeded:
		case_admission_bytes(admission, output.required, output.available);
		return .Capacity_Missing;
	}
	unreachable();
}

case_path_hull_mesh :: proc (node: ^Fracture_Node, admission: ^Case_Admission = nil) -> (mesh_cut.Mesh, physics.Status)
{
	builder: mesh_cut.Builder;
	defer mesh_cut.builder_destroy(&builder);
	output: mesh_cut.Output_Budget = {available=max(u64)};
	diagnostic: ^mesh_cut.Output_Budget = &output if admission != nil else nil;
	hull: ^physics.Convex_Hull = &node.source.hull;
	for face: int = 0; face < int(hull.face_start_indices.length); face += 1
	{
		start: int = int(hull.face_start_indices.memory[face]);
		end: int = int(hull.face_start_indices.memory[face+1]) if face+1 < int(hull.face_start_indices.length) else int(hull.face_vertex_indices.length);
		normal: physics.Vector3;
		normal, _ = physics.convex_hull_get_face_plane(hull, face);
		for corner: int = start+1; corner+1 < end; corner += 1
		{
			points: [3]physics.Vector3;
			for index, slot in ([3]int{start, corner, corner+1})
			{
				points[slot] = math.vector3_add(node.root_offset,
					physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index])));
			}
			if math.vector3_dot(math.vector3_cross(math.vector3_subtract(points[1], points[0]),
				math.vector3_subtract(points[2], points[0])), normal) < 0
			{
				points[1], points[2] = points[2], points[1];
			}
			vertices: [3]mesh_cut.Vertex;
			for point, index in points
			{
				vertices[index] = {position={point.x, point.y, point.z}, normal={normal.x, normal.y, normal.z}};
			}
			surface: mesh_cut.Surface = .Exterior if node.face_kinds[face] == .Exterior else .Interior;
			status: mesh_cut.Status = mesh_cut.builder_triangle(&builder, vertices, surface, budget=diagnostic);
			if status != .Ok
			{
				return {}, case_path_mesh_status(status, admission, output);
			}
		}
	}
	mesh: mesh_cut.Mesh;
	status: mesh_cut.Status;
	mesh, status = mesh_cut.builder_publish(&builder, diagnostic);
	return mesh, case_path_mesh_status(status, admission, output);
}

case_path_mesh_volume :: proc "contextless" (mesh: ^mesh_cut.Mesh, origin: physics.Vector3) -> f64
{
	volume: f64;
	for indices in ([2][]u32{mesh.exterior, mesh.interior})
	{
		for index: int = 0; index < len(indices); index += 3
		{
			points: [3][3]f64;
			for corner: int = 0; corner < 3; corner += 1
			{
				point: [3]f32 = mesh.vertices[indices[index+corner]].position;
				points[corner] = {f64(point.x)-f64(origin.x), f64(point.y)-f64(origin.y), f64(point.z)-f64(origin.z)};
			}
			a, b, c: [3]f64 = points[0], points[1], points[2];
			volume += a.x*(b.y*c.z-b.z*c.y)+a.y*(b.z*c.x-b.x*c.z)+a.z*(b.x*c.y-b.y*c.x);
		}
	}
	return volume/6;
}

// only the invisible proxy extends endpoint tangents. visible coverage stays finite
case_path_proxy_endpoints :: proc(source: ^mesh_cut.Mesh, origin: physics.Vector3, rays: [][3]f32,
	points: []mesh_cut.Path_Point) -> physics.Status
{
	frame: mesh_cut.Path_Frame;
	status: mesh_cut.Status;
	frame, status = mesh_cut.path_frame({origin.x, origin.y, origin.z}, rays, points);
	if status != .Ok
	{
		return case_path_mesh_status(status);
	}
	minimum, maximum: f64 = frame.points[0].u, frame.points[len(frame.points)-1].u;
	for vertex in source.vertices
	{
		point: [3]f64 = {f64(vertex.position.x)-frame.origin.x,
			f64(vertex.position.y)-frame.origin.y, f64(vertex.position.z)-frame.origin.z};
		depth: f64 = mesh_cut.path_dot(point, frame.forward);
		if depth <= 0
		{
			return .Not_Found;
		}
		progress: f64 = mesh_cut.path_dot(point, frame.u)/depth;
		minimum, maximum = min(minimum, progress), max(maximum, progress);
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

case_path_prepare :: proc (c: ^Case, node: ^Fracture_Node, parent: physics.Body_State,
	budget: Case_Budget) -> physics.Status
{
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
	borrowed: mesh_cut.Mesh;
	defer mesh_cut.destroy(&borrowed);
	source: ^mesh_cut.Mesh = &node.proxy;
	if node.geometry == .Hull
	{
		c.operation = "path proxy shell";
		borrowed, status = case_path_hull_mesh(node, budget.admission);
		if status != .Ok
		{
			return status;
		}
		source = &borrowed;
	}
	normal: physics.Vector3 = c.request.normal;
	offset: f64 = c.request.offset;
	origin: physics.Vector3 = p.origin;
	if p.ray_count == 0
	{
		normal = math.quaternion_transform(c.request.normal, math.quaternion_conjugate(parent.pose.orientation));
		offset = c.request.offset-f64(c.request.normal.x)*f64(parent.pose.position.x)-
			f64(c.request.normal.y)*f64(parent.pose.position.y)-f64(c.request.normal.z)*f64(parent.pose.position.z)+
			f64(normal.x)*f64(node.root_offset.x)+f64(normal.y)*f64(node.root_offset.y)+f64(normal.z)*f64(node.root_offset.z);
	}
	rays: [][3]f32;
	workspace: mesh_cut.Path_Workspace;
	if p.ray_count > 0
	{
		rays = p.coordinates.memory[:p.ray_count];
		for ray, index in p.rays.memory[:p.ray_count]
		{
			rays[index] = {ray.x, ray.y, ray.z};
		}
		workspace = {
			points=p.points.memory[:p.ray_count],
			positions=p.positions.memory[:p.positions.length],
			seams=p.seams.memory[:p.seams.length],
			cap_indices=p.cap_indices.memory[:p.cap_indices.length],
		};
	}
	cut_status: mesh_cut.Status;
	output: mesh_cut.Output_Budget = case_mesh_output_budget(c, budget);
	output_limit: ^mesh_cut.Output_Budget = &output if output.available != max(u64) || budget.admission != nil else nil;
	if p.ray_count > 0
	{
		endpoints: [2][3]f32 = {rays[0], rays[p.ray_count-1]};
		c.operation = "path proxy extent";
		status = case_path_proxy_endpoints(source, origin, rays, workspace.points);
		if status != .Ok
		{
			return status;
		}
		c.operation = "path proxy split";
		p.proxies[0], p.proxies[1], cut_status = mesh_cut.split_path(source,
			{origin.x, origin.y, origin.z}, rays, &workspace, output_limit);
		rays[0], rays[p.ray_count-1] = endpoints[0], endpoints[1];
	}
	else
	{
		c.operation = "plane proxy split";
		p.proxies[0], p.proxies[1], cut_status = mesh_cut.split(source, {normal.x, normal.y, normal.z}, offset, output_limit);
	}
	if cut_status != .Ok
	{
		return case_path_mesh_status(cut_status, budget.admission, output);
	}
	// arrangement may subdivide boundary faces beyond the source slab estimate
	// admit exact staged output before repair, cooking or native publication
	proxy_faces: int;
	for proxy in p.proxies
	{
		proxy_faces = max(proxy_faces, len(proxy.exterior)/3+len(proxy.interior)/3);
	}
	c.operation = "path proxy scratch admission";
	if case_path_scratch_admit(c, 0, {}, budget, proxy_faces) != .Ok
	{
		return .Capacity_Missing;
	}
	c.operation = "path visual split";
	status = case_path_visual_prepare(c, node, source, normal, offset, origin, rays, &workspace, budget);
	if status != .Ok
	{
		return status;
	}
	source_volume: f64 = case_path_mesh_volume(source, node.root_offset);
	volumes: [2]f64;
	for &proxy, side in p.proxies
	{
		volumes[side] = case_path_mesh_volume(&proxy, node.root_offset);
	}
	c.operation = "path volume preservation";
	if !(source_volume > 0 && volumes[0] > 0 && volumes[1] > 0) ||
		abs(volumes[0]+volumes[1]-source_volume) > 1e-4*source_volume
	{
		return .Invalid_Description;
	}
	for volume in volumes
	{
		if volume <= physics.MESH_CLOSED_MINIMUM_VOLUME
		{
			return .Not_Found;
		}
	}
	c.operation = "path proxy minimum features";
	proxy_workspace: Case_Proxy_Workspace = {
		identities=p.proxy_identities.memory[:p.proxy_identities.length],
		vertices=p.proxy_vertices.memory[:p.proxy_vertices.length],
		faces=p.proxy_faces.memory[:p.proxy_faces.length],
		links=p.proxy_links.memory[:p.proxy_links.length],
	};
	for &proxy, side in p.proxies
	{
		minimum_volume: f64 = source_volume-1e-4*source_volume-volumes[1-side];
		maximum_volume: f64 = source_volume+1e-4*source_volume-volumes[1-side];
		repair_output: mesh_cut.Output_Budget = case_mesh_output_budget(c, budget);
		status = case_proxy_prepare(&proxy, node.root_offset, minimum_volume, maximum_volume, proxy_workspace,
			&repair_output if repair_output.available != max(u64) || budget.admission != nil else nil, budget.admission);
		if status != .Ok
		{
			return status;
		}
		volumes[side] = case_path_mesh_volume(&proxy, node.root_offset);
	}
	c.operation = "path volume preservation";
	if !(source_volume > 0 && volumes[0] > 0 && volumes[1] > 0) ||
		abs(volumes[0]+volumes[1]-source_volume) > 1e-4*source_volume
	{
		return .Invalid_Description;
	}
	// closed-mesh cooking cannot represent a solid below its existing volume floor
	for volume in volumes
	{
		if volume <= physics.MESH_CLOSED_MINIMUM_VOLUME
		{
			return .Not_Found;
		}
	}
	for side: int = 0; side < 2; side += 1
	{
		p.masses[side] = f32(f64(node.mass)*volumes[side]/(volumes[0]+volumes[1]));
		status = case_path_cook_piece(c, node, parent, side, budget);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

case_path_cook_piece :: proc (
	c: ^Case, node: ^Fracture_Node, parent: physics.Body_State, side: int, budget: Case_Budget,
) -> physics.Status
{
	p: ^Path_Cut = &c.path;
	proxy: ^mesh_cut.Mesh = &p.proxies[side];
	count: int = (len(proxy.exterior)+len(proxy.interior))/3;
	// the two halves borrow their triangle buffers sequentially
	c.operation = "path mesh triangle scratch admission";
	slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	if case_path_scratch_slot(memory.Buffer(physics.Triangle){}, count, slots[:]) != .Ok ||
		case_path_admit_slots(c, slots[:], budget) != .Ok
	{
		return .Capacity_Missing;
	}
	triangles: memory.Buffer(physics.Triangle);
	allocation: memory.Memory_Status;
	triangles, allocation = memory.buffer_pool_take(&c.storage_pool, physics.Triangle, count);
	if allocation != .Ok
	{
		return case_allocation_status(allocation, budget.admission);
	}
	defer memory.buffer_pool_return(&c.storage_pool, &triangles);
	cursor: int;
	for indices in ([2][]u32{proxy.exterior, proxy.interior})
	{
		for index: int = 0; index < len(indices); index += 3
		{
			points: [3]physics.Vector3;
			for corner: int = 0; corner < 3; corner += 1
			{
				point: [3]f32 = proxy.vertices[indices[index+corner]].position;
				points[corner] = {point.x, point.y, point.z};
			}
			// the visual splitter uses CCW faces, physics triangles are clockwise
			triangles.memory[cursor] = physics.triangle(points[0], points[2], points[1]);
			cursor += 1;
		}
	}
	status: physics.Status;
	c.operation = "path front mesh cooking" if side == 0 else "path back mesh cooking";
	backing: memory.Backing_Budget = case_backing_budget(c, budget);
	p.cooked[side], status = cooking.cook_mesh(&c.source_context, triangles.memory[:count],
		backing=&backing if backing.available != max(u64) || budget.admission != nil else nil);
	if status != .Ok
	{
		case_admission_backing(budget.admission, backing);
		return status;
	}
	mass: physics.Mesh_Mass_Properties;
	c.operation = "path front closed mass" if side == 0 else "path back closed mass";
	mass, status = cooking.cooked_mesh_closed_mass_properties(&p.cooked[side], p.masses[side]);
	if status != .Ok || !(mass.volume > 0) || physics.compound_mass_tensor_validate(mass.inertia.inverse_inertia_tensor) != .Ok
	{
		return .Invalid_Description;
	}
	p.centers[side] = mass.center;
	c.operation = "path shape import";
	p.shapes[side], status = cooking.cooked_mesh_import(&c.world, &p.cooked[side]);
	if status != .Ok
	{
		return status;
	}
	status = cooking.cooked_mesh_destroy(&p.cooked[side]);
	if status != .Ok
	{
		return status;
	}
	p.descriptions[side] = case_path_body_description(c, node, parent, side, mass.inertia);
	return .Ok;
}
