package physics_visuals

import "core:fmt"
import core_math "core:math"
import "core:testing"
import "core:time"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"
import slice_lab "entasis_examples:showcases/destruction_slice"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"

Mesh_Path_Zigzag_Edge_Count :: struct
{
	count, winding: int,
}

// exact positions retain thin signed regions, including balanced opposite incidences
mesh_path_zigzag_validate :: proc(mesh: ^mesh_cut.Mesh) -> mesh_cut.Status
{
	if len(mesh.parts) != len(mesh.vertices)
	{
		return .Invalid_Geometry;
	}
	for vertex, index in mesh.vertices
	{
		if mesh.parts[index] != .Primary
		{
			return .Invalid_Geometry;
		}
		for value in ([6]f32{vertex.position.x, vertex.position.y, vertex.position.z,
			vertex.normal.x, vertex.normal.y, vertex.normal.z})
		{
			if !(abs(value) <= core_math.F32_MAX)
			{
				return .Invalid_Geometry;
			}
		}
	}
	edges: map[[6]u32]Mesh_Path_Zigzag_Edge_Count;
	defer delete(edges);
	for indices in ([2][]u32{mesh.exterior, mesh.interior})
	{
		if len(indices)%3 != 0
		{
			return .Invalid_Geometry;
		}
		for triangle: int = 0; triangle < len(indices); triangle += 3
		{
			points: [3][3]f64;
			for corner: int = 0; corner < 3; corner += 1
			{
				if u64(indices[triangle+corner]) >= u64(len(mesh.vertices))
				{
					return .Invalid_Geometry;
				}
				point: [3]f32 = mesh.vertices[indices[triangle+corner]].position;
				points[corner] = {f64(point.x), f64(point.y), f64(point.z)};
			}
			ab, ac: [3]f64 = points[1]-points[0], points[2]-points[0];
			cross: [3]f64 = {ab.y*ac.z-ab.z*ac.y, ab.z*ac.x-ab.x*ac.z, ab.x*ac.y-ab.y*ac.x};
			if cross.x == 0 && cross.y == 0 && cross.z == 0
			{
				return .Invalid_Geometry;
			}
			for edge: int = 0; edge < 3; edge += 1
			{
				a: [3]f32 = mesh.vertices[indices[triangle+edge]].position;
				b: [3]f32 = mesh.vertices[indices[triangle+(edge+1)%3]].position;
				winding: int;
				for axis: int = 0; axis < 3; axis += 1
				{
					if a[axis] != b[axis]
					{
						winding = 1 if a[axis] < b[axis] else -1;
						break;
					}
				}
				if winding < 0
				{
					a, b = b, a;
				}
				key: [6]u32;
				for axis: int = 0; axis < 3; axis += 1
				{
					key[axis] = transmute(u32)a[axis] if a[axis] != 0 else 0;
					key[axis+3] = transmute(u32)b[axis] if b[axis] != 0 else 0;
				}
				value: Mesh_Path_Zigzag_Edge_Count = edges[key];
				value.count += 1;
				value.winding += winding;
				edges[key] = value;
			}
		}
	}
	if !(mesh_path_volume(mesh) > 0)
	{
		return .Invalid_Geometry;
	}
	for key, value in edges
	{
		if value.count < 2 || value.count%2 != 0 || value.winding != 0
		{
			fmt.printfln("MESH_PATH_ZIGZAG_EDGE key=%v count=%d winding=%d", key, value.count, value.winding);
			return .Invalid_Geometry;
		}
	}
	return .Ok;
}

mesh_path_zigzag_rays :: proc(source: ^mesh_cut.Mesh, history, request_index: int) ->
	(origin: physics.Vector3, rays: [13]physics.Vector3, ray_count: int)
{
	lower: [3]f32 = {core_math.F32_MAX, core_math.F32_MAX, core_math.F32_MAX};
	upper: [3]f32 = {-core_math.F32_MAX, -core_math.F32_MAX, -core_math.F32_MAX};
	for vertex in source.vertices
	{
		for axis: int = 0; axis < 3; axis += 1
		{
			lower[axis] = min(lower[axis], vertex.position[axis]);
			upper[axis] = max(upper[axis], vertex.position[axis]);
		}
	}
	midpoint: [3]f32 = (lower+upper)*0.5;
	center: physics.Vector3 = {midpoint.x, midpoint.y, midpoint.z};
	radius: f32;
	for vertex in source.vertices
	{
		delta: [3]f32 = vertex.position-midpoint;
		radius = max(radius, core_math.sqrt(delta.x*delta.x+delta.y*delta.y+delta.z*delta.z));
	}
	origin = {7.540654, 10.61843, 8.162289};
	forward: physics.Vector3 = math.vector3_normalize(math.vector3_subtract(center, origin));
	base_u: physics.Vector3 = {0.82969505, -0.5570531, -0.03602561};
	base_u = math.vector3_normalize(math.vector3_subtract(base_u,
		math.vector3_scale(forward, math.vector3_dot(base_u, forward))));
	base_v: physics.Vector3 = math.vector3_cross(forward, base_u);
	angles: [4]f32 = {0, core_math.PI/2, core_math.PI/4, 3*core_math.PI/4};
	angle: f32 = angles[request_index%len(angles)];
	u: physics.Vector3 = math.vector3_add(math.vector3_scale(base_u, core_math.cos(angle)),
		math.vector3_scale(base_v, core_math.sin(angle)));
	v: physics.Vector3 = math.vector3_cross(forward, u);
	ray_count = 13 if history == 2 else 9;
	bend: f32 = 42 if history == 1 else 28;
	phase: f32 = 1 if request_index%2 == 0 else -1;
	for index: int = 0; index < ray_count; index += 1
	{
		station, offset: f32;
		if index == 0 || index == ray_count-1
		{
			station = -1.25*radius if index == 0 else 1.25*radius;
		}
		else
		{
			fraction: f32 = f32(index-1)/f32(ray_count-3);
			station = (-72+144*fraction)*radius/142;
			offset = bend*phase*radius/142;
			if index%2 == 0
			{
				offset = -offset;
			}
		}
		point: physics.Vector3 = math.vector3_add(center,
			math.vector3_add(math.vector3_scale(u, station), math.vector3_scale(v, offset)));
		rays[index] = math.vector3_subtract(point, origin);
	}
	return;
}

mesh_path_zigzag_request :: proc(t: ^testing.T, owner: ^slice_lab.Case, history, request_index: int) -> physics.Status
{
	target: int = -1;
	for index: int = 0; index < owner.node_count; index += 1
	{
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, index);
		if node.state == .Live && node.root == 6 &&
			(target < 0 || node.mass > slice_lab.case_node(owner, target).mass)
		{
			target = index;
		}
	}
	if target < 0
	{
		return .Invalid_Description;
	}
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, target);
	borrowed: mesh_cut.Mesh;
	defer mesh_cut.destroy(&borrowed);
	source: ^mesh_cut.Mesh = &node.proxy;
	if node.geometry == .Hull
	{
		status: physics.Status;
		borrowed, status = slice_lab.case_path_hull_mesh(node);
		if status != .Ok
		{
			return status;
		}
		source = &borrowed;
	}
	origin, rays, ray_count := mesh_path_zigzag_rays(source, history, request_index);
	before: int = owner.cut_count;
	visual_volume: f64 = mesh_path_volume(source if node.geometry == .Hull else &node.visual);
	status: physics.Status = slice_lab.case_request_path(owner, target, origin, rays[:ray_count]);
	if status == .Ok
	{
		next: int = node.pending_next;
		// call the same cut/publication owner and consume its captured target as
		// case_step does, omitting physics and tick advancement only
		status = slice_lab.case_cut_next(owner);
		if status == .Ok
		{
			owner.pending_node = next;
			node.pending_next = -1;
			owner.pending_head += 1;
		}
	}
	if status != .Ok && status != .Not_Found
	{
		fmt.printfln("MESH_PATH_ZIGZAG_REQUEST history=%d request=%d target=%d parent=%d depth=%d cuts=%d->%d status=%v operation=%q",
			history, request_index, target, node.parent, node.depth, before, owner.cut_count, status, owner.operation);
	}
	if status == .Ok && owner.cut_count > before
	{
		child_volume: f64;
		for child in owner.latest_cut_children
		{
			published: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, child);
			if !testing.expect_value(t, published.parent, target) ||
				!testing.expect_value(t, published.root, 6) ||
				!testing.expect_value(t, published.geometry, slice_lab.Node_Geometry.Mesh) ||
				!testing.expect_value(t, mesh_path_zigzag_validate(&published.visual), mesh_cut.Status.Ok) ||
				!testing.expect_value(t, mesh_path_zigzag_validate(&published.proxy), mesh_cut.Status.Ok)
			{
				fmt.printfln("MESH_PATH_ZIGZAG_CHILD history=%d request=%d target=%d child=%d depth=%d cuts=%d", history, request_index, target, child, published.depth, owner.cut_count);
				return .Invalid_Description;
			}
			child_volume += mesh_path_volume(&published.visual);
		}
		if !testing.expect(t, visual_volume > 0 && abs(child_volume-visual_volume) <= 1e-4*visual_volume)
		{
			return .Invalid_Description;
		}
	}
	return status;
}

// retain inherited caps while changing only the fixed graph-monotone stimulus
mesh_path_zigzag_visual_prefix :: proc(t: ^testing.T, history: int, started: time.Tick) -> mesh_cut.Status
{
	owner: slice_lab.Case;
	defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok)
	{
		return .Invalid_Geometry;
	}
	source: mesh_cut.Mesh;
	status: physics.Status;
	source, status = slice_lab.case_path_hull_mesh(&owner.root_nodes[6]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return .Invalid_Geometry;
	}
	ATTEMPTS :: 8;
	defer mesh_cut.destroy(&source);
	work: Mesh_Path_Test_Workspace;
	defer testing.expect_value(t, mesh_path_workspace_destroy(&work), memory.Memory_Status.Ok);
	ray_count: int = 13 if history == 2 else 9;
	bend_ratio: f64 = 42.0/142 if history == 1 else 28.0/142;
	diagonal: f64 = core_math.sqrt(0.5);
	directions: [4][2]f64 = {{1, 0}, {0, 1}, {diagonal, diagonal}, {-diagonal, diagonal}};
	origin: [3]f32 = {0, 0, -10};
	cuts, declines: int;
	for attempt: int = 0; attempt < ATTEMPTS; attempt += 1
	{
		if time.tick_since(started) > 90*time.Second
		{
			fmt.printfln("MESH_PATH_ZIGZAG_VISUAL_DEADLINE history=%d attempt=%d cuts=%d declines=%d elapsed_ms=%.6f shared_limit_seconds=90",
				history, attempt, cuts, declines, f64(time.tick_since(started))/f64(time.Millisecond));
			return .Invalid_Geometry;
		}
		minimum: [2]f64 = {core_math.F64_MAX, core_math.F64_MAX};
		maximum: [2]f64 = {-core_math.F64_MAX, -core_math.F64_MAX};
		for vertex in source.vertices
		{
			depth: f64 = f64(vertex.position.z)-f64(origin.z);
			projected: [2]f64 = {f64(vertex.position.x)/depth, f64(vertex.position.y)/depth};
			minimum.x, minimum.y = min(minimum.x, projected.x), min(minimum.y, projected.y);
			maximum.x, maximum.y = max(maximum.x, projected.x), max(maximum.y, projected.y);
		}
		center: [2]f64 = (minimum+maximum)*0.5;
		direction: [2]f64 = directions[attempt%len(directions)];
		perpendicular: [2]f64 = {-direction.y, direction.x};
		radius: f64;
		for vertex in source.vertices
		{
			depth: f64 = f64(vertex.position.z)-f64(origin.z);
			delta: [2]f64 = {f64(vertex.position.x)/depth-center.x, f64(vertex.position.y)/depth-center.y};
			radius = max(radius, abs(delta.x*direction.x+delta.y*direction.y),
				abs(delta.x*perpendicular.x+delta.y*perpendicular.y));
		}
		radius *= 1.25;
		phase: f64 = 1 if attempt%2 == 0 else -1;
		rays: [13][3]f32;
		for index: int = 0; index < ray_count; index += 1
		{
			progress: f64;
			offset: f64;
			if index == 0 || index+1 == ray_count
			{
				progress = -1 if index == 0 else 1;
			}
			else
			{
				progress = (-72.0+144.0*f64(index-1)/f64(ray_count-3))/142;
				offset = bend_ratio*phase*(1 if index%2 == 1 else -1);
			}
			point: [2]f64 = center+direction*(radius*progress)+perpendicular*(radius*offset);
			rays[index] = {f32(point.x), f32(point.y), 1};
		}
		status: mesh_cut.Status = mesh_path_workspace_prepare(&work, &source, ray_count);
		if status != .Ok
		{
			fmt.printfln("MESH_PATH_ZIGZAG_VISUAL_PREPARE history=%d attempt=%d cuts=%d status=%v", history, attempt, cuts, status);
			testing.expect_value(t, status, mesh_cut.Status.Ok);
			return status;
		}
		pieces: [2]mesh_cut.Mesh;
		pieces[0], pieces[1], status = mesh_cut.split_path(&source, origin, rays[:ray_count], &work.view);
		if status == .No_Cut || status == .Unsupported_Path
		{
			declines += 1;
			mesh_cut.destroy(&pieces[0]);
			mesh_cut.destroy(&pieces[1]);
			continue;
		}
		if status != .Ok
		{
			fmt.printfln("MESH_PATH_ZIGZAG_VISUAL_FAILURE history=%d attempt=%d cuts=%d declines=%d status=%v volume=%.17g",
				history, attempt, cuts, declines, status, mesh_path_volume(&source));
			mesh_cut.destroy(&pieces[0]);
			mesh_cut.destroy(&pieces[1]);
			return status;
		}
		before_volume: f64 = mesh_path_volume(&source);
		for side: int = 0; side < 2; side += 1
		{
			if !testing.expect_value(t, mesh_path_zigzag_validate(&pieces[side]), mesh_cut.Status.Ok)
			{
				fmt.printfln("MESH_PATH_ZIGZAG_VISUAL_HALF history=%d attempt=%d side=%d cuts=%d", history, attempt, side, cuts);
				mesh_cut.destroy(&pieces[0]);
				mesh_cut.destroy(&pieces[1]);
				return .Invalid_Geometry;
			}
		}
		volumes: [2]f64 = {abs(mesh_path_volume(&pieces[0])), abs(mesh_path_volume(&pieces[1]))};
		if !testing.expect(t, abs(volumes[0]+volumes[1]-before_volume) <= 1e-4*before_volume)
		{
			mesh_cut.destroy(&pieces[0]);
			mesh_cut.destroy(&pieces[1]);
			return .Invalid_Geometry;
		}
		selected: int = 0 if volumes[0] >= volumes[1] else 1;
		mesh_cut.destroy(&source);
		source = pieces[selected];
		mesh_cut.destroy(&pieces[1-selected]);
		cuts += 1;
	}
	if !testing.expectf(t, cuts >= 2, "visual history=%d attempts=%d cuts=%d declines=%d requires a cut and recut",
		history, ATTEMPTS, cuts, declines)
	{
		return .Invalid_Geometry;
	}
	return .Ok;
}

// repeated publication uses the real Case owners while omitting only physics
mesh_path_zigzag_publication_history :: proc(t: ^testing.T, history: int, started: time.Tick) -> physics.Status
{
	owner: slice_lab.Case;
	defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	status: physics.Status = slice_lab.case_create(&owner, 1);
	if status != .Ok
	{
		return status;
	}
	if !testing.expect_value(t, owner.body_count, slice_lab.ROOT_COUNT+1)
	{
		return .Invalid_Description;
	}
	REQUESTS :: 12;
	declines: int;
	for request_index: int = 0; request_index < REQUESTS; request_index += 1
	{
		if time.tick_since(started) > 90*time.Second
		{
			fmt.printfln("MESH_PATH_ZIGZAG_DEADLINE history=%d request=%d cuts=%d physics_steps=0", history, request_index, owner.cut_count);
			return .Invalid_Description;
		}
		before: int = owner.cut_count;
		status = mesh_path_zigzag_request(t, &owner, history, request_index);
		if status != .Ok && status != .Not_Found
		{
			return status;
		}
		if owner.cut_count == before
		{
			declines += 1;
		}
	}
	if !testing.expectf(t, owner.cut_count >= 2, "publication history=%d requests=%d cuts=%d declines=%d requires a cut and recut",
		history, REQUESTS, owner.cut_count, declines) ||
		!testing.expect_value(t, owner.tick, 0) ||
		!testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	for root: int = 0; root < slice_lab.ROOT_COUNT; root += 1
	{
		if root != 6 && !testing.expect_value(t, owner.root_nodes[root].state, slice_lab.Node_State.Live)
		{
			return .Invalid_Description;
		}
	}
	return .Ok;
}

@(test)
mesh_path_sphere_zigzags_preserve_visual_and_publication :: proc(t: ^testing.T)
{
	started: time.Tick = time.tick_now();
	for history: int = 0; history < 3; history += 1
	{
		if !testing.expect_value(t, mesh_path_zigzag_publication_history(t, history, started), physics.Status.Ok) ||
			!testing.expect_value(t, mesh_path_zigzag_visual_prefix(t, history, started), mesh_cut.Status.Ok)
		{
			return;
		}
	}
}
