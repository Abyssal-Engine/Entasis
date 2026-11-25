package physics_visuals

import "base:runtime"
import "core:math"
import "core:mem"
import "core:testing"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"

MESH_SLICE_BOX_POINTS :: [8][3]f32{
	{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
	{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1},
};
MESH_SLICE_BOX_INDICES :: [36]u32{
	0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7,
	0, 1, 5, 0, 5, 4, 3, 7, 6, 3, 6, 2,
	0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5,
};

Mesh_Slice_Edge :: struct
{
	a, b: [3]f32,
	count, winding: int,
}

mesh_slice_close :: proc "contextless" (a, b: [3]f32, epsilon: f32) -> int
{
	d: [3]f32 = a-b;
	return 1 if d.x*d.x+d.y*d.y+d.z*d.z < epsilon*epsilon else 0;
}

mesh_slice_closed :: proc (t: ^testing.T, mesh: ^mesh_cut.Mesh, epsilon: f32 = 1e-5)
{
	edges: [dynamic]Mesh_Slice_Edge;
	defer delete(edges);
	for indices in ([2][]u32{mesh.exterior, mesh.interior})
	{
		for triangle: int = 0; triangle < len(indices); triangle += 3
		{
			for edge: int = 0; edge < 3; edge += 1
			{
				a: [3]f32 = mesh.vertices[indices[triangle+edge]].position;
				b: [3]f32 = mesh.vertices[indices[triangle+(edge+1)%3]].position;
				found: int = -1;
				for &existing, index in edges
				{
					if mesh_slice_close(a, existing.a, epsilon) != 0 && mesh_slice_close(b, existing.b, epsilon) != 0
					{
						existing.count += 1;
						existing.winding += 1;
						found = index;
						break;
					}
					if mesh_slice_close(a, existing.b, epsilon) != 0 && mesh_slice_close(b, existing.a, epsilon) != 0
					{
						existing.count += 1;
						existing.winding -= 1;
						found = index;
						break;
					}
				}
				if found < 0
				{
					append(&edges, Mesh_Slice_Edge{a=a, b=b, count=1, winding=1});
				}
			}
		}
	}
	for edge in edges
	{
		testing.expect_value(t, edge.count, 2);
		testing.expect_value(t, edge.winding, 0);
	}
}

mesh_slice_box_vertices :: proc "contextless" () -> [8]mesh_cut.Vertex
{
	vertices: [8]mesh_cut.Vertex;
	for point, index in MESH_SLICE_BOX_POINTS
	{
		vertices[index] = {position=point, normal={0, 0, 1}};
	}
	return vertices;
}

mesh_slice_touching_parts_vertices :: proc "contextless" () -> [16]mesh_cut.Vertex
{
	vertices: [16]mesh_cut.Vertex;
	for vertex, index in mesh_slice_box_vertices()
	{
		vertices[index], vertices[index+8] = vertex, vertex;
		vertices[index].position.x -= 1;
		vertices[index+8].position.x += 1;
	}
	return vertices;
}

mesh_slice_touching_parts_indices :: proc "contextless" () -> [72]u32
{
	indices: [72]u32;
	for index, slot in MESH_SLICE_BOX_INDICES
	{
		indices[slot], indices[slot+36] = index, index+8;
	}
	return indices;
}

mesh_slice_hollow_vertices :: proc "contextless" () -> [16]mesh_cut.Vertex
{
	vertices: [16]mesh_cut.Vertex;
	for point, index in MESH_SLICE_BOX_POINTS
	{
		vertices[index] = {position=point, normal={0, 0, 1}};
		vertices[index+8] = {position=point*0.5, normal={0, 0, -1}};
	}
	return vertices;
}

mesh_slice_hollow_indices :: proc "contextless" () -> [72]u32
{
	indices: [72]u32;
	box_indices: [36]u32 = MESH_SLICE_BOX_INDICES;
	for index, slot in box_indices
	{
		indices[slot] = index;
	}
	for triangle: int = 0; triangle < 12; triangle += 1
	{
		indices[36+triangle*3] = box_indices[triangle*3+2]+8;
		indices[36+triangle*3+1] = box_indices[triangle*3+1]+8;
		indices[36+triangle*3+2] = box_indices[triangle*3]+8;
	}
	return indices;
}

// clip each cap triangle against the square hole to measure actual coverage
// zero overlap also admits triangles touching the hole's boundary edges
mesh_slice_hole_overlap :: proc (mesh: ^mesh_cut.Mesh, axis: int) -> f64
{
	area: f64;
	for triangle: int = 0; triangle < len(mesh.interior)/3; triangle += 1
	{
		if abs(mesh.vertices[mesh.interior[triangle*3]].normal[axis]) < 0.5
		{
			continue;
		}
		polygon: [2][8][2]f64;
		for corner: int = 0; corner < 3; corner += 1
		{
			point: [3]f32 = mesh.vertices[mesh.interior[triangle*3+corner]].position;
			polygon[0][corner] = {f64(point[(axis+1)%3]), f64(point[(axis+2)%3])};
		}
		input: int;
		count: int = 3;
		for plane: int = 0; plane < 4 && count > 0; plane += 1
		{
			output: int = 1-input;
			component: int = plane/2;
			sign: f64 = 1 if plane%2 == 0 else -1;
			boundary: f64 = -0.5 if plane%2 == 0 else 0.5;
			used: int;
			for index: int = 0; index < count; index += 1
			{
				a, b: [2]f64 = polygon[input][(index+count-1)%count], polygon[input][index];
				da, db: f64 = (a[component]-boundary)*sign, (b[component]-boundary)*sign;
				if (da > 0 && db < 0) || (da < 0 && db > 0)
				{
					polygon[output][used] = a+(b-a)*(da/(da-db));
					used += 1;
				}
				if db >= 0
				{
					polygon[output][used] = b;
					used += 1;
				}
			}
			input, count = output, used;
		}
		if count > 2
		{
			covered: f64;
			for index: int = 0; index < count; index += 1
			{
				a, b: [2]f64 = polygon[input][index], polygon[input][(index+1)%count];
				covered += a.x*b.y-a.y*b.x;
			}
			area += abs(covered)*0.5;
		}
	}
	return area;
}

mesh_slice_cap_area :: proc "contextless" (mesh: ^mesh_cut.Mesh, normal: [3]f32) -> f64
{
	area: f64;
	for index: int = 0; index < len(mesh.interior); index += 3
	{
		a: [3]f32 = mesh.vertices[mesh.interior[index]].position;
		b: [3]f32 = mesh.vertices[mesh.interior[index+1]].position;
		c: [3]f32 = mesh.vertices[mesh.interior[index+2]].position;
		ab, ac: [3]f32 = b-a, c-a;
		cross: [3]f32 = {ab.y*ac.z-ab.z*ac.y, ab.z*ac.x-ab.x*ac.z, ab.x*ac.y-ab.y*ac.x};
		area += f64(cross.x*normal.x+cross.y*normal.y+cross.z*normal.z)*0.5;
	}
	return area;
}

@(test)
mesh_slice_original_attributes_and_interpolation :: proc (t: ^testing.T)
{
	vertices: [3]mesh_cut.Vertex = {
		{position={-1, 0, 0}, normal={1, 0, 0}},
		{position={1, 0, 0}, normal={0, 1, 0}},
		{position={0, 1, 0}, normal={0, 0, 1}},
	};
	indices: [3]u32 = {0, 1, 2};
	source: mesh_cut.Mesh = {vertices=vertices[:], exterior=indices[:], ownership=.Borrowed};
	front, back: mesh_cut.Mesh;
	status: mesh_cut.Status;
	front, back, status = mesh_cut.split(&source, {1, 0, 0}, 0);
	defer mesh_cut.destroy(&front);
	defer mesh_cut.destroy(&back);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	for mesh in ([2]^mesh_cut.Mesh{&front, &back})
	{
		testing.expect_value(t, len(mesh.exterior), 3);
		testing.expect_value(t, len(mesh.interior), 0);
		crossings, originals: int;
		for vertex in mesh.vertices
		{
			if vertex.position == ([3]f32{0, 0, 0})
			{
				crossings += 1;
				testing.expect(t, abs(vertex.normal.x-1/math.sqrt(f32(2))) < 1e-6 &&
					abs(vertex.normal.y-1/math.sqrt(f32(2))) < 1e-6 && vertex.normal.z == 0);
			}
			if vertex == vertices[2]
			{
				originals += 1;
			}
		}
		testing.expect_value(t, crossings, 1);
		testing.expect_value(t, originals, 1);
	}
	testing.expect_value(t, source.vertices[0], vertices[0]);
}

@(test)
mesh_slice_closed_caps_and_recuts_preserve_surface_groups :: proc (t: ^testing.T)
{
	vertices: [8]mesh_cut.Vertex = mesh_slice_box_vertices();
	indices: [36]u32 = MESH_SLICE_BOX_INDICES;
	source: mesh_cut.Mesh = {vertices=vertices[:], exterior=indices[:], ownership=.Borrowed};
	front, back: mesh_cut.Mesh;
	status: mesh_cut.Status;
	front, back, status = mesh_cut.split(&source, {1, 0, 0}, 0);
	defer mesh_cut.destroy(&front);
	defer mesh_cut.destroy(&back);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	mesh_slice_closed(t, &front);
	mesh_slice_closed(t, &back);
	testing.expect(t, abs(mesh_slice_cap_area(&front, {-1, 0, 0})-4) < 1e-6);
	testing.expect(t, abs(mesh_slice_cap_area(&back, {1, 0, 0})-4) < 1e-6);
	for mesh, side in ([2]^mesh_cut.Mesh{&front, &back})
	{
		for index in mesh.exterior
		{
			vertex: mesh_cut.Vertex = mesh.vertices[index];


			testing.expect_value(t, vertex.normal, [3]f32{0, 0, 1});
			testing.expect(t, vertex.position.x >= 0 if side == 0 else vertex.position.x <= 0);
		}
		for index in mesh.interior
		{
			vertex: mesh_cut.Vertex = mesh.vertices[index];
			testing.expect_value(t, vertex.position.x, f32(0));
			testing.expect_value(t, vertex.normal, [3]f32{-1, 0, 0} if side == 0 else [3]f32{1, 0, 0});
		}
	}
	first, second: mesh_cut.Mesh;
	first, second, status = mesh_cut.split(&front, {0, 1, 0}, 0);
	defer mesh_cut.destroy(&first);
	defer mesh_cut.destroy(&second);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	mesh_slice_closed(t, &first);
	mesh_slice_closed(t, &second);
	for mesh in ([2]^mesh_cut.Mesh{&first, &second})
	{
		retained_caps: int;
		for index in mesh.interior
		{
			if mesh.vertices[index].normal == ([3]f32{-1, 0, 0})
			{
				retained_caps += 1;
			}
		}
		testing.expect(t, retained_caps > 0);
	}
}

@(test)
mesh_slice_hollow_caps_preserve_holes_and_recuts :: proc (t: ^testing.T)
{
	vertices: [16]mesh_cut.Vertex = mesh_slice_hollow_vertices();
	indices: [72]u32 = mesh_slice_hollow_indices();
	source: mesh_cut.Mesh = {vertices=vertices[:], exterior=indices[:], ownership=.Borrowed};
	front, back: mesh_cut.Mesh;
	status: mesh_cut.Status;
	front, back, status = mesh_cut.split(&source, {0, 0, 1}, 0);
	defer mesh_cut.destroy(&front);
	defer mesh_cut.destroy(&back);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	mesh_slice_closed(t, &front);
	mesh_slice_closed(t, &back);
	testing.expect(t, abs(mesh_slice_cap_area(&front, {0, 0, -1})-3) < 1e-6);
	testing.expect(t, abs(mesh_slice_cap_area(&back, {0, 0, 1})-3) < 1e-6);
	testing.expect(t, mesh_slice_hole_overlap(&front, 2) < 1e-8);
	testing.expect(t, mesh_slice_hole_overlap(&back, 2) < 1e-8);
	first, second: mesh_cut.Mesh;
	first, second, status = mesh_cut.split(&front, {1, 0, 0}, 0);
	defer mesh_cut.destroy(&first);
	defer mesh_cut.destroy(&second);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	mesh_slice_closed(t, &first);
	mesh_slice_closed(t, &second);
	testing.expect(t, abs(mesh_slice_cap_area(&first, {-1, 0, 0})-1.5) < 1e-6);
	testing.expect(t, abs(mesh_slice_cap_area(&second, {1, 0, 0})-1.5) < 1e-6);
	for mesh in ([2]^mesh_cut.Mesh{&first, &second})
	{
		testing.expect(t, abs(mesh_slice_cap_area(mesh, {0, 0, -1})-1.5) < 1e-6);
		testing.expect(t, mesh_slice_hole_overlap(mesh, 0) < 1e-8);
		testing.expect(t, mesh_slice_hole_overlap(mesh, 2) < 1e-8);
	}
}

@(test)
mesh_slice_concave_and_separate_contours_use_actual_boundaries :: proc (t: ^testing.T)
{
	outline: [6][2]f32 = {{0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}};
	vertices: [12]mesh_cut.Vertex;
	indices: [dynamic]u32;
	defer delete(indices);
	for point, index in outline
	{
		vertices[index] = {position={point.x, point.y, -1}, normal={0, 0, 1}};
		vertices[index+6] = {position={point.x, point.y, 1}, normal={0, 0, 1}};
		next: u32 = u32((index+1)%6);
		append(&indices, u32(index), next, next+6, u32(index), next+6, u32(index)+6);
	}
	for triangle in ([4][3]u32{{0, 1, 3}, {1, 2, 3}, {0, 3, 5}, {3, 4, 5}})
	{
		append(&indices, triangle[2], triangle[1], triangle[0], triangle[0]+6, triangle[1]+6, triangle[2]+6);
	}
	source: mesh_cut.Mesh = {vertices=vertices[:], exterior=indices[:], ownership=.Borrowed};
	front, back: mesh_cut.Mesh;
	status: mesh_cut.Status;
	front, back, status = mesh_cut.split(&source, {0, 0, 1}, 0);
	defer mesh_cut.destroy(&front);
	defer mesh_cut.destroy(&back);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	mesh_slice_closed(t, &front);
	mesh_slice_closed(t, &back);
	testing.expect(t, abs(mesh_slice_cap_area(&front, {0, 0, -1})-3) < 1e-6);
	for index: int = 0; index < len(front.interior); index += 3
	{
		center: [3]f32;
		for corner: int = 0; corner < 3; corner += 1
		{
			center += front.vertices[front.interior[index+corner]].position/3;
		}
		testing.expect(t, center.x <= 1 || center.y <= 1);
	}
	boxes: [19]mesh_cut.Vertex;
	box_indices: [75]u32;
	for box: int = 0; box < 2; box += 1
	{
		for point, index in MESH_SLICE_BOX_POINTS
		{
			boxes[box*8+index] = {position=point+[3]f32{f32(box)*6-3, 0, 0}, normal={0, 0, 1}};
		}
		for index, slot in MESH_SLICE_BOX_INDICES
		{
			box_indices[box*36+slot] = index+u32(box)*8;
		}
	}
	// an open decorative triangle crosses the plane independently of both solids
	boxes[16] = {position={8, 0, -1}, normal={0, 1, 0}};
	boxes[17] = {position={9, 0, 1}, normal={0, 1, 0}};
	boxes[18] = {position={10, 0, -1}, normal={0, 1, 0}};
	box_indices[72], box_indices[73], box_indices[74] = 16, 17, 18;
	separate: mesh_cut.Mesh = {vertices=boxes[:], exterior=box_indices[:], ownership=.Borrowed};
	a, b: mesh_cut.Mesh;
	a, b, status = mesh_cut.split(&separate, {0, 0, 1}, 0);
	defer mesh_cut.destroy(&a);
	defer mesh_cut.destroy(&b);
	testing.expect_value(t, status, mesh_cut.Status.Ok);
	testing.expect(t, abs(mesh_slice_cap_area(&a, {0, 0, -1})-8) < 1e-6);
	testing.expect(t, abs(mesh_slice_cap_area(&b, {0, 0, 1})-8) < 1e-6);
}

@(test)
mesh_slice_allocation_failures_publish_neither_half :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	context.allocator = mem.tracking_allocator(&tracker);
	probe: Slice_Allocation_Probe = {backing=context.allocator};
	context.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
	for fixture: int = 0; fixture < 3; fixture += 1
	{
		vertices: [16]mesh_cut.Vertex = mesh_slice_hollow_vertices();
		indices: [72]u32 = mesh_slice_hollow_indices();
		parts: [16]mesh_cut.Part;
		if fixture == 2
		{
			vertices, indices = mesh_slice_touching_parts_vertices(), mesh_slice_touching_parts_indices();
			for index: int = 8; index < len(parts); index += 1
			{
				parts[index] = .Secondary;
			}
		}
		vertex_count: int = 8 if fixture == 0 else 16;
		index_count: int = 36 if fixture == 0 else 72;
		source: mesh_cut.Mesh = {vertices=vertices[:vertex_count], exterior=indices[:index_count], ownership=.Borrowed};
		if fixture == 2
		{
			source.parts = parts[:];
		}
		sites: int;
		original_vertices: [16]mesh_cut.Vertex = vertices;
		original_indices: [72]u32 = indices;
		normal: [3]f32 = {1, 0, 0};
		if fixture != 0
		{
			normal = {0, 0, 1};
		}
		for failure: int = 0; failure <= sites; failure += 1
		{
			probe.requests, probe.fail_at = 0, failure;
			front, back: mesh_cut.Mesh;
			status: mesh_cut.Status;
			output: mesh_cut.Output_Budget = {available=max(u64)};
			front, back, status = mesh_cut.split(&source, normal, 0, &output);
			if failure == 0
			{
				testing.expect_value(t, status, mesh_cut.Status.Ok);
				sites = probe.requests;
				testing.expect(t, sites > 0);
			}
			else
			{
				testing.expect_value(t, status, mesh_cut.Status.Out_Of_Memory);
				testing.expect_value(t, output.allocation, runtime.Allocator_Error.Out_Of_Memory);
				testing.expect_value(t, front.ownership, mesh_cut.Ownership.Empty);
				testing.expect_value(t, back.ownership, mesh_cut.Ownership.Empty);
			}
			mesh_cut.destroy(&front);
			mesh_cut.destroy(&back);
			testing.expect_value(t, tracker.current_memory_allocated, i64(0));
			testing.expect_value(t, len(tracker.bad_free_array), 0);
			for vertex, index in source.vertices
			{
				testing.expect_value(t, vertex, original_vertices[index]);
			}
			for index, slot in source.exterior
			{
				testing.expect_value(t, index, original_indices[slot]);
			}
			for part, index in source.parts
			{
				testing.expect_value(t, part, mesh_cut.Part.Primary if index < 8 else mesh_cut.Part.Secondary);
			}
		}
		probe.requests, probe.fail_at = 0, 1;
		workspace: mesh_cut.Path_Workspace;
		output: mesh_cut.Output_Budget = {available=max(u64)};
		rays: [3][3]f32 = {{-2, 0, 10}, {0, 0.25, 10}, {2, 0, 10}};
		front, back: mesh_cut.Mesh;
		status: mesh_cut.Status;
		front, back, status = mesh_cut.split_path(&source, {0, 0, -10}, rays[:], &workspace, &output);
		testing.expect_value(t, status, mesh_cut.Status.Out_Of_Memory);
		testing.expect_value(t, output.allocation, runtime.Allocator_Error(nil));
		testing.expect_value(t, probe.requests, 0);
		testing.expect_value(t, front.ownership, mesh_cut.Ownership.Empty);
		testing.expect_value(t, back.ownership, mesh_cut.Ownership.Empty);
	}
}

@(test)
mesh_slice_touching_source_parts_remain_distinct_across_recuts :: proc(t: ^testing.T)
{
	vertices: [16]mesh_cut.Vertex = mesh_slice_touching_parts_vertices();
	indices: [72]u32 = mesh_slice_touching_parts_indices();
	parts: [16]mesh_cut.Part;
	for index: int = 8; index < len(parts); index += 1
	{
		parts[index] = .Secondary;
	}
	source: mesh_cut.Mesh = {vertices=vertices[:], parts=parts[:], exterior=indices[:], ownership=.Borrowed};
	front, back: mesh_cut.Mesh;
	status: mesh_cut.Status;
	front, back, status = mesh_cut.split(&source, {0, 0, 1}, 0);
	defer mesh_cut.destroy(&front);
	defer mesh_cut.destroy(&back);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	for piece in ([2]^mesh_cut.Mesh{&front, &back})
	{
		testing.expect_value(t, len(piece.parts), len(piece.vertices));
		cap_counts: [mesh_cut.Part]int;
		for index in piece.interior
		{
			cap_counts[piece.parts[index]] += 1;
			testing.expect_value(t, piece.vertices[index].position.z, f32(0));
		}
		testing.expect(t, cap_counts[.Primary] > 0 && cap_counts[.Secondary] > 0);
		testing.expect_value(t, cap_counts[.Tertiary], 0);
	}
	first, second: mesh_cut.Mesh;
	first, second, status = mesh_cut.split(&front, {0, 1, 0}, 0);
	defer mesh_cut.destroy(&first);
	defer mesh_cut.destroy(&second);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	for piece in ([2]^mesh_cut.Mesh{&first, &second})
	{
		testing.expect_value(t, len(piece.parts), len(piece.vertices));
		caps: [mesh_cut.Part][2]int;
		for triangle: int = 0; triangle < len(piece.interior); triangle += 3
		{
			part: mesh_cut.Part = piece.parts[piece.interior[triangle]];
			for corner: int = 0; corner < 3; corner += 1
			{
				index: u32 = piece.interior[triangle+corner];
				testing.expect_value(t, piece.parts[index], part);
				point: [3]f32 = piece.vertices[index].position;
				testing.expect(t, point.x <= 0 if part == .Primary else point.x >= 0);
				if abs(piece.vertices[index].normal.z) == 1
				{
					caps[part][0] += 1;
					testing.expect_value(t, point.z, f32(0));
				}
				else
				{
					caps[part][1] += 1;
					testing.expect_value(t, point.y, f32(0));
				}
			}
		}
		testing.expect(t, caps[.Primary][0] > 0 && caps[.Primary][1] > 0);
		testing.expect(t, caps[.Secondary][0] > 0 && caps[.Secondary][1] > 0);
	}
	for invalid: int = 0; invalid < 3; invalid += 1
	{
		source.parts = parts[:15] if invalid == 0 else parts[:];
		parts[0] = .Tertiary if invalid == 1 else .Primary;
		if invalid == 2
		{
			invalid_part: u8 = 255;
			parts[0] = mesh_cut.Part(invalid_part);
		}
		a, b: mesh_cut.Mesh;
		a, b, status = mesh_cut.split(&source, {0, 0, 1}, 0);
		defer mesh_cut.destroy(&a);
		defer mesh_cut.destroy(&b);
		testing.expect_value(t, status, mesh_cut.Status.Invalid_Geometry);
		testing.expect_value(t, a.ownership, mesh_cut.Ownership.Empty);
		testing.expect_value(t, b.ownership, mesh_cut.Ownership.Empty);
	}
}

mesh_slice_thin_contour_case :: proc(t: ^testing.T, width: f32)
{
	height: f32 = 2*math.F32_EPSILON;
	outline: [5][2]f32 = {{-width, 0}, {0, 0}, {width, 0}, {width, height}, {-width, height}};
	vertices: [10]mesh_cut.Vertex;
	indices: [48]u32;
	for point, index in outline
	{
		vertices[index] = {position={point.x, point.y, -1}, normal={0, 0, 1}};
		vertices[index+5] = {position={point.x, point.y, 1}, normal={0, 0, 1}};
		next: u32 = u32((index+1)%len(outline));
		indices[index*6+0], indices[index*6+1], indices[index*6+2] = u32(index), next, next+5;
		indices[index*6+3], indices[index*6+4], indices[index*6+5] = u32(index), next+5, u32(index)+5;
	}
	for triangle, index in ([3][3]u32{{4, 0, 1}, {4, 1, 2}, {4, 2, 3}})
	{
		indices[30+index*6+0], indices[30+index*6+1], indices[30+index*6+2] = triangle[2], triangle[1], triangle[0];
		indices[30+index*6+3], indices[30+index*6+4], indices[30+index*6+5] = triangle[0]+5, triangle[1]+5, triangle[2]+5;
	}
	source: mesh_cut.Mesh = {vertices=vertices[:], exterior=indices[:], ownership=.Borrowed};
	front, back: mesh_cut.Mesh;
	status: mesh_cut.Status;
	front, back, status = mesh_cut.split(&source, {0, 0, 1}, 0);
	defer mesh_cut.destroy(&front);
	defer mesh_cut.destroy(&back);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	mesh_slice_closed(t, &front, 1e-10);
	mesh_slice_closed(t, &back, 1e-10);
	area: f64 = 2*f64(width)*f64(height);
	testing.expect(t, abs(mesh_slice_cap_area(&front, {0, 0, -1})-area) < area*1e-6);
	testing.expect(t, abs(mesh_slice_cap_area(&back, {0, 0, 1})-area) < area*1e-6);
}

@(test)
mesh_slice_representable_thin_contour_keeps_both_closed_halves :: proc(t: ^testing.T)
{
	mesh_slice_thin_contour_case(t, 1);
	mesh_slice_thin_contour_case(t, 1e-6);
}
