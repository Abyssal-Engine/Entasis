package physics_visuals

import "core:testing"
import core_math "core:math"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"
import slice_lab "entasis_examples:showcases/destruction_slice"
import physics "entasis:physics"
import memory "entasis:memory"

@(test)
mesh_path_arc_follows_sampled_surface_and_preserves_closed_pieces :: proc(t: ^testing.T)
{
	vertices: [8]mesh_cut.Vertex = mesh_slice_box_vertices();
	indices: [36]u32 = MESH_SLICE_BOX_INDICES;
	source: mesh_cut.Mesh = {vertices=vertices[:], exterior=indices[:], ownership=.Borrowed};
	rays: [5][3]f32 = {{-2, -0.4, 10}, {-0.5, 0.3, 10}, {0, 0.45, 10}, {0.5, 0.3, 10}, {2, -0.4, 10}};
	work: Mesh_Path_Test_Workspace;
	defer testing.expect_value(t, mesh_path_workspace_destroy(&work), memory.Memory_Status.Ok);
	if !testing.expect_value(t, mesh_path_workspace_prepare(&work, &source, len(rays)), mesh_cut.Status.Ok)
	{
		return;
	}
	front, back: mesh_cut.Mesh;
	status: mesh_cut.Status;
	insufficient: mesh_cut.Path_Workspace = work.view;
	insufficient.seams = insufficient.seams[:len(insufficient.seams)-1];
	front, back, status = mesh_cut.split_path(&source, {0, 0, -10}, rays[:], &insufficient);
	testing.expect_value(t, status, mesh_cut.Status.Out_Of_Memory);
	testing.expect_value(t, front.ownership, mesh_cut.Ownership.Empty);
	testing.expect_value(t, back.ownership, mesh_cut.Ownership.Empty);
	testing.expect_value(t, vertices, mesh_slice_box_vertices());
	mesh_cut.destroy(&front);
	mesh_cut.destroy(&back);
	// signed zero remains one exact position identity in caller-owned seam storage
	seam_frame: mesh_cut.Path_Frame = {seams=work.view.seams[:2]};
	for &entry in seam_frame.seams
	{
		entry.joint_plus_one = 0;
	}
	negative_zero: f32 = transmute(f32)u32(0x80000000);
	testing.expect_value(t, mesh_cut.path_seam_set(&seam_frame, {0, negative_zero, 1}, 1), mesh_cut.Status.Ok);
	testing.expect_value(t, mesh_cut.path_seam_joint(&seam_frame, {negative_zero, 0, 1}), 1);
	testing.expect_value(t, mesh_cut.path_seam_set(&seam_frame, {negative_zero, 0, 1}, 2), mesh_cut.Status.Ok);
	testing.expect_value(t, mesh_cut.path_seam_joint(&seam_frame, {0, negative_zero, 1}), 2);
	front, back, status = mesh_cut.split_path(&source, {0, 0, -10}, rays[:], &work.view);
	defer mesh_cut.destroy(&front);
	defer mesh_cut.destroy(&back);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	for mesh in ([2]^mesh_cut.Mesh{&front, &back})
	{
		mesh_slice_closed(t, mesh);
		testing.expect(t, mesh_path_volume(mesh) > 0);
		if !testing.expect(t, len(mesh.interior) > 0)
		{
			return;
		}
		normal: [3]f32 = mesh.vertices[mesh.interior[0]].normal;
		normal_changes: int;
		for index in mesh.interior
		{
			vertex: mesh_cut.Vertex = mesh.vertices[index];
			depth: f64 = f64(vertex.position.z)+10;
			progress: f64 = f64(vertex.position.x)/depth;
			segment: int;
			for segment+2 < len(rays) && progress > f64(rays[segment+1].x)/10
			{
				segment += 1;
			}
			a, b: [3]f32 = rays[segment], rays[segment+1];
			parameter: f64 = (progress-f64(a.x)/10)/(f64(b.x-a.x)/10);
			expected: f64 = (f64(a.y)+parameter*f64(b.y-a.y))/10*depth;
			testing.expect(t, abs(f64(vertex.position.y)-expected) < 2e-5);
			if normal.x*vertex.normal.x+normal.y*vertex.normal.y+normal.z*vertex.normal.z < 0.99
			{
				normal_changes += 1;
			}
		}
		testing.expect(t, normal_changes > 0);
		for index in mesh.exterior
		{
			vertex: mesh_cut.Vertex = mesh.vertices[index];


			testing.expect_value(t, vertex.normal, [3]f32{0, 0, 1});
		}
	}
	testing.expect(t, abs(mesh_path_volume(&front)+mesh_path_volume(&back)-8) < 1e-4);
	testing.expect_value(t, vertices, mesh_slice_box_vertices());
	first, second: mesh_cut.Mesh;
	first, second, status = mesh_cut.split(&front, {0, 0, 1}, 0);
	defer mesh_cut.destroy(&first);
	defer mesh_cut.destroy(&second);
	if testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		mesh_slice_closed(t, &first);
		mesh_slice_closed(t, &second);
		testing.expect(t, abs(mesh_path_volume(&first)+mesh_path_volume(&second)-mesh_path_volume(&front)) < 1e-4);
	}
	// a shorter path reuses the same spans after a completed split
	shorter: [3][3]f32 = {{-2, 0.3, 10}, {0, -0.2, 10}, {2, 0.3, 10}};
	reused_front, reused_back: mesh_cut.Mesh;
	reused_front, reused_back, status = mesh_cut.split_path(&source, {0, 0, -10}, shorter[:], &work.view);
	defer mesh_cut.destroy(&reused_front);
	defer mesh_cut.destroy(&reused_back);
	if testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		mesh_slice_closed(t, &reused_front);
		mesh_slice_closed(t, &reused_back);
		testing.expect(t, abs(mesh_path_volume(&reused_front)+mesh_path_volume(&reused_back)-8) < 1e-4);
	}
}

@(test)
mesh_path_vertical_and_diagonal_arcs_choose_their_own_axis :: proc(t: ^testing.T)
{
	vertices: [8]mesh_cut.Vertex = mesh_slice_box_vertices();
	indices: [36]u32 = MESH_SLICE_BOX_INDICES;
	source: mesh_cut.Mesh = {vertices=vertices[:], exterior=indices[:], ownership=.Borrowed};
	work: Mesh_Path_Test_Workspace;
	defer testing.expect_value(t, mesh_path_workspace_destroy(&work), memory.Memory_Status.Ok);
	if !testing.expect_value(t, mesh_path_workspace_prepare(&work, &source, 5), mesh_cut.Status.Ok)
	{
		return;
	}
	for rays in ([2][5][3]f32{
		{{-0.4, -2, 10}, {0.3, -0.5, 10}, {0.45, 0, 10}, {0.3, 0.5, 10}, {-0.4, 2, 10}},
		{{-2, -2, 10}, {-0.5, -0.1, 10}, {0, 0.45, 10}, {0.5, 0.9, 10}, {2, 2, 10}},
	})
	{
		sampled: [5][3]f32 = rays;
		front, back: mesh_cut.Mesh;
		status: mesh_cut.Status;
		front, back, status = mesh_cut.split_path(&source, {0, 0, -10}, sampled[:], &work.view);
		defer mesh_cut.destroy(&front);
		defer mesh_cut.destroy(&back);
		if !testing.expect_value(t, status, mesh_cut.Status.Ok)
		{
			return;
		}
		mesh_slice_closed(t, &front);
		mesh_slice_closed(t, &back);
		testing.expect(t, abs(mesh_path_volume(&front)+mesh_path_volume(&back)-8) < 1e-4);
	}
}

@(test)
mesh_path_hollow_body_retains_inner_boundary :: proc(t: ^testing.T)
{
	vertices: [16]mesh_cut.Vertex = mesh_slice_hollow_vertices();
	indices: [72]u32 = mesh_slice_hollow_indices();
	source: mesh_cut.Mesh = {vertices=vertices[:], exterior=indices[:], ownership=.Borrowed};
	rays: [5][3]f32 = {{-2, -0.2, 10}, {-0.6, 0.15, 10}, {0, 0.25, 10}, {0.6, 0.15, 10}, {2, -0.2, 10}};
	work: Mesh_Path_Test_Workspace;
	defer testing.expect_value(t, mesh_path_workspace_destroy(&work), memory.Memory_Status.Ok);
	if !testing.expect_value(t, mesh_path_workspace_prepare(&work, &source, len(rays)), mesh_cut.Status.Ok)
	{
		return;
	}
	front, back: mesh_cut.Mesh;
	status: mesh_cut.Status;
	front, back, status = mesh_cut.split_path(&source, {0, 0, -10}, rays[:], &work.view);
	defer mesh_cut.destroy(&front);
	defer mesh_cut.destroy(&back);
	if !testing.expect_value(t, status, mesh_cut.Status.Ok)
	{
		return;
	}
	mesh_slice_closed(t, &front);
	mesh_slice_closed(t, &back);
	testing.expect(t, abs(mesh_path_volume(&front)+mesh_path_volume(&back)-7) < 1e-4);
	for mesh in ([2]^mesh_cut.Mesh{&front, &back})
	{
		for index: int = 0; index < len(mesh.interior); index += 3
		{
			a: [3]f32 = mesh.vertices[mesh.interior[index]].position;
			b: [3]f32 = mesh.vertices[mesh.interior[index+1]].position;
			c: [3]f32 = mesh.vertices[mesh.interior[index+2]].position;
			center: [3]f32 = (a+b+c)/3;
			testing.expect(t, abs(center.x) >= 0.49999 || abs(center.y) >= 0.49999 || abs(center.z) >= 0.49999);
		}
	}
}

@(test)
mesh_path_rejects_reversals_and_incomplete_crossings_without_fallback :: proc(t: ^testing.T)
{
	vertices: [8]mesh_cut.Vertex = mesh_slice_box_vertices();
	indices: [36]u32 = MESH_SLICE_BOX_INDICES;
	source: mesh_cut.Mesh = {vertices=vertices[:], exterior=indices[:], ownership=.Borrowed};
	work: Mesh_Path_Test_Workspace;
	defer testing.expect_value(t, mesh_path_workspace_destroy(&work), memory.Memory_Status.Ok);
	if !testing.expect_value(t, mesh_path_workspace_prepare(&work, &source, 4), mesh_cut.Status.Ok)
	{
		return;
	}
	for rays in ([2][4][3]f32{
		{{-2, 0, 10}, {0.5, 0, 10}, {-0.5, 0, 10}, {2, 0, 10}},
		{{-0.2, 0, 10}, {0, 0.1, 10}, {0.1, 0, 10}, {0.2, 0, 10}},
	})
	{
		sampled: [4][3]f32 = rays;
		front, back: mesh_cut.Mesh;
		status: mesh_cut.Status;
		front, back, status = mesh_cut.split_path(&source, {0, 0, -10}, sampled[:], &work.view);
		defer mesh_cut.destroy(&front);
		defer mesh_cut.destroy(&back);
		testing.expect_value(t, status, mesh_cut.Status.Unsupported_Path);
		testing.expect_value(t, front.ownership, mesh_cut.Ownership.Empty);
		testing.expect_value(t, back.ownership, mesh_cut.Ownership.Empty);
	}
	testing.expect_value(t, vertices, mesh_slice_box_vertices());
}

@(test)
mesh_path_real_hull_arc_produces_cookable_closed_triangles :: proc(t: ^testing.T)
{
	owner: slice_lab.Case;
	defer slice_lab.case_destroy(&owner);
	if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok)
	{
		return;
	}
	source: mesh_cut.Mesh;
	status: physics.Status;
	source, status = slice_lab.case_path_hull_mesh(&owner.root_nodes[4]);
	defer mesh_cut.destroy(&source);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	rays: [5][3]f32 = {{-1.6, -0.35, 20}, {-0.5, 0.25, 20}, {0, 0.4, 20}, {0.5, 0.25, 20}, {1.6, -0.35, 20}};
	for &ray in rays
	{
		unit: physics.Vector3 = slice_lab.case_path_unit_ray({ray.x, ray.y, ray.z});
		ray = {unit.x, unit.y, unit.z};
	}
	work: Mesh_Path_Test_Workspace;
	defer testing.expect_value(t, mesh_path_workspace_destroy(&work), memory.Memory_Status.Ok);
	if !testing.expect_value(t, mesh_path_workspace_prepare(&work, &source, len(rays)), mesh_cut.Status.Ok)
	{
		return;
	}
	if !testing.expect_value(t, slice_lab.case_path_proxy_endpoints(&source, {0, 0, -20}, rays[:], work.view.points), physics.Status.Ok)
	{
		return;
	}
	front, back: mesh_cut.Mesh;
	cut_status: mesh_cut.Status;
	front, back, cut_status = mesh_cut.split_path(&source, {0, 0, -20}, rays[:], &work.view);
	defer mesh_cut.destroy(&front);
	defer mesh_cut.destroy(&back);
	if !testing.expect_value(t, cut_status, mesh_cut.Status.Ok)
	{
		return;
	}
	for mesh in ([2]^mesh_cut.Mesh{&front, &back})
	{
		for indices in ([2][]u32{mesh.exterior, mesh.interior})
		{
			for index: int = 0; index < len(indices); index += 3
			{
				a: [3]f32 = mesh.vertices[indices[index]].position;
				b: [3]f32 = mesh.vertices[indices[index+1]].position;
				c: [3]f32 = mesh.vertices[indices[index+2]].position;
				testing.expect_value(t, physics.shape_validate(physics.triangle(
					{a.x, a.y, a.z}, {b.x, b.y, b.z}, {c.x, c.y, c.z})), physics.Status.Ok);
			}
		}
		mesh_slice_closed(t, mesh);
	}
}

mesh_path_arrangement_boundary :: proc(t: ^testing.T, positions: [][3]f32,
	walk: []int, expected_components: int, expected_signed, expected_absolute: f64,
	u: [3]f64 = {1, 0, 0}, v: [3]f64 = {0, 1, 0}, extra_walk: []int = nil)
{
	contours: mesh_cut.Contours;
	front, back: mesh_cut.Builder;
	projected: [dynamic][2]f64;
	order: [dynamic]int;
	loops: [dynamic]mesh_cut.Loop;
	defer
	{
		mesh_cut.contours_destroy(&contours);
		mesh_cut.builder_destroy(&front);
		mesh_cut.builder_destroy(&back);
		delete(projected);
		delete(order);
		delete(loops);
	}
	for point in positions
	{
		_, status := mesh_cut.contour_point(&contours, point);
		if !testing.expect_value(t, status, mesh_cut.Status.Ok)
		{
			return;
		}
		append(&projected, [2]f64{f64(point.x)*u.x+f64(point.y)*u.y+f64(point.z)*u.z,
			f64(point.x)*v.x+f64(point.y)*v.y+f64(point.z)*v.z});
	}
	for ring in ([2][]int{walk, extra_walk})
	{
		if len(ring) == 0
		{
			continue;
		}
		start: int = len(order);
		for point, slot in ring
		{
			append(&order, point);
			next: int = ring[(slot+1)%len(ring)];
			if point == next
			{
				continue;
			}
			triangle: [3]mesh_cut.Vertex;
			for position, corner in ([3][3]f32{positions[point], positions[next], {0, 0, -1}})
			{
				triangle[corner] = {position=position, normal={0, 0, 1}};
			}
			for builder in ([2]^mesh_cut.Builder{&front, &back})
			{
				if !testing.expect_value(t, mesh_cut.builder_triangle(builder, triangle, .Exterior), mesh_cut.Status.Ok)
				{
					return;
				}
			}
		}
		append(&loops, mesh_cut.Loop{start=start, count=len(ring)});
	}
	if !testing.expect_value(t, mesh_cut.contours_arrange(&contours, &projected, &order, &loops,
		u, v, &front, &back), mesh_cut.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, len(loops), expected_components);
	for point in extra_walk
	{
		incidences: int;
		for loop in loops
		{
			for other in order[loop.start:loop.start+loop.count]
			{
				if point == other
				{
					incidences += 1;
				}
			}
		}
		testing.expect(t, incidences > 0);
	}
	signed, absolute: f64;
	for loop in loops
	{
		signed += loop.area;
		absolute += abs(loop.area);
		testing.expect(t, loop.count >= 3 && loop.area != 0);
		for point, slot in order[loop.start:loop.start+loop.count]
		{
			for other: int = slot+1; other < loop.count; other += 1
			{
				testing.expect(t, point != order[loop.start+other]);
			}
		}
	}
	testing.expect(t, abs(signed-expected_signed) <= 1e-14);
	testing.expect(t, abs(absolute-expected_absolute) <= 1e-14);
	for builder in ([2]^mesh_cut.Builder{&front, &back})
	{
		for vertex in builder.vertices
		{


			testing.expect_value(t, vertex.normal, [3]f32{0, 0, 1});
		}
		for index: int = 0; index < len(builder.exterior); index += 3
		{
			a, b, c: [3]f32 = builder.vertices[builder.exterior[index]].position,
				builder.vertices[builder.exterior[index+1]].position, builder.vertices[builder.exterior[index+2]].position;
			normal: [3]f64 = mesh_cut.cross64({f64(b.x)-f64(a.x), f64(b.y)-f64(a.y), f64(b.z)-f64(a.z)},
				{f64(c.x)-f64(a.x), f64(c.y)-f64(a.y), f64(c.z)-f64(a.z)});
			testing.expect(t, normal.x != 0 || normal.y != 0 || normal.z != 0);
		}
	}
	cap_front, cap_back: mesh_cut.Builder;
	defer mesh_cut.builder_destroy(&cap_front);
	defer mesh_cut.builder_destroy(&cap_back);
	for loop in loops
	{
		if !testing.expect_value(t, mesh_cut.loop_cap(&contours, projected[:], order[:], loop,
			{normal={0, 0, 1}}, u, v, &cap_front, &cap_back), mesh_cut.Status.Ok)
		{
			return;
		}
	}
	cap_area: f64;
	for index: int = 0; index < len(cap_front.interior); index += 3
	{
		a, b, c: [3]f32 = cap_front.vertices[cap_front.interior[index]].position,
			cap_front.vertices[cap_front.interior[index+1]].position, cap_front.vertices[cap_front.interior[index+2]].position;
		chart: [3][2]f64;
		for point, slot in ([3][3]f32{a, b, c})
		{
			chart[slot] = {f64(point.x)*u.x+f64(point.y)*u.y+f64(point.z)*u.z,
				f64(point.x)*v.x+f64(point.y)*v.y+f64(point.z)*v.z};
		}
		area: f64 = mesh_cut.area2(chart[0], chart[1], chart[2]);
		testing.expect(t, area != 0);
		cap_area += abs(area);
	}
	testing.expect(t, abs(cap_area-expected_absolute) <= 1e-12);
}

@(test)
mesh_path_degenerate_sections_preserve_closed_boundaries :: proc(t: ^testing.T)
{
	mesh_path_touching_hole_boundary(t);
	// lower-bound AB and AC intersections have one stored position but different incoming edges
	points: [9]mesh_cut.Path_Point = {
		{-0.071369114131562675, -5.9346189593756707e-08},
		{-0.028949752287556463, 0.011258212931939082},
		{-0.019299829363501799, -0.011258178175945066},
		{-0.0096499140919525817, 0.011258233925151172},
		{-1.0989436618342353e-08, -0.011258213190299257},
		{0.0096499035364974659, 0.011258293511258552},
		{0.019299804786380007, -0.011258182926274609},
		{0.02894973843832991, 0.011258254880113743},
		{0.071369114131562883, 1.0402618686662452e-07},
	};
	seams: [64]mesh_cut.Path_Seam;
	frame: mesh_cut.Path_Frame = {
		origin={5.224122524261475, 7.356388092041016, 5.654787540435791},
		u={0.8198628249475356, -0.570690703191474, -0.04622844968055473},
		v={-0.26400631829267307, -0.44844746866678764, 0.8539294653236286},
		forward={-0.5080606382810958, -0.6879004209456274, -0.5183313599351618},
		points=points[:], seams=seams[:],
	};
	triangle: [3]mesh_cut.Vertex = {
		{position={-0.51372718811035156, -0.29768535494804382, -0.14681974053382874}, normal={0.56469506, 0.18612084, -0.8040389}},
		{position={-0.2691500186920166, -0.39087671041488647, 0.0033802669495344162}, normal={0.56469506, 0.18612084, -0.8040389}},
		{position={-0.26915004849433899, -0.39087671041488647, 0.003380252979695797}, normal={0.56469506, 0.18612084, -0.8040389}},
	};
	polygon, count, status := mesh_cut.path_slab(&frame, triangle, 4);
	testing.expect_value(t, status, mesh_cut.Status.Ok);
	// both upper crossings also collapse, leaving a successful empty polygon
	testing.expect_value(t, count, 2);
	for index: int = 0; index < count; index += 1
	{
		testing.expect(t, polygon[index].position != polygon[(index+1)%count].position);
	}
	// a collapsed lower polygon can recover distinct original-edge intersections at the upper bound
	recovery_points: [9]mesh_cut.Path_Point = {
		{-0.0028118714983094767, 2.3972590106994668e-06},
		{-0.0014257765397396884, -0.0005529597190864371},
		{-0.00095076987664413257, 0.00055501516204411398},
		{-0.00047535089255436536, -0.00055378336044644772},
		{-2.806133967425066e-07, 0.00055421891280206948},
		{0.00047512069713281452, -0.00055460704162035813},
		{0.0009502552557262491, 0.00055342196715098648},
		{0.0014256382326531553, -0.00055543076261104808},
		{0.0028118714983095101, -2.399942751501689e-06},
	};
	for &entry in seams
	{
		entry.joint_plus_one = 0;
	}
	frame = {
		origin={0, 0, -10},
		u={-0.7067763905688629, 0.7069796559403687, 0.025434225384075228},
		v={-0.705960740733849, -0.7071669599133454, 0.03917043974009055},
		forward={0.045678947853089485, 0.009729177424362943, 0.9989087930485345},
		points=recovery_points[:], seams=seams[:],
	};
	recovery: [3][3]f32 = {
		{0.46816253662109375, 0.096635110676288605, 0.47979339957237244},
		{0.46368962526321411, 0.10311377793550491, 0.48558735847473145},
		{0.46816250681877136, 0.096635110676288605, 0.47979342937469482},
	};
	for point, corner in recovery
	{
		triangle[corner] = {position=point, normal={0, 0, 1}};
	}
	polygon, count, status = mesh_cut.path_slab(&frame, triangle, 5);
	testing.expect_value(t, status, mesh_cut.Status.Ok);
	testing.expect_value(t, count, 3);
	expected: [3][3]f32 = {
		{0.46759191155433655, 0.09746161848306656, 0.48053255677223206},
		{0.46476370096206665, 0.10155809670686722, 0.4841960668563843},
		{0.46476367115974426, 0.10155806690454483, 0.48419609665870667},
	};
	for point, corner in expected
	{
		testing.expect_value(t, polygon[corner].position, point);
	}
	// exact boundary entries and consecutive rounded duplicates retain valid labels
	simple_points: [4]mesh_cut.Path_Point = {{-2, 0}, {0, 1}, {1, -1}, {2, 0}};
	for &entry in seams
	{
		entry.joint_plus_one = 0;
	}
	frame = {u={1, 0, 0}, v={0, 1, 0}, forward={0, 0, 1}, points=simple_points[:], seams=seams[:]};
	for positions in ([2][3][3]f32{{{-1, 0, 1}, {0, 1, 1}, {2, 0, 1}}, {{0, 0, 1}, {0, 0, 1}, {2, 1, 1}}})
	{
		for position, corner in positions
		{
			triangle[corner] = {position=position, normal={0, 0, 1}};
		}
		_, _, status = mesh_cut.path_slab(&frame, triangle, 1);
		testing.expect_value(t, status, mesh_cut.Status.Ok);
	}
	square: [4][3]f32 = {{0, 0, 0}, {2, 0, 0}, {2, 2, 0}, {0, 2, 0}};
	duplicate_walk: [6]int = {0, 0, 1, 2, 3, 0};
	mesh_path_arrangement_boundary(t, square[:], duplicate_walk[:], 1, 8, 8);
	epsilon: f32 = core_math.F32_EPSILON;
	rounded: [4][3]f32 = {{1, 1, 0}, {2, 1, 0}, {1, 1-epsilon, 0}, {1+epsilon, 1+epsilon, 0}};
	walk: [4]int = {0, 1, 2, 3};
	mesh_path_arrangement_boundary(t, rounded[:], walk[:], 1, -f64(epsilon), f64(epsilon));
	overlap: [4][3]f32 = {{0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {2, -1, 0}};
	mesh_path_arrangement_boundary(t, overlap[:], walk[:], 1, -2, 2);
	lobes: [4][3]f32 = {{0, 0, 0}, {2, 2, 0}, {0, 2, 0}, {2, 0, 0}};
	mesh_path_arrangement_boundary(t, lobes[:], walk[:], 2, 0, 4);
	// the retrace supplies boundary subdivisions before its opposite edges cancel
	shared: [6][3]f32 = {{0, 0, 0}, {2, 0, 0}, {2, 2, 0}, {0, 2, 0}, {0.5, 0, 0}, {1.5, 0, 0}};
	retrace: [2]int = {4, 5};
	mesh_path_arrangement_boundary(t, shared[:], walk[:], 1, 8, 8, extra_walk=retrace[:]);
	// the exact stored retrace remains an incidence through a rotated chart
	stored: [4][3]f32 = {
		{-0.40909239649772644, -0.3550374507904053, -0.07859314978122711},
		{-0.40909239649772644, -0.3550373613834381, -0.07859308272600174},
		{-0.40909239649772644, -0.3550373911857605, -0.07859310507774353},
		{-0.3090924, -0.35503745, -0.07859315},
	};
	testing.expect_value(t, mesh_cut.contour_stored_incidence(stored[0], stored[1], stored[2]), mesh_cut.Visibility.Blocked);
	normal: [3]f64 = {-0.08301345, 0.63293684, -0.76974005};
	u: [3]f64 = mesh_cut.cross64({0, 1, 0}, normal);
	u /= core_math.sqrt(u.x*u.x+u.y*u.y+u.z*u.z);
	u = -u;
	v: [3]f64 = mesh_cut.cross64(normal, u);
	chart: [4][2]f64;
	for point, index in stored
	{
		chart[index] = {f64(point.x)*u.x+f64(point.y)*u.y+f64(point.z)*u.z,
			f64(point.x)*v.x+f64(point.y)*v.y+f64(point.z)*v.z};
	}
	area: f64 = mesh_cut.area2(chart[0], chart[2], chart[3]);
	mesh_path_arrangement_boundary(t, stored[:], walk[:], 1, area, abs(area), u, v);
}

mesh_path_cap_edge_balance :: proc "contextless" (builder: ^mesh_cut.Builder, a, b: [3]f32) -> int
{
	balance: int;
	for index: int = 0; index < len(builder.interior); index += 3
	{
		for corner: int = 0; corner < 3; corner += 1
		{
			p: [3]f32 = builder.vertices[builder.interior[index+corner]].position;
			q: [3]f32 = builder.vertices[builder.interior[index+(corner+1)%3]].position;
			if p == a && q == b
			{
				balance += 1;
			}
			else if p == b && q == a
			{
				balance -= 1;
			}
		}
	}
	return balance;
}

mesh_path_touching_hole_boundary :: proc(t: ^testing.T)
{
	// a shared corner joins a nonzero tiny hole to the outer boundary
	points: [9][3]f32 = {
		{0.05724218487739563, 0.03815379738807678, -0.10677226632833481},
		{0.05747579410672188, 0.03816009685397148, -0.10679111629724503},
		{0.1763693392276764, 0.04136502370238304, -0.11638203263282776},
		{0.2789359986782074, 2.4404045451120737e-09, -0.03742189332842827},
		{0.2150518149137497, -0.06905203312635422, 0.10082653909921646},
		{0.048675913363695145, 0.020583614706993103, -0.07180570811033249},
		{0.05710456147789955, 0.037209685891866684, -0.10490221530199051},
		{0.05724218487739563, 0.038153793662786484, -0.10677225887775421},
		{0.05724218860268593, 0.038153793662786484, -0.10677225887775421},
	};
	edges: [10][2]int = {{6, 0}, {0, 7}, {7, 8}, {8, 0}, {0, 1}, {1, 2}, {2, 3}, {3, 4}, {4, 5}, {5, 6}};
	normal: [3]f32 = {0.012359476648271084, 0.8922508358955383, 0.45137083530426025};
	contours: mesh_cut.Contours = {tolerance=4.4838168396704408e-7};
	defer mesh_cut.contours_destroy(&contours);
	for edge in edges
	{
		if !testing.expect_value(t, mesh_cut.contour_segment(&contours, points[edge[0]], points[edge[1]], {.Front, .Back}), mesh_cut.Status.Ok)
		{
			return;
		}
	}
	front, back: mesh_cut.Builder;
	defer mesh_cut.builder_destroy(&front);
	defer mesh_cut.builder_destroy(&back);
	if !testing.expect_value(t, mesh_cut.contours_cap(&contours, {normal=normal}, &front, &back), mesh_cut.Status.Ok)
	{
		return;
	}
	for builder, side in ([2]^mesh_cut.Builder{&front, &back})
	{
		direction: int = 1 if side == 0 else -1;
		expected_normal: [3]f32 = -normal if side == 0 else normal;
		if !testing.expect(t, len(builder.interior) > 0 && len(builder.interior)%3 == 0) ||
			!testing.expect_value(t, len(builder.parts), len(builder.vertices))
		{
			return;
		}
		for vertex, index in builder.vertices
		{
			for axis: int = 0; axis < 3; axis += 1
			{
				testing.expect(t, abs(vertex.position[axis]) <= core_math.F32_MAX && abs(vertex.normal[axis]) <= core_math.F32_MAX);
			}

			testing.expect_value(t, vertex.normal, expected_normal);
			testing.expect_value(t, builder.parts[index], mesh_cut.Part.Primary);
		}
		for index in builder.interior
		{
			if !testing.expect(t, u64(index) < u64(len(builder.vertices)))
			{
				return;
			}
		}
		for index: int = 0; index < len(builder.interior); index += 3
		{
			a, b, c: [3]f32 = builder.vertices[builder.interior[index]].position,
				builder.vertices[builder.interior[index+1]].position, builder.vertices[builder.interior[index+2]].position;
			cross: [3]f64 = mesh_cut.cross64({f64(b.x)-f64(a.x), f64(b.y)-f64(a.y), f64(b.z)-f64(a.z)},
				{f64(c.x)-f64(a.x), f64(c.y)-f64(a.y), f64(c.z)-f64(a.z)});
			testing.expect(t, cross.x != 0 || cross.y != 0 || cross.z != 0);
			for corner: int = 0; corner < 3; corner += 1
			{
				p: [3]f32 = builder.vertices[builder.interior[index+corner]].position;
				q: [3]f32 = builder.vertices[builder.interior[index+(corner+1)%3]].position;
				expected: int;
				for edge in edges
				{
					if p == points[edge[0]] && q == points[edge[1]]
					{
						expected += direction;
					}
					else if p == points[edge[1]] && q == points[edge[0]]
					{
						expected -= direction;
					}
				}
				testing.expect_value(t, mesh_path_cap_edge_balance(builder, p, q), expected);
			}
		}
		// every original directed edge, including all three tiny-hole edges, survives
		for edge in edges
		{
			testing.expect_value(t, mesh_path_cap_edge_balance(builder, points[edge[0]], points[edge[1]]), direction);
		}
	}
	// odd degrees survive peeling but cannot form closed walks
	odd: mesh_cut.Contours = {tolerance=contours.tolerance};
	defer mesh_cut.contours_destroy(&odd);
	for a: int = 0; a < 4; a += 1
	{
		for b: int = a+1; b < 4; b += 1
		{
			if !testing.expect_value(t, mesh_cut.contour_segment(&odd, points[a], points[b], {.Front, .Back}), mesh_cut.Status.Ok)
			{
				return;
			}
		}
	}
	odd_front, odd_back: mesh_cut.Builder;
	defer mesh_cut.builder_destroy(&odd_front);
	defer mesh_cut.builder_destroy(&odd_back);
	testing.expect_value(t, mesh_cut.contours_cap(&odd, {normal=normal}, &odd_front, &odd_back), mesh_cut.Status.Invalid_Geometry);
}
