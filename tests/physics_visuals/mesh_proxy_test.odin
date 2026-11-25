package physics_visuals

import "core:testing"
import "core:mem"
import core_math "core:math"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"
import slice_lab "entasis_examples:showcases/destruction_slice"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import math "entasis:math"

@(test)
mesh_path_proxy_repair_preserves_closed_volume :: proc(t: ^testing.T)
{
	origin := physics.Vector3{0.3, -0.2, 0.8};
	positions := [6][3]f32{
		{origin.x-0.01, origin.y-0.01, origin.z},
		{origin.x+0.01, origin.y-0.01, origin.z},
		{origin.x+0.01, origin.y+0.01, origin.z},
		{origin.x-0.01, origin.y+0.01, origin.z},
		{origin.x-0.01, origin.y-0.01, origin.z+1.8e-6},
		{origin.x, origin.y, origin.z-0.01},
	};
	faces := [8][3]int{
		{0, 4, 3}, {0, 1, 4}, {1, 2, 4}, {2, 3, 4},
		{0, 3, 5}, {3, 2, 5}, {2, 1, 5}, {1, 0, 5},
	};
	builder: mesh_cut.Builder;
	defer mesh_cut.builder_destroy(&builder);
	invalid: int;
	for face in faces
	{
		points: [3][3]f32;
		for index, corner in face
		{
			points[corner] = positions[index];
		}
		if physics.shape_validate(slice_lab.case_proxy_shape(points)) != .Ok
		{
			invalid += 1;
		}
		normal := slice_lab.case_proxy_normal(points);
		normal /= core_math.sqrt(normal.x*normal.x+normal.y*normal.y+normal.z*normal.z);
		vertices: [3]mesh_cut.Vertex;
		for point, corner in points
		{
			vertices[corner] = {position=point, normal={f32(normal.x), f32(normal.y), f32(normal.z)}};
		}
		testing.expect_value(t, mesh_cut.builder_triangle(&builder, vertices, .Exterior), mesh_cut.Status.Ok);
	}
	testing.expect_value(t, invalid, 2);
	proxy, publish_status := mesh_cut.builder_publish(&builder);
	if !testing.expect_value(t, publish_status, mesh_cut.Status.Ok)
	{
		return;
	}
	defer mesh_cut.destroy(&proxy);
	mesh_slice_closed(t, &proxy, 1e-8);
	volume := slice_lab.case_path_mesh_volume(&proxy, origin);
	testing.expect(t, volume > 0);
	budget := 1e-4*volume;
	proxy_identities: [64]i32;
	proxy_vertices: [3*len(faces)]slice_lab.Case_Proxy_Vertex;
	proxy_faces: [len(faces)]slice_lab.Case_Proxy_Face;
	proxy_links: [3*len(faces)]slice_lab.Case_Proxy_Link;
	workspace: slice_lab.Case_Proxy_Workspace = {
		identities=proxy_identities[:], vertices=proxy_vertices[:],
		faces=proxy_faces[:], links=proxy_links[:],
	};
	before: mesh_cut.Mesh = proxy;
	vertices: [24]mesh_cut.Vertex;
	for vertex, index in proxy.vertices
	{
		vertices[index] = vertex;
	}
	repaired_faces :: 6;
	replacement_bytes :: u64(3*repaired_faces*(size_of(mesh_cut.Vertex)+size_of(mesh_cut.Part)+size_of(u32)));
	admission: slice_lab.Case_Admission;
	output: mesh_cut.Output_Budget = {available=replacement_bytes-1};
	testing.expect_value(t, slice_lab.case_proxy_prepare(&proxy, origin, volume-budget, volume+budget,
		workspace, &output, &admission), physics.Status.Capacity_Missing);
	testing.expect_value(t, admission.outcome, slice_lab.Case_Admission_Outcome.Budget_Exceeded);
	testing.expect_value(t, admission.required, replacement_bytes);
	testing.expect_value(t, admission.available, replacement_bytes-1);
	testing.expect_value(t, mem.compare_ptrs(&proxy, &before, size_of(mesh_cut.Mesh)), 0);
	for vertex, index in proxy.vertices
	{
		testing.expect_value(t, vertex, vertices[index]);
	}
	output = {available=replacement_bytes};
	admission = {};
	if !testing.expect_value(t, slice_lab.case_proxy_prepare(&proxy, origin, volume-budget, volume+budget,
		workspace, &output, &admission), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, admission.outcome, slice_lab.Case_Admission_Outcome.None);
	testing.expect_value(t, mesh_cut.bytes(&proxy), replacement_bytes);
	testing.expect_value(t, len(proxy.exterior)/3, repaired_faces);
	mesh_slice_closed(t, &proxy, 1e-8);
	repaired_volume := slice_lab.case_path_mesh_volume(&proxy, origin);
	testing.expect(t, repaired_volume > 0 && abs(repaired_volume-volume) <= budget);
	for index: int = 0; index < len(proxy.exterior); index += 3
	{
		points: [3][3]f32;
		for corner: int = 0; corner < 3; corner += 1
		{
			points[corner] = proxy.vertices[proxy.exterior[index+corner]].position;
		}
		testing.expect_value(t, physics.shape_validate(slice_lab.case_proxy_shape(points)), physics.Status.Ok);
	}
}

@(test)
mesh_path_proxy_repair_rejects_unrepresentable_centered_faces :: proc(t: ^testing.T)
{
	positions := [4][3]f32{
		{-0.0011889988, -0.033445925, -0.005119982},
		{-0.0018092922, -0.13759442, -0.0131856315},
		{-0.0018092914, -0.13759445, -0.013186594},
		{},
	};
	desired_center := [3]f32{0.43268815, 0.099000864, -0.031583246};
	for axis: int = 0; axis < 3; axis += 1
	{
		positions[3][axis] = f32(4*f64(desired_center[axis])-f64(positions[0][axis])-
			f64(positions[1][axis])-f64(positions[2][axis]));
	}
	faces := [4][3]int{{0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {2, 0, 3}};
	builder: mesh_cut.Builder;
	defer mesh_cut.builder_destroy(&builder);
	triangles: [4]physics.Triangle;
	for face, face_index in faces
	{
		points: [3][3]f32;
		for index, corner in face
		{
			points[corner] = positions[index];
		}
		triangles[face_index] = physics.triangle(
			{points[0].x, points[0].y, points[0].z},
			{points[2].x, points[2].y, points[2].z},
			{points[1].x, points[1].y, points[1].z},
		);
		testing.expect_value(t, simulation.triangle_validate(triangles[face_index]), simulation.Physics_Status.Ok);
		normal := slice_lab.case_proxy_normal(points);
		normal /= core_math.sqrt(normal.x*normal.x+normal.y*normal.y+normal.z*normal.z);
		vertices: [3]mesh_cut.Vertex;
		for point, corner in points
		{
			vertices[corner] = {position=point, normal={f32(normal.x), f32(normal.y), f32(normal.z)}};
		}
		testing.expect_value(t, mesh_cut.builder_triangle(&builder, vertices, .Exterior), mesh_cut.Status.Ok);
	}
	native := simulation.Mesh{
		triangles={memory=&triangles[0], length=len(triangles), id=-1}, scale={1, 1, 1},
	};
	_, center, center_status := simulation.mesh_closed_center_of_mass(&native);
	if !testing.expect_value(t, center_status, simulation.Physics_Status.Ok)
	{
		return;
	}
	shifted := triangles[0];
	shifted.a = math.vector3_subtract(shifted.a, center);
	shifted.b = math.vector3_subtract(shifted.b, center);
	shifted.c = math.vector3_subtract(shifted.c, center);
	if !testing.expect_value(t, simulation.triangle_validate(shifted), simulation.Physics_Status.Invalid_Description)
	{
		return;
	}
	proxy, publish_status := mesh_cut.builder_publish(&builder);
	if !testing.expect_value(t, publish_status, mesh_cut.Status.Ok)
	{
		return;
	}
	defer mesh_cut.destroy(&proxy);
	mesh_slice_closed(t, &proxy, 1e-8);
	before: [12][3]f32;
	for vertex, index in proxy.vertices
	{
		before[index] = vertex.position;
	}
	volume := slice_lab.case_path_mesh_volume(&proxy, {});
	testing.expect(t, volume > 1e-10);
	proxy_identities: [32]i32;
	proxy_vertices: [len(before)]slice_lab.Case_Proxy_Vertex;
	proxy_faces: [len(faces)]slice_lab.Case_Proxy_Face;
	proxy_links: [len(before)]slice_lab.Case_Proxy_Link;
	workspace: slice_lab.Case_Proxy_Workspace = {
		identities=proxy_identities[:], vertices=proxy_vertices[:],
		faces=proxy_faces[:], links=proxy_links[:],
	};
	// the tetrahedral link cannot remove this face without destroying the solid
	short: slice_lab.Case_Proxy_Workspace = workspace;
	short.faces = short.faces[:len(short.faces)-1];
	statuses: [3]physics.Status;
	{
		context.allocator = mem.nil_allocator();
		statuses[0] = slice_lab.case_proxy_prepare(&proxy, {}, volume*(1-1e-4), volume*(1+1e-4), short);
		for &identity in proxy_identities
		{
			identity = max(i32);
		}
		statuses[1] = slice_lab.case_proxy_prepare(&proxy, {}, volume*(1-1e-4), volume*(1+1e-4), workspace);
		statuses[2] = slice_lab.case_proxy_prepare(&proxy, {}, volume*(1-1e-4), volume*(1+1e-4), workspace);
	}
	testing.expect_value(t, statuses[0], physics.Status.Capacity_Missing);
	testing.expect_value(t, statuses[1], physics.Status.Not_Found);
	testing.expect_value(t, statuses[2], physics.Status.Not_Found);
	testing.expect_value(t, len(proxy.vertices), len(before));
	testing.expect_value(t, len(proxy.exterior), 12);
	for vertex, index in proxy.vertices
	{
		testing.expect_value(t, vertex.position, before[index]);
	}
	mesh_slice_closed(t, &proxy, 1e-8);
}
