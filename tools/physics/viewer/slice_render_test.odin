#+test
package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:testing"
import slice_art "entasis_examples:showcases/destruction_slice/presentation"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"

slice_render_test_duplicated_normals :: proc(t: ^testing.T, original: ^scene.Geometry)
{
	indexed: []scene.Vec3;
	status: scene.Status;
	indexed, status = rendering.slice_mesh_normals(original, .Exterior);
	defer delete(indexed);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	vertices: []scene.Vec3 = make([]scene.Vec3, len(original.indices));
	indices: []u32 = make([]u32, len(original.indices));
	defer delete(vertices);
	defer delete(indices);
	for index, slot in original.indices
	{
		vertices[slot], indices[slot] = original.vertices[index], u32(slot);
	}
	duplicated: scene.Geometry = {kind=.Triangles, vertices=vertices, indices=indices};
	normals: []scene.Vec3;
	normals, status = rendering.slice_mesh_normals(&duplicated, .Exterior);
	defer delete(normals);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	for index, slot in original.indices
	{
		testing.expect(t, rl.Vector3Distance(normals[slot], indexed[index]) < 1e-6);
		testing.expect(t, abs(rl.Vector3Length(normals[slot])-1) < 1e-6);
	}
	face: scene.Vec3 = rl.Vector3Normalize(rl.Vector3CrossProduct(vertices[1]-vertices[0], vertices[2]-vertices[0]));
	testing.expect(t, rl.Vector3Distance(normals[0], face) > 0.05);
	flat: []scene.Vec3;
	flat, status = rendering.slice_mesh_normals(&duplicated, .Fracture);
	defer delete(flat);
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, len(flat), 0);
	testing.expect_value(t, rendering.slice_mesh_scratch_bytes(&duplicated), u64(len(vertices))*16);
}

@(test)
slice_mesh_exact_position_normals_match_indexed_and_duplicated_exteriors :: proc(t: ^testing.T)
{
	for group: u32 = 1; group <= 9; group += 1
	{
		seed: u32 = group*747796405+2891336453;
		seed = ((seed>>((seed>>28)+4))~seed)*277803737;
		seed = (seed>>22)~seed;
		exterior: rl.Color = rl.ColorFromHSV(f32(seed%360), 0.76, 0.96);
		testing.expect_value(t, rl.Color(slice_art.slice_surface_color(group, .Exterior)), exterior);
		cap_color: rl.Color = {u8((u32(exterior.r)+3*250)/4), u8((u32(exterior.g)+3*240)/4),
			u8((u32(exterior.b)+3*211)/4), exterior.a};
		testing.expect_value(t, rl.Color(slice_art.slice_surface_color(group, .Fracture)), cap_color);
	}

	vertices: [8]scene.Vec3 = {
		{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
		{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1},
	};
	indices: [36]u32 = {
		0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7,
		0, 1, 5, 0, 5, 4, 3, 7, 6, 3, 6, 2,
		0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5,
	};
	cube: scene.Geometry = {kind=.Triangles, vertices=vertices[:], indices=indices[:]};
	slice_render_test_duplicated_normals(t, &cube);
	near_vertices: [6]scene.Vec3 = {
		{0, 0, 0}, {1, 0, 0}, {0, 1, 0},
		{1e-7, 0, 0}, {1e-7, 1, 0}, {1e-7, 0, 1},
	};
	near_indices: [6]u32 = {0, 1, 2, 3, 4, 5};
	near: scene.Geometry = {kind=.Triangles, vertices=near_vertices[:], indices=near_indices[:]};
	normals: []scene.Vec3;
	status: scene.Status;
	normals, status = rendering.slice_mesh_normals(&near, .Exterior);
	defer delete(normals);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, normals[0], scene.Vec3{0, 0, 1});
	testing.expect_value(t, normals[3], scene.Vec3{1, 0, 0});
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice), scene.Status.Ok)
	{
		return;
	}
	packet: ^scene.Scene_Packet = &f.session.observation.packet;
	sphere: ^scene.Geometry;
	for entity in packet.entities
	{
		if entity.kind != .Body || entity.source_handle != f.owner.parents[4].value
		{
			continue;
		}
		sphere = &packet.geometries[entity.geometry];
	}
	if !testing.expect(t, sphere != nil)
	{
		return;
	}
	testing.expect_value(t, sphere.kind, scene.Geometry_Kind.Triangles);
	slice_render_test_duplicated_normals(t, sphere);
}
