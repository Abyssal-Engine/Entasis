package rendering

import "base:runtime"
import "core:slice"
import slice_art "entasis_examples:showcases/destruction_slice/presentation"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"

slice_mesh_scratch_bytes :: proc(g: ^scene.Geometry) -> u64
{
	return u64(len(g.vertices))*(size_of(scene.Vec3)+size_of(u32));
}

slice_exterior_vertex_order :: proc(a, b: u32, data: rawptr) -> slice.Ordering
{
	g: ^scene.Geometry = (^scene.Geometry)(data);
	for axis: int = 0; axis < 3; axis += 1
	{
		order: slice.Ordering = slice.cmp(g.vertices[a][axis], g.vertices[b][axis]);
		if order != .Equal
		{
			return order;
		}
	}
	return slice.cmp(a, b);
}

// duplicated corners at one exterior position share area-weighted normals
// cap leaves return no override, preserving flat normals from their triangles
slice_mesh_normals :: proc(g: ^scene.Geometry, surface: slice_art.Slice_Surface) -> ([]scene.Vec3, scene.Status)
{
	if surface == .Fracture
	{
		return nil, .Ok;
	}
	order: []u32;
	error: runtime.Allocator_Error;
	order, error = make([]u32, len(g.vertices));
	if error != nil
	{
		return nil, .Out_Of_Memory;
	}
	defer delete(order);
	normals: []scene.Vec3;
	normals, error = make([]scene.Vec3, len(g.vertices));
	if error != nil
	{
		return nil, .Out_Of_Memory;
	}
	for triangle: int = 0; triangle < len(g.indices)/3; triangle += 1
	{
		a, b, c: u32 = g.indices[triangle*3], g.indices[triangle*3+1], g.indices[triangle*3+2];
		normal: scene.Vec3 = rl.Vector3CrossProduct(g.vertices[b]-g.vertices[a], g.vertices[c]-g.vertices[a]);
		normals[a] += normal;
		normals[b] += normal;
		normals[c] += normal;
	}
	for &index, slot in order
	{
		index = u32(slot);
	}
	slice.sort_by_cmp_with_data(order, slice_exterior_vertex_order, g);
	first: int;
	for first < len(order)
	{
		last: int = first+1;
		point: scene.Vec3 = g.vertices[order[first]];
		normal: scene.Vec3 = normals[order[first]];
		for last < len(order) && g.vertices[order[last]] == point
		{
			normal += normals[order[last]];
			last += 1;
		}
		normal = rl.Vector3Normalize(normal);
		for slot: int = first; slot < last; slot += 1
		{
			normals[order[slot]] = normal;
		}
		first = last;
	}
	return normals, .Ok;
}

slice_mesh :: proc(g: ^scene.Geometry, group: u32, surface: slice_art.Slice_Surface) -> (rl.Mesh, scene.Status)
{
	normals, status := slice_mesh_normals(g, surface);
	if status != .Ok
	{
		return {}, status;
	}
	defer delete(normals);
	color: rl.Color = rl.Color(slice_art.slice_surface_color(group, surface));
	return renderer_resource_mesh(g, normals, &color);
}
