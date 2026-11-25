package rendering

import "core:math"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"

mesh_triangles :: proc(vertices: []scene.Vec3, indices: []u32,
	vertex_normals: []scene.Vec3 = nil, color: ^rl.Color = nil) -> (rl.Mesh, scene.Status)
{
	mesh: rl.Mesh = {vertexCount=i32(len(indices)), triangleCount=i32(len(indices)/3)};
	mesh.vertices = ([^]f32)(rl.MemAlloc(u32(len(indices)*12)));
	mesh.normals = ([^]f32)(rl.MemAlloc(u32(len(indices)*12)));
	if color != nil
	{
		mesh.colors = ([^]u8)(rl.MemAlloc(u32(len(indices)*4)));
	}
	if mesh.vertices == nil || mesh.normals == nil || (color != nil && mesh.colors == nil)
	{
		rl.MemFree(mesh.vertices);
		rl.MemFree(mesh.normals);
		rl.MemFree(mesh.colors);
		return {}, .Out_Of_Memory;
	}
	for triangle in 0 ..< len(indices)/3
	{
		a: scene.Vec3 = vertices[indices[triangle*3]];
		b: scene.Vec3 = vertices[indices[triangle*3+1]];
		c: scene.Vec3 = vertices[indices[triangle*3+2]];
		n: rl.Vector3 = rl.Vector3Normalize(rl.Vector3CrossProduct(b-a, c-a));
		for corner in 0 ..< 3
		{
			index: int = triangle*3+corner;
			v: scene.Vec3 = vertices[indices[index]];
			vertex_normal: scene.Vec3 = vertex_normals[indices[index]] if len(vertex_normals) != 0 else n;
			for axis in 0 ..< 3
			{
				mesh.vertices[index*3+axis] = v[axis];
				mesh.normals[index*3+axis] = vertex_normal[axis];
			}
			if color != nil
			{
				mesh.colors[index*4], mesh.colors[index*4+1] = color.r, color.g;
				mesh.colors[index*4+2], mesh.colors[index*4+3] = color.b, color.a;
			}
		}
	}
	rl.UploadMesh(&mesh, false);
	return mesh, .Ok;
}

mesh_capsule :: proc(radius, length: f32) -> (rl.Mesh, scene.Status)
{
	vertices: [18*25]scene.Vec3;
	indices: [17*24*6]u32;
	for ring in 0 ..< 18
	{
		latitude: f32 = -math.PI/2 + f32(min(ring, 8)+max(0, ring-9))*(math.PI/16);
		for segment in 0 ..< 25
		{
			angle: f32 = f32(segment)*math.PI/12;
			vertices[ring*25+segment] = {radius*math.cos(latitude)*math.cos(angle), radius*math.sin(latitude) + (-length/2 if ring <= 8 else length/2), radius*math.cos(latitude)*math.sin(angle)};
		}
	}
	for ring in 0 ..< 17
	{
		for segment in 0 ..< 24
		{
			a: u32 = u32(ring*25+segment);
			i: int = (ring*24+segment)*6;
			indices[i] = a;
			indices[i+1] = a+25;
			indices[i+2] = a+1;
			indices[i+3] = a+1;
			indices[i+4] = a+25;
			indices[i+5] = a+26;
		}
	}
	return mesh_triangles(vertices[:], indices[:]);
}

renderer_mesh_bound :: proc(g: ^scene.Geometry) -> u64
{
	switch g.kind
	{
	case .Box: return 36*32;
	case .Sphere: return 6*18*25*32;
	case .Cylinder: return 24*12*32;
	case .Capsule: return 17*24*6*24;
	case .Marker: return 6*8*9*32;
	case .Triangles: return u64(len(g.indices))*24;
	case .Compound: return 0;
	}
	unreachable();
}

renderer_resource_mesh :: proc(g: ^scene.Geometry,
	vertex_normals: []scene.Vec3 = nil, color: ^rl.Color = nil) -> (mesh: rl.Mesh, status: scene.Status)
{
	switch g.kind
	{
	case .Box: mesh = rl.GenMeshCube(g.size.x, g.size.y, g.size.z);
	case .Sphere: mesh = rl.GenMeshSphere(g.size.x, 16, 24);
	case .Cylinder:
		mesh = rl.GenMeshCylinder(g.size.x, g.size.y, 24);
		for i in 0 ..< int(mesh.vertexCount)
		{
			mesh.vertices[i*3+1] -= g.size.y/2;
		}
		rl.UpdateMeshBuffer(mesh, 0, mesh.vertices, mesh.vertexCount*12, 0);
	case .Capsule: mesh, status = mesh_capsule(g.size.x, g.size.y);
	case .Triangles: mesh, status = mesh_triangles(g.vertices, g.indices, vertex_normals, color);
	case .Marker: mesh = rl.GenMeshSphere(0.08, 6, 8);
	case .Compound: unreachable();
	}
	if status != .Ok
	{
		return mesh, status;
	}
	if mesh.vaoId == 0
	{
		return mesh, .Unsupported;
	}
	return mesh, .Ok;
}

// payload passed to vertex/index buffer uploads, excluding driver metadata
renderer_mesh_upload_bytes :: proc (mesh: rl.Mesh) -> u64
{
	bytes: u64;
	vertices: u64 = u64(mesh.vertexCount);
	if mesh.vertices != nil
	{
		bytes += vertices * 12;
	}
	if mesh.normals != nil
	{
		bytes += vertices * 12;
	}
	if mesh.texcoords != nil
	{
		bytes += vertices * 8;
	}
	if mesh.colors != nil
	{
		bytes += vertices * 4;
	}
	if mesh.indices != nil
	{
		bytes += u64(mesh.triangleCount) * 6;
	}
	return bytes;
}

// indirect geometry has one persistent GPU arena. retain raylib's CPU payload
// for future arena growth while dropping the temporary generator GPU objects
renderer_mesh_release_gpu :: proc(mesh: ^rl.Mesh)
{
	gpu: rl.Mesh = {vaoId=mesh.vaoId, vboId=mesh.vboId};
	mesh.vaoId, mesh.vboId = 0, nil;
	rl.UnloadMesh(gpu);
}
