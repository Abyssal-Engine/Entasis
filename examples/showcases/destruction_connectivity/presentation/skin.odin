package destruction_connectivity_presentation

import "core:math"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import bridge_art "entasis_examples:showcases/destruction_assets/connectivity_bridge"
import scene "entasis_tools:physics/scene"
import observation "entasis_tools:physics/observation"

BAKED_MESH_COUNT :: len(bridge_art.MESHES);
BAKED_PIECE_COUNT :: len(bridge_art.PIECES);
WATER_GEOMETRY :: u32(BAKED_MESH_COUNT)+bridge_art.PIECE_WATER;
COOKED_PART_COUNT :: int(Bridge_Art_Part.Trim)+1;
CELL_SURFACE_CAPACITY :: 2*COOKED_PART_COUNT;

Cell_Surface_Size :: struct
{
	vertices, indices: int,
	part: u32,
}

Cell_Surface_Sizes :: [CELL_SURFACE_CAPACITY]Cell_Surface_Size;

bridge_art_word :: proc(data: []u8, offset: int) -> u32
{
	return u32(data[offset]) | u32(data[offset+1])<<8 | u32(data[offset+2])<<16 | u32(data[offset+3])<<24;
}

bridge_art_vertex :: proc(mesh: bridge_art.Mesh, vertex: int) -> physics.Vector3
{
	base: int = (int(mesh.vertex_start)+vertex)*12;
	data: []u8 = bridge_art.VERTICES;
	return {transmute(f32)bridge_art_word(data, base), transmute(f32)bridge_art_word(data, base+4),
		transmute(f32)bridge_art_word(data, base+8)};
}

bridge_art_index :: proc(mesh: bridge_art.Mesh, index: int) -> u32
{
	return bridge_art_word(bridge_art.INDICES, (int(mesh.index_start)+index)*4);
}

baked_mesh :: proc(index: int) -> bridge_art.Mesh
{
	@(static, rodata)
	meshes: [BAKED_MESH_COUNT]bridge_art.Mesh = bridge_art.MESHES;
	return meshes[index];
}

baked_piece :: proc(index: int) -> bridge_art.Piece
{
	@(static, rodata)
	pieces: [BAKED_PIECE_COUNT]bridge_art.Piece = bridge_art.PIECES;
	return pieces[index];
}

baked_mesh_size :: proc(index: int) -> (vertices, indices: int)
{
	mesh: bridge_art.Mesh = baked_mesh(index);
	return int(mesh.vertex_count), int(mesh.index_count);
}

baked_mesh_write :: proc(index: int, destination: ^scene.Geometry)
{
	mesh: bridge_art.Mesh = baked_mesh(index);
	bound: scene.Vec3 = {math.F32_MAX, math.F32_MAX, math.F32_MAX};
	destination.minimum, destination.maximum = bound, -bound;
	batch: observation.Masonry_Surface = {geometry=destination};
	for vertex in 0 ..< len(destination.vertices)
	{
		point: physics.Vector3 = bridge_art_vertex(mesh, vertex);
		observation.masonry_vertex(&batch, {point.x, point.y, point.z});
	}
	for &value, cursor in destination.indices
	{
		value = bridge_art_index(mesh, cursor);
	}
}

baked_piece_size :: proc(index: int) -> int
{
	return int(baked_piece(index).mesh_count);
}

baked_piece_write :: proc(index: int, children: []scene.Geometry_Child)
{
	piece: bridge_art.Piece = baked_piece(index);
	for &child, cursor in children
	{
		mesh: u32 = piece.first_mesh+u32(cursor);
		child = {geometry=mesh, part=baked_mesh(int(mesh)).style, pose=scene.IDENTITY};
	}
}

baked_piece_geometry :: proc(piece: u32) -> u32
{
	return u32(BAKED_MESH_COUNT)+piece;
}

cell_detail_range :: proc(origin: destruction.Chunk_ID) -> bridge_art.Piece
{
	@(static, rodata)
	detail_ranges: [len(bridge_art.DETAIL_RANGES)]bridge_art.Piece = bridge_art.DETAIL_RANGES;
	return detail_ranges[origin];
}

cell_detail_mesh :: proc(index: u32) -> bridge_art.Mesh
{
	@(static, rodata)
	detail_meshes: [len(bridge_art.DETAIL_MESHES)]bridge_art.Mesh = bridge_art.DETAIL_MESHES;
	return detail_meshes[index];
}

cell_cooked_part :: proc(kind: destruction.Session_Face_Kind) -> int
{
	return int(Bridge_Art_Part.Core) if kind == .Fracture else int(Bridge_Art_Part.Stone);
}

Cell_Detail :: struct
{
	packet: ^scene.Scene_Packet,
	predecessor: u32,
	pose: physics.Rigid_Pose,
	planes: []cooking.Convex_Clip_Plane,
	polygon, scratch: []observation.Masonry_Clip_Vertex,
}

cell_skin_measure :: proc(hull: ^physics.Convex_Hull, pose: physics.Rigid_Pose, origin: destruction.Chunk_ID,
	kinds: []destruction.Session_Face_Kind, detail: Cell_Detail) -> (Cell_Surface_Sizes, int, scene.Status)
{
	batches: [CELL_SURFACE_CAPACITY]observation.Masonry_Surface;
	status: scene.Status = cell_skin_surfaces(hull, pose, origin, kinds, detail, &batches);
	if status != .Ok
	{
		return {}, 0, status;
	}
	sizes: Cell_Surface_Sizes;
	count: int;
	for surface, index in batches
	{
		part: u32 = u32(index) if index < COOKED_PART_COUNT else DETAIL_PART_FIRST+u32(index-COOKED_PART_COUNT);
		sizes[index] = {surface.vertices, surface.indices, part};
		count += 1 if surface.vertices > 0 else 0;
	}
	return sizes, count, .Ok;
}

cell_skin_write :: proc(hull: ^physics.Convex_Hull, pose: physics.Rigid_Pose, origin: destruction.Chunk_ID,
	kinds: []destruction.Session_Face_Kind, detail: Cell_Detail, destinations: []scene.Geometry) -> scene.Status
{
	batches: [CELL_SURFACE_CAPACITY]observation.Masonry_Surface;
	for &geometry, index in destinations
	{
		batches[index].geometry = &geometry;
	}
	return cell_skin_surfaces(hull, pose, origin, kinds, detail, &batches);
}

cell_skin_surfaces :: proc(hull: ^physics.Convex_Hull, pose: physics.Rigid_Pose, origin: destruction.Chunk_ID,
	kinds: []destruction.Session_Face_Kind, detail: Cell_Detail,
	batches: ^[CELL_SURFACE_CAPACITY]observation.Masonry_Surface) -> scene.Status
{
	face_count: int = int(hull.face_start_indices.length);
	if len(kinds) != face_count
	{
		return .Invalid_Data;
	}
	starts: []i32 = hull.face_start_indices.memory[:face_count];
	ring: []i32 = hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)];
	for first, face in starts
	{
		last: int = int(starts[face+1]) if face+1 < face_count else len(ring);
		batch: ^observation.Masonry_Surface = &batches[cell_cooked_part(kinds[face])];
		base: int = batch.vertices;
		for native_index in ring[int(first):last]
		{
			point: physics.Vector3 = physics.convex_hull_get_point(hull, int(native_index));
			observation.masonry_vertex(batch, {point.x, point.y, point.z});
		}
		observation.masonry_polygon(batch, base);
	}

	inverse: physics.Quaternion = vectors.quaternion_conjugate(pose.orientation);
	if detail.packet == nil
	{
		piece: bridge_art.Piece = cell_detail_range(origin);
		for index in piece.first_mesh ..< piece.first_mesh+piece.mesh_count
		{
			mesh: bridge_art.Mesh = cell_detail_mesh(index);
			batch: ^observation.Masonry_Surface = &batches[COOKED_PART_COUNT+int(mesh.style)];
			base: u32 = u32(batch.vertices);
			for vertex in 0 ..< int(mesh.vertex_count)
			{
				bridge_detail_vertex_write(batch, bridge_art_vertex(mesh, vertex), pose.position, inverse);
			}
			if batch.geometry != nil
			{
				for cursor in 0 ..< int(mesh.index_count)
				{
					batch.geometry.indices[batch.indices+cursor] = base+bridge_art_index(mesh, cursor);
				}
			}
			batch.indices += int(mesh.index_count);
		}
		return .Ok;
	}
	// raised authored trim can extend past a native exterior plane. only split
	// planes on this leaf's path cut the surviving predecessor relief
	predecessor: ^scene.Geometry = &detail.packet.geometries[detail.predecessor];
	for child in predecessor.children
	{
		if child.part < DETAIL_PART_FIRST
		{
			continue;
		}
		batch: ^observation.Masonry_Surface = &batches[COOKED_PART_COUNT+int(child.part-DETAIL_PART_FIRST)];
		mesh: ^scene.Geometry = &detail.packet.geometries[child.geometry];
		for first: int = 0; first < len(mesh.indices); first += 3
		{
			triangle: [3]physics.Vector3;
			for &vertex, corner in triangle
			{
				local: scene.Vec3 = mesh.vertices[mesh.indices[first+corner]];
				vertex = physics.rigid_pose_transform({local.x, local.y, local.z}, detail.pose);
			}
			clipped, status := observation.masonry_clip_triangle(triangle, detail.planes, detail.polygon, detail.scratch);
			if status != .Ok
			{
				return status;
			}
			if len(clipped) > 0
			{
				base: int = batch.vertices;
				for vertex in clipped
				{
					bridge_detail_vertex_write(batch, observation.masonry_triangle_position(triangle, vertex),
						pose.position, inverse);
				}
				observation.masonry_polygon(batch, base);
			}
		}
	}
	return .Ok;
}

bridge_detail_vertex_write :: proc(batch: ^observation.Masonry_Surface, vertex: physics.Vector3,
	asset_center: physics.Vector3, asset_to_local: physics.Quaternion)
{
	point: physics.Vector3 = vectors.quaternion_transform(vectors.vector3_subtract(vertex, asset_center), asset_to_local);
	observation.masonry_vertex(batch, {point.x, point.y, point.z});
}
