package observation

import "core:math"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import vectors "entasis:math"
import scene "entasis_tools:physics/scene"

FRACTURE_FACE_CAPACITY :: 64;
FRACTURE_PLANE_TOLERANCE :: 0.000002;
FRACTURE_FACE_ALIGNMENT :: 0.995;

Fracture_Dressing :: struct
{
	stone, joint, bevel: int,
	joint_width, bevel_width, trim_width: f32,
}

Fracture_Body :: struct
{
	token: destruction.Fracture_Token,
	entity: u32,
}

Fracture_Material_Key :: struct
{
	source, sequence: u64,
	ordinal: i32,
	dressing: Fracture_Dressing,
}

Fracture_Material :: struct
{
	key: Fracture_Material_Key,
	geometry: u32,
	referenced: scene.Availability,
}

Fracture_Exterior :: struct
{
	source: ^physics.Convex_Hull,
	source_pose, current_pose: physics.Rigid_Pose,
	dressing: Fracture_Dressing,
}

Fracture_Exterior_Writer :: struct
{
	mesh: ^Masonry_Mesh,
	source: ^physics.Convex_Hull,
	dressing: Fracture_Dressing,
	source_to_current: physics.Rigid_Pose,
	normal: physics.Vector3,
	planes: []cooking.Convex_Clip_Plane,
	polygon, scratch: []Masonry_Clip_Vertex,
}

fracture_face_range :: proc "contextless" (hull: ^physics.Convex_Hull, face: int) -> []i32
{
	starts: []i32 = hull.face_start_indices.memory[:int(hull.face_start_indices.length)];
	end: int = int(hull.face_vertex_indices.length);
	if face+1 < len(starts)
	{
		end = int(starts[face+1]);
	}
	return hull.face_vertex_indices.memory[int(starts[face]):end];
}

fracture_exterior_face_present :: proc "contextless" (writer: ^Fracture_Exterior_Writer, hull: ^physics.Convex_Hull,
	kinds: []destruction.Session_Face_Kind, source_face: int) -> scene.Availability
{
	source_normal: physics.Vector3;
	source_normal, _ = physics.convex_hull_get_face_plane(writer.source, source_face);
	normal: physics.Vector3 = vectors.quaternion_transform(source_normal, writer.source_to_current.orientation);
	source_ring: []i32 = fracture_face_range(writer.source, source_face);
	source_anchor: physics.Vector3 = physics.convex_hull_get_point(writer.source, int(source_ring[0]));
	anchor: physics.Vector3 = physics.rigid_pose_transform(source_anchor, writer.source_to_current);
	for kind, face in kinds
	{
		if kind != .Exterior
		{
			continue;
		}
		current_normal, _ := physics.convex_hull_get_face_plane(hull, face);
		if vectors.vector3_dot(normal, current_normal) < FRACTURE_FACE_ALIGNMENT
		{
			continue;
		}
		distance: f64;
		for index in fracture_face_range(hull, face)
		{
			point: physics.Vector3 = physics.convex_hull_get_point(hull, int(index));
			x: f64 = f64(normal.x)*(f64(point.x)-f64(anchor.x));
			y: f64 = f64(normal.y)*(f64(point.y)-f64(anchor.y));
			z: f64 = f64(normal.z)*(f64(point.z)-f64(anchor.z));
			distance = max(distance, abs((x+y)+z));
		}
		if distance <= FRACTURE_PLANE_TOLERANCE
		{
			return .Available;
		}
	}
	return .Unavailable;
}

fracture_write_triangle :: proc(writer: ^Fracture_Exterior_Writer, triangle: [3]physics.Vector3, material: int) -> scene.Status
{
	local: [3]physics.Vector3;
	for point, index in triangle
	{
		local[index] = physics.rigid_pose_transform(point, writer.source_to_current);
	}
	clipped: []Masonry_Clip_Vertex;
	status: scene.Status;
	clipped, status = masonry_clip_triangle(local, writer.planes, writer.polygon, writer.scratch);
	if status != .Ok || len(clipped) == 0
	{
		return status;
	}
	a: physics.Vector3 = masonry_triangle_position(local, clipped[0]);
	b: physics.Vector3 = masonry_triangle_position(local, clipped[1]);
	for last in 2 ..< len(clipped)
	{
		c: physics.Vector3 = masonry_triangle_position(local, clipped[last]);
		cross: physics.Vector3 = vectors.vector3_cross(vectors.vector3_subtract(b, a), vectors.vector3_subtract(c, a));
		// keep every representable outward patch, including tiny surviving exterior faces
		area: f32 = vectors.vector3_dot(writer.normal, cross);
		if area > 0 && area >= FRACTURE_FACE_ALIGNMENT*vectors.vector3_length(cross)
		{
			face: [3]scene.Vec3 = {copy_vector(a), copy_vector(b), copy_vector(c)};
			masonry_face(&writer.mesh[material], face[:]);
		}
		b = c;
	}
	return .Ok;
}

fracture_write_center :: proc(writer: ^Fracture_Exterior_Writer, triangle: [3]physics.Vector3, trim: [2]f32) -> scene.Status
{
	stone: int = writer.dressing.stone;
	if trim[0] == trim[1]
	{
		return fracture_write_triangle(writer, triangle, stone);
	}
	planes: [4]cooking.Convex_Clip_Plane = {
		{normal={0, 1, 0}, offset=f64(trim[0])},
		{normal={0, -1, 0}, offset=-f64(trim[0])},
		{normal={0, 1, 0}, offset=f64(trim[1])},
		{normal={0, -1, 0}, offset=-f64(trim[1])},
	};
	regions: [3][]cooking.Convex_Clip_Plane = {planes[:1], planes[1:3], planes[3:]};
	polygon, scratch: [5]Masonry_Clip_Vertex;
	for region, index in regions
	{
		material: int = 5 if index == 1 else stone;
		patch: []Masonry_Clip_Vertex;
		status: scene.Status;
		patch, status = masonry_clip_triangle(triangle, region, polygon[:], scratch[:]);
		if status != .Ok
		{
			return status;
		}
		if len(patch) == 0
		{
			continue;
		}
		a: physics.Vector3 = masonry_triangle_position(triangle, patch[0]);
		b: physics.Vector3 = masonry_triangle_position(triangle, patch[1]);
		for last in 2 ..< len(patch)
		{
			c: physics.Vector3 = masonry_triangle_position(triangle, patch[last]);
			status = fracture_write_triangle(writer, {a, b, c}, material);
			if status != .Ok
			{
				return status;
			}
			b = c;
		}
	}
	return .Ok;
}

fracture_dress_face :: proc(writer: ^Fracture_Exterior_Writer, face: int) -> scene.Status
{
	source: ^physics.Convex_Hull = writer.source;
	ring: []i32 = fracture_face_range(source, face);
	normal, _ := physics.convex_hull_get_face_plane(source, face);
	writer.normal = vectors.quaternion_transform(normal, writer.source_to_current.orientation);
	center: physics.Vector3;
	low, high: f32 = math.F32_MAX, -math.F32_MAX;
	for index in ring
	{
		point: physics.Vector3 = physics.convex_hull_get_point(source, int(index));
		center = vectors.vector3_add(center, point);
		low, high = min(low, point.y), max(high, point.y);
	}
	center = vectors.vector3_scale(center, 1/f32(len(ring)));
	radius: f32 = math.F32_MAX;
	for index, edge in ring
	{
		a: physics.Vector3 = physics.convex_hull_get_point(source, int(index));
		b: physics.Vector3 = physics.convex_hull_get_point(source, int(ring[(edge+1)%len(ring)]));
		inward: physics.Vector3 = vectors.vector3_normalize(vectors.vector3_cross(normal, vectors.vector3_subtract(b, a)));
		radius = min(radius, vectors.vector3_dot(vectors.vector3_subtract(center, a), inward));
	}
	dressing: Fracture_Dressing = writer.dressing;
	// both inset rings stay on the authored plane and share the outer ring's center
	joint: f32 = min(0.18, dressing.joint_width/radius);
	bevel: f32 = min(0.36, joint+dressing.bevel_width/radius);
	trim: [2]f32;
	if dressing.trim_width > 0 && abs(normal.z) >= 0.8
	{
		width: f32 = min(dressing.trim_width, 0.12*(high-low));
		height: f32 = low+0.74*(high-low);
		trim = {height, height+width};
	}
	for index, edge in ring
	{
		a: physics.Vector3 = physics.convex_hull_get_point(source, int(index));
		b: physics.Vector3 = physics.convex_hull_get_point(source, int(ring[(edge+1)%len(ring)]));
		da, db: physics.Vector3 = vectors.vector3_subtract(center, a), vectors.vector3_subtract(center, b);
		aj, bj: physics.Vector3 = vectors.vector3_add(a, vectors.vector3_scale(da, joint)),
			vectors.vector3_add(b, vectors.vector3_scale(db, joint));
		ab, bb: physics.Vector3 = vectors.vector3_add(a, vectors.vector3_scale(da, bevel)),
			vectors.vector3_add(b, vectors.vector3_scale(db, bevel));
		borders: [4][3]physics.Vector3 = {{a, b, bj}, {a, bj, aj}, {aj, bj, bb}, {aj, bb, ab}};
		for triangle, boundary in borders
		{
			material: int = dressing.joint if boundary < 2 else dressing.bevel;
			status: scene.Status = fracture_write_triangle(writer, triangle, material);
			if status != .Ok
			{
				return status;
			}
		}
		status: scene.Status = fracture_write_center(writer, {center, ab, bb}, trim);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

fracture_hull_write :: proc(mesh: ^Masonry_Mesh, hull: ^physics.Convex_Hull,
	kinds: []destruction.Session_Face_Kind, source: ^physics.Convex_Hull, dressing: Fracture_Dressing,
	source_to_current: physics.Rigid_Pose) -> scene.Status
{
	planes: [FRACTURE_FACE_CAPACITY]cooking.Convex_Clip_Plane;
	polygon, scratch: [3+FRACTURE_FACE_CAPACITY]Masonry_Clip_Vertex;
	for &plane, face in planes[:len(kinds)]
	{
		normal, offset := physics.convex_hull_get_face_plane(hull, face);
		// allow Float32 pose rounding on inherited boundaries and end dressing at native caps
		margin: f64 = FRACTURE_PLANE_TOLERANCE if kinds[face] == .Exterior else 0;
		plane = {normal=normal, offset=f64(offset)+margin};
	}
	writer: Fracture_Exterior_Writer = {mesh=mesh, source=source, dressing=dressing, source_to_current=source_to_current,
		planes=planes[:len(kinds)], polygon=polygon[:3+len(kinds)], scratch=scratch[:3+len(kinds)]};
	for face in 0 ..< int(source.face_start_indices.length)
	{
		if fracture_exterior_face_present(&writer, hull, kinds, face) == .Unavailable
		{
			continue;
		}
		status: scene.Status = fracture_dress_face(&writer, face);
		if status != .Ok
		{
			return status;
		}
	}
	for kind, face in kinds
	{
		if kind == .Fracture
		{
			surface: ^Masonry_Surface = &mesh[3];
			first: int = surface.vertices;
			for index in fracture_face_range(hull, face)
			{
				masonry_vertex(surface, copy_vector(physics.convex_hull_get_point(hull, int(index))));
			}
			masonry_polygon(surface, first);
		}
	}
	return .Ok;
}

observation_fracture_hull :: proc (o: ^Observation, hull: ^physics.Convex_Hull,
	kinds: []destruction.Session_Face_Kind, exterior: Fracture_Exterior) -> (u32, scene.Status)
{
	if len(kinds) != int(hull.face_start_indices.length) || len(kinds) > FRACTURE_FACE_CAPACITY
	{
		return 0, .Invalid_Data;
	}
	// subtract in asset coordinates before either translation can absorb local detail
	difference: physics.Vector3 = vectors.vector3_subtract(exterior.source_pose.position, exterior.current_pose.position);
	inverse_current: physics.Quaternion = vectors.quaternion_conjugate(exterior.current_pose.orientation);
	source_to_current: physics.Rigid_Pose = {
		position=vectors.quaternion_transform(difference, inverse_current),
		orientation=vectors.quaternion_concatenate(exterior.source_pose.orientation, inverse_current),
	};
	measured: Masonry_Mesh;
	status: scene.Status = fracture_hull_write(&measured, hull, kinds, exterior.source, exterior.dressing, source_to_current);
	if status != .Ok
	{
		return 0, status;
	}
	count: int;
	for surface in measured
	{
		count += 1 if surface.indices > 0 else 0;
	}
	start: int = len(o.packet.geometries);
	if start+count+1 > cap(o.packet.geometries)
	{
		status = observation_reserve(o, geometries=max(start+count+1, cap(o.packet.geometries)*2));
	}
	if status != .Ok
	{
		return 0, status;
	}
	compound: scene.Geometry = {kind=.Compound};
	leaves: [len(measured)]scene.Geometry;
	pending_start: u64 = o.pending_bytes;
	defer
	{
		o.pending_bytes = pending_start;
		for &leaf in leaves
		{
			scene.geometry_destroy(&leaf);
		}
		scene.geometry_destroy(&compound);
	}
	status = observation_geometry_allocate(o, &compound, children=count);
	if status != .Ok
	{
		return 0, status;
	}
	mesh: Masonry_Mesh;
	child: int;
	bound: scene.Vec3 = {math.F32_MAX, math.F32_MAX, math.F32_MAX};
	for surface, material in measured
	{
		if surface.indices == 0
		{
			continue;
		}
		leaves[material] = {kind=.Triangles, minimum=bound, maximum=-bound};
		status = observation_geometry_allocate(o, &leaves[material], vertices=surface.vertices, indices=surface.indices);
		if status != .Ok
		{
			return 0, status;
		}
		mesh[material].geometry = &leaves[material];
		compound.children[child] = {geometry=u32(start+child), part=u32(material), pose=scene.IDENTITY};
		child += 1;
	}
	status = fracture_hull_write(&mesh, hull, kinds, exterior.source, exterior.dressing, source_to_current);
	if status != .Ok
	{
		return 0, status;
	}
	return observation_publish_identity_compound(o, &compound, leaves[:]);
}
