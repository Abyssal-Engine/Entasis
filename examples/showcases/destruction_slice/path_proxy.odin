package destruction_slice

import "core:math"
import physics "entasis:physics"
import mesh_cut "mesh_cut"

Case_Proxy_Vertex :: struct
{
	position: [3]f32,
	radius: f64,
}

Case_Proxy_Face_State :: enum u8
{
	Live,
	Removed,
}

Case_Proxy_Face :: struct
{
	vertices: [3]int,
	corners: [3]u32,
	surface: mesh_cut.Surface,
	part: mesh_cut.Part,
	state: Case_Proxy_Face_State,
}

Case_Proxy_Link_Flag :: enum u8
{
	First,
	Second,
}

Case_Proxy_Link :: bit_set[Case_Proxy_Link_Flag; u8];

Case_Proxy_Collapse :: struct
{
	keep, drop: int,
	radius: f64,
	invalid: int,
}

Case_Proxy_Workspace :: struct
{
	identities: []i32,
	vertices: []Case_Proxy_Vertex,
	faces: []Case_Proxy_Face,
	links: []Case_Proxy_Link,
}

case_proxy_shape :: proc "contextless" (points: [3][3]f32) -> physics.Triangle
{
	return physics.triangle({points[0].x, points[0].y, points[0].z},
		{points[1].x, points[1].y, points[1].z}, {points[2].x, points[2].y, points[2].z});
}

case_proxy_moments_add :: proc "contextless" (points: [3][3]f32, origin: [3]f64,
	volume: ^f64, first: ^[3]f64)
{
	// match the clockwise cooking order and native closed-mass reduction exactly
	a: [3]f64 = {f64(points[0].x), f64(points[0].y), f64(points[0].z)};
	b: [3]f64 = {f64(points[2].x), f64(points[2].y), f64(points[2].z)};
	c: [3]f64 = {f64(points[1].x), f64(points[1].y), f64(points[1].z)};
	a, b, c = a - origin, b - origin, c - origin;
	tetrahedron_volume: f64 = ((b[1]*a[2] - b[2]*a[1])*c[0] +
		(b[2]*a[0] - b[0]*a[2])*c[1] + (b[0]*a[1] - b[1]*a[0])*c[2]) / 6;
	volume^ += tetrahedron_volume;
	first^ += (a + b + c) * tetrahedron_volume;
}

case_proxy_center :: proc "contextless" (volume: f64, first, origin: [3]f64) -> (physics.Vector3, physics.Status)
{
	if abs(volume) <= physics.MESH_CLOSED_MINIMUM_VOLUME
	{
		return {}, .Not_Found;
	}
	center64: [3]f64 = origin + first / (volume * 4);
	center: physics.Vector3 = {f32(center64[0]), f32(center64[1]), f32(center64[2])};
	if !(abs(f32(volume)) <= math.F32_MAX && abs(center.x) <= math.F32_MAX &&
			abs(center.y) <= math.F32_MAX && abs(center.z) <= math.F32_MAX)
	{
		return {}, .Invalid_Description;
	}
	return center, .Ok;
}

case_proxy_shape_status :: proc "contextless" (points: [3][3]f32, center: physics.Vector3) -> physics.Status
{
	triangle: physics.Triangle = case_proxy_shape(points);
	status: physics.Status = physics.shape_validate(triangle);
	if status != .Ok
	{
		return status;
	}
	triangle.b, triangle.c = triangle.c, triangle.b;
	triangle.a = {triangle.a.x-center.x, triangle.a.y-center.y, triangle.a.z-center.z};
	triangle.b = {triangle.b.x-center.x, triangle.b.y-center.y, triangle.b.z-center.z};
	triangle.c = {triangle.c.x-center.x, triangle.c.y-center.y, triangle.c.z-center.z};
	status = physics.shape_validate(triangle);
	if status != .Ok
	{
		return status;
	}
	// collision_mesh_child subtracts this centroid after the whole-mesh COM shift
	pivot: physics.Vector3 = {
		(triangle.a.x+(triangle.b.x+triangle.c.x))*(1.0/3.0),
		(triangle.a.y+(triangle.b.y+triangle.c.y))*(1.0/3.0),
		(triangle.a.z+(triangle.b.z+triangle.c.z))*(1.0/3.0),
	};
	triangle.a = {triangle.a.x-pivot.x, triangle.a.y-pivot.y, triangle.a.z-pivot.z};
	triangle.b = {triangle.b.x-pivot.x, triangle.b.y-pivot.y, triangle.b.z-pivot.z};
	triangle.c = {triangle.c.x-pivot.x, triangle.c.y-pivot.y, triangle.c.z-pivot.z};
	return physics.shape_validate(triangle);
}

case_proxy_points :: proc "contextless" (face: ^Case_Proxy_Face, vertices: []Case_Proxy_Vertex, drop: int = -1, keep: int = -1) -> [3][3]f32
{
	points: [3][3]f32;
	for id, corner in face.vertices
	{
		points[corner] = vertices[keep if id == drop else id].position;
	}
	return points;
}

case_proxy_normal :: proc "contextless" (points: [3][3]f32) -> [3]f64
{
	a, b: [3]f64 = {f64(points[1].x)-f64(points[0].x), f64(points[1].y)-f64(points[0].y), f64(points[1].z)-f64(points[0].z)},
		{f64(points[2].x)-f64(points[0].x), f64(points[2].y)-f64(points[0].y), f64(points[2].z)-f64(points[0].z)};
	return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}

case_proxy_distance_squared :: proc "contextless" (a, b: [3]f32) -> f64
{
	x, y, z: f64 = f64(a.x)-f64(b.x), f64(a.y)-f64(b.y), f64(a.z)-f64(b.z);
	return x*x+y*y+z*z;
}

case_proxy_signed_six_volume :: proc "contextless" (points: [3][3]f32, origin: physics.Vector3) -> f64
{
	positions: [3][3]f64;
	for point, corner in points
	{
		positions[corner] = {f64(point.x)-f64(origin.x), f64(point.y)-f64(origin.y), f64(point.z)-f64(origin.z)};
	}
	a, b, c: [3]f64 = positions[0], positions[1], positions[2];
	return a.x*(b.y*c.z-b.z*c.y)+a.y*(b.z*c.x-b.x*c.z)+a.z*(b.x*c.y-b.y*c.x);
}

// the vertex link must contain exactly the two opposite edge-face corners
case_proxy_link :: proc(faces: []Case_Proxy_Face, first, second: int, links: []Case_Proxy_Link) -> physics.Status
{
	for &link in links
	{
		link = {};
	}
	opposite: [2]int;
	incident, winding: int;
	for face in faces
	{
		if face.state != .Live
		{
			continue;
		}
		presence: Case_Proxy_Link;
		for id in face.vertices
		{
			if id == first
			{
				presence += {.First};
			}
			if id == second
			{
				presence += {.Second};
			}
		}
		if .First in presence
		{
			for id in face.vertices
			{
				if id != first
				{
					links[id] += {.First};
				}
			}
		}
		if .Second in presence
		{
			for id in face.vertices
			{
				if id != second
				{
					links[id] += {.Second};
				}
			}
		}
		if presence == {.First, .Second}
		{
			if incident == 2
			{
				return .Not_Found;
			}
			for id, corner in face.vertices
			{
				if id != first && id != second
				{
					opposite[incident] = id;
				}
				if id == first
				{
					winding += 1 if face.vertices[(corner+1)%3] == second else -1;
				}
			}
			incident += 1;
		}
	}
	if incident != 2 || winding != 0 || opposite[0] == opposite[1]
	{
		return .Not_Found;
	}
	for link, id in links
	{
		if link == {.First, .Second} && id != opposite[0] && id != opposite[1]
		{
			return .Not_Found;
		}
	}
	// a tetrahedral link would create two coincident surviving faces
	joined: Case_Proxy_Link;
	for face in faces
	{
		if face.state != .Live
		{
			continue;
		}
		found: int;
		presence: Case_Proxy_Link;
		for id in face.vertices
		{
			if id == opposite[0] || id == opposite[1]
			{
				found += 1;
			}
			if id == first
			{
				presence += {.First};
			}
			if id == second
			{
				presence += {.Second};
			}
		}
		if found == 2
		{
			joined += presence;
		}
	}
	return .Not_Found if joined == {.First, .Second} else .Ok;
}

case_proxy_candidate :: proc(vertices: []Case_Proxy_Vertex, faces: []Case_Proxy_Face,
	keep, drop: int, limit: f64, volume_origin: physics.Vector3,
	minimum_volume, maximum_volume: f64) -> (Case_Proxy_Collapse, physics.Status)
{
	distance: f64 = math.sqrt(case_proxy_distance_squared(vertices[keep].position, vertices[drop].position));
	radius: f64 = max(vertices[keep].radius, vertices[drop].radius+distance);
	if radius > limit
	{
		return {}, .Not_Found;
	}
	candidate: Case_Proxy_Collapse = {keep=keep, drop=drop, radius=radius};
	six_volume: f64;
	center_volume: f64;
	first, origin: [3]f64;
	anchored: int;
	for &face in faces
	{
		if face.state != .Live
		{
			continue;
		}
		presence: Case_Proxy_Link;
		for id in face.vertices
		{
			if id == keep
			{
				presence += {.First};
			}
			if id == drop
			{
				presence += {.Second};
			}
		}
		if presence == {.First, .Second}
		{
			continue;
		}
		points: [3][3]f32 = case_proxy_points(&face, vertices, drop, keep);
		six_volume += case_proxy_signed_six_volume(points, volume_origin);
		if anchored == 0
		{
			origin = {f64(points[0].x), f64(points[0].y), f64(points[0].z)};
			anchored = 1;
		}
		case_proxy_moments_add(points, origin, &center_volume, &first);
		if .Second in presence
		{
			before: [3]f64 = case_proxy_normal(case_proxy_points(&face, vertices));
			after: [3]f64 = case_proxy_normal(points);
			if before.x*after.x+before.y*after.y+before.z*after.z <= 0
			{
				return {}, .Not_Found;
			}
		}
	}
	volume: f64 = six_volume/6;
	if !(volume > 0 && volume >= minimum_volume && volume <= maximum_volume)
	{
		return {}, .Not_Found;
	}
	center: physics.Vector3;
	status: physics.Status;
	center, status = case_proxy_center(center_volume, first, origin);
	if status != .Ok
	{
		return {}, status;
	}
	for &face in faces
	{
		if face.state != .Live
		{
			continue;
		}
		ids: [3]int = face.vertices;
		for &id in ids
		{
			if id == drop
			{
				id = keep;
			}
		}
		if ids[0] == ids[1] || ids[1] == ids[2] || ids[2] == ids[0]
		{
			continue;
		}
		if case_proxy_shape_status(case_proxy_points(&face, vertices, drop, keep), center) != .Ok
		{
			candidate.invalid += 1;
		}
	}
	return candidate, .Ok;
}

// a coplanar diagonal change preserves all positions and removes no faces
case_proxy_flip :: proc(source: ^mesh_cut.Mesh, vertices: []Case_Proxy_Vertex, faces: []Case_Proxy_Face,
	index: int, positional_error: f64, current_center, volume_origin: physics.Vector3,
	minimum_volume, maximum_volume: f64) -> physics.Status
{
	first: Case_Proxy_Face = faces[index];
	for edge: int = 0; edge < 3; edge += 1
	{
		a, b, c: int = first.vertices[edge], first.vertices[(edge+1)%3], first.vertices[(edge+2)%3];
		neighbor, d, incident: int = -1, -1, 0;
		for face, other in faces
		{
			if other == index || face.state != .Live
			{
				continue;
			}
			presence: Case_Proxy_Link;
			for id in face.vertices
			{
				if id == a
				{
					presence += {.First};
				}
				if id == b
				{
					presence += {.Second};
				}
			}
			if presence != {.First, .Second}
			{
				continue;
			}
			incident += 1;
			for id, corner in face.vertices
			{
				if id == b && face.vertices[(corner+1)%3] == a
				{
					neighbor, d = other, face.vertices[(corner+2)%3];
				}
			}
		}
		if incident != 1 || neighbor < 0 || d == a || d == b || d == c ||
			faces[neighbor].surface != first.surface || faces[neighbor].part != first.part
		{
			continue;
		}
		second: Case_Proxy_Face = faces[neighbor];
		alternate: int;
		for face, other in faces
		{
			if other == index || other == neighbor || face.state != .Live
			{
				continue;
			}
			found: int;
			for id in face.vertices
			{
				if id == c || id == d
				{
					found += 1;
				}
			}
			if found == 2
			{
				alternate += 1;
			}
		}
		if alternate != 0
		{
			continue;
		}
		semantic: [3]f32 = source.vertices[first.corners[0]].normal;
		normal: [3]f64 = {f64(semantic.x), f64(semantic.y), f64(semantic.z)};
		normal_squared: f64 = normal.x*normal.x+normal.y*normal.y+normal.z*normal.z;
		if normal_squared == 0
		{
			continue;
		}
		mismatch: int;
		for face in ([2]Case_Proxy_Face{first, second})
		{
			for corner in face.corners
			{
				value: [3]f32 = source.vertices[corner].normal;
				other: [3]f64 = {f64(value.x), f64(value.y), f64(value.z)};
				cross: [3]f64 = {normal.y*other.z-normal.z*other.y, normal.z*other.x-normal.x*other.z,
					normal.x*other.y-normal.y*other.x};
				other_squared: f64 = other.x*other.x+other.y*other.y+other.z*other.z;
				angular_error: f64 = 8*f64(math.F32_EPSILON);
				if normal.x*other.x+normal.y*other.y+normal.z*other.z <= 0 ||
					cross.x*cross.x+cross.y*cross.y+cross.z*cross.z > angular_error*angular_error*normal_squared*other_squared
				{
					mismatch += 1;
				}
			}
		}
		anchor: [3]f32 = vertices[a].position;
		for id in ([3]int{b, c, d})
		{
			point: [3]f32 = vertices[id].position;
			distance: f64 = normal.x*(f64(point.x)-f64(anchor.x))+normal.y*(f64(point.y)-f64(anchor.y))+
				normal.z*(f64(point.z)-f64(anchor.z));
			if abs(distance) > positional_error*math.sqrt(normal_squared)
			{
				mismatch += 1;
			}
		}
		if mismatch != 0
		{
			continue;
		}
		updated: [2]Case_Proxy_Face = {first, second};
		updated[0].vertices, updated[1].vertices = {c, d, b}, {d, c, a};
		before: [2][3]f64 = {case_proxy_normal(case_proxy_points(&first, vertices)),
			case_proxy_normal(case_proxy_points(&second, vertices))};
		for &face, side in updated
		{
			points: [3][3]f32 = case_proxy_points(&face, vertices);
			after: [3]f64 = case_proxy_normal(points);
			if physics.shape_validate(case_proxy_shape(points)) != .Ok
			{
				mismatch += 1;
			}
			for previous in before
			{
				if previous.x*after.x+previous.y*after.y+previous.z*after.z <= 0
				{
					mismatch += 1;
				}
			}
			for id, corner in face.vertices
			{
				selected: int = -1;
				for pass: int = 0; pass < 2; pass += 1
				{
					old: Case_Proxy_Face = first if (side+pass)%2 == 0 else second;
					for old_id, slot in old.vertices
					{
						if old_id == id
						{
							face.corners[corner] = old.corners[slot];
							selected = slot;
							break;
						}
					}
					if selected >= 0
					{
						break;
					}
				}
			}
		}
		if mismatch == 0
		{
			six_volume: f64;
			center_volume: f64;
			first_moment, origin: [3]f64;
			anchored: int;
			for original_face, face_index in faces
			{
				face: Case_Proxy_Face = original_face;
				if face.state != .Live
				{
					continue;
				}
				if face_index == index
				{
					face = updated[0];
				}
				else if face_index == neighbor
				{
					face = updated[1];
				}
				points: [3][3]f32 = case_proxy_points(&face, vertices);
				six_volume += case_proxy_signed_six_volume(points, volume_origin);
				if anchored == 0
				{
					origin = {f64(points[0].x), f64(points[0].y), f64(points[0].z)};
					anchored = 1;
				}
				case_proxy_moments_add(points, origin, &center_volume, &first_moment);
			}
			volume: f64 = six_volume/6;
			if !(volume > 0 && volume >= minimum_volume && volume <= maximum_volume)
			{
				continue;
			}
			center: physics.Vector3;
			status: physics.Status;
			center, status = case_proxy_center(center_volume, first_moment, origin);
			if status != .Ok
			{
				continue;
			}
			for original_face, face_index in faces
			{
				face: Case_Proxy_Face = original_face;
				if face.state != .Live
				{
					continue;
				}
				if face_index == index
				{
					face = updated[0];
				}
				else if face_index == neighbor
				{
					face = updated[1];
				}
				points: [3][3]f32 = case_proxy_points(&face, vertices);
				if case_proxy_shape_status(points, center) != .Ok &&
					(face_index == index || face_index == neighbor ||
					case_proxy_shape_status(points, current_center) == .Ok)
				{
					mismatch += 1;
					break;
				}
			}
			if mismatch != 0
			{
				continue;
			}
			faces[index], faces[neighbor] = updated[0], updated[1];
			return .Ok;
		}
	}
	return .Not_Found;
}

// only a successful manifold edge collapse removes its two incident faces
case_proxy_collapse :: proc(vertices: []Case_Proxy_Vertex, faces: []Case_Proxy_Face, collapse: Case_Proxy_Collapse)
{
	vertices[collapse.keep].radius = collapse.radius;
	for &face in faces
	{
		if face.state != .Live
		{
			continue;
		}
		changed: int;
		for &id in face.vertices
		{
			if id == collapse.drop
			{
				id = collapse.keep;
				changed += 1;
			}
		}
		if changed != 0 && (face.vertices[0] == face.vertices[1] || face.vertices[1] == face.vertices[2] || face.vertices[2] == face.vertices[0])
		{
			face.state = .Removed;
		}
	}
}

// physical proxies may lose sub-resolution features. render meshes never enter
// this owner, and the input is published only after every surviving face cooks
case_proxy_prepare :: proc(mesh: ^mesh_cut.Mesh, volume_origin: physics.Vector3,
	minimum_volume, maximum_volume: f64, workspace: Case_Proxy_Workspace,
	output: ^mesh_cut.Output_Budget = nil, admission: ^Case_Admission = nil) -> physics.Status
{
	invalid: int;
	center_volume: f64;
	first, origin: [3]f64;
	anchored: int;
	for indices in ([2][]u32{mesh.exterior, mesh.interior})
	{
		for index: int = 0; index < len(indices); index += 3
		{
			points: [3][3]f32;
			for corner: int = 0; corner < 3; corner += 1
			{
				points[corner] = mesh.vertices[indices[index+corner]].position;
			}
			if anchored == 0
			{
				origin = {f64(points[0].x), f64(points[0].y), f64(points[0].z)};
				anchored = 1;
			}
			case_proxy_moments_add(points, origin, &center_volume, &first);
		}
	}
	center: physics.Vector3;
	center_status: physics.Status;
	center, center_status = case_proxy_center(center_volume, first, origin);
	if center_status != .Ok
	{
		return center_status;
	}
	for indices in ([2][]u32{mesh.exterior, mesh.interior})
	{
		for index: int = 0; index < len(indices); index += 3
		{
			points: [3][3]f32;
			for corner: int = 0; corner < 3; corner += 1
			{
				points[corner] = mesh.vertices[indices[index+corner]].position;
			}
			if case_proxy_shape_status(points, center) != .Ok
			{
				invalid += 1;
			}
		}
	}
	if invalid == 0
	{
		return .Ok;
	}
	vertex_capacity: int = len(mesh.vertices);
	face_count: int = (len(mesh.exterior)+len(mesh.interior))/3;
	if vertex_capacity > int(max(i32)) || vertex_capacity > max(int)/2 ||
		len(workspace.vertices) < vertex_capacity || len(workspace.links) < vertex_capacity ||
		len(workspace.faces) < face_count || len(workspace.identities) < 2*vertex_capacity ||
		(len(workspace.identities)&(len(workspace.identities)-1)) != 0
	{
		return .Capacity_Missing;
	}
	identity_count: int = len(workspace.identities);
	for identity_count/2 >= 2*vertex_capacity
	{
		identity_count /= 2;
	}
	identities: []i32 = workspace.identities[:identity_count];
	for index: int = 0; index < len(identities); index += 1
	{
		identities[index] = 0;
	}
	vertices: []Case_Proxy_Vertex = workspace.vertices[:vertex_capacity];
	faces: []Case_Proxy_Face = workspace.faces[:face_count];
	vertex_count: int;
	mask: uint = uint(len(identities)-1);
	face_index: int;
	for indices, surface in ([2][]u32{mesh.exterior, mesh.interior})
	{
		for index: int = 0; index < len(indices); index += 3
		{
			face: ^Case_Proxy_Face = &faces[face_index];
			face^ = {surface=mesh_cut.Surface(surface),
				part=mesh.parts[indices[index]] if len(mesh.parts) != 0 else .Primary};
			for corner: int = 0; corner < 3; corner += 1
			{
				source: u32 = indices[index+corner];
				position: [3]f32 = mesh.vertices[source].position;
				slot: uint = mesh_cut.path_seam_hash(position)&mask;
				entry: i32 = identities[slot];
				for entry != 0 && vertices[int(entry)-1].position != position
				{
					slot = (slot+1)&mask;
					entry = identities[slot];
				}
				if entry == 0
				{
					vertices[vertex_count] = {position=position};
					entry = i32(vertex_count+1);
					identities[slot] = entry;
					vertex_count += 1;
				}
				face.vertices[corner] = int(entry)-1;
				face.corners[corner] = source;
			}
			face_index += 1;
		}
	}
	vertices = vertices[:vertex_count];
	links: []Case_Proxy_Link = workspace.links[:vertex_count];
	// triangle_validate rejects squared cross lengths <= 1e-14. its fourth root,
	// about 0.000316 scene units, bounds the entire collapse cluster's displacement
	feature: f64 = math.sqrt(math.sqrt(1e-14));
	lower: [3]f64 = {math.F64_MAX, math.F64_MAX, math.F64_MAX};
	upper: [3]f64 = {-math.F64_MAX, -math.F64_MAX, -math.F64_MAX};
	for vertex in vertices
	{
		for axis: int = 0; axis < 3; axis += 1
		{
			lower[axis], upper[axis] = min(lower[axis], f64(vertex.position[axis])), max(upper[axis], f64(vertex.position[axis]));
		}
	}
	positional_error: f64 = max(upper.x-lower.x, upper.y-lower.y, upper.z-lower.z)*8*f64(math.F32_EPSILON);
	completed: int;
	collapse_count, flips: int;
	for collapse_count <= len(faces)/2
	{
		invalid, completed = 0, 0;
		center_volume, first, origin, anchored = 0, {}, {}, 0;
		for &face in faces
		{
			if face.state != .Live
			{
				continue;
			}
			points: [3][3]f32 = case_proxy_points(&face, vertices[:]);
			if anchored == 0
			{
				origin = {f64(points[0].x), f64(points[0].y), f64(points[0].z)};
				anchored = 1;
			}
			case_proxy_moments_add(points, origin, &center_volume, &first);
		}
		center, center_status = case_proxy_center(center_volume, first, origin);
		if center_status != .Ok
		{
			return center_status;
		}
		for &face, candidate_index in faces
		{
			if face.state != .Live || case_proxy_shape_status(case_proxy_points(&face, vertices[:]), center) == .Ok
			{
				continue;
			}
			invalid += 1;
			if case_proxy_flip(mesh, vertices[:], faces, candidate_index, positional_error,
				center, volume_origin, minimum_volume, maximum_volume) == .Ok
			{
				completed = 1;
				break;
			}
			order: [3]int = {0, 1, 2};
			distances: [3]f64;
			for corner: int = 0; corner < 3; corner += 1
			{
				a, b: int = face.vertices[corner], face.vertices[(corner+1)%3];
				distances[corner] = case_proxy_distance_squared(vertices[a].position, vertices[b].position);
			}
			for corner: int = 1; corner < 3; corner += 1
			{
				position: int = corner;
				for position > 0 && distances[order[position]] < distances[order[position-1]]
				{
					order[position], order[position-1] = order[position-1], order[position];
					position -= 1;
				}
			}
			for edge in order
			{
				if distances[edge] > feature*feature
				{
					break;
				}
				a, b: int = face.vertices[edge], face.vertices[(edge+1)%3];
				if a == b || case_proxy_link(faces, a, b, links) != .Ok
				{
					continue;
				}
				first, second: Case_Proxy_Collapse;
				first_status, second_status: physics.Status;
				first, first_status = case_proxy_candidate(vertices[:], faces, a, b, feature,
					volume_origin, minimum_volume, maximum_volume);
				second, second_status = case_proxy_candidate(vertices[:], faces, b, a, feature,
					volume_origin, minimum_volume, maximum_volume);
				if first_status != .Ok && second_status != .Ok
				{
					continue;
				}
				selected: Case_Proxy_Collapse = first;
				if first_status != .Ok || (second_status == .Ok && (second.invalid < first.invalid ||
					(second.invalid == first.invalid && second.radius < first.radius)))
				{
					selected = second;
				}
				case_proxy_collapse(vertices[:], faces, selected);
				completed = 2;
				break;
			}
			if completed != 0
			{
				break;
			}
		}
		if completed == 1
		{
			// each flip fixes its two faces without invalidating conditioned neighbors
			flips += 1;
			if flips > len(faces)
			{
				return .Not_Found;
			}
			continue;
		}
		if completed == 2
		{
			collapse_count += 1;
			flips = 0;
			continue;
		}
		if invalid != 0
		{
			return .Not_Found;
		}
		builder: mesh_cut.Builder;
		defer mesh_cut.builder_destroy(&builder);
		for &face in faces
		{
			if face.state != .Live
			{
				continue;
			}
			triangle: [3]mesh_cut.Vertex;
			for id, corner in face.vertices
			{
				triangle[corner] = mesh.vertices[face.corners[corner]];
				triangle[corner].position = vertices[id].position;
			}
			status: mesh_cut.Status = mesh_cut.builder_triangle(&builder, triangle, face.surface, face.part, budget=output);
			if status == .Out_Of_Memory
			{
				return case_allocation_status(.Out_Of_Memory, admission);
			}
			if status != .Ok
			{
				return .Not_Found;
			}
		}
		if len(builder.exterior)+len(builder.interior) == 0
		{
			return .Not_Found;
		}
		staged: mesh_cut.Mesh;
		status: mesh_cut.Status;
		staged, status = mesh_cut.builder_publish(&builder, output);
		if status != .Ok
		{
			if output != nil
			{
				return case_path_mesh_status(status, admission, output^);
			}
			return case_path_mesh_status(status);
		}
		mesh_cut.destroy(mesh);
		mesh^ = staged;
		return .Ok;
	}
	return .Not_Found;
}
