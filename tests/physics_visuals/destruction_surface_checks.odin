package physics_visuals

import "core:testing"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import moving_front "entasis_examples:showcases/destruction_moving_front"
import blast_cover "entasis_examples:showcases/destruction_blast_cover"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

visual_expect_runtime_caps :: proc(t: ^testing.T, session: ^destruction.Session,
	tokens: []destruction.Fracture_Token)
{
	caps: int;
	for token in tokens
	{
		view, status := destruction.session_component_view(session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		for member in view.geometry.members
		{
			faces, face_status := destruction.session_chunk_faces(session, token, member);
			testing.expect_value(t, face_status, destruction.Session_Status.Ok);
			for face in faces
			{
				caps += 1 if face == .Fracture else 0;
			}
			chunk: destruction.Chunk = view.geometry.asset.chunks[int(member)];
			hull: ^physics.Convex_Hull = &view.geometry.asset.shape_slots[int(chunk.shape_slot)].hull;
			testing.expect_value(t, len(faces), int(hull.face_start_indices.length));
			visual_expect_closed_surfaces(t, hull, faces);
		}
	}
	testing.expect(t, caps > 0);
}

visual_expect_closed_surfaces :: proc(t: ^testing.T, hull: ^physics.Convex_Hull, faces: []destruction.Session_Face_Kind)
{
	ancestry: scene.Availability;
	for kind in faces
	{
		if kind == .Fracture
		{
			ancestry = .Available;
			break;
		}
	}
	if ancestry == .Unavailable
	{
		return;
	}
	for i in 0..<len(faces)
	{
		ring: []i32 = observation.fracture_face_range(hull, i);
		testing.expect(t, len(ring) >= 3);
		normal, _ := physics.convex_hull_get_face_plane(hull, i);
		point: physics.Vector3 = physics.convex_hull_get_point(hull, int(ring[0]));
		testing.expect(t, math.vector3_dot(normal, point) > 0);
		for start, edge in ring
		{
			end: i32 = ring[(edge+1)%len(ring)];
			matches: int;
			for other in 0..<len(faces)
			{
				if other == i
				{
					continue;
				}
				adjacent: []i32 = observation.fracture_face_range(hull, other);
				for reverse, j in adjacent
				{
					if reverse == end && adjacent[(j+1)%len(adjacent)] == start
					{
						matches += 1;
					}
				}
			}
			testing.expect_value(t, matches, 1);
		}
	}
}

visual_compare_showcase_hulls :: proc(t: ^testing.T, s: ^scenarios.Session, moment: Visual_Fracture_Moment, intact_materials: []observation.Fracture_Material)
{
	new_vertices, deepest: int;
	#partial switch owner in s.owner
	{
	case ^blast_cover.Case:
		for token, i in owner.tokens[:owner.token_count]
		{
			source: int = owner.token_sources[i];
			vertices, depth := visual_compare_fracture_body(t, s, &owner.session, token, owner.body_handles[i],
				&owner.assemblies[min(source, 1)].asset, intact_materials);
			new_vertices, deepest = new_vertices+vertices, max(deepest, depth);
		}
	case ^moving_front.Case:
		for token, i in owner.tokens[:owner.token_count]
		{
			vertices, depth := visual_compare_fracture_body(t, s, &owner.session, token, owner.body_handles[i],
				&owner.assembly.asset, intact_materials);
			new_vertices, deepest = new_vertices+vertices, max(deepest, depth);
		}
	case ^precision_breach.Case:
		for token, i in owner.tokens[:owner.token_count]
		{
			vertices, depth := visual_compare_fracture_body(t, s, &owner.session, token, owner.body_handles[i],
				&owner.assembly.asset, intact_materials);
			new_vertices, deepest = new_vertices+vertices, max(deepest, depth);
		}
	}
	if moment == .Initial
	{
		testing.expect_value(t, new_vertices, 0);
	}
	else
	{
		testing.expect(t, new_vertices > 0);
	}
	if moment == .Recut
	{
		testing.expect(t, deepest >= 2, "Breach replay must include an actual recut descendant");
	}
}

visual_compare_fracture_body :: proc(t: ^testing.T, s: ^scenarios.Session, native: ^destruction.Session,
	token: destruction.Fracture_Token, handle: physics.Body_Handle, source: ^destruction.Asset,
	intact_materials: []observation.Fracture_Material) -> (int, int)
{
	view, view_status := destruction.session_component_view(native, token);
	if !testing.expect_value(t, view_status, destruction.Session_Status.Ok)
	{
		return 0, 0;
	}
	packet: ^scene.Scene_Packet = &s.observation.packet;
	entity_id: u32 = scene.NO_ENTITY;
	for id in packet.frame.ids
	{
		entity: scene.Entity = packet.entities[id];
		if entity.kind == .Body && entity.source_handle == handle.value
		{
			entity_id = id;
			break;
		}
	}
	if !testing.expect(t, entity_id != scene.NO_ENTITY)
	{
		return 0, 0;
	}
	component: ^scene.Geometry = &packet.geometries[packet.entities[entity_id].geometry];
	if !testing.expect_value(t, component.kind, scene.Geometry_Kind.Compound) ||
		!testing.expect_value(t, len(component.children), len(view.geometry.members))
	{
		return 0, 0;
	}
	new_vertices: int;
	for member, i in view.geometry.members
	{
		chunk: destruction.Chunk = view.geometry.asset.chunks[member];
		hull: ^physics.Convex_Hull = &view.geometry.asset.shape_slots[chunk.shape_slot].hull;
		part: scene.Geometry_Child = component.children[i];
		testing.expect_value(t, part.part, u32(i));
		pose: scene.Pose = observation.copy_pose(chunk.local_pose);
		pose.position -= observation.copy_vector(view.geometry.local_center);
		testing.expect_value(t, part.pose, pose);
		faces, status := destruction.session_chunk_faces(native, token, member);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		skin: ^scene.Geometry = &packet.geometries[part.geometry];
		original: destruction.Chunk = source.chunks[view.geometry.authored_chunk_ids[member]];
		old_hull: ^physics.Convex_Hull = &source.shape_slots[original.shape_slot].hull;
		original_id: u32 = scene.NO_ENTITY;
		for binding in intact_materials
		{
			if binding.key.source == view.geometry.application && binding.key.sequence == 0 &&
				binding.key.ordinal == original.shape_slot
			{
				original_id = binding.geometry;
				break;
			}
		}
		if !testing.expect(t, original_id != scene.NO_ENTITY)
		{
			continue;
		}
		original_skin: ^scene.Geometry = &packet.geometries[original_id];
		visual_compare_fracture_exteriors(t, skin, original_skin, packet.geometries[:], hull, faces,
			chunk.local_pose, original.local_pose, .Available if hull == old_hull else .Unavailable);
		caps: ^scene.Geometry;
		for material in skin.children
		{
			leaf: ^scene.Geometry = &packet.geometries[material.geometry];
			visual_compare_fracture_leaf(t, leaf, material.part, hull, faces);
			testing.expect_value(t, material.pose, scene.IDENTITY);
			if material.part == 3
			{
				testing.expect(t, caps == nil);
				caps = leaf;
			}
		}
		visual_compare_fracture_caps(t, caps, hull, faces);
		if hull != old_hull
		{
			new_vertices += visual_compare_source_hull(hull, old_hull, chunk.local_pose, original.local_pose);
		}
	}
	return new_vertices, int(view.geometry.depth);
}

VISUAL_EXTERIOR_TOLERANCE :: f32(0.00004);

Visual_Exterior_Triangle :: [3]physics.Vector3;

visual_exterior_triangle :: proc(leaf: ^scene.Geometry, index: int) -> Visual_Exterior_Triangle
{
	triangle: Visual_Exterior_Triangle;
	for &point, vertex in triangle
	{
		value: scene.Vec3 = leaf.vertices[leaf.indices[index+vertex]];
		point = {value.x, value.y, value.z};
	}
	return triangle;
}

visual_exterior_triangle_normal :: proc(triangle: Visual_Exterior_Triangle) -> physics.Vector3
{
	return math.vector3_cross(math.vector3_subtract(triangle[1], triangle[0]), math.vector3_subtract(triangle[2], triangle[0]));
}

visual_exterior_face :: proc(triangle: Visual_Exterior_Triangle, hull: ^physics.Convex_Hull,
	faces: []destruction.Session_Face_Kind) -> int
{
	area_normal: physics.Vector3 = visual_exterior_triangle_normal(triangle);
	area_twice: f32 = math.vector3_length(area_normal);
	for kind, face in faces
	{
		if kind != .Exterior
		{
			continue;
		}
		normal, offset := physics.convex_hull_get_face_plane(hull, face);
		farthest: f32;
		for point in triangle
		{
			farthest = max(farthest, abs(math.vector3_dot(normal, point)-offset));
		}
		if area_twice > 0 && farthest <= VISUAL_EXTERIOR_TOLERANCE &&
			math.vector3_dot(normal, area_normal) >= 0.995*area_twice
		{
			return face;
		}
	}
	return -1;
}

visual_exterior_overlaps :: proc(a, b: Visual_Exterior_Triangle, face_normal: physics.Vector3) -> scene.Availability
{
	// coplanar triangles have disjoint interiors when either has an edge that
	// leaves the other's entire triangle outside or on the same boundary
	pair: [2]Visual_Exterior_Triangle = {a, b};
	for triangle, i in pair
	{
		for start, edge_index in triangle
		{
			edge: physics.Vector3 = math.vector3_subtract(triangle[(edge_index+1)%3], start);
			inward: physics.Vector3 = math.vector3_cross(face_normal, edge);
			other: Visual_Exterior_Triangle = pair[1-i];
			deepest: f32 = math.vector3_dot(inward, math.vector3_subtract(other[0], start));
			for point in other[1:]
			{
				deepest = max(deepest, math.vector3_dot(inward, math.vector3_subtract(point, start)));
			}
			if deepest <= VISUAL_EXTERIOR_TOLERANCE*math.vector3_length(edge)
			{
				return .Unavailable;
			}
		}
	}
	return .Available;
}

visual_original_exterior_triangle :: proc(triangle: Visual_Exterior_Triangle, original: ^scene.Geometry,
	geometries: []scene.Geometry, material: u32) -> scene.Availability
{
	for style in original.children
	{
		if style.part != material
		{
			continue;
		}
		leaf: ^scene.Geometry = &geometries[style.geometry];
		for index := 0; index+2 < len(leaf.indices); index += 3
		{
			authored: Visual_Exterior_Triangle = visual_exterior_triangle(leaf, index);
			normal: physics.Vector3 = math.vector3_normalize(visual_exterior_triangle_normal(authored));
			outside: f32;
			for point in triangle
			{
				outside = max(outside, abs(math.vector3_dot(normal, math.vector3_subtract(point, authored[0]))));
				for start, edge_index in authored
				{
					edge: physics.Vector3 = math.vector3_subtract(authored[(edge_index+1)%3], start);
					inward: physics.Vector3 = math.vector3_normalize(math.vector3_cross(normal, edge));
					outside = max(outside, -math.vector3_dot(inward, math.vector3_subtract(point, start)));
				}
			}
			if outside <= VISUAL_EXTERIOR_TOLERANCE
			{
				return .Available;
			}
		}
	}
	return .Unavailable;
}

visual_compare_fracture_exteriors :: proc(t: ^testing.T, skin, original: ^scene.Geometry,
	geometries: []scene.Geometry, hull: ^physics.Convex_Hull, faces: []destruction.Session_Face_Kind,
	pose, original_pose: physics.Rigid_Pose, unchanged: scene.Availability)
{
	triangles: [][dynamic]Visual_Exterior_Triangle = make([][dynamic]Visual_Exterior_Triangle, len(faces));
	styles: []u32 = make([]u32, len(faces));
	defer
	{
		for &face in triangles
		{
			delete(face);
		}
		delete(triangles);
		delete(styles);
	}
	for material in skin.children
	{
		if material.part == 3
		{
			continue;
		}
		leaf: ^scene.Geometry = &geometries[material.geometry];
		for index := 0; index+2 < len(leaf.indices); index += 3
		{
			triangle: Visual_Exterior_Triangle = visual_exterior_triangle(leaf, index);
			face: int = visual_exterior_face(triangle, hull, faces);
			if !testing.expect(t, face >= 0, "exterior triangle must lie on an outward native exterior face")
			{
				continue;
			}
			append(&triangles[face], triangle);
			styles[face] |= u32(1)<<material.part;
			if unchanged == .Unavailable
			{
				for &point in triangle
				{
					asset_point: physics.Vector3 = physics.rigid_pose_transform(point, pose);
					point = physics.rigid_pose_transform_by_inverse(asset_point, original_pose);
				}
				testing.expect_value(t, visual_original_exterior_triangle(triangle, original, geometries, material.part), scene.Availability.Available);
			}
		}
	}
	for kind, face in faces
	{
		if kind == .Exterior
		{
			visual_compare_exterior_coverage(t, hull, face, triangles[face][:]);
			if unchanged == .Available
			{
				present: u32 = styles[face];
				testing.expect(t, present != 0 && present&(present-1) != 0, "intact authored face must include dressed stone detail");
			}
		}
	}
}

visual_compare_exterior_coverage :: proc(t: ^testing.T, hull: ^physics.Convex_Hull, face: int,
	triangles: []Visual_Exterior_Triangle)
{
	normal, _ := physics.convex_hull_get_face_plane(hull, face);
	ring: []i32 = observation.fracture_face_range(hull, face);
	base: physics.Vector3 = physics.convex_hull_get_point(hull, int(ring[0]));
	expected, actual: f64;
	for index in 1..<len(ring)-1
	{
		a: physics.Vector3 = physics.convex_hull_get_point(hull, int(ring[index]));
		b: physics.Vector3 = physics.convex_hull_get_point(hull, int(ring[index+1]));
		expected += f64(math.vector3_dot(normal, visual_exterior_triangle_normal({base, a, b})));
	}
	for triangle, i in triangles
	{
		actual += f64(math.vector3_dot(normal, visual_exterior_triangle_normal(triangle)));
		for other in triangles[i+1:]
		{
			testing.expect_value(t, visual_exterior_overlaps(triangle, other, normal), scene.Availability.Unavailable);
		}
	}
	testing.expectf(t, len(triangles) > 0 && abs(actual-expected) <= max(0.00002, 0.0003*expected),
		"exterior face %d expected twice-area %.9e, rendered %.9e in %d triangles", face, expected, actual, len(triangles));
}

visual_compare_fracture_leaf :: proc(t: ^testing.T, leaf: ^scene.Geometry, material: u32, hull: ^physics.Convex_Hull,
	faces: []destruction.Session_Face_Kind)
{
	testing.expect_value(t, leaf.kind, scene.Geometry_Kind.Triangles);
	for point in leaf.vertices
	{
		matches: int;
		for kind, face in faces
		{
			normal, offset := physics.convex_hull_get_face_plane(hull, face);
			distance: f32 = math.vector3_dot(normal, {point.x, point.y, point.z})-offset;
			testing.expect(t, distance <= 0.001);
			if abs(distance) <= 0.001 && (material != 3 || kind == .Fracture)
			{
				matches += 1;
			}
		}
		testing.expect(t, matches > 0);
	}
}

visual_compare_fracture_caps :: proc(t: ^testing.T, caps: ^scene.Geometry, hull: ^physics.Convex_Hull,
	faces: []destruction.Session_Face_Kind)
{
	triangle_count: int;
	for kind, face in faces
	{
		if kind != .Fracture
		{
			continue;
		}
		if !testing.expect(t, caps != nil)
		{
			return;
		}
		ring: []i32 = observation.fracture_face_range(hull, face);
		triangle_count += visual_compare_fracture_cap_ring(t, caps, hull, face, ring);
	}
	if caps != nil
	{
		testing.expect_value(t, len(caps.indices), 3*triangle_count);
	}
}

visual_compare_fracture_cap_ring :: proc(t: ^testing.T, caps: ^scene.Geometry, hull: ^physics.Convex_Hull,
	face: int, ring: []i32) -> int
{
	// skin vertices may be duplicated across faces. join triangle edges in the
	// native ring's vertex IDs, so shared interior edges cancel by direction
	points: map[scene.Vec3]int;
	defer delete(points);
	for point, i in ring
	{
		points[observation.copy_vector(physics.convex_hull_get_point(hull, int(point)))] = i;
	}
	edges: map[[2]int]int;
	defer delete(edges);
	normal, _ := physics.convex_hull_get_face_plane(hull, face);
	triangle_count: int;
	for i := 0; i+2 < len(caps.indices); i += 3
	{
		a: scene.Vec3 = caps.vertices[caps.indices[i]];
		b: scene.Vec3 = caps.vertices[caps.indices[i+1]];
		c: scene.Vec3 = caps.vertices[caps.indices[i+2]];
		ai, a_in_ring := points[a];
		bi, b_in_ring := points[b];
		ci, c_in_ring := points[c];
		if !a_in_ring || !b_in_ring || !c_in_ring
		{
			continue;
		}
		u: physics.Vector3 = {b.x-a.x, b.y-a.y, b.z-a.z};
		v: physics.Vector3 = {c.x-a.x, c.y-a.y, c.z-a.z};
		testing.expect(t, math.vector3_dot(normal, math.vector3_cross(u, v)) > 0);
		for edge in ([3][2]int{{ai, bi}, {bi, ci}, {ci, ai}})
		{
			low: int = min(edge[0], edge[1]);
			high: int = max(edge[0], edge[1]);
			edges[{low, high}] += 1 if edge[0] < edge[1] else -1;
		}
		triangle_count += 1;
	}
	testing.expect_value(t, triangle_count, len(ring)-2);
	for start in 0..<len(ring)
	{
		end: int = (start+1)%len(ring);
		key: [2]int = {min(start, end), max(start, end)};
		testing.expect_value(t, edges[key], 1 if start < end else -1);
		delete_key(&edges, key);
	}
	for _, balance in edges
	{
		testing.expect_value(t, balance, 0);
	}
	return triangle_count;
}

visual_compare_source_hull :: proc(hull, old: ^physics.Convex_Hull, pose, old_pose: physics.Rigid_Pose) -> int
{
	count: int;
	for i in 0..<int(hull.point_count)
	{
		point: physics.Vector3 = physics.rigid_pose_transform(physics.convex_hull_get_point(hull, i), pose);
		match: scene.Availability;
		for j in 0..<int(old.point_count)
		{
			original: physics.Vector3 = physics.rigid_pose_transform(physics.convex_hull_get_point(old, j), old_pose);
			delta: physics.Vector3 = math.vector3_subtract(point, original);
			if math.vector3_dot(delta, delta) <= 0.00001
			{
				match = .Available;
				break;
			}
		}
		count += 1 if match == .Unavailable else 0;
	}
	return count;
}
