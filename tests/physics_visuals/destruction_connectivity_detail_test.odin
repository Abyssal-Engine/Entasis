package physics_visuals

import "core:encoding/endian"
import "core:testing"
import assets "entasis_examples:showcases/destruction_assets"
import bridge_art "entasis_examples:showcases/destruction_assets/connectivity_bridge"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import art "entasis_examples:showcases/destruction_connectivity/presentation"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import scenarios "entasis_tools:physics/scenarios"
import scene "entasis_tools:physics/scene"

Bridge_Test_Publication :: struct
{
	session: ^scenarios.Session,
	consumer_context: rawptr,
	consumer: proc(user: rawptr, owner: ^connectivity.Case, change: destruction.Session_Change,
		predecessor: destruction.Session_Shape_Identity) -> physics.Status,
	t: ^testing.T,
	target: destruction.Session_Shape_Identity,
	sequence: u64,
	matches, leaves, trim_vertices, pure_interior: int,
}

Bridge_Test_Section :: enum
{
	Whole_Shard, Inward_Remainder,
}

// choose material with one surviving exterior. taking off that surface leaves
// a native shard enclosed entirely by real fracture faces
connectivity_test_interior_remainder :: proc(t: ^testing.T, s: ^scenarios.Session, owner: ^connectivity.Case,
	probe: ^Bridge_Test_Publication, origin: destruction.Chunk_ID)
{
	selected: Bridge_Test_Child;
	mass: f32;
	for token in owner.tokens[:owner.token_count]
	{
		view, status := destruction.session_geometry(&owner.session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		for member in view.members
		{
			chunk: destruction.Chunk = view.asset.chunks[member];
			id: destruction.Session_Shape_Identity = view.slot_identities[chunk.shape_slot];
			if view.authored_chunk_ids[member] != origin || id.sequence == 0 || chunk.mass <= mass
			{
				continue;
			}
			faces, face_status := destruction.session_chunk_faces(&owner.session, token, member);
			if !testing.expect_value(t, face_status, destruction.Session_Status.Ok)
			{
				return;
			}
			exterior, face: int;
			for kind, index in faces
			{
				if kind == .Exterior
				{
					exterior += 1;
					face = index;
				}
			}
			if exterior == 1
			{
				surface: Bridge_Test_Surface = connectivity_test_surface(t, s, owner, member);
				if surface.detail_area > 0
				{
					mass = chunk.mass;
					selected = {id=id, member=member, face=face, area=surface.detail_area};
				}
			}
		}
	}
	if !testing.expect(t, mass > 0, "the current pier must contain a dressed shard with one remaining original face")
	{
		return;
	}
	probe.target = selected.id;
	before: int = probe.pure_interior;
	if connectivity_test_detail_partition(t, s, owner, selected, .Inward_Remainder) == .Ok
	{
		testing.expect_value(t, probe.pure_interior, before+1);
		_ = connectivity_test_descendant_surfaces(t, s, owner, origin, probe.sequence, selected.area, 2);
	}
}

// these geometric publications have no projectile, contact or impact-marker input
connectivity_test_detail_partition :: proc(t: ^testing.T, s: ^scenarios.Session, owner: ^connectivity.Case,
	child: Bridge_Test_Child, section: Bridge_Test_Section) -> scene.Status
{
	token: destruction.Fracture_Token = owner.member_tokens[child.member];
	view, route := destruction.session_geometry(&owner.session, token);
	if !testing.expect_value(t, route, destruction.Session_Status.Ok)
	{
		return .Invalid_Data;
	}
	chunk: destruction.Chunk = view.asset.chunks[child.member];
	predecessor: destruction.Session_Shape_Identity = view.slot_identities[chunk.shape_slot];
	if !testing.expect_value(t, predecessor, child.id)
	{
		return .Invalid_Data;
	}
	hull: ^physics.Convex_Hull = &view.asset.shape_slots[chunk.shape_slot].hull;
	center: physics.Vector3 = math.vector3_subtract(chunk.local_pose.position, view.local_center);
	plane_storage: [7]cooking.Convex_Clip_Plane;
	sites: [3]physics.Vector3;
	planes, site_count := connectivity_test_detail_region(hull, chunk.local_pose.orientation, center, section, child.face, &plane_storage, &sites);
	neighbors: int = len(destruction.asset_neighbors(view.asset, child.member));
	leaves: int = 2 if section == .Inward_Remainder else len(sites);
	backing := scenarios.session_showcase_backing(s);
	owner.backing = &backing;
	defer owner.backing = nil;
	scenarios.session_bridge_publication_budget(s);
	status: physics.Status = connectivity.case_reserve_replacement(owner, neighbors+leaves,
		owner.member_count+leaves-1, owner.bond_count+neighbors*(leaves-1)+leaves*(leaves-1)/2);
	if !testing.expect_value(t, status, physics.Status.Ok) ||
		!testing.expect_value(t, connectivity.case_grow_span(owner, &owner.cut_members, leaves), physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	_, route = destruction.session_submit_member_fracture(&owner.session, token, {chunk=child.member, planes=planes[:],
		interior_sites=sites[:site_count], plane_id=owner.session.sequence+1, cohesion_strength_per_area=90},
		assets.MEMBER_FRACTURE_LIMITS, &backing.allocation);
	if !testing.expect_value(t, route, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, assets.fracture_accept(&owner.session, nil, &backing), physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	change: destruction.Session_Change = destruction.session_changes(&owner.session)[0];
	outcome := destruction.session_change_outcome(change);
	testing.expectf(t, outcome == .Complete, "detail partition %d: %v job=%v clip=%v cooked=%v reason=%v bonds=%v geometry=%v",
		child.member, outcome, change.publication.status, change.clip_status, change.cook_status,
		change.cook_rejection, change.bond_status, change.asset_update_status);
	if outcome == .Complete && section == .Inward_Remainder
	{
		testing.expect_value(t, len(change.fracture_chips), 1);
		for chip in change.fracture_chips
		{
			inside, inside_status := destruction.session_geometry(&owner.session, chip);
			if testing.expect_value(t, inside_status, destruction.Session_Status.Ok) && testing.expect_value(t, len(inside.members), 1)
			{
				faces, face_status := destruction.session_chunk_faces(&owner.session, chip, inside.members[0]);
				testing.expect_value(t, face_status, destruction.Session_Status.Ok);
				testing.expect(t, len(faces) >= 4);
				for kind in faces
				{
					testing.expect_value(t, kind, destruction.Session_Face_Kind.Fracture);
				}
			}
		}
	}
	status = connectivity.case_publish(owner, predecessor);
	if outcome != .Complete || !testing.expect_value(t, status, physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	return scenarios.session_showcase_action_result(s, status);
}

connectivity_test_detail_region :: proc(hull: ^physics.Convex_Hull, orientation: physics.Quaternion, center: physics.Vector3,
	section: Bridge_Test_Section, face: int, storage: ^[7]cooking.Convex_Clip_Plane, sites: ^[3]physics.Vector3) -> ([]cooking.Convex_Clip_Plane, int)
{
	bounds: [6]physics.Vector3 = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
	extent: f32;
	for i in 0 ..< int(hull.point_count)
	{
		extent = max(extent, 2*math.vector3_length(physics.convex_hull_get_point(hull, i)));
	}
	start: int = 1 if section == .Inward_Remainder else 0;
	for normal, i in bounds
	{
		storage[start+i] = {normal=normal, offset=assets.fracture_plane_coordinate(normal, center)+f64(extent)};
	}
	sites[0] = center;
	switch section
	{
	case .Whole_Shard:
		ends: [2]physics.Vector3;
		longest: f32;
		for i in 0 ..< int(hull.point_count)
		{
			a: physics.Vector3 = physics.convex_hull_get_point(hull, i);
			for j in i+1 ..< int(hull.point_count)
			{
				b: physics.Vector3 = physics.convex_hull_get_point(hull, j);
				distance: f32 = math.vector3_length_squared(math.vector3_subtract(b, a));
				if distance > longest
				{
					ends, longest = {a, b}, distance;
				}
			}
		}
		for endpoint, i in ends
		{
			sites[i+1] = math.vector3_add(center, math.quaternion_transform(math.vector3_scale(endpoint, 0.4), orientation));
		}
		return storage[:len(bounds)], len(sites^);
	case .Inward_Remainder:
		local, outside := physics.convex_hull_get_face_plane(hull, face);
		deepest: f64 = f64(outside);
		for index in 0 ..< int(hull.point_count)
		{
			deepest = min(deepest, assets.fracture_plane_coordinate(local, physics.convex_hull_get_point(hull, index)));
		}
		normal: physics.Vector3 = math.quaternion_transform(local, orientation);
		storage[0] = {normal=normal, offset=assets.fracture_plane_coordinate(normal, center)+0.5*(f64(outside)+deepest)};
		return storage[:], 0;
	}
	unreachable();
}

connectivity_test_published_detail :: proc(user: rawptr, owner: ^connectivity.Case, change: destruction.Session_Change,
	predecessor: destruction.Session_Shape_Identity) -> physics.Status
{
	probe: ^Bridge_Test_Publication = (^Bridge_Test_Publication)(user);
	status: physics.Status = probe.consumer(probe.consumer_context, owner, change, predecessor);
	if status != .Ok
	{
		return status;
	}
	t: ^testing.T = probe.t;
	lineage: ^destruction.Asset_Partition_Lineage = &change.asset_revision.partition;
	o := &probe.session.observation;
	for binding in o.fracture_bodies
	{
		testing.expect(t, binding.token != change.parent);
	}
	checked: int;
	for token in change.children
	{
		view, result := destruction.session_geometry(&owner.session, token);
		if !testing.expect_value(t, result, destruction.Session_Status.Ok)
		{
			return .Invalid_Description;
		}
		if token == change.children[0] && len(lineage.geometry.steps) > 0
		{
			for binding in o.fracture_materials
			{
				testing.expect(t, binding.key.source != view.application || binding.key.sequence != predecessor.sequence ||
					binding.key.ordinal != predecessor.ordinal || binding.key.dressing.stone != int(owner.member_origins[lineage.source]));
			}
		}
		for member in view.members
		{
			chunk: destruction.Chunk = view.asset.chunks[member];
			ordinal: i32 = change.asset_revision.new_leaf_by_slot[chunk.shape_slot];
			if ordinal < 0
			{
				continue;
			}
			id: destruction.Session_Shape_Identity = view.slot_identities[chunk.shape_slot];
			if predecessor == probe.target
			{
				probe.sequence = id.sequence;
			}
			compound: ^scene.Geometry;
			for binding in o.fracture_materials
			{
				if binding.key.source == view.application && binding.key.sequence == id.sequence && binding.key.ordinal == id.ordinal
				{
					compound = &o.packet.geometries[binding.geometry];
					break;
				}
			}
			if !testing.expect(t, compound != nil)
			{
				return .Invalid_Description;
			}
			faces, face_status := destruction.session_chunk_faces(&owner.session, token, member);
			if !testing.expect_value(t, face_status, destruction.Session_Status.Ok)
			{
				return .Invalid_Description;
			}
			exterior: int;
			for kind in faces
			{
				exterior += 1 if kind == .Exterior else 0;
			}
			if exterior == 0
			{
				probe.pure_interior += 1;
				for section in compound.children
				{
					testing.expect_value(t, section.part, u32(art.Bridge_Art_Part.Core));
				}
			}
			checked += 1;
			for section in compound.children
			{
				if section.part < art.DETAIL_PART_FIRST
				{
					continue;
				}
				for vertex in o.packet.geometries[section.geometry].vertices
				{
					asset: physics.Vector3 = physics.rigid_pose_transform({vertex.x, vertex.y, vertex.z}, chunk.local_pose);
					for node_id := lineage.leaves[ordinal]; node_id != 0;
					{
						node: cooking.Fracture_Recipe_Node = lineage.geometry.nodes[node_id];
						parent: cooking.Fracture_Recipe_Node = lineage.geometry.nodes[node.parent];
						plane: cooking.Convex_Clip_Plane = lineage.geometry.steps[node.created_by].plane;
						local: physics.Vector3 = math.quaternion_transform(math.vector3_subtract(asset, parent.local_pose.position),
							math.quaternion_conjugate(parent.local_pose.orientation));
						distance: f64 = f64(math.vector3_dot(plane.normal, local))-plane.offset;
						outside: f64 = -distance if node_id == parent.first_child else distance;
						testing.expectf(t, outside <= .00015, "raised trim crossed partition branch %d by %f", node_id, outside);
						node_id = node.parent;
					}
					probe.trim_vertices += 1;
				}
			}
		}
	}
	testing.expect_value(t, checked, len(lineage.leaves));
	probe.leaves += checked;
	if predecessor == probe.target
	{
		probe.matches += 1;
	}
	return .Ok;
}

connectivity_test_detail_source :: proc(vertex: u32) -> scene.Vec3
{
	base: int = int(vertex)*12;
	vertices: []u8 = bridge_art.VERTICES;
	point: scene.Vec3;
	for &coordinate, axis in point
	{
		offset: int = base+axis*4;
		coordinate = transmute(f32)endian.unchecked_get_u32le(vertices[offset:offset+4]);
	}
	return point;
}

connectivity_test_detail_vector :: proc(v: scene.Vec3) -> math.Vector3
{
	return {v.x, v.y, v.z};
}

connectivity_test_detail_triangle :: proc(source: bridge_art.Mesh, visible: [3]scene.Vec3) -> scene.Status
{
	edge_a: math.Vector3 = connectivity_test_detail_vector(visible[1]-visible[0]);
	edge_b: math.Vector3 = connectivity_test_detail_vector(visible[2]-visible[0]);
	winding: math.Vector3 = math.vector3_cross(edge_a, edge_b);
	indices: []u8 = bridge_art.INDICES;
	for triangle: u32 = 0; triangle < source.index_count; triangle += 3
	{
		corners: [3]scene.Vec3;
		for &corner, index in corners
		{
			offset: int = int(source.index_start+triangle+u32(index))*4;
			vertex: u32 = endian.unchecked_get_u32le(indices[offset:offset+4]);
			corner = connectivity_test_detail_source(source.vertex_start+vertex);
		}
		a: math.Vector3 = connectivity_test_detail_vector(corners[1]-corners[0]);
		b: math.Vector3 = connectivity_test_detail_vector(corners[2]-corners[0]);
		normal: math.Vector3 = math.vector3_cross(a, b);
		determinant: f32 = math.vector3_dot(normal, normal);
		if determinant <= 1e-12 || math.vector3_dot(winding, normal) <= 0
		{
			continue;
		}
		matches: int;
		for vertex in visible
		{
			distance: math.Vector3 = connectivity_test_detail_vector(vertex-corners[0]);
			plane_distance: f32 = math.vector3_dot(distance, normal);
			if plane_distance*plane_distance > 1e-8*determinant
			{
				break;
			}
			u: f32 = math.vector3_dot(math.vector3_cross(distance, b), normal)/determinant;
			v: f32 = math.vector3_dot(math.vector3_cross(a, distance), normal)/determinant;
			if min(1-u-v, u, v) < -0.002
			{
				break;
			}
			matches += 1;
		}
		if matches == len(visible)
		{
			return .Ok;
		}
	}
	return .Invalid_Data;
}

connectivity_test_detail_leaf :: proc(t: ^testing.T, leaf: ^scene.Geometry, source: bridge_art.Mesh,
	sequence: u64, asset_pose, visible_pose, body_asset_pose: scene.Pose) -> f64
{
	for position in leaf.vertices
	{
		asset_position: scene.Vec3 = scene.pose_transform(asset_pose, position);
		expected: scene.Vec3 = scene.pose_transform(body_asset_pose, asset_position);
		visible: scene.Vec3 = scene.pose_transform(visible_pose, position);
		testing.expect(t, math.vector3_length_squared(connectivity_test_detail_vector(visible-expected)) <= 1e-8);
	}
	if sequence == 0
	{
		indices: []u8 = bridge_art.INDICES;
		testing.expect_value(t, len(leaf.vertices), int(source.vertex_count));
		testing.expect_value(t, len(leaf.indices), int(source.index_count));
		for position, index in leaf.vertices[:min(len(leaf.vertices), int(source.vertex_count))]
		{
			actual: scene.Vec3 = scene.pose_transform(asset_pose, position);
			original: scene.Vec3 = connectivity_test_detail_source(source.vertex_start+u32(index));
			testing.expect(t, math.vector3_length_squared(connectivity_test_detail_vector(actual-original)) <= 1e-8);
		}
		for index, corner in leaf.indices[:min(len(leaf.indices), int(source.index_count))]
		{
			offset: int = (int(source.index_start)+corner)*4;
			stored: u32 = endian.unchecked_get_u32le(indices[offset:offset+4]);
			testing.expect_value(t, index, stored);
		}
	}
	area: f64;
	for index: int = 0; index < len(leaf.indices); index += 3
	{
		vertices: [3]scene.Vec3;
		for &vertex, corner in vertices
		{
			vertex = scene.pose_transform(asset_pose, leaf.vertices[leaf.indices[index+corner]]);
		}
		a: math.Vector3 = connectivity_test_detail_vector(vertices[1]-vertices[0]);
		b: math.Vector3 = connectivity_test_detail_vector(vertices[2]-vertices[0]);
		triangle_area: f32 = 0.5*math.vector3_length(math.vector3_cross(a, b));
		area += f64(triangle_area);
		if sequence != 0 && triangle_area > 1e-6
		{
			status: scene.Status = connectivity_test_detail_triangle(source, vertices);
			testing.expectf(t, status == .Ok, "clipped bridge detail style %d changed source position or winding", source.style);
		}
	}
	return area;
}
