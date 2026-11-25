package physics_visuals

import "core:testing"
import slice_lab "entasis_examples:showcases/destruction_slice"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"
import math "entasis:math"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

// curve children publish their actual mesh geometry through the existing scene packet
@(test)
visual_slice_curved_children_publish_original_surface_groups :: proc(t: ^testing.T)
{
	for scenario in ([3]scenarios.Scenario{.Destruction_Slice, .Destruction_Slice_Fruits_Mesh, .Destruction_Slice_Fruits_Convex_Compound})
	{
		recipe: scenarios.Recipe;
		status: scene.Status;
		recipe, status = scenarios.recipe_admit(scenario, nil, input=.Live);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
		session: scenarios.Session;
		defer scenarios.session_destroy(&session);
		if !testing.expect_value(t, scenarios.session_create(&session, recipe), scene.Status.Ok)
		{
			return;
		}
		owner: ^slice_lab.Case;
		#partial switch value in session.owner
		{
		case ^slice_lab.Case: owner = value;
		}
		rays: [5]physics.Vector3 = {{-1.6, -0.35, 20}, {-0.5, 0.25, 20},
			{0, 0.4, 20}, {0.5, 0.25, 20}, {1.6, -0.35, 20}};
		target: int = 4;
		row: f32 = 5;
		source: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, target);
		if scenario == .Destruction_Slice_Fruits_Convex_Compound
		{
			visual_slice_preview_winding(t, source);
		}
		body: physics.Body_State;
		native_status: physics.Status;
		body, native_status = physics.body_get(&owner.world, source.body);
		if !testing.expect_value(t, native_status, physics.Status.Ok)
		{
			return;
		}
		inverse: physics.Quaternion = math.quaternion_conjugate(body.pose.orientation);
		origin: physics.Vector3 = math.vector3_add(source.root_offset,
			math.quaternion_transform(math.vector3_subtract({0, row, -20}, body.pose.position), inverse));
		for &ray in rays
		{
			ray = math.quaternion_transform(ray, inverse);
		}
		if !testing.expect_value(t, scenarios.session_slice_path(&session, target, {origin.x, origin.y, origin.z}, rays[:]), scene.Status.Ok) ||
			!testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok) ||
			!testing.expect_value(t, owner.cut_count, 1)
		{
			return;
		}
		testing.expect_value(t, slice_lab.case_check(owner), physics.Status.Ok);
		testing.expect_value(t, scene.frame_admit(&session.observation.packet.frame,
			session.observation.packet.entities[:], session.observation.packet.geometries[:]), scene.Status.Ok);
		for child in owner.latest_cut_children
		{
			node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, child);
			testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Convex_Compound if scenario == .Destruction_Slice_Fruits_Convex_Compound else slice_lab.Node_Geometry.Mesh);
			matched: int;
			for entity in session.observation.packet.entities
			{
				if entity.kind != .Body || entity.source_handle != node.body.value
				{
					continue;
				}
				matched += 1;
				testing.expect_value(t, entity.group, u32(target+1));
				geometry: ^scene.Geometry = &session.observation.packet.geometries[entity.geometry];
				testing.expect_value(t, geometry.kind, scene.Geometry_Kind.Compound);
				testing.expect(t, len(geometry.children) >= 2);
				for part in geometry.children
				{
					leaf: ^scene.Geometry = &session.observation.packet.geometries[part.geometry];
					testing.expect_value(t, leaf.kind, scene.Geometry_Kind.Triangles);
					testing.expect(t, len(leaf.vertices) > 0 && len(leaf.indices) > 0);
				}
			}
			testing.expect_value(t, matched, 1);
		}
	}
	center: physics.Vector3;
	status: physics.Status;
	floor: f64 = physics.MESH_CLOSED_MINIMUM_VOLUME;
	_, status = slice_lab.case_proxy_center(floor, {}, {});
	testing.expect_value(t, status, physics.Status.Not_Found);
	center, status = slice_lab.case_proxy_center(2*floor, {}, {});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, center, physics.Vector3{});
	_, status = slice_lab.case_proxy_center(1e40, {}, {});
	testing.expect_value(t, status, physics.Status.Invalid_Description);
}

visual_slice_preview_winding :: proc(t: ^testing.T, node: ^slice_lab.Fracture_Node)
{
	preview: mesh_cut.Mesh;
	status: physics.Status;
	preview, status = slice_lab.case_path_hull_mesh(node);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	defer mesh_cut.destroy(&preview);
	if !testing.expect(t, len(preview.exterior) >= 3) ||
		!testing.expect_value(t, node.face_kinds[0], slice_lab.Face_Kind.Exterior)
	{
		return;
	}
	normal: physics.Vector3;
	offset: f32;
	normal, offset = physics.convex_hull_get_face_plane(&node.source.hull, 0);
	points: [3]physics.Vector3;
	for index in 0 ..< 3
	{
		vertex: mesh_cut.Vertex = preview.vertices[preview.exterior[index]];
		points[index] = {vertex.position.x, vertex.position.y, vertex.position.z};
		testing.expect_value(t, vertex.normal, [3]f32{normal.x, normal.y, normal.z});
		testing.expect(t, abs(math.vector3_dot(normal, math.vector3_subtract(points[index], node.root_offset))-offset) < 1e-5);
	}
	winding: physics.Vector3 = math.vector3_cross(math.vector3_subtract(points[1], points[0]),
		math.vector3_subtract(points[2], points[0]));
	testing.expect(t, offset > 0 && math.vector3_dot(winding, normal) > 0);
}

visual_slice_path_surfaces :: proc(t: ^testing.T, node: ^slice_lab.Fracture_Node, geometry: ^scene.Geometry, packet: ^scene.Scene_Packet)
{
	testing.expect_value(t, geometry.kind, scene.Geometry_Kind.Compound);
	surfaces: [2][]u32 = {node.visual.exterior, node.visual.interior};
	expected_parts: int;
	for indices in surfaces
	{
		if len(indices) > 0
		{
			expected_parts += 1;
		}
	}
	testing.expect_value(t, len(geometry.children), expected_parts);
	for part in geometry.children
	{
		if !testing.expect(t, part.part < len(surfaces))
		{
			return;
		}
		leaf: ^scene.Geometry = &packet.geometries[part.geometry];
		testing.expect_value(t, part.pose.position, scene.Vec3{-node.root_offset.x, -node.root_offset.y, -node.root_offset.z});
		testing.expect_value(t, part.pose.orientation, scene.IDENTITY.orientation);
		testing.expect_value(t, leaf.kind, scene.Geometry_Kind.Triangles);
		indices: []u32 = surfaces[part.part];
		if !testing.expect_value(t, len(leaf.indices), len(indices)) ||
			!testing.expect_value(t, len(leaf.vertices), len(node.visual.vertices))
		{
			return;
		}
		for index, slot in indices
		{
			testing.expect_value(t, leaf.indices[slot], index);
		}
		for vertex, slot in node.visual.vertices
		{
			testing.expect_value(t, leaf.vertices[slot], vertex.position);
		}
	}
}
