package physics_visuals

import math "entasis:math"

import core_math "core:math"
import "core:testing"
import slice_lab "entasis_examples:showcases/destruction_slice"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import scene "entasis_tools:physics/scene"

visual_slice_surfaces :: proc (t: ^testing.T, owner: ^slice_lab.Case, packet: ^scene.Scene_Packet)
{
	for id in packet.frame.ids
	{
		entity: scene.Entity = packet.entities[id];
		testing.expect_value(t, entity.kind, scene.Object_Kind.Body);
		if entity.group == 0
		{
			continue;
		}
		node_index: int = slice_lab.case_body_node(owner, {entity.source_handle});
		if !testing.expect(t, node_index >= 0 && node_index < owner.node_count)
		{
			return;
		}
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, node_index);
		testing.expect_value(t, node.state, slice_lab.Node_State.Live);
		testing.expect_value(t, entity.group, u32(node.root+1));
		geometry: ^scene.Geometry = &packet.geometries[entity.geometry];
		if node.geometry != .Hull
		{
			visual_slice_path_surfaces(t, node, geometry, packet);
			continue;
		}
		hull: ^simulation.Convex_Hull = &node.source.hull;
		parts: [2]^scene.Geometry;
		if geometry.kind == .Compound
		{
			for child in geometry.children
			{
				if !testing.expect(t, child.part < 2)
				{
					return;
				}
				testing.expect_value(t, child.pose, scene.IDENTITY);
				parts[child.part] = &packet.geometries[child.geometry];
			}
		}
		else
		{
			parts[0] = geometry;
		}
		counts: [2]int;
		for face: int = 0; face < int(hull.face_start_indices.length); face += 1
		{
			start: int = int(hull.face_start_indices.memory[face]);
			end: int = int(hull.face_start_indices.memory[face+1]) if face+1 < int(hull.face_start_indices.length) else int(hull.face_vertex_indices.length);
			part: int = 1 if node.face_kinds[face] == .Fracture else 0;
			if !testing.expect(t, parts[part] != nil)
			{
				return;
			}
			for vertex: int = start+1; vertex < end-1; vertex += 1
			{
				indices: [3]i32 = {hull.face_vertex_indices.memory[start], hull.face_vertex_indices.memory[vertex], hull.face_vertex_indices.memory[vertex+1]};
				for index in indices
				{
					if !testing.expect(t, counts[part] < len(parts[part].indices))
					{
						return;
					}
					testing.expect_value(t, parts[part].indices[counts[part]], u32(index));
					counts[part] += 1;
				}
			}
		}
		for mesh, part in parts
		{
			if mesh == nil
			{
				testing.expect_value(t, counts[part], 0);
				continue;
			}
			testing.expect_value(t, mesh.kind, scene.Geometry_Kind.Triangles);
			testing.expect_value(t, len(mesh.indices), counts[part]);
			if !testing.expect_value(t, len(mesh.vertices), int(hull.point_count))
			{
				return;
			}
			for vertex, index in mesh.vertices
			{
				point: physics.Vector3 = simulation.convex_hull_get_point(hull, index);
				testing.expect_value(t, vertex, scene.Vec3{point.x, point.y, point.z});
			}
		}
	}
}

visual_slice_center_request :: proc (node: ^slice_lab.Fracture_Node, body: physics.Body_State) -> slice_lab.Slice_Request
{
	lower: [3]f32 = {core_math.F32_MAX, core_math.F32_MAX, core_math.F32_MAX};
	upper: [3]f32 = {-core_math.F32_MAX, -core_math.F32_MAX, -core_math.F32_MAX};
	for vertex: int = 0; vertex < int(node.source.hull.point_count); vertex += 1
	{
		point: physics.Vector3 = simulation.convex_hull_get_point(&node.source.hull, vertex);
		for value, axis in ([3]f32{point.x, point.y, point.z})
		{
			lower[axis], upper[axis] = min(lower[axis], value), max(upper[axis], value);
		}
	}
	axis: int;
	for candidate: int = 1; candidate < 3; candidate += 1
	{
		if upper[candidate]-lower[candidate] > upper[axis]-lower[axis]
		{
			axis = candidate;
		}
	}
	tangent_axis: int = (axis+1)%3;
	local_normal, local_tangent: [3]f32;
	local_normal[axis], local_tangent[tangent_axis] = 1, 1;
	normal: physics.Vector3 = math.quaternion_transform({local_normal[0], local_normal[1], local_normal[2]}, body.pose.orientation);
	tangent: physics.Vector3 = math.quaternion_transform({local_tangent[0], local_tangent[1], local_tangent[2]}, body.pose.orientation);
	projection: f32 = math.vector3_dot(tangent, body.pose.position);
	return {normal=normal, tangent=tangent,
		offset=f64(normal.x)*f64(body.pose.position.x)+f64(normal.y)*f64(body.pose.position.y)+f64(normal.z)*f64(body.pose.position.z),
		minimum=projection+lower[tangent_axis]-0.01, maximum=projection+upper[tangent_axis]+0.01};
}
