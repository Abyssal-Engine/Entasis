package physics_visuals

import core_math "core:math"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"

@(test)
visual_masonry_shared_pose_translation :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 4096), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);

	half_x: f32 : 0.5+0.000003814697265625;
	points: [8]physics.Vector3;
	for &point, index in points
	{
		point = {
			half_x if index&1 != 0 else -half_x,
			0.5 if index&2 != 0 else -0.5,
			0.5 if index&4 != 0 else -0.5,
		};
	}
	source: cooking.Cooked_Hull;
	native_status: physics.Status;
	source, native_status = cooking.cook_hull(&ctx, points[:]);
	if !testing.expect_value(t, native_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
	if !testing.expect_value(t, int(source.hull.face_start_indices.length), 6)
	{
		return;
	}

	poses: [2]physics.Rigid_Pose = {physics.pose({0, 0, 0}), physics.pose({64, 0, 0})};
	observations: [2]observation.Observation;
	geometry_ids: [2]u32;
	exterior: observation.Fracture_Exterior = {source=&source.hull,
		dressing={stone=0, joint=1, bevel=2, joint_width=0.03, bevel_width=0.025}};
	faces: [6]destruction.Session_Face_Kind;
	defer
	{
		for &result in observations
		{
			observation.observation_destroy(&result);
		}
	}
	for pose, index in poses
	{
		result: ^observation.Observation = &observations[index];
		result.budget = scene.DEFAULT_BUDGET;
		exterior.source_pose, exterior.current_pose = pose, pose;
		status: scene.Status;
		geometry_ids[index], status = observation.observation_fracture_hull(result, &source.hull, faces[:], exterior);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
		geometries: []scene.Geometry = result.packet.geometries[:];
		skin: ^scene.Geometry = &geometries[geometry_ids[index]];
		visual_compare_fracture_exteriors(t, skin, skin, geometries, &source.hull, faces[:], pose, pose, .Available);
		for material in skin.children
		{
			testing.expect(t, material.part != 3, "intact native box must have no fracture cap");
		}
	}
	if testing.expect_value(t, geometry_ids[1], geometry_ids[0])
	{
		visual_compare_fracture_geometry(t, observations[1].packet.geometries[:], observations[0].packet.geometries[:], geometry_ids[0]);
	}
}

@(test)
visual_masonry_nearly_parallel_cap :: proc(t: ^testing.T)
{
	removed: f32 : 12*core_math.F32_EPSILON;
	output_tolerance: f32 : 2*core_math.F32_EPSILON;
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 4096), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);

	points: [8]physics.Vector3;
	for &point, index in points
	{
		point = {
			0.5 if index&1 != 0 else -0.5,
			0.5 if index&2 != 0 else -0.5,
			0.5 if index&4 != 0 else -0.5,
		};
	}
	source, source_status := cooking.cook_hull(&ctx, points[:]);
	if !testing.expect_value(t, source_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
	for &point in points
	{
		if point.x > 0
		{
			point.x -= removed;
		}
	}
	remainder, remainder_status := cooking.cook_hull(&ctx, points[:]);
	if !testing.expect_value(t, remainder_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooked_hull_destroy(&remainder), physics.Status.Ok);
	if !testing.expect_value(t, int(source.hull.face_start_indices.length), 6) ||
		!testing.expect_value(t, int(remainder.hull.face_start_indices.length), 6)
	{
		return;
	}

	faces: [6]destruction.Session_Face_Kind;
	cap_count: int;
	cap_normal: physics.Vector3;
	cap_offset: f32;
	for face in 0..<len(faces)
	{
		normal, offset := physics.convex_hull_get_face_plane(&remainder.hull, face);
		if normal.x > 0.99
		{
			faces[face] = .Fracture;
			cap_normal, cap_offset = normal, offset;
			cap_count += 1;
		}
	}
	gap: f32 = 0.5-remainder.center.x-cap_offset;
	if !testing.expect_value(t, cap_count, 1) ||
		!testing.expect(t, gap > output_tolerance && gap < observation.FRACTURE_PLANE_TOLERANCE)
	{
		return;
	}
	o: observation.Observation = {budget=scene.DEFAULT_BUDGET};
	defer observation.observation_destroy(&o);
	exterior: observation.Fracture_Exterior = {source=&source.hull, source_pose=physics.pose(source.center),
		current_pose=physics.pose(source.center), dressing={stone=0, joint=1, bevel=2, joint_width=0.03, bevel_width=0.025}};
	source_faces: [6]destruction.Session_Face_Kind;
	source_id, source_geometry_status := observation.observation_fracture_hull(&o, &source.hull, source_faces[:], exterior);
	if !testing.expect_value(t, source_geometry_status, scene.Status.Ok)
	{
		return;
	}
	exterior.current_pose = physics.pose(remainder.center);
	id, geometry_status := observation.observation_fracture_hull(&o, &remainder.hull, faces[:], exterior);
	if !testing.expect_value(t, geometry_status, scene.Status.Ok)
	{
		return;
	}
	geometries: []scene.Geometry = o.packet.geometries[:];
	skin: ^scene.Geometry = &geometries[id];
	visual_compare_fracture_exteriors(t, skin, &geometries[source_id], geometries, &remainder.hull,
		faces[:], exterior.current_pose, exterior.source_pose, .Unavailable);
	caps: ^scene.Geometry;
	for material in skin.children
	{
		leaf: ^scene.Geometry = &geometries[material.geometry];
		if material.part == 3
		{
			testing.expect(t, caps == nil);
			caps = leaf;
			continue;
		}
		for point in leaf.vertices
		{
			distance: f32 = math.vector3_dot(cap_normal, {point.x, point.y, point.z})-cap_offset;
			testing.expect(t, distance <= output_tolerance, "exterior dressing crosses the unexpanded native cap plane");
		}
	}
	visual_compare_fracture_caps(t, caps, &remainder.hull, faces[:]);
}

@(test)
visual_masonry_two_plane_roundoff :: proc(t: ^testing.T)
{
	// the second plane nearly contains the source triangle. rounding the
	// first plane's intersections to Float32 creates four sign transitions
	triangle: [3]physics.Vector3 = {
		{3.6406097412109375, -1.5920151472091675, 3.263284921646118},
		{1.7584413290023804, 1.917712926864624, 3.491971969604492},
		{-2.941581964492798, -4.267305374145508, -3.949022054672241},
	};
	planes: [2]cooking.Convex_Clip_Plane = {
		{normal={-0.9896688461303711, 0.028447074815630913, -0.14052164554595947}, offset=0.5841519127261778},
		{normal={0.6119651794433594, 0.3736000955104828, -0.6970807909965515}, offset=-0.6416239555938219},
	};
	polygon, scratch: [3+len(planes)]observation.Masonry_Clip_Vertex;
	clipped, status := observation.masonry_clip_triangle(triangle, planes[:], polygon[:], scratch[:]);
	if !testing.expect_value(t, status, scene.Status.Ok) || !testing.expect_value(t, len(clipped), 4)
	{
		return;
	}
	points: [4]physics.Vector3;
	for vertex, index in clipped
	{
		point: physics.Vector3 = observation.masonry_triangle_position(triangle, vertex);
		points[index] = point;
		for plane in planes
		{
			n: physics.Vector3 = plane.normal;
			distance: f64 = cooking.convex_clip_dot64({f64(n.x), f64(n.y), f64(n.z)},
				{f64(point.x), f64(point.y), f64(point.z)})-plane.offset;
			testing.expect(t, distance <= observation.FRACTURE_PLANE_TOLERANCE);
		}
	}
	normal: physics.Vector3 = visual_exterior_triangle_normal(triangle);
	for index in 1..<len(points)-1
	{
		clipped_normal: physics.Vector3 = visual_exterior_triangle_normal({points[0], points[index], points[index+1]});
		testing.expect(t, math.vector3_dot(normal, clipped_normal) > 0);
	}
	// independent Float64 intersections distinguish the two-plane polygon
	// from the first plane's four vertices, which are also within output tolerance
	expected: [4]physics.Vector3 = {
		{-0.5079216741166066, -3.1614128236058066, -1.2198163637269408},
		{2.1920433964630366, 1.1091639472558454, 3.4392884923167872},
		triangle[1],
		{-0.5915703177452087, -1.174796223640442, -0.2285250425338745},
	};
	for corner in expected
	{
		matches: int;
		for point in points
		{
			matches += 1 if math.vector3_length(math.vector3_subtract(corner, point)) <= VISUAL_EXTERIOR_TOLERANCE else 0;
		}
		testing.expect_value(t, matches, 1);
	}
}
