package cooking_tests

import math "entasis:math"
import wide "entasis:internal/wide"

import "base:runtime"
import core_math "core:math"
import "core:mem"
import "core:simd"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// explicit convex topology avoids making tiny/translated test admission depend
// on a different hull constructor's plane-normal range. init at the final address
Clip_Test_Box :: struct
{
	hull: simulation.Convex_Hull,
	points: [1]wide.Vector3_Wide,
	planes: [1]simulation.Hull_Bounding_Plane_Bundle,
	starts: [6]i32,
	indices: [24]i32,
}

clip_test_box_init :: proc (box: ^Clip_Test_Box, half_extent: physics.Vector3 = {1, 1, 1}, offset: physics.Vector3 = {})
{
	box.starts = {0, 4, 8, 12, 16, 20};
	box.indices = {0, 4, 6, 2, 1, 3, 7, 5, 0, 1, 5, 4, 2, 6, 7, 3, 0, 2, 3, 1, 4, 5, 7, 6};
	for index: int = 0; index < 8; index += 1
	{
		point: physics.Vector3 = {
			offset.x + f32(2 * (index & 1) - 1) * half_extent.x,
			offset.y + f32(2 * ((index >> 1) & 1) - 1) * half_extent.y,
			offset.z + f32(2 * ((index >> 2) & 1) - 1) * half_extent.z,
		};
		wide.vector3_wide_write_slot(&box.points[0], index, point);
	}
	normals: [6]physics.Vector3 = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};
	for face: int = 0; face < 6; face += 1
	{
		wide.vector3_wide_write_slot(&box.planes[0].normal, face, normals[face]);
		point: physics.Vector3 = wide.vector3_wide_read_slot(box.points[0], int(box.indices[box.starts[face]]));
		box.planes[0].offset = simd.replace(box.planes[0].offset, face, math.vector3_dot(normals[face], point));
	}
	box.hull = {
		points={memory=raw_data(box.points[:]), length=1},
		bounding_planes={memory=raw_data(box.planes[:]), length=1},
		face_start_indices={memory=raw_data(box.starts[:]), length=6},
		face_vertex_indices={memory=raw_data(box.indices[:]), length=24}, point_count=8,
	};
}

// independent raw-plane equation and weighted endpoint interpolation. compare each original face
// incidence's endpoint IDs independently of topology order
clip_test_check_result :: proc (t: ^testing.T, result: cooking.Convex_Clip_Result, plane: cooking.Convex_Clip_Plane)
{
	hull: ^simulation.Convex_Hull = result.topology.source;
	n: [3]f64 = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
	length: f64 = core_math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
	for index: int = 0; index < int(hull.point_count); index += 1
	{
		point: physics.Vector3 = simulation.convex_hull_get_point(hull, index);
		raw: f64 = n[0] * f64(point.x) + n[1] * f64(point.y) + n[2] * f64(point.z) - plane.offset;
		expected: cooking.Convex_Plane_Side = .On_Plane;
		if raw / length > result.tolerance
		{
			expected = .Front;
		}
		else if raw / length < -result.tolerance
		{
			expected = .Back;
		}
		testing.expect_value(t, result.sides[index], expected);
		testing.expect(t, abs(result.distances[index] - raw / length) <= result.tolerance);
	}
	seen: []i32 = make([]i32, len(result.intersections));
	defer delete(seen);
	for face: int = 0; face < int(hull.face_start_indices.length); face += 1
	{
		start: int = int(hull.face_start_indices.memory[face]);
		end: int = int(hull.face_vertex_indices.length);
		if face + 1 < int(hull.face_start_indices.length)
		{
			end = int(hull.face_start_indices.memory[face + 1]);
		}
		for slot: int = start; slot < end; slot += 1
		{
			next: int = start;
			if slot + 1 < end
			{
				next = slot + 1;
			}
			a_id: i32 = hull.face_vertex_indices.memory[slot];
			b_id: i32 = hull.face_vertex_indices.memory[next];
			edge_id: i32 = result.topology.face_edges[slot];
			edge: cooking.Convex_Clip_Edge = result.topology.edges[int(edge_id)];
			testing.expect_value(t, edge.a, min(a_id, b_id));
			testing.expect_value(t, edge.b, max(a_id, b_id));
			cut: i32 = result.edge_intersections[int(edge_id)];
			if result.sides[int(a_id)] == .On_Plane || result.sides[int(b_id)] == .On_Plane ||
				result.sides[int(a_id)] == result.sides[int(b_id)]
			{
				testing.expect_value(t, cut, i32(-1));
				continue;
			}
			if !testing.expect(t, cut >= 0 && int(cut) < len(seen))
			{
				continue;
			}
			seen[int(cut)] += 1;
			a: physics.Vector3 = simulation.convex_hull_get_point(hull, int(a_id));
			b: physics.Vector3 = simulation.convex_hull_get_point(hull, int(b_id));
			da: f64 = n[0] * f64(a.x) + n[1] * f64(a.y) + n[2] * f64(a.z) - plane.offset;
			db: f64 = n[0] * f64(b.x) + n[1] * f64(b.y) + n[2] * f64(b.z) - plane.offset;
			expected: [3]f64 = {
				(f64(b.x) * da - f64(a.x) * db) / (da - db),
				(f64(b.y) * da - f64(a.y) * db) / (da - db),
				(f64(b.z) * da - f64(a.z) * db) / (da - db),
			};
			intersection: cooking.Convex_Clip_Intersection = result.intersections[int(cut)];
			actual: physics.Vector3 = intersection.position;
			testing.expect_value(t, intersection.edge, edge_id);
			testing.expect(t, abs(f64(actual.x) - expected[0]) <= result.tolerance);
			testing.expect(t, abs(f64(actual.y) - expected[1]) <= result.tolerance);
			testing.expect(t, abs(f64(actual.z) - expected[2]) <= result.tolerance);
			testing.expect(t, abs((n[0] * f64(actual.x) + n[1] * f64(actual.y) + n[2] * f64(actual.z) - plane.offset) / length) <= result.tolerance);
		}
	}
	for index: int = 0; index < len(seen); index += 1
	{
		testing.expect_value(t, seen[index], i32(2));
	}
}

@(test)
convex_plane_classification_shares_crossing_edges :: proc (t: ^testing.T)
{
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	topology_backing: [60]u64;
	topology: cooking.Convex_Clip_Topology;
	status: cooking.Convex_Clip_Status;
	topology, status = cooking.convex_clip_topology_prepare(&box.hull, topology_backing[:]);
	if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, len(topology.edges), 12);
	backing: [64]u64;
	workspace: cooking.Convex_Clip_Workspace;
	workspace, status = cooking.convex_clip_workspace_bind(backing[:], 8, 12, 12);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	planes: [9]cooking.Convex_Clip_Plane = {
		{normal={1, 0, 0}}, {normal={1, 1, 0}}, {normal={1, 1, 1}},
		{normal={1, 1, 1}, offset=1}, {normal={1, 0, 0}, offset=1},
		{normal={1, 0, 0}, offset=2}, {normal={1, 0, 0}, offset=-2},
		{normal={1, 1, 1}, offset=3}, {normal={0, 0, -3}},
	};
	crossings: [9]int = {4, 0, 6, 0, 0, 0, 0, 0, 4};
	on_plane: [9]int = {0, 4, 0, 3, 4, 0, 0, 1, 0};
	kinds: [9]cooking.Convex_Cut_Kind = {.Split, .Split, .Split, .Split, .Back, .Back, .Front, .Back, .Split};
	for index: int = 0; index < len(planes); index += 1
	{
		result: cooking.Convex_Clip_Result;
		result, status = cooking.convex_clip_prepare(&topology, planes[index], &workspace);
		if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			continue;
		}
		testing.expect_value(t, result.kind, kinds[index]);
		testing.expect_value(t, len(result.intersections), crossings[index]);
		count: int = 0;
		for vertex: int = 0; vertex < len(result.sides); vertex += 1
		{
			if result.sides[vertex] == .On_Plane
			{
				count += 1;
			}
		}
		testing.expect_value(t, count, on_plane[index]);
		clip_test_check_result(t, result, planes[index]);
	}
}

@(test)
convex_plane_scale_translation_and_numerical_boundaries :: proc (t: ^testing.T)
{
	scales: [5]f32 = {1e-15, 0.125, 1, 1024, 1e20};
	cases: int = 0;
	for scale_index: int = 0; scale_index < len(scales); scale_index += 1
	{
		scale: f32 = scales[scale_index];
		for translation: int = 0; translation < 2; translation += 1
		{
			shift: physics.Vector3 = {f32(translation) * 4 * scale, -f32(translation) * 8 * scale, f32(translation) * 2 * scale};
			box: Clip_Test_Box;
			clip_test_box_init(&box, {scale, scale, scale}, shift);
			topology_backing: [60]u64;
			topology: cooking.Convex_Clip_Topology;
			status: cooking.Convex_Clip_Status;
			topology, status = cooking.convex_clip_topology_prepare(&box.hull, topology_backing[:]);
			if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
			{
				continue;
			}
			backing: [64]u64;
			workspace: cooking.Convex_Clip_Workspace;
			workspace, status = cooking.convex_clip_workspace_bind(backing[:], 8, 12, 12);
			for nx: int = -1; nx <= 1; nx += 1
			{
				for ny: int = -1; ny <= 1; ny += 1
				{
					for nz: int = -1; nz <= 1; nz += 1
					{
						if nx == 0 && ny == 0 && nz == 0
						{
							continue;
						}
						for offset: int = -2; offset <= 2; offset += 1
						{
							plane: cooking.Convex_Clip_Plane = {
								normal={f32(nx), f32(ny), f32(nz)},
								offset=f64(nx) * f64(shift.x) + f64(ny) * f64(shift.y) + f64(nz) * f64(shift.z) + f64(offset) * f64(scale),
							};
							result: cooking.Convex_Clip_Result;
							result, status = cooking.convex_clip_prepare(&topology, plane, &workspace);
							if testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
							{
								clip_test_check_result(t, result, plane);
							}
							cases += 1;
						}
					}
				}
			}
		}
	}
	testing.expect_value(t, cases, 1300);
	// a near-coplanar slab is an explicit uncertain/non-cut, not fabricated halves
	box: Clip_Test_Box;
	clip_test_box_init(&box, {1, 1, 1e-8});
	topo_backing: [60]u64;
	topology: cooking.Convex_Clip_Topology;
	status: cooking.Convex_Clip_Status;
	topology, status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
	backing: [64]u64;
	workspace: cooking.Convex_Clip_Workspace;
	workspace, status = cooking.convex_clip_workspace_bind(backing[:], 8, 12, 12);
	result: cooking.Convex_Clip_Result;
	result, status = cooking.convex_clip_prepare(&topology, {normal={0, 0, 1}}, &workspace);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	testing.expect_value(t, result.kind, cooking.Convex_Cut_Kind.Coplanar);
	// a plane not representable by this translated f32 hull cannot silently
	// receive the much larger world-coordinate epsilon
	clip_test_box_init(&box, {1, 1, 1}, {8192, 0, 0});
	topology, status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
	result, status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}, offset=8192.3}, &workspace);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Numerical_Failure);
	testing.expect_value(t, result.kind, cooking.Convex_Cut_Kind.Unspecified);
	testing.expect_value(t, len(result.intersections), 0);
	result, status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}, offset=8192.5}, &workspace);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	testing.expect_value(t, len(result.intersections), 4);
}

@(test)
convex_plane_capacity_failures_publish_nothing_and_retry :: proc (t: ^testing.T)
{
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	topology_backing: [60]u64;
	topology: cooking.Convex_Clip_Topology;
	status: cooking.Convex_Clip_Status;
	topology, status = cooking.convex_clip_topology_prepare(&box.hull, topology_backing[:59]);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Capacity_Missing);
	testing.expect_value(t, topology.source, (^simulation.Convex_Hull)(nil));
	topology, status = cooking.convex_clip_topology_prepare(&box.hull, topology_backing[:]);
	if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
	{
		return;
	}
	before: [60]u64 = topology_backing;
	original_points: [1]wide.Vector3_Wide = box.points;
	for variant: int = 0; variant < 4; variant += 1
	{
		backing: [64]u64;
		vertex_capacity: int = 8;
		edge_capacity: int = 12;
		intersection_capacity: int = 4;
		if variant == 0
		{
			vertex_capacity = 7;
		}
		if variant == 1
		{
			edge_capacity = 11;
		}
		if variant == 2
		{
			intersection_capacity = 3;
		}
		workspace: cooking.Convex_Clip_Workspace;
		workspace, status = cooking.convex_clip_workspace_bind(backing[:], vertex_capacity, edge_capacity, intersection_capacity);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		if variant == 3
		{
			workspace.sides = workspace.sides[:7];
		}
		result: cooking.Convex_Clip_Result;
		result, status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}}, &workspace);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Capacity_Missing);
		testing.expect_value(t, result.kind, cooking.Convex_Cut_Kind.Unspecified);
		testing.expect_value(t, len(result.sides) + len(result.intersections) + len(result.edge_intersections), 0);
		workspace, status = cooking.convex_clip_workspace_bind(backing[:], 8, 12, 4);
		result, status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}}, &workspace);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		clip_test_check_result(t, result, {normal={1, 0, 0}});
		// zero intersection storage is sufficient for a true non-cut
		workspace, status = cooking.convex_clip_workspace_bind(backing[:], 8, 12, 0);
		result, status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}, offset=2}, &workspace);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		testing.expect_value(t, result.kind, cooking.Convex_Cut_Kind.Back);
	}
	testing.expect_value(t, topology_backing, before);
	testing.expect_value(t, box.points, original_points);
	layout: cooking.Convex_Clip_Layout;
	layout, status = cooking.convex_clip_storage_layout(8, 12, 4);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	testing.expect_value(t, layout.word_count * 8, 184);
	backing: [64]u64;
	_, status = cooking.convex_clip_workspace_bind(backing[:layout.word_count - 1], 8, 12, 4);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Capacity_Missing);
	_, status = cooking.convex_clip_storage_layout(-1, 0, 0);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Invalid_Argument);
	_, status = cooking.convex_clip_storage_layout(max(int), 0, 0);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Capacity_Missing);
	_, status = cooking.convex_clip_storage_layout(0, max(int), 0);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Capacity_Missing);
	_, status = cooking.convex_clip_storage_layout(0, 0, max(int));
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Capacity_Missing);
	_, status = cooking.convex_clip_topology_layout(max(int) - 1);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Capacity_Missing);
}

@(test)
convex_plane_invalid_inputs_are_rejected_at_ingestion :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 9; variant += 1
	{
		box: Clip_Test_Box;
		clip_test_box_init(&box);
		switch variant
		{
			case 0: box.starts[0] = 1;
			case 1: box.starts[1] = -1;
			case 2: box.starts[2] = 25;
			case 3: box.indices[3] = 8;
			case 4: box.indices[1] = box.indices[0];
			case 5: box.indices[0], box.indices[3] = box.indices[3], box.indices[0];
			case 6: box.points[0].x = simd.replace(box.points[0].x, 3, core_math.nan_f32());
			case 7: box.hull.points.length = 0;
			case 8: wide.vector3_wide_write_slot(&box.points[0], 1, wide.vector3_wide_read_slot(box.points[0], 0));
		}
		topo_backing: [60]u64;
		topology: cooking.Convex_Clip_Topology;
		status: cooking.Convex_Clip_Status;
		topology, status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Invalid_Hull);
		testing.expect_value(t, len(topology.edges), 0);
	}
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	topo_backing: [60]u64;
	topology: cooking.Convex_Clip_Topology;
	status: cooking.Convex_Clip_Status;
	topology, status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
	backing: [64]u64;
	workspace: cooking.Convex_Clip_Workspace;
	workspace, status = cooking.convex_clip_workspace_bind(backing[:], 8, 12, 12);
	planes: [6]cooking.Convex_Clip_Plane = {
		{}, {normal={core_math.nan_f32(), 0, 0}}, {normal={0, core_math.inf_f32(1), 0}},
		{normal={1, 0, 0}, offset=core_math.inf_f64(1)},
		{normal={1, 0, 0}, offset=core_math.nan_f64()},
		{normal={1e-30, 0, 0}, offset=core_math.F64_MAX},
	};
	for index: int = 0; index < len(planes); index += 1
	{
		result: cooking.Convex_Clip_Result;
		result, status = cooking.convex_clip_prepare(&topology, planes[index], &workspace);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Invalid_Plane);
		testing.expect_value(t, result.kind, cooking.Convex_Cut_Kind.Unspecified);
	}
	// unnormalized finite normals remain valid across the f32 normal range
	normals: [4]f32 = {1e-30, 1, 1e30, core_math.F32_MAX};
	for index: int = 0; index < len(normals); index += 1
	{
		plane: cooking.Convex_Clip_Plane = {normal={normals[index], 0, 0}};
		result: cooking.Convex_Clip_Result;
		result, status = cooking.convex_clip_prepare(&topology, plane, &workspace);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		clip_test_check_result(t, result, plane);
	}
}

@(test)
convex_plane_cooked_polygons_and_all_vertex_tails :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooking_context_destroy(&ctx);
	tail_mask: u32 = 0;
	for sides: int = 3; sides <= 10; sides += 1
	{
		points: [11]physics.Vector3;
		for index: int = 0; index < sides; index += 1
		{
			angle: f64 = 2 * core_math.PI * f64(index) / f64(sides);
			points[index] = {f32(core_math.cos(angle)), -1, f32(core_math.sin(angle))};
		}
		points[sides] = {0, 1, 0};
		hull: cooking.Cooked_Hull;
		cook_status: physics.Status;
		hull, cook_status = cooking.cook_hull(&ctx, points[:sides + 1]);
		if !testing.expect_value(t, cook_status, physics.Status.Ok)
		{
			continue;
		}
		last: int = int(hull.hull.points.length) - 1;
		for slot: int = int(hull.hull.point_count) & 7; slot != 0 && slot < 8; slot += 1
		{
			wide.vector3_wide_write_slot(&hull.hull.points.memory[last], slot, {core_math.nan_f32(), core_math.inf_f32(1), core_math.inf_f32(-1)});
		}
		topo_backing: [256]u64;
		topology: cooking.Convex_Clip_Topology;
		status: cooking.Convex_Clip_Status;
		topology, status = cooking.convex_clip_topology_prepare(&hull.hull, topo_backing[:]);
		if testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			backing: [256]u64;
			workspace: cooking.Convex_Clip_Workspace;
			workspace, status = cooking.convex_clip_workspace_bind(backing[:], int(hull.hull.point_count), len(topology.edges), len(topology.edges));
			testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
			result: cooking.Convex_Clip_Result;
			plane: cooking.Convex_Clip_Plane = {normal={0, 1, 0}};
			result, status = cooking.convex_clip_prepare(&topology, plane, &workspace);
			if testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
			{
				testing.expect_value(t, result.kind, cooking.Convex_Cut_Kind.Split);
				testing.expect_value(t, len(result.intersections), sides);
				clip_test_check_result(t, result, plane);
			}
			tail_mask |= u32(1) << uint(hull.hull.point_count & 7);
		}
		testing.expect_value(t, cooking.cooked_hull_destroy(&hull), physics.Status.Ok);
	}
	testing.expect_value(t, tail_mask, u32(255));
}

@(test)
convex_plane_preserves_large_source_ids :: proc (t: ^testing.T)
{
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	count: int = 65544;
	points: []wide.Vector3_Wide = make([]wide.Vector3_Wide, count / 8);
	defer delete(points);
	points[len(points) - 1] = box.points[0];
	for index: int = 0; index < len(box.indices); index += 1
	{
		box.indices[index] += i32(count - 8);
	}
	box.hull.points = {memory=raw_data(points), length=i32(len(points))};
	box.hull.point_count = i32(count);
	topo_backing: [60]u64;
	topology: cooking.Convex_Clip_Topology;
	status: cooking.Convex_Clip_Status;
	topology, status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
	if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
	{
		return;
	}
	layout: cooking.Convex_Clip_Layout;
	layout, status = cooking.convex_clip_storage_layout(count, 12, 4);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	backing: []u64 = make([]u64, layout.word_count);
	defer delete(backing);
	workspace: cooking.Convex_Clip_Workspace;
	workspace, status = cooking.convex_clip_workspace_bind(backing, count, 12, 4);
	result: cooking.Convex_Clip_Result;
	result, status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}}, &workspace);
	if testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
	{
		testing.expect_value(t, len(result.intersections), 4);
		for index: int = 0; index < len(topology.edges); index += 1
		{
			testing.expect(t, topology.edges[index].a >= 65536 && topology.edges[index].b >= 65536);
		}
		clip_test_check_result(t, result, {normal={1, 0, 0}});
	}
}

Clip_Test_Allocation_Probe :: struct
{
	requests: int,
}

clip_test_reject_allocator :: proc (
	data: rawptr, mode: mem.Allocator_Mode, size, alignment: int,
	old_memory: rawptr, old_size: int,
	location: runtime.Source_Code_Location = #caller_location,
) -> ([]byte, mem.Allocator_Error)
{
	if mode == .Alloc || mode == .Alloc_Non_Zeroed || mode == .Resize || mode == .Resize_Non_Zeroed
	{
		probe: ^Clip_Test_Allocation_Probe = (^Clip_Test_Allocation_Probe)(data);
		probe.requests += 1;
		return nil, .Out_Of_Memory;
	}
	return nil, .None;
}

clip_test_reserved_run :: proc (probe: ^Clip_Test_Allocation_Probe) -> cooking.Convex_Clip_Status
{
	context.allocator = {procedure=clip_test_reject_allocator, data=probe};
	context.temp_allocator = context.allocator;
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	topo_backing: [60]u64;
	topology: cooking.Convex_Clip_Topology;
	status: cooking.Convex_Clip_Status;
	topology, status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
	if status != .Ok
	{
		return status;
	}
	backing: [64]u64;
	workspace: cooking.Convex_Clip_Workspace;
	workspace, status = cooking.convex_clip_workspace_bind(backing[:], 8, 12, 6);
	if status != .Ok
	{
		return status;
	}
	for repeat: int = 0; repeat < 1024; repeat += 1
	{
		result: cooking.Convex_Clip_Result;
		result, status = cooking.convex_clip_prepare(&topology, {normal={1, 1, 1}}, &workspace);
		if status != .Ok || len(result.intersections) != 6
		{
			return .Numerical_Failure;
		}
		workspace.intersections = workspace.intersections[:5];
		result, status = cooking.convex_clip_prepare(&topology, {normal={1, 1, 1}}, &workspace);
		if status != .Capacity_Missing || result.kind != .Unspecified
		{
			return .Numerical_Failure;
		}
		workspace, status = cooking.convex_clip_workspace_bind(backing[:], 8, 12, 6);
	}
	return .Ok;
}

@(test)
convex_plane_reserved_prepare_and_rejection_allocate_nothing :: proc (t: ^testing.T)
{
	probe: Clip_Test_Allocation_Probe;
	testing.expect_value(t, clip_test_reserved_run(&probe), cooking.Convex_Clip_Status.Ok);
	testing.expect_value(t, probe.requests, 0);
}

Clip_Test_Job :: struct
{
	topology: ^cooking.Convex_Clip_Topology,
	failures, completed: int,
}

clip_test_worker :: proc (data: rawptr)
{
	job: ^Clip_Test_Job = (^Clip_Test_Job)(data);
	backing: [64]u64;
	workspace: cooking.Convex_Clip_Workspace;
	status: cooking.Convex_Clip_Status;
	workspace, status = cooking.convex_clip_workspace_bind(backing[:], 8, 12, 6);
	if status != .Ok
	{
		job.failures += 1;
		return;
	}
	for iteration: int = 0; iteration < 2048; iteration += 1
	{
		result: cooking.Convex_Clip_Result;
		result, status = cooking.convex_clip_prepare(job.topology, {normal={1, 1, 1}}, &workspace);
		if status != .Ok || result.kind != .Split || len(result.intersections) != 6
		{
			job.failures += 1;
			return;
		}
		for index: int = 0; index < len(result.intersections); index += 1
		{
			point: physics.Vector3 = result.intersections[index].position;
			if abs(point.x + point.y + point.z) > 0.000001
			{
				job.failures += 1;
			}
		}
		job.completed += 1;
	}
}

@(test)
convex_plane_shared_topology_parallel_cuts_have_separate_outputs :: proc (t: ^testing.T)
{
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	topo_backing: [60]u64;
	topology: cooking.Convex_Clip_Topology;
	status: cooking.Convex_Clip_Status;
	topology, status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
	if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
	{
		return;
	}
	before: [60]u64 = topo_backing;
	jobs: [4]Clip_Test_Job;
	workers: [4]^thread.Thread;
	started: int = 0;
	for index: int = 0; index < 4; index += 1
	{
		jobs[index].topology = &topology;
		workers[index] = thread.create_and_start_with_data(&jobs[index], clip_test_worker);
		if !testing.expect(t, workers[index] != nil)
		{
			break;
		}
		started += 1;
	}
	for index: int = 0; index < started; index += 1
	{
		thread.join(workers[index]);
		thread.destroy(workers[index]);
		testing.expect_value(t, jobs[index].failures, 0);
		testing.expect_value(t, jobs[index].completed, 2048);
	}
	testing.expect_value(t, topo_backing, before);
}

@(test)
convex_plane_extreme_endpoints_and_subnormal_representability :: proc (t: ^testing.T)
{
	tiny: f32 = transmute(f32)u32(1);
	sizes: [4]f32 = {core_math.F32_MAX, core_math.F32_MAX * 0.5, 1e-35, tiny};
	for index: int = 0; index < len(sizes); index += 1
	{
		box: Clip_Test_Box;
		clip_test_box_init(&box, {sizes[index], sizes[index], sizes[index]});
		topo_backing: [60]u64;
		topology: cooking.Convex_Clip_Topology;
		status: cooking.Convex_Clip_Status;
		topology, status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
		if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			continue;
		}
		backing: [64]u64;
		workspace: cooking.Convex_Clip_Workspace;
		workspace, status = cooking.convex_clip_workspace_bind(backing[:], 8, 12, 6);
		result: cooking.Convex_Clip_Result;
		result, status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}}, &workspace);
		if testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			testing.expect_value(t, len(result.intersections), 4);
			for cut: int = 0; cut < len(result.intersections); cut += 1
			{
				testing.expect_value(t, result.intersections[cut].position.x, f32(0));
				testing.expect_value(t, abs(result.intersections[cut].position.y), sizes[index]);
				testing.expect_value(t, abs(result.intersections[cut].position.z), sizes[index]);
			}
		}
		if index == 3
		{
			// there is no f32 halfway between zero and the smallest subnormal
			result, status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}, offset=f64(tiny) * 0.5}, &workspace);
			testing.expect_value(t, status, cooking.Convex_Clip_Status.Numerical_Failure);
			testing.expect_value(t, result.kind, cooking.Convex_Cut_Kind.Unspecified);
		}
	}
}

// D22 behavioral oracles use independent edge pairing, vertex-average tetrahedra
// and raw-plane support extrema. they do not call the emitter's measurement code
Clip_Halves_Test_Fixture :: struct
{
	box: Clip_Test_Box,
	topology_backing: [60]u64,
	cut_backing: [64]u64,
	halves_backing: [256]u64,
	topology: cooking.Convex_Clip_Topology,
	cut_workspace: cooking.Convex_Clip_Workspace,
	halves_workspace: cooking.Convex_Clip_Halves_Workspace,
}

clip_halves_test_init :: proc (
	fixture: ^Clip_Halves_Test_Fixture, size: physics.Vector3 = {1, 1, 1}, offset: physics.Vector3 = {},
) -> cooking.Convex_Clip_Status
{
	clip_test_box_init(&fixture.box, size, offset);
	status: cooking.Convex_Clip_Status;
	fixture.topology, status = cooking.convex_clip_topology_prepare(&fixture.box.hull, fixture.topology_backing[:]);
	if status != .Ok
	{
		return status;
	}
	fixture.cut_workspace, status = cooking.convex_clip_workspace_bind(fixture.cut_backing[:], 8, 12, 12);
	if status != .Ok
	{
		return status;
	}
	fixture.halves_workspace, status = cooking.convex_clip_halves_bind(fixture.halves_backing[:], 20, 7, 80);
	return status;
}

clip_halves_test_volume :: proc (polytope: cooking.Convex_Clip_Polytope) -> f64
{
	center: [3]f64;
	for vertex_index: int = 0; vertex_index < len(polytope.vertices); vertex_index += 1
	{
		vertex: cooking.Convex_Clip_Vertex = polytope.vertices[vertex_index];
		center += [3]f64{f64(vertex.position.x), f64(vertex.position.y), f64(vertex.position.z)};
	}
	center /= f64(len(polytope.vertices));
	volume6: f64 = 0;
	for face_index: int = 0; face_index < len(polytope.faces); face_index += 1
	{
		face: cooking.Convex_Clip_Face = polytope.faces[face_index];
		p: physics.Vector3 = polytope.vertices[int(polytope.indices[int(face.start)])].position;
		a: [3]f64 = {f64(p.x) - center[0], f64(p.y) - center[1], f64(p.z) - center[2]};
		for index: int = 1; index + 1 < int(face.count); index += 1
		{
			q: physics.Vector3 = polytope.vertices[int(polytope.indices[int(face.start) + index])].position;
			r: physics.Vector3 = polytope.vertices[int(polytope.indices[int(face.start) + index + 1])].position;
			b: [3]f64 = {f64(q.x) - center[0], f64(q.y) - center[1], f64(q.z) - center[2]};
			c: [3]f64 = {f64(r.x) - center[0], f64(r.y) - center[1], f64(r.z) - center[2]};
			volume6 += a[0] * (b[1] * c[2] - b[2] * c[1]) +
				a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
		}
	}
	return volume6 / 6;
}

clip_halves_test_check :: proc (
	t: ^testing.T, halves: cooking.Convex_Clip_Halves, cut: cooking.Convex_Clip_Result, plane_id: u64,
)
{
	polytopes: [2]cooking.Convex_Clip_Polytope = {halves.front, halves.back};
	for half: int = 0; half < 2; half += 1
	{
		polytope: cooking.Convex_Clip_Polytope = polytopes[half];
		used: []u8 = make([]u8, len(polytope.vertices));
		defer delete(used);
		edges: [][2]i32 = make([][2]i32, len(polytope.indices));
		defer delete(edges);
		position: int = 0;
		cap_count: int = 0;
		for face_index: int = 0; face_index < len(polytope.faces); face_index += 1
		{
			face: cooking.Convex_Clip_Face = polytope.faces[face_index];
			testing.expect_value(t, int(face.start), position);
			testing.expect(t, face.count >= 3);
			if face.source_face == -1
			{
				cap_count += 1;
				testing.expect_value(t, face.cut_plane_id, plane_id);
			}
			else
			{
				testing.expect(t, face.source_face >= 0 && face.source_face < cut.topology.source.face_start_indices.length);
				testing.expect_value(t, face.cut_plane_id, u64(0));
			}
			for index: int = 0; index < int(face.count); index += 1
			{
				next: int = (index + 1) % int(face.count);
				a: i32 = polytope.indices[int(face.start) + index];
				b: i32 = polytope.indices[int(face.start) + next];
				if !testing.expect(t, a >= 0 && b >= 0 && int(a) < len(used) && int(b) < len(used))
				{
					return;
				}
				testing.expect(t, a != b);
				used[int(a)] = 1;
				edges[position] = {a, b};
				position += 1;
			}
		}
		testing.expect_value(t, cap_count, 1);
		for a: int = 0; a < len(edges); a += 1
		{
			twins: int = 0;
			for b: int = 0; b < len(edges); b += 1
			{
				if edges[a][0] == edges[b][1] && edges[a][1] == edges[b][0]
				{
					twins += 1;
				}
			}
			testing.expect_value(t, twins, 1);
		}
		used_count: int = 0;
		for index: int = 0; index < len(used); index += 1
		{
			used_count += int(used[index]);
		}
		testing.expect_value(t, used_count - len(edges) / 2 + len(polytope.faces), 2);
		for vertex_index: int = 0; vertex_index < len(polytope.vertices); vertex_index += 1
		{
			vertex: cooking.Convex_Clip_Vertex = polytope.vertices[vertex_index];
			point: physics.Vector3 = vertex.position;
			value: [3]f64 = {f64(point.x) - cut.topology.origin[0], f64(point.y) - cut.topology.origin[1], f64(point.z) - cut.topology.origin[2]};
			distance: f64 = value[0] * cut.normal[0] + value[1] * cut.normal[1] + value[2] * cut.normal[2] - cut.local_offset;
			testing.expect(t, distance * f64(1 - 2 * half) >= -cut.tolerance);
		}
		volume: f64 = clip_halves_test_volume(polytope);
		testing.expect(t, volume > 0);
		testing.expect(t, abs(volume - polytope.volume) <= max(abs(volume), abs(polytope.volume)) * 1e-9);
	}
	// match canonical cap edges in the opposite direction, independent of cyclic start
	front_cap: cooking.Convex_Clip_Face = halves.front.faces[len(halves.front.faces) - 1];
	back_cap: cooking.Convex_Clip_Face = halves.back.faces[len(halves.back.faces) - 1];
	testing.expect_value(t, front_cap.count, back_cap.count);
	for edge: int = 0; edge < int(front_cap.count); edge += 1
	{
		a: cooking.Convex_Clip_Vertex = halves.front.vertices[int(halves.front.indices[int(front_cap.start) + edge])];
		b: cooking.Convex_Clip_Vertex = halves.front.vertices[int(halves.front.indices[int(front_cap.start) + (edge + 1) % int(front_cap.count)])];
		matches: int = 0;
		for other: int = 0; other < int(back_cap.count); other += 1
		{
			c: cooking.Convex_Clip_Vertex = halves.back.vertices[int(halves.back.indices[int(back_cap.start) + other])];
			d: cooking.Convex_Clip_Vertex = halves.back.vertices[int(halves.back.indices[int(back_cap.start) + (other + 1) % int(back_cap.count)])];
			if a.source_id == d.source_id && b.source_id == c.source_id
			{
				matches += 1;
				testing.expect_value(t, transmute([3]u32)a.position, transmute([3]u32)d.position);
				testing.expect_value(t, transmute([3]u32)b.position, transmute([3]u32)c.position);
			}
		}
		testing.expect_value(t, matches, 1);
	}
	testing.expect(t, abs(halves.front.volume + halves.back.volume - halves.source_volume) <= halves.volume_error_bound);
}

@(test)
clipped_halves_are_closed_and_conserve_volume :: proc (t: ^testing.T)
{
	fixture: Clip_Halves_Test_Fixture;
	if !testing.expect_value(t, clip_halves_test_init(&fixture), cooking.Convex_Clip_Status.Ok)
	{
		return;
	}
	planes: [9]cooking.Convex_Clip_Plane = {
		{normal={1, 0, 0}}, {normal={1, 1, 0}}, {normal={1, 1, 1}},
		{normal={1, 1, 1}, offset=1}, {normal={1, 0, 0}, offset=0.25},
		{normal={0, 0, -3}, offset=0.75}, {normal={1, 0, 0}, offset=1},
		{normal={1, 0, 0}, offset=2}, {normal={1, 0, 0}, offset=-2},
	};
	before_topology: [60]u64 = fixture.topology_backing;
	before_points: [1]wide.Vector3_Wide = fixture.box.points;
	for index: int = 0; index < len(planes); index += 1
	{
		cut: cooking.Convex_Clip_Result;
		halves: cooking.Convex_Clip_Halves;
		status: cooking.Convex_Clip_Status;
		cut, status = cooking.convex_clip_prepare(&fixture.topology, planes[index], &fixture.cut_workspace);
		if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			continue;
		}
		halves, status = cooking.convex_clip_halves_prepare(&cut, max(u64), &fixture.halves_workspace);
		if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			continue;
		}
		testing.expect_value(t, halves.kind, cut.kind);
		if cut.kind == .Split
		{
			clip_halves_test_check(t, halves, cut, max(u64));
			testing.expect(t, abs(halves.source_volume - 8) < 1e-12);
			if index == 4
			{
				testing.expect(t, abs(halves.front.volume - 3) < 1e-12);
				testing.expect(t, abs(halves.back.volume - 5) < 1e-12);
			}
		}
		else
		{
			testing.expect_value(t, len(halves.front.vertices) + len(halves.back.vertices), 0);
		}
	}
	testing.expect_value(t, fixture.topology_backing, before_topology);
	testing.expect_value(t, transmute([24]f32)fixture.box.points, transmute([24]f32)before_points);
}

clip_halves_test_support_oracle :: proc (
	t: ^testing.T, halves: cooking.Convex_Clip_Halves, cut: cooking.Convex_Clip_Result,
	plane: cooking.Convex_Clip_Plane,
)
{
	source: ^simulation.Convex_Hull = cut.topology.source;
	n: [3]f64 = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
	for dx: int = -1; dx <= 1; dx += 1
	{
		for dy: int = -1; dy <= 1; dy += 1
		{
			for dz: int = -1; dz <= 1; dz += 1
			{
				if dx == 0 && dy == 0 && dz == 0
				{
					continue;
				}
				d: [3]f64 = {f64(dx), f64(dy), f64(dz)};
				expected: [2]f64 = {-core_math.F64_MAX, -core_math.F64_MAX};
				for index: int = 0; index < int(source.point_count); index += 1
				{
					p: physics.Vector3 = simulation.convex_hull_get_point(source, index);
					distance: f64 = f64(p.x) * n[0] + f64(p.y) * n[1] + f64(p.z) * n[2] - plane.offset;
					value: f64 = d[0] * (f64(p.x) - cut.topology.origin[0]) + d[1] * (f64(p.y) - cut.topology.origin[1]) + d[2] * (f64(p.z) - cut.topology.origin[2]);
					if distance >= 0
					{
						expected[0] = max(expected[0], value);
					}
					if distance <= 0
					{
						expected[1] = max(expected[1], value);
					}
				}
				// enumerate original face edges independently of D21's edge table
				for face: int = 0; face < int(source.face_start_indices.length); face += 1
				{
					start: int = int(source.face_start_indices.memory[face]);
					end: int = int(source.face_vertex_indices.length);
					if face + 1 < int(source.face_start_indices.length)
					{
						end = int(source.face_start_indices.memory[face + 1]);
					}
					for index: int = start; index < end; index += 1
					{
						next: int = start + (index - start + 1) % (end - start);
						a: physics.Vector3 = simulation.convex_hull_get_point(source, int(source.face_vertex_indices.memory[index]));
						b: physics.Vector3 = simulation.convex_hull_get_point(source, int(source.face_vertex_indices.memory[next]));
						da: f64 = f64(a.x) * n[0] + f64(a.y) * n[1] + f64(a.z) * n[2] - plane.offset;
						db: f64 = f64(b.x) * n[0] + f64(b.y) * n[1] + f64(b.z) * n[2] - plane.offset;
						if (da < 0 && db > 0) || (da > 0 && db < 0)
						{
							p: [3]f64 = {
								(f64(b.x) * da - f64(a.x) * db) / (da - db),
								(f64(b.y) * da - f64(a.y) * db) / (da - db),
								(f64(b.z) * da - f64(a.z) * db) / (da - db),
							};
							value: f64 = d[0] * (p[0] - cut.topology.origin[0]) + d[1] * (p[1] - cut.topology.origin[1]) + d[2] * (p[2] - cut.topology.origin[2]);
							expected[0] = max(expected[0], value);
							expected[1] = max(expected[1], value);
						}
					}
				}
				polytopes: [2]cooking.Convex_Clip_Polytope = {halves.front, halves.back};
				for half: int = 0; half < 2; half += 1
				{
					actual: f64 = -core_math.F64_MAX;
					for index: int = 0; index < len(polytopes[half].vertices); index += 1
					{
						p: physics.Vector3 = polytopes[half].vertices[index].position;
						value: f64 = d[0] * (f64(p.x) - cut.topology.origin[0]) + d[1] * (f64(p.y) - cut.topology.origin[1]) + d[2] * (f64(p.z) - cut.topology.origin[2]);
						actual = max(actual, value);
					}
					testing.expect(t, abs(actual - expected[half]) <= 8 * cut.tolerance * f64(abs(dx) + abs(dy) + abs(dz)));
				}
			}
		}
	}
}

@(test)
clipped_halves_scale_translation_and_direction_matrix :: proc (t: ^testing.T)
{
	scales: [5]f32 = {1e-15, 0.125, 1, 1024, 1e20};
	completed: int = 0;
	for scale_index: int = 0; scale_index < len(scales); scale_index += 1
	{
		scale: f32 = scales[scale_index];
		for translated: int = 0; translated < 2; translated += 1
		{
			shift: physics.Vector3 = {f32(translated) * 4 * scale, -f32(translated) * 8 * scale, f32(translated) * 2 * scale};
			fixture: Clip_Halves_Test_Fixture;
			if !testing.expect_value(t, clip_halves_test_init(&fixture, {scale, scale, scale}, shift), cooking.Convex_Clip_Status.Ok)
			{
				continue;
			}
			for nx: int = -1; nx <= 1; nx += 1
			{
				for ny: int = -1; ny <= 1; ny += 1
				{
					for nz: int = -1; nz <= 1; nz += 1
					{
						if nx == 0 && ny == 0 && nz == 0
						{
							continue;
						}
						for bias: int = -1; bias <= 1; bias += 1
						{
							plane: cooking.Convex_Clip_Plane = {
								normal={f32(nx), f32(ny), f32(nz)},
								offset=f64(nx) * f64(shift.x) + f64(ny) * f64(shift.y) + f64(nz) * f64(shift.z) + f64(bias) * 0.37 * f64(scale),
							};
							cut: cooking.Convex_Clip_Result;
							halves: cooking.Convex_Clip_Halves;
							status: cooking.Convex_Clip_Status;
							cut, status = cooking.convex_clip_prepare(&fixture.topology, plane, &fixture.cut_workspace);
							if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
							{
								continue;
							}
							halves, status = cooking.convex_clip_halves_prepare(&cut, 41022, &fixture.halves_workspace);
							if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
							{
								continue;
							}
							clip_halves_test_check(t, halves, cut, 41022);
							clip_halves_test_support_oracle(t, halves, cut, plane);
							testing.expect(t, abs(halves.source_volume / (8 * f64(scale) * f64(scale) * f64(scale)) - 1) < 2e-6);
							completed += 1;
						}
					}
				}
			}
		}
	}
	testing.expect_value(t, completed, 780);
}

@(test)
clipped_halves_capacity_exhaustion_is_pair_atomic :: proc (t: ^testing.T)
{
	fixture: Clip_Halves_Test_Fixture;
	testing.expect_value(t, clip_halves_test_init(&fixture), cooking.Convex_Clip_Status.Ok);
	cut: cooking.Convex_Clip_Result;
	halves: cooking.Convex_Clip_Halves;
	status: cooking.Convex_Clip_Status;
	cut, status = cooking.convex_clip_prepare(&fixture.topology, {normal={1, 1, 1}}, &fixture.cut_workspace);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	halves, status = cooking.convex_clip_halves_prepare(&cut, 1, &fixture.halves_workspace);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	counts: [2][2]int = {{len(halves.front.faces), len(halves.front.indices)}, {len(halves.back.faces), len(halves.back.indices)}};
	before_cut: [64]u64 = fixture.cut_backing;
	for half: int = 0; half < 2; half += 1
	{
		for column: int = 0; column < 5; column += 1
		{
			short: cooking.Convex_Clip_Halves_Workspace = fixture.halves_workspace;
			switch column
			{
				case 0:
				short.vertices[half] = short.vertices[half][:13];
				case 1:
				short.remap[half] = short.remap[half][:13];
				case 2:
				short.cap_next[half] = short.cap_next[half][:13];
				case 3:
				short.faces[half] = short.faces[half][:counts[half][0] - 1];
				case 4:
				short.indices[half] = short.indices[half][:counts[half][1] - 1];
			}
			halves, status = cooking.convex_clip_halves_prepare(&cut, 1, &short);
			testing.expect_value(t, status, cooking.Convex_Clip_Status.Capacity_Missing);
			testing.expect_value(t, halves.kind, cooking.Convex_Cut_Kind.Unspecified);
			testing.expect_value(t, len(halves.front.vertices) + len(halves.back.vertices), 0);
			halves, status = cooking.convex_clip_halves_prepare(&cut, 1, &fixture.halves_workspace);
			testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
			clip_halves_test_check(t, halves, cut, 1);
		}
	}
	testing.expect_value(t, before_cut, fixture.cut_backing);
	layout: cooking.Convex_Clip_Halves_Layout;
	layout, status = cooking.convex_clip_halves_layout(20, 7, 80);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	short: cooking.Convex_Clip_Halves_Workspace;
	short, status = cooking.convex_clip_halves_bind(fixture.halves_backing[:layout.word_count - 1], 20, 7, 80);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Capacity_Missing);
	testing.expect_value(t, len(short.vertices[0]), 0);
	bad: [6][3]int = {{-1, 1, 1}, {1, -1, 1}, {1, 1, -1}, {max(int), 1, 1}, {1, max(int), 1}, {1, 1, max(int)}};
	for index: int = 0; index < len(bad); index += 1
	{
		layout, status = cooking.convex_clip_halves_layout(bad[index][0], bad[index][1], bad[index][2]);
		expected: cooking.Convex_Clip_Status = .Capacity_Missing;
		if index < 3
		{
			expected = .Invalid_Argument;
		}
		testing.expect_value(t, status, expected);
	}
	empty: cooking.Convex_Clip_Result;
	halves, status = cooking.convex_clip_halves_prepare(&empty, 1, &fixture.halves_workspace);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Invalid_Argument);
	halves, status = cooking.convex_clip_halves_prepare(nil, 1, &fixture.halves_workspace);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Invalid_Argument);
}

@(test)
clipped_halves_near_tangent_thin_and_extreme_geometry :: proc (t: ^testing.T)
{
	// this cap from a recursively clipped hull fits the parent-scale plane
	// tolerance, but exceeds the admitted plane error of its own small half
	positions: [9]physics.Vector3 = {
		{0.07746544, 0.124653876, 0.060209926}, {0.07746598, 0.12465391, 0.060210083},
		{0.089442834, 0.11769292, 0.05538097}, {0.077466905, 0.124653384, 0.060209624},
		{0.08356192, 0.103103936, 0.037385996}, {0.077465855, 0.12465293, 0.060208846},
		{0.077465504, 0.124653704, 0.060210336}, {0.0774655, 0.12465295, 0.060210627},
		{0.07788695, 0.09391638, 0.06851722},
	};
	vertices: [9]cooking.Convex_Clip_Vertex;
	for p, i in positions
	{
		vertices[i] = {p, i32(i)};
	}
	rings: [28]i32 = {4, 2, 8, 2, 4, 5, 3, 3, 5, 0, 1, 6, 1, 0, 1, 6, 7, 1, 7, 8, 2, 3, 0, 5, 4, 8, 7, 6};
	faces: [7]cooking.Convex_Clip_Face = {{0, 3, 0, 0}, {3, 4, 1, 0}, {7, 4, 2, 0}, {11, 3, 3, 0}, {14, 3, 4, 0}, {17, 5, 5, 0}, {22, 6, -1, 1}};
	small: cooking.Convex_Clip_Polytope = {vertices=vertices[:], faces=faces[:], indices=rings[:]};
	parent: cooking.Convex_Clip_Topology = {scale=0.5};
	producing: cooking.Convex_Clip_Result = {topology=&parent, normal={1, 0, 0}};
	_, old_admission := cooking.convex_clip_polytope_measure(&small, &producing, .Front);
	half_admission := cooking.cooked_cut_cap_precision(&small);
	testing.expect_value(t, old_admission, cooking.Convex_Clip_Status.Ok);
	testing.expect_value(t, half_admission, cooking.Convex_Clip_Status.Numerical_Failure);

	sizes: [7]physics.Vector3 = {
		{1, 1, 1}, {1, 1, 1e-4}, {1, 1, 1e-8}, {1e-35, 1e-35, 1e-35},
		{core_math.F32_MAX, core_math.F32_MAX, core_math.F32_MAX},
		{transmute(f32)u32(1), transmute(f32)u32(1), transmute(f32)u32(1)}, {2, 3, 5},
	};
	for index: int = 0; index < len(sizes); index += 1
	{
		fixture: Clip_Halves_Test_Fixture;
		testing.expect_value(t, clip_halves_test_init(&fixture, sizes[index]), cooking.Convex_Clip_Status.Ok);
		cut: cooking.Convex_Clip_Result;
		halves: cooking.Convex_Clip_Halves;
		status: cooking.Convex_Clip_Status;
		cut, status = cooking.convex_clip_prepare(&fixture.topology, {normal={1, 0, 0}}, &fixture.cut_workspace);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		halves, status = cooking.convex_clip_halves_prepare(&cut, 77, &fixture.halves_workspace);
		if testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			clip_halves_test_check(t, halves, cut, 77);
			expected: f64 = 4 * f64(sizes[index].x) * f64(sizes[index].y) * f64(sizes[index].z);
			testing.expect(t, abs(halves.front.volume / expected - 1) < 1e-12);
			testing.expect(t, abs(halves.back.volume / expected - 1) < 1e-12);
		}
	}
	fixture: Clip_Halves_Test_Fixture;
	testing.expect_value(t, clip_halves_test_init(&fixture), cooking.Convex_Clip_Status.Ok);
	planes: [4]cooking.Convex_Clip_Plane = {
		{normal={1, 0, 0}, offset=1 - 1e-5}, {normal={1, 1, 1}, offset=3 - 1e-4},
		{normal={1, 0, 0}, offset=1 - 1e-6}, {normal={1, 1, 0}, offset=2 - 1e-4},
	};
	for index: int = 0; index < len(planes); index += 1
	{
		cut: cooking.Convex_Clip_Result;
		halves: cooking.Convex_Clip_Halves;
		status: cooking.Convex_Clip_Status;
		cut, status = cooking.convex_clip_prepare(&fixture.topology, planes[index], &fixture.cut_workspace);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		halves, status = cooking.convex_clip_halves_prepare(&cut, 79, &fixture.halves_workspace);
		if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			continue;
		}
		if index == 2
		{
			testing.expect_value(t, halves.kind, cooking.Convex_Cut_Kind.Back);
			testing.expect_value(t, len(halves.front.vertices), 0);
		}
		else
		{
			clip_halves_test_check(t, halves, cut, 79);
			clip_halves_test_support_oracle(t, halves, cut, planes[index]);
			expected: f64 = 4e-5;
			if index == 1
			{
				expected = 1e-12 / 6;
			}
			else if index == 3
			{
				expected = 1e-8;
			}
			testing.expect(t, abs(halves.front.volume / expected - 1) < 0.002);
		}
	}
}

@(test)
clipped_halves_cooked_faces_oblique_planes_and_simd_tails :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooking_context_destroy(&ctx);
	tail_mask: u32 = 0;
	for sides: int = 3; sides <= 18; sides += 1
	{
		for shape: int = 0; shape < 2; shape += 1
		{
			points: [36]physics.Vector3;
			for index: int = 0; index < sides; index += 1
			{
				angle: f64 = 2 * core_math.PI * f64(index) / f64(sides);
				points[index] = {f32(core_math.cos(angle)), -1, f32(core_math.sin(angle))};
				points[index + sides] = {points[index].x, 1, points[index].z};
			}
			count: int = sides * 2;
			if shape == 0
			{
				points[sides] = {0, 1, 0};
				count = sides + 1;
			}
			hull: cooking.Cooked_Hull;
			cook_status: physics.Status;
			hull, cook_status = cooking.cook_hull(&ctx, points[:count]);
			if !testing.expect_value(t, cook_status, physics.Status.Ok)
			{
				continue;
			}
			last: int = int(hull.hull.points.length) - 1;
			for slot: int = int(hull.hull.point_count) & 7; slot != 0 && slot < 8; slot += 1
			{
				wide.vector3_wide_write_slot(&hull.hull.points.memory[last], slot, {core_math.nan_f32(), core_math.inf_f32(1), core_math.inf_f32(-1)});
			}
			topo_backing: [512]u64;
			topology: cooking.Convex_Clip_Topology;
			status: cooking.Convex_Clip_Status;
			topology, status = cooking.convex_clip_topology_prepare(&hull.hull, topo_backing[:]);
			if testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
			{
				cut_backing: [512]u64;
				cut_workspace: cooking.Convex_Clip_Workspace;
				cut_workspace, status = cooking.convex_clip_workspace_bind(cut_backing[:], int(hull.hull.point_count), len(topology.edges), len(topology.edges));
				testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
				halves_backing: [1024]u64;
				halves_workspace: cooking.Convex_Clip_Halves_Workspace;
				halves_workspace, status = cooking.convex_clip_halves_bind(halves_backing[:], 100, 24, 256);
				testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
				planes: [3]cooking.Convex_Clip_Plane = {{normal={0, 1, 0}}, {normal={0.31, 0.93, -0.57}, offset=0.11}, {normal={-0.811, 0.193, 0.331}, offset=-0.183}};
				for plane: int = 0; plane < len(planes); plane += 1
				{
					cut: cooking.Convex_Clip_Result;
					halves: cooking.Convex_Clip_Halves;
					cut, status = cooking.convex_clip_prepare(&topology, planes[plane], &cut_workspace);
					testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
					halves, status = cooking.convex_clip_halves_prepare(&cut, 999, &halves_workspace);
					if testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
					{
						clip_halves_test_check(t, halves, cut, 999);
						clip_halves_test_support_oracle(t, halves, cut, planes[plane]);
						if plane == 0
						{
							testing.expect_value(t, halves.front.faces[len(halves.front.faces) - 1].count, i32(sides));
						}
					}
				}
				tail_mask |= u32(1) << uint(hull.hull.point_count & 7);
			}
			testing.expect_value(t, cooking.cooked_hull_destroy(&hull), physics.Status.Ok);
		}
	}
	testing.expect_value(t, tail_mask, u32(255));
}

@(test)
clipped_halves_preserve_support_points_and_high_provenance_ids :: proc (t: ^testing.T)
{
	for large: int = 0; large < 2; large += 1
	{
		box: Clip_Test_Box;
		clip_test_box_init(&box);
		count: int = 9;
		if large != 0
		{
			count = 65544;
		}
		points: []wide.Vector3_Wide = make([]wide.Vector3_Wide, (count + 7) / 8);
		defer delete(points);
		if large == 0
		{
			points[0] = box.points[0];
			// D02 legitimately retains this tolerated outward support point.
			// D22 must keep its exact bits, not silently drop it as unreferenced
			wide.vector3_wide_write_slot(&points[1], 0, {1 + 2 * core_math.F32_EPSILON, 0.3, 0.1});
		}
		else
		{
			points[len(points) - 1] = box.points[0];
			for index: int = 0; index < len(box.indices); index += 1
			{
				box.indices[index] += i32(count - 8);
			}
		}
		box.hull.points = {memory=raw_data(points), length=i32(len(points))};
		box.hull.point_count = i32(count);
		topo_backing: [60]u64;
		topology: cooking.Convex_Clip_Topology;
		status: cooking.Convex_Clip_Status;
		topology, status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		cut_layout: cooking.Convex_Clip_Layout;
		cut_layout, status = cooking.convex_clip_storage_layout(count, 12, 4);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		cut_backing: []u64 = make([]u64, cut_layout.word_count);
		defer delete(cut_backing);
		cut_workspace: cooking.Convex_Clip_Workspace;
		cut_workspace, status = cooking.convex_clip_workspace_bind(cut_backing, count, 12, 4);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		cut: cooking.Convex_Clip_Result;
		cut, status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}}, &cut_workspace);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		layout: cooking.Convex_Clip_Halves_Layout;
		layout, status = cooking.convex_clip_halves_layout(count + 4, 7, 80);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		backing: []u64 = make([]u64, layout.word_count);
		defer delete(backing);
		workspace: cooking.Convex_Clip_Halves_Workspace;
		workspace, status = cooking.convex_clip_halves_bind(backing, count + 4, 7, 80);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		halves: cooking.Convex_Clip_Halves;
		halves, status = cooking.convex_clip_halves_prepare(&cut, max(u64), &workspace);
		if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			continue;
		}
		clip_halves_test_check(t, halves, cut, max(u64));
		testing.expect(t, abs(halves.front.volume - 4) < 1e-12 && abs(halves.back.volume - 4) < 1e-12);
		if large == 0
		{
			found: int = 0;
			for vertex: int = 0; vertex < len(halves.front.vertices); vertex += 1
			{
				if halves.front.vertices[vertex].source_id == 8
				{
					found += 1;
					testing.expect_value(t, halves.front.vertices[vertex].position.x, f32(1 + 2 * core_math.F32_EPSILON));
				}
			}
			testing.expect_value(t, found, 1);
		}
		else
		{
			testing.expect_value(t, len(halves.front.vertices), 65544);
			for index: int = 0; index < len(halves.front.indices); index += 1
			{
				id: i32 = halves.front.vertices[int(halves.front.indices[index])].source_id;
				testing.expect(t, id >= 65536);
			}
		}
	}
}

@(test)
clipped_halves_ambiguous_small_coplanar_face_rejects_without_publication :: proc (t: ^testing.T)
{
	// a genuinely convex cube with a very small bevel at (+1,+1,+1). the
	// diagonal plane splits the cube, but tolerance classifies the whole bevel
	// as On_Plane. it cannot become a duplicate face/cap in both closed halves
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	points: [2]wide.Vector3_Wide;
	points[0] = box.points[0];
	e: f32 = 4 * core_math.F32_EPSILON;
	wide.vector3_wide_write_slot(&points[0], 7, {1, 1, 1 - e});
	wide.vector3_wide_write_slot(&points[1], 0, {1, 1 - e, 1});
	wide.vector3_wide_write_slot(&points[1], 1, {1 - e, 1, 1});
	starts: [7]i32 = {0, 4, 9, 13, 18, 22, 27};
	indices: [30]i32 = {0, 4, 6, 2, 1, 3, 7, 8, 5, 0, 1, 5, 4, 2, 6, 9, 7, 3, 0, 2, 3, 1, 4, 5, 8, 9, 6, 7, 9, 8};
	hull: simulation.Convex_Hull = box.hull;
	hull.points = {memory=raw_data(points[:]), length=2};
	hull.point_count = 10;
	hull.face_start_indices = {memory=raw_data(starts[:]), length=7};
	hull.face_vertex_indices = {memory=raw_data(indices[:]), length=30};
	topo_backing: [80]u64;
	topology: cooking.Convex_Clip_Topology;
	status: cooking.Convex_Clip_Status;
	topology, status = cooking.convex_clip_topology_prepare(&hull, topo_backing[:]);
	if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
	{
		return;
	}
	cut_backing: [128]u64;
	cut_workspace: cooking.Convex_Clip_Workspace;
	cut_workspace, status = cooking.convex_clip_workspace_bind(cut_backing[:], 10, 15, 15);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	cut: cooking.Convex_Clip_Result;
	cut, status = cooking.convex_clip_prepare(&topology, {normal={1, -1, 0}}, &cut_workspace);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	testing.expect_value(t, cut.kind, cooking.Convex_Cut_Kind.Split);
	backing: [320]u64;
	workspace: cooking.Convex_Clip_Halves_Workspace;
	workspace, status = cooking.convex_clip_halves_bind(backing[:], 25, 8, 100);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	before: [2]wide.Vector3_Wide = points;
	halves: cooking.Convex_Clip_Halves;
	halves, status = cooking.convex_clip_halves_prepare(&cut, 99, &workspace);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ambiguous_Cut);
	testing.expect_value(t, halves.kind, cooking.Convex_Cut_Kind.Unspecified);
	testing.expect_value(t, len(halves.front.vertices) + len(halves.back.vertices), 0);
	testing.expect_value(t, transmute([48]f32)points, transmute([48]f32)before);
	// a resolved central plane uses the same source and backing successfully
	cut, status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}}, &cut_workspace);
	testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
	halves, status = cooking.convex_clip_halves_prepare(&cut, 100, &workspace);
	if testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
	{
		clip_halves_test_check(t, halves, cut, 100);
	}
}

Clip_Halves_Test_Job :: struct
{
	topology: ^cooking.Convex_Clip_Topology,
	allocations: Clip_Test_Allocation_Probe,
	completed, failures: int,
}

clip_halves_test_reserved_worker :: proc (data: rawptr)
{
	job: ^Clip_Halves_Test_Job = (^Clip_Halves_Test_Job)(data);
	context.allocator = {procedure=clip_test_reject_allocator, data=&job.allocations};
	context.temp_allocator = context.allocator;
	cut_backing: [64]u64;
	halves_backing: [256]u64;
	cut_workspace: cooking.Convex_Clip_Workspace;
	workspace: cooking.Convex_Clip_Halves_Workspace;
	status: cooking.Convex_Clip_Status;
	cut_workspace, status = cooking.convex_clip_workspace_bind(cut_backing[:], 8, 12, 12);
	if status != .Ok
	{
		job.failures += 1;
		return;
	}
	workspace, status = cooking.convex_clip_halves_bind(halves_backing[:], 20, 7, 80);
	if status != .Ok
	{
		job.failures += 1;
		return;
	}
	for iteration: int = 0; iteration < 1024; iteration += 1
	{
		cut: cooking.Convex_Clip_Result;
		halves: cooking.Convex_Clip_Halves;
		cut, status = cooking.convex_clip_prepare(job.topology, {normal={1, 1, 1}, offset=f64(iteration % 3 - 1) * 0.31}, &cut_workspace);
		if status != .Ok
		{
			job.failures += 1;
			return;
		}
		halves, status = cooking.convex_clip_halves_prepare(&cut, u64(iteration), &workspace);
		if status != .Ok || halves.kind != .Split || abs(halves.front.volume + halves.back.volume - 8) > 1e-5
		{
			job.failures += 1;
			return;
		}
		// force a late second-half cap failure, then reuse the full block. the
		// successful prefix from this attempt must not escape as a result view
		short: cooking.Convex_Clip_Halves_Workspace = workspace;
		short.indices[1] = short.indices[1][:len(halves.back.indices) - 1];
		halves, status = cooking.convex_clip_halves_prepare(&cut, u64(iteration), &short);
		if status != .Capacity_Missing || halves.kind != .Unspecified || len(halves.front.vertices) != 0
		{
			job.failures += 1;
			return;
		}
		halves, status = cooking.convex_clip_halves_prepare(&cut, u64(iteration), &workspace);
		if status != .Ok || len(halves.front.faces) < 4 || len(halves.back.faces) < 4
		{
			job.failures += 1;
			return;
		}
		job.completed += 1;
	}
}

@(test)
clipped_halves_parallel_reserved_success_failure_and_retry_allocate_nothing :: proc (t: ^testing.T)
{
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	topo_backing: [60]u64;
	topology: cooking.Convex_Clip_Topology;
	status: cooking.Convex_Clip_Status;
	topology, status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
	if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
	{
		return;
	}
	before: [60]u64 = topo_backing;
	jobs: [4]Clip_Halves_Test_Job;
	workers: [4]^thread.Thread;
	started: int = 0;
	for index: int = 0; index < 4; index += 1
	{
		jobs[index].topology = &topology;
		workers[index] = thread.create_and_start_with_data(&jobs[index], clip_halves_test_reserved_worker);
		if !testing.expect(t, workers[index] != nil)
		{
			break;
		}
		started += 1;
	}
	for index: int = 0; index < started; index += 1
	{
		thread.join(workers[index]);
		thread.destroy(workers[index]);
		testing.expect_value(t, jobs[index].completed, 1024);
		testing.expect_value(t, jobs[index].failures, 0);
		testing.expect_value(t, jobs[index].allocations.requests, 0);
	}
	testing.expect_value(t, topo_backing, before);
}

@(test)
clipped_halves_rotated_affine_sources_keep_support_and_orientation :: proc (t: ^testing.T)
{
	completed: int = 0;
	for sample: int = 0; sample < 180; sample += 1
	{
		fixture: Clip_Halves_Test_Fixture;
		clip_test_box_init(&fixture.box, {1, 0.7, 1.3});
		a: f64 = 0.071 * f64(sample);
		b: f64 = 0.137 * f64(sample);
		ca, sa: f64 = core_math.cos(a), core_math.sin(a);
		cb, sb: f64 = core_math.cos(b), core_math.sin(b);
		shift: physics.Vector3 = {3, -2, 5};
		for vertex: int = 0; vertex < 8; vertex += 1
		{
			p: physics.Vector3 = wide.vector3_wide_read_slot(fixture.box.points[0], vertex);
			x: f64 = ca * f64(p.x) - sa * f64(p.y);
			y: f64 = sa * f64(p.x) + ca * f64(p.y);
			q: physics.Vector3 = {f32(cb * x + sb * f64(p.z) + f64(shift.x)), f32(y + f64(shift.y)), f32(-sb * x + cb * f64(p.z) + f64(shift.z))};
			wide.vector3_wide_write_slot(&fixture.box.points[0], vertex, q);
		}
		// D21 derives geometry from the explicit points/rings. its immutable
		// input contract does not use the unused old bounding-plane coefficients
		status: cooking.Convex_Clip_Status;
		fixture.topology, status = cooking.convex_clip_topology_prepare(&fixture.box.hull, fixture.topology_backing[:]);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		fixture.cut_workspace, status = cooking.convex_clip_workspace_bind(fixture.cut_backing[:], 8, 12, 12);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		fixture.halves_workspace, status = cooking.convex_clip_halves_bind(fixture.halves_backing[:], 20, 7, 80);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		n: physics.Vector3 = {0.231, 0.713, -0.351};
		plane: cooking.Convex_Clip_Plane = {normal=n, offset=f64(n.x) * f64(shift.x) + f64(n.y) * f64(shift.y) + f64(n.z) * f64(shift.z) + 0.07};
		cut: cooking.Convex_Clip_Result;
		halves: cooking.Convex_Clip_Halves;
		cut, status = cooking.convex_clip_prepare(&fixture.topology, plane, &fixture.cut_workspace);
		if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			continue;
		}
		halves, status = cooking.convex_clip_halves_prepare(&cut, u64(sample), &fixture.halves_workspace);
		if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			continue;
		}
		clip_halves_test_check(t, halves, cut, u64(sample));
		clip_halves_test_support_oracle(t, halves, cut, plane);
		testing.expect(t, abs(halves.source_volume / 7.28 - 1) < 2e-6);
		completed += 1;
	}
	testing.expect_value(t, completed, 180);
}
