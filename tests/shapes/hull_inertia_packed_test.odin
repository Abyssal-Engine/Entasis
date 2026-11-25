package shapes_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:intrinsics"
import core_math "core:math"
import "core:testing"
import simulation "entasis:internal/simulation"

Hull_Inertia_Fixture_Winding :: enum
{
	Forward,
	Reverse,
}

Hull_Inertia_Fixture_Faces :: enum
{
	Polygons,
	Triangles,
}

// O04's scalar fan integration. the existing tetrahedron formula and tensor
// inversion are unchanged production owners, independent of the packed path
hull_inertia_reference_o04 :: proc "contextless" (
	hull: ^simulation.Convex_Hull, mass: f32,
) -> (simulation.Body_Inertia, simulation.Physics_Status)
{
	if simulation.convex_hull_validate(hull) != .Ok || mass <= 0
	{
		return {}, .Invalid_Argument;
	}
	volume: f32;
	summed: math.Symmetric3x3;
	for face_index: int = 0; face_index < int(hull.face_start_indices.length); face_index += 1
	{
		start: int = int(hull.face_start_indices.memory[face_index]);
		end: int = int(hull.face_vertex_indices.length);
		if face_index + 1 < int(hull.face_start_indices.length)
		{
			end = int(hull.face_start_indices.memory[face_index + 1]);
		}
		a: math.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[start]));
		for face_vertex: int = start + 1; face_vertex < end - 1; face_vertex += 1
		{
			b: math.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[face_vertex]));
			c: math.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[face_vertex + 1]));
			tetrahedron_volume: f32 = simulation.mesh_tetrahedron_volume(a, b, c);
			volume += tetrahedron_volume;
			summed = math.symmetric3x3_add(summed,
				simulation.mesh_tetrahedron_inertia_tensor(a, b, c, tetrahedron_volume));
		}
	}
	if abs(volume) <= 1e-10
	{
		return {}, .Invalid_Description;
	}
	if volume < 0
	{
		volume = -volume;
		summed = math.symmetric3x3_scale(summed, -1);
	}
	tensor: math.Symmetric3x3 = math.symmetric3x3_scale(summed, mass / volume);
	return simulation.shape_inertia_from_tensor(tensor, mass);
}

hull_inertia_expect_o04 :: proc (
	t: ^testing.T, hull: ^simulation.Convex_Hull, mass: f32,
) -> simulation.Physics_Status
{
	actual, expected: simulation.Body_Inertia;
	actual_status, expected_status: simulation.Physics_Status;
	actual, actual_status = simulation.convex_hull_inertia(hull, mass);
	expected, expected_status = hull_inertia_reference_o04(hull, mass);
	testing.expect_value(t, actual_status, expected_status);
	// include all six inverse tensor entries, inverse mass and initialized ABI
	// padding. integer comparison also observes signed zero and NaN payloads
	testing.expect_value(t, transmute([8]u32)actual, transmute([8]u32)expected);
	return actual_status;
}

hull_inertia_prism_fixture :: proc (
	hull: ^simulation.Convex_Hull, pool: ^memory.Buffer_Pool, sides, geometry: int,
	origin: math.Vector3, winding: Hull_Inertia_Fixture_Winding,
	face_kind: Hull_Inertia_Fixture_Faces,
) -> simulation.Physics_Status
{
	points: []math.Vector3 = make([]math.Vector3, 2 * sides);
	starts: []i32 = make([]i32, sides + 2);
	indices: []i32 = make([]i32, 6 * sides);
	defer delete(points);
	defer delete(starts);
	defer delete(indices);
	for index: int = 0; index < sides; index += 1
	{
		angle: f64 = 2 * core_math.PI * f64(index) / f64(sides) + 0.19;
		for layer: int = 0; layer < 2; layer += 1
		{
			x: f32 = f32(core_math.cos(angle));
			y: f32 = f32(layer * 2 - 1) * 0.7;
			z: f32 = f32(core_math.sin(angle));
			point: math.Vector3 = {x, y, z};
			switch geometry
			{
			case 1:
				point = {2*x, 0.03125*y, 0.25*z};
			case 2:
				point = {x + 0.3*y + 0.11*z, 0.7*y + 0.13*z, 1.2*z + 0.2*x};
			case 3:
				point = {8*x, 3*y, 5*z};
			}
			points[layer * sides + index] = math.vector3_add(point, origin);
		}
		indices[index] = i32(index);
		indices[sides + index] = i32(2 * sides - 1 - index);
		start: int = 2 * sides + 4 * index;
		next: int = (index + 1) % sides;
		starts[index + 2] = i32(start);
		indices[start] = i32(index);
		indices[start + 1] = i32(sides + index);
		indices[start + 2] = i32(sides + next);
		indices[start + 3] = i32(next);
	}
	starts[1] = i32(sides);
	ring: []i32 = make([]i32, max(sides, 4));
	defer delete(ring);
	for start32, face_index in starts
	{
		start: int = int(start32);
		end: int = len(indices);
		if face_index + 1 < len(starts)
		{
			end = int(starts[face_index + 1]);
		}
		count: int = end - start;
		intrinsics.mem_copy_non_overlapping(raw_data(ring[:count]), raw_data(indices[start:end]), len(indices[start:end]) * size_of((indices[start:end])[0]));
		for index: int = 0; index < count; index += 1
		{
			source: int = (index + geometry + face_index) % count;
			if winding == .Reverse
			{
				source = count - 1 - source;
			}
			indices[start + index] = ring[source];
		}
	}
	if face_kind == .Polygons
	{
		return simulation.convex_hull_create(hull, raw_data(points), len(points),
			raw_data(starts), len(starts), raw_data(indices), len(indices), pool);
	}
	triangle_count: int = 4 * sides - 4;
	triangle_starts: []i32 = make([]i32, triangle_count);
	triangle_indices: []i32 = make([]i32, 3 * triangle_count);
	defer delete(triangle_starts);
	defer delete(triangle_indices);
	triangle: int;
	for start32, face_index in starts
	{
		start: int = int(start32);
		end: int = len(indices);
		if face_index + 1 < len(starts)
		{
			end = int(starts[face_index + 1]);
		}
		for index: int = start + 1; index < end - 1; index += 1
		{
			triangle_starts[triangle] = i32(3 * triangle);
			triangle_indices[3 * triangle] = indices[start];
			triangle_indices[3 * triangle + 1] = indices[index];
			triangle_indices[3 * triangle + 2] = indices[index + 1];
			triangle += 1;
		}
	}
	return simulation.convex_hull_create(hull, raw_data(points), len(points),
		raw_data(triangle_starts), len(triangle_starts), raw_data(triangle_indices), len(triangle_indices), pool);
}

@(test)
hull_inertia_matches_o04_for_prism_fans :: proc (t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	defer memory.buffer_pool_dispose(&pool);
	side_counts: [18]int = {3, 4, 5, 7, 8, 9, 15, 16, 17, 31, 32, 33, 63, 64, 65, 127, 128, 129};
	origins: [3]math.Vector3 = {{}, {0.17, -0.23, 0.31}, {16, -32, 8}};
	masses: [5]f32 = {0.03125, 1, 3.75, 1000, 65536};
	for sides in side_counts
	{
		for geometry: int = 0; geometry < 4; geometry += 1
		{
			for origin in origins
			{
				for winding in Hull_Inertia_Fixture_Winding
				{
					for face_kind in Hull_Inertia_Fixture_Faces
					{
						hull: simulation.Convex_Hull;
						status: simulation.Physics_Status = hull_inertia_prism_fixture(
							&hull, &pool, sides, geometry, origin, winding, face_kind);
						if !testing.expect_value(t, status, simulation.Physics_Status.Ok)
						{
							return;
						}
						// padding is never a vertex in the admitted topology. poison it
						// to expose full-bundle/tail reads by an inertia implementation
						for index: int = int(hull.point_count); index < int(hull.points.length) * wide.PRODUCTION_LANE_COUNT; index += 1
						{
							nan: f32 = transmute(f32)u32(0x7fc01234);
							wide.vector3_wide_write_slot(&hull.points.memory[index / wide.PRODUCTION_LANE_COUNT],
								index % wide.PRODUCTION_LANE_COUNT, {nan, nan, nan});
						}
						for mass in masses
						{
							hull_inertia_expect_o04(t, &hull, mass);
						}
						testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
					}
				}
			}
		}
	}
}

@(test)
hull_inertia_matches_o04_for_wrapped_clouds :: proc (t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	defer memory.buffer_pool_dispose(&pool);
	counts: [4]int = {8, 17, 31, 64};
	masses: [5]f32 = {0.00390625, 0.5, 2.5, 64, 4096};
	for count in counts
	{
		points: []math.Vector3 = make([]math.Vector3, count);
		for kind in Hull_Qualification_Cloud
		{
			for seed: u32 = 0; seed < 3; seed += 1
			{
				for order: int = 0; order < 2; order += 1
				{
					hull_fill_qualification_cloud(points, kind, 0.5 + f32(seed), order, 41011 + seed * 919);
					hull: simulation.Convex_Hull;
					center: math.Vector3;
					status: simulation.Physics_Status = simulation.convex_hull_create_from_point_cloud(
						&hull, &center, raw_data(points), len(points), &pool);
					if !testing.expect_value(t, status, simulation.Physics_Status.Ok)
					{
						delete(points);
						return;
					}
					for mass in masses
					{
						_ = hull_inertia_expect_o04(t, &hull, mass);
					}
					testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
				}
			}
		}
		delete(points);
	}
}

@(test)
hull_inertia_preserves_o04_mass_and_rejection_results :: proc (t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	defer memory.buffer_pool_dispose(&pool);
	hull: simulation.Convex_Hull;
	if !testing.expect_value(t, hull_inertia_prism_fixture(&hull, &pool, 4, 2, {}, .Forward, .Polygons),
		simulation.Physics_Status.Ok)
	{
		return;
	}
	defer simulation.convex_hull_dispose(&hull, &pool);
	masses: [16]f32 = {
		-1, transmute(f32)u32(0x80000000), 0,
		transmute(f32)u32(1), transmute(f32)u32(0x007fffff), transmute(f32)u32(0x00800000),
		1e-15, 1e-6, 1, 2, 1e6, 1e15, core_math.F32_MAX,
		transmute(f32)u32(0x7f800000), transmute(f32)u32(0xff800000), transmute(f32)u32(0x7fc01234),
	};
	for mass in masses
	{
		_ = hull_inertia_expect_o04(t, &hull, mass);
		_ = hull_inertia_expect_o04(t, nil, mass);
		for invalid: int = 0; invalid < 7; invalid += 1
		{
			view: simulation.Convex_Hull = hull;
			switch invalid
			{
			case 0:
				view.points.memory = nil;
			case 1:
				view.point_count = 3;
			case 2:
				view.bounding_planes.memory = nil;
			case 3:
				view.bounding_planes.length = 0;
			case 4:
				view.face_start_indices.memory = nil;
			case 5:
				view.face_start_indices.length = 3;
			case 6:
				view.face_vertex_indices.length = 11;
			}
			_ = hull_inertia_expect_o04(t, &view, mass);
		}
	}
	// keep all indexed storage live but collapse volume to zero. this reaches
	// the existing measured-geometry rejection rather than descriptor rejection
	for index: int = 0; index < int(hull.point_count); index += 1
	{
		point: math.Vector3 = simulation.convex_hull_get_point(&hull, index);
		point.y = 0;
		wide.vector3_wide_write_slot(&hull.points.memory[index / wide.PRODUCTION_LANE_COUNT],
			index % wide.PRODUCTION_LANE_COUNT, point);
	}
	for mass in masses
	{
		_ = hull_inertia_expect_o04(t, &hull, mass);
	}
}
