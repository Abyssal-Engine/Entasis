package shapes_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:mem"
import "core:testing"
import simulation "entasis:internal/simulation"

// descriptor copies, geometry and padding remain observable without a second constructor
hull_create_expect_geometry :: proc (
	t: ^testing.T, points: []math.Vector3, starts, indices: []i32, pool: ^memory.Buffer_Pool,
	expected_normals: []math.Vector3 = nil,
) -> simulation.Physics_Status
{
	active: [memory.BUFFER_POOL_POWER_COUNT]int;
	for power: int = 0; power < len(active); power += 1
	{
		active[power] = pool.pools[power].next_slot-pool.pools[power].free_count;
	}
	actual: simulation.Convex_Hull = {point_count=-117};
	status: simulation.Physics_Status = simulation.convex_hull_create(&actual,
		raw_data(points), len(points), raw_data(starts), len(starts), raw_data(indices), len(indices), pool);
	defer
	{
		if status == .Ok
		{
			testing.expect_value(t, simulation.convex_hull_dispose(&actual, pool), simulation.Physics_Status.Ok);
		}
		for power: int = 0; power < len(active); power += 1
		{
			testing.expect_value(t, pool.pools[power].next_slot-pool.pools[power].free_count, active[power]);
		}
	}
	if status != .Ok
	{
		testing.expect_value(t, actual.point_count, i32(-117));
		testing.expect_value(t, actual.points.memory, nil);
		testing.expect_value(t, actual.bounding_planes.memory, nil);
		testing.expect_value(t, actual.face_start_indices.memory, nil);
		testing.expect_value(t, actual.face_vertex_indices.memory, nil);
		return status;
	}
	testing.expect_value(t, actual.point_count, i32(len(points)));
	testing.expect_value(t, actual.points.length, i32((len(points)+wide.PRODUCTION_LANE_COUNT-1)/wide.PRODUCTION_LANE_COUNT));
	testing.expect_value(t, actual.bounding_planes.length, i32((len(starts)+wide.PRODUCTION_LANE_COUNT-1)/wide.PRODUCTION_LANE_COUNT));
	testing.expect_value(t, actual.face_start_indices.length, i32(len(starts)));
	testing.expect_value(t, actual.face_vertex_indices.length, i32(len(indices)));
	for index: int = 0; index < int(actual.points.length)*wide.PRODUCTION_LANE_COUNT; index += 1
	{
		expected: math.Vector3 = points[index] if index < len(points) else points[0];
		testing.expect_value(t, transmute([3]u32)simulation.convex_hull_get_point(&actual, index), transmute([3]u32)expected);
	}
	for start, face_index in starts
	{
		testing.expect_value(t, actual.face_start_indices.memory[face_index], start);
		end: int = int(starts[face_index+1]) if face_index+1 < len(starts) else len(indices);
		normal: math.Vector3;
		offset: f32;
		normal, offset = simulation.convex_hull_get_face_plane(&actual, face_index);
		n: [3]f64 = {f64(normal.x), f64(normal.y), f64(normal.z)};
		testing.expect(t, abs(n.x) <= 1 && abs(n.y) <= 1 && abs(n.z) <= 1);
		testing.expect(t, abs((n.x*n.x+n.y*n.y)+n.z*n.z-1) <= 32*core_math.F32_EPSILON);
		testing.expect(t, abs(offset) <= core_math.F32_MAX);
		if len(expected_normals) > 0
		{
			expected: math.Vector3 = expected_normals[face_index];
			testing.expect(t, n.x*f64(expected.x)+n.y*f64(expected.y)+n.z*f64(expected.z) >= 1-32*core_math.F32_EPSILON);
		}
		anchor: math.Vector3 = points[indices[int(start)]];
		scale: f64;
		for id in indices[int(start):end]
		{
			point: math.Vector3 = points[id];
			scale = max(scale, abs(f64(point.x)-f64(anchor.x)), abs(f64(point.y)-f64(anchor.y)), abs(f64(point.z)-f64(anchor.z)));
		}
		for id in indices[int(start):end]
		{
			point: math.Vector3 = points[id];
			residual: f64 = (n.x*(f64(point.x)-f64(anchor.x))+n.y*(f64(point.y)-f64(anchor.y)))+n.z*(f64(point.z)-f64(anchor.z));
			testing.expect(t, abs(residual) <= 32*core_math.F32_EPSILON*scale);
		}
		anchor_offset: f64 = (n.x*f64(anchor.x)+n.y*f64(anchor.y))+n.z*f64(anchor.z);
		testing.expect(t, abs(f64(offset)-anchor_offset) <= 32*core_math.F32_EPSILON*max(scale, abs(anchor_offset)));
	}
	for index, slot in indices
	{
		testing.expect_value(t, actual.face_vertex_indices.memory[slot], index);
	}
	for face: int = len(starts); face < int(actual.bounding_planes.length)*wide.PRODUCTION_LANE_COUNT; face += 1
	{
		normal: math.Vector3;
		offset: f32;
		normal, offset = simulation.convex_hull_get_face_plane(&actual, face);
		testing.expect_value(t, transmute([3]u32)normal, [3]u32{});
		testing.expect_value(t, offset, -f32(core_math.F32_MAX));
	}
	return status;
}

// analytical normals follow the fixture's regular prism and affine transform
hull_create_prism_normals :: proc(
	source: ^simulation.Convex_Hull, normals: []math.Vector3, sides, geometry: int,
	winding: Hull_Inertia_Fixture_Winding,
)
{
	for face: int = 0; face < len(normals); face += 1
	{
		start: int = int(source.face_start_indices.memory[face]);
		end: int = int(source.face_start_indices.memory[face+1]) if face+1 < len(normals) else int(source.face_vertex_indices.length);
		lower, upper: int;
		minimum, maximum: int = sides, -1;
		for id in source.face_vertex_indices.memory[start:end]
		{
			if int(id) < sides
			{
				lower += 1;
			}
			else
			{
				upper += 1;
			}
			minimum, maximum = min(minimum, int(id)%sides), max(maximum, int(id)%sides);
		}
		normal: [3]f64;
		if upper == 0
		{
			normal = {0, -1, 0};
		}
		else if lower == 0
		{
			normal = {0, 1, 0};
		}
		else
		{
			edge: int = sides-1 if maximum-minimum == sides-1 else minimum;
			angle: f64 = 2*core_math.PI*(f64(edge)+0.5)/f64(sides)+0.19;
			normal = {core_math.cos(angle), 0, core_math.sin(angle)};
		}
		switch geometry
		{
		case 0:
		case 1:
			normal = {normal.x/2, normal.y/0.03125, normal.z/0.25};
		case 2:
			// apply the inverse-transpose cofactors. the positive determinant cancels on normalization
			normal = {0.84*normal.x+0.026*normal.y-0.14*normal.z,
				-0.36*normal.x+1.178*normal.y+0.06*normal.z,
				-0.038*normal.x-0.13*normal.y+0.7*normal.z};
		case 3:
			normal = {normal.x/8, normal.y/3, normal.z/5};
		}
		normal /= core_math.sqrt((normal.x*normal.x+normal.y*normal.y)+normal.z*normal.z);
		if winding == .Reverse
		{
			normal = -normal;
		}
		normals[face] = {f32(normal.x), f32(normal.y), f32(normal.z)};
	}
}

@(test)
hull_create_preserves_source_geometry_and_bundle_tails :: proc (t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);
	side_counts: [24]int = {3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 31, 32, 33, 63, 64, 65, 127, 128};
	for sides in side_counts
	{
		for geometry: int = 0; geometry < 4; geometry += 1
		{
			for winding in Hull_Inertia_Fixture_Winding
			{
				for faces in Hull_Inertia_Fixture_Faces
				{
					source: simulation.Convex_Hull;
					origin: math.Vector3 = {f32(geometry) * 0.17, f32(sides % 3) * -0.23, 0.31};
					status: simulation.Physics_Status = hull_inertia_prism_fixture(&source, &pool,
						sides, geometry, origin, winding, faces);
					if !testing.expect_value(t, status, simulation.Physics_Status.Ok)
					{
						return;
					}
					points: []math.Vector3 = make([]math.Vector3, int(source.point_count) + 7);
					for index: int = 0; index < int(source.point_count); index += 1
					{
						points[index] = simulation.convex_hull_get_point(&source, index);
					}
					// unreferenced points are legal at this constructor boundary. vary
					// their count to exercise every point-tail residue independently of
					// every plane-tail residue, without changing the admitted faces
					for index: int = int(source.point_count); index < len(points); index += 1
					{
						points[index] = {0.125 * f32(index), -0.25, 0.0625};
					}
					normals: []math.Vector3 = make([]math.Vector3, int(source.face_start_indices.length));
					hull_create_prism_normals(&source, normals, sides, geometry, winding);
					for extra: int = 0; extra < 8; extra += 1
					{
						status = hull_create_expect_geometry(t, points[:int(source.point_count) + extra],
							source.face_start_indices.memory[:source.face_start_indices.length],
								source.face_vertex_indices.memory[:source.face_vertex_indices.length], &pool, normals);
						testing.expect_value(t, status, simulation.Physics_Status.Ok);
					}
					delete(normals);
					delete(points);
					testing.expect_value(t, simulation.convex_hull_dispose(&source, &pool), simulation.Physics_Status.Ok);
				}
			}
		}
	}
}

@(test)
hull_create_rejects_degenerate_faces_and_handles_numeric_boundaries :: proc (t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);
	rejected: int;
	// independent triangles probe the constructor's actual descriptor contract,
	// not convexity, which belongs to the existing caller validation. give each
	// lane distinct vertices so failures cannot be hidden by another bad lane
	for face_count: int = 4; face_count <= 19; face_count += 1
	{
		points: []math.Vector3 = make([]math.Vector3, 3 * face_count);
		starts: []i32 = make([]i32, face_count);
		indices: []i32 = make([]i32, 3 * face_count);
		for target: int = 0; target < face_count; target += 1
		{
			for scenario: int = 0; scenario < 15; scenario += 1
			{
				for face: int = 0; face < face_count; face += 1
				{
					base: int = face * 3;
					points[base] = {0, 0, f32(face)};
					points[base + 1] = {1, 0, f32(face)};
					points[base + 2] = {0, 1, f32(face)};
					starts[face] = i32(base);
					indices[base], indices[base + 1], indices[base + 2] = i32(base), i32(base + 1), i32(base + 2);
				}
				base: int = 3 * target;
				switch scenario
				{
				case 0: points[base + 2] = points[base];
				case 1: points[base + 2] = {2, 0, f32(target)};
				case 2: points[base + 2].y = 0.99999e-10;
				case 3: points[base + 2].y = 1.00001e-10;
				case 4: points[base + 2].y = transmute(f32)u32(1);
				case 5: points[base].x = transmute(f32)u32(0x80000000);
				case 6: points[base + 2].y = core_math.F32_MAX;
				case 7: points[base + 2].y = core_math.inf_f32(1);
				case 8: points[base + 2].y = core_math.inf_f32(-1);
				case 9: points[base + 2].y = transmute(f32)u32(0x7fc01234);
				case 10: points[base + 2].y = transmute(f32)u32(0xffc01234);
				case 11: indices[base + 2] = i32(len(points));
				case 12: indices[base + 2] = -1;
				case 13: starts[target] = -1;
				case 14: starts[target] = i32(len(indices));
				}
				status: simulation.Physics_Status = hull_create_expect_geometry(t, points, starts, indices, &pool);
				expected: simulation.Physics_Status = .Ok if scenario >= 2 && scenario <= 6 else .Invalid_Description;
				testing.expect_value(t, status, expected);
				if status == .Invalid_Description
				{
					rejected += 1;
				}
			}
		}
		delete(points);
		delete(starts);
		delete(indices);
	}
	testing.expect_value(t, rejected, 1840);
	// isolated descriptor faces distinguish plane production from convexity admission
	for scenario: int = 0; scenario < 5; scenario += 1
	{
		points: [12]math.Vector3;
		starts: [4]i32 = {0, 3, 6, 9};
		indices: [12]i32;
		normals: [4]math.Vector3;
		for face: int = 0; face < len(starts); face += 1
		{
			base: int = 3*face;
			points[base], points[base+1], points[base+2] = {0, 0, f32(face)}, {1, 0, f32(face)}, {0, 1, f32(face)};
			normals[face] = {0, 0, 1};
		}
		for &id, index in indices
		{
			id = i32(index);
		}
		expected: simulation.Physics_Status = .Ok;
		switch scenario
		{
		case 0:
			// exact centered triangle from the captured lemon's selected face
			points[0] = {0.19823908805847168, -0.65924966335296631, -0.18315143883228302};
			points[1] = {0.19823233783245087, -0.65924966335296631, -0.18315143883228302};
			points[2] = {0.19823969900608063, -0.65924865007400513, -0.18315720558166504};
			normals[0] = {0, -0.9849114, -0.17305937};
		case 1:
			points[1], points[2] = {1e-30, 0, 0}, {0, 1e-30, 0};
		case 2:
			points[1], points[2] = {1e30, 0, 0}, {0, 1e30, 0};
		case 3:
			maximum: f32 = core_math.F32_MAX;
			component: f32 = f32(1/core_math.sqrt(f64(3)));
			points[0] = {maximum, maximum, maximum};
			points[1] = {maximum, maximum*0.75, maximum*0.75};
			points[2] = {maximum*0.75, maximum, maximum*0.75};
			normals[0] = {component, component, -component};
			// the f32 partial sum overflows although the true final offset fits
			testing.expect(t, math.vector3_dot(normals[0], points[0]) > core_math.F32_MAX);
		case 4:
			maximum: f32 = core_math.F32_MAX;
			points[0] = {maximum*0.75, maximum*0.75, maximum*0.75};
			points[1] = {maximum, maximum*0.5, maximum*0.75};
			points[2] = {maximum*0.75, maximum, maximum*0.5};
			expected = .Invalid_Description;
		}
		testing.expect_value(t, hull_create_expect_geometry(t, points[:], starts[:], indices[:], &pool, normals[:]), expected);
	}
	// a positive full polygon remains valid when its first three points are collinear
	for winding in Hull_Inertia_Fixture_Winding
	{
		points: [14]math.Vector3 = {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {2, 1, 0}, {0, 1, 0},
			{0, 0, 1}, {1, 0, 1}, {0, 1, 1}, {0, 0, 2}, {1, 0, 2}, {0, 1, 2},
			{0, 0, 3}, {1, 0, 3}, {0, 1, 3}};
		starts: [4]i32 = {0, 5, 8, 11};
		indices: [14]i32;
		normals: [4]math.Vector3;
		for &id, index in indices
		{
			id = i32(index);
		}
		for start, face in starts
		{
			end: int = int(starts[face+1]) if face+1 < len(starts) else len(indices);
			normals[face] = {0, 0, 1};
			if winding == .Reverse
			{
				normals[face].z = -1;
				for index: int = 0; index < (end-int(start))/2; index += 1
				{
					first, last: int = int(start)+index, end-1-index;
					indices[first], indices[last] = indices[last], indices[first];
				}
			}
		}
		testing.expect_value(t, hull_create_expect_geometry(t, points[:], starts[:], indices[:], &pool, normals[:]), simulation.Physics_Status.Ok);
	}
}

@(test)
hull_create_batches_return_all_allocations_and_preserve_output_on_failure :: proc (t: ^testing.T)
{
	points: [8]math.Vector3;
	starts: [6]i32;
	indices: [24]i32;
	points, starts, indices, _ = cube_data();
	request_limit: int;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		defer mem.tracking_allocator_destroy(&tracker);
		probe: Hull_Builder_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		pool: memory.Buffer_Pool;
		if !testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&pool,
			{procedure=hull_builder_test_allocator, data=&probe}, 128), memory.Memory_Status.Ok)
		{
			return;
		}
		probe.requests = 0;
		probe.fail_at = failure;
		hull: simulation.Convex_Hull = {point_count=-117};
		status: simulation.Physics_Status = simulation.convex_hull_create(&hull, raw_data(points[:]), len(points),
			raw_data(starts[:]), len(starts), raw_data(indices[:]), len(indices), &pool);
		if failure == 0
		{
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			request_limit = probe.requests;
			testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
		}
		else
		{
			testing.expect_value(t, status, simulation.Physics_Status.Capacity_Missing);
			testing.expect_value(t, hull.point_count, i32(-117));
			testing.expect_value(t, hull.points.memory, nil);
			testing.expect_value(t, hull.bounding_planes.memory, nil);
			testing.expect_value(t, hull.face_start_indices.memory, nil);
			testing.expect_value(t, hull.face_vertex_indices.memory, nil);
			for power: int = 0; power <= memory.MAXIMUM_SPAN_SIZE_POWER; power += 1
			{
				testing.expect_value(t, pool.pools[power].free_count, pool.pools[power].next_slot);
			}
			probe.fail_at = 0;
			testing.expect_value(t, simulation.convex_hull_create(&hull, raw_data(points[:]), len(points),
				raw_data(starts[:]), len(starts), raw_data(indices[:]), len(indices), &pool), simulation.Physics_Status.Ok);
			testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
		}
		testing.expect_value(t, memory.buffer_pool_dispose(&pool), memory.Memory_Status.Ok);
		testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	}
	testing.expect(t, request_limit > 0);
}
