package shapes_tests

import math "entasis:math"
import memory "entasis:memory"
import "base:runtime"
import "core:mem"
import core_math "core:math"
import "core:testing"
import simulation "entasis:internal/simulation"

// compaction changes indexes, not the geometry or the order of face integration.
// reconstruct a dense emitter input with the same ordered face vertices, then
// compare inertia exactly and support/volume against independent f64 oracles
expect_compacted_cloud_geometry :: proc (
	t: ^testing.T, hull: ^simulation.Convex_Hull, center: math.Vector3,
	points: []math.Vector3, expected_count: int, expected_volume: f64, pool: ^memory.Buffer_Pool,
)
{
	if !testing.expect_value(t, int(hull.point_count), expected_count)
	{
		return;
	}
	testing.expect_value(t, int(hull.points.length), (expected_count + 7) / 8);
	for index: int = expected_count; index < int(hull.points.length) * 8; index += 1
	{
		testing.expect_value(t, simulation.convex_hull_get_point(hull, index), simulation.convex_hull_get_point(hull, 0));
	}
	centered: []math.Vector3 = make([]math.Vector3, len(points));
	defer delete(centered);
	original_indices: []i32 = make([]i32, expected_count);
	defer delete(original_indices);
	radius: f64 = 0;
	for index: int = 0; index < len(points); index += 1
	{
		centered[index] = math.vector3_subtract(points[index], center);
		point: math.Vector3 = centered[index];
		radius = max(radius, core_math.sqrt(f64(point.x) * f64(point.x) + f64(point.y) * f64(point.y) + f64(point.z) * f64(point.z)));
	}
	next_original: int = 0;
	for index: int = 0; index < expected_count; index += 1
	{
		point: math.Vector3 = simulation.convex_hull_get_point(hull, index);
		for next_original < len(centered) && centered[next_original] != point
		{
			next_original += 1;
		}
		if !testing.expect(t, next_original < len(centered))
		{
			return;
		}
		original_indices[index] = i32(next_original);
		next_original += 1;
	}
	face_indices: []i32 = make([]i32, int(hull.face_vertex_indices.length));
	defer delete(face_indices);
	for index: int = 0; index < len(face_indices); index += 1
	{
		vertex: i32 = hull.face_vertex_indices.memory[index];
		if !testing.expect(t, vertex >= 0 && int(vertex) < expected_count)
		{
			return;
		}
		face_indices[index] = original_indices[vertex];
	}
	dense: simulation.Convex_Hull;
	if !testing.expect_value(t, simulation.convex_hull_create(
		&dense, raw_data(centered), len(centered), hull.face_start_indices.memory,
		int(hull.face_start_indices.length), raw_data(face_indices), len(face_indices), pool,
	), simulation.Physics_Status.Ok)
	{
		return;
	}
	defer _ = simulation.convex_hull_dispose(&dense, pool);
	actual_inertia: simulation.Body_Inertia;
	dense_inertia: simulation.Body_Inertia;
	actual_status, dense_status: simulation.Physics_Status;
	actual_inertia, actual_status = simulation.convex_hull_inertia(hull, 6);
	dense_inertia, dense_status = simulation.convex_hull_inertia(&dense, 6);
	testing.expect_value(t, actual_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, dense_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, actual_inertia, dense_inertia);

	volume: f64 = 0;
	for face: int = 0; face < int(hull.face_start_indices.length); face += 1
	{
		start: int = int(hull.face_start_indices.memory[face]);
		end: int = len(face_indices);
		if face + 1 < int(hull.face_start_indices.length)
		{
			end = int(hull.face_start_indices.memory[face + 1]);
		}
		a: math.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[start]));
		for index: int = start + 1; index < end - 1; index += 1
		{
			b: math.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index]));
			c: math.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index + 1]));
			volume += (f64(a.x) * (f64(b.y) * f64(c.z) - f64(b.z) * f64(c.y)) +
				f64(a.y) * (f64(b.z) * f64(c.x) - f64(b.x) * f64(c.z)) +
				f64(a.z) * (f64(b.x) * f64(c.y) - f64(b.y) * f64(c.x))) / 6;
		}
		// every directed edge has exactly one oppositely wound partner
		for index: int = start; index < end; index += 1
		{
			from: i32 = hull.face_vertex_indices.memory[index];
			to: i32 = hull.face_vertex_indices.memory[start + (index - start + 1) % (end - start)];
			reverse_count: int = 0;
			for other_face: int = 0; other_face < int(hull.face_start_indices.length); other_face += 1
			{
				other_start: int = int(hull.face_start_indices.memory[other_face]);
				other_end: int = len(face_indices);
				if other_face + 1 < int(hull.face_start_indices.length)
				{
					other_end = int(hull.face_start_indices.memory[other_face + 1]);
				}
				for other: int = other_start; other < other_end; other += 1
				{
					if hull.face_vertex_indices.memory[other] == to && hull.face_vertex_indices.memory[other_start + (other - other_start + 1) % (other_end - other_start)] == from
					{
						reverse_count += 1;
					}
				}
			}
			testing.expect_value(t, reverse_count, 1);
		}
	}
	testing.expectf(t, abs(volume - expected_volume) <= 2e-4 * expected_volume, "volume %g expected %g", volume, expected_volume);

	for sample: int = 0; sample < 70; sample += 1
	{
		direction: math.Vector3 = {f32(core_math.cos(f64(sample))), f32(core_math.sin(f64(sample))), f32(core_math.cos(0.731 * f64(sample)))};
		if sample < 6
		{
			direction = {};
			switch sample / 2
			{
				case 0: direction.x = f32(2 * (sample & 1) - 1);
				case 1: direction.y = f32(2 * (sample & 1) - 1);
				case 2: direction.z = f32(2 * (sample & 1) - 1);
			}
		}
		best: f64 = -core_math.F64_MAX;
		for point_index: int = 0; point_index < len(centered); point_index += 1
		{
			point: math.Vector3 = centered[point_index];
			best = max(best, f64(point.x) * f64(direction.x) + f64(point.y) * f64(direction.y) + f64(point.z) * f64(direction.z));
		}
		support: math.Vector3 = simulation.convex_hull_support_trusted(hull, direction);
		actual: f64 = f64(support.x) * f64(direction.x) + f64(support.y) * f64(direction.y) + f64(support.z) * f64(direction.z);
		testing.expectf(t, abs(actual - best) <= 8 * f64(core_math.F32_EPSILON) * radius, "support %g expected %g at %v", actual, best, direction);
	}
	bounds: simulation.Shape_Bounds = simulation.convex_hull_bounds(hull, math.quaternion_identity());
	testing.expect(t, f64(bounds.maximum_radius) >= radius);
	angles: [5]f32 = {0, 0.015, core_math.PI / 2, core_math.PI, 7 * core_math.PI};
	for angle_index: int = 0; angle_index < len(angles); angle_index += 1
	{
		angle: f32 = angles[angle_index];
		expansion: f32 = simulation.broad_phase_angular_bounds_expansion(angle, 1, bounds.maximum_radius, bounds.maximum_angular_expansion);
		for sample: int = 0; sample <= 16; sample += 1
		{
			cosine: f64 = core_math.cos(f64(angle) * f64(sample) / 16);
			sine: f64 = core_math.sin(f64(angle) * f64(sample) / 16);
			for point_index: int = 0; point_index < len(centered); point_index += 1
			{
				point: math.Vector3 = centered[point_index];
				x: f64 = f64(point.x) * cosine - f64(point.y) * sine;
				y: f64 = f64(point.x) * sine + f64(point.y) * cosine;
				violation: f64 = max(f64(bounds.min.x) - f64(expansion) - x, x - f64(bounds.max.x) - f64(expansion),
					f64(bounds.min.y) - f64(expansion) - y, y - f64(bounds.max.y) - f64(expansion));
				if !testing.expect(t, violation <= 8 * f64(core_math.F32_EPSILON) * radius)
				{
					return;
				}
			}
		}
	}
}

@(test)
point_cloud_hull_construction_recenters_and_preserves_source_face_results :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer _ = memory.buffer_pool_dispose(&pool);
	// interior, duplicate, coplanar, near-inside and tolerated near-outside input.
	// reversal moves the live vertices away from the original prefix
	counts: [4]int = {11, 32, 128, 1024};
	scales: [3]f32 = {0.25, 1, 4};
	for count_index: int = 0; count_index < len(counts); count_index += 1
	{
		count: int = counts[count_index];
		for variant: int = 0; variant < 5; variant += 1
		{
			for scale_index: int = 0; scale_index < len(scales); scale_index += 1
			{
				scale: f32 = scales[scale_index];
				points: []math.Vector3 = make([]math.Vector3, count);
				defer delete(points);
				translation: math.Vector3 = {3, -4, 5};
				for index: int = 0; index < count; index += 1
				{
					point: math.Vector3;
					if index < 8 || (variant == 1 && index < 11)
					{
						point = {f32(2 * (index & 1) - 1), f32(2 * ((index >> 1) & 1) - 1), f32(2 * ((index >> 2) & 1) - 1)};
					}
					else
					{
						point = {f32(index % 7 - 3) * 0.125, f32(index % 11 - 5) * 0.0625, f32(index % 13 - 6) * 0.0625};
						if variant == 2
						{
							point.x = 1;
						}
						else if variant == 3
						{
							point.x = 1 - 1e-5;
						}
						else if variant == 4 && index == 8
						{
							point.x = 1 + 1e-5;
						}
					}
					points[count - 1 - index] = math.vector3_add(translation, math.vector3_scale(point, scale));
				}
				hull: simulation.Convex_Hull;
				center: math.Vector3;
				build_status: simulation.Physics_Status = simulation.convex_hull_create_from_point_cloud(&hull, &center, raw_data(points), count, &pool);
				if !testing.expectf(t, build_status == .Ok, "count=%d variant=%d scale=%g status=%v", count, variant, scale, build_status)
				{
					return;
				}
				expected_count: int = 8;
				if variant == 4
				{
					expected_count = 9;
				}
				expect_compacted_cloud_geometry(t, &hull, center, points, expected_count, 8 * f64(scale) * f64(scale) * f64(scale), &pool);
				expect_near(t, center.x, translation.x, 1e-4);
				expect_near(t, center.y, translation.y, 1e-4);
				expect_near(t, center.z, translation.z, 1e-4);
				inertia: simulation.Body_Inertia;
				status: simulation.Physics_Status;
				inertia, status = simulation.convex_hull_inertia(&hull, 6);
				testing.expect_value(t, status, simulation.Physics_Status.Ok);
				expect_near(t, inertia.inverse_inertia_tensor.xx, 0.25 / (scale * scale), 1e-4 / (scale * scale));
				testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
			}
		}
	}
}

@(test)
point_cloud_hull_compaction_preserves_partial_simd_bundles :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer _ = memory.buffer_pool_dispose(&pool);
	// pyramid hulls with 4..17 vertices cover all eight tail classes
	for sides: int = 3; sides <= 16; sides += 1
	{
		points: [21]math.Vector3;
		points[0] = {0, 0, 1};
		for side: int = 0; side < sides; side += 1
		{
			angle: f64 = 2 * core_math.PI * f64(side) / f64(sides);
			points[side + 1] = {f32(core_math.cos(angle)), f32(core_math.sin(angle)), -1};
		}
		points[sides + 1] = {0, 0, -0.5};
		points[sides + 2] = {0.03125, 0, -0.5};
		points[sides + 3] = {0, 0.03125, -0.5};
		hull: simulation.Convex_Hull;
		center: math.Vector3;
		if !testing.expect_value(t, simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], sides + 4, &pool), simulation.Physics_Status.Ok)
		{
			return;
		}
		expect_compacted_cloud_geometry(t, &hull, center, points[:sides + 4], sides + 1, f64(sides) * core_math.sin(2 * core_math.PI / f64(sides)) / 3, &pool);
		expect_near(t, center.z, -0.5, 1e-5);
		testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
	}
}

@(test)
point_cloud_hull_compaction_preserves_rotated_slender_clouds :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer _ = memory.buffer_pool_dispose(&pool);
	extents: [3]math.Vector3 = {{3, 0.05, 0.2}, {0.2, 4, 0.03}, {0.125, 0.25, 0.5}};
	for shape: int = 0; shape < len(extents); shape += 1
	{
		for placement: int = 0; placement < 2; placement += 1
		{
			points: [64]math.Vector3;
			extent: math.Vector3 = extents[shape];
			translation: math.Vector3 = math.vector3_scale({3, -4, 5}, f32(placement));
			rotation: math.Quaternion = math.quaternion_from_axis_angle({0, 0.6, 0.8}, 0.375);
			for index: int = 0; index < len(points); index += 1
			{
				point: math.Vector3;
				if index < 8
				{
					point = {f32(2 * (index & 1) - 1), f32(2 * ((index >> 1) & 1) - 1), f32(2 * ((index >> 2) & 1) - 1)};
				}
				else
				{
					point = {f32(index % 7 - 3) * 0.125, f32(index % 11 - 5) * 0.0625, f32(index % 13 - 6) * 0.0625};
				}
				point = {point.x * extent.x, point.y * extent.y, point.z * extent.z};
				// an odd permutation interleaves retained vertices and interiors
				points[(index * 37) % len(points)] = math.vector3_add(math.quaternion_transform(point, rotation), translation);
			}
			hull: simulation.Convex_Hull;
			center: math.Vector3;
			status: simulation.Physics_Status = simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], len(points), &pool);
			if !testing.expectf(t, status == .Ok, "shape=%d placement=%d status=%v", shape, placement, status)
			{
				return;
			}
			expect_compacted_cloud_geometry(t, &hull, center, points[:], 8, 8 * f64(extent.x) * f64(extent.y) * f64(extent.z), &pool);
			testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
		}
	}
}

@(test)
point_cloud_hull_compaction_rejects_invalid_clouds_without_publishing :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer _ = memory.buffer_pool_dispose(&pool);
	for invalid_case: int = 0; invalid_case < 6; invalid_case += 1
	{
		points: [4]math.Vector3 = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
		switch invalid_case
		{
			case 0: points = {};
			case 1: points = {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}};
			case 2: points[3] = {1, 1, 0};
			case 3: points[3].x = core_math.nan_f32();
			case 4: points[3].y = core_math.inf_f32(1);
			case 5: points[3].z = core_math.inf_f32(-1);
		}
		hull: simulation.Convex_Hull;
		center: math.Vector3 = {9, 8, 7};
		testing.expect_value(t, simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], len(points), &pool), simulation.Physics_Status.Invalid_Description);
		testing.expect_value(t, hull.points.memory, nil);
		testing.expect_value(t, center, math.Vector3{9, 8, 7});
	}
}

Hull_Builder_Allocation_Probe :: struct
{
	backing: mem.Allocator,
	requests: int,
	fail_at: int,
}

hull_builder_test_allocator :: proc (
	data: rawptr, mode: mem.Allocator_Mode, size, alignment: int,
	old_memory: rawptr, old_size: int,
	location: runtime.Source_Code_Location = #caller_location,
) -> ([]byte, mem.Allocator_Error)
{
	probe: ^Hull_Builder_Allocation_Probe = (^Hull_Builder_Allocation_Probe)(data);
	if mode == .Alloc || mode == .Alloc_Non_Zeroed || mode == .Resize || mode == .Resize_Non_Zeroed
	{
		probe.requests += 1;
		if probe.fail_at > 0 && probe.requests >= probe.fail_at
		{
			return nil, .Out_Of_Memory;
		}
	}
	return probe.backing.procedure(probe.backing.data, mode, size, alignment, old_memory, old_size, location);
}

@(test)
hull_edge_lookup_preserves_wide_keys_and_bounds_probes :: proc(t: ^testing.T)
{
	// deliberate low-bit aliases, large i32 IDs and an initially count-zero
	// seed distinguish occupancy from incidence. a full table also forces a
	// missing lookup to wrap and terminate instead of running indefinitely
	endpoints: [8][2]i32 = {
		{0, 1}, {0, 65537}, {65536, 65537}, {1, 2},
		{65537, 65538}, {max(i32) - 1, max(i32)},
		{0, max(i32)}, {1 << 30, (1 << 30) + 1},
	};
	capacities: [2]int = {8, 16};
	for case_index: int = 0; case_index < len(capacities); case_index += 1
	{
		capacity: int = capacities[case_index];
		records: [8]simulation.Hull_Builder_Edge_Count;
		slots: [16]i32;
		for index: int = 0; index < len(endpoints); index += 1
		{
			a: i32 = endpoints[index][0];
			b: i32 = endpoints[index][1];
			record, slot: int;
			record, slot = simulation.hull_builder_find_edge_record(&records[0], &slots[0], capacity, b, a);
			testing.expect_value(t, record, -1);
			if !testing.expect(t, slot >= 0 && slot < capacity)
			{
				return;
			}
			testing.expect_value(t, slots[slot], i32(0));
			records[index] = {a, b, i32(index)};
			slots[slot] = i32(index + 1);
			for prior: int = 0; prior <= index; prior += 1
			{
				record, slot = simulation.hull_builder_find_edge_record(&records[0], &slots[0], capacity, endpoints[prior][0], endpoints[prior][1]);
				if !testing.expect_value(t, record, prior) || !testing.expect(t, slot >= 0 && slot < capacity)
				{
					return;
				}
				testing.expect_value(t, slots[slot], i32(prior + 1));
				record, slot = simulation.hull_builder_find_edge_record(&records[0], &slots[0], capacity, endpoints[prior][1], endpoints[prior][0]);
				if !testing.expect_value(t, record, prior) || !testing.expect(t, slot >= 0 && slot < capacity)
				{
					return;
				}
				testing.expect_value(t, slots[slot], i32(prior + 1));
			}
		}
		record, slot: int;
		record, slot = simulation.hull_builder_find_edge_record(&records[0], &slots[0], capacity, max(i32) - 2, max(i32));
		testing.expect_value(t, record, -1);
		if capacity == len(endpoints)
		{
			testing.expect_value(t, slot, -1);
		}
		else
		{
			if !testing.expect(t, slot >= 0 && slot < capacity)
			{
				return;
			}
			testing.expect_value(t, slots[slot], i32(0));
		}
	}
}

@(test)
hull_builder_capacity_arithmetic_rejects_overflow_without_allocation :: proc(t: ^testing.T)
{
	probe: Hull_Builder_Allocation_Probe = {backing=context.allocator};
	pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&pool, {procedure=hull_builder_test_allocator, data=&probe}, 128), memory.Memory_Status.Ok)
	{
		return;
	}
	defer _ = memory.buffer_pool_dispose(&pool);
	// work records are the largest linear request. reject just beyond its
	// admitted span and each integer narrowing/wrapping boundary before reads
	maximum_inputs: int = (1 << memory.MAXIMUM_SPAN_SIZE_POWER) / (12 * size_of(simulation.Hull_Builder_Edge));
	counts: [7]int = {maximum_inputs + 1, 1 << 30, int(max(i32)), int(max(i32)) + 1, 1 << 32, max(int) / 2 + 1, max(int)};
	points: [4]math.Vector3 = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
	for index: int = 0; index < len(counts); index += 1
	{
		probe.requests = 0;
		probe.fail_at = 1;
		hull: simulation.Convex_Hull = {point_count=73};
		center: math.Vector3 = {9, 8, 7};
		status: simulation.Physics_Status = simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], counts[index], &pool);
		testing.expect_value(t, status, simulation.Physics_Status.Capacity_Missing);
		testing.expectf(t, probe.requests == 0, "count=%d reached allocator %d times", counts[index], probe.requests);
		testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), u64(0));
		testing.expect_value(t, hull.point_count, i32(73));
		testing.expect_value(t, hull.points.memory, nil);
		testing.expect_value(t, center, math.Vector3{9, 8, 7});
	}
	// at the exact bound, admission succeeds and the rejecting allocator is
	// reached. no huge buffer is allocated and the small pointer is never read
	probe.requests = 0;
	hull: simulation.Convex_Hull;
	center: math.Vector3;
	testing.expect_value(t, simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], maximum_inputs, &pool), simulation.Physics_Status.Capacity_Missing);
	testing.expect_value(t, probe.requests, 1);
}

@(test)
hull_builder_scratch_scales_with_live_topology :: proc(t: ^testing.T)
{
	counts: [6]int = {32, 128, 512, 2048, 8192, 32768};
	previous_backing: u64 = 0;
	for case_index: int = 0; case_index < len(counts); case_index += 1
	{
		count: int = counts[case_index];
		points: []math.Vector3 = make([]math.Vector3, count);
		defer delete(points);
		for index: int = 0; index < count; index += 1
		{
			point: math.Vector3;
			if index < 8
			{
				point = {f32(2 * (index & 1) - 1), f32(2 * ((index >> 1) & 1) - 1), f32(2 * ((index >> 2) & 1) - 1)};
			}
			else
			{
				point = {f32(index % 7 - 3) * 0.125, f32(index % 11 - 5) * 0.0625, f32(index % 13 - 6) * 0.0625};
			}
			points[count - 1 - index] = point;
		}
		pool: memory.Buffer_Pool;
		testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
		defer _ = memory.buffer_pool_dispose(&pool);
		hull: simulation.Convex_Hull;
		center: math.Vector3;
		if !testing.expect_value(t, simulation.convex_hull_create_from_point_cloud(&hull, &center, raw_data(points), count, &pool), simulation.Physics_Status.Ok)
		{
			return;
		}
		// count physical pool blocks while output and returned scratch coexist.
		// the conservative linear envelope includes rounding, not just live bytes
		backing: u64 = memory.buffer_pool_total_allocated_byte_count(&pool);
		if !testing.expectf(t, backing <= u64(1024 * count + 4096), "count=%d retained=%d exceeds linear scratch envelope", count, backing)
		{
			_ = simulation.convex_hull_dispose(&hull, &pool);
			return;
		}
		if previous_backing > 0
		{
			testing.expect(t, backing <= 5 * previous_backing);
		}
		previous_backing = backing;
		testing.expect_value(t, hull.face_vertex_indices.length, i32(24));
		expect_compacted_cloud_geometry(t, &hull, center, points, 8, 8, &pool);
		testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
	}
	// wide polygon faces and a valid thin prism exercise geometric growth
	// beyond multiple power-of-two boundaries without assuming triangular faces
	side_counts: [3]int = {6, 16, 64};
	heights: [2]f32 = {1, 0.001};
	for side_index: int = 0; side_index < len(side_counts); side_index += 1
	{
		sides: int = side_counts[side_index];
		for height_index: int = 0; height_index < len(heights); height_index += 1
		{
			height: f32 = heights[height_index];
			points: [128]math.Vector3;
			for side: int = 0; side < sides; side += 1
			{
				angle: f64 = 2 * core_math.PI * f64(side) / f64(sides);
				points[side * 2] = {f32(core_math.cos(angle)), f32(core_math.sin(angle)), -height};
				points[side * 2 + 1] = {points[side * 2].x, points[side * 2].y, height};
			}
			pool: memory.Buffer_Pool;
			testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
			defer _ = memory.buffer_pool_dispose(&pool);
			hull: simulation.Convex_Hull;
			center: math.Vector3;
			status: simulation.Physics_Status = simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], 2 * sides, &pool);
			if !testing.expectf(t, status == .Ok, "sides=%d half-height=%g status=%v", sides, height, status)
			{
				return;
			}
			testing.expect_value(t, hull.face_vertex_indices.length, i32(6 * sides));
			expect_compacted_cloud_geometry(t, &hull, center, points[:2 * sides], 2 * sides, f64(sides) * core_math.sin(2 * core_math.PI / f64(sides)) * f64(height), &pool);
			testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
		}
	}
}

@(test)
hull_builder_growth_failure_returns_scratch_without_publishing :: proc(t: ^testing.T)
{
	points: [64]math.Vector3;
	for index: int = 0; index < len(points); index += 1
	{
		z: f64 = 1 - 2 * (f64(index) + 0.5) / f64(len(points));
		radius: f64 = core_math.sqrt(1 - z * z);
		angle: f64 = f64(index) * core_math.PI * (3 - core_math.sqrt(f64(5)));
		points[index] = {f32(radius * core_math.cos(angle)), f32(radius * core_math.sin(angle)), f32(z)};
	}
	request_limit: int = 0;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		defer mem.tracking_allocator_destroy(&tracker);
		probe: Hull_Builder_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		pool: memory.Buffer_Pool;
		if !testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&pool, {procedure=hull_builder_test_allocator, data=&probe}, 128), memory.Memory_Status.Ok)
		{
			return;
		}
		probe.requests = 0;
		probe.fail_at = failure;
		hull: simulation.Convex_Hull;
		center: math.Vector3 = {9, 8, 7};
		status: simulation.Physics_Status = simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], len(points), &pool);
		if failure == 0
		{
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			request_limit = probe.requests;
			testing.expect(t, hull.face_vertex_indices.length > 256);
			testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
		}
		else
		{
			testing.expectf(t, status == .Capacity_Missing, "allocation failure=%d status=%v", failure, status);
			testing.expect_value(t, hull.points.memory, nil);
			testing.expect_value(t, center, math.Vector3{9, 8, 7});
			// every acquired scratch slot must have been returned before retry
			for power: int = 0; power <= memory.MAXIMUM_SPAN_SIZE_POWER; power += 1
			{
				testing.expect_value(t, pool.pools[power].free_count, pool.pools[power].next_slot);
			}
			probe.fail_at = 0;
			testing.expect_value(t, simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], len(points), &pool), simulation.Physics_Status.Ok);
			testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
		}
		testing.expect_value(t, memory.buffer_pool_dispose(&pool), memory.Memory_Status.Ok);
		testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	}
}
