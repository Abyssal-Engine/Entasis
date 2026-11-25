package cooking_tests

import "core:math"
import "core:testing"
import cooking "entasis:cooking"
import physics "entasis:physics"

// explicit bounded topology extends the existing independent prism fixture to
// 128-sided caps and four additional, unreferenced support points. it never
// depends on the optimized native hull builder or on clipping admission
Clip_Batched_Measure_Prism :: struct
{
	vertices: [260]cooking.Convex_Clip_Vertex,
	faces: [130]cooking.Convex_Clip_Face,
	indices: [768]i32,
	polytope: cooking.Convex_Clip_Polytope,
	topology: cooking.Convex_Clip_Topology,
	cut: cooking.Convex_Clip_Result,
}

clip_batched_measure_prism_init :: proc (
	fixture: ^Clip_Batched_Measure_Prism, polygon: [][2]f32,
	scale: f32 = 1, offset: physics.Vector3 = {},
)
{
	count: int = len(polygon);
	for point, index in polygon
	{
		fixture.vertices[index] = {position={offset.x + point[0] * scale, offset.y + point[1] * scale, offset.z - scale}, source_id=i32(index)};
		fixture.vertices[index + count] = {position={offset.x + point[0] * scale, offset.y + point[1] * scale, offset.z + scale}, source_id=i32(index + count)};
		fixture.indices[index] = i32(count - 1 - index);
		fixture.indices[index + count] = i32(index + count);
	}
	fixture.faces[0] = {start=0, count=i32(count), source_face=0};
	fixture.faces[1] = {start=i32(count), count=i32(count), source_face=1};
	for index: int = 0; index < count; index += 1
	{
		next: int = index + 1;
		if next == count
		{
			next = 0;
		}
		start: int = 2 * count + 4 * index;
		fixture.indices[start] = i32(index);
		fixture.indices[start + 1] = i32(next);
		fixture.indices[start + 2] = i32(next + count);
		fixture.indices[start + 3] = i32(index + count);
		fixture.faces[index + 2] = {start=i32(start), count=4, source_face=i32(index + 2)};
	}
	fixture.polytope = {vertices=fixture.vertices[:2 * count], faces=fixture.faces[:count + 2], indices=fixture.indices[:6 * count]};
	fixture.topology = {scale=2 * f64(scale)};
	fixture.cut = {kind=.Split, topology=&fixture.topology, normal={0, 0, -1}, tolerance=16 * f64(math.F32_EPSILON) * f64(scale)};
}

// reuse the frozen, pre-optimization scalar oracle. it evaluates every ring
// vertex and the full square-root tolerance, independent of batch masks/tails
clip_batched_measure_compare :: proc (
	t: ^testing.T, fixture: ^Clip_Batched_Measure_Prism,
) -> cooking.Convex_Clip_Status
{
	expected, actual: f64;
	expected_status, actual_status: cooking.Convex_Clip_Status;
	expected, expected_status = clip_measure_reference(&fixture.polytope, &fixture.cut, .Front);
	actual, actual_status = cooking.convex_clip_polytope_measure(&fixture.polytope, &fixture.cut, .Front);
	testing.expect_value(t, actual_status, expected_status);
	testing.expect_value(t, transmute(u64)actual, transmute(u64)expected);
	return actual_status;
}

@(test)
clipped_measure_batches_preserve_large_rings_and_support_tails :: proc (t: ^testing.T)
{
	counts: [18]int = {3, 4, 5, 6, 7, 8, 9, 15, 16, 17, 31, 32, 33, 63, 64, 65, 127, 128};
	scales: [5]f32 = {1e-35, 1e-12, 1, 1e12, 1e30};
	tail_mask: u32;
	for count in counts
	{
		polygon: [128][2]f32;
		for index: int = 0; index < count; index += 1
		{
			angle: f64 = 2 * math.PI * f64(index) / f64(count) + 0.19;
			polygon[index] = {f32(math.cos(angle)), f32(math.sin(angle))};
		}
		for scale, scale_index in scales
		{
			offset: physics.Vector3 = {f32(scale_index) * scale, -2 * f32(scale_index) * scale, f32(scale_index) * scale};
			fixture: Clip_Batched_Measure_Prism;
			clip_batched_measure_prism_init(&fixture, polygon[:count], scale, offset);
			for extra: int = 0; extra < 4; extra += 1
			{
				for index: int = 0; index < extra; index += 1
				{
					fixture.vertices[2 * count + index] = {position=offset, source_id=i32(2 * count + index)};
				}
				fixture.polytope.vertices = fixture.vertices[:2 * count + extra];
				// deliberate outlier immediately beyond the declared view. it must
				// not be admitted as a vector lane or consulted by scalar cleanup
				fixture.vertices[2 * count + extra] = {position={offset.x, offset.y, offset.z - 8 * scale}};
				testing.expect_value(t, clip_batched_measure_compare(t, &fixture), cooking.Convex_Clip_Status.Ok);
				tail_mask |= u32(1) << u32(len(fixture.polytope.vertices) & 3);
			}
			fixture.polytope.vertices = fixture.vertices[:2 * count];
			for shift: int = 1; shift < count; shift += 1
			{
				first: i32 = fixture.indices[0];
				for index: int = 0; index + 1 < count; index += 1
				{
					fixture.indices[index] = fixture.indices[index + 1];
				}
				fixture.indices[count - 1] = first;
				testing.expect_value(t, clip_batched_measure_compare(t, &fixture), cooking.Convex_Clip_Status.Ok);
			}
		}
	}
	testing.expect_value(t, tail_mask, u32(15));
}

@(test)
clipped_measure_batches_preserve_negative_turn_boundaries :: proc (t: ^testing.T)
{
	dents: [12]f32 = {-1e-5, -1e-12, -1e-18, transmute(f32)u32(0x80000000), 0, 1e-30, 1e-18, 1e-16, 1e-14, 2e-14, 1e-12, 1e-5};
	accepted, rejected: int;
	for count: int = 6; count <= 17; count += 1
	{
		for dent_index: int = 1; dent_index < count - 3; dent_index += 1
		{
			for dent in dents
			{
				polygon: [17][2]f32;
				for index: int = 0; index < count - 2; index += 1
				{
					polygon[index] = {-1 + 2 * f32(index) / f32(count - 3), 0};
				}
				polygon[dent_index][1] = dent;
				polygon[count - 2] = {1, 1};
				polygon[count - 1] = {-1, 1};
				fixture: Clip_Batched_Measure_Prism;
				clip_batched_measure_prism_init(&fixture, polygon[:count]);
				for shift: int = 0; shift < count; shift += 1
				{
					status: cooking.Convex_Clip_Status = clip_batched_measure_compare(t, &fixture);
					if status == .Ok
					{
						accepted += 1;
					}
					else
					{
						rejected += 1;
					}
					if dent == 0
					{
						testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
					}
					first: i32 = fixture.indices[0];
					for index: int = 0; index + 1 < count; index += 1
					{
						fixture.indices[index] = fixture.indices[index + 1];
					}
					fixture.indices[count - 1] = first;
				}
			}
		}
	}
	testing.expect(t, accepted > 0 && rejected > 0);
}

@(test)
clipped_measure_batches_check_every_support_lane_and_threshold :: proc (t: ^testing.T)
{
	distances: [5]f32 = {0, 15 * math.F32_EPSILON, 16 * math.F32_EPSILON, 17 * math.F32_EPSILON, 0.5};
	accepted, rejected: int;
	for count: int = 3; count <= 10; count += 1
	{
		polygon: [10][2]f32;
		for index: int = 0; index < count; index += 1
		{
			angle: f64 = 2 * math.PI * f64(index) / f64(count) + 0.19;
			polygon[index] = {f32(math.cos(angle)), f32(math.sin(angle))};
		}
		for extra: int = 1; extra <= 4; extra += 1
		{
			fixture: Clip_Batched_Measure_Prism;
			clip_batched_measure_prism_init(&fixture, polygon[:count]);
			length: int = 2 * count + extra;
			fixture.polytope.vertices = fixture.vertices[:length];
			for distance in distances
			{
				for target: int = 0; target < length; target += 1
				{
					// place one unreferenced support point at every possible slot,
					// remapping the unchanged material topology around the swap
					fixture.vertices[length - 1].position = {0, 0, -1 - distance};
					fixture.vertices[target], fixture.vertices[length - 1] = fixture.vertices[length - 1], fixture.vertices[target];
					for &index in fixture.polytope.indices
					{
						if index == i32(target)
						{
							index = i32(length - 1);
						}
						else if index == i32(length - 1)
						{
							index = i32(target);
						}
					}
					status: cooking.Convex_Clip_Status = clip_batched_measure_compare(t, &fixture);
					if status == .Ok
					{
						accepted += 1;
					}
					else
					{
						rejected += 1;
					}
					if distance == 0.5
					{
						testing.expect_value(t, status, cooking.Convex_Clip_Status.Numerical_Failure);
					}
					fixture.vertices[target], fixture.vertices[length - 1] = fixture.vertices[length - 1], fixture.vertices[target];
					for &index in fixture.polytope.indices
					{
						if index == i32(target)
						{
							index = i32(length - 1);
						}
						else if index == i32(length - 1)
						{
							index = i32(target);
						}
					}
				}
			}
		}
	}
	testing.expect(t, accepted > 0 && rejected > 0);
}
