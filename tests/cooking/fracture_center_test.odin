package cooking_tests

import "core:math"
import "core:testing"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// frozen O02 integration, including repeated fan normalization and zero-volume
// tetrahedra. this test-only oracle checks status, f64 volume and all narrowed bits
fracture_center_reference :: proc "contextless" (
	polytope: cooking.Convex_Clip_Polytope, mass: f32, points: []physics.Vector3,
) -> (physics.Vector3, physics.Symmetric3x3, f64, physics.Status)
{
	origin: physics.Vector3 = polytope.vertices[0].position;
	lower, upper: [3]f64;
	for vertex in polytope.vertices
	{
		p: [3]f64 = cooking.convex_clip_relative64(vertex.position, origin, 1);
		for axis: int = 0; axis < 3; axis += 1
		{
			lower[axis] = min(lower[axis], p[axis]);
			upper[axis] = max(upper[axis], p[axis]);
		}
	}
	extent: [3]f64 = upper - lower;
	scale: f64 = max(extent[0], max(extent[1], extent[2]));
	volume: f64;
	first: [3]f64;
	for face in polytope.faces
	{
		ring: []i32 = polytope.indices[int(face.start):int(face.start) + int(face.count)];
		a: [3]f64 = cooking.convex_clip_relative64(polytope.vertices[int(ring[0])].position, origin, scale);
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			b: [3]f64 = cooking.convex_clip_relative64(polytope.vertices[int(ring[index])].position, origin, scale);
			c: [3]f64 = cooking.convex_clip_relative64(polytope.vertices[int(ring[index + 1])].position, origin, scale);
			v: f64 = cooking.convex_clip_dot64(a, cooking.convex_clip_cross64(b, c)) / 6;
			volume += v;
			first += (a + b + c) * v;
		}
	}
	if !(volume > 0 && volume <= math.F64_MAX)
	{
		return {}, {}, 0, .Invalid_Description;
	}
	center64: [3]f64 = [3]f64{f64(origin.x), f64(origin.y), f64(origin.z)} + first * (scale / (4 * volume));
	center: physics.Vector3 = {f32(center64[0]), f32(center64[1]), f32(center64[2])};
	if simulation.constraint_vector3_finite(center) == .Missing
	{
		return {}, {}, 0, .Invalid_Description;
	}
	center64 = {f64(center.x), f64(center.y), f64(center.z)};
	for vertex, index in polytope.vertices
	{
		p: [3]f64 = {f64(vertex.position.x), f64(vertex.position.y), f64(vertex.position.z)};
		local: [3]f64 = p - center64;
		points[index] = {f32(local[0]), f32(local[1]), f32(local[2])};
		actual: [3]f64 = {f64(points[index].x), f64(points[index].y), f64(points[index].z)};
		for axis: int = 0; axis < 3; axis += 1
		{
			// axis-local bounds prevent loss on a thin axis being hidden by a long
			// axis or a large source translation. no point is dropped or projected
			if !(abs(actual[axis] - local[axis]) <= 4 * math.F32_EPSILON * extent[axis])
			{
				return {}, {}, 0, .Invalid_Description;
			}
		}
	}
	volume = 0;
	first = {};
	second: [3][3]f64;
	for face in polytope.faces
	{
		ring: []i32 = polytope.indices[int(face.start):int(face.start) + int(face.count)];
		a: [3]f64 = cooking.convex_clip_relative64(points[int(ring[0])], {}, scale);
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			b: [3]f64 = cooking.convex_clip_relative64(points[int(ring[index])], {}, scale);
			c: [3]f64 = cooking.convex_clip_relative64(points[int(ring[index + 1])], {}, scale);
			v: f64 = cooking.convex_clip_dot64(a, cooking.convex_clip_cross64(b, c)) / 6;
			sum: [3]f64 = a + b + c;
			volume += v;
			first += sum * v;
			for row: int = 0; row < 3; row += 1
			{
				for column: int = 0; column <= row; column += 1
				{
					second[row][column] += (sum[row] * sum[column] + a[row] * a[column] +
						b[row] * b[column] + c[row] * c[column]) * (v / 20);
				}
			}
		}
	}
	actual_volume: f64 = volume * scale * scale * scale;
	if !(actual_volume > 0 && actual_volume <= math.F64_MAX) ||
		abs(actual_volume / polytope.volume - 1) > 64 * math.F32_EPSILON
	{
		return {}, {}, 0, .Invalid_Description;
	}
	for axis: int = 0; axis < 3; axis += 1
	{
		if abs(first[axis] * scale / (4 * volume)) > 16 * math.F32_EPSILON * extent[axis]
		{
			// a representable source does not imply a representable f32 COM pose
			return {}, {}, 0, .Invalid_Description;
		}
	}
	factor: f64 = f64(mass) * scale * scale / volume;
	tensor: physics.Symmetric3x3 = {
		f32((second[1][1] + second[2][2]) * factor), f32(-second[1][0] * factor),
		f32((second[0][0] + second[2][2]) * factor), f32(-second[2][0] * factor),
		f32(-second[2][1] * factor), f32((second[0][0] + second[1][1]) * factor),
	};
	return center, tensor, actual_volume, physics.compound_mass_tensor_validate(tensor);
}

fracture_center_compare :: proc (
	t: ^testing.T, polytope: cooking.Convex_Clip_Polytope, mass: f32,
) -> physics.Status
{
	expected_points, actual_points: [256]physics.Vector3;
	normalized: [256][3]f64;
	expected_center, actual_center: physics.Vector3;
	expected_tensor, actual_tensor: physics.Symmetric3x3;
	expected_volume, actual_volume: f64;
	expected_status, actual_status: physics.Status;
	expected_center, expected_tensor, expected_volume, expected_status = fracture_center_reference(
		polytope, mass, expected_points[:len(polytope.vertices)]);
	actual_center, actual_tensor, actual_volume, actual_status, _ = cooking.cooked_cut_center_points(
		polytope, mass, actual_points[:len(polytope.vertices)], normalized[:len(polytope.vertices)]);
	testing.expect_value(t, actual_status, expected_status);
	testing.expect_value(t, transmute([3]u32)actual_center, transmute([3]u32)expected_center);
	testing.expect_value(t, transmute([6]u32)actual_tensor, transmute([6]u32)expected_tensor);
	testing.expect_value(t, transmute(u64)actual_volume, transmute(u64)expected_volume);
	for point, index in actual_points[:len(polytope.vertices)]
	{
		testing.expect_value(t, transmute([3]u32)point, transmute([3]u32)expected_points[index]);
	}
	return actual_status;
}

@(test)
cooked_cut_center_matches_o02_on_emitted_halves :: proc (t: ^testing.T)
{
	fracture_compare_emitted_halves(t, fracture_center_compare);
}

@(test)
cooked_cut_center_matches_o02_for_long_fans_and_origins :: proc (t: ^testing.T)
{
	fracture_compare_long_rings_and_origins(t, fracture_center_compare);
}

@(test)
cooked_cut_center_preserves_thin_collinear_and_rejection_results :: proc (t: ^testing.T)
{
	fracture_compare_thin_collinear_inputs(t, fracture_center_compare);
}

Fracture_Compare_Proc :: proc (t: ^testing.T, polytope: cooking.Convex_Clip_Polytope, mass: f32) -> physics.Status;

fracture_compare_emitted_halves :: proc (t: ^testing.T, compare: Fracture_Compare_Proc)
{
	scales: [7]f32 = {1e-30, 1e-12, 0.03125, 1, 64, 1e12, 1e30};
	planes: [9]cooking.Convex_Clip_Plane = {
		{normal={1, 0, 0}}, {normal={0, 1, 0}}, {normal={0, 0, -1}},
		{normal={1, 1, 0}}, {normal={1, 1, 1}}, {normal={0.31, 0.93, -0.57}, offset=0.11},
		{normal={-0.811, 0.193, 0.331}, offset=-0.183},
		{normal={1, 0, 0}, offset=0.99999}, {normal={1, 1, 1}, offset=1},
	};
	masses: [3]f32 = {0.00001, 3, 1e30};
	admitted, rejected: int;
	for scale in scales
	{
		for translation: int = 0; translation < 3; translation += 1
		{
			offset: physics.Vector3 = {f32(translation) * scale, -2 * f32(translation) * scale, f32(translation) * scale};
			fixture: Clip_Halves_Test_Fixture;
			if !testing.expect_value(t, clip_halves_test_init(&fixture, {scale, scale, scale}, offset), cooking.Convex_Clip_Status.Ok)
			{
				return;
			}
			for source_plane in planes
			{
				plane: cooking.Convex_Clip_Plane = source_plane;
				plane.offset = source_plane.offset * f64(scale) +
					(f64(plane.normal.x) * f64(offset.x) + f64(plane.normal.y) * f64(offset.y)) + f64(plane.normal.z) * f64(offset.z);
				cut: cooking.Convex_Clip_Result;
				status: cooking.Convex_Clip_Status;
				cut, status = cooking.convex_clip_prepare(&fixture.topology, plane, &fixture.cut_workspace);
				if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok) ||
					!testing.expect_value(t, cut.kind, cooking.Convex_Cut_Kind.Split)
				{
					continue;
				}
				for half: int = 0; half < 2; half += 1
				{
					polytope: cooking.Convex_Clip_Polytope;
					polytope, status = cooking.convex_clip_half_emit(&cut, &fixture.halves_workspace, half, max(u64));
					if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
					{
						continue;
					}
					polytope.volume, status = cooking.convex_clip_polytope_measure(&polytope, &cut, cooking.Convex_Plane_Side(1 - 2 * half));
					if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
					{
						continue;
					}
					polytope.volume *= cut.topology.scale * cut.topology.scale * cut.topology.scale;
					for mass in masses
					{
						if compare(t, polytope, mass) == .Ok
						{
							admitted += 1;
						}
						else
						{
							rejected += 1;
						}
					}
				}
			}
		}
	}
	testing.expect(t, admitted > 0 && rejected > 0);
}

fracture_compare_long_rings_and_origins :: proc (t: ^testing.T, compare: Fracture_Compare_Proc)
{
	counts: [15]int = {3, 4, 5, 6, 7, 8, 9, 15, 16, 17, 31, 32, 33, 63, 64};
	scales: [5]f32 = {1e-12, 0.03125, 1, 64, 1e12};
	admitted: int;
	for count in counts
	{
		polygon: [64][2]f32;
		for index: int = 0; index < count; index += 1
		{
			angle: f64 = 2 * math.PI * f64(index) / f64(count) + 0.19;
			polygon[index] = {f32(math.cos(angle)), f32(math.sin(angle))};
		}
		for scale in scales
		{
			fixture: Clip_Measure_Prism;
			clip_measure_prism_init(&fixture, polygon[:count], scale);
			clip_status: cooking.Convex_Clip_Status;
			fixture.polytope.volume, clip_status = cooking.convex_clip_polytope_measure(&fixture.polytope, &fixture.cut, .Front);
			if !testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok)
			{
				continue;
			}
			fixture.polytope.volume *= fixture.topology.scale * fixture.topology.scale * fixture.topology.scale;
			for shift: int = 0; shift < count; shift += 1
			{
				if compare(t, fixture.polytope, 7) == .Ok
				{
					admitted += 1;
				}
				// relabel the closed product without altering geometry. this moves
				// the integration origin and changes which complete fans are zero
				first: cooking.Convex_Clip_Vertex = fixture.vertices[0];
				for index: int = 0; index + 1 < 2 * count; index += 1
				{
					fixture.vertices[index] = fixture.vertices[index + 1];
				}
				fixture.vertices[2 * count - 1] = first;
				for &index in fixture.polytope.indices
				{
					index -= 1;
					if index < 0
					{
						index += i32(2 * count);
					}
				}
				// rotate every face, including the long cap fans and side quads
				for face in fixture.polytope.faces
				{
					ring: []i32 = fixture.polytope.indices[int(face.start):int(face.start + face.count)];
					first_index: i32 = ring[0];
					for index: int = 0; index + 1 < len(ring); index += 1
					{
						ring[index] = ring[index + 1];
					}
					ring[len(ring) - 1] = first_index;
				}
			}
		}
	}
	testing.expect(t, admitted > 0);
}

fracture_compare_thin_collinear_inputs :: proc (t: ^testing.T, compare: Fracture_Compare_Proc)
{
	polygon: [5][2]f32 = {{-1, -0.0}, {0, 0}, {1, 0}, {1, 1}, {-1, 1}};
	thicknesses: [5]f32 = {1e-8, 1e-5, 0.001, 0.25, 1};
	masses: [4]f32 = {transmute(f32)u32(1), 0.125, 7, 1e30};
	admitted, rejected: int;
	for thickness in thicknesses
	{
		for translated: int = 0; translated < 3; translated += 1
		{
			fixture: Clip_Measure_Prism;
			clip_measure_prism_init(&fixture, polygon[:]);
			for &vertex in fixture.polytope.vertices
			{
				vertex.position.x += f32(translated) * 65536;
				vertex.position.y -= f32(translated) * 32768;
				vertex.position.z *= thickness;
			}
			clip_status: cooking.Convex_Clip_Status;
			fixture.polytope.volume, clip_status = cooking.convex_clip_polytope_measure(&fixture.polytope, &fixture.cut, .Front);
			if !testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok)
			{
				continue;
			}
			fixture.polytope.volume *= fixture.topology.scale * fixture.topology.scale * fixture.topology.scale;
			for mass in masses
			{
				if compare(t, fixture.polytope, mass) == .Ok
				{
					admitted += 1;
				}
				else
				{
					rejected += 1;
				}
			}
		}
	}
	testing.expect(t, admitted > 0 && rejected > 0);
}
