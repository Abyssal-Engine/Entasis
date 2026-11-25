package cooking_tests

import "core:math"
import "core:testing"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// frozen O05 center/mass integration. keep scalar expressions and ordering
// independent of the production SIMD code. this oracle is not a runtime path
fracture_moments_reference :: proc "contextless" (
	polytope: cooking.Convex_Clip_Polytope, mass: f32, points: []physics.Vector3, normalized: [][3]f64,
) -> (physics.Vector3, physics.Symmetric3x3, f64, physics.Status)
{
	origin: physics.Vector3 = polytope.vertices[0].position;
	lower, upper: [3]f64;
	for vertex, index in polytope.vertices
	{
		p: [3]f64 = cooking.convex_clip_relative64(vertex.position, origin, 1);
		normalized[index] = p;
		for axis: int = 0; axis < 3; axis += 1
		{
			lower[axis] = min(lower[axis], p[axis]);
			upper[axis] = max(upper[axis], p[axis]);
		}
	}
	extent: [3]f64 = upper - lower;
	scale: f64 = max(extent[0], max(extent[1], extent[2]));
	for &point in normalized
	{
		point /= scale;
	}
	volume: f64;
	first: [3]f64;
	for face in polytope.faces
	{
		ring: []i32 = polytope.indices[int(face.start):int(face.start) + int(face.count)];
		// the producer admits finite, bounded coordinates. a fan rooted at the
		// integration origin contributes exactly zero volume and first moment
		if ring[0] == 0
		{
			continue;
		}
		a: [3]f64 = normalized[int(ring[0])];
		b: [3]f64 = normalized[int(ring[1])];
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			c: [3]f64 = normalized[int(ring[index + 1])];
			v: f64 = cooking.convex_clip_dot64(a, cooking.convex_clip_cross64(b, c)) / 6;
			volume += v;
			first += (a + b + c) * v;
			b = c;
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
		normalized[index] = actual / scale;
	}
	volume = 0;
	first = {};
	second: [3][3]f64;
	for face in polytope.faces
	{
		ring: []i32 = polytope.indices[int(face.start):int(face.start) + int(face.count)];
		a: [3]f64 = normalized[int(ring[0])];
		b: [3]f64 = normalized[int(ring[1])];
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			c: [3]f64 = normalized[int(ring[index + 1])];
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
			b = c;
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

// exact-sized scalar backing intentionally places three-coordinate records at
// non-vector alignment. guards cover both ends. ASAN separately checks accesses
fracture_moments_compare :: proc (
	t: ^testing.T, polytope: cooking.Convex_Clip_Polytope, mass: f32, offset: int = 1,
) -> physics.Status
{
	count: int = len(polytope.vertices);
	expected_points: []physics.Vector3 = make([]physics.Vector3, count + offset + 1);
	actual_points: []physics.Vector3 = make([]physics.Vector3, count + offset + 1);
	expected_storage: []f64 = make([]f64, 3 * count + offset + 1);
	actual_storage: []f64 = make([]f64, 3 * count + offset + 1);
	defer delete(expected_points);
	defer delete(actual_points);
	defer delete(expected_storage);
	defer delete(actual_storage);
	point_guard: physics.Vector3 = {123.5, -999.25, 0.375};
	scratch_guard: f64 = -98765.125;
	for index: int = 0; index < offset; index += 1
	{
		expected_points[index], actual_points[index] = point_guard, point_guard;
		expected_storage[index], actual_storage[index] = scratch_guard, scratch_guard;
	}
	expected_points[count + offset], actual_points[count + offset] = point_guard, point_guard;
	expected_storage[3 * count + offset], actual_storage[3 * count + offset] = scratch_guard, scratch_guard;
	expected_scratch: [][3]f64 = (cast([^][3]f64)&expected_storage[offset])[:count];
	actual_scratch: [][3]f64 = (cast([^][3]f64)&actual_storage[offset])[:count];
	expected_center, actual_center: physics.Vector3;
	expected_tensor, actual_tensor: physics.Symmetric3x3;
	expected_volume, actual_volume: f64;
	expected_status, actual_status: physics.Status;
	expected_center, expected_tensor, expected_volume, expected_status = fracture_moments_reference(
		polytope, mass, expected_points[offset:offset + count], expected_scratch);
	actual_center, actual_tensor, actual_volume, actual_status, _ = cooking.cooked_cut_center_points(
		polytope, mass, actual_points[offset:offset + count], actual_scratch);
	testing.expect_value(t, actual_status, expected_status);
	testing.expect_value(t, transmute([3]u32)actual_center, transmute([3]u32)expected_center);
	testing.expect_value(t, transmute([6]u32)actual_tensor, transmute([6]u32)expected_tensor);
	testing.expect_value(t, transmute(u64)actual_volume, transmute(u64)expected_volume);
	for point, index in actual_points
	{
		testing.expect_value(t, transmute([3]u32)point, transmute([3]u32)expected_points[index]);
	}
	for value, index in actual_storage
	{
		testing.expect_value(t, transmute(u64)value, transmute(u64)expected_storage[index]);
	}
	for index: int = 0; index < offset; index += 1
	{
		testing.expect_value(t, actual_points[index], point_guard);
		testing.expect_value(t, actual_storage[index], scratch_guard);
	}
	testing.expect_value(t, actual_points[count + offset], point_guard);
	testing.expect_value(t, actual_storage[3 * count + offset], scratch_guard);
	return actual_status;
}

// bounded to the largest 256-vertex diagnostic, not a production storage policy
Fracture_Moments_Prism :: struct
{
	vertices: [256]cooking.Convex_Clip_Vertex,
	faces: [130]cooking.Convex_Clip_Face,
	indices: [768]i32,
	polytope: cooking.Convex_Clip_Polytope,
}

fracture_moments_prism_init :: proc (fixture: ^Fracture_Moments_Prism, count, variant: int)
{
	scales: [4]f64 = {1, 0.03125, 1e12, 1e-12};
	scale: f64 = scales[variant];
	thickness: f64 = 0.00025 if variant == 1 else 1;
	shift: int = (7 * count + variant * 13) % (2 * count);
	for index: int = 0; index < count; index += 1
	{
		angle: f64 = 2 * math.PI * f64(index) / f64(count) + 0.19;
		x: f64 = math.cos(angle);
		y: f64 = math.sin(angle);
		for end: int = 0; end < 2; end += 1
		{
			z: f64 = f64(2 * end - 1) * thickness;
			position: physics.Vector3 = {
				f32((1.1 * x + 0.31 * y - 0.23 * z + f64(variant) * 13) * scale),
				f32((0.19 * x + 0.97 * y + 0.29 * z - f64(variant) * 7) * scale),
				f32((-0.17 * x + 0.11 * y + 1.3 * z + f64(variant) * 3) * scale),
			};
			id: int = (index + end * count + shift) % (2 * count);
			fixture.vertices[id] = {position=position, source_id=i32(id)};
		}
		fixture.indices[index] = i32((count - 1 - index + shift) % (2 * count));
		fixture.indices[index + count] = i32((index + count + shift) % (2 * count));
	}
	fixture.faces[0] = {start=0, count=i32(count), source_face=0};
	fixture.faces[1] = {start=i32(count), count=i32(count), source_face=1};
	for index: int = 0; index < count; index += 1
	{
		next: int = (index + 1) % count;
		start: int = 2 * count + 4 * index;
		fixture.indices[start] = i32((index + shift) % (2 * count));
		fixture.indices[start + 1] = i32((next + shift) % (2 * count));
		fixture.indices[start + 2] = i32((next + count + shift) % (2 * count));
		fixture.indices[start + 3] = i32((index + count + shift) % (2 * count));
		fixture.faces[index + 2] = {start=i32(start), count=4, source_face=i32(index + 2)};
	}
	fixture.polytope = {
		vertices=fixture.vertices[:2 * count], faces=fixture.faces[:count + 2], indices=fixture.indices[:6 * count],
	};
	// change every fan root without changing its winding or geometric boundary
	for face, face_index in fixture.polytope.faces
	{
		ring: []i32 = fixture.polytope.indices[int(face.start):int(face.start + face.count)];
		rotation: int = (variant * 3 + face_index * 7) % len(ring);
		for turn: int = 0; turn < rotation; turn += 1
		{
			first: i32 = ring[0];
			for index: int = 0; index + 1 < len(ring); index += 1
			{
				ring[index] = ring[index + 1];
			}
			ring[len(ring) - 1] = first;
		}
	}
	// the existing independent four-corner integrator supplies physical volume
	fixture.polytope.volume, _, _ = fracture_test_mass_oracle(fixture.polytope, 3, {});
}

@(test)
cooked_cut_moments_match_o05_on_affine_fans :: proc (t: ^testing.T)
{
	masses: [3]f32 = {1e-20, 3, 1e20};
	admitted, rejected: int;
	for count: int = 3; count <= 128; count += 1
	{
		for variant: int = 0; variant < 4; variant += 1
		{
			fixture: Fracture_Moments_Prism;
			fracture_moments_prism_init(&fixture, count, variant);
			if !testing.expect(t, fixture.polytope.volume > 0)
			{
				return;
			}
			for mass in masses
			{
				if fracture_moments_compare(t, fixture.polytope, mass, 1 + (count + variant) % 4) == .Ok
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

@(test)
cooked_cut_moments_match_o05_on_emitted_halves :: proc (t: ^testing.T)
{
	scales: [5]f32 = {1e-30, 1e-12, 1, 1e12, 1e30};
	planes: [6]cooking.Convex_Clip_Plane = {
		{normal={1, 0, 0}}, {normal={0, 1, 0}}, {normal={1, 1, 1}},
		{normal={0.31, 0.93, -0.57}, offset=0.11},
		{normal={-0.811, 0.193, 0.331}, offset=-0.183},
		{normal={1, 0, 0}, offset=0.99999},
	};
	masses: [6]f32 = {transmute(f32)u32(1), math.F32_MIN, 1e-12, 1, 1e12, math.F32_MAX};
	admitted, rejected: int;
	for scale in scales
	{
		for translated: int = 0; translated < 3; translated += 1
		{
			offset: physics.Vector3 = {f32(translated) * scale, -2 * f32(translated) * scale, f32(translated) * scale};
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
					return;
				}
				for half: int = 0; half < 2; half += 1
				{
					polytope: cooking.Convex_Clip_Polytope;
					polytope, status = cooking.convex_clip_half_emit(&cut, &fixture.halves_workspace, half, max(u64));
					if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
					{
						return;
					}
					polytope.volume, status = cooking.convex_clip_polytope_measure(&polytope, &cut, cooking.Convex_Plane_Side(1 - 2 * half));
					if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
					{
						return;
					}
					polytope.volume *= cut.topology.scale * cut.topology.scale * cut.topology.scale;
					for mass in masses
					{
						if fracture_moments_compare(t, polytope, mass, 1 + (half + translated) % 4) == .Ok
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

@(test)
cooked_cut_native_matches_scalar_checks_on_affine_fans :: proc (t: ^testing.T)
{
	counts: [22]int = {3, 4, 5, 6, 7, 8, 9, 15, 16, 17, 31, 32, 33, 63, 64, 65, 95, 96, 97, 126, 127, 128};
	admitted, rejected: int;
	for count in counts
	{
		for variant: int = 0; variant < 4; variant += 1
		{
			fixture: Fracture_Moments_Prism;
			fracture_moments_prism_init(&fixture, count, variant);
			if fracture_native_compare(t, fixture.polytope, 3) == .Ok
			{
				admitted += 1;
			}
			else
			{
				rejected += 1;
			}
		}
	}
	testing.expect(t, admitted > 0 && rejected > 0);
}
