// public hull-construction qualification after the D11 algorithm decision
package shapes_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import "core:testing"
import core_math "core:math"
import "core:math/linalg"
import simulation "entasis:internal/simulation"

Hull_Qualification_Cloud :: enum
{
	Surface,
	Interior,
}

hull_fill_qualification_cloud :: proc "contextless" (
	points: []math.Vector3, kind: Hull_Qualification_Cloud, scale: f32, order: int, random_seed: u32 = 41011,
)
{
	state: u32 = random_seed;
	for index: int = 0; index < len(points); index += 1
	{
		point: math.Vector3;
		switch kind
		{
		case .Surface:
			z: f64 = 1 - 2 * (f64(index) + 0.5) / f64(len(points));
			radius: f64 = core_math.sqrt(1 - z * z);
			angle: f64 = f64(index) * 2.399963229728653;
			point = {f32(radius * core_math.cos(angle)), f32(radius * core_math.sin(angle)), f32(z)};
		case .Interior:
			state = state * 1664525 + 1013904223;
			point.x = f32(state >> 8) / 8388608 - 1;
			state = state * 1664525 + 1013904223;
			point.y = f32(state >> 8) / 8388608 - 1;
			state = state * 1664525 + 1013904223;
			point.z = f32(state >> 8) / 8388608 - 1;
		}
		point = {(point.x + f32(order) * 17) * scale, (point.y - f32(order) * 23) * scale, point.z * scale};
		position: int = index;
		if order != 0
		{
			position = len(points) - 1 - index;
		}
		points[position] = point;
	}
}

// independent f64 simplex integration from published vertices, not the quick
// workspace's planes, COM or the runtime f32 tetrahedron/inertia procedures
hull_emitted_moments :: proc "contextless" (
	hull: ^simulation.Convex_Hull, scale: f64,
) -> (volume: f64, center: [3]f64, covariance: [3][3]f64)
{
	for fi: int = 0; fi < int(hull.face_start_indices.length); fi += 1
	{
		start: int = int(hull.face_start_indices.memory[fi]);
		end: int = int(hull.face_vertex_indices.length);
		if fi + 1 < int(hull.face_start_indices.length)
		{
			end = int(hull.face_start_indices.memory[fi + 1]);
		}
		pa: math.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[start]));
		a: [3]f64 = {f64(pa.x) / scale, f64(pa.y) / scale, f64(pa.z) / scale};
		for ii: int = start + 1; ii < end - 1; ii += 1
		{
			pb: math.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[ii]));
			pc: math.Vector3 = simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[ii + 1]));
			b: [3]f64 = {f64(pb.x) / scale, f64(pb.y) / scale, f64(pb.z) / scale};
			c: [3]f64 = {f64(pc.x) / scale, f64(pc.y) / scale, f64(pc.z) / scale};
			v: f64 = linalg.dot(a, linalg.cross(b, c)) / 6;
			sum: [3]f64 = a + b + c;
			volume += v;
			center += v * sum / 4;
			for row: int = 0; row < 3; row += 1
			{
				for column: int = 0; column < 3; column += 1
				{
					covariance[row][column] += v / 20 * (sum[row] * sum[column] +
						a[row] * a[column] + b[row] * b[column] + c[row] * c[column]);
				}
			}
		}
	}
	center /= volume;
	for row: int = 0; row < 3; row += 1
	{
		for column: int = 0; column < 3; column += 1
		{
			covariance[row][column] = covariance[row][column] / volume - center[row] * center[column];
		}
	}
	return;
}

hull_expect_cooked_geometry :: proc (
	t: ^testing.T, hull: ^simulation.Convex_Hull, center: math.Vector3, input: []math.Vector3,
	scale, support_tolerance: f64,
)
{
	point_count: int = int(hull.point_count);
	face_count: int = int(hull.face_start_indices.length);
	total: int = int(hull.face_vertex_indices.length);
	if !testing.expect(t, point_count >= 4 && face_count >= 4 && total >= 12)
	{
		return;
	}
	seen: []u8 = make([]u8, point_count);
	defer delete(seen);
	for fi: int = 0; fi < face_count; fi += 1
	{
		start: int = int(hull.face_start_indices.memory[fi]);
		end: int = total;
		if fi + 1 < face_count
		{
			end = int(hull.face_start_indices.memory[fi + 1]);
		}
		if !testing.expect(t, start >= 0 && end <= total && end - start >= 3)
		{
			return;
		}
		normal: math.Vector3;
		offset: f32;
		normal, offset = simulation.convex_hull_get_face_plane(hull, fi);
		n: [3]f64 = {f64(normal.x), f64(normal.y), f64(normal.z)};
		testing.expect(t, abs(linalg.dot(n, n) - 1) < 3e-6 && offset > 0);
		for ii: int = start; ii < end; ii += 1
		{
			from: i32 = hull.face_vertex_indices.memory[ii];
			to: i32 = hull.face_vertex_indices.memory[start + (ii - start + 1) % (end - start)];
			if !testing.expect(t, from >= 0 && from < hull.point_count && to >= 0 && to < hull.point_count && from != to)
			{
				return;
			}
			seen[from] = 1;
			reverse_count: int = 0;
			for ofi: int = 0; ofi < face_count; ofi += 1
			{
				os: int = int(hull.face_start_indices.memory[ofi]);
				oe: int = total;
				if ofi + 1 < face_count
				{
					oe = int(hull.face_start_indices.memory[ofi + 1]);
				}
				for oi: int = os; oi < oe; oi += 1
				{
					if hull.face_vertex_indices.memory[oi] == to && hull.face_vertex_indices.memory[os + (oi - os + 1) % (oe - os)] == from
					{
						reverse_count += 1;
					}
				}
			}
			testing.expect_value(t, reverse_count, 1);
			p: math.Vector3 = simulation.convex_hull_get_point(hull, int(from));
			d: f64 = (n[0] * f64(p.x) + n[1] * f64(p.y)) + n[2] * f64(p.z) - f64(offset);
			testing.expectf(t, abs(d) / scale <= 8e-6, "nonplanar polygon face=%d distance=%g", fi, d / scale);
		}
		for pi: int = 0; pi < point_count; pi += 1
		{
			p: math.Vector3 = simulation.convex_hull_get_point(hull, pi);
			d: f64 = (n[0] * f64(p.x) + n[1] * f64(p.y)) + n[2] * f64(p.z) - f64(offset);
			testing.expect(t, d / scale <= 8e-6);
		}
	}
	testing.expect_value(t, point_count - total / 2 + face_count, 2);
	for pi: int = 0; pi < point_count; pi += 1
	{
		testing.expect_value(t, seen[pi], u8(1));
	}
	for pi: int = point_count; pi < int(hull.points.length) * wide.PRODUCTION_LANE_COUNT; pi += 1
	{
		testing.expect_value(t, simulation.convex_hull_get_point(hull, pi), simulation.convex_hull_get_point(hull, 0));
	}
	for fi: int = face_count; fi < int(hull.bounding_planes.length) * wide.PRODUCTION_LANE_COUNT; fi += 1
	{
		n: math.Vector3;
		o: f32;
		n, o = simulation.convex_hull_get_face_plane(hull, fi);
		testing.expect_value(t, n, math.Vector3{});
		testing.expect_value(t, o, -f32(core_math.F32_MAX));
	}
	for sample: int = 0; sample < 134; sample += 1
	{
		z: f64 = 1 - 2 * (f64(sample % 128) + 0.5) / 128;
		r: f64 = core_math.sqrt(1 - z * z);
		direction: math.Vector3 = {f32(r * core_math.cos(f64(sample) * 2.399963229728653)), f32(r * core_math.sin(f64(sample) * 2.399963229728653)), f32(z)};
		if sample < 6
		{
			direction = {};
			switch sample / 2
			{
			case 0: direction.x = f32(2 * (sample % 2) - 1);
			case 1: direction.y = f32(2 * (sample % 2) - 1);
			case 2: direction.z = f32(2 * (sample % 2) - 1);
			}
		}
		expected: f64 = -core_math.F64_MAX;
		for pi: int = 0; pi < len(input); pi += 1
		{
			p: math.Vector3 = input[pi];
			d: f64 = (f64(p.x) - f64(center.x)) * f64(direction.x) +
				(f64(p.y) - f64(center.y)) * f64(direction.y) + (f64(p.z) - f64(center.z)) * f64(direction.z);
			expected = max(expected, d);
		}
		p: math.Vector3 = simulation.convex_hull_support_trusted(hull, direction);
		actual: f64 = (f64(p.x) * f64(direction.x) + f64(p.y) * f64(direction.y)) + f64(p.z) * f64(direction.z);
		error: f64 = 8 * f64(core_math.F32_EPSILON) * max(scale, abs(f64(center.x)), abs(f64(center.y)), abs(f64(center.z)));
		testing.expectf(t, expected - actual <= support_tolerance * scale + error && actual - expected <= error,
			"support gap=%g scale=%g tolerance=%g", expected - actual, scale, support_tolerance * scale + error);
	}
	volume: f64;
	local_center: [3]f64;
	covariance: [3][3]f64;
	volume, local_center, covariance = hull_emitted_moments(hull, scale);
	testing.expect(t, volume > 0);
	for axis: int = 0; axis < 3; axis += 1
	{
		testing.expect(t, abs(local_center[axis]) < 4e-6);
	}
	inertia: simulation.Body_Inertia;
	status: simulation.Physics_Status;
	inertia, status = simulation.convex_hull_inertia(hull, 1);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	a: math.Symmetric3x3 = inertia.inverse_inertia_tensor;
	inverse: [3][3]f64 = {{f64(a.xx), f64(a.yx), f64(a.zx)}, {f64(a.yx), f64(a.yy), f64(a.zy)}, {f64(a.zx), f64(a.zy), f64(a.zz)}};
	trace: f64 = covariance[0][0] + covariance[1][1] + covariance[2][2];
	for row: int = 0; row < 3; row += 1
	{
		for column: int = 0; column < 3; column += 1
		{
			product: f64 = 0;
			for k: int = 0; k < 3; k += 1
			{
				entry: f64 = -covariance[k][column];
				if k == column
				{
					entry += trace;
				}
				product += inverse[row][k] * entry * scale * scale;
			}
			expected: f64 = 0;
			if row == column
			{
				expected = 1;
			}
			testing.expectf(t, abs(product - expected) < 2e-4, "inertia product[%d,%d]=%g", row, column, product);
		}
	}
	bounds: simulation.Shape_Bounds = simulation.convex_hull_bounds(hull, math.quaternion_identity());
	for sample: int = 0; sample < 17; sample += 1
	{
		angle: f64 = f64(sample) * core_math.PI / 8;
		expansion: f32 = simulation.broad_phase_angular_bounds_expansion(f32(angle), 1, bounds.maximum_radius, bounds.maximum_angular_expansion);
		for pi: int = 0; pi < point_count; pi += 1
		{
			p: math.Vector3 = simulation.convex_hull_get_point(hull, pi);
			x: f64 = f64(p.x) * core_math.cos(angle) - f64(p.y) * core_math.sin(angle);
			y: f64 = f64(p.x) * core_math.sin(angle) + f64(p.y) * core_math.cos(angle);
			gap: f64 = max(f64(bounds.min.x) - f64(expansion) - x, x - f64(bounds.max.x) - f64(expansion),
				f64(bounds.min.y) - f64(expansion) - y, y - f64(bounds.max.y) - f64(expansion));
			testing.expect(t, gap / scale <= 8e-6);
		}
	}
}

// small general-position surface clouds only. enumerate all source triples and
// accept supporting planes by testing every other source point. this independent
// O(N^4) test oracle does not use either hull builder's emitted face selection
hull_surface_source_moments :: proc "contextless" (
	input: []math.Vector3, scale: f64,
) -> (volume: f64, center: [3]f64, covariance: [3][3]f64)
{
	origin: [3]f64 = {f64(input[0].x) / scale, f64(input[0].y) / scale, f64(input[0].z) / scale};
	for ia: int = 0; ia < len(input) - 2; ia += 1
	{
		a: [3]f64 = {f64(input[ia].x) / scale, f64(input[ia].y) / scale, f64(input[ia].z) / scale};
		a -= origin;
		for ib: int = ia + 1; ib < len(input) - 1; ib += 1
		{
			for ic: int = ib + 1; ic < len(input); ic += 1
			{
				b: [3]f64 = {f64(input[ib].x) / scale, f64(input[ib].y) / scale, f64(input[ib].z) / scale};
				c: [3]f64 = {f64(input[ic].x) / scale, f64(input[ic].y) / scale, f64(input[ic].z) / scale};
				b -= origin;
				c -= origin;
				normal: [3]f64 = linalg.cross(b - a, c - a);
				if linalg.dot(normal, normal) < 1e-20
				{
					continue;
				}
				positive, negative: int;
				for pi: int = 0; pi < len(input); pi += 1
				{
					if pi == ia || pi == ib || pi == ic
					{
						continue;
					}
					p: [3]f64 = {f64(input[pi].x) / scale, f64(input[pi].y) / scale, f64(input[pi].z) / scale};
					d: f64 = linalg.dot(normal, p - origin - a);
					if d > 1e-12
					{
						positive += 1;
					}
					else if d < -1e-12
					{
						negative += 1;
					}
				}
				if (positive > 0 && negative > 0) || positive + negative == 0
				{
					continue;
				}
				if positive > 0
				{
					b, c = c, b;
				}
				v: f64 = linalg.dot(a, linalg.cross(b, c)) / 6;
				sum: [3]f64 = a + b + c;
				volume += v;
				center += v * sum / 4;
				for row: int = 0; row < 3; row += 1
				{
					for column: int = 0; column < 3; column += 1
					{
						covariance[row][column] += v / 20 * (sum[row] * sum[column] +
							a[row] * a[column] + b[row] * b[column] + c[row] * c[column]);
					}
				}
			}
		}
	}
	center /= volume;
	for row: int = 0; row < 3; row += 1
	{
		for column: int = 0; column < 3; column += 1
		{
			covariance[row][column] = covariance[row][column] / volume - center[row] * center[column];
		}
	}
	center += origin;
	return;
}

// distinct almost-coplanar triangles are not duplicates. on the 12-point
// fixture the former plane-only test discarded two facets, then manufactured
// closed edge counts. source-triple mass and actual reverse incidence catch
// the defect even though the unchanged support vertex set looks correct
@(test)
wrapping_near_coplanar_faces_preserve_closed_topology_and_mass :: proc (t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	defer _ = memory.buffer_pool_dispose(&pool);
	counts: [5]int = {12, 8, 16, 24, 32};
	scales: [3]f32 = {0.5, 1, 4};
	points: [32]math.Vector3;
	for count in counts
	{
		for scale in scales
		{
			for order: int = 0; order < 2; order += 1
			{
				hull_fill_qualification_cloud(points[:count], .Surface, scale, order);
				hull: simulation.Convex_Hull;
				center: math.Vector3;
				status: simulation.Physics_Status = simulation.convex_hull_create_from_point_cloud(
					&hull, &center, &points[0], count, &pool);
				if !testing.expectf(t, status == .Ok, "n=%d scale=%g order=%d status=%v", count, scale, order, status)
				{
					return;
				}
				testing.expect_value(t, hull.face_start_indices.length, i32(2 * count - 4));
				hull_expect_cooked_geometry(t, &hull, center, points[:count], f64(scale), 2e-6);
				volume: f64;
				local_center: [3]f64;
				covariance: [3][3]f64;
				volume, local_center, covariance = hull_emitted_moments(&hull, f64(scale));
				expected_volume: f64;
				expected_center: [3]f64;
				expected_covariance: [3][3]f64;
				expected_volume, expected_center, expected_covariance = hull_surface_source_moments(points[:count], f64(scale));
				testing.expectf(t, abs(volume - expected_volume) < 3e-5 * expected_volume,
					"n=%d volume=%g source-volume=%g", count, volume, expected_volume);
				actual_center: [3]f64 = {f64(center.x) / f64(scale), f64(center.y) / f64(scale), f64(center.z) / f64(scale)};
				for axis: int = 0; axis < 3; axis += 1
				{
					testing.expect(t, abs(actual_center[axis] - expected_center[axis]) < 2e-5);
					for column: int = 0; column < 3; column += 1
					{
						testing.expect(t, abs(covariance[axis][column] - expected_covariance[axis][column]) < 4e-5);
					}
				}
				testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
			}
		}
	}
}

// these two larger source clouds exposed the same duplicate-plane failure as
// surface_12. their source-based oracle values are retained with D11 evidence.
// reverse incidence, original-source containment and mass are checked here
@(test)
wrapping_large_clouds_preserve_incidence_and_source_volume :: proc (t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	defer _ = memory.buffer_pool_dispose(&pool);
	points: [512]math.Vector3;
	kinds: [2]Hull_Qualification_Cloud = {.Surface, .Interior};
	counts: [2]int = {256, 512};
	expected_faces: [2]i32 = {508, 92};
	expected_volumes: [2]f64 = {4.093072301208586, 7.377079681720808};
	for kind, fixture in kinds
	{
		count: int = counts[fixture];
		hull_fill_qualification_cloud(points[:count], kind, 1, 0);
		hull: simulation.Convex_Hull;
		center: math.Vector3;
		status: simulation.Physics_Status = simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], count, &pool);
		if !testing.expect_value(t, status, simulation.Physics_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, hull.face_start_indices.length, expected_faces[fixture]);
		hull_expect_cooked_geometry(t, &hull, center, points[:count], 1, 2e-6);
		volume: f64;
		local_center: [3]f64;
		covariance: [3][3]f64;
		volume, local_center, covariance = hull_emitted_moments(&hull, 1);
		testing.expect(t, abs(volume - expected_volumes[fixture]) < 1e-6);
		for fi: int = 0; fi < int(hull.face_start_indices.length); fi += 1
		{
			normal: math.Vector3;
			offset: f32;
			normal, offset = simulation.convex_hull_get_face_plane(&hull, fi);
			for pi: int = 0; pi < count; pi += 1
			{
				p: math.Vector3 = points[pi];
				gap: f64 = f64(normal.x) * (f64(p.x) - f64(center.x)) +
					f64(normal.y) * (f64(p.y) - f64(center.y)) +
					f64(normal.z) * (f64(p.z) - f64(center.z)) - f64(offset);
				testing.expect(t, gap < 2e-6);
			}
		}
		testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
	}
}

// analytic affine cube: large translation used to corrupt world-origin f32
// first moments. all input coefficients and translations are binary-exact
@(test)
wrapping_local_mass_is_translation_covariant :: proc (t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	defer _ = memory.buffer_pool_dispose(&pool);
	translations: [3]math.Vector3 = {{0, 0, 0}, {1024, -2048, 4096}, {-512, 256, -1024}};
	rows: [3][3]f64 = {{1.5, 0.25, 0}, {0, 0.75, 0.125}, {0, 0, 0.5}};
	for translation in translations
	{
		points: [8]math.Vector3;
		for pi: int = 0; pi < len(points); pi += 1
		{
			p: math.Vector3 = {f32((pi & 1) * 2 - 1), f32(((pi >> 1) & 1) * 2 - 1), f32(((pi >> 2) & 1) * 2 - 1)};
			points[pi] = {translation.x + 1.5 * p.x + 0.25 * p.y, translation.y + 0.75 * p.y + 0.125 * p.z, translation.z + 0.5 * p.z};
		}
		hull: simulation.Convex_Hull;
		center: math.Vector3;
		if !testing.expect_value(t, simulation.convex_hull_create_from_point_cloud(&hull, &center, &points[0], len(points), &pool), simulation.Physics_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, center, translation);
		hull_expect_cooked_geometry(t, &hull, center, points[:], 1, 2e-6);
		volume: f64;
		local_center: [3]f64;
		covariance: [3][3]f64;
		volume, local_center, covariance = hull_emitted_moments(&hull, 1);
		testing.expect(t, abs(volume - 4.5) < 1e-6);
		for row: int = 0; row < 3; row += 1
		{
			for column: int = 0; column < 3; column += 1
			{
				expected: f64 = linalg.dot(rows[row], rows[column]) / 3;
				testing.expect(t, abs(covariance[row][column] - expected) < 1e-6);
			}
		}
		testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
	}
}
