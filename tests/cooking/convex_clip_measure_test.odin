package cooking_tests

import "core:math"
import "core:testing"
import cooking "entasis:cooking"
import physics "entasis:physics"

// frozen O01 measurement algorithm: evaluate every edge/vertex norm and square
// root. the shared vector helpers are unchanged. this is a test-only numerical
// oracle, not a second runtime path or a selector for production behavior
clip_measure_reference :: proc "contextless" (
	polytope: ^cooking.Convex_Clip_Polytope, cut: ^cooking.Convex_Clip_Result, side: cooking.Convex_Plane_Side,
) -> (f64, cooking.Convex_Clip_Status)
{
	if len(polytope.vertices) < 4 || len(polytope.faces) < 4
	{
		return 0, .Numerical_Failure;
	}
	scale: f64 = cut.topology.scale;
	origin: physics.Vector3 = polytope.vertices[0].position;
	tolerance: f64 = max(8 * f64(math.F32_EPSILON), cut.tolerance / scale);
	volume: f64 = 0;
	for face_index: int = 0; face_index < len(polytope.faces); face_index += 1
	{
		face: cooking.Convex_Clip_Face = polytope.faces[face_index];
		ring: []i32 = polytope.indices[int(face.start):int(face.start) + int(face.count)];
		anchor: physics.Vector3 = polytope.vertices[int(ring[0])].position;
		area: [3]f64;
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			b: [3]f64 = cooking.convex_clip_relative64(polytope.vertices[int(ring[index])].position, anchor, scale);
			c: [3]f64 = cooking.convex_clip_relative64(polytope.vertices[int(ring[index + 1])].position, anchor, scale);
			area += cooking.convex_clip_cross64(b, c);
		}
		length: f64 = math.sqrt(cooking.convex_clip_dot64(area, area));
		if !(length > 0)
		{
			return 0, .Numerical_Failure;
		}
		normal: [3]f64 = area / length;
		if face.source_face == -1 && cooking.convex_clip_dot64(normal, cut.normal) * f64(side) >= 0
		{
			return 0, .Numerical_Failure;
		}
		for index: int = 0; index < len(polytope.vertices); index += 1
		{
			value: [3]f64 = cooking.convex_clip_relative64(polytope.vertices[index].position, anchor, scale);
			if cooking.convex_clip_dot64(normal, value) > tolerance
			{
				return 0, .Numerical_Failure;
			}
		}
		for index: int = 0; index < len(ring); index += 1
		{
			next: int = index + 1;
			if next == len(ring)
			{
				next = 0;
			}
			a: physics.Vector3 = polytope.vertices[int(ring[index])].position;
			b: physics.Vector3 = polytope.vertices[int(ring[next])].position;
			if a.x == b.x && a.y == b.y && a.z == b.z
			{
				// different canonical IDs collapsed to one f32 point. do not invent
				// a cross-face weld or silently remove one side's boundary
				return 0, .Numerical_Failure;
			}
			value: [3]f64 = cooking.convex_clip_relative64(a, anchor, scale);
			if abs(cooking.convex_clip_dot64(normal, value)) > tolerance
			{
				return 0, .Numerical_Failure;
			}
			// every polygon vertex must lie on the inside of every directed edge.
			// the global enclosure check alone does not reject a crossed face ring
			edge: [3]f64 = cooking.convex_clip_relative64(b, a, scale);
			for other: int = 0; other < len(ring); other += 1
			{
				delta: [3]f64 = cooking.convex_clip_relative64(polytope.vertices[int(ring[other])].position, a, scale);
				turn: [3]f64 = cooking.convex_clip_cross64(edge, delta);
				if cooking.convex_clip_dot64(normal, turn) < -64 * math.F64_EPSILON * math.sqrt(cooking.convex_clip_dot64(edge, edge) * cooking.convex_clip_dot64(delta, delta))
				{
					return 0, .Numerical_Failure;
				}
			}
		}
		a: [3]f64 = cooking.convex_clip_relative64(anchor, origin, scale);
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			b: [3]f64 = cooking.convex_clip_relative64(polytope.vertices[int(ring[index])].position, origin, scale);
			c: [3]f64 = cooking.convex_clip_relative64(polytope.vertices[int(ring[index + 1])].position, origin, scale);
			volume += cooking.convex_clip_dot64(a, cooking.convex_clip_cross64(b, c)) / 6;
		}
	}
	if !(volume > 0)
	{
		return 0, .Numerical_Failure;
	}
	return volume, .Ok;
}

// compare status and the complete f64 result, including the failure return
clip_measure_compare :: proc (
	t: ^testing.T, polytope: ^cooking.Convex_Clip_Polytope,
	cut: ^cooking.Convex_Clip_Result, side: cooking.Convex_Plane_Side,
)
{
	expected, actual: f64;
	expected_status, actual_status: cooking.Convex_Clip_Status;
	expected, expected_status = clip_measure_reference(polytope, cut, side);
	actual, actual_status = cooking.convex_clip_polytope_measure(polytope, cut, side);
	testing.expect_value(t, actual_status, expected_status);
	testing.expect_value(t, transmute(u64)actual, transmute(u64)expected);
}

@(test)
clipped_measure_matches_reference_on_emitted_halves :: proc (t: ^testing.T)
{
	scales: [7]f32 = {1e-30, 1e-12, 0.03125, 1, 64, 1e12, 1e30};
	planes: [9]cooking.Convex_Clip_Plane = {
		{normal={1, 0, 0}}, {normal={0, 1, 0}}, {normal={0, 0, -1}},
		{normal={1, 1, 0}}, {normal={1, 1, 1}}, {normal={0.31, 0.93, -0.57}, offset=0.11},
		{normal={-0.811, 0.193, 0.331}, offset=-0.183},
		{normal={1, 0, 0}, offset=0.99999}, {normal={1, 1, 1}, offset=1},
	};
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
				if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
				{
					continue;
				}
				if !testing.expect_value(t, cut.kind, cooking.Convex_Cut_Kind.Split)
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
					clip_measure_compare(t, &polytope, &cut, cooking.Convex_Plane_Side(1 - 2 * half));
				}
			}
		}
	}
}

// a bounded explicit prism makes polygon winding and tiny dents independent of
// the point-cloud hull builder. init only at its final address. all index ranges
// remain valid even in the deliberately invalid geometric-admission cases
Clip_Measure_Prism :: struct
{
	vertices: [128]cooking.Convex_Clip_Vertex,
	faces: [66]cooking.Convex_Clip_Face,
	indices: [384]i32,
	polytope: cooking.Convex_Clip_Polytope,
	topology: cooking.Convex_Clip_Topology,
	cut: cooking.Convex_Clip_Result,
}

clip_measure_prism_init :: proc (fixture: ^Clip_Measure_Prism, polygon: [][2]f32, scale: f32 = 1)
{
	count: int = len(polygon);
	for point, index in polygon
	{
		fixture.vertices[index] = {position={point[0] * scale, point[1] * scale, -scale}, source_id=i32(index)};
		fixture.vertices[index + count] = {position={point[0] * scale, point[1] * scale, scale}, source_id=i32(index + count)};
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

@(test)
clipped_measure_matches_reference_for_polygon_degrees_and_faults :: proc (t: ^testing.T)
{
	counts: [15]int = {3, 4, 5, 6, 7, 8, 9, 15, 16, 17, 31, 32, 33, 63, 64};
	scales: [3]f32 = {1e-30, 1, 1e30};
	for count in counts
	{
		for scale in scales
		{
			polygon: [64][2]f32;
			for index: int = 0; index < count; index += 1
			{
				angle: f64 = 2 * math.PI * f64(index) / f64(count) + 0.19;
				polygon[index] = {f32(math.cos(angle)), f32(math.sin(angle))};
			}
			fixture: Clip_Measure_Prism;
			clip_measure_prism_init(&fixture, polygon[:count], scale);
			volume: f64;
			status: cooking.Convex_Clip_Status;
			volume, status = cooking.convex_clip_polytope_measure(&fixture.polytope, &fixture.cut, .Front);
			testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
			testing.expect(t, volume > 0);
			clip_measure_compare(t, &fixture.polytope, &fixture.cut, .Front);
			// every cyclic start exercises the wrapped endpoint exclusion. face
			// triangulation order may change. each order must match O01 exactly
			for shift: int = 1; shift < count; shift += 1
			{
				first: i32 = fixture.indices[0];
				for index: int = 0; index + 1 < count; index += 1
				{
					fixture.indices[index] = fixture.indices[index + 1];
				}
				fixture.indices[count - 1] = first;
				clip_measure_compare(t, &fixture.polytope, &fixture.cut, .Front);
			}
			// opposite winding for one closed face must still fail admission
			for index: int = 0; index < count / 2; index += 1
			{
				fixture.indices[index], fixture.indices[count - 1 - index] = fixture.indices[count - 1 - index], fixture.indices[index];
			}
			clip_measure_compare(t, &fixture.polytope, &fixture.cut, .Front);
			_, status = cooking.convex_clip_polytope_measure(&fixture.polytope, &fixture.cut, .Front);
			testing.expect_value(t, status, cooking.Convex_Clip_Status.Numerical_Failure);
			clip_measure_prism_init(&fixture, polygon[:count], scale);
			fixture.vertices[1].position = fixture.vertices[0].position;
			clip_measure_compare(t, &fixture.polytope, &fixture.cut, .Front);
			_, status = cooking.convex_clip_polytope_measure(&fixture.polytope, &fixture.cut, .Front);
			testing.expect_value(t, status, cooking.Convex_Clip_Status.Numerical_Failure);
			if count >= 4
			{
				clip_measure_prism_init(&fixture, polygon[:count], scale);
				fixture.indices[1], fixture.indices[2] = fixture.indices[2], fixture.indices[1];
				clip_measure_compare(t, &fixture.polytope, &fixture.cut, .Front);
				_, status = cooking.convex_clip_polytope_measure(&fixture.polytope, &fixture.cut, .Front);
				testing.expect_value(t, status, cooking.Convex_Clip_Status.Numerical_Failure);
			}
		}
	}
}

@(test)
clipped_measure_preserves_negative_turn_tolerance_boundary :: proc (t: ^testing.T)
{
	dents: [12]f32 = {-1e-5, -1e-12, -1e-18, -0.0, 0, 1e-30, 1e-18, 1e-16, 1e-14, 2e-14, 1e-12, 1e-5};
	accepted, rejected: int;
	for dent in dents
	{
		polygon: [5][2]f32 = {{-1, 0}, {0, dent}, {1, 0}, {1, 1}, {-1, 1}};
		fixture: Clip_Measure_Prism;
		clip_measure_prism_init(&fixture, polygon[:]);
		clip_measure_compare(t, &fixture.polytope, &fixture.cut, .Front);
		status: cooking.Convex_Clip_Status;
		_, status = cooking.convex_clip_polytope_measure(&fixture.polytope, &fixture.cut, .Front);
		if status == .Ok
		{
			accepted += 1;
		}
		else
		{
			rejected += 1;
		}
		if dent == 1e-12 || dent == 1e-5
		{
			testing.expect_value(t, status, cooking.Convex_Clip_Status.Numerical_Failure);
		}
		if dent == 0 || dent == 1e-18
		{
			testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		}
	}
	testing.expect(t, accepted > 0 && rejected > 0);
}
