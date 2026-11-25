package cooking_tests

import memory "entasis:memory"
import wide "entasis:internal/wide"

import "core:math"
import linalg "core:math/linalg"
import "core:testing"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// scalar admission traversal shares the current center and native constructor
// exact mass preparation retains its checked-tensor f64 inverse. independent
// physical integration stays in fracture_test_check_half, and native plane
// geometry is checked below rather than compared to this shared constructor
fracture_native_reference :: proc (
	ctx: ^cooking.Cooking_Context, polytope: cooking.Convex_Clip_Polytope, mass: f32,
	points: []physics.Vector3, starts, indices: []i32, normalized: [][3]f64,
) -> (cooking.Cooked_Cut_Half, physics.Status, cooking.Cooked_Cut_Rejection_Reason)
{
	result: cooking.Cooked_Cut_Half;
	tensor: physics.Symmetric3x3;
	status: physics.Status;
	reason: cooking.Cooked_Cut_Rejection_Reason;
	result.cooked.center, tensor, result.volume, status, reason = cooking.cooked_cut_center_points(polytope, mass, points, normalized);
	if status != .Ok
	{
		return {}, status, reason;
	}
	if result.volume <= f64(simulation.CONVEX_HULL_MINIMUM_VOLUME)
	{
		return {}, .Invalid_Description, .Below_Minimum_Volume;
	}
	for face, face_index in polytope.faces
	{
		starts[face_index] = face.start;
	}
	for value, index in polytope.indices
	{
		indices[index] = value;
	}
	status = simulation.convex_hull_create(&result.cooked.hull, raw_data(points), len(points),
		raw_data(starts), len(starts), raw_data(indices), len(indices), &ctx.pool);
	if status != .Ok
	{
		return {}, status, .None;
	}
	ordinary: matrix[3, 3]f64;
	ordinary[0, 0], ordinary[1, 1], ordinary[2, 2] = f64(tensor.xx), f64(tensor.yy), f64(tensor.zz);
	ordinary[0, 1], ordinary[1, 0] = f64(tensor.yx), f64(tensor.yx);
	ordinary[0, 2], ordinary[2, 0] = f64(tensor.zx), f64(tensor.zx);
	ordinary[1, 2], ordinary[2, 1] = f64(tensor.zy), f64(tensor.zy);
	inverse: matrix[3, 3]f64 = linalg.inverse(ordinary);
	result.inertia.inverse_mass = 1/mass;
	result.inertia.inverse_inertia_tensor = {f32(inverse[0, 0]), f32(inverse[1, 0]), f32(inverse[1, 1]),
		f32(inverse[2, 0]), f32(inverse[2, 1]), f32(inverse[2, 2])};
	if (simulation.constraint_positive_finite(result.inertia.inverse_mass) == .Missing ||
		physics.compound_mass_tensor_validate(result.inertia.inverse_inertia_tensor) != .Ok ||
		physics.compound_mass_inverse_validate(tensor, result.inertia.inverse_inertia_tensor) != .Ok)
	{
		status = .Invalid_Description;
	}
	bounds: simulation.Shape_Bounds = simulation.convex_hull_bounds(&result.cooked.hull, {0, 0, 0, 1});
	if simulation.constraint_vector3_finite(bounds.min) == .Missing ||
		simulation.constraint_vector3_finite(bounds.max) == .Missing ||
		simulation.constraint_finite(bounds.maximum_radius) == .Missing ||
		simulation.constraint_finite(bounds.maximum_angular_expansion) == .Missing
	{
		status = .Invalid_Description;
	}
	scale: f64 = max(f64(bounds.max.x) - f64(bounds.min.x),
		max(f64(bounds.max.y) - f64(bounds.min.y), f64(bounds.max.z) - f64(bounds.min.z)));
	for face, face_index in polytope.faces
	{
		normal: physics.Vector3;
		offset: f32;
		normal, offset = simulation.convex_hull_get_face_plane(&result.cooked.hull, face_index);
		n: [3]f64 = {f64(normal.x), f64(normal.y), f64(normal.z)};
		if !(abs(cooking.convex_clip_dot64(n, n) - 1) <= 32 * math.F32_EPSILON) ||
			simulation.constraint_finite(offset) == .Missing
		{
			status = .Invalid_Description;
			break;
		}
		a: physics.Vector3 = points[int(indices[int(face.start)])];
		for point in points
		{
			if cooking.convex_clip_dot64(n, cooking.convex_clip_relative64(point, a, 1)) > 32 * math.F32_EPSILON * scale
			{
				status = .Invalid_Description;
			}
		}
		for index: int = 0; index < int(face.count); index += 1
		{
			next: int = index + 1;
			if next == int(face.count)
			{
				next = 0;
			}
			p: physics.Vector3 = points[int(indices[int(face.start) + index])];
			q: physics.Vector3 = points[int(indices[int(face.start) + next])];
			if (p.x == q.x && p.y == q.y && p.z == q.z) ||
				abs(cooking.convex_clip_dot64(n, cooking.convex_clip_relative64(p, a, 1))) > 32 * math.F32_EPSILON * scale
			{
				status = .Invalid_Description;
			}
		}
	}
	if status != .Ok
	{
		_ = simulation.convex_hull_dispose(&result.cooked.hull, &ctx.pool);
		return {}, status, .None;
	}
	result.mass = mass;
	result.inertia_tensor = tensor;
	return result, .Ok, .None;
}

fracture_native_compare :: proc (
	t: ^testing.T, polytope: cooking.Convex_Clip_Polytope, mass: f32,
) -> physics.Status
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 128, 1), physics.Status.Ok)
	{
		return .Capacity_Missing;
	}
	defer cooking.cooking_context_destroy(&ctx);
	// exact-size live slices have guards on both ends. the normalization column
	// changes meaning inside the candidate. only its ownership bounds are fixed
	n: int = len(polytope.vertices);
	f: int = len(polytope.faces);
	i: int = len(polytope.indices);
	source_vertices: []cooking.Convex_Clip_Vertex = make([]cooking.Convex_Clip_Vertex, n);
	source_faces: []cooking.Convex_Clip_Face = make([]cooking.Convex_Clip_Face, f);
	source_indices: []i32 = make([]i32, i);
	defer delete(source_vertices);
	defer delete(source_faces);
	defer delete(source_indices);
	for vertex, index in polytope.vertices
	{
		source_vertices[index] = vertex;
	}
	for face, index in polytope.faces
	{
		source_faces[index] = face;
	}
	for value, index in polytope.indices
	{
		source_indices[index] = value;
	}
	expected_points: []physics.Vector3 = make([]physics.Vector3, n + 2);
	actual_points: []physics.Vector3 = make([]physics.Vector3, n + 2);
	expected_scratch: [][3]f64 = make([][3]f64, n + 2);
	actual_scratch: [][3]f64 = make([][3]f64, n + 2);
	expected_starts: []i32 = make([]i32, f + 2);
	actual_starts: []i32 = make([]i32, f + 2);
	expected_indices: []i32 = make([]i32, i + 2);
	actual_indices: []i32 = make([]i32, i + 2);
	defer delete(expected_points);
	defer delete(actual_points);
	defer delete(expected_scratch);
	defer delete(actual_scratch);
	defer delete(expected_starts);
	defer delete(actual_starts);
	defer delete(expected_indices);
	defer delete(actual_indices);
	guard_indices: [2]int = {0, n + 1};
	point_guard: physics.Vector3 = {123.5, -999.25, 0.375};
	scratch_guard: [3]f64 = {12345.25, -987.5, 0.0625};
	for index in guard_indices
	{
		expected_points[index] = point_guard;
		actual_points[index] = point_guard;
		expected_scratch[index] = scratch_guard;
		actual_scratch[index] = scratch_guard;
	}
	expected_starts[0], actual_starts[0] = -991, -991;
	expected_starts[f + 1], actual_starts[f + 1] = -991, -991;
	expected_indices[0], actual_indices[0] = -991, -991;
	expected_indices[i + 1], actual_indices[i + 1] = -991, -991;
	expected, actual: cooking.Cooked_Cut_Half;
	expected_status, actual_status: physics.Status;
	expected_reason, actual_reason: cooking.Cooked_Cut_Rejection_Reason;
	expected, expected_status, expected_reason = fracture_native_reference(&ctx, polytope, mass,
		expected_points[1:n + 1], expected_starts[1:f + 1], expected_indices[1:i + 1], expected_scratch[1:n + 1]);
	actual, actual_status, actual_reason = cooking.cooked_cut_native_half(&ctx, polytope, mass,
		actual_points[1:n + 1], actual_starts[1:f + 1], actual_indices[1:i + 1], actual_scratch[1:n + 1]);
	testing.expect_value(t, actual_status, expected_status);
	testing.expect_value(t, actual_reason, expected_reason);
	testing.expect_value(t, transmute([3]u32)actual.cooked.center, transmute([3]u32)expected.cooked.center);
	testing.expect_value(t, transmute([6]u32)actual.inertia.inverse_inertia_tensor, transmute([6]u32)expected.inertia.inverse_inertia_tensor);
	testing.expect_value(t, transmute([6]u32)actual.inertia_tensor, transmute([6]u32)expected.inertia_tensor);
	testing.expect_value(t, transmute(u32)actual.inertia.inverse_mass, transmute(u32)expected.inertia.inverse_mass);
	testing.expect_value(t, transmute(u32)actual.mass, transmute(u32)expected.mass);
	testing.expect_value(t, transmute(u64)actual.volume, transmute(u64)expected.volume);
	for point, index in actual_points
	{
		testing.expect_value(t, transmute([3]u32)point, transmute([3]u32)expected_points[index]);
	}
	// rejected scratch has no interior-value contract
	if actual_status == .Ok && expected_status == .Ok
	{
		for value, index in actual_starts
		{
			testing.expect_value(t, value, expected_starts[index]);
		}
		for value, index in actual_indices
		{
			testing.expect_value(t, value, expected_indices[index]);
		}
	}
	for vertex, index in polytope.vertices
	{
		testing.expect_value(t, vertex, source_vertices[index]);
	}
	for face, index in polytope.faces
	{
		testing.expect_value(t, face, source_faces[index]);
	}
	for value, index in polytope.indices
	{
		testing.expect_value(t, value, source_indices[index]);
	}
	for index in guard_indices
	{
		testing.expect_value(t, transmute([3]u32)actual_points[index], transmute([3]u32)point_guard);
		testing.expect_value(t, transmute([3]u64)actual_scratch[index], transmute([3]u64)scratch_guard);
		testing.expect_value(t, transmute([3]u64)expected_scratch[index], transmute([3]u64)scratch_guard);
	}
	testing.expect_value(t, actual_starts[0], i32(-991));
	testing.expect_value(t, actual_starts[f + 1], i32(-991));
	testing.expect_value(t, actual_indices[0], i32(-991));
	testing.expect_value(t, actual_indices[i + 1], i32(-991));
	if actual_status == .Ok && expected_status == .Ok
	{
		a: ^simulation.Convex_Hull = &actual.cooked.hull;
		b: ^simulation.Convex_Hull = &expected.cooked.hull;
		testing.expect_value(t, a.point_count, b.point_count);
		testing.expect_value(t, a.points.length, b.points.length);
		testing.expect_value(t, a.bounding_planes.length, b.bounding_planes.length);
		testing.expect_value(t, a.face_start_indices.length, b.face_start_indices.length);
		testing.expect_value(t, a.face_vertex_indices.length, b.face_vertex_indices.length);
		for index: int = 0; index < int(a.points.length) * wide.PRODUCTION_LANE_COUNT; index += 1
		{
			p: physics.Vector3 = simulation.convex_hull_get_point(a, index);
			q: physics.Vector3 = simulation.convex_hull_get_point(b, index);
			testing.expect_value(t, transmute([3]u32)p, transmute([3]u32)q);
		}
		lower, upper: [3]f64;
		for index: int = 0; index < n; index += 1
		{
			p: physics.Vector3 = simulation.convex_hull_get_point(a, index);
			point: [3]f64 = {f64(p.x), f64(p.y), f64(p.z)};
			testing.expect_value(t, simulation.constraint_vector3_finite(p), simulation.Reference_State.Present);
			if index == 0
			{
				lower, upper = point, point;
			}
			else
			{
				for axis: int = 0; axis < 3; axis += 1
				{
					lower[axis] = min(lower[axis], point[axis]);
					upper[axis] = max(upper[axis], point[axis]);
				}
			}
		}
		scale: f64 = max(upper[0]-lower[0], upper[1]-lower[1], upper[2]-lower[2]);
		tolerance: f64 = 32*math.F32_EPSILON*scale;
		for face, face_index in polytope.faces
		{
			normal: physics.Vector3;
			offset: f32;
			normal, offset = simulation.convex_hull_get_face_plane(a, face_index);
			plane: [3]f64 = {f64(normal.x), f64(normal.y), f64(normal.z)};
			testing.expect_value(t, simulation.constraint_vector3_finite(normal), simulation.Reference_State.Present);
			testing.expect_value(t, simulation.constraint_finite(offset), simulation.Reference_State.Present);
			testing.expect(t, abs(cooking.convex_clip_dot64(plane, plane)-1) <= 32*math.F32_EPSILON);
			for point_index: int = 0; point_index < n; point_index += 1
			{
				point: physics.Vector3 = simulation.convex_hull_get_point(a, point_index);
				position: [3]f64 = {f64(point.x), f64(point.y), f64(point.z)};
				testing.expect(t, cooking.convex_clip_dot64(plane, position)-f64(offset) <= tolerance);
			}
			for id in polytope.indices[int(face.start):int(face.start+face.count)]
			{
				point: physics.Vector3 = simulation.convex_hull_get_point(a, int(id));
				position: [3]f64 = {f64(point.x), f64(point.y), f64(point.z)};
				testing.expect(t, abs(cooking.convex_clip_dot64(plane, position)-f64(offset)) <= tolerance);
			}
		}
		for index: int = f; index < int(a.bounding_planes.length)*wide.PRODUCTION_LANE_COUNT; index += 1
		{
			normal: physics.Vector3;
			offset: f32;
			normal, offset = simulation.convex_hull_get_face_plane(a, index);
			testing.expect_value(t, normal, physics.Vector3{});
			testing.expect_value(t, offset, -f32(math.F32_MAX));
		}
		for index: int = 0; index < int(a.face_start_indices.length); index += 1
		{
			testing.expect_value(t, a.face_start_indices.memory[index], polytope.faces[index].start);
		}
		for index: int = 0; index < int(a.face_vertex_indices.length); index += 1
		{
			testing.expect_value(t, a.face_vertex_indices.memory[index], polytope.indices[index]);
		}
	}
	if expected_status == .Ok
	{
		testing.expect_value(t, simulation.convex_hull_dispose(&expected.cooked.hull, &ctx.pool), physics.Status.Ok);
	}
	if actual_status == .Ok
	{
		testing.expect_value(t, simulation.convex_hull_dispose(&actual.cooked.hull, &ctx.pool), physics.Status.Ok);
	}
	for power: int = 0; power <= memory.MAXIMUM_SPAN_SIZE_POWER; power += 1
	{
		testing.expect_value(t, ctx.pool.pools[power].free_count, ctx.pool.pools[power].next_slot);
	}
	testing.expect_value(t, ctx.live_assets, 0);
	return actual_status;
}

@(test)
cooked_cut_native_matches_scalar_checks_on_emitted_halves :: proc (t: ^testing.T)
{
	fracture_compare_emitted_halves(t, fracture_native_compare);
}

@(test)
cooked_cut_native_matches_scalar_checks_for_long_rings_and_origins :: proc (t: ^testing.T)
{
	fracture_compare_long_rings_and_origins(t, fracture_native_compare);
}

@(test)
cooked_cut_native_preserves_thin_collinear_and_rejection_results :: proc (t: ^testing.T)
{
	fracture_compare_thin_collinear_inputs(t, fracture_native_compare);
}
