package cooking_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:intrinsics"
import "base:runtime"
import core_math "core:math"
import "core:mem"
import linalg "core:math/linalg"
import "core:simd"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

fracture_test_prepare :: proc (
	fixture: ^Clip_Halves_Test_Fixture, plane: cooking.Convex_Clip_Plane = {normal={1, 0, 0}},
) -> (cooking.Convex_Clip_Halves, cooking.Convex_Clip_Status)
{
	cut: cooking.Convex_Clip_Result;
	status: cooking.Convex_Clip_Status;
	cut, status = cooking.convex_clip_prepare(&fixture.topology, plane, &fixture.cut_workspace);
	if status != .Ok
	{
		return {}, status;
	}
	return cooking.convex_clip_halves_prepare(&cut, 0xfedc_ba98_7654_3210, &fixture.halves_workspace);
}

// independent integration uses tetrahedra with a vertex-average interior point
// and all four corners, not the producer's zero-origin three-corner formula
fracture_test_mass_oracle :: proc (
	polytope: cooking.Convex_Clip_Polytope, mass: f32, reference: physics.Vector3,
) -> (f64, [3]f64, [3][3]f64)
{
	q: [3]f64;
	for vertex in polytope.vertices
	{
		q += [3]f64{f64(vertex.position.x), f64(vertex.position.y), f64(vertex.position.z)};
	}
	q /= f64(len(polytope.vertices));
	volume: f64;
	first: [3]f64;
	second: [3][3]f64;
	ref: [3]f64 = {f64(reference.x), f64(reference.y), f64(reference.z)};
	for face in polytope.faces
	{
		ring: []i32 = polytope.indices[int(face.start):int(face.start) + int(face.count)];
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			ids: [3]i32 = {ring[0], ring[index], ring[index + 1]};
			v: [4][3]f64;
			v[0] = q;
			for id, corner in ids
			{
				p: physics.Vector3 = polytope.vertices[int(id)].position;
				v[corner + 1] = {f64(p.x), f64(p.y), f64(p.z)};
			}
			a: [3]f64 = v[1] - q;
			b: [3]f64 = v[2] - q;
			c: [3]f64 = v[3] - q;
			weight: f64 = (a[0] * (b[1]*c[2] - b[2]*c[1]) +
				a[1] * (b[2]*c[0] - b[0]*c[2]) + a[2] * (b[0]*c[1] - b[1]*c[0])) / 6;
			volume += weight;
			first += (v[0] + v[1] + v[2] + v[3]) * (weight / 4);
			for corner: int = 0; corner < 4; corner += 1
			{
				v[corner] -= ref;
			}
			for row: int = 0; row < 3; row += 1
			{
				for column: int = 0; column < 3; column += 1
				{
					for i: int = 0; i < 4; i += 1
					{
						for j: int = 0; j < 4; j += 1
						{
							factor: f64 = 1;
							if i == j
							{
								factor = 2;
							}
							second[row][column] += weight * factor * v[i][row] * v[j][column] / 20;
						}
					}
				}
			}
		}
	}
	tensor: [3][3]f64;
	trace: f64 = second[0][0] + second[1][1] + second[2][2];
	for row: int = 0; row < 3; row += 1
	{
		for column: int = 0; column < 3; column += 1
		{
			tensor[row][column] = -second[row][column];
			if row == column
			{
				tensor[row][column] += trace;
			}
			tensor[row][column] *= f64(mass) / volume;
		}
	}
	return volume, first / volume, tensor;
}

fracture_test_check_half :: proc (
	t: ^testing.T, half: ^cooking.Cooked_Cut_Half, polytope: cooking.Convex_Clip_Polytope,
)
{
	testing.expect_value(t, cooking.cooked_hull_validate(&half.cooked), physics.Status.Ok);
	testing.expect_value(t, half.cooked.hull.point_count, i32(len(polytope.vertices)));
	testing.expect_value(t, half.cooked.hull.face_start_indices.length, i32(len(polytope.faces)));
	volume: f64;
	center: [3]f64;
	tensor: [3][3]f64;
	volume, center, tensor = fracture_test_mass_oracle(polytope, half.mass, half.cooked.center);
	testing.expect(t, abs(half.volume / volume - 1) < 2e-5);
	// inertia belongs to actual narrowed native points. retain the independent
	// original-source volume/COM/support checks around this local-point oracle
	local_vertices: []cooking.Convex_Clip_Vertex = make([]cooking.Convex_Clip_Vertex, len(polytope.vertices));
	defer delete(local_vertices);
	for vertex, index in polytope.vertices
	{
		local_vertices[index] = vertex;
		local_vertices[index].position = simulation.convex_hull_get_point(&half.cooked.hull, index);
	}
	local_polytope: cooking.Convex_Clip_Polytope = polytope;
	local_polytope.vertices = local_vertices;
	local_volume: f64;
	local_volume, _, tensor = fracture_test_mass_oracle(local_polytope, half.mass, {});
	testing.expect(t, abs(half.volume/local_volume-1) < 2e-5);
	i: physics.Symmetric3x3 = half.inertia.inverse_inertia_tensor;
	inverse: [3][3]f64 = {{f64(i.xx), f64(i.yx), f64(i.zx)}, {f64(i.yx), f64(i.yy), f64(i.zy)}, {f64(i.zx), f64(i.zy), f64(i.zz)}};
	testing.expect_value(t, physics.compound_mass_tensor_validate(half.inertia_tensor), physics.Status.Ok);
	testing.expect_value(t, physics.compound_mass_inverse_validate(half.inertia_tensor, i), physics.Status.Ok);
	ordinary: physics.Symmetric3x3 = half.inertia_tensor;
	actual_tensor: [3][3]f64 = {{f64(ordinary.xx), f64(ordinary.yx), f64(ordinary.zx)},
		{f64(ordinary.yx), f64(ordinary.yy), f64(ordinary.zy)}, {f64(ordinary.zx), f64(ordinary.zy), f64(ordinary.zz)}};
	tensor_scale: f64 = max(tensor[0][0], tensor[1][1], tensor[2][2]);
	for row: int = 0; row < 3; row += 1
	{
		for column: int = 0; column < 3; column += 1
		{
			testing.expect(t, abs(actual_tensor[row][column]-tensor[row][column]) <= 2e-5*tensor_scale);
			value: f64 = tensor[row][0] * inverse[0][column] + tensor[row][1] * inverse[1][column] + tensor[row][2] * inverse[2][column];
			expected: f64 = 0;
			if row == column
			{
				expected = 1;
			}
			testing.expectf(t, abs(value - expected) < 2e-4, "tensor inverse [%d,%d]=%.9g", row, column, value);
		}
	}
	bounds: simulation.Shape_Bounds = simulation.convex_hull_bounds(&half.cooked.hull, {0, 0, 0, 1});
	scale: f64 = max(f64(bounds.max.x) - f64(bounds.min.x), max(f64(bounds.max.y) - f64(bounds.min.y), f64(bounds.max.z) - f64(bounds.min.z)));
	actual_center: [3]f64 = {f64(half.cooked.center.x), f64(half.cooked.center.y), f64(half.cooked.center.z)};
	for axis: int = 0; axis < 3; axis += 1
	{
		testing.expect(t, abs(actual_center[axis] - center[axis]) <= 2e-5 * scale);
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
				direction: physics.Vector3 = {f32(nx), f32(ny), f32(nz)};
				point: physics.Vector3 = simulation.convex_hull_support_trusted(&half.cooked.hull, direction);
				best: f64 = -core_math.F64_MAX;
				for vertex in polytope.vertices
				{
					p: physics.Vector3 = vertex.position;
					best = max(best, f64(nx) * f64(p.x) + f64(ny) * f64(p.y) + f64(nz) * f64(p.z));
				}
				actual: f64 = f64(nx) * (f64(point.x) + actual_center[0]) + f64(ny) * (f64(point.y) + actual_center[1]) + f64(nz) * (f64(point.z) + actual_center[2]);
				testing.expect(t, abs(actual - best) < 2e-5 * scale);
			}
		}
	}
	first: physics.Vector3 = simulation.convex_hull_get_point(&half.cooked.hull, 0);
	for index: int = int(half.cooked.hull.point_count); index < int(half.cooked.hull.points.length) * 8; index += 1
	{
		testing.expect_value(t, simulation.convex_hull_get_point(&half.cooked.hull, index), first);
	}
}

@(test)
cooked_cut_publishes_both_halves_or_neither :: proc (t: ^testing.T)
{
	fixture: Clip_Halves_Test_Fixture;
	testing.expect_value(t, clip_halves_test_init(&fixture, {1, 2, 3}, {4, -8, 2}), cooking.Convex_Clip_Status.Ok);
	halves: cooking.Convex_Clip_Halves;
	clip_status: cooking.Convex_Clip_Status;
	halves, clip_status = fracture_test_prepare(&fixture, {normal={1, 0, 0}, offset=4});
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	cut: cooking.Cooked_Cut;
	status: physics.Status;
	reason: cooking.Cooked_Cut_Rejection_Reason;
	cut, status = cooking.cook_convex_cut(&ctx, &halves, 12, &reason);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		_ = cooking.cooking_context_destroy(&ctx);
		return;
	}
	testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Complete);
	testing.expect_value(t, cooking.cooked_cut_outcome(cut.kind, status, reason), cooking.Cut_Outcome.Complete);
	testing.expect_value(t, ctx.live_assets, 3);
	fracture_test_check_half(t, &cut.front, halves.front);
	fracture_test_check_half(t, &cut.back, halves.back);
	testing.expect_value(t, cut.front.cooked.center, physics.Vector3{4.5, -8, 2});
	testing.expect_value(t, cut.back.cooked.center, physics.Vector3{3.5, -8, 2});
	testing.expect_value(t, cut.front.mass, f32(6));
	testing.expect_value(t, cut.back.mass, f32(6));
	testing.expect(t, abs(cut.front.inertia.inverse_inertia_tensor.xx - 1.0 / 26.0) < 1e-7);
	testing.expect_value(t, cooking.cooking_context_clear(&ctx), physics.Status.Shape_In_Use);
	testing.expect_value(t, cooking.cooked_hull_destroy(&cut.front.cooked), physics.Status.Ok);
	testing.expect_value(t, ctx.live_assets, 2);
	testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
	testing.expect_value(t, ctx.live_assets, 0);
	testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Disposed);
	testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	fracture_test_tiny_mass_cut(t);
	fracture_test_thin_centered_cut(t);
	fracture_test_retains_ordinary_tensor(t);
	fracture_test_step1965_rejection(t);
	fracture_test_dense_inverse_rejection(t);
}

@(test)
cooked_cut_mass_support_and_translation_matrix :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	scales: [3]f32 = {0.125, 1, 32};
	completed: int = 0;
	for scale in scales
	{
		for shifted: int = 0; shifted < 2; shifted += 1
		{
			shift: physics.Vector3 = {f32(shifted)*scale*4, -f32(shifted)*scale*8, f32(shifted)*scale*2};
			fixture: Clip_Halves_Test_Fixture;
			testing.expect_value(t, clip_halves_test_init(&fixture, {scale, scale, scale}, shift), cooking.Convex_Clip_Status.Ok);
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
							halves: cooking.Convex_Clip_Halves;
							clip_status: cooking.Convex_Clip_Status;
							halves, clip_status = fracture_test_prepare(&fixture, {normal={f32(nx), f32(ny), f32(nz)},
								offset=f64(nx)*f64(shift.x) + f64(ny)*f64(shift.y) + f64(nz)*f64(shift.z) + f64(bias)*f64(scale)*0.37});
							if !testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok)
							{
								continue;
							}
							cut: cooking.Cooked_Cut;
							status: physics.Status;
							cut, status = cooking.cook_convex_cut(&ctx, &halves, 7);
							if !testing.expectf(t, status == .Ok, "scale=%g shift=%d normal=%d,%d,%d bias=%d status=%v", scale, shifted, nx, ny, nz, bias, status)
							{
								continue;
							}
							fracture_test_check_half(t, &cut.front, halves.front);
							fracture_test_check_half(t, &cut.back, halves.back);
							testing.expect(t, abs((cut.front.volume + cut.back.volume) / halves.source_volume - 1) < 2e-5);
							testing.expect(t, abs(cut.front.mass + cut.back.mass - 7) < 2e-6);
							for axis: int = 0; axis < 3; axis += 1
							{
								a: [3]f64 = {f64(cut.front.cooked.center.x), f64(cut.front.cooked.center.y), f64(cut.front.cooked.center.z)};
								b: [3]f64 = {f64(cut.back.cooked.center.x), f64(cut.back.cooked.center.y), f64(cut.back.cooked.center.z)};
								s: [3]f64 = {f64(shift.x), f64(shift.y), f64(shift.z)};
								testing.expect(t, abs((a[axis]*f64(cut.front.mass) + b[axis]*f64(cut.back.mass))/7 - s[axis]) < 2e-5 * f64(scale));
							}
							testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
							completed += 1;
						}
					}
				}
			}
		}
	}
	testing.expect_value(t, completed, 468);
	testing.expect_value(t, ctx.live_assets, 0);
}

@(test)
cooked_cut_provenance_and_imports_outlive_all_source_storage :: proc (t: ^testing.T)
{
	fixture: Clip_Halves_Test_Fixture;
	testing.expect_value(t, clip_halves_test_init(&fixture), cooking.Convex_Clip_Status.Ok);
	halves: cooking.Convex_Clip_Halves;
	clip_status: cooking.Convex_Clip_Status;
	halves, clip_status = fracture_test_prepare(&fixture, {normal={1, 1, 1}});
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	cut: cooking.Cooked_Cut;
	status: physics.Status;
	cut, status = cooking.cook_convex_cut(&ctx, &halves, 10);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		_ = cooking.cooking_context_destroy(&ctx);
		return;
	}
	cap: [6]cooking.Convex_Clip_Vertex;
	intrinsics.mem_copy_non_overlapping(raw_data(cap[:]), raw_data(cut.provenance.cap), len(cut.provenance.cap) * size_of((cut.provenance.cap)[0]));
	for face in cut.provenance.faces[0]
	{
		if face.source_face == -1
		{
			testing.expect_value(t, face.cut_plane_id, u64(0xfedc_ba98_7654_3210));
		}
	}
	front_inertia: physics.Body_Inertia = cut.front.inertia;
	back_inertia: physics.Body_Inertia = cut.back.inertia;
	front_bounds: simulation.Shape_Bounds = simulation.convex_hull_bounds(&cut.front.cooked.hull, {0, 0, 0, 1});
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, cooking_world_description()), physics.Status.Ok);
	defer physics.world_destroy(&world);
	front_handle, back_handle: physics.Shape_Handle;
	front_handle, status = cooking.cooked_hull_import(&world, &cut.front.cooked);
	testing.expect_value(t, status, physics.Status.Ok);
	back_handle, status = cooking.cooked_hull_import(&world, &cut.back.cooked);
	testing.expect_value(t, status, physics.Status.Ok);
	fixture = {};
	for vertex, index in cut.provenance.cap
	{
		testing.expect_value(t, vertex.position, cap[index].position);
		testing.expect_value(t, vertex.source_id, cap[index].source_id);
	}
	testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_clear(&ctx), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	actual: physics.Body_Inertia;
	actual, status = physics.shape_registered_inertia(&world, front_handle, 5);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, actual, front_inertia);
	actual, status = physics.shape_registered_inertia(&world, back_handle, 5);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, actual, back_inertia);
	bounds: physics.Shape_Bounds;
	bounds, status = physics.shape_bounds(&world, front_handle, {0, 0, 0, 1});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, bounds, front_bounds);
	testing.expect_value(t, physics.shape_remove(&world, front_handle), physics.Status.Ok);
	testing.expect_value(t, physics.shape_remove(&world, back_handle), physics.Status.Ok);
}

Fracture_Allocation_Probe :: struct
{
	backing: mem.Allocator,
	requests, fail_at: int,
}

fracture_test_allocator :: proc (
	data: rawptr, mode: mem.Allocator_Mode, size, alignment: int,
	old_memory: rawptr, old_size: int, location: runtime.Source_Code_Location = #caller_location,
) -> ([]byte, mem.Allocator_Error)
{
	probe: ^Fracture_Allocation_Probe = (^Fracture_Allocation_Probe)(data);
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
cooked_cut_all_allocation_failures_restore_counts_and_retry :: proc (t: ^testing.T)
{
	fixture: Clip_Halves_Test_Fixture;
	testing.expect_value(t, clip_halves_test_init(&fixture), cooking.Convex_Clip_Status.Ok);
	halves: cooking.Convex_Clip_Halves;
	clip_status: cooking.Convex_Clip_Status;
	halves, clip_status = fracture_test_prepare(&fixture, {normal={1, 1, 1}});
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	source_before: [256]u64 = fixture.halves_backing;
	limit: int = 0;
	for failure: int = 0; failure <= limit; failure += 1
	{
		tracking: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracking, context.allocator);
		probe: Fracture_Allocation_Probe = {backing=mem.tracking_allocator(&tracking)};
		ctx: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, {procedure=fracture_test_allocator, data=&probe}, 128, 1), physics.Status.Ok);
		probe.requests = 0;
		probe.fail_at = failure;
		cut: cooking.Cooked_Cut;
		status: physics.Status;
		reason: cooking.Cooked_Cut_Rejection_Reason;
		reason = .Center_Not_Representable;
		cut, status = cooking.cook_convex_cut(&ctx, &halves, 4, &reason);
		testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
		if failure == 0
		{
			testing.expect_value(t, status, physics.Status.Ok);
			limit = probe.requests;
			testing.expect(t, limit > 0);
			testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
		}
		else
		{
			testing.expectf(t, status == .Capacity_Missing, "failure=%d status=%v", failure, status);
			testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
			testing.expect_value(t, cut.front.cooked.state, cooking.Cooked_Asset_State.Empty);
			testing.expect_value(t, cut.back.cooked.state, cooking.Cooked_Asset_State.Empty);
			testing.expect_value(t, cut.storage.memory, nil);
			testing.expect_value(t, ctx.live_assets, 0);
			for power: int = 0; power <= memory.MAXIMUM_SPAN_SIZE_POWER; power += 1
			{
				testing.expect_value(t, ctx.pool.pools[power].free_count, ctx.pool.pools[power].next_slot);
			}
			probe.fail_at = 0;
			reason = .Center_Not_Representable;
			cut, status = cooking.cook_convex_cut(&ctx, &halves, 4, &reason);
			testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
		}
		probe.requests = 0;
		probe.fail_at = 1;
		for repeat: int = 0; repeat < 16; repeat += 1
		{
			reason = .Center_Not_Representable;
			cut, status = cooking.cook_convex_cut(&ctx, &halves, 4, &reason);
			testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				break;
			}
			testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
		}
		testing.expect_value(t, probe.requests, 0);
		testing.expect_value(t, fixture.halves_backing, source_before);
		probe.fail_at = 0;
		testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
		testing.expect_value(t, len(tracking.allocation_map), 0);
		testing.expect_value(t, len(tracking.bad_free_array), 0);
		mem.tracking_allocator_destroy(&tracking);
	}
}

@(test)
cooked_cut_no_cut_invalid_mass_and_native_range_rejections :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	fixture: Clip_Halves_Test_Fixture;
	testing.expect_value(t, clip_halves_test_init(&fixture), cooking.Convex_Clip_Status.Ok);
	halves: cooking.Convex_Clip_Halves;
	clip_status: cooking.Convex_Clip_Status;
	halves, clip_status = fracture_test_prepare(&fixture, {normal={1, 0, 0}, offset=2});
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	cut: cooking.Cooked_Cut;
	status: physics.Status;
	reason: cooking.Cooked_Cut_Rejection_Reason;
	for reuse: int = 0; reuse < 2; reuse += 1
	{
		legacy: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init(&legacy, 128), physics.Status.Ok);
		if reuse != 0
		{
			prior: cooking.Cooked_Hull;
			prior, status = recipe_test_box(&legacy);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, cooking.cooked_hull_destroy(&prior), physics.Status.Ok);
		}
		before: memory.Buffer_Pool = legacy.pool;
		allocated: u64 = memory.buffer_pool_total_allocated_byte_count(&legacy.pool);
		for selection: int = 0; selection < 2; selection += 1
		{
			admitted: cooking.Convex_Clip_Halves;
			admitted, clip_status = fracture_test_prepare(&fixture, {normal={1, 0, 0}, offset=2 * f64(selection)});
			testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
			reason = .Inverse_Product_Not_Preserved;
			cut, status = cooking.cook_convex_cut(&legacy, &admitted, 1, &reason);
			testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
			testing.expect_value(t, status, physics.Status.Invalid_Argument);
			testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
			testing.expect_value(t, cut.owner, nil);
			testing.expect_value(t, legacy.live_assets, 0);
			testing.expect_value(t, legacy.pool, before);
			testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&legacy.pool), allocated);
		}
		testing.expect_value(t, cooking.cooking_context_destroy(&legacy), physics.Status.Ok);
	}
	halves, clip_status = fracture_test_prepare(&fixture, {normal={1, 0, 0}, offset=2});
	reason = .Inverse_Product_Not_Preserved;
	cut, status = cooking.cook_convex_cut(&ctx, &halves, 1, &reason);
	testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Not_Cut);
	testing.expect_value(t, cooking.cooked_cut_outcome(cut.kind, status, reason), cooking.Cut_Outcome.No_Cut);
	testing.expect_value(t, cut.source_kind, cooking.Convex_Cut_Kind.Back);
	testing.expect_value(t, ctx.live_assets, 0);
	halves, clip_status = fracture_test_prepare(&fixture);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	masses: [4]f32 = {0, -1, transmute(f32)u32(0x7f80_0000), transmute(f32)u32(0x7fc0_0000)};
	for mass in masses
	{
		reason = .Inverse_Product_Not_Preserved;
		cut, status = cooking.cook_convex_cut(&ctx, &halves, mass, &reason);
		testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
		testing.expect(t, status != .Ok);
		testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
		testing.expect_value(t, ctx.live_assets, 0);
	}
	// finite large mass is representable for this split even when a raw f32
	// determinant would overflow. check the physical result and release both halves
	reason = .Inverse_Product_Not_Preserved;
	cut, status = cooking.cook_convex_cut(&ctx, &halves, core_math.F32_MAX, &reason);
	testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
	if testing.expect_value(t, status, physics.Status.Ok)
	{
		testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Complete);
		testing.expect(t, abs((f64(cut.front.mass)+f64(cut.back.mass))/f64(core_math.F32_MAX)-1) < 2e-6);
		large_halves: [2]^cooking.Cooked_Cut_Half = {&cut.front, &cut.back};
		for half in large_halves
		{
			testing.expect(t, half.inertia.inverse_mass > 0 && half.inertia.inverse_mass <= core_math.F32_MAX);
			testing.expect(t, abs(f64(half.inertia.inverse_mass)*f64(half.mass)-1) < 2e-6);
		}
		fracture_test_check_half(t, &cut.front, halves.front);
		fracture_test_check_half(t, &cut.back, halves.back);
		testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
		testing.expect_value(t, ctx.live_assets, 0);
	}
	reason = .Inverse_Product_Not_Preserved;
	cut, status = cooking.cook_convex_cut(nil, nil, 0, &reason);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
	// volume inconsistency remains an unrelated numerical error
	inconsistent: cooking.Convex_Clip_Halves = halves;
	inconsistent.front.volume *= 2;
	reason = .Inverse_Product_Not_Preserved;
	cut, status = cooking.cook_convex_cut(&ctx, &inconsistent, 1, &reason);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect_value(t, cooking.cooked_cut_outcome(cut.kind, status, reason), cooking.Cut_Outcome.Failed);
	testing.expect_value(t, ctx.live_assets, 0);
	// a tolerated source/report discrepancy must not classify a smaller actual
	// recentering change when their combined discrepancy fails the original gate
	{
		volume_fixture: Clip_Halves_Test_Fixture;
		testing.expect_value(t, clip_halves_test_init(&volume_fixture), cooking.Convex_Clip_Status.Ok);
		for index: int = 4; index < 8; index += 1
		{
			point: physics.Vector3 = wide.vector3_wide_read_slot(volume_fixture.box.points[0], index);
			point.z += core_math.F32_EPSILON;
			wide.vector3_wide_write_slot(&volume_fixture.box.points[0], index, point);
		}
		volume_fixture.box.planes[0].offset = simd.replace(volume_fixture.box.planes[0].offset, 5, 1 + core_math.F32_EPSILON);
		volume_fixture.topology, clip_status = cooking.convex_clip_topology_prepare(&volume_fixture.box.hull, volume_fixture.topology_backing[:]);
		testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
		volume_halves: cooking.Convex_Clip_Halves;
		volume_halves, clip_status = fracture_test_prepare(&volume_fixture);
		testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
		source_volume: f64;
		source_volume, _, _ = fracture_test_mass_oracle(volume_halves.front, 1, {});
		testing.expect(t, abs(source_volume / volume_halves.front.volume - 1) <= 64 * core_math.F32_EPSILON);
		points: [8]physics.Vector3;
		normalized: [8][3]f64;
		actual_volume: f64;
		_, _, actual_volume, status, reason = cooking.cooked_cut_center_points(volume_halves.front, 1,
			points[:len(volume_halves.front.vertices)], normalized[:len(volume_halves.front.vertices)]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
		volume_halves.front.volume = source_volume * (1 + 63.875 * core_math.F32_EPSILON);
		testing.expect(t, abs(source_volume / volume_halves.front.volume - 1) <= 64 * core_math.F32_EPSILON);
		testing.expect(t, abs(actual_volume / source_volume - 1) <= 64 * core_math.F32_EPSILON);
		testing.expect(t, abs(actual_volume / volume_halves.front.volume - 1) > 64 * core_math.F32_EPSILON);
		reason = .Inverse_Product_Not_Preserved;
		cut, status = cooking.cook_convex_cut(&ctx, &volume_halves, 1, &reason);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
		testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
		testing.expect_value(t, ctx.live_assets, 0);
	}
	// a cold scratch allocation failure also clears a stale selected reason
	{
		probe: Fracture_Allocation_Probe = {backing=context.allocator};
		allocation_ctx: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init_with_allocator(&allocation_ctx,
			{procedure=fracture_test_allocator, data=&probe}, 128, 1), physics.Status.Ok);
		probe.requests = 0;
		probe.fail_at = 1;
		reason = .Inverse_Product_Not_Preserved;
		cut, status = cooking.cook_convex_cut(&allocation_ctx, &halves, 1, &reason);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
		testing.expect_value(t, cooking.cooked_cut_outcome(cut.kind, status, reason), cooking.Cut_Outcome.Failed);
		testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
		testing.expect_value(t, allocation_ctx.live_assets, 0);
		for pool in allocation_ctx.pool.pools
		{
			testing.expect_value(t, pool.free_count, pool.next_slot);
		}
		probe.fail_at = 0;
		testing.expect_value(t, cooking.cooking_context_destroy(&allocation_ctx), physics.Status.Ok);
	}
	sizes: [3]f32 = {1e-15, 1e20, core_math.F32_MAX};
	for scale, index in sizes
	{
		testing.expect_value(t, clip_halves_test_init(&fixture, {scale, scale, scale}), cooking.Convex_Clip_Status.Ok);
		halves, clip_status = fracture_test_prepare(&fixture);
		testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
		reason = .Inverse_Product_Not_Preserved;
		cut, status = cooking.cook_convex_cut(&ctx, &halves, 1, &reason);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.Below_Minimum_Volume if index == 0 else cooking.Cooked_Cut_Rejection_Reason.None);
		testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
		testing.expect_value(t, ctx.live_assets, 0);
	}
	// clipping in a representable translated frame does not guarantee that each
	// asymmetric COM is representable in an f32 body pose. reject, never snap
	testing.expect_value(t, clip_halves_test_init(&fixture, {1, 1, 1}, {1e6, 1e6, 1e6}), cooking.Convex_Clip_Status.Ok);
	halves, clip_status = fracture_test_prepare(&fixture, {normal={1, 1, 1}, offset=3e6});
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	cut, status = cooking.cook_convex_cut(&ctx, &halves, 1);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
	testing.expect_value(t, ctx.live_assets, 0);
	// large front succeeds, tiny far-corner back is outside native inertia range
	testing.expect_value(t, clip_halves_test_init(&fixture), cooking.Convex_Clip_Status.Ok);
	halves, clip_status = fracture_test_prepare(&fixture, {normal={-1, -1, -1}, offset=-3 + 1e-4});
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	testing.expect(t, halves.front.volume > f64(simulation.CONVEX_HULL_MINIMUM_VOLUME));
	testing.expect(t, halves.back.volume <= f64(simulation.CONVEX_HULL_MINIMUM_VOLUME));
	cut, status = cooking.cook_convex_cut(&ctx, &halves, 1);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
	testing.expect_value(t, ctx.live_assets, 0);
	// symmetric small halves have representable COMs, isolating the volume floor
	testing.expect_value(t, clip_halves_test_init(&fixture, {1e-4, 1e-4, 1e-4}), cooking.Convex_Clip_Status.Ok);
	halves, clip_status = fracture_test_prepare(&fixture);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	center_points: [8]physics.Vector3;
	center_scratch: [8][3]f64;
	center_status: physics.Status;
	center_reason: cooking.Cooked_Cut_Rejection_Reason;
	_, _, _, center_status, center_reason = cooking.cooked_cut_center_points(halves.front, 0.5,
		center_points[:len(halves.front.vertices)], center_scratch[:len(halves.front.vertices)]);
	testing.expect_value(t, center_status, physics.Status.Ok);
	testing.expect_value(t, center_reason, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect(t, halves.front.volume <= f64(simulation.CONVEX_HULL_MINIMUM_VOLUME));
	reason = .Inverse_Product_Not_Preserved;
	cut, status = cooking.cook_convex_cut(&ctx, &halves, 1, &reason);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.Below_Minimum_Volume);
	testing.expect_value(t, cooking.cooked_cut_outcome(cut.kind, status, reason), cooking.Cut_Outcome.Numerical_Refusal);
	testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
	testing.expect_value(t, cut.owner, nil);
	testing.expect_value(t, ctx.live_assets, 0);
	fracture_test_step506_rejection(t);
	for power: int = 0; power <= memory.MAXIMUM_SPAN_SIZE_POWER; power += 1
	{
		testing.expect_value(t, ctx.pool.pools[power].free_count, ctx.pool.pools[power].next_slot);
	}
}

@(test)
cooked_cut_keeps_collinear_edges_without_changing_polygon_winding :: proc (t: ^testing.T)
{
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	points: [2]wide.Vector3_Wide;
	points[0] = box.points[0];
	wide.vector3_wide_write_slot(&points[1], 0, {-1, -1, 0});
	starts: [6]i32;
	indices: [26]i32;
	written: int = 0;
	for face: int = 0; face < 6; face += 1
	{
		starts[face] = i32(written);
		for index: int = 0; index < 4; index += 1
		{
			a: i32 = box.indices[face*4 + index];
			b: i32 = box.indices[face*4 + ((index + 1) & 3)];
			indices[written] = a;
			written += 1;
			if (a == 0 && b == 4) || (a == 4 && b == 0)
			{
				indices[written] = 8;
				written += 1;
			}
		}
	}
	box.hull.points = {memory=&points[0], length=2};
	box.hull.point_count = 9;
	box.hull.face_start_indices = {memory=&starts[0], length=6};
	box.hull.face_vertex_indices = {memory=&indices[0], length=26};
	topology_backing: [65]u64;
	topology: cooking.Convex_Clip_Topology;
	clip_status: cooking.Convex_Clip_Status;
	topology, clip_status = cooking.convex_clip_topology_prepare(&box.hull, topology_backing[:]);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	cut_backing: [96]u64;
	workspace: cooking.Convex_Clip_Workspace;
	workspace, clip_status = cooking.convex_clip_workspace_bind(cut_backing[:], 9, 13, 13);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	cut: cooking.Convex_Clip_Result;
	cut, clip_status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}}, &workspace);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	halves_backing: [256]u64;
	halves_workspace: cooking.Convex_Clip_Halves_Workspace;
	halves_workspace, clip_status = cooking.convex_clip_halves_bind(halves_backing[:], 22, 7, 80);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	halves: cooking.Convex_Clip_Halves;
	halves, clip_status = cooking.convex_clip_halves_prepare(&cut, 55, &halves_workspace);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	result: cooking.Cooked_Cut;
	status: physics.Status;
	result, status = cooking.cook_convex_cut(&ctx, &halves, 8);
	if testing.expect_value(t, status, physics.Status.Ok)
	{
		fracture_test_check_half(t, &result.front, halves.front);
		fracture_test_check_half(t, &result.back, halves.back);
		testing.expect_value(t, result.back.cooked.hull.point_count, i32(9));
		for half, side in ([2]^cooking.Cooked_Cut_Half{&result.front, &result.back})
		{
			polytope: cooking.Convex_Clip_Polytope = halves.front if side == 0 else halves.back;
			for face, index in polytope.faces
			{
				testing.expect_value(t, half.cooked.hull.face_start_indices.memory[index], face.start);
			}
			for value, index in polytope.indices
			{
				testing.expect_value(t, half.cooked.hull.face_vertex_indices.memory[index], value);
			}
		}
		collinear_prefixes: int;
		for face, index in halves.back.faces
		{
			ring: []i32 = halves.back.indices[int(face.start):int(face.start) + int(face.count)];
			a: physics.Vector3 = halves.back.vertices[int(ring[0])].position;
			b: physics.Vector3 = halves.back.vertices[int(ring[1])].position;
			c: physics.Vector3 = halves.back.vertices[int(ring[2])].position;
			if math.vector3_length_squared(math.vector3_cross(math.vector3_subtract(b, a), math.vector3_subtract(c, a))) == 0
			{
				collinear_prefixes += 1;
			}
			testing.expect_value(t, result.provenance.faces[1][index].count, face.count);
		}
		testing.expect(t, collinear_prefixes > 0);
		testing.expect_value(t, cooking.cooked_cut_destroy(&result), physics.Status.Ok);
	}
	testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
}

@(test)
cooked_cut_retains_tolerated_points_and_full_width_provenance :: proc (t: ^testing.T)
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
		clip_status: cooking.Convex_Clip_Status;
		topology, clip_status = cooking.convex_clip_topology_prepare(&box.hull, topo_backing[:]);
		testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
		cut_layout: cooking.Convex_Clip_Layout;
		cut_layout, clip_status = cooking.convex_clip_storage_layout(count, 12, 4);
		testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
		cut_backing: []u64 = make([]u64, cut_layout.word_count);
		defer delete(cut_backing);
		workspace: cooking.Convex_Clip_Workspace;
		workspace, clip_status = cooking.convex_clip_workspace_bind(cut_backing, count, 12, 4);
		testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
		input: cooking.Convex_Clip_Result;
		input, clip_status = cooking.convex_clip_prepare(&topology, {normal={1, 0, 0}}, &workspace);
		testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
		layout: cooking.Convex_Clip_Halves_Layout;
		layout, clip_status = cooking.convex_clip_halves_layout(count + 4, 7, 80);
		testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
		backing: []u64 = make([]u64, layout.word_count);
		defer delete(backing);
		halves_workspace: cooking.Convex_Clip_Halves_Workspace;
		halves_workspace, clip_status = cooking.convex_clip_halves_bind(backing, count + 4, 7, 80);
		testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
		halves: cooking.Convex_Clip_Halves;
		halves, clip_status = cooking.convex_clip_halves_prepare(&input, max(u64), &halves_workspace);
		testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
		ctx: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
		result: cooking.Cooked_Cut;
		status: physics.Status;
		result, status = cooking.cook_convex_cut(&ctx, &halves, 8);
		if testing.expect_value(t, status, physics.Status.Ok)
		{
			fracture_test_check_half(t, &result.front, halves.front);
			fracture_test_check_half(t, &result.back, halves.back);
			for vertex, index in halves.front.vertices
			{
				testing.expect_value(t, result.provenance.vertex_ids[0][index], vertex.source_id);
			}
			if large == 0
			{
				p: physics.Vector3 = simulation.convex_hull_support_trusted(&result.front.cooked.hull, {1, 0, 0});
				testing.expect_value(t, p.x + result.front.cooked.center.x, f32(1 + 2 * core_math.F32_EPSILON));
			}
			else
			{
				testing.expect_value(t, result.front.cooked.hull.point_count, i32(65544));
				testing.expect(t, result.provenance.cap[0].source_id >= 65544);
			}
			testing.expect_value(t, cooking.cooked_cut_destroy(&result), physics.Status.Ok);
		}
		testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	}
}

@(test)
cooked_cut_native_prisms_pyramids_and_all_simd_tails :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	tail_mask: u32;
	completed: int;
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
			status: physics.Status;
			hull, status = cooking.cook_hull(&ctx, points[:count]);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				continue;
			}
			topo_backing: [512]u64;
			topology: cooking.Convex_Clip_Topology;
			clip_status: cooking.Convex_Clip_Status;
			topology, clip_status = cooking.convex_clip_topology_prepare(&hull.hull, topo_backing[:]);
			testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
			cut_backing: [512]u64;
			workspace: cooking.Convex_Clip_Workspace;
			workspace, clip_status = cooking.convex_clip_workspace_bind(cut_backing[:], int(hull.hull.point_count), len(topology.edges), len(topology.edges));
			testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
			halves_backing: [1024]u64;
			halves_workspace: cooking.Convex_Clip_Halves_Workspace;
			halves_workspace, clip_status = cooking.convex_clip_halves_bind(halves_backing[:], 100, 24, 256);
			testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
			planes: [3]cooking.Convex_Clip_Plane = {{normal={0, 1, 0}}, {normal={0.31, 0.93, -0.57}, offset=0.11}, {normal={-0.811, 0.193, 0.331}, offset=-0.183}};
			for plane in planes
			{
				cut: cooking.Convex_Clip_Result;
				halves: cooking.Convex_Clip_Halves;
				cut, clip_status = cooking.convex_clip_prepare(&topology, plane, &workspace);
				testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
				halves, clip_status = cooking.convex_clip_halves_prepare(&cut, 999, &halves_workspace);
				testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
				result: cooking.Cooked_Cut;
				result, status = cooking.cook_convex_cut(&ctx, &halves, 9);
				if !testing.expectf(t, status == .Ok, "sides=%d shape=%d normal=%v status=%v", sides, shape, plane.normal, status)
				{
					continue;
				}
				fracture_test_check_half(t, &result.front, halves.front);
				fracture_test_check_half(t, &result.back, halves.back);
				tail_mask |= u32(1) << uint(result.front.cooked.hull.point_count & 7);
				tail_mask |= u32(1) << uint(result.back.cooked.hull.point_count & 7);
				testing.expect_value(t, cooking.cooked_cut_destroy(&result), physics.Status.Ok);
				completed += 1;
			}
			testing.expect_value(t, cooking.cooked_hull_destroy(&hull), physics.Status.Ok);
		}
	}
	testing.expect_value(t, tail_mask, u32(255));
	testing.expect_value(t, completed, 96);
}

Fracture_Test_Job :: struct
{
	halves: ^cooking.Convex_Clip_Halves,
	completed, failures, requests: int,
}

fracture_test_worker :: proc (data: rawptr)
{
	job: ^Fracture_Test_Job = (^Fracture_Test_Job)(data);
	probe: Fracture_Allocation_Probe = {backing=context.allocator};
	ctx: cooking.Cooking_Context;
	if cooking.cooking_context_init_with_allocator(&ctx, {procedure=fracture_test_allocator, data=&probe}, 128, 1) != .Ok
	{
		job.failures += 1;
		return;
	}
	for iteration: int = 0; iteration < 257; iteration += 1
	{
		if iteration == 1
		{
			probe.requests = 0;
			probe.fail_at = 1;
			context.allocator = {procedure=fracture_test_allocator, data=&probe};
			context.temp_allocator = context.allocator;
		}
		cut: cooking.Cooked_Cut;
		status: physics.Status;
		cut, status = cooking.cook_convex_cut(&ctx, job.halves, 8);
		if status != .Ok
		{
			job.failures += 1;
			break;
		}
		if cooking.cooked_cut_destroy(&cut) != .Ok || ctx.live_assets != 0
		{
			job.failures += 1;
			break;
		}
		cut, status = cooking.cook_convex_cut(&ctx, job.halves, -1);
		if status != .Invalid_Argument || cut.kind != .Rejected || ctx.live_assets != 0
		{
			job.failures += 1;
			break;
		}
		if iteration > 0
		{
			job.completed += 1;
		}
	}
	job.requests = probe.requests;
	probe.fail_at = 0;
	if cooking.cooking_context_destroy(&ctx) != .Ok
	{
		job.failures += 1;
	}
}

@(test)
cooked_cut_worker_contexts_share_input_and_allocate_nothing_when_warm :: proc (t: ^testing.T)
{
	fixture: Clip_Halves_Test_Fixture;
	testing.expect_value(t, clip_halves_test_init(&fixture), cooking.Convex_Clip_Status.Ok);
	halves: cooking.Convex_Clip_Halves;
	clip_status: cooking.Convex_Clip_Status;
	halves, clip_status = fracture_test_prepare(&fixture, {normal={1, 1, 1}});
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	before: [256]u64 = fixture.halves_backing;
	jobs: [4]Fracture_Test_Job;
	workers: [4]^thread.Thread;
	started: int;
	for index: int = 0; index < 4; index += 1
	{
		jobs[index].halves = &halves;
		workers[index] = thread.create_and_start_with_data(&jobs[index], fracture_test_worker);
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
		testing.expect_value(t, jobs[index].completed, 256);
		testing.expect_value(t, jobs[index].failures, 0);
		testing.expect_value(t, jobs[index].requests, 0);
	}
	testing.expect_value(t, fixture.halves_backing, before);
}

@(test)
cooked_cut_rotations_preserve_off_diagonal_inertia :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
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
		output: cooking.Cooked_Cut;
		native_status: physics.Status;
		output, native_status = cooking.cook_convex_cut(&ctx, &halves, 11);
		if !testing.expectf(t, native_status == .Ok, "rotation=%d status=%v", sample, native_status)
		{
			continue;
		}
		fracture_test_check_half(t, &output.front, halves.front);
		fracture_test_check_half(t, &output.back, halves.back);
		testing.expect_value(t, cooking.cooked_cut_destroy(&output), physics.Status.Ok);
		testing.expect(t, abs(halves.source_volume / 7.28 - 1) < 2e-6);
		completed += 1;
	}
	testing.expect_value(t, completed, 180);
}

@(test)
cooked_cut_recut_lifetime_and_half_transfer_keep_context_counts :: proc (t: ^testing.T)
{
	fixture: Clip_Halves_Test_Fixture;
	testing.expect_value(t, clip_halves_test_init(&fixture), cooking.Convex_Clip_Status.Ok);
	halves: cooking.Convex_Clip_Halves;
	clip_status: cooking.Convex_Clip_Status;
	halves, clip_status = fracture_test_prepare(&fixture);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	first_ctx, second_ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&first_ctx, context.allocator), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&second_ctx, context.allocator), physics.Status.Ok);
	first, second: cooking.Cooked_Cut;
	status: physics.Status;
	first, status = cooking.cook_convex_cut(&first_ctx, &halves, 8);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		_ = cooking.cooking_context_destroy(&first_ctx);
		_ = cooking.cooking_context_destroy(&second_ctx);
		return;
	}
	parent_offset: physics.Vector3 = first.front.cooked.center;
	topology: cooking.Convex_Clip_Topology;
	topology_backing: [60]u64;
	topology, clip_status = cooking.convex_clip_topology_prepare(&first.front.cooked.hull, topology_backing[:]);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	input: cooking.Convex_Clip_Result;
	input, clip_status = cooking.convex_clip_prepare(&topology, {normal={0, 1, 0}}, &fixture.cut_workspace);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	halves, clip_status = cooking.convex_clip_halves_prepare(&input, 200, &fixture.halves_workspace);
	testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok);
	second, status = cooking.cook_convex_cut(&second_ctx, &halves, first.front.mass);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		_ = cooking.cooked_cut_destroy(&first);
		_ = cooking.cooking_context_destroy(&first_ctx);
		_ = cooking.cooking_context_destroy(&second_ctx);
		return;
	}
	testing.expect_value(t, cooking.cooked_cut_destroy(&first), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&first_ctx), physics.Status.Ok);
	fixture = {};
	testing.expect_value(t, cooking.cooked_hull_validate(&second.front.cooked), physics.Status.Ok);
	testing.expect_value(t, second.front.mass, f32(2));
	testing.expect_value(t, second.front.volume, f64(2));
	world_center: physics.Vector3 = math.vector3_add(second.front.cooked.center, parent_offset);
	testing.expect(t, abs(world_center.x - 0.5) < 1e-7 && abs(world_center.y - 0.5) < 1e-7 && abs(world_center.z) < 1e-7);
	moved: cooking.Cooked_Hull = second.front.cooked;
	second.front.cooked = {};
	testing.expect_value(t, cooking.cooked_cut_destroy(&second), physics.Status.Ok);
	testing.expect_value(t, second_ctx.live_assets, 1);
	testing.expect_value(t, cooking.cooking_context_destroy(&second_ctx), physics.Status.Shape_In_Use);
	testing.expect_value(t, cooking.cooked_hull_validate(&moved), physics.Status.Ok);
	testing.expect_value(t, cooking.cooked_hull_destroy(&moved), physics.Status.Ok);
	testing.expect_value(t, second_ctx.live_assets, 0);
	testing.expect_value(t, cooking.cooking_context_destroy(&second_ctx), physics.Status.Ok);
}


// retained from a successful production clip of a convex watermelon descendant
fracture_test_tiny_mass_cut :: proc (t: ^testing.T)
{
	front_vertices: [4]cooking.Convex_Clip_Vertex = {
		{position={0.016424209, 0.091929555, 0.021443188}, source_id=1},
		{position={0.015608522, 0.087962516, 0.021952592}, source_id=4},
		{position={0.01577767, 0.089000456, 0.019158188}, source_id=5},
		{position={0.016227035, 0.08882211, 0.020778855}, source_id=6},
	};
	front_faces: [4]cooking.Convex_Clip_Face = {
		{start=0, count=3, source_face=0}, {start=3, count=3, source_face=1},
		{start=6, count=3, source_face=3}, {start=9, count=3, source_face=-1, cut_plane_id=20},
	};
	front_indices: [12]i32 = {1, 0, 2, 0, 1, 3, 0, 3, 2, 1, 2, 3};
	back_vertices: [6]cooking.Convex_Clip_Vertex = {
		{position={-0.018575847, -0.07829088, 0.043301046}, source_id=0},
		{position={-0.009069487, -0.023567975, -0.06865677}, source_id=2},
		{position={0.011221111, 0.00992924, 0.0039125383}, source_id=3},
		{position={0.015608522, 0.087962516, 0.021952592}, source_id=4},
		{position={0.01577767, 0.089000456, 0.019158188}, source_id=5},
		{position={0.016227035, 0.08882211, 0.020778855}, source_id=6},
	};
	back_faces: [5]cooking.Convex_Clip_Face = {
		{start=0, count=4, source_face=0}, {start=4, count=4, source_face=1},
		{start=8, count=3, source_face=2}, {start=11, count=4, source_face=3},
		{start=15, count=3, source_face=-1, cut_plane_id=20},
	};
	back_indices: [18]i32 = {1, 0, 3, 4, 3, 0, 2, 5, 2, 0, 1, 5, 2, 1, 4, 3, 5, 4};
	halves: cooking.Convex_Clip_Halves = {kind=.Split, source_volume=3.6092712215937301e-5,
		front={vertices=front_vertices[:], faces=front_faces[:], indices=front_indices[:], volume=8.0839527409514637e-10},
		back={vertices=back_vertices[:], faces=back_faces[:], indices=back_indices[:], volume=3.6091903197148573e-5}};
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	cut: cooking.Cooked_Cut;
	status: physics.Status;
	cut, status = cooking.cook_convex_cut(&ctx, &halves, 5.28642449e-5);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
	testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Complete);
	testing.expect_value(t, ctx.live_assets, 3);
	testing.expect(t, cut.front.volume > f64(simulation.CONVEX_HULL_MINIMUM_VOLUME) && cut.front.mass < 2e-9);
	fracture_test_check_half(t, &cut.front, halves.front);
	fracture_test_check_half(t, &cut.back, halves.back);
}

// the complete prepared pair that failed cooking during a later convex recut
fracture_test_thin_centered_cut :: proc (t: ^testing.T)
{
	front_vertices: [6]cooking.Convex_Clip_Vertex = {
		{position={-0.025541317, -0.11751434, -0.0966745}, source_id=0},
		{position={-0.024792138, -0.113321215, -0.098738655}, source_id=1},
		{position={-0.017228987, -0.10965958, -0.09902443}, source_id=3},
		{position={0.05642459, 0.28570417, 0.24764948}, source_id=4},
		{position={0.056566045, 0.2864605, 0.2476232}, source_id=5},
		{position={0.05767603, 0.28800845, 0.24856113}, source_id=6},
	};
	front_faces: [5]cooking.Convex_Clip_Face = {
		{start=0, count=3, source_face=0}, {start=3, count=4, source_face=1},
		{start=7, count=4, source_face=2}, {start=11, count=4, source_face=3},
		{start=15, count=3, source_face=-1, cut_plane_id=130},
	};
	front_indices: [18]i32 = {0, 1, 2, 1, 0, 3, 4, 0, 2, 5, 3, 1, 4, 5, 2, 3, 5, 4};
	back_vertices: [4]cooking.Convex_Clip_Vertex = {
		{position={0.067562446, 0.3404951, 0.2944376}, source_id=2},
		{position={0.05642459, 0.28570417, 0.24764948}, source_id=4},
		{position={0.056566045, 0.2864605, 0.2476232}, source_id=5},
		{position={0.05767603, 0.28800845, 0.24856113}, source_id=6},
	};
	back_faces: [4]cooking.Convex_Clip_Face = {
		{start=0, count=3, source_face=1}, {start=3, count=3, source_face=2},
		{start=6, count=3, source_face=3}, {start=9, count=3, source_face=-1, cut_plane_id=130},
	};
	back_indices: [12]i32 = {1, 0, 2, 3, 0, 1, 2, 0, 3, 1, 2, 3};
	halves: cooking.Convex_Clip_Halves = {kind=.Split, source_volume=2.9650938573887575e-6,
		front={vertices=front_vertices[:], faces=front_faces[:], indices=front_indices[:], volume=2.96017156004296e-6},
		back={vertices=back_vertices[:], faces=back_faces[:], indices=back_indices[:], volume=4.9245213782377672e-9}};
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	cut: cooking.Cooked_Cut;
	status: physics.Status;
	cut, status = cooking.cook_convex_cut(&ctx, &halves, 4.34291178e-6);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
	testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Complete);
	testing.expect_value(t, ctx.live_assets, 3);
	fracture_test_check_half(t, &cut.front, halves.front);
	fracture_test_check_half(t, &cut.back, halves.back);
}


// the exact prepared pair from the rejected step506 internal slab
fracture_test_step506_rejection :: proc (t: ^testing.T)
{
	front_vertices: [4]cooking.Convex_Clip_Vertex = {
		{position={0.11193426, 0.22523251, -0.3202615}, source_id=6},
		{position={0.1118639, 0.22523251, -0.3201453}, source_id=21},
		{position={0.11201214, 0.22551623, -0.319697}, source_id=22},
		{position={0.11175212, 0.2245179, -0.32063118}, source_id=23},
	};
	front_faces: [4]cooking.Convex_Clip_Face = {
		{start=0, count=3, source_face=4, cut_plane_id=0},
		{start=3, count=3, source_face=8, cut_plane_id=0},
		{start=6, count=3, source_face=9, cut_plane_id=0},
		{start=9, count=3, source_face=-1, cut_plane_id=1},
	};
	front_indices: [12]i32 = {1, 0, 3, 0, 1, 2, 3, 0, 2, 1, 3, 2};
	front_vertices_before: [4]cooking.Convex_Clip_Vertex = front_vertices;
	front_faces_before: [4]cooking.Convex_Clip_Face = front_faces;
	front_indices_before: [12]i32 = front_indices;
	back_vertices: [23]cooking.Convex_Clip_Vertex = {
		{position={-0.018109052, 0.22523251, 0.09415535}, source_id=0},
		{position={0.033118702, 0.22523251, -0.19007891}, source_id=1},
		{position={-0.12044194, -0.11991199, -0.26027894}, source_id=2},
		{position={0.14439079, 0.32128033, 0.32752168}, source_id=3},
		{position={0.15087898, 0.35999605, 0.09415535}, source_id=4},
		{position={0.13640907, 0.3143907, -0.14285982}, source_id=5},
		{position={-0.005898727, 0.22523251, 0.16190363}, source_id=7},
		{position={0.09737435, 0.2806967, 0.3490152}, source_id=8},
		{position={0.1331698, 0.27033186, 0.43346286}, source_id=9},
		{position={-0.12044194, -0.40206635, -0.26027894}, source_id=10},
		{position={-0.028239807, -0.11991199, -0.4125725}, source_id=11},
		{position={0.098389044, 0.17208755, -0.34775314}, source_id=12},
		{position={-0.06573316, 0.12634, 0.09415535}, source_id=13},
		{position={-0.14252084, -0.11991199, -0.13777523}, source_id=14},
		{position={-0.063486814, 0.1283555, 0.10123364}, source_id=15},
		{position={0.050334185, -0.06604077, 0.47665617}, source_id=16},
		{position={-0.13256374, -0.455627, -0.19302177}, source_id=17},
		{position={-0.0072579733, -0.28379348, 0.20708506}, source_id=18},
		{position={-0.14418592, -0.37754384, -0.12853669}, source_id=19},
		{position={0.028265547, -0.15149628, 0.4108301}, source_id=20},
		{position={0.1118639, 0.22523251, -0.3201453}, source_id=21},
		{position={0.11201214, 0.22551623, -0.319697}, source_id=22},
		{position={0.11175212, 0.2245179, -0.32063118}, source_id=23},
	};
	back_faces: [15]cooking.Convex_Clip_Face = {
		{start=0, count=3, source_face=0, cut_plane_id=0},
		{start=3, count=5, source_face=1, cut_plane_id=0},
		{start=8, count=4, source_face=2, cut_plane_id=0},
		{start=12, count=5, source_face=3, cut_plane_id=0},
		{start=17, count=6, source_face=4, cut_plane_id=0},
		{start=23, count=3, source_face=5, cut_plane_id=0},
		{start=26, count=5, source_face=6, cut_plane_id=0},
		{start=31, count=4, source_face=7, cut_plane_id=0},
		{start=35, count=4, source_face=8, cut_plane_id=0},
		{start=39, count=10, source_face=9, cut_plane_id=0},
		{start=49, count=5, source_face=10, cut_plane_id=0},
		{start=54, count=5, source_face=11, cut_plane_id=0},
		{start=59, count=6, source_face=12, cut_plane_id=0},
		{start=65, count=4, source_face=13, cut_plane_id=0},
		{start=69, count=3, source_face=-1, cut_plane_id=1},
	};
	back_indices: [72]i32 = {2, 10, 9, 13, 2, 9, 16, 18, 6, 0, 12, 14, 0, 1, 2, 13, 12, 10, 2, 1, 20, 22, 11, 8, 3, 7, 3, 4, 0, 6, 7, 1, 0, 4, 5, 20, 1, 5, 21, 19, 17, 11, 22, 21, 5, 4, 3, 8, 15, 14, 15, 8, 7, 6, 11, 17, 16, 9, 10, 13, 18, 19, 15, 14, 12, 19, 18, 16, 17, 20, 21, 22};
	back_vertices_before: [23]cooking.Convex_Clip_Vertex = back_vertices;
	back_faces_before: [15]cooking.Convex_Clip_Face = back_faces;
	back_indices_before: [72]i32 = back_indices;
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	prior: cooking.Cooked_Hull;
	status: physics.Status;
	prior, status = recipe_test_box(&ctx);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooked_hull_destroy(&prior), physics.Status.Ok);
	prior_before: cooking.Cooked_Hull = prior;
	prior_points: [8]physics.Vector3;
	prior_normals: [6]physics.Vector3;
	prior_offsets: [6]f32;
	prior_starts: [6]i32;
	prior_indices: [24]i32;
	testing.expect_value(t, prior.hull.point_count, i32(len(prior_points)));
	testing.expect_value(t, prior.hull.face_start_indices.length, i32(len(prior_starts)));
	testing.expect_value(t, prior.hull.face_vertex_indices.length, i32(len(prior_indices)));
	for index: int = 0; index < len(prior_points); index += 1
	{
		prior_points[index] = simulation.convex_hull_get_point(&prior.hull, index);
	}
	for index: int = 0; index < len(prior_starts); index += 1
	{
		prior_normals[index], prior_offsets[index] = simulation.convex_hull_get_face_plane(&prior.hull, index);
		prior_starts[index] = prior.hull.face_start_indices.memory[index];
	}
	for index: int = 0; index < len(prior_indices); index += 1
	{
		prior_indices[index] = prior.hull.face_vertex_indices.memory[index];
	}
	active_slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	for pool, power in ctx.pool.pools
	{
		active_slots[power] = pool.next_slot-pool.free_count;
	}
	for order: int = 0; order < 2; order += 1
	{
		halves: cooking.Convex_Clip_Halves = {kind=.Split, source_volume=0.040054709396381227,
			front={vertices=front_vertices[:], faces=front_faces[:], indices=front_indices[:], volume=3.57761803022183e-12},
			back={vertices=back_vertices[:], faces=back_faces[:], indices=back_indices[:], volume=0.04005470888010757}};
		if order != 0
		{
			halves.front, halves.back = halves.back, halves.front;
		}
		cut: cooking.Cooked_Cut;
		reason: cooking.Cooked_Cut_Rejection_Reason = .Below_Minimum_Volume;
		cut, status = cooking.cook_convex_cut(&ctx, &halves, 0.0586673059, &reason);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.Center_Not_Representable);
		testing.expect_value(t, cooking.cooked_cut_outcome(cut.kind, status, reason), cooking.Cut_Outcome.Numerical_Refusal);
		testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
		testing.expect_value(t, cut.front.cooked.state, cooking.Cooked_Asset_State.Empty);
		testing.expect_value(t, cut.back.cooked.state, cooking.Cooked_Asset_State.Empty);
		testing.expect_value(t, cut.storage.memory, nil);
		testing.expect_value(t, cut.owner, nil);
		testing.expect_value(t, ctx.live_assets, 1);
		for pool, power in ctx.pool.pools
		{
			testing.expect_value(t, pool.next_slot-pool.free_count, active_slots[power]);
		}
		testing.expect_value(t, cooking.cooked_hull_validate(&prior), physics.Status.Ok);
		testing.expect_value(t, prior, prior_before);
		for point, index in prior_points
		{
			testing.expect_value(t, simulation.convex_hull_get_point(&prior.hull, index), point);
		}
		for normal, index in prior_normals
		{
			actual_normal: physics.Vector3;
			actual_offset: f32;
			actual_normal, actual_offset = simulation.convex_hull_get_face_plane(&prior.hull, index);
			testing.expect_value(t, actual_normal, normal);
			testing.expect_value(t, actual_offset, prior_offsets[index]);
			testing.expect_value(t, prior.hull.face_start_indices.memory[index], prior_starts[index]);
		}
		for index, slot in prior_indices
		{
			testing.expect_value(t, prior.hull.face_vertex_indices.memory[slot], index);
		}
		testing.expect_value(t, front_vertices, front_vertices_before);
		testing.expect_value(t, front_faces, front_faces_before);
		testing.expect_value(t, front_indices, front_indices_before);
		testing.expect_value(t, back_vertices, back_vertices_before);
		testing.expect_value(t, back_faces, back_faces_before);
		testing.expect_value(t, back_indices, back_indices_before);
	}
}


// the valid producer pair whose rounded inverse lost its ordinary tensor
fracture_test_retains_ordinary_tensor :: proc (t: ^testing.T)
{
	front_vertices: [14]cooking.Convex_Clip_Vertex = {
		{position={-0.11471395, -0.0142814815, -0.40105176}, source_id=0},
		{position={-0.108585864, 0.013908207, -0.3847239}, source_id=1},
		{position={-0.11471395, -0.13182658, -0.463526}, source_id=2},
		{position={-0.14852442, -0.1709525, -0.47689867}, source_id=3},
		{position={-0.12993625, -0.108994246, -0.13327838}, source_id=4},
		{position={-0.1476013, -0.1711764, -0.4772203}, source_id=5},
		{position={0.09173144, -0.061347947, 0.32363623}, source_id=6},
		{position={-0.010339148, 0.008136012, 0.59479356}, source_id=7},
		{position={-0.07852811, 0.08097912, -0.34247765}, source_id=8},
		{position={0.10589433, 0.11062398, -0.2862352}, source_id=9},
		{position={0.18400483, 0.099780284, 0.16058563}, source_id=12},
		{position={0.0017350045, 0.043884113, 0.57883275}, source_id=13},
		{position={0.0034168123, 0.050560948, 0.57026154}, source_id=14},
		{position={0.18539418, 0.10291189, 0.1553283}, source_id=15},
	};
	front_faces: [9]cooking.Convex_Clip_Face = {
		{start=0, count=4, source_face=0, cut_plane_id=0},
		{start=4, count=5, source_face=1, cut_plane_id=0},
		{start=9, count=4, source_face=2, cut_plane_id=0},
		{start=13, count=4, source_face=3, cut_plane_id=0},
		{start=17, count=6, source_face=4, cut_plane_id=0},
		{start=23, count=6, source_face=5, cut_plane_id=0},
		{start=29, count=5, source_face=6, cut_plane_id=0},
		{start=34, count=4, source_face=7, cut_plane_id=0},
		{start=38, count=4, source_face=-1, cut_plane_id=143},
	};
	front_indices: [42]i32 = {3, 0, 2, 5, 8, 9, 2, 0, 1, 3, 4, 1, 0, 6, 10, 11, 7, 1, 4, 7, 11, 12, 8, 10, 6, 5, 2, 9, 13, 5, 6, 7, 4, 3, 8, 12, 13, 9, 10, 13, 12, 11};
	back_vertices: [6]cooking.Convex_Clip_Vertex = {
		{position={0.18577693, 0.102874756, 0.15745424}, source_id=10},
		{position={0.0039262734, 0.050371833, 0.57593614}, source_id=11},
		{position={0.18400483, 0.099780284, 0.16058563}, source_id=12},
		{position={0.0017350045, 0.043884113, 0.57883275}, source_id=13},
		{position={0.0034168123, 0.050560948, 0.57026154}, source_id=14},
		{position={0.18539418, 0.10291189, 0.1553283}, source_id=15},
	};
	back_faces: [5]cooking.Convex_Clip_Face = {
		{start=0, count=4, source_face=3, cut_plane_id=0},
		{start=4, count=3, source_face=4, cut_plane_id=0},
		{start=7, count=3, source_face=5, cut_plane_id=0},
		{start=10, count=4, source_face=7, cut_plane_id=0},
		{start=14, count=4, source_face=-1, cut_plane_id=143},
	};
	back_indices: [18]i32 = {2, 0, 1, 3, 3, 1, 4, 0, 2, 5, 4, 1, 0, 5, 2, 3, 4, 5};
	halves: cooking.Convex_Clip_Halves = {kind=.Split, source_volume=0.019850988774989125,
		front={vertices=front_vertices[:], faces=front_faces[:], indices=front_indices[:], volume=0.01984897306454831},
		back={vertices=back_vertices[:], faces=back_faces[:], indices=back_indices[:], volume=2.0162155932703577e-06}};
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	cut: cooking.Cooked_Cut;
	status: physics.Status;
	reason: cooking.Cooked_Cut_Rejection_Reason = .Center_Not_Representable;
	cut, status = cooking.cook_convex_cut(&ctx, &halves, 0.029075328260660172, &reason);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
	testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Complete);
	testing.expect_value(t, ctx.live_assets, 3);
	expected: physics.Symmetric3x3 = {3.7259997753835705e-8, -2.05485939375194e-9, 4.362686212289191e-8,
		1.5989018109507924e-8, 4.710765999504929e-9, 7.585097883122671e-9};
	testing.expect_value(t, transmute([6]u32)cut.back.inertia_tensor, transmute([6]u32)expected);
	fracture_test_check_half(t, &cut.front, halves.front);
	fracture_test_check_half(t, &cut.back, halves.back);
}

// exact step1965 source geometry exceeds the preserved volume-change admission
fracture_test_step1965_rejection :: proc (t: ^testing.T)
{
	front_vertices: [20]cooking.Convex_Clip_Vertex = {
		{position={-0.116331205, -0.019415364, -0.18623884}, source_id=0},
		{position={-0.11172943, -0.00032016402, -0.16994928}, source_id=1},
		{position={-0.0984416, 0.059831858, -0.19943134}, source_id=2},
		{position={-0.097405255, 0.063227504, -0.18195619}, source_id=3},
		{position={-0.11653231, -0.0788447, -0.18609054}, source_id=4},
		{position={-0.035175208, -0.062434345, -0.24608643}, source_id=5},
		{position={-0.00042774156, 0.10166987, 0.08507156}, source_id=6},
		{position={-0.08426471, 0.055348698, -0.20988594}, source_id=7},
		{position={-0.029284034, -0.06130241, -0.24737974}, source_id=8},
		{position={-0.035175208, -0.051015083, -0.24608643}, source_id=9},
		{position={-0.046738315, 0.06680537, -0.123305276}, source_id=11},
		{position={-0.03830868, -0.04187081, 0.09503029}, source_id=12},
		{position={-0.04088411, -0.06964534, 0.086164534}, source_id=13},
		{position={0.03344129, 0.10978036, 0.1830556}, source_id=14},
		{position={0.09739164, -0.04550565, 0.18729448}, source_id=16},
		{position={0.16496864, 0.043101713, 0.25634474}, source_id=17},
		{position={0.03401689, -0.051869083, -0.113515854}, source_id=18},
		{position={0.03488612, -0.051750395, -0.11109032}, source_id=19},
		{position={0.17199944, 0.033673853, 0.25876412}, source_id=20},
		{position={0.1720763, 0.034040283, 0.25891054}, source_id=21},
	};
	front_faces: [12]cooking.Convex_Clip_Face = {
		{start=0, count=3, source_face=0, cut_plane_id=0},
		{start=3, count=6, source_face=1, cut_plane_id=0},
		{start=9, count=4, source_face=2, cut_plane_id=0},
		{start=13, count=5, source_face=3, cut_plane_id=0},
		{start=18, count=3, source_face=4, cut_plane_id=0},
		{start=21, count=5, source_face=5, cut_plane_id=0},
		{start=26, count=5, source_face=6, cut_plane_id=0},
		{start=31, count=7, source_face=7, cut_plane_id=0},
		{start=38, count=4, source_face=8, cut_plane_id=0},
		{start=42, count=7, source_face=9, cut_plane_id=0},
		{start=49, count=7, source_face=10, cut_plane_id=0},
		{start=56, count=4, source_face=-1, cut_plane_id=19},
	};
	front_indices: [60]i32 = {5, 9, 8, 5, 4, 0, 2, 7, 9, 2, 0, 1, 3, 0, 4, 12, 11, 1, 14, 17, 18, 1, 11, 13, 6, 3, 3, 6, 10, 7, 2, 17, 14, 12, 4, 5, 8, 16, 13, 15, 10, 6, 9, 7, 10, 15, 19, 16, 8, 15, 13, 11, 12, 14, 18, 19, 16, 19, 18, 17};
	back_vertices: [6]cooking.Convex_Clip_Vertex = {
		{position={0.034665234, -0.051772464, -0.11214478}, source_id=10},
		{position={0.17219824, 0.033884823, 0.25895455}, source_id=15},
		{position={0.03401689, -0.051869083, -0.113515854}, source_id=18},
		{position={0.03488612, -0.051750395, -0.11109032}, source_id=19},
		{position={0.17199944, 0.033673853, 0.25876412}, source_id=20},
		{position={0.1720763, 0.034040283, 0.25891054}, source_id=21},
	};
	back_faces: [5]cooking.Convex_Clip_Face = {
		{start=0, count=4, source_face=4, cut_plane_id=0},
		{start=4, count=3, source_face=7, cut_plane_id=0},
		{start=7, count=4, source_face=9, cut_plane_id=0},
		{start=11, count=3, source_face=10, cut_plane_id=0},
		{start=14, count=4, source_face=-1, cut_plane_id=19},
	};
	back_indices: [18]i32 = {3, 0, 1, 4, 0, 3, 2, 5, 1, 0, 2, 4, 1, 5, 2, 3, 4, 5};
	halves: cooking.Convex_Clip_Halves = {kind=.Split, source_volume=0.0051789511442045695,
		front={vertices=front_vertices[:], faces=front_faces[:], indices=front_indices[:], volume=0.0051789413054987125},
		back={vertices=back_vertices[:], faces=back_faces[:], indices=back_indices[:], volume=9.823464726284735e-09}};
	front_vertices_before: [20]cooking.Convex_Clip_Vertex = front_vertices;
	front_faces_before: [12]cooking.Convex_Clip_Face = front_faces;
	front_indices_before: [60]i32 = front_indices;
	back_vertices_before: [6]cooking.Convex_Clip_Vertex = back_vertices;
	back_faces_before: [5]cooking.Convex_Clip_Face = back_faces;
	back_indices_before: [18]i32 = back_indices;
	// independently integrate both the source and the actual narrowed points
	source_volume: f64;
	source_volume, _, _ = fracture_test_mass_oracle(halves.back, 1, {});
	testing.expect(t, abs(source_volume / halves.back.volume - 1) <= 64 * core_math.F32_EPSILON);
	points: [6]physics.Vector3;
	normalized: [6][3]f64;
	center_status: physics.Status;
	center_reason: cooking.Cooked_Cut_Rejection_Reason;
	mass: f32 = f32(f64(f32(0.0075855040922760963)) * (halves.back.volume / (halves.front.volume + halves.back.volume)));
	_, _, _, center_status, center_reason = cooking.cooked_cut_center_points(halves.back, mass, points[:], normalized[:]);
	testing.expect_value(t, center_status, physics.Status.Invalid_Description);
	testing.expect_value(t, center_reason, cooking.Cooked_Cut_Rejection_Reason.Recentered_Volume_Not_Preserved);
	local_vertices: [6]cooking.Convex_Clip_Vertex;
	for point, index in points
	{
		local_vertices[index] = {position=point};
	}
	local_polytope: cooking.Convex_Clip_Polytope = halves.back;
	local_polytope.vertices = local_vertices[:];
	actual_volume: f64;
	actual_volume, _, _ = fracture_test_mass_oracle(local_polytope, mass, {});
	testing.expect(t, actual_volume > 0 && actual_volume <= core_math.F64_MAX);
	testing.expect(t, abs(actual_volume / source_volume - 1) > 64 * core_math.F32_EPSILON);
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	prior: cooking.Cooked_Hull;
	status: physics.Status;
	prior, status = recipe_test_box(&ctx);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooked_hull_destroy(&prior), physics.Status.Ok);
	prior_before: cooking.Cooked_Hull = prior;
	prior_points: [8]physics.Vector3;
	prior_normals: [6]physics.Vector3;
	prior_offsets: [6]f32;
	prior_starts: [6]i32;
	prior_indices: [24]i32;
	testing.expect_value(t, prior.hull.point_count, i32(len(prior_points)));
	testing.expect_value(t, prior.hull.face_start_indices.length, i32(len(prior_starts)));
	testing.expect_value(t, prior.hull.face_vertex_indices.length, i32(len(prior_indices)));
	for index: int = 0; index < len(prior_points); index += 1
	{
		prior_points[index] = simulation.convex_hull_get_point(&prior.hull, index);
	}
	for index: int = 0; index < len(prior_starts); index += 1
	{
		prior_normals[index], prior_offsets[index] = simulation.convex_hull_get_face_plane(&prior.hull, index);
		prior_starts[index] = prior.hull.face_start_indices.memory[index];
	}
	for index: int = 0; index < len(prior_indices); index += 1
	{
		prior_indices[index] = prior.hull.face_vertex_indices.memory[index];
	}
	// the opposite half really finishes native preparation before pair rollback
	front_points: [20]physics.Vector3;
	front_normalized: [20][3]f64;
	front_starts: [12]i32;
	front_native_indices: [60]i32;
	prepared: cooking.Cooked_Cut_Half;
	prepared_reason: cooking.Cooked_Cut_Rejection_Reason;
	prepared, status, prepared_reason = cooking.cooked_cut_native_half(&ctx, halves.front,
		f32(f64(f32(0.0075855040922760963)) * (halves.front.volume / (halves.front.volume + halves.back.volume))),
		front_points[:], front_starts[:], front_native_indices[:], front_normalized[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, prepared_reason, cooking.Cooked_Cut_Rejection_Reason.None);
	if prepared.cooked.hull.points.memory != nil
	{
		testing.expect_value(t, simulation.convex_hull_dispose(&prepared.cooked.hull, &ctx.pool), physics.Status.Ok);
	}
	active_slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	for pool, power in ctx.pool.pools
	{
		active_slots[power] = pool.next_slot-pool.free_count;
	}
	for order: int = 0; order < 2; order += 1
	{
		ordered: cooking.Convex_Clip_Halves = halves;
		if order != 0
		{
			ordered.front, ordered.back = ordered.back, ordered.front;
		}
		ordered_before: [size_of(cooking.Convex_Clip_Halves)]byte = transmute([size_of(cooking.Convex_Clip_Halves)]byte)ordered;
		cut: cooking.Cooked_Cut;
		reason: cooking.Cooked_Cut_Rejection_Reason = .Center_Not_Representable;
		cut, status = cooking.cook_convex_cut(&ctx, &ordered, 0.0075855040922760963, &reason);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.Recentered_Volume_Not_Preserved);
		testing.expect_value(t, cooking.cooked_cut_outcome(cut.kind, status, reason), cooking.Cut_Outcome.Numerical_Refusal);
		testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
		testing.expect_value(t, cut.front.cooked.state, cooking.Cooked_Asset_State.Empty);
		testing.expect_value(t, cut.back.cooked.state, cooking.Cooked_Asset_State.Empty);
		testing.expect_value(t, cut.storage.memory, nil);
		testing.expect_value(t, cut.owner, nil);
		testing.expect_value(t, ctx.live_assets, 1);
		testing.expect_value(t, transmute([size_of(cooking.Convex_Clip_Halves)]byte)ordered, ordered_before);
		for pool, power in ctx.pool.pools
		{
			testing.expect_value(t, pool.next_slot-pool.free_count, active_slots[power]);
		}
		testing.expect_value(t, cooking.cooked_hull_validate(&prior), physics.Status.Ok);
		testing.expect_value(t, prior, prior_before);
		for point, index in prior_points
		{
			testing.expect_value(t, simulation.convex_hull_get_point(&prior.hull, index), point);
		}
		for normal, index in prior_normals
		{
			actual_normal: physics.Vector3;
			actual_offset: f32;
			actual_normal, actual_offset = simulation.convex_hull_get_face_plane(&prior.hull, index);
			testing.expect_value(t, actual_normal, normal);
			testing.expect_value(t, actual_offset, prior_offsets[index]);
			testing.expect_value(t, prior.hull.face_start_indices.memory[index], prior_starts[index]);
		}
		for index, slot in prior_indices
		{
			testing.expect_value(t, prior.hull.face_vertex_indices.memory[slot], index);
		}
		testing.expect_value(t, front_vertices, front_vertices_before);
		testing.expect_value(t, front_faces, front_faces_before);
		testing.expect_value(t, front_indices, front_indices_before);
		testing.expect_value(t, back_vertices, back_vertices_before);
		testing.expect_value(t, back_faces, back_faces_before);
		testing.expect_value(t, back_indices, back_indices_before);
	}
}

// the exact dense-cut pair isolates a finite SPD inverse outside its product budget
fracture_test_dense_inverse_rejection :: proc (t: ^testing.T)
{
	front_vertices: [30]cooking.Convex_Clip_Vertex = {
		{position={-0.02982257, -0.6456305, 0.19155736}, source_id=0},
		{position={-0.15098716, -0.6456305, 0.28090882}, source_id=1},
		{position={0.08747019, 0.8991314, -0.09990467}, source_id=2},
		{position={0.0807284, 0.87989193, -0.2711704}, source_id=3},
		{position={-0.2150501, -0.7128747, -0.09990467}, source_id=4},
		{position={-0.21405843, -0.7111467, -0.06340034}, source_id=5},
		{position={-0.21179703, -0.70436907, -0.0092796385}, source_id=6},
		{position={-0.19529052, -0.6456305, 0.29063475}, source_id=7},
		{position={-0.20398147, -0.6772378, 0.1397076}, source_id=8},
		{position={-0.21333423, -0.682816, -0.31459698}, source_id=9},
		{position={-0.21525022, -0.70548373, -0.1867185}, source_id=10},
		{position={-0.21544594, -0.7114895, -0.13577464}, source_id=11},
		{position={0.13489419, 0.83313715, -0.29593226}, source_id=12},
		{position={-0.11625078, -0.6903244, -0.09990467}, source_id=13},
		{position={0.0019836463, -0.6456305, 0.13902189}, source_id=14},
		{position={-0.06535676, -0.67441016, 0.0045784563}, source_id=15},
		{position={-0.21262115, -0.68239075, -0.31649694}, source_id=16},
		{position={-0.17583978, -0.6927626, -0.23021403}, source_id=17},
		{position={-0.14754818, -0.69471544, -0.16681406}, source_id=18},
		{position={0.21563552, 0.796923, -0.09990467}, source_id=19},
		{position={0.066425115, 0.8201877, -0.4406629}, source_id=20},
		{position={-0.21326259, -0.6820972, -0.3180571}, source_id=21},
		{position={0.07675955, -0.5254274, 0.30918726}, source_id=22},
		{position={-0.1319135, -0.6058829, 0.33172983}, source_id=23},
		{position={0.086710505, 0.88529307, 0.0005913973}, source_id=24},
		{position={0.2612537, 0.7421998, 0.027723417}, source_id=26},
		{position={0.10794324, -0.50635475, 0.30427763}, source_id=27},
		{position={-0.18843284, -0.61330086, 0.33387148}, source_id=28},
		{position={-0.18639265, -0.6125385, 0.33447865}, source_id=29},
		{position={-0.14743057, -0.3900478, 0.28492054}, source_id=30},
	};
	front_faces: [18]cooking.Convex_Clip_Face = {
		{start=0, count=5, source_face=0, cut_plane_id=0},
		{start=5, count=4, source_face=1, cut_plane_id=0},
		{start=9, count=4, source_face=2, cut_plane_id=0},
		{start=13, count=3, source_face=3, cut_plane_id=0},
		{start=16, count=4, source_face=4, cut_plane_id=0},
		{start=20, count=4, source_face=5, cut_plane_id=0},
		{start=24, count=4, source_face=6, cut_plane_id=0},
		{start=28, count=4, source_face=7, cut_plane_id=0},
		{start=32, count=5, source_face=8, cut_plane_id=0},
		{start=37, count=4, source_face=9, cut_plane_id=0},
		{start=41, count=3, source_face=10, cut_plane_id=0},
		{start=44, count=3, source_face=11, cut_plane_id=0},
		{start=47, count=4, source_face=12, cut_plane_id=0},
		{start=51, count=4, source_face=13, cut_plane_id=0},
		{start=55, count=15, source_face=14, cut_plane_id=0},
		{start=70, count=12, source_face=15, cut_plane_id=0},
		{start=82, count=7, source_face=16, cut_plane_id=0},
		{start=89, count=3, source_face=-1, cut_plane_id=25},
	};
	front_indices: [92]i32 = {1, 23, 28, 27, 7, 0, 22, 23, 1, 0, 14, 26, 22, 16, 9, 21, 16, 17, 10, 9, 17, 18, 11, 10, 18, 13, 4, 11, 13, 15, 5, 4, 14, 0, 6, 5, 15, 6, 0, 1, 8, 8, 1, 7, 3, 12, 20, 2, 19, 12, 3, 24, 25, 19, 2, 3, 20, 21, 9, 10, 11, 4, 5, 6, 8, 7, 27, 29, 24, 2, 25, 26, 14, 15, 13, 18, 17, 16, 21, 20, 12, 19, 25, 24, 29, 28, 23, 22, 26, 27, 28, 29};
	back_vertices: [4]cooking.Convex_Clip_Vertex = {
		{position={-0.18832111, -0.61277413, 0.33457595}, source_id=25},
		{position={-0.18843284, -0.61330086, 0.33387148}, source_id=28},
		{position={-0.18639265, -0.6125385, 0.33447865}, source_id=29},
		{position={-0.14743057, -0.3900478, 0.28492054}, source_id=30},
	};
	back_faces: [4]cooking.Convex_Clip_Face = {
		{start=0, count=3, source_face=0, cut_plane_id=0},
		{start=3, count=3, source_face=14, cut_plane_id=0},
		{start=6, count=3, source_face=16, cut_plane_id=0},
		{start=9, count=3, source_face=-1, cut_plane_id=25},
	};
	back_indices: [12]i32 = {2, 0, 1, 1, 0, 3, 3, 0, 2, 1, 3, 2};
	source_mass: f32 = 0.14863453805446625;
	halves: cooking.Convex_Clip_Halves = {kind=.Split, source_volume=0.10147924323517435,
		front={vertices=front_vertices[:], faces=front_faces[:], indices=front_indices[:], volume=0.10147917365503865},
		back={vertices=back_vertices[:], faces=back_faces[:], indices=back_indices[:], volume=5.754206784112964e-08}};
	front_vertices_before: [30]cooking.Convex_Clip_Vertex = front_vertices;
	front_faces_before: [18]cooking.Convex_Clip_Face = front_faces;
	front_indices_before: [92]i32 = front_indices;
	back_vertices_before: [4]cooking.Convex_Clip_Vertex = back_vertices;
	back_faces_before: [4]cooking.Convex_Clip_Face = back_faces;
	back_indices_before: [12]i32 = back_indices;
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	prior: cooking.Cooked_Hull;
	status: physics.Status;
	prior, status = recipe_test_box(&ctx);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooked_hull_destroy(&prior), physics.Status.Ok);
	prior_before: cooking.Cooked_Hull = prior;
	prior_points: [8]physics.Vector3;
	prior_normals: [6]physics.Vector3;
	prior_offsets: [6]f32;
	prior_starts: [6]i32;
	prior_indices: [24]i32;
	testing.expect_value(t, prior.hull.point_count, i32(len(prior_points)));
	testing.expect_value(t, prior.hull.face_start_indices.length, i32(len(prior_starts)));
	testing.expect_value(t, prior.hull.face_vertex_indices.length, i32(len(prior_indices)));
	for index: int = 0; index < len(prior_points); index += 1
	{
		prior_points[index] = simulation.convex_hull_get_point(&prior.hull, index);
	}
	for index: int = 0; index < len(prior_starts); index += 1
	{
		prior_normals[index], prior_offsets[index] = simulation.convex_hull_get_face_plane(&prior.hull, index);
		prior_starts[index] = prior.hull.face_start_indices.memory[index];
	}
	for index: int = 0; index < len(prior_indices); index += 1
	{
		prior_indices[index] = prior.hull.face_vertex_indices.memory[index];
	}
	// direct half rejection leaves no native owner before independent admission checks
	points: [4]physics.Vector3;
	normalized: [4][3]f64;
	starts: [4]i32;
	indices: [12]i32;
	half: cooking.Cooked_Cut_Half;
	reason: cooking.Cooked_Cut_Rejection_Reason;
	mass: f32 = f32(f64(source_mass) * (halves.back.volume / (halves.front.volume + halves.back.volume)));
	testing.expect_value(t, mass, f32(8.4280678436243761e-8));
	half, status, reason = cooking.cooked_cut_native_half(&ctx, halves.back, mass, points[:], starts[:], indices[:], normalized[:]);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.Inverse_Product_Not_Preserved);
	testing.expect_value(t, half.cooked.hull.points.memory, nil);
	testing.expect_value(t, ctx.live_assets, 1);
	center: physics.Vector3;
	tensor: physics.Symmetric3x3;
	volume: f64;
	center, tensor, volume, status, reason = cooking.cooked_cut_center_points(halves.back, mass, points[:], normalized[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect(t, volume > f64(simulation.CONVEX_HULL_MINIMUM_VOLUME));
	oracle_volume: f64;
	oracle_center: [3]f64;
	oracle_tensor: [3][3]f64;
	oracle_volume, oracle_center, _ = fracture_test_mass_oracle(halves.back, mass, center);
	testing.expect(t, abs(oracle_volume / halves.back.volume - 1) <= 64 * core_math.F32_EPSILON);
	local_vertices: [4]cooking.Convex_Clip_Vertex;
	for point, index in points
	{
		local_vertices[index] = {position=point};
	}
	local_polytope: cooking.Convex_Clip_Polytope = halves.back;
	local_polytope.vertices = local_vertices[:];
	local_volume: f64;
	local_center: [3]f64;
	local_volume, local_center, oracle_tensor = fracture_test_mass_oracle(local_polytope, mass, {});
	testing.expect(t, abs(local_volume / volume - 1) <= 64 * core_math.F32_EPSILON);
	ordinary: matrix[3, 3]f64;
	ordinary[0, 0], ordinary[1, 1], ordinary[2, 2] = f64(tensor.xx), f64(tensor.yy), f64(tensor.zz);
	ordinary[0, 1], ordinary[1, 0] = f64(tensor.yx), f64(tensor.yx);
	ordinary[0, 2], ordinary[2, 0] = f64(tensor.zx), f64(tensor.zx);
	ordinary[1, 2], ordinary[2, 1] = f64(tensor.zy), f64(tensor.zy);
	for row: int = 0; row < 3; row += 1
	{
		for column: int = 0; column < 3; column += 1
		{
			testing.expect_value(t, f32(ordinary[row, column]), f32(oracle_tensor[row][column]));
		}
	}
	wide_inverse: matrix[3, 3]f64 = linalg.inverse(ordinary);
	inverse: physics.Symmetric3x3 = {f32(wide_inverse[0, 0]), f32(wide_inverse[1, 0]), f32(wide_inverse[1, 1]),
		f32(wide_inverse[2, 0]), f32(wide_inverse[2, 1]), f32(wide_inverse[2, 2])};
	captured_inverse: physics.Symmetric3x3 = {2.603228e12, 1.4364339e13, 7.944655e13, -3.1836867e12, -1.760709e13, 3.9082947e12};
	testing.expect_value(t, transmute([6]u32)inverse, transmute([6]u32)captured_inverse);
	testing.expect_value(t, physics.compound_mass_tensor_validate(tensor), physics.Status.Ok);
	testing.expect_value(t, physics.compound_mass_tensor_validate(inverse), physics.Status.Ok);
	testing.expect(t, simulation.constraint_positive_finite(1/mass) == .Present);
	testing.expect_value(t, physics.compound_mass_inverse_validate(tensor, inverse), physics.Status.Invalid_Description);
	product: f64 = ordinary[2, 0]*f64(inverse.yx) + ordinary[2, 1]*f64(inverse.yy) + ordinary[2, 2]*f64(inverse.zy);
	testing.expect_value(t, product, f64(-0.00027472729016153608));
	// independently admit the actual native geometry without publishing the rejected half
	native_starts: [4]i32 = {0, 3, 6, 9};
	hull: simulation.Convex_Hull;
	status = simulation.convex_hull_create(&hull, &points[0], len(points), &native_starts[0], len(native_starts),
		&back_indices[0], len(back_indices), &ctx.pool);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, simulation.convex_hull_validate(&hull), physics.Status.Ok);
	bounds: simulation.Shape_Bounds = simulation.convex_hull_bounds(&hull, {0, 0, 0, 1});
	testing.expect(t, simulation.constraint_vector3_finite(bounds.min) == .Present &&
		simulation.constraint_vector3_finite(bounds.max) == .Present &&
		simulation.constraint_finite(bounds.maximum_radius) == .Present &&
		simulation.constraint_finite(bounds.maximum_angular_expansion) == .Present);
	scale: f64 = max(f64(bounds.max.x)-f64(bounds.min.x),
		max(f64(bounds.max.y)-f64(bounds.min.y), f64(bounds.max.z)-f64(bounds.min.z)));
	actual_center: [3]f64 = {f64(center.x), f64(center.y), f64(center.z)};
	for axis: int = 0; axis < 3; axis += 1
	{
		testing.expect(t, abs(actual_center[axis]-oracle_center[axis]) <= 2e-5*scale);
		testing.expect(t, abs(local_center[axis]) <= 16*core_math.F32_EPSILON*scale);
	}
	for face, face_index in back_faces
	{
		normal: physics.Vector3;
		offset: f32;
		normal, offset = simulation.convex_hull_get_face_plane(&hull, face_index);
		n: [3]f64 = {f64(normal.x), f64(normal.y), f64(normal.z)};
		testing.expect(t, abs(n[0]*n[0]+n[1]*n[1]+n[2]*n[2]-1) <= 32*core_math.F32_EPSILON);
		testing.expect(t, simulation.constraint_finite(offset) == .Present);
		a_point: physics.Vector3 = points[int(back_indices[int(face.start)])];
		a: [3]f64 = {f64(a_point.x), f64(a_point.y), f64(a_point.z)};
		for point in points
		{
			d: [3]f64 = [3]f64{f64(point.x), f64(point.y), f64(point.z)}-a;
			testing.expect(t, n[0]*d[0]+n[1]*d[1]+n[2]*d[2] <= 32*core_math.F32_EPSILON*scale);
		}
		for index: int = 0; index < int(face.count); index += 1
		{
			p: physics.Vector3 = points[int(back_indices[int(face.start)+index])];
			q: physics.Vector3 = points[int(back_indices[int(face.start)+(index+1)%int(face.count)])];
			d: [3]f64 = [3]f64{f64(p.x), f64(p.y), f64(p.z)}-a;
			testing.expect(t, p != q);
			testing.expect(t, abs(n[0]*d[0]+n[1]*d[1]+n[2]*d[2]) <= 32*core_math.F32_EPSILON*scale);
		}
	}
	testing.expect_value(t, simulation.convex_hull_dispose(&hull, &ctx.pool), physics.Status.Ok);
	// the opposite half really finishes native preparation before pair rollback
	front_points: [30]physics.Vector3;
	front_normalized: [30][3]f64;
	front_starts: [18]i32;
	front_native_indices: [92]i32;
	prepared: cooking.Cooked_Cut_Half;
	prepared_reason: cooking.Cooked_Cut_Rejection_Reason;
	prepared, status, prepared_reason = cooking.cooked_cut_native_half(&ctx, halves.front,
		f32(f64(source_mass) * (halves.front.volume / (halves.front.volume + halves.back.volume))),
		front_points[:], front_starts[:], front_native_indices[:], front_normalized[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, prepared_reason, cooking.Cooked_Cut_Rejection_Reason.None);
	if prepared.cooked.hull.points.memory != nil
	{
		testing.expect_value(t, simulation.convex_hull_dispose(&prepared.cooked.hull, &ctx.pool), physics.Status.Ok);
	}
	active_slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	for pool, power in ctx.pool.pools
	{
		active_slots[power] = pool.next_slot-pool.free_count;
	}
	for order: int = 0; order < 2; order += 1
	{
		ordered: cooking.Convex_Clip_Halves = halves;
		if order != 0
		{
			ordered.front, ordered.back = ordered.back, ordered.front;
		}
		ordered_before: [size_of(cooking.Convex_Clip_Halves)]byte = transmute([size_of(cooking.Convex_Clip_Halves)]byte)ordered;
		cut: cooking.Cooked_Cut;
		reason = .Center_Not_Representable;
		cut, status = cooking.cook_convex_cut(&ctx, &ordered, source_mass, &reason);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, reason, cooking.Cooked_Cut_Rejection_Reason.Inverse_Product_Not_Preserved);
		testing.expect_value(t, cooking.cooked_cut_outcome(cut.kind, status, reason), cooking.Cut_Outcome.Numerical_Refusal);
		testing.expect_value(t, cut.kind, cooking.Cooked_Cut_Kind.Rejected);
		testing.expect_value(t, cut.front.cooked.state, cooking.Cooked_Asset_State.Empty);
		testing.expect_value(t, cut.back.cooked.state, cooking.Cooked_Asset_State.Empty);
		testing.expect_value(t, cut.storage.memory, nil);
		testing.expect_value(t, cut.owner, nil);
		testing.expect_value(t, ctx.live_assets, 1);
		testing.expect_value(t, transmute([size_of(cooking.Convex_Clip_Halves)]byte)ordered, ordered_before);
		for pool, power in ctx.pool.pools
		{
			testing.expect_value(t, pool.next_slot-pool.free_count, active_slots[power]);
		}
		testing.expect_value(t, cooking.cooked_hull_validate(&prior), physics.Status.Ok);
		testing.expect_value(t, prior, prior_before);
		for point, index in prior_points
		{
			testing.expect_value(t, simulation.convex_hull_get_point(&prior.hull, index), point);
		}
		for normal, index in prior_normals
		{
			actual_normal: physics.Vector3;
			actual_offset: f32;
			actual_normal, actual_offset = simulation.convex_hull_get_face_plane(&prior.hull, index);
			testing.expect_value(t, actual_normal, normal);
			testing.expect_value(t, actual_offset, prior_offsets[index]);
			testing.expect_value(t, prior.hull.face_start_indices.memory[index], prior_starts[index]);
		}
		for index, slot in prior_indices
		{
			testing.expect_value(t, prior.hull.face_vertex_indices.memory[slot], index);
		}
		testing.expect_value(t, front_vertices, front_vertices_before);
		testing.expect_value(t, front_faces, front_faces_before);
		testing.expect_value(t, front_indices, front_indices_before);
		testing.expect_value(t, back_vertices, back_vertices_before);
		testing.expect_value(t, back_faces, back_faces_before);
		testing.expect_value(t, back_indices, back_indices_before);
	}
}
