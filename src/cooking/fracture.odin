// direct, pair-atomic conversion of closed clipped polygon products to native assets
package cooking

import memory "entasis:memory"

import "base:intrinsics"
import "core:math"
import linalg "core:math/linalg"
import "core:simd"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import wide "entasis:internal/wide"

Cooked_Cut_Kind :: enum u8
{
	Rejected,
	Not_Cut,
	Complete,
}

// non-None reasons identify verified numerical or representation rejections
// returned with Invalid_Description. other failures retain None
Cooked_Cut_Rejection_Reason :: enum u8
{
	None,
	Center_Not_Representable,
	Below_Minimum_Volume,
	Recentered_Volume_Not_Preserved,
	Inverse_Product_Not_Preserved,
}

Cut_Outcome :: enum u8
{
	Failed,
	No_Cut,
	Numerical_Refusal,
	Complete,
}

// interpret the result and its reported cause without rechecking geometry
cooked_cut_outcome :: proc "contextless" (
	kind: Cooked_Cut_Kind, status: physics.Status, rejection: Cooked_Cut_Rejection_Reason,
) -> Cut_Outcome
{
	if status == .Invalid_Description
	{
		#partial switch rejection
		{
		case .Center_Not_Representable, .Below_Minimum_Volume,
			.Recentered_Volume_Not_Preserved, .Inverse_Product_Not_Preserved:
			return .Numerical_Refusal;
		}
	}
	if status == .Ok
	{
		#partial switch kind
		{
		case .Not_Cut: return .No_Cut;
		case .Complete: return .Complete;
		}
	}
	return .Failed;
}

Cooked_Cut_Half :: struct
{
	cooked: Cooked_Hull,
	mass: f32,
	volume: f64,
	inertia: physics.Body_Inertia,
	inertia_tensor: physics.Symmetric3x3,
}

// independent of collision COM-local positions. vertex IDs index the immediate
// convex_clip_prepare source/crossing table, not persistent World entities.
// faces retain clipped polygon order. their starts/counts address the corresponding
// native face stream, preserving the original ring order and winding
// cap vertices retain the exact front source-frame
// boundary. the back boundary has reversed winding. no scratch is borrowed
Cooked_Cut_Provenance :: struct
{
	vertex_ids: [2][]i32,
	faces: [2][]Convex_Clip_Face,
	cap: []Convex_Clip_Vertex,
}

// three independently counted assets: two ordinary Cooked_Hull owners plus the
// provenance block. the context must stay at a stable address. do not copy live
// ownership. individual halves may be imported/destroyed with existing APIs.
// cooked_cut_destroy releases remaining halves and provenance. input classification/clipping
// storage may be reused immediately after this value is returned
Cooked_Cut :: struct
{
	kind: Cooked_Cut_Kind,
	source_kind: Convex_Cut_Kind,
	front, back: Cooked_Cut_Half,
	provenance: Cooked_Cut_Provenance,
	storage: memory.Buffer(u64),
	owner: ^Cooking_Context,
}

// source-relative tetrahedral COM integration over the closed polygon view.
// no point-cloud reconstruction or face search.
// the second pass measures actual narrowed COM-local points and returns their
// ordinary tensor for the final inverse inertia preparation. normalize
// each vertex once per pass in the caller's disjoint scratch. every face reuses
// those exact f64 values without changing the fan reduction order. register
// lanes are xyzx. the fourth lane duplicates x and never reads a fourth source
// coordinate. cross-product terms and tensor entries are independent lanes.
// the three-term dot retains its scalar addition order. no approximate math
cooked_cut_center_points :: proc "contextless" (
	polytope: Convex_Clip_Polytope, mass: f32, points: []physics.Vector3, normalized: [][3]f64,
) -> (physics.Vector3, physics.Symmetric3x3, f64, physics.Status, Cooked_Cut_Rejection_Reason)
{
	origin: physics.Vector3 = polytope.vertices[0].position;
	lower, upper: [3]f64;
	for vertex, index in polytope.vertices
	{
		p: [3]f64 = convex_clip_relative64(vertex.position, origin, 1);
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
	first_wide: simd.f64x4;
	for face in polytope.faces
	{
		ring: []i32 = polytope.indices[int(face.start):int(face.start) + int(face.count)];
		// the producer admits finite, bounded coordinates. a fan rooted at the
		// integration origin contributes exactly zero volume and first moment
		if ring[0] == 0
		{
			continue;
		}
		a_point: [3]f64 = normalized[int(ring[0])];
		b_point: [3]f64 = normalized[int(ring[1])];
		a: simd.f64x4 = {a_point[0], a_point[1], a_point[2], a_point[0]};
		b: simd.f64x4 = {b_point[0], b_point[1], b_point[2], b_point[0]};
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			c_point: [3]f64 = normalized[int(ring[index + 1])];
			c: simd.f64x4 = {c_point[0], c_point[1], c_point[2], c_point[0]};
			cross: simd.f64x4 = simd.swizzle(b, 1, 2, 0, 1) * simd.swizzle(c, 2, 0, 1, 2) -
				simd.swizzle(b, 2, 0, 1, 2) * simd.swizzle(c, 1, 2, 0, 1);
			product: simd.f64x4 = a * cross;
			v: f64 = (simd.extract(product, 0) + simd.extract(product, 1) + simd.extract(product, 2)) / 6;
			volume += v;
			first_wide += (a + b + c) * simd.f64x4(v);
			b = c;
		}
	}
	first: [3]f64 = {simd.extract(first_wide, 0), simd.extract(first_wide, 1), simd.extract(first_wide, 2)};
	if !(volume > 0 && volume <= math.F64_MAX)
	{
		return {}, {}, 0, .Invalid_Description, .None;
	}
	center64: [3]f64 = [3]f64{f64(origin.x), f64(origin.y), f64(origin.z)} + first * (scale / (4 * volume));
	center: physics.Vector3 = {f32(center64[0]), f32(center64[1]), f32(center64[2])};
	if simulation.constraint_vector3_finite(center) == .Missing
	{
		return {}, {}, 0, .Invalid_Description, .None;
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
				return {}, {}, 0, .Invalid_Description, .None;
			}
		}
		normalized[index] = actual / scale;
	}
	source_volume: f64 = volume;
	volume = 0;
	// keep xx/yy/zz and yx/zx/zy moments in separate ordered accumulators.
	// no reduction across triangles or change to their scalar expression order
	diagonal: simd.f64x4;
	off_diagonal: simd.f64x4;
	first_wide = {};
	for face in polytope.faces
	{
		ring: []i32 = polytope.indices[int(face.start):int(face.start) + int(face.count)];
		a_point: [3]f64 = normalized[int(ring[0])];
		b_point: [3]f64 = normalized[int(ring[1])];
		a: simd.f64x4 = {a_point[0], a_point[1], a_point[2], a_point[0]};
		b: simd.f64x4 = {b_point[0], b_point[1], b_point[2], b_point[0]};
		a_square: simd.f64x4 = a * a;
		a_product: simd.f64x4 = simd.swizzle(a, 1, 2, 2, 1) * simd.swizzle(a, 0, 0, 1, 0);
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			c_point: [3]f64 = normalized[int(ring[index + 1])];
			c: simd.f64x4 = {c_point[0], c_point[1], c_point[2], c_point[0]};
			cross: simd.f64x4 = simd.swizzle(b, 1, 2, 0, 1) * simd.swizzle(c, 2, 0, 1, 2) -
				simd.swizzle(b, 2, 0, 1, 2) * simd.swizzle(c, 1, 2, 0, 1);
			product: simd.f64x4 = a * cross;
			v: f64 = (simd.extract(product, 0) + simd.extract(product, 1) + simd.extract(product, 2)) / 6;
			sum: simd.f64x4 = a + b + c;
			volume += v;
			first_wide += sum * simd.f64x4(v);
			scaling: simd.f64x4 = simd.f64x4(v / 20);
			diagonal += (sum * sum + a_square + b * b + c * c) * scaling;
			off_diagonal += (simd.swizzle(sum, 1, 2, 2, 1) * simd.swizzle(sum, 0, 0, 1, 0) +
				a_product + simd.swizzle(b, 1, 2, 2, 1) * simd.swizzle(b, 0, 0, 1, 0) +
				simd.swizzle(c, 1, 2, 2, 1) * simd.swizzle(c, 0, 0, 1, 0)) * scaling;
			b = c;
		}
	}
	first = {simd.extract(first_wide, 0), simd.extract(first_wide, 1), simd.extract(first_wide, 2)};
	actual_volume: f64 = volume * scale * scale * scale;
	if !(actual_volume > 0 && actual_volume <= math.F64_MAX) ||
		abs(actual_volume / polytope.volume - 1) > 64 * math.F32_EPSILON
	{
		if actual_volume > 0 && actual_volume <= math.F64_MAX &&
			polytope.volume > 0 && polytope.volume <= math.F64_MAX
		{
			integrated_source_volume: f64 = source_volume * scale * scale * scale;
			if integrated_source_volume > 0 && integrated_source_volume <= math.F64_MAX &&
				abs(integrated_source_volume / polytope.volume - 1) <= 64 * math.F32_EPSILON &&
				abs(actual_volume / integrated_source_volume - 1) > 64 * math.F32_EPSILON
			{
				return {}, {}, 0, .Invalid_Description, .Recentered_Volume_Not_Preserved;
			}
		}
		return {}, {}, 0, .Invalid_Description, .None;
	}
	for axis: int = 0; axis < 3; axis += 1
	{
		if abs(first[axis] * scale / (4 * volume)) > 16 * math.F32_EPSILON * extent[axis]
		{
			// a representable source does not imply a representable f32 COM pose
			return {}, {}, 0, .Invalid_Description, .Center_Not_Representable;
		}
	}
	factor: f64 = f64(mass) * scale * scale / volume;
	tensor: physics.Symmetric3x3 = {
		f32((simd.extract(diagonal, 1) + simd.extract(diagonal, 2)) * factor), f32(-simd.extract(off_diagonal, 0) * factor),
		f32((simd.extract(diagonal, 0) + simd.extract(diagonal, 2)) * factor), f32(-simd.extract(off_diagonal, 1) * factor),
		f32(-simd.extract(off_diagonal, 2) * factor), f32((simd.extract(diagonal, 0) + simd.extract(diagonal, 1)) * factor),
	};
	return center, tensor, actual_volume, physics.compound_mass_tensor_validate(tensor), .None;
}

// preserve complete polygon rings for native plane production, including
// collinear vertices and their unchanged IDs
// after native arithmetic, admit its actual f32 planes, bounds and inverse tensor.
// the caller provides disjoint scratch with one [3]f64 slot per point. reuse
// that same span only after integration has finished reading its normalized data
cooked_cut_native_half :: proc (
	ctx: ^Cooking_Context, polytope: Convex_Clip_Polytope, mass: f32,
	points: []physics.Vector3, starts, indices: []i32, normalized: [][3]f64,
	allocation: ^memory.Memory_Status = nil,
	clip_status: ^Convex_Clip_Status = nil,
) -> (Cooked_Cut_Half, physics.Status, Cooked_Cut_Rejection_Reason)
{
	result: Cooked_Cut_Half;
	tensor: physics.Symmetric3x3;
	status: physics.Status;
	rejection: Cooked_Cut_Rejection_Reason;
	result.cooked.center, tensor, result.volume, status, rejection = cooked_cut_center_points(polytope, mass, points, normalized);
	if status != .Ok
	{
		return {}, status, rejection;
	}
	if result.volume <= f64(simulation.CONVEX_HULL_MINIMUM_VOLUME)
	{
		return {}, .Invalid_Description, .Below_Minimum_Volume;
	}
	// integration has finished. its disjoint f64 scratch is now three exact
	// widened coordinate columns, traversed contiguously during plane admission
	coordinate_count: int = len(points);
	coordinates: [^]f64 = cast([^]f64)raw_data(normalized);
	x: []f64 = coordinates[:coordinate_count];
	y: []f64 = coordinates[coordinate_count:2 * coordinate_count];
	z: []f64 = coordinates[2 * coordinate_count:3 * coordinate_count];
	for point, index in points
	{
		x[index] = f64(point.x);
		y[index] = f64(point.y);
		z[index] = f64(point.z);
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
		raw_data(starts), len(starts), raw_data(indices), len(indices), &ctx.pool, allocation);
	if status != .Ok
	{
		return {}, status, .None;
	}
	// integration already checked the actual COM-local ordinary tensor in f64
	// invert that tensor once, avoiding a second f32 moment traversal and its
	// cancellation before the unchanged runtime inverse consistency admission
	ordinary: matrix[3, 3]f64;
	ordinary[0, 0], ordinary[1, 1], ordinary[2, 2] = f64(tensor.xx), f64(tensor.yy), f64(tensor.zz);
	ordinary[0, 1], ordinary[1, 0] = f64(tensor.yx), f64(tensor.yx);
	ordinary[0, 2], ordinary[2, 0] = f64(tensor.zx), f64(tensor.zx);
	ordinary[1, 2], ordinary[2, 1] = f64(tensor.zy), f64(tensor.zy);
	inverse: matrix[3, 3]f64 = linalg.inverse(ordinary);
	result.inertia.inverse_mass = 1/mass;
	result.inertia.inverse_inertia_tensor = {f32(inverse[0, 0]), f32(inverse[1, 0]), f32(inverse[1, 1]),
		f32(inverse[2, 0]), f32(inverse[2, 1]), f32(inverse[2, 2])};
	inverse_mass_admission: simulation.Reference_State = simulation.constraint_positive_finite(result.inertia.inverse_mass);
	inverse_tensor_status: physics.Status = physics.compound_mass_tensor_validate(result.inertia.inverse_inertia_tensor);
	inverse_product_status: physics.Status = .Invalid_Description;
	if inverse_mass_admission == .Present && inverse_tensor_status == .Ok
	{
		inverse_product_status = physics.compound_mass_inverse_validate(tensor, result.inertia.inverse_inertia_tensor);
	}
	// retain native geometry admission independently until every existing check
	// finishes, so a product-only reason cannot conceal a combined geometry error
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
	narrowing: Convex_Clip_Status = .Ok;
	for face, face_index in polytope.faces
	{
		normal: physics.Vector3;
		offset: f32;
		normal, offset = simulation.convex_hull_get_face_plane(&result.cooked.hull, face_index);
		n: [3]f64 = {f64(normal.x), f64(normal.y), f64(normal.z)};
		if !(abs(convex_clip_dot64(n, n) - 1) <= 32 * math.F32_EPSILON) ||
			simulation.constraint_finite(offset) == .Missing
		{
			status = .Invalid_Description;
			break;
		}
		a_id: int = int(indices[int(face.start)]);
		a: [3]f64 = {x[a_id], y[a_id], z[a_id]};
		for point_index: int = 0; point_index < coordinate_count; point_index += 1
		{
			delta: [3]f64 = {x[point_index] - a[0], y[point_index] - a[1], z[point_index] - a[2]};
			if convex_clip_dot64(n, delta) > 32 * math.F32_EPSILON * scale
			{
				narrowing = .Numerical_Failure;
			}
		}
		for index: int = 0; index < int(face.count); index += 1
		{
			next: int = index + 1;
			if next == int(face.count)
			{
				next = 0;
			}
			p_id: int = int(indices[int(face.start) + index]);
			q_id: int = int(indices[int(face.start) + next]);
			p: [3]f64 = {x[p_id], y[p_id], z[p_id]};
			if (p[0] == x[q_id] && p[1] == y[q_id] && p[2] == z[q_id]) ||
				abs(convex_clip_dot64(n, p - a)) > 32 * math.F32_EPSILON * scale
			{
				narrowing = .Numerical_Failure;
			}
		}
	}
	if status == .Ok && narrowing == .Ok && inverse_mass_admission == .Present && inverse_tensor_status == .Ok && inverse_product_status != .Ok
	{
		rejection = .Inverse_Product_Not_Preserved;
	}
	if inverse_mass_admission == .Missing || inverse_tensor_status != .Ok || inverse_product_status != .Ok
	{
		status = .Invalid_Description;
	}
	if status == .Ok && narrowing != .Ok
	{
		// the raw topology and native constructor admitted this half. its
		// recentered coordinates fail the final face representation checks
		if clip_status != nil
		{
			clip_status^ = narrowing;
		}
		status = .Invalid_Description;
	}
	if status != .Ok
	{
		_ = simulation.convex_hull_dispose(&result.cooked.hull, &ctx.pool);
		return {}, status, rejection;
	}
	result.mass = mass;
	result.inertia_tensor = tensor;
	return result, .Ok, .None;
}

Cooked_Cut_Layout :: struct
{
	maximum_vertices, maximum_faces, maximum_indices: int,
	metadata_bytes, scratch_bytes: int,
	allocation_counts: [memory.BUFFER_POOL_POWER_COUNT]int,
	output_span_bytes, working_span_bytes: u64,
}

// actual half counts own the same ten simultaneous pool takes as the cooker:
// four native buffers per half, provenance, and one reused native scratch span
// rounded live spans describe occupancy, not the additional retained pool blocks
cooked_cut_storage_layout :: proc (
	vertices, faces, indices: [2]int, cap_count: int,
) -> (Cooked_Cut_Layout, physics.Status)
{
	limit: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if cap_count < 0
	{
		return {}, .Invalid_Argument;
	}
	if cap_count > limit/size_of(Convex_Clip_Vertex)
	{
		return {}, .Capacity_Missing;
	}
	layout: Cooked_Cut_Layout;
	allocations: [10]int;
	metadata_bytes: u64;
	for half: int = 0; half < 2; half += 1
	{
		v, f, h: int = vertices[half], faces[half], indices[half];
		if v < 0 || f < 0 || h < 0
		{
			return {}, .Invalid_Argument;
		}
		if v > limit/size_of(Convex_Clip_Vertex) ||
			f > limit/size_of(Convex_Clip_Face) || h > limit/size_of(i32)
		{
			return {}, .Capacity_Missing;
		}
		layout.maximum_vertices = max(layout.maximum_vertices, v);
		layout.maximum_faces = max(layout.maximum_faces, f);
		layout.maximum_indices = max(layout.maximum_indices, h);
		metadata_bytes += u64((v*size_of(i32)+7)&~int(7))+u64(f)*size_of(Convex_Clip_Face);
		allocations[4*half] = ((v+wide.PRODUCTION_LANE_COUNT-1)/wide.PRODUCTION_LANE_COUNT)*size_of(wide.Vector3_Wide);
		allocations[4*half+1] = ((f+wide.PRODUCTION_LANE_COUNT-1)/wide.PRODUCTION_LANE_COUNT)*size_of(simulation.Hull_Bounding_Plane_Bundle);
		allocations[4*half+2], allocations[4*half+3] = f*size_of(i32), h*size_of(i32);
	}
	metadata_bytes += u64(cap_count)*size_of(Convex_Clip_Vertex);
	scratch_bytes: u64 = u64(layout.maximum_vertices)*(size_of([3]f64)+size_of(physics.Vector3))+
		(u64(layout.maximum_faces)+u64(layout.maximum_indices))*size_of(i32);
	if metadata_bytes > u64(limit-7) || scratch_bytes > u64(limit-7)
	{
		return {}, .Capacity_Missing;
	}
	layout.metadata_bytes, layout.scratch_bytes = int(metadata_bytes), int(scratch_bytes);
	allocations[8], allocations[9] = (layout.metadata_bytes+7)&~int(7), (layout.scratch_bytes+7)&~int(7);
	for bytes, index in allocations
	{
		if bytes > limit
		{
			return {}, .Capacity_Missing;
		}
		power: int;
		memory_status: memory.Memory_Status;
		power, memory_status = memory.containing_power_of_two(bytes);
		if memory_status != .Ok
		{
			return {}, cooking_status(memory_status);
		}
		layout.allocation_counts[power] += 1;
		span_bytes: u64 = u64(1)<<uint(power);
		layout.working_span_bytes += span_bytes;
		if index < 9
		{
			layout.output_span_bytes += span_bytes;
		}
	}
	return layout, .Ok;
}

// consume only a still-live successful convex_clip_halves_prepare product.
// producer-validated ranges/topology are trusted. this is not an arbitrary mesh
// ingestion API. new mass, recentering and native arithmetic are admitted here.
// input/backing may not alias the context's free storage. one context per worker.
// cold output/scratch allocation is explicit. prior assets and input never change.
// destination context requires All_Owned return bookkeeping before allocation.
// optional caller-owned diagnostics are reset before argument validation.
// the rejection reason identifies COM, volume and inverse-product failures.
// clip_status identifies face precision failures after geometry admission
cook_convex_cut :: proc (
	ctx: ^Cooking_Context, halves: ^Convex_Clip_Halves, source_mass: f32,
	reason: ^Cooked_Cut_Rejection_Reason = nil,
	allocation: ^memory.Memory_Status = nil,
	clip_status: ^Convex_Clip_Status = nil,
) -> (Cooked_Cut, physics.Status)
{
	if reason != nil
	{
		reason^ = .None;
	}
	if allocation != nil
	{
		allocation^ = .Ok;
	}
	if clip_status != nil
	{
		clip_status^ = .Ok;
	}
	if ctx == nil || ctx.state != .Ready || ctx.pool.allocation_scope != .All_Owned || halves == nil || halves.kind == .Unspecified
	{
		return {}, .Invalid_Argument;
	}
	if halves.kind != .Split
	{
		return {kind=.Not_Cut, source_kind=halves.kind}, .Ok;
	}
	if simulation.constraint_positive_finite(source_mass) == .Missing
	{
		return {}, .Invalid_Argument;
	}
	if ctx.live_assets > max(int) - 3
	{
		return {}, .Capacity_Missing;
	}
	polytopes: [2]Convex_Clip_Polytope = {halves.front, halves.back};
	for &polytope in polytopes
	{
		precision: Convex_Clip_Status = cooked_cut_cap_precision(&polytope);
		if precision != .Ok
		{
			if clip_status != nil
			{
				clip_status^ = precision;
			}
			return {}, .Invalid_Description;
		}
	}
	cap: Convex_Clip_Face = halves.front.faces[len(halves.front.faces)-1];
	layout: Cooked_Cut_Layout;
	layout_status: physics.Status;
	layout, layout_status = cooked_cut_storage_layout(
		{len(halves.front.vertices), len(halves.back.vertices)},
		{len(halves.front.faces), len(halves.back.faces)},
		{len(halves.front.indices), len(halves.back.indices)}, int(cap.count));
	if layout_status != .Ok
	{
		return {}, layout_status;
	}
	scratch: memory.Buffer(u64);
	memory_status: memory.Memory_Status;
	scratch, memory_status = memory.buffer_pool_take_at_least(&ctx.pool, u64, (layout.scratch_bytes + 7) >> 3);
	if memory_status != .Ok
	{
		memory.record_allocator_refusal(memory_status, allocation);
		return {}, cooking_status(memory_status);
	}
	defer memory.buffer_pool_return(&ctx.pool, &scratch);
	base: [^]byte = cast([^]byte)scratch.memory;
	// place the f64 column first to preserve its u64 backing alignment even
	// when the following f32 point count is odd. reuse it for both halves
	normalized: [^][3]f64 = cast([^][3]f64)base;
	point_offset: int = layout.maximum_vertices * size_of([3]f64);
	points: [^]physics.Vector3 = cast([^]physics.Vector3)(&base[point_offset]);
	starts: [^]i32 = cast([^]i32)(&base[point_offset + layout.maximum_vertices * size_of(physics.Vector3)]);
	indices: [^]i32 = &starts[layout.maximum_faces];
	result: Cooked_Cut;
	defer
	{
		if result.kind != .Complete
		{
			if result.back.cooked.hull.points.memory != nil
			{
				_ = simulation.convex_hull_dispose(&result.back.cooked.hull, &ctx.pool);
			}
			if result.front.cooked.hull.points.memory != nil
			{
				_ = simulation.convex_hull_dispose(&result.front.cooked.hull, &ctx.pool);
			}
			if result.storage.memory != nil
			{
				_ = memory.buffer_pool_return(&ctx.pool, &result.storage);
			}
		}
	}
	total_volume: f64 = halves.front.volume + halves.back.volume;
	for polytope, half in polytopes
	{
		mass: f32 = f32(f64(source_mass) * (polytope.volume / total_volume));
		if simulation.constraint_positive_finite(mass) == .Missing
		{
			return {}, .Invalid_Description;
		}
		piece: Cooked_Cut_Half;
		status: physics.Status;
		half_rejection: Cooked_Cut_Rejection_Reason;
		piece, status, half_rejection = cooked_cut_native_half(ctx, polytope, mass, points[:len(polytope.vertices)],
			starts[:len(polytope.faces)], indices[:len(polytope.indices)], normalized[:len(polytope.vertices)], allocation, clip_status);
		if status != .Ok
		{
			if reason != nil
			{
				reason^ = half_rejection;
			}
			return {}, status;
		}
		if half == 0
		{
			result.front = piece;
		}
		else
		{
			result.back = piece;
		}
	}
	result.storage, memory_status = memory.buffer_pool_take_at_least(&ctx.pool, u64, (layout.metadata_bytes + 7) >> 3);
	if memory_status != .Ok
	{
		memory.record_allocator_refusal(memory_status, allocation);
		return {}, cooking_status(memory_status);
	}
	base = cast([^]byte)result.storage.memory;
	offset: int = 0;
	for polytope, half in polytopes
	{
		result.provenance.vertex_ids[half] = (cast([^]i32)(&base[offset]))[:len(polytope.vertices)];
		for vertex, index in polytope.vertices
		{
			result.provenance.vertex_ids[half][index] = vertex.source_id;
		}
		offset += (len(polytope.vertices) * size_of(i32) + 7) & ~int(7);
		result.provenance.faces[half] = (cast([^]Convex_Clip_Face)(&base[offset]))[:len(polytope.faces)];
		intrinsics.mem_copy_non_overlapping(raw_data(result.provenance.faces[half]), raw_data(polytope.faces), len(polytope.faces) * size_of((polytope.faces)[0]));
		offset += len(polytope.faces) * size_of(Convex_Clip_Face);
	}
	result.provenance.cap = (cast([^]Convex_Clip_Vertex)(&base[offset]))[:int(cap.count)];
	for index: int = 0; index < int(cap.count); index += 1
	{
		result.provenance.cap[index] = halves.front.vertices[int(halves.front.indices[int(cap.start) + index])];
	}
	result.front.cooked.owner = ctx;
	result.front.cooked.state = .Ready;
	result.back.cooked.owner = ctx;
	result.back.cooked.state = .Ready;
	result.owner = ctx;
	result.source_kind = .Split;
	ctx.live_assets += 3;
	result.kind = .Complete;
	return result, .Ok;
}

// destruction does not affect imported World copies. a live half can be moved
// out by transferring its whole value and clearing the original cooked field.
// its own existing destruction obligation and context asset count move with it
cooked_cut_destroy :: proc (cut: ^Cooked_Cut) -> physics.Status
{
	if cut == nil || cut.kind != .Complete || cut.owner == nil || cut.owner.state != .Ready
	{
		return .Disposed;
	}
	halves: [2]^Cooked_Cut_Half = {&cut.front, &cut.back};
	for half in halves
	{
		if half.cooked.state == .Ready
		{
			status: physics.Status = cooked_hull_destroy(&half.cooked);
			if status != .Ok
			{
				return status;
			}
		}
	}
	status: physics.Status = cooking_status(memory.buffer_pool_return(&cut.owner.pool, &cut.storage));
	if status != .Ok
	{
		return status;
	}
	cut.owner.live_assets -= 1;
	cut^ = {};
	return .Ok;
}
