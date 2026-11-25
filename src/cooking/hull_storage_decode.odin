package cooking

import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:intrinsics"
import "core:encoding/endian"
import "core:mem"
import "core:math"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// explicit limits apply to one record, not the concatenated input or previously
// retained pool blocks. live_span_bytes covers the five rounded live spans:
// four native arrays plus topology/geometric-validation scratch. it excludes
// allocator metadata, pool minimum blocks, context/header storage and process RSS.
// work is a conservative validation-operation bound, not cycles or a time limit
Prepared_Hull_Decode_Limits :: struct
{
	points, faces, indices: int,
	record_bytes, live_span_bytes, work: u64,
}

Prepared_Hull_Decode_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Invalid_Context,
	Truncated,
	Bad_Magic,
	Unsupported_Version,
	Invalid_Record,
	Budget_Exceeded,
	Invalid_Geometry,
	Allocation_Failed,
}

Prepared_Hull_Decode_Admission :: struct
{
	layout: Prepared_Hull_Layout,
	points, faces, indices, point_bundles, plane_bundles: int,
	topology_words, integer_count, point_offset, scratch_words: int,
	center: physics.Vector3,
	requirements: Prepared_Hull_Decode_Requirements,
}

// fixed-width LE fields are read only after their complete range is present.
// counts and range ends are checked as unsigned values before signed narrowing.
// the starts pass is bounded before it starts. the squared-degree work is charged
// before any allocation or geometric traversal, using subtract-before-add checks
prepared_hull_decode_admit :: proc "contextless" (
	data: []byte, limits: Prepared_Hull_Decode_Limits,
) -> (Prepared_Hull_Decode_Admission, Prepared_Hull_Decode_Status)
{
	if limits.points < 4 || limits.faces < 4 || limits.indices < 12 ||
		limits.record_bytes < PREPARED_HULL_HEADER_BYTES || limits.live_span_bytes == 0 || limits.work == 0
	{
		return {}, .Invalid_Argument;
	}
	if len(data) < PREPARED_HULL_HEADER_BYTES
	{
		return {}, .Truncated;
	}
	if raw_data(data) == nil
	{
		return {}, .Invalid_Argument;
	}
	for value, index in PREPARED_HULL_MAGIC
	{
		if data[index] != value
		{
			return {}, .Bad_Magic;
		}
	}
	if endian.unchecked_get_u32le(data[8:]) != PREPARED_HULL_VERSION
	{
		return {}, .Unsupported_Version;
	}
	v: u64 = u64(endian.unchecked_get_u32le(data[20:]));
	f: u64 = u64(endian.unchecked_get_u32le(data[24:]));
	h: u64 = u64(endian.unchecked_get_u32le(data[28:]));
	layout: Prepared_Hull_Layout;
	layout_status: physics.Status;
	layout, layout_status = prepared_hull_layout(v, f, h);
	if layout_status != .Ok || (h & 1) != 0
	{
		return {}, .Invalid_Record;
	}
	if endian.unchecked_get_u64le(data[12:]) != u64(layout.byte_count)
	{
		return {}, .Invalid_Record;
	}
	if v > u64(limits.points) || f > u64(limits.faces) || h > u64(limits.indices) ||
		u64(layout.byte_count) > limits.record_bytes
	{
		return {}, .Budget_Exceeded;
	}
	if len(data) < layout.byte_count
	{
		return {}, .Truncated;
	}
	// all sums/products below fit u64 by the already established i32 count caps.
	// charge linear validation, all-face support checks and bounded edge sorting
	log_h: u64;
	for count: u64 = h; count > 0; count >>= 1
	{
		log_h += 1;
	}
	linear: u64 = 64 * (v + f + h) + 16 * h * log_h;
	if linear > limits.work
	{
		return {}, .Budget_Exceeded;
	}
	remaining: u64 = limits.work - linear;
	face_work: u64 = 2 * f * v;
	if face_work > remaining
	{
		return {}, .Budget_Exceeded;
	}
	remaining -= face_work;
	for face: int = 0; face < int(f); face += 1
	{
		start: u64 = u64(endian.unchecked_get_u32le(data[layout.face_starts + 4 * face:]));
		end: u64 = h;
		if face + 1 < int(f)
		{
			end = u64(endian.unchecked_get_u32le(data[layout.face_starts + 4 * (face + 1):]));
		}
		if (face == 0 && start != 0) || start > h || end > h || end < start || end - start < 3
		{
			return {}, .Invalid_Record;
		}
		degree: u64 = end - start;
		cost: u64 = 2 * degree * degree;
		if cost > remaining
		{
			return {}, .Budget_Exceeded;
		}
		remaining -= cost;
	}
	topology: Convex_Clip_Topology_Layout;
	topology_status: Convex_Clip_Status;
	topology, topology_status = convex_clip_topology_layout(int(h));
	if topology_status != .Ok
	{
		return {}, .Budget_Exceeded;
	}
	point_bundles: u64 = (v + 7) / 8;
	plane_bundles: u64 = (f + 7) / 8;
	integer_count: u64 = 2 * v + 2 * h + 2 * f;
	point_offset: u64 = (u64(topology.word_count) * 8 + integer_count * 4 + 7) & ~u64(7);
	scratch_bytes: u64 = point_offset + v * size_of([3]f64);
	requests: [5]u64 = {point_bundles * size_of(wide.Vector3_Wide),
		plane_bundles * size_of(simulation.Hull_Bounding_Plane_Bundle), f * 4, h * 4, scratch_bytes};
	span_limit: u64 = u64(1) << memory.MAXIMUM_SPAN_SIZE_POWER;
	work: u64 = limits.work - remaining;
	remaining = limits.live_span_bytes;
	retained: u64;
	for request, index in requests
	{
		if request > span_limit || request > u64(max(int))
		{
			return {}, .Budget_Exceeded;
		}
		span: u64 = 1;
		for span < request
		{
			span <<= 1;
		}
		if span > remaining
		{
			return {}, .Budget_Exceeded;
		}
		remaining -= span;
		if index < 4
		{
			retained += span;
		}
	}
	center: physics.Vector3 = {
		transmute(f32)endian.unchecked_get_u32le(data[32:]),
		transmute(f32)endian.unchecked_get_u32le(data[36:]),
		transmute(f32)endian.unchecked_get_u32le(data[40:]),
	};
	if simulation.constraint_vector3_finite(center) == .Missing
	{
		return {}, .Invalid_Geometry;
	}
	return {layout=layout, points=int(v), faces=int(f), indices=int(h),
		point_bundles=int(point_bundles), plane_bundles=int(plane_bundles),
		topology_words=topology.word_count, integer_count=int(integer_count),
		point_offset=int(point_offset), scratch_words=int(scratch_bytes / 8), center=center,
		requirements={record_bytes=u64(layout.byte_count), retained_span_bytes=retained,
			temporary_span_bytes=limits.live_span_bytes - remaining - retained, work=work}}, .Ok;
}

// exact bit transfer, including signed zeros and admitted subnormal coordinates.
// memcpy accepts unaligned file addresses. tail values match convex_hull_create:
// repeat point zero, zero plane normal and -F32_MAX plane offset. no file overread
prepared_hull_read_bundle :: #force_inline proc "contextless" (
	source: []byte, count: int, padding: u32,
) -> wide.F32x8
{
	words: [8]u32;
	when ODIN_ENDIAN == .Little
	{
		if count == 8
		{
			intrinsics.mem_copy_non_overlapping(raw_data(mem.slice_to_bytes(words[:])), raw_data(source[:32]), len(source[:32]) * size_of((source[:32])[0]));
			return transmute(wide.F32x8)words;
		}
	}
	for lane: int = 0; lane < 8; lane += 1
	{
		words[lane] = padding;
		if lane < count
		{
			words[lane] = endian.unchecked_get_u32le(source[4 * lane:]);
		}
	}
	return transmute(wide.F32x8)words;
}

// structural validation uses the existing sorted-edge topology owner, then
// verifies one vertex-link cycle, one connected face shell and Euler closure.
// neither topology alone nor positive volume alone certifies a convex solid
prepared_hull_decode_validate :: proc (
	hull: ^simulation.Convex_Hull, admission: Prepared_Hull_Decode_Admission, scratch: []u64,
) -> Prepared_Hull_Decode_Status
{
	topology: Convex_Clip_Topology;
	clip_status: Convex_Clip_Status;
	topology, clip_status = convex_clip_topology_prepare(hull, scratch[:admission.topology_words]);
	if clip_status != .Ok
	{
		return .Invalid_Geometry;
	}
	v, f, h: int = admission.points, admission.faces, admission.indices;
	integers: []i32 = ([^]i32)(&scratch[admission.topology_words])[:admission.integer_count];
	head: []i32 = integers[:v];
	degree: []i32 = integers[v:2 * v];
	next: []i32 = integers[2 * v:2 * v + h];
	slot_face: []i32 = integers[2 * v + h:2 * v + 2 * h];
	seen: []i32 = integers[2 * v + 2 * h:2 * v + 2 * h + f];
	queue: []i32 = integers[2 * v + 2 * h + f:];
	for index: int = 0; index < v; index += 1
	{
		head[index] = -1;
		degree[index] = 0;
	}
	for face: int = 0; face < f; face += 1
	{
		seen[face] = 0;
		start: int = int(hull.face_start_indices.memory[face]);
		end: int = h;
		if face + 1 < f
		{
			end = int(hull.face_start_indices.memory[face + 1]);
		}
		for slot: int = start; slot < end; slot += 1
		{
			vertex: int = int(hull.face_vertex_indices.memory[slot]);
			head[vertex] = i32(slot);
			degree[vertex] += 1;
			next[slot] = i32(slot + 1);
			if slot + 1 == end
			{
				next[slot] = i32(start);
			}
			slot_face[slot] = i32(face);
		}
	}
	used: int;
	for vertex: int = 0; vertex < v; vertex += 1
	{
		if head[vertex] < 0
		{
			continue;
		}
		used += 1;
		start, slot: i32 = head[vertex], head[vertex];
		count: i32 = 0;
		for
		{
			edge: Convex_Clip_Edge = topology.edges[int(topology.face_edges[int(slot)])];
			twin: i32 = edge.forward;
			if edge.forward == slot
			{
				twin = edge.reverse;
			}
			slot = next[int(twin)];
			count += 1;
			if slot == start || count == degree[vertex]
			{
				break;
			}
		}
		if slot != start || count != degree[vertex]
		{
			return .Invalid_Geometry;
		}
	}
	if i64(used) - i64(h / 2) + i64(f) != 2
	{
		return .Invalid_Geometry;
	}
	queue[0] = 0;
	seen[0] = 1;
	queue_count: int = 1;
	for cursor: int = 0; cursor < queue_count; cursor += 1
	{
		face: int = int(queue[cursor]);
		start: int = int(hull.face_start_indices.memory[face]);
		end: int = h;
		if face + 1 < f
		{
			end = int(hull.face_start_indices.memory[face + 1]);
		}
		for slot: int = start; slot < end; slot += 1
		{
			edge: Convex_Clip_Edge = topology.edges[int(topology.face_edges[slot])];
			twin: i32 = edge.forward;
			if int(edge.forward) == slot
			{
				twin = edge.reverse;
			}
			neighbor: int = int(slot_face[int(twin)]);
			if seen[neighbor] == 0
			{
				seen[neighbor] = 1;
				queue[queue_count] = i32(neighbor);
				queue_count += 1;
			}
		}
	}
	if queue_count != f
	{
		return .Invalid_Geometry;
	}
	points: [][3]f64 = ([^][3]f64)(&scratch[admission.point_offset / 8])[:v];
	lower: [3]f64 = {math.F64_MAX, math.F64_MAX, math.F64_MAX};
	upper: [3]f64 = {-math.F64_MAX, -math.F64_MAX, -math.F64_MAX};
	for index: int = 0; index < v; index += 1
	{
		p: physics.Vector3 = simulation.convex_hull_get_point(hull, index);
		points[index] = {f64(p.x), f64(p.y), f64(p.z)};
		for axis: int = 0; axis < 3; axis += 1
		{
			lower[axis] = min(lower[axis], points[index][axis]);
			upper[axis] = max(upper[axis], points[index][axis]);
		}
	}
	extent: [3]f64 = upper - lower;
	tolerance: f64 = 32 * math.F32_EPSILON;
	for axis: int = 0; axis < 3; axis += 1
	{
		if extent[axis] <= 0 || lower[axis] > tolerance * extent[axis] || upper[axis] < -tolerance * extent[axis]
		{
			return .Invalid_Geometry;
		}
	}
	scale: f64 = topology.scale;
	// the retained point-cloud producer groups nearly coplanar points using
	// 1e-4 * maximum distance from its input centroid (shape_hull_builder).
	// that centroid need not survive compaction. the retained AABB diagonal
	// bounds that radius without inventing a caller-selected epsilon or version.
	// apply this existing surface approximation only to geometric distances.
	// stored unit normals/anchor offsets and native mass retain stricter checks
	surface_tolerance: f64 = max(tolerance, 1e-4 * math.sqrt(convex_clip_dot64(extent, extent)) / scale);
	for &p in points
	{
		p /= scale;
	}
	volume6: f64;
	first: [3]f64;
	second: [3][3]f64;
	for face: int = 0; face < f; face += 1
	{
		start: int = int(hull.face_start_indices.memory[face]);
		end: int = h;
		if face + 1 < f
		{
			end = int(hull.face_start_indices.memory[face + 1]);
		}
		ring: []i32 = hull.face_vertex_indices.memory[start:end];
		a: [3]f64 = points[int(ring[0])];
		area: [3]f64;
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			b, c: [3]f64 = points[int(ring[index])], points[int(ring[index + 1])];
			area += convex_clip_cross64(b - a, c - a);
			weight: f64 = convex_clip_dot64(a, convex_clip_cross64(b, c));
			sum: [3]f64 = a + b + c;
			volume6 += weight;
			first += sum * weight;
			for row: int = 0; row < 3; row += 1
			{
				for column: int = 0; column <= row; column += 1
				{
					second[row][column] += (sum[row] * sum[column] + a[row] * a[column] +
						b[row] * b[column] + c[row] * c[column]) * (weight / 20);
				}
			}
		}
		length: f64 = math.sqrt(convex_clip_dot64(area, area));
		if !(length > 0 && length <= math.F64_MAX)
		{
			return .Invalid_Geometry;
		}
		geometric_normal: [3]f64 = area / length;
		normal: physics.Vector3;
		offset: f32;
		normal, offset = simulation.convex_hull_get_face_plane(hull, face);
		if simulation.constraint_vector3_finite(normal) == .Missing || simulation.constraint_finite(offset) == .Missing
		{
			return .Invalid_Geometry;
		}
		n: [3]f64 = {f64(normal.x), f64(normal.y), f64(normal.z)};
		d: f64 = f64(offset) / scale;
		if abs(convex_clip_dot64(n, n) - 1) > tolerance ||
			convex_clip_dot64(n, geometric_normal) < 1 - tolerance ||
			abs(convex_clip_dot64(n, a) - d) > tolerance
		{
			return .Invalid_Geometry;
		}
		for point in points
		{
			if convex_clip_dot64(n, point) - d > surface_tolerance ||
				convex_clip_dot64(geometric_normal, point - a) > surface_tolerance
			{
				return .Invalid_Geometry;
			}
		}
		for index: int = 0; index < len(ring); index += 1
		{
			p: [3]f64 = points[int(ring[index])];
			q: [3]f64 = points[int(hull.face_vertex_indices.memory[int(next[start + index])])];
			if abs(convex_clip_dot64(geometric_normal, p - a)) > surface_tolerance ||
				abs(convex_clip_dot64(n, p) - d) > surface_tolerance
			{
				return .Invalid_Geometry;
			}
			edge: [3]f64 = q - p;
			for other: int = 0; other < len(ring); other += 1
			{
				delta: [3]f64 = points[int(ring[other])] - p;
				if other != index && delta == ([3]f64{})
				{
					return .Invalid_Geometry;
				}
				bound: f64 = 64 * math.F64_EPSILON * math.sqrt(convex_clip_dot64(edge, edge) * convex_clip_dot64(delta, delta));
				if convex_clip_dot64(geometric_normal, convex_clip_cross64(edge, delta)) < -bound
				{
					return .Invalid_Geometry;
				}
			}
		}
	}
	if !(volume6 > 0 && volume6 * (scale * scale * scale / 6) <= math.F64_MAX)
	{
		return .Invalid_Geometry;
	}
	for axis: int = 0; axis < 3; axis += 1
	{
		if !(abs(first[axis] * scale / (4 * volume6)) <= 16 * math.F32_EPSILON * extent[axis])
		{
			// a Cooked_Hull is already COM-local. do not silently recenter a file
			return .Invalid_Geometry;
		}
	}
	factor: f64 = scale * scale / volume6;
	tensor: physics.Symmetric3x3 = {
		f32((second[1][1] + second[2][2]) * factor), f32(-second[1][0] * factor),
		f32((second[0][0] + second[2][2]) * factor), f32(-second[2][0] * factor),
		f32(-second[2][1] * factor), f32((second[0][0] + second[1][1]) * factor),
	};
	inertia: physics.Body_Inertia;
	status: physics.Status;
	inertia, status = simulation.convex_hull_inertia(hull, 1);
	if status != .Ok || physics.compound_mass_tensor_validate(tensor) != .Ok ||
		physics.compound_mass_tensor_validate(inertia.inverse_inertia_tensor) != .Ok ||
		physics.compound_mass_inverse_validate(tensor, inertia.inverse_inertia_tensor) != .Ok
	{
		return .Invalid_Geometry;
	}
	bounds: simulation.Shape_Bounds = simulation.convex_hull_bounds(hull, {0, 0, 0, 1});
	if simulation.constraint_vector3_finite(bounds.min) == .Missing ||
		simulation.constraint_vector3_finite(bounds.max) == .Missing ||
		simulation.constraint_finite(bounds.maximum_radius) == .Missing ||
		simulation.constraint_finite(bounds.maximum_angular_expansion) == .Missing
	{
		return .Invalid_Geometry;
	}
	return .Ok;
}

// decode exactly one prefix record. on success consumed is its full byte count.
// the suffix belongs to the caller and may contain another record. on any failure
// return an empty value and consumed=0, without a new live asset. allocation may
// grow retained pool capacity but every acquired span is returned on rejection.
// input bytes are immutable and independently owned through this call. release
// them after success. one thread owns ctx. it stays stable until hull destruction.
// no point-cloud cooking, center/plane regeneration, World access or file I/O.
// destination context requires All_Owned return bookkeeping before allocation
prepared_hull_decode :: proc (
	ctx: ^Cooking_Context, data: []byte, limits: Prepared_Hull_Decode_Limits,
) -> (Cooked_Hull, int, Prepared_Hull_Decode_Status)
{
	if ctx == nil || ctx.state != .Ready || ctx.pool.allocation_scope != .All_Owned
	{
		return {}, 0, .Invalid_Context;
	}
	if ctx.live_assets == max(int)
	{
		return {}, 0, .Budget_Exceeded;
	}
	admission: Prepared_Hull_Decode_Admission;
	status: Prepared_Hull_Decode_Status;
	admission, status = prepared_hull_decode_admit(data, limits);
	if status != .Ok
	{
		return {}, 0, status;
	}
	published: Cooked_Asset_State = .Empty;
	points: memory.Buffer(wide.Vector3_Wide);
	memory_status: memory.Memory_Status;
	points, memory_status = memory.buffer_pool_take(&ctx.pool, wide.Vector3_Wide, admission.point_bundles);
	if memory_status != .Ok
	{
		return {}, 0, .Allocation_Failed;
	}
	defer if published != .Ready
	{
		_ = memory.buffer_pool_return(&ctx.pool, &points);
	}
	planes: memory.Buffer(simulation.Hull_Bounding_Plane_Bundle);
	plane_status: memory.Memory_Status;
	planes, plane_status = memory.buffer_pool_take(&ctx.pool, simulation.Hull_Bounding_Plane_Bundle, admission.plane_bundles);
	if plane_status != .Ok
	{
		return {}, 0, .Allocation_Failed;
	}
	defer if published != .Ready
	{
		_ = memory.buffer_pool_return(&ctx.pool, &planes);
	}
	starts: memory.Buffer(i32);
	start_status: memory.Memory_Status;
	starts, start_status = memory.buffer_pool_take(&ctx.pool, i32, admission.faces);
	if start_status != .Ok
	{
		return {}, 0, .Allocation_Failed;
	}
	defer if published != .Ready
	{
		_ = memory.buffer_pool_return(&ctx.pool, &starts);
	}
	indices: memory.Buffer(i32);
	index_status: memory.Memory_Status;
	indices, index_status = memory.buffer_pool_take(&ctx.pool, i32, admission.indices);
	if index_status != .Ok
	{
		return {}, 0, .Allocation_Failed;
	}
	defer if published != .Ready
	{
		_ = memory.buffer_pool_return(&ctx.pool, &indices);
	}
	scratch: memory.Buffer(u64);
	scratch_status: memory.Memory_Status;
	scratch, scratch_status = memory.buffer_pool_take(&ctx.pool, u64, admission.scratch_words);
	if scratch_status != .Ok
	{
		return {}, 0, .Allocation_Failed;
	}
	defer _ = memory.buffer_pool_return(&ctx.pool, &scratch);
	v, f: int = admission.points, admission.faces;
	layout: Prepared_Hull_Layout = admission.layout;
	record: []byte = data[:layout.byte_count];
	for bundle: int = 0; bundle < admission.point_bundles; bundle += 1
	{
		start: int = bundle * 8;
		count: int = min(8, v - start);
		points.memory[bundle] = {
			x=prepared_hull_read_bundle(record[44 + 4 * start:], count, endian.unchecked_get_u32le(record[44:])),
			y=prepared_hull_read_bundle(record[44 + 4 * (v + start):], count, endian.unchecked_get_u32le(record[44 + 4 * v:])),
			z=prepared_hull_read_bundle(record[44 + 4 * (2 * v + start):], count, endian.unchecked_get_u32le(record[44 + 8 * v:])),
		};
	}
	for bundle: int = 0; bundle < admission.plane_bundles; bundle += 1
	{
		start: int = bundle * 8;
		count: int = min(8, f - start);
		planes.memory[bundle] = {
			normal={
				x=prepared_hull_read_bundle(record[layout.planes + 4 * start:], count, 0),
				y=prepared_hull_read_bundle(record[layout.planes + 4 * (f + start):], count, 0),
				z=prepared_hull_read_bundle(record[layout.planes + 4 * (2 * f + start):], count, 0),
			},
			offset=prepared_hull_read_bundle(record[layout.planes + 4 * (3 * f + start):], count, transmute(u32)(-f32(math.F32_MAX))),
		};
	}
	when ODIN_ENDIAN == .Little
	{
		intrinsics.mem_copy_non_overlapping(raw_data(mem.slice_to_bytes(starts.memory[:f])), raw_data(record[layout.face_starts:layout.face_indices]), len(record[layout.face_starts:layout.face_indices]) * size_of((record[layout.face_starts:layout.face_indices])[0]));
		intrinsics.mem_copy_non_overlapping(raw_data(mem.slice_to_bytes(indices.memory[:admission.indices])), raw_data(record[layout.face_indices:]), len(record[layout.face_indices:]) * size_of((record[layout.face_indices:])[0]));
	}
	else
	{
		for index: int = 0; index < f; index += 1
		{
			starts.memory[index] = transmute(i32)endian.unchecked_get_u32le(record[layout.face_starts + 4 * index:]);
		}
		for index: int = 0; index < admission.indices; index += 1
		{
			indices.memory[index] = transmute(i32)endian.unchecked_get_u32le(record[layout.face_indices + 4 * index:]);
		}
	}
	cooked: Cooked_Hull = {
		hull={points=points, bounding_planes=planes, face_start_indices=starts,
			face_vertex_indices=indices, point_count=i32(v)}, center=admission.center,
	};
	status = prepared_hull_decode_validate(&cooked.hull, admission, scratch.memory[:admission.scratch_words]);
	if status != .Ok
	{
		return {}, 0, status;
	}
	cooked.owner = ctx;
	cooked.state = .Ready;
	ctx.live_assets += 1;
	published = .Ready;
	return cooked, layout.byte_count, .Ok;
}

// allocation-free reservation query for an aggregate loader. uses the same
// framing, count, face-degree and resource admission as prepared_hull_decode.
// it does not validate geometry or confer permission to skip native decoding.
// counts are rounded live pool spans, not retained pool capacity or RSS
Prepared_Hull_Decode_Requirements :: struct
{
	record_bytes, retained_span_bytes, temporary_span_bytes, work: u64,
}

prepared_hull_decode_requirements :: proc "contextless" (
	data: []byte, limits: Prepared_Hull_Decode_Limits,
) -> (Prepared_Hull_Decode_Requirements, Prepared_Hull_Decode_Status)
{
	admission: Prepared_Hull_Decode_Admission;
	status: Prepared_Hull_Decode_Status;
	admission, status = prepared_hull_decode_admit(data, limits);
	return admission.requirements, status;
}
