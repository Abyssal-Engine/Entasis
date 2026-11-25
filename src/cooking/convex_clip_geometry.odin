package cooking

import memory "entasis:memory"

import "core:math"
import "core:simd"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// closed output topology belongs to the caller, not an owning Cooked_Hull. source
// IDs below use [0, source.point_count) for unchanged points and the following
// range for classified edge intersections. both halves copy exactly the same boundary bits
Convex_Clip_Vertex :: struct
{
	position: physics.Vector3,
	source_id: i32,
}

// source faces keep their immediate parent index. source_face == -1 identifies
// the unique cap and its caller-provided plane ID. source faces have plane ID 0
Convex_Clip_Face :: struct
{
	start, count, source_face: i32,
	cut_plane_id: u64,
}

Convex_Clip_Polytope :: struct
{
	vertices: []Convex_Clip_Vertex,
	faces: []Convex_Clip_Face,
	indices: []i32,
	volume: f64,
}

Convex_Clip_Halves :: struct
{
	kind: Convex_Cut_Kind,
	front, back: Convex_Clip_Polytope,
	source_volume, volume_error_bound: f64,
}

Convex_Clip_Halves_Layout :: struct
{
	faces, indices, remap, cap_next, word_count: int,
}

// the two output sets and their two direct-index maps share one caller block.
// all arrays are capacity slices, never dynamically grown. vertex_capacity must
// cover the source count plus crossing count, including unused support points.
// each output needs at most F+1 faces and 2*H+V+X indices. smaller actual reserves
// are allowed and checked as emitted. no alias with source, classification or other readers
Convex_Clip_Halves_Workspace :: struct
{
	vertices: [2][]Convex_Clip_Vertex,
	faces: [2][]Convex_Clip_Face,
	indices, remap, cap_next: [2][]i32,
}

convex_clip_halves_layout :: proc "contextless" (
	vertex_capacity, face_capacity, index_capacity: int,
) -> (Convex_Clip_Halves_Layout, Convex_Clip_Status)
{
	if vertex_capacity < 0 || face_capacity < 0 || index_capacity < 0
	{
		return {}, .Invalid_Argument;
	}
	maximum_bytes: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	vertex_bytes: int = 2 * (size_of(Convex_Clip_Vertex) + 2 * size_of(i32));
	face_bytes: int = 2 * size_of(Convex_Clip_Face);
	index_bytes: int = 2 * size_of(i32);
	if vertex_capacity > maximum_bytes / vertex_bytes || face_capacity > maximum_bytes / face_bytes ||
		index_capacity > maximum_bytes / index_bytes
	{
		return {}, .Capacity_Missing;
	}
	layout: Convex_Clip_Halves_Layout;
	layout.faces = vertex_capacity * 2 * size_of(Convex_Clip_Vertex);
	layout.indices = layout.faces + face_capacity * face_bytes;
	layout.remap = layout.indices + index_capacity * index_bytes;
	layout.cap_next = layout.remap + vertex_capacity * 2 * size_of(i32);
	byte_count: int = layout.cap_next + vertex_capacity * 2 * size_of(i32);
	if byte_count > maximum_bytes
	{
		return {}, .Capacity_Missing;
	}
	layout.word_count = (byte_count + 7) >> 3;
	return layout, .Ok;
}

convex_clip_halves_bind :: proc "contextless" (
	backing: []u64, vertex_capacity, face_capacity, index_capacity: int,
) -> (Convex_Clip_Halves_Workspace, Convex_Clip_Status)
{
	layout: Convex_Clip_Halves_Layout;
	status: Convex_Clip_Status;
	layout, status = convex_clip_halves_layout(vertex_capacity, face_capacity, index_capacity);
	if status != .Ok
	{
		return {}, status;
	}
	if len(backing) < layout.word_count
	{
		return {}, .Capacity_Missing;
	}
	if layout.word_count == 0
	{
		return {}, .Ok;
	}
	bytes: [^]u8 = ([^]u8)(raw_data(backing));
	workspace: Convex_Clip_Halves_Workspace;
	for half: int = 0; half < 2; half += 1
	{
		workspace.vertices[half] = ([^]Convex_Clip_Vertex)(&bytes[half * vertex_capacity * size_of(Convex_Clip_Vertex)])[:vertex_capacity];
		workspace.faces[half] = ([^]Convex_Clip_Face)(&bytes[layout.faces + half * face_capacity * size_of(Convex_Clip_Face)])[:face_capacity];
		workspace.indices[half] = ([^]i32)(&bytes[layout.indices + half * index_capacity * size_of(i32)])[:index_capacity];
		workspace.remap[half] = ([^]i32)(&bytes[layout.remap + half * vertex_capacity * size_of(i32)])[:vertex_capacity];
		workspace.cap_next[half] = ([^]i32)(&bytes[layout.cap_next + half * vertex_capacity * size_of(i32)])[:vertex_capacity];
	}
	return workspace, .Ok;
}

// geometry predicates use normalized source-local f64 values. storage and every
// boundary copy remain f32. no fast-math, projection or approximate reciprocal
convex_clip_cross64 :: proc "contextless" (a, b: [3]f64) -> [3]f64
{
	return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

convex_clip_dot64 :: proc "contextless" (a, b: [3]f64) -> f64
{
	return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2];
}

convex_clip_relative64 :: proc "contextless" (point, origin: physics.Vector3, scale: f64) -> [3]f64
{
	return {(f64(point.x) - f64(origin.x)) / scale, (f64(point.y) - f64(origin.y)) / scale, (f64(point.z) - f64(origin.z)) / scale};
}

// this is output admission: tolerant On_Plane points and rounded intersections
// can produce a nonplanar, inverted or nonconvex polygon even from a valid input.
// every stored support point is retained and included in the enclosure check.
// O(F*V + sum(face_degree^2) + H) admission, separate from linear emission.
// this validates the emitted representation. it does not build a second hull.
// admission batches four independent f64 points without changing each point's
// subtraction/division/cross/dot expression. source xyz loads are within the
// producer-admitted spans, never padded. tails stay scalar. no extra workspace
// or alias/alignment promise is required, and volume reduction stays scalar
convex_clip_polytope_measure :: proc "contextless" (
	polytope: ^Convex_Clip_Polytope, cut: ^Convex_Clip_Result, side: Convex_Plane_Side,
) -> (f64, Convex_Clip_Status)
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
		face: Convex_Clip_Face = polytope.faces[face_index];
		ring: []i32 = polytope.indices[int(face.start):int(face.start) + int(face.count)];
		anchor: physics.Vector3 = polytope.vertices[int(ring[0])].position;
		area: [3]f64;
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			b: [3]f64 = convex_clip_relative64(polytope.vertices[int(ring[index])].position, anchor, scale);
			c: [3]f64 = convex_clip_relative64(polytope.vertices[int(ring[index + 1])].position, anchor, scale);
			area += convex_clip_cross64(b, c);
		}
		length: f64 = math.sqrt(convex_clip_dot64(area, area));
		if !(length > 0)
		{
			return 0, .Numerical_Failure;
		}
		normal: [3]f64 = area / length;
		if face.source_face == -1 && convex_clip_dot64(normal, cut.normal) * f64(side) >= 0
		{
			return 0, .Numerical_Failure;
		}
		// four independent vertices share the face plane and scale. read only
		// admitted xyz fields. the remaining zero to three vertices stay scalar
		point_index: int = 0;
		for ; point_index + 4 <= len(polytope.vertices); point_index += 4
		{
			p0: physics.Vector3 = polytope.vertices[point_index].position;
			p1: physics.Vector3 = polytope.vertices[point_index + 1].position;
			p2: physics.Vector3 = polytope.vertices[point_index + 2].position;
			p3: physics.Vector3 = polytope.vertices[point_index + 3].position;
			x: simd.f64x4 = {f64(p0.x), f64(p1.x), f64(p2.x), f64(p3.x)};
			y: simd.f64x4 = {f64(p0.y), f64(p1.y), f64(p2.y), f64(p3.y)};
			z: simd.f64x4 = {f64(p0.z), f64(p1.z), f64(p2.z), f64(p3.z)};
			x = (x - simd.f64x4(f64(anchor.x))) / simd.f64x4(scale);
			y = (y - simd.f64x4(f64(anchor.y))) / simd.f64x4(scale);
			z = (z - simd.f64x4(f64(anchor.z))) / simd.f64x4(scale);
			distance: simd.f64x4 = (simd.f64x4(normal[0]) * x + simd.f64x4(normal[1]) * y) + simd.f64x4(normal[2]) * z;
			if simd.reduce_or(transmute(simd.i64x4)simd.lanes_gt(distance, simd.f64x4(tolerance))) != 0
			{
				return 0, .Numerical_Failure;
			}
		}
		for ; point_index < len(polytope.vertices); point_index += 1
		{
			value: [3]f64 = convex_clip_relative64(polytope.vertices[point_index].position, anchor, scale);
			if convex_clip_dot64(normal, value) > tolerance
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
			value: [3]f64 = convex_clip_relative64(a, anchor, scale);
			if abs(convex_clip_dot64(normal, value)) > tolerance
			{
				return 0, .Numerical_Failure;
			}
			// every polygon vertex must lie on the inside of every directed edge.
			// the global enclosure check alone does not reject a crossed face ring
			edge: [3]f64 = convex_clip_relative64(b, a, scale);
			// the two edge endpoints have identically zero turn. visit only
			// the other vertices, wrapping once without a per-vertex ID search
			other: int = next;
			// batch only non-endpoints. wrapped IDs remain in ring order.
			// negative lanes alone evaluate the original exact norm bound
			visited: int = 2;
			for ; visited + 4 <= len(ring); visited += 4
			{
				ids: [4]int;
				for lane: int = 0; lane < 4; lane += 1
				{
					other += 1;
					if other == len(ring)
					{
						other = 0;
					}
					ids[lane] = int(ring[other]);
				}
				p0: physics.Vector3 = polytope.vertices[ids[0]].position;
				p1: physics.Vector3 = polytope.vertices[ids[1]].position;
				p2: physics.Vector3 = polytope.vertices[ids[2]].position;
				p3: physics.Vector3 = polytope.vertices[ids[3]].position;
				x: simd.f64x4 = {f64(p0.x), f64(p1.x), f64(p2.x), f64(p3.x)};
				y: simd.f64x4 = {f64(p0.y), f64(p1.y), f64(p2.y), f64(p3.y)};
				z: simd.f64x4 = {f64(p0.z), f64(p1.z), f64(p2.z), f64(p3.z)};
				x = (x - simd.f64x4(f64(a.x))) / simd.f64x4(scale);
				y = (y - simd.f64x4(f64(a.y))) / simd.f64x4(scale);
				z = (z - simd.f64x4(f64(a.z))) / simd.f64x4(scale);
				tx: simd.f64x4 = simd.f64x4(edge[1]) * z - simd.f64x4(edge[2]) * y;
				ty: simd.f64x4 = simd.f64x4(edge[2]) * x - simd.f64x4(edge[0]) * z;
				tz: simd.f64x4 = simd.f64x4(edge[0]) * y - simd.f64x4(edge[1]) * x;
				orientation: simd.f64x4 = (simd.f64x4(normal[0]) * tx + simd.f64x4(normal[1]) * ty) + simd.f64x4(normal[2]) * tz;
				if simd.reduce_or(transmute(simd.i64x4)simd.lanes_lt(orientation, simd.f64x4(0))) != 0
				{
					for lane: int = 0; lane < 4; lane += 1
					{
						value: f64 = simd.extract(orientation, lane);
						if value < 0
						{
							delta: [3]f64 = {simd.extract(x, lane), simd.extract(y, lane), simd.extract(z, lane)};
							if value < -64 * math.F64_EPSILON * math.sqrt(convex_clip_dot64(edge, edge) * convex_clip_dot64(delta, delta))
							{
								return 0, .Numerical_Failure;
							}
						}
					}
				}
			}
			for ; visited < len(ring); visited += 1
			{
				other += 1;
				if other == len(ring)
				{
					other = 0;
				}
				delta: [3]f64 = convex_clip_relative64(polytope.vertices[int(ring[other])].position, a, scale);
				turn: [3]f64 = convex_clip_cross64(edge, delta);
				// the rejection bound is nonpositive. nonnegative turns already
				// satisfy it exactly, without evaluating the norm and square root
				orientation: f64 = convex_clip_dot64(normal, turn);
				if orientation < 0 && orientation < -64 * math.F64_EPSILON * math.sqrt(convex_clip_dot64(edge, edge) * convex_clip_dot64(delta, delta))
				{
					return 0, .Numerical_Failure;
				}
			}
		}
		a: [3]f64 = convex_clip_relative64(anchor, origin, scale);
		for index: int = 1; index + 1 < len(ring); index += 1
		{
			b: [3]f64 = convex_clip_relative64(polytope.vertices[int(ring[index])].position, origin, scale);
			c: [3]f64 = convex_clip_relative64(polytope.vertices[int(ring[index + 1])].position, origin, scale);
			volume += convex_clip_dot64(a, convex_clip_cross64(b, c)) / 6;
		}
	}
	if !(volume > 0)
	{
		return 0, .Numerical_Failure;
	}
	return volume, .Ok;
}

// clip one half using convex_clip_prepare IDs, then reverse its unpaired cut edges to
// obtain the cap. one outgoing link per boundary vertex and a single complete
// cycle are required. branches, open loops or disconnected loops reject the pair
convex_clip_half_emit :: proc "contextless" (
	cut: ^Convex_Clip_Result, workspace: ^Convex_Clip_Halves_Workspace,
	half: int, plane_id: u64,
) -> (Convex_Clip_Polytope, Convex_Clip_Status)
{
	source: ^simulation.Convex_Hull = cut.topology.source;
	source_count: int = int(source.point_count);
	canonical_count: int = source_count + len(cut.intersections);
	excluded: Convex_Plane_Side = .Back;
	if half == 1
	{
		excluded = .Front;
	}
	vertices: []Convex_Clip_Vertex = workspace.vertices[half];
	faces: []Convex_Clip_Face = workspace.faces[half];
	indices: []i32 = workspace.indices[half];
	remap: []i32 = workspace.remap[half];
	cap_next: []i32 = workspace.cap_next[half];
	vertex_count: int = 0;
	for index: int = 0; index < canonical_count; index += 1
	{
		remap[index] = -1;
		cap_next[index] = -1;
		point: physics.Vector3;
		if index < source_count
		{
			if cut.sides[index] == excluded
			{
				continue;
			}
			point = simulation.convex_hull_get_point(source, index);
		}
		else
		{
			point = cut.intersections[index - source_count].position;
		}
		vertices[vertex_count] = {position=point, source_id=i32(index)};
		remap[index] = i32(vertex_count);
		vertex_count += 1;
	}
	index_count, face_count, cap_count: int;
	cap_start: i32 = -1;
	for source_face: int = 0; source_face < int(source.face_start_indices.length); source_face += 1
	{
		start: int = int(source.face_start_indices.memory[source_face]);
		end: int = int(source.face_vertex_indices.length);
		if source_face + 1 < int(source.face_start_indices.length)
		{
			end = int(source.face_start_indices.memory[source_face + 1]);
		}
		face_start: int = index_count;
		strict_count: int = 0;
		for slot: int = start; slot < end; slot += 1
		{
			id: i32 = source.face_vertex_indices.memory[slot];
			if cut.sides[int(id)] != excluded
			{
				if index_count >= len(indices)
				{
					return {}, .Capacity_Missing;
				}
				indices[index_count] = remap[int(id)];
				index_count += 1;
				if cut.sides[int(id)] != .On_Plane
				{
					strict_count += 1;
				}
			}
			edge: i32 = cut.topology.face_edges[slot];
			intersection: i32 = cut.edge_intersections[int(edge)];
			if intersection >= 0
			{
				if index_count >= len(indices)
				{
					return {}, .Capacity_Missing;
				}
				indices[index_count] = remap[source_count + int(intersection)];
				index_count += 1;
			}
		}
		count: int = index_count - face_start;
		if strict_count == 0
		{
			if count > 2
			{
				return {}, .Ambiguous_Cut;
			}
			index_count = face_start;
			continue;
		}
		if count < 3
		{
			return {}, .Numerical_Failure;
		}
		if face_count >= len(faces)
		{
			return {}, .Capacity_Missing;
		}
		faces[face_count] = {start=i32(face_start), count=i32(count), source_face=i32(source_face)};
		face_count += 1;
		for index: int = face_start; index < index_count; index += 1
		{
			next: int = index + 1;
			if next == index_count
			{
				next = face_start;
			}
			a: i32 = indices[index];
			b: i32 = indices[next];
			a_id: int = int(vertices[int(a)].source_id);
			b_id: int = int(vertices[int(b)].source_id);
			if (a_id >= source_count || cut.sides[a_id] == .On_Plane) &&
				(b_id >= source_count || cut.sides[b_id] == .On_Plane)
			{
				if cap_next[int(b)] != -1 || a == b
				{
					return {}, .Ambiguous_Cut;
				}
				cap_next[int(b)] = a;
				cap_count += 1;
				if cap_start < 0 || b < cap_start
				{
					cap_start = b;
				}
			}
		}
	}
	if cap_count < 3
	{
		return {}, .Ambiguous_Cut;
	}
	if face_count >= len(faces) || cap_count > len(indices) - index_count
	{
		return {}, .Capacity_Missing;
	}
	faces[face_count] = {start=i32(index_count), count=i32(cap_count), source_face=-1, cut_plane_id=plane_id};
	face_count += 1;
	current: i32 = cap_start;
	for index: int = 0; index < cap_count; index += 1
	{
		if current < 0 || (index > 0 && current == cap_start)
		{
			return {}, .Ambiguous_Cut;
		}
		indices[index_count] = current;
		index_count += 1;
		current = cap_next[int(current)];
	}
	if current != cap_start
	{
		return {}, .Ambiguous_Cut;
	}
	return {vertices=vertices[:vertex_count], faces=faces[:face_count], indices=indices[:index_count]}, .Ok;
}

// consumes only a successful, still-live convex_clip_prepare result. source convexity, incidence
// validity and input lifetimes come from that producer contract. every attempt
// invalidates old output views. failure publishes neither half and may overwrite
// scratch. non-Split classifications return their kind with empty output views.
// support-only vertices are not silently compacted away. no source mutation,
// material deletion, arbitrary hole fill, native allocation or World operation
convex_clip_halves_prepare :: proc "contextless" (
	cut: ^Convex_Clip_Result, plane_id: u64, workspace: ^Convex_Clip_Halves_Workspace,
) -> (Convex_Clip_Halves, Convex_Clip_Status)
{
	if cut == nil || cut.kind == .Unspecified || workspace == nil
	{
		return {}, .Invalid_Argument;
	}
	if cut.kind != .Split
	{
		return {kind=cut.kind}, .Ok;
	}
	source: ^simulation.Convex_Hull = cut.topology.source;
	canonical_count: int = int(source.point_count) + len(cut.intersections);
	if canonical_count > int(max(i32))
	{
		return {}, .Capacity_Missing;
	}
	for half: int = 0; half < 2; half += 1
	{
		if canonical_count > len(workspace.vertices[half]) || canonical_count > len(workspace.remap[half]) ||
			canonical_count > len(workspace.cap_next[half])
		{
			return {}, .Capacity_Missing;
		}
	}
	result: Convex_Clip_Halves;
	status: Convex_Clip_Status;
	result.front, status = convex_clip_half_emit(cut, workspace, 0, plane_id);
	if status != .Ok
	{
		return {}, status;
	}
	result.back, status = convex_clip_half_emit(cut, workspace, 1, plane_id);
	if status != .Ok
	{
		return {}, status;
	}
	front_cap: Convex_Clip_Face = result.front.faces[len(result.front.faces) - 1];
	back_cap: Convex_Clip_Face = result.back.faces[len(result.back.faces) - 1];
	if front_cap.count != back_cap.count
	{
		return {}, .Ambiguous_Cut;
	}
	for index: int = 0; index < int(front_cap.count); index += 1
	{
		a: i32 = result.front.indices[int(front_cap.start) + index];
		b: i32 = workspace.cap_next[0][int(a)];
		a_back: i32 = workspace.remap[1][int(result.front.vertices[int(a)].source_id)];
		b_back: i32 = workspace.remap[1][int(result.front.vertices[int(b)].source_id)];
		if a_back < 0 || b_back < 0 || workspace.cap_next[1][int(b_back)] != a_back
		{
			return {}, .Ambiguous_Cut;
		}
	}
	front_volume, back_volume: f64;
	front_volume, status = convex_clip_polytope_measure(&result.front, cut, .Front);
	if status != .Ok
	{
		return {}, status;
	}
	back_volume, status = convex_clip_polytope_measure(&result.back, cut, .Back);
	if status != .Ok
	{
		return {}, status;
	}
	// source volume and surface area in the same normalized frame, with a fixed
	// source vertex as reference. closed output caps must cancel within a bound
	// of 4*tolerance*source_area plus a scale-dependent f64 summation allowance
	scale: f64 = cut.topology.scale;
	origin: physics.Vector3 = simulation.convex_hull_get_point(source, 0);
	source_volume, source_area: f64;
	for face: int = 0; face < int(source.face_start_indices.length); face += 1
	{
		start: int = int(source.face_start_indices.memory[face]);
		end: int = int(source.face_vertex_indices.length);
		if face + 1 < int(source.face_start_indices.length)
		{
			end = int(source.face_start_indices.memory[face + 1]);
		}
		a: [3]f64 = convex_clip_relative64(simulation.convex_hull_get_point(source, int(source.face_vertex_indices.memory[start])), origin, scale);
		area: [3]f64;
		for index: int = start + 1; index + 1 < end; index += 1
		{
			b: [3]f64 = convex_clip_relative64(simulation.convex_hull_get_point(source, int(source.face_vertex_indices.memory[index])), origin, scale);
			c: [3]f64 = convex_clip_relative64(simulation.convex_hull_get_point(source, int(source.face_vertex_indices.memory[index + 1])), origin, scale);
			source_volume += convex_clip_dot64(a, convex_clip_cross64(b, c)) / 6;
			area += convex_clip_cross64(b - a, c - a);
		}
		source_area += 0.5 * math.sqrt(convex_clip_dot64(area, area));
	}
	error_bound: f64 = 4 * (cut.tolerance / scale) * source_area +
		256 * math.F64_EPSILON * f64(source.face_vertex_indices.length);
	if !(source_volume > 0) || abs((front_volume + back_volume) - source_volume) > error_bound
	{
		return {}, .Numerical_Failure;
	}
	scale_cubed: f64 = scale * scale * scale;
	result.front.volume = front_volume * scale_cubed;
	result.back.volume = back_volume * scale_cubed;
	result.source_volume = source_volume * scale_cubed;
	result.volume_error_bound = error_bound * scale_cubed;
	result.kind = .Split;
	return result, .Ok;
}
