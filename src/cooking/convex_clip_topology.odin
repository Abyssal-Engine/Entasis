package cooking

import memory "entasis:memory"
import wide "entasis:internal/wide"

import "core:math"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// canonical endpoint IDs and the two opposite directed face-incidence slots.
// a slot is an index into source.face_vertex_indices, for its outgoing edge
Convex_Clip_Edge :: struct
{
	a, b: i32,
	forward, reverse: i32,
}

// immutable view borrowing source and caller backing. source must already be a
// convex polytope. setup checks storage, finite points and edge closure, not a
// second convex-hull reconstruction. do not move, mutate or destroy source or
// backing while this view or a cut result is live. copies are borrowed views.
// keep the topology value itself at a stable address while a result borrows it
Convex_Clip_Topology :: struct
{
	source: ^simulation.Convex_Hull,
	edges: []Convex_Clip_Edge,
	face_edges: []i32,
	origin: [3]f64,
	scale: f64,
}

Convex_Clip_Topology_Layout :: struct
{
	face_edges, word_count: int,
}

// setup storage holds one 16-byte record per directed incidence while sorting.
// its first half is compacted in place into canonical edges. the other half is
// unused afterward. no heap, hash table, recursion owned here, or 16-bit IDs
convex_clip_topology_layout :: proc "contextless" (
	face_vertex_count: int,
) -> (Convex_Clip_Topology_Layout, Convex_Clip_Status)
{
	if face_vertex_count < 12 || (face_vertex_count & 1) != 0
	{
		return {}, .Invalid_Argument;
	}
	maximum_bytes: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if face_vertex_count > int(max(i32)) ||
		face_vertex_count > (maximum_bytes - 7) / (size_of(Convex_Clip_Edge) + size_of(i32))
	{
		return {}, .Capacity_Missing;
	}
	offset: int = face_vertex_count * size_of(Convex_Clip_Edge);
	return {face_edges=offset, word_count=(offset + face_vertex_count * size_of(i32) + 7) >> 3}, .Ok;
}

// sort complete incidence records in place by canonical endpoint IDs. the
// producer has admitted nonnegative i32 IDs. heap construction and extraction
// share one sift loop: O(H log H) worst-case work, O(1) auxiliary storage, no
// comparator callback, recursion or allocation. equal-key incidence order is
// irrelevant because topology publication combines both directed slots
convex_clip_edges_sort :: proc "contextless" (records: []Convex_Clip_Edge)
{
	root: int = len(records) / 2;
	end: int = len(records);
	for end > 1
	{
		edge: Convex_Clip_Edge;
		if root > 0
		{
			root -= 1;
			edge = records[root];
		}
		else
		{
			end -= 1;
			edge = records[end];
			records[end] = records[0];
		}
		key: u64 = (u64(u32(edge.a)) << 32) | u64(u32(edge.b));
		cursor: int = root;
		for child: int = 2 * cursor + 1; child < end; child = 2 * cursor + 1
		{
			child_key: u64 = (u64(u32(records[child].a)) << 32) | u64(u32(records[child].b));
			if child + 1 < end
			{
				right_key: u64 = (u64(u32(records[child + 1].a)) << 32) | u64(u32(records[child + 1].b));
				if child_key < right_key
				{
					child += 1;
					child_key = right_key;
				}
			}
			if key >= child_key
			{
				break;
			}
			records[cursor] = records[child];
			cursor = child;
		}
		records[cursor] = edge;
	}
}

// cold per-hull preparation, O(V + H log H), H directed incidences. backing is
// scratch until success and must not alias source or another live output. a
@(private)
convex_clip_hull_frame :: proc "contextless" (source: ^simulation.Convex_Hull) -> ([3]f64, f64, Convex_Clip_Status)
{
	vertex_count: int = int(source.point_count);
	lower: [3]f64 = {math.F64_MAX, math.F64_MAX, math.F64_MAX};
	upper: [3]f64 = {-math.F64_MAX, -math.F64_MAX, -math.F64_MAX};
	for index: int = 0; index < vertex_count; index += 1
	{
		point: physics.Vector3 = simulation.convex_hull_get_point(source, index);
		if !(abs(point.x) <= math.F32_MAX) || !(abs(point.y) <= math.F32_MAX) || !(abs(point.z) <= math.F32_MAX)
		{
			return {}, 0, .Invalid_Hull;
		}
		value: [3]f64 = {f64(point.x), f64(point.y), f64(point.z)};
		for axis: int = 0; axis < 3; axis += 1
		{
			lower[axis] = min(lower[axis], value[axis]);
			upper[axis] = max(upper[axis], value[axis]);
		}
	}
	scale: f64 = max(upper[0] - lower[0], upper[1] - lower[1], upper[2] - lower[2]);
	if scale == 0
	{
		return {}, 0, .Invalid_Hull;
	}
	return (lower + upper) * 0.5, scale, .Ok;
}

// failed attempt publishes no topology. it may overwrite its own scratch
convex_clip_topology_prepare :: proc (
	source: ^simulation.Convex_Hull, backing: []u64,
) -> (Convex_Clip_Topology, Convex_Clip_Status)
{
	if simulation.convex_hull_validate(source) != .Ok
	{
		return {}, .Invalid_Hull;
	}
	vertex_count: int = int(source.point_count);
	face_count: int = int(source.face_start_indices.length);
	incidence_count: int = int(source.face_vertex_indices.length);
	if source.points.length < i32((vertex_count + wide.PRODUCTION_LANE_COUNT - 1) / wide.PRODUCTION_LANE_COUNT) ||
		source.face_start_indices.memory[0] != 0
	{
		return {}, .Invalid_Hull;
	}
	layout: Convex_Clip_Topology_Layout;
	status: Convex_Clip_Status;
	layout, status = convex_clip_topology_layout(incidence_count);
	if status != .Ok
	{
		return {}, status;
	}
	if len(backing) < layout.word_count
	{
		return {}, .Capacity_Missing;
	}
	bytes: [^]u8 = ([^]u8)(raw_data(backing));
	records: []Convex_Clip_Edge = ([^]Convex_Clip_Edge)(bytes)[:incidence_count];
	face_edges: []i32 = ([^]i32)(&bytes[layout.face_edges])[:incidence_count];
	origin: [3]f64;
	scale: f64;
	origin, scale, status = convex_clip_hull_frame(source);
	if status != .Ok
	{
		return {}, status;
	}
	for face: int = 0; face < face_count; face += 1
	{
		start: int = int(source.face_start_indices.memory[face]);
		end: int = incidence_count;
		if face + 1 < face_count
		{
			end = int(source.face_start_indices.memory[face + 1]);
		}
		if start < 0 || end > incidence_count || end - start < 3
		{
			return {}, .Invalid_Hull;
		}
		for slot: int = start; slot < end; slot += 1
		{
			next: int = slot + 1;
			if next == end
			{
				next = start;
			}
			a: i32 = source.face_vertex_indices.memory[slot];
			b: i32 = source.face_vertex_indices.memory[next];
			if a < 0 || b < 0 || a >= source.point_count || b >= source.point_count || a == b
			{
				return {}, .Invalid_Hull;
			}
			if a < b
			{
				records[slot] = {a=a, b=b, forward=i32(slot), reverse=-1};
			}
			else
			{
				records[slot] = {a=b, b=a, forward=-1, reverse=i32(slot)};
			}
		}
	}
	convex_clip_edges_sort(records);
	for index: int = 0; index < incidence_count; index += 2
	{
		a: Convex_Clip_Edge = records[index];
		b: Convex_Clip_Edge = records[index + 1];
		if a.a != b.a || a.b != b.b || (a.forward < 0) == (b.forward < 0)
		{
			return {}, .Invalid_Hull;
		}
		if index + 2 < incidence_count && records[index + 2].a == a.a && records[index + 2].b == a.b
		{
			return {}, .Invalid_Hull;
		}
		edge: Convex_Clip_Edge = {a=a.a, b=a.b, forward=max(a.forward, b.forward), reverse=max(a.reverse, b.reverse)};
		a_point: physics.Vector3 = simulation.convex_hull_get_point(source, int(edge.a));
		b_point: physics.Vector3 = simulation.convex_hull_get_point(source, int(edge.b));
		if a_point.x == b_point.x && a_point.y == b_point.y && a_point.z == b_point.z
		{
			return {}, .Invalid_Hull;
		}
		edge_index: i32 = i32(index >> 1);
		records[int(edge_index)] = edge;
		face_edges[int(edge.forward)] = edge_index;
		face_edges[int(edge.reverse)] = edge_index;
	}
	return {
		source=source, edges=records[:incidence_count >> 1], face_edges=face_edges,
		origin=origin, scale=scale,
	}, .Ok;
}
