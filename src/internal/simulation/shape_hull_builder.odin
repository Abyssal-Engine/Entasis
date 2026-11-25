// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
// Convex_Hull owns the runtime shape's allocation. all gift-wrapping scratch is borrowed
// from the pool and returned before this procedure exits
package simulation

import math "entasis:math"
import memory "entasis:memory"

import core_math "core:math"
import "core:math/linalg"

Hull_Builder_Edge :: struct
{
	a, b:       i32,
	face_normal: math.Vector3,
}

Hull_Builder_Edge_Count :: struct
{
	a, b: i32,
	count: i32,
}

hull_builder_perpendicular :: proc "contextless" (direction: math.Vector3) -> math.Vector3
{
	ax := abs(direction.x);
	ay := abs(direction.y);
	az := abs(direction.z);
	axis := math.Vector3{1, 0, 0};
	if ay <= ax && ay <= az
	{
		axis = {0, 1, 0};
	}
	else if az <= ax && az <= ay
	{
		axis = {0, 0, 1};
	}
	return math.vector3_normalize(math.vector3_cross(direction, axis));
}

hull_builder_find_extreme_face :: proc "contextless" (
	points: [^]math.Vector3, point_count: int, basis_x, basis_y, basis_origin: math.Vector3,
	source_a, source_b: int, epsilon: f32, raw_indices: [^]i32,
) -> (int, math.Vector3, Physics_Status)
{
	best_x := f32(1);
	best_y := -f32(core_math.F32_MAX);
	best_index := -1;
	for index in 0 ..< point_count
	{
		if index == source_a || index == source_b
		{
			continue;
		}
		to_candidate := math.vector3_subtract(points[index], basis_origin);
		x := max(f32(0), math.vector3_dot(basis_x, to_candidate));
		y := math.vector3_dot(basis_y, to_candidate);
		if x <= epsilon && y <= epsilon
		{
			continue;
		}
		if best_index < 0 || y * best_x > best_y * x
		{
			best_x = x;
			best_y = y;
			best_index = index;
		}
	}
	if best_index < 0
	{
		return 0, {}, .Invalid_Description;
	}
	normal_2d := math.Vector2{-best_y, best_x};
	normal_length := math.vector2_length(normal_2d);
	if normal_length <= 1e-20
	{
		return 0, {}, .Invalid_Description;
	}
	normal_2d = math.vector2_scale(normal_2d, 1 / normal_length);
	face_normal := math.vector3_add(
		math.vector3_scale(basis_x, normal_2d.x), math.vector3_scale(basis_y, normal_2d.y),
	);
	raw_count := 0;
	for index in 0 ..< point_count
	{
		to_candidate := math.vector3_subtract(points[index], basis_origin);
		if math.vector3_dot(to_candidate, face_normal) >= -epsilon
		{
			raw_indices[raw_count] = i32(index);
			raw_count += 1;
		}
	}
	if raw_count < 2
	{
		return raw_count, face_normal, .Invalid_Description;
	}
	return raw_count, face_normal, .Ok;
}

hull_builder_find_next_face_index :: proc "contextless" (
	start, previous_edge_direction: math.Vector2, epsilon: f32,
	face_points: [^]math.Vector2, point_count: int,
) -> int
{
	basis_x := math.Vector2{previous_edge_direction.y, -previous_edge_direction.x};
	basis_y := math.vector2_scale(previous_edge_direction, -1);
	best_x := f32(1);
	best_y := f32(core_math.F32_MAX);
	best_index := -1;
	for index in 0 ..< point_count
	{
		to_candidate := math.vector2_subtract(face_points[index], start);
		x := max(f32(0), math.vector2_dot(to_candidate, basis_x));
		y := math.vector2_dot(to_candidate, basis_y);
		if x <= epsilon && y >= -epsilon
		{
			continue;
		}
		if y * best_x < best_y * x
		{
			best_x = x;
			best_y = y;
			best_index = index;
		}
	}
	if best_index < 0
	{
		return -1;
	}
	best_direction := math.Vector2{best_x, best_y};
	length := math.vector2_length(best_direction);
	if length <= 1e-20
	{
		return best_index;
	}
	best_direction = math.vector2_scale(best_direction, 1 / length);
	edge_direction := math.vector2_add(
		math.vector2_scale(basis_x, best_direction.x), math.vector2_scale(basis_y, best_direction.y),
	);
	face_normal := math.Vector2{-edge_direction.y, edge_direction.x};
	distance: f32;
	most_distant := -1;
	for index in 0 ..< point_count
	{
		to_candidate := math.vector2_subtract(face_points[index], start);
		if math.vector2_dot(to_candidate, face_normal) > -epsilon
		{
			along_edge := math.vector2_dot(to_candidate, edge_direction);
			if along_edge > distance
			{
				distance = along_edge;
				most_distant = index;
			}
		}
	}
	if most_distant >= 0
	{
		return most_distant;
	}
	return best_index;
}

hull_builder_reduce_face :: proc "contextless" (
	points: [^]math.Vector3, raw_indices: [^]i32, raw_count: int,
	face_normal: math.Vector3, epsilon: f32,
	projected: [^]math.Vector2, reduced_indices: [^]i32,
) -> (int, Physics_Status)
{
	if raw_count < 2
	{
		return 0, .Invalid_Description;
	}
	if raw_count <= 3
	{
		for index in 0 ..< raw_count
		{
			reduced_indices[index] = raw_indices[index];
		}
		if raw_count == 3
		{
			a := points[reduced_indices[0]];
			b := points[reduced_indices[1]];
			c := points[reduced_indices[2]];
			normal := math.vector3_cross(math.vector3_subtract(b, a), math.vector3_subtract(c, a));
			if math.vector3_length_squared(normal) <= 1e-14
			{
				return 0, .Invalid_Description;
			}
			if math.vector3_dot(face_normal, normal) < 0
			{
				reduced_indices[0], reduced_indices[1] = reduced_indices[1], reduced_indices[0];
			}
		}
		return raw_count, .Ok;
	}
	basis_x := hull_builder_perpendicular(face_normal);
	basis_y := math.vector3_cross(face_normal, basis_x);
	centroid: math.Vector2;
	for index in 0 ..< raw_count
	{
		point := points[raw_indices[index]];
		projected[index] = {math.vector3_dot(basis_x, point), math.vector3_dot(basis_y, point)};
		centroid = math.vector2_add(centroid, projected[index]);
	}
	centroid = math.vector2_scale(centroid, 1 / f32(raw_count));
	initial_index := 0;
	greatest_distance_squared: f32 = -1;
	for index in 0 ..< raw_count
	{
		distance_squared := math.vector2_length_squared(math.vector2_subtract(projected[index], centroid));
		if distance_squared > greatest_distance_squared
		{
			greatest_distance_squared = distance_squared;
			initial_index = index;
		}
	}
	if greatest_distance_squared <= 1e-14
	{
		return 0, .Invalid_Description;
	}
	initial_direction := math.vector2_scale(
		math.vector2_subtract(projected[initial_index], centroid), 1 / core_math.sqrt(greatest_distance_squared),
	);
	previous_direction := math.Vector2{initial_direction.y, -initial_direction.x};
	reduced_count := 1;
	reduced_indices[0] = raw_indices[initial_index];
	previous_end := initial_index;
	for _ in 0 ..< raw_count
	{
		next_index := hull_builder_find_next_face_index(
			projected[previous_end], previous_direction, epsilon, projected, raw_count,
		);
		if next_index < 0
		{
			return 0, .Invalid_Description;
		}
		next_original := raw_indices[next_index];
		cycle_index := -1;
		for existing_index in 0 ..< reduced_count
		{
			if reduced_indices[existing_index] == next_original
			{
				cycle_index = existing_index;
				break;
			}
		}
		if cycle_index >= 0
		{
			if cycle_index > 0
			{
				for index in cycle_index ..< reduced_count
				{
					reduced_indices[index - cycle_index] = reduced_indices[index];
				}
				reduced_count -= cycle_index;
			}
			break;
		}
		reduced_indices[reduced_count] = next_original;
		reduced_count += 1;
		edge := math.vector2_subtract(projected[next_index], projected[previous_end]);
		edge_length := math.vector2_length(edge);
		if edge_length <= 1e-20
		{
			return 0, .Invalid_Description;
		}
		previous_direction = math.vector2_scale(edge, 1 / edge_length);
		previous_end = next_index;
	}
	if reduced_count < 3
	{
		return reduced_count, .Invalid_Description;
	}
	a := points[reduced_indices[0]];
	b := points[reduced_indices[1]];
	c := points[reduced_indices[2]];
	uncalibrated := math.vector3_cross(math.vector3_subtract(b, a), math.vector3_subtract(c, a));
	if math.vector3_dot(face_normal, uncalibrated) < 0
	{
		for index in 0 ..< reduced_count / 2
		{
			opposite := reduced_count - 1 - index;
			reduced_indices[index], reduced_indices[opposite] = reduced_indices[opposite], reduced_indices[index];
		}
	}
	return reduced_count, .Ok;
}

// the constructor owns a zeroed, power-of-two table with at least twice the
// edge-record capacity. slots encode dense record index + 1. no deletion occurs.
// keys retain both admitted i32 endpoint IDs. hash collisions compare the full
// endpoints, and even an exhausted table terminates after one bounded traversal
hull_builder_find_edge_record :: proc "contextless" (
	edges: [^]Hull_Builder_Edge_Count, slots: [^]i32, slot_count: int, a, b: i32,
) -> (record_index, slot_index: int)
{
	minimum: i32 = min(a, b);
	maximum: i32 = max(a, b);
	key: u64 = (u64(u32(minimum)) << 32) | u64(u32(maximum));
	hash: u64 = key * 0x9e3779b97f4a7c15;
	mask: int = slot_count - 1;
	slot: int = int((hash ~ (hash >> 32)) & u64(mask));
	for probe: int = 0; probe < slot_count; probe += 1
	{
		index: int = int(slots[slot]) - 1;
		if index < 0
		{
			return -1, slot;
		}
		if edges[index].a == minimum && edges[index].b == maximum
		{
			return index, slot;
		}
		slot = (slot + 1) & mask;
	}
	return -1, -1;
}

// plane proximity is only a prefilter. distinct neighboring polygons can have
// nearly identical normals and offsets. only the same cyclic boundary is a
// duplicate. face IDs and their directed incidence remain the topology owner
hull_builder_face_exists :: proc "contextless" (
	points: [^]math.Vector3, face_starts: [^]i32, face_indices: [^]i32, face_normals: [^]math.Vector3,
	face_count, face_index_count: int, normal: math.Vector3, candidate: [^]i32, candidate_count: int, epsilon: f32,
) -> Reference_State
{
	candidate_offset: f32 = math.vector3_dot(normal, points[candidate[0]]);
	for face_index: int = 0; face_index < face_count; face_index += 1
	{
		if math.vector3_dot(face_normals[face_index], normal) <= 1 - 1e-5
		{
			continue;
		}
		start: int = int(face_starts[face_index]);
		end: int = face_index_count;
		if face_index + 1 < face_count
		{
			end = int(face_starts[face_index + 1]);
		}
		if end - start != candidate_count
		{
			continue;
		}
		offset: f32 = math.vector3_dot(face_normals[face_index], points[face_indices[start]]);
		if abs(offset - candidate_offset) > epsilon * 2
		{
			continue;
		}
		for first: int = start; first < end; first += 1
		{
			if face_indices[first] != candidate[0]
			{
				continue;
			}
			existing: int = first;
			matched: int = 0;
			for matched < candidate_count && face_indices[existing] == candidate[matched]
			{
				matched += 1;
				existing += 1;
				if existing == end
				{
					existing = start;
				}
			}
			if matched == candidate_count
			{
				return .Present;
			}
			break;
		}
	}
	return .Missing;
}

hull_builder_add_face :: proc (
	points: [^]math.Vector3,
	face_starts: [^]i32, face_indices: ^memory.Buffer(i32), face_normals: [^]math.Vector3,
	maximum_face_count: int, face_count, face_index_count: ^int,
	edge_records: [^]Hull_Builder_Edge_Count, maximum_edges: int, edge_count: ^int,
	edge_slots: [^]i32, edge_slot_count: int,
	edge_work: [^]Hull_Builder_Edge, maximum_work_count: int, work_count: ^int,
	epsilon: f32, normal: math.Vector3, reduced: [^]i32, count: int, pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	if count < 3 || face_count^ >= maximum_face_count
	{
		return .Capacity_Missing;
	}
	// the pool rounds byte requests to powers of two. admit the widened sum
	// before narrowing or calling it. intermediate faces need not satisfy Euler
	required_indices: i64 = i64(face_index_count^) + i64(count);
	maximum_index_bytes: i64 = i64(1) << memory.MAXIMUM_SPAN_SIZE_POWER;
	if required_indices > maximum_index_bytes / size_of(i32)
	{
		return .Capacity_Missing;
	}
	if hull_builder_face_exists(
		points, face_starts, face_indices.memory, face_normals,
		face_count^, face_index_count^, normal, reduced, count, epsilon,
	) == .Present
	{
		return .Ok;
	}
	if required_indices > i64(face_indices.length)
	{
		// cold geometric growth through the existing owner. no raw pointer to
		// this buffer survives the resize. copy only the emitted prefix
		resize_status: memory.Memory_Status = memory.buffer_pool_resize_to_at_least(
			pool, face_indices, int(required_indices), face_index_count^,
		);
		if resize_status != .Ok
		{
			return physics_memory_status(resize_status);
		}
	}
	face_starts[face_count^] = i32(face_index_count^);
	face_normals[face_count^] = normal;
	for index: int = 0; index < count; index += 1
	{
		face_indices.memory[face_index_count^ + index] = reduced[index];
	}
	face_index_count^ += count;
	face_count^ += 1;
	previous: i32 = reduced[count - 1];
	for index in 0 ..< count
	{
		next: i32 = reduced[index];
		record_index, slot_index: int;
		record_index, slot_index = hull_builder_find_edge_record(edge_records, edge_slots, edge_slot_count, previous, next);
		if record_index < 0
		{
			if slot_index < 0 || edge_count^ >= maximum_edges || work_count^ >= maximum_work_count
			{
				return .Capacity_Missing;
			}
			edge_records[edge_count^] = {min(previous, next), max(previous, next), 1};
			edge_slots[slot_index] = i32(edge_count^ + 1);
			edge_count^ += 1;
			edge_work[work_count^] = {i32(previous), i32(next), normal};
			work_count^ += 1;
		}
		else
		{
			edge_records[record_index].count += 1;
			if edge_records[record_index].count == 1
			{
				if work_count^ >= maximum_work_count
				{
					return .Capacity_Missing;
				}
				edge_work[work_count^] = {i32(previous), i32(next), normal};
				work_count^ += 1;
			}
		}
		previous = next;
	}
	return .Ok;
}

convex_hull_create_from_point_cloud :: proc (
	hull: ^Convex_Hull, center: ^math.Vector3,
	points: [^]math.Vector3, point_count: int, pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	if hull == nil || center == nil || points == nil || point_count < 4 || pool == nil
	{
		return .Invalid_Description;
	}
	// input indices and Buffer lengths are i32. validate before arithmetic,
	// allocation or dereferencing the caller's cloud. all products below fit
	// i64 after this check, including malformed counts near max(int)
	if point_count > int(max(i32))
	{
		return .Capacity_Missing;
	}
	input_count: i64 = i64(point_count);
	face_capacity: i64 = input_count * 2;
	edge_capacity: i64 = input_count * 6;
	work_capacity: i64 = edge_capacity * 2;
	maximum_span_bytes: i64 = i64(1) << memory.MAXIMUM_SPAN_SIZE_POWER;
	if input_count * max(size_of(i32), size_of(math.Vector2), size_of(math.Vector3)) > maximum_span_bytes ||
		face_capacity * max(size_of(i32), size_of(math.Vector3)) > maximum_span_bytes ||
		edge_capacity * size_of(Hull_Builder_Edge_Count) > maximum_span_bytes ||
		work_capacity * size_of(Hull_Builder_Edge) > maximum_span_bytes
	{
		return .Capacity_Missing;
	}
	maximum_face_count: int = int(face_capacity);
	maximum_edges: int = int(edge_capacity);
	maximum_work_count: int = int(work_capacity);
	raw_indices, raw_status := memory.buffer_pool_take_at_least(pool, i32, point_count);
	if raw_status != .Ok
	{
		return physics_memory_status(raw_status);
	}
	defer physics_return_buffer(pool, &raw_indices);
	reduced_indices, reduced_status := memory.buffer_pool_take_at_least(pool, i32, point_count);
	if reduced_status != .Ok
	{
		return physics_memory_status(reduced_status);
	}
	defer physics_return_buffer(pool, &reduced_indices);
	projected, projected_status := memory.buffer_pool_take_at_least(pool, math.Vector2, point_count);
	if projected_status != .Ok
	{
		return physics_memory_status(projected_status);
	}
	defer physics_return_buffer(pool, &projected);
	face_starts, starts_status := memory.buffer_pool_take_at_least(pool, i32, maximum_face_count);
	if starts_status != .Ok
	{
		return physics_memory_status(starts_status);
	}
	defer physics_return_buffer(pool, &face_starts);
	face_normals, normals_status := memory.buffer_pool_take_at_least(pool, math.Vector3, maximum_face_count);
	if normals_status != .Ok
	{
		return physics_memory_status(normals_status);
	}
	defer physics_return_buffer(pool, &face_normals);
	// one KiB seed avoids tiny growth buckets for ordinary hull faces.
	// it is not a topology limit: admitted intermediate faces may grow it
	face_indices, indices_status := memory.buffer_pool_take_at_least(pool, i32, 256);
	if indices_status != .Ok
	{
		return physics_memory_status(indices_status);
	}
	defer physics_return_buffer(pool, &face_indices);
	edge_records, records_status := memory.buffer_pool_take_at_least(pool, Hull_Builder_Edge_Count, maximum_edges);
	if records_status != .Ok
	{
		return physics_memory_status(records_status);
	}
	defer physics_return_buffer(pool, &edge_records);
	edge_work, work_status := memory.buffer_pool_take_at_least(pool, Hull_Builder_Edge, maximum_work_count);
	if work_status != .Ok
	{
		return physics_memory_status(work_status);
	}
	defer physics_return_buffer(pool, &edge_work);
	// each record has at most one pending work entry: a new edge is queued
	// once, and the count-zero seed is popped before its first face requeues it.
	// reserve the first maximum_edges work entries and borrow the unused tail
	// for lookup slots. its 20*maximum_edges bytes exceed the rounded i32 table
	// request (<16*maximum_edges bytes). no extra pool allocation or overlap
	edge_slot_count: int;
	slot_capacity_status: memory.Memory_Status;
	edge_slot_count, slot_capacity_status = memory.buffer_pool_capacity_for_count(i32, maximum_work_count);
	if slot_capacity_status != .Ok
	{
		return physics_memory_status(slot_capacity_status);
	}
	edge_slots: [^]i32 = cast([^]i32)(&edge_work.memory[maximum_edges]);
	for slot: int = 0; slot < edge_slot_count; slot += 1
	{
		edge_slots[slot] = 0;
	}

	point_centroid: math.Vector3;
	for index in 0 ..< point_count
	{
		point_centroid = math.vector3_add(point_centroid, points[index]);
	}
	point_centroid = math.vector3_scale(point_centroid, 1 / f32(point_count));
	initial_index := 0;
	best_distance_squared: f32;
	for index in 0 ..< point_count
	{
		distance_squared := math.vector3_distance_squared(points[index], point_centroid);
		if distance_squared > best_distance_squared
		{
			best_distance_squared = distance_squared;
			initial_index = index;
		}
	}
	if best_distance_squared <= 1e-14
	{
		return .Invalid_Description;
	}
	initial_to_centroid := math.vector3_subtract(point_centroid, points[initial_index]);
	initial_basis_x := math.vector3_normalize(initial_to_centroid);
	initial_basis_y := hull_builder_perpendicular(initial_basis_x);
	epsilon := core_math.sqrt(best_distance_squared) * 1e-4;
	raw_count, initial_normal, find_status := hull_builder_find_extreme_face(
		points, point_count, initial_basis_x, initial_basis_y, points[initial_index],
		initial_index, initial_index, epsilon, raw_indices.memory,
	);
	if find_status != .Ok
	{
		return find_status;
	}
	reduced_count, reduce_status := hull_builder_reduce_face(
		points, raw_indices.memory, raw_count, initial_normal, epsilon, projected.memory, reduced_indices.memory,
	);
	if reduce_status != .Ok
	{
		return reduce_status;
	}

	face_count := 0;
	face_index_count := 0;
	edge_count := 0;
	work_count := 0;
	status: Physics_Status;
	if reduced_count >= 3
	{
		status = hull_builder_add_face(
			points,
			face_starts.memory, &face_indices, face_normals.memory,
			maximum_face_count, &face_count, &face_index_count,
			edge_records.memory, maximum_edges, &edge_count,
			edge_slots, edge_slot_count,
			edge_work.memory, maximum_edges, &work_count,
			epsilon, initial_normal, reduced_indices.memory, reduced_count, pool,
		);
		if status != .Ok
		{
			return status;
		}
	}
	else
	{
		a := int(reduced_indices.memory[0]);
		b := int(reduced_indices.memory[1]);
		edge_offset := math.vector3_subtract(points[b], points[a]);
		basis_y := math.vector3_cross(edge_offset, initial_normal);
		basis_x := math.vector3_cross(edge_offset, basis_y);
		if math.vector3_dot(basis_x, initial_normal) > 0
		{
			a, b = b, a;
		}
		// the seed uses the same lookup as subsequent face edges. the table is empty
		seed_slot: int;
		_, seed_slot = hull_builder_find_edge_record(edge_records.memory, edge_slots, edge_slot_count, i32(a), i32(b));
		edge_records.memory[0] = {i32(min(a, b)), i32(max(a, b)), 0};
		edge_slots[seed_slot] = 1;
		edge_count = 1;
		edge_work.memory[0] = {i32(a), i32(b), initial_normal};
		work_count = 1;
	}
	for work_count > 0
	{
		work_count -= 1;
		edge := edge_work.memory[work_count];
		record_index: int;
		record_index, _ = hull_builder_find_edge_record(edge_records.memory, edge_slots, edge_slot_count, edge.a, edge.b);
		if record_index < 0 || edge_records.memory[record_index].count >= 2
		{
			continue;
		}
		edge_a := points[edge.a];
		edge_b := points[edge.b];
		edge_offset := math.vector3_subtract(edge_b, edge_a);
		if math.vector3_length_squared(edge_offset) <= 1e-20
		{
			return .Invalid_Description;
		}
		basis_y := math.vector3_normalize(math.vector3_cross(edge_offset, edge.face_normal));
		basis_x := math.vector3_normalize(math.vector3_cross(edge_offset, basis_y));
		if math.vector3_dot(basis_x, edge.face_normal) > 0
		{
			edge.a, edge.b = edge.b, edge.a;
			edge_a = points[edge.a];
			edge_b = points[edge.b];
			edge_offset = math.vector3_subtract(edge_b, edge_a);
			basis_y = math.vector3_normalize(math.vector3_cross(edge_offset, edge.face_normal));
			basis_x = math.vector3_normalize(math.vector3_cross(edge_offset, basis_y));
		}
		normal: math.Vector3;
		extreme_status: Physics_Status;
		raw_count, normal, extreme_status = hull_builder_find_extreme_face(
			points, point_count, basis_x, basis_y, edge_a, int(edge.a), int(edge.b), epsilon, raw_indices.memory,
		);
		if extreme_status != .Ok
		{
			return extreme_status;
		}
		reduced_count, reduce_status = hull_builder_reduce_face(
			points, raw_indices.memory, raw_count, normal, epsilon, projected.memory, reduced_indices.memory,
		);
		if reduce_status != .Ok
		{
			return reduce_status;
		}
		prior_face_count := face_count;
		status = hull_builder_add_face(
			points,
			face_starts.memory, &face_indices, face_normals.memory,
			maximum_face_count, &face_count, &face_index_count,
			edge_records.memory, maximum_edges, &edge_count,
			edge_slots, edge_slot_count,
			edge_work.memory, maximum_edges, &work_count,
			epsilon, normal, reduced_indices.memory, reduced_count, pool,
		);
		if status != .Ok
		{
			return status;
		}
		if face_count == prior_face_count
		{
			// a previously emitted face contributes no new incidence. an open
			// edge cannot be closed by declaring it visited. reject the failed
			// wrap before mass integration or publishing any runtime geometry
			return .Invalid_Description;
		}
	}
	if face_count < 4
	{
		return .Invalid_Description;
	}
	for edge_index in 0 ..< edge_count
	{
		if edge_records.memory[edge_index].count != 2
		{
			return .Invalid_Description;
		}
	}

	// integrate about a source vertex in f64. World-origin f32 tetrahedra
	// cancel after translation even for otherwise well-resolved small hulls.
	// this changes cold mass rounding only. published points stay f32
	mass_origin: [3]f64 = {f64(points[0].x), f64(points[0].y), f64(points[0].z)};
	volume: f64 = 0;
	first_moment: [3]f64;
	for face_index: int = 0; face_index < face_count; face_index += 1
	{
		start: int = int(face_starts.memory[face_index]);
		end: int = face_index_count;
		if face_index + 1 < face_count
		{
			end = int(face_starts.memory[face_index + 1]);
		}
		pa: math.Vector3 = points[face_indices.memory[start]];
		a: [3]f64 = [3]f64{f64(pa.x), f64(pa.y), f64(pa.z)} - mass_origin;
		for index: int = start + 1; index < end - 1; index += 1
		{
			pb: math.Vector3 = points[face_indices.memory[index]];
			pc: math.Vector3 = points[face_indices.memory[index + 1]];
			b: [3]f64 = [3]f64{f64(pb.x), f64(pb.y), f64(pb.z)} - mass_origin;
			c: [3]f64 = [3]f64{f64(pc.x), f64(pc.y), f64(pc.z)} - mass_origin;
			contribution: f64 = linalg.dot(a, linalg.cross(b, c)) / 6;
			volume += contribution;
			first_moment += (a + b + c) * contribution;
		}
	}
	if !(volume > 1e-10 && volume <= core_math.F64_MAX)
	{
		return .Invalid_Description;
	}
	local_center: [3]f64 = mass_origin + first_moment / (volume * 4);
	computed_center: math.Vector3 = {f32(local_center[0]), f32(local_center[1]), f32(local_center[2])};
	centered_points, centered_status := memory.buffer_pool_take_at_least(pool, math.Vector3, point_count);
	if centered_status != .Ok
	{
		return physics_memory_status(centered_status);
	}
	defer physics_return_buffer(pool, &centered_points);
	for index in 0 ..< point_count
	{
		centered_points.memory[index] = math.vector3_subtract(points[index], computed_center);
	}
	// the wrapping scratch is dead here. reuse it for the original-to-compact
	// map and the unreferenced input list. no new allocation or runtime state
	for index: int = 0; index < point_count; index += 1
	{
		raw_indices.memory[index] = -1;
	}
	for index: int = 0; index < face_index_count; index += 1
	{
		raw_indices.memory[face_indices.memory[index]] = 0;
	}
	unreferenced_count: int = 0;
	for index: int = 0; index < point_count; index += 1
	{
		if raw_indices.memory[index] < 0
		{
			reduced_indices.memory[unreferenced_count] = i32(index);
			unreferenced_count += 1;
		}
	}
	compact_count: int = point_count;
	if unreferenced_count > 0
	{
		// a centered box is inside every emitted halfspace when its half extent
		// is at most dot(n, a) / (abs(n.x) + abs(n.y) + abs(n.z)). inset by the
		// existing wrapping tolerance so near-face points still get the exact
		// plane check. this removes the face-by-input scan for deep interiors
		inner_extent: f64 = core_math.F64_MAX;
		for face_index: int = 0; face_index < face_count; face_index += 1
		{
			start: int = int(face_starts.memory[face_index]);
			a: math.Vector3 = centered_points.memory[face_indices.memory[start]];
			b: math.Vector3 = centered_points.memory[face_indices.memory[start + 1]];
			c: math.Vector3 = centered_points.memory[face_indices.memory[start + 2]];
			ab: [3]f64 = {f64(b.x) - f64(a.x), f64(b.y) - f64(a.y), f64(b.z) - f64(a.z)};
			ac: [3]f64 = {f64(c.x) - f64(a.x), f64(c.y) - f64(a.y), f64(c.z) - f64(a.z)};
			normal: [3]f64 = {ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]};
			offset: f64 = normal[0] * f64(a.x) + normal[1] * f64(a.y) + normal[2] * f64(a.z);
			inner_extent = min(inner_extent, offset / (abs(normal[0]) + abs(normal[1]) + abs(normal[2])));
		}
		inner_extent -= f64(epsilon);
		near_face_count: int = 0;
		for index: int = 0; index < unreferenced_count; index += 1
		{
			original_index: i32 = reduced_indices.memory[index];
			point: math.Vector3 = centered_points.memory[original_index];
			if max(abs(f64(point.x)), abs(f64(point.y)), abs(f64(point.z))) >= inner_extent
			{
				reduced_indices.memory[near_face_count] = original_index;
				near_face_count += 1;
			}
		}
		// the face reducer tolerates near-coplanar input. such a point may still
		// extend the support envelope: retain it if it lies outside any emitted
		// face. compare the actual centered vertices in f64, relative to the face
		// anchor, rather than trusting the wrapping search's approximate normal
		for face_index: int = 0; near_face_count > 0 && face_index < face_count; face_index += 1
		{
			start: int = int(face_starts.memory[face_index]);
			a: math.Vector3 = centered_points.memory[face_indices.memory[start]];
			b: math.Vector3 = centered_points.memory[face_indices.memory[start + 1]];
			c: math.Vector3 = centered_points.memory[face_indices.memory[start + 2]];
			ab: [3]f64 = {f64(b.x) - f64(a.x), f64(b.y) - f64(a.y), f64(b.z) - f64(a.z)};
			ac: [3]f64 = {f64(c.x) - f64(a.x), f64(c.y) - f64(a.y), f64(c.z) - f64(a.z)};
			normal: [3]f64 = {ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]};
			maximum_separation: f64 = f64(epsilon) * core_math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
			for index: int = 0; index < near_face_count; index += 1
			{
				original_index: i32 = reduced_indices.memory[index];
				point: math.Vector3 = centered_points.memory[original_index];
				separation: f64 = normal[0] * (f64(point.x) - f64(a.x)) + normal[1] * (f64(point.y) - f64(a.y)) + normal[2] * (f64(point.z) - f64(a.z));
				if !(separation <= maximum_separation)
				{
					return .Invalid_Description;
				}
				if separation > 0
				{
					raw_indices.memory[original_index] = 0;
				}
			}
		}
		compact_count = 0;
		for index: int = 0; index < point_count; index += 1
		{
			if raw_indices.memory[index] >= 0
			{
				// ascending source order makes this in-place copy overlap-safe
				centered_points.memory[compact_count] = centered_points.memory[index];
				raw_indices.memory[index] = i32(compact_count);
				compact_count += 1;
			}
		}
		for index: int = 0; index < face_index_count; index += 1
		{
			face_indices.memory[index] = raw_indices.memory[face_indices.memory[index]];
		}
	}
	// the existing emitter pads every tail lane with the first retained vertex
	status = convex_hull_create(
		hull, centered_points.memory, compact_count,
		face_starts.memory, face_count, face_indices.memory, face_index_count, pool,
	);
	if status == .Ok
	{
		center^ = computed_center;
	}
	return status;
}
