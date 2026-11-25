// prepared convex-hull storage. this cooking-owned record is shared by ordinary
// collision assets and destruction. it is not a dump of native SIMD/pool structs
package cooking

import wide "entasis:internal/wide"

import "base:intrinsics"
import "core:encoding/endian"
import "core:mem"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

PREPARED_HULL_MAGIC :: [8]byte{'E', 'N', 'T', 'H', 'U', 'L', 'L', 0};
PREPARED_HULL_VERSION :: u32(1);
PREPARED_HULL_HEADER_BYTES :: 44;

// byte offsets, not an on-disk struct. v1 header: magic[8], version:u32,
// byte_count:u64, point_count:u32, face_count:u32, index_count:u32, center:3*f32.
// payload: X[V], Y[V], Z[V], Nx[F], Ny[F], Nz[F], D[F], starts[F], indices[I].
// all words are little-endian. there is no alignment padding or final sentinel
Prepared_Hull_Layout :: struct
{
	byte_count: int,
	planes: int,
	face_starts: int,
	face_indices: int,
}

// count-only admission, usable before acquiring input/output storage. native
// indices/counts are signed 32-bit, so a file may not use their high bit. these
// bounds prove the u64 sums cannot overflow. int narrowing is checked separately
prepared_hull_layout :: proc "contextless" (
	point_count, face_count, index_count: u64,
) -> (Prepared_Hull_Layout, physics.Status)
{
	if point_count < 4 || face_count < 4 || index_count < 12 ||
		point_count > 0x7fff_ffff || face_count > 0x7fff_ffff ||
		index_count > 0x7fff_ffff || face_count > index_count / 3
	{
		return {}, .Invalid_Description;
	}
	planes: u64 = PREPARED_HULL_HEADER_BYTES + 12 * point_count;
	starts: u64 = planes + 16 * face_count;
	indices: u64 = starts + 4 * face_count;
	bytes: u64 = indices + 4 * index_count;
	if bytes > u64(max(int))
	{
		return {}, .Capacity_Missing;
	}
	return {byte_count=int(bytes), planes=int(planes), face_starts=int(starts), face_indices=int(indices)}, .Ok;
}

// the source must be an immutable, producer-validated prepared hull. this is
// representation/lifetime admission, not a second geometric validator. in
// particular a Ready header alone does not certify a hand-authored polytope.
// borrowed recipe wrappers are accepted while their actual owners remain alive
prepared_hull_encoding_layout :: proc "contextless" (
	cooked: ^Cooked_Hull,
) -> (Prepared_Hull_Layout, physics.Status)
{
	status: physics.Status = cooked_hull_validate(cooked);
	if status != .Ok
	{
		return {}, status;
	}
	hull: ^simulation.Convex_Hull = &cooked.hull;
	layout: Prepared_Hull_Layout;
	layout, status = prepared_hull_layout(u64(hull.point_count),
		u64(hull.face_start_indices.length), u64(hull.face_vertex_indices.length));
	if status != .Ok
	{
		return {}, status;
	}
	points: i64 = (i64(hull.point_count) + wide.PRODUCTION_LANE_COUNT - 1) / wide.PRODUCTION_LANE_COUNT;
	planes: i64 = (i64(hull.face_start_indices.length) + wide.PRODUCTION_LANE_COUNT - 1) / wide.PRODUCTION_LANE_COUNT;
	if i64(hull.points.length) != points || i64(hull.bounding_planes.length) != planes
	{
		return {}, .Invalid_Description;
	}
	return layout, .Ok;
}

prepared_hull_encoded_size :: proc "contextless" (cooked: ^Cooked_Hull) -> (int, physics.Status)
{
	layout: Prepared_Hull_Layout;
	status: physics.Status;
	layout, status = prepared_hull_encoding_layout(cooked);
	return layout.byte_count, status;
}

// the owner has admitted both ranges. difference comparisons avoid wrapping an
// end pointer. callers never need a speculative end-address addition
prepared_hull_range_overlap :: proc "contextless" (
	left: rawptr, left_bytes: uint, right: rawptr, right_bytes: uint,
) -> physics.Status
{
	a, b: uintptr = uintptr(left), uintptr(right);
	if a <= b
	{
		if b - a < uintptr(left_bytes)
		{
			return .Invalid_Argument;
		}
	}
	else if a - b < uintptr(right_bytes)
	{
		return .Invalid_Argument;
	}
	return .Ok;
}

// uses native bitcasts, not float conversion. lane counts/ranges come from the
// admitted header. the temporary array exposes sequential scalar words to LLVM
// rather than dynamically extracting one lane from a SIMD register per point
prepared_hull_write_bundle :: #force_inline proc "contextless" (
	destination: []byte, lanes: wide.F32x8, count: int,
)
{
	words: [wide.PRODUCTION_LANE_COUNT]u32 = transmute([wide.PRODUCTION_LANE_COUNT]u32)lanes;
	when ODIN_ENDIAN == .Little
	{
		if count == wide.PRODUCTION_LANE_COUNT
		{
			// a complete native component is already one contiguous LE word run.
			// keep the fixed-size copy visible to LLVM. only final tails need lanes
			intrinsics.mem_copy_non_overlapping(raw_data(destination[:size_of(words)]), raw_data(mem.slice_to_bytes(words[:])), len(mem.slice_to_bytes(words[:])) * size_of((mem.slice_to_bytes(words[:]))[0]));
			return;
		}
	}
	for lane: int = 0; lane < count; lane += 1
	{
		endian.unchecked_put_u32le(destination[4 * lane:], words[lane]);
	}
}

// writes exactly the reported prefix. extra destination bytes stay unchanged.
// every returning failure occurs before the first store. disallow source/header
// aliasing explicitly. destination must otherwise be valid writable storage, not
// pool metadata, and independent of all other concurrently used output buffers.
// no context/pool mutation, allocation, file I/O, native handles or recooking
prepared_hull_encode :: proc "contextless" (
	cooked: ^Cooked_Hull, destination: []byte,
) -> (int, physics.Status)
{
	layout: Prepared_Hull_Layout;
	status: physics.Status;
	layout, status = prepared_hull_encoding_layout(cooked);
	if status != .Ok
	{
		return 0, status;
	}
	if len(destination) < layout.byte_count
	{
		return 0, .Capacity_Missing;
	}
	if raw_data(destination) == nil
	{
		return 0, .Invalid_Argument;
	}
	hull: ^simulation.Convex_Hull = &cooked.hull;
	// protect full active native bundles, including tails not present in the file
	if prepared_hull_range_overlap(raw_data(destination), uint(layout.byte_count), cooked, size_of(Cooked_Hull)) != .Ok ||
		prepared_hull_range_overlap(raw_data(destination), uint(layout.byte_count), cooked.owner, size_of(Cooking_Context)) != .Ok ||
		prepared_hull_range_overlap(raw_data(destination), uint(layout.byte_count), hull.points.memory,
			uint(hull.points.length) * size_of(wide.Vector3_Wide)) != .Ok ||
		prepared_hull_range_overlap(raw_data(destination), uint(layout.byte_count), hull.bounding_planes.memory,
			uint(hull.bounding_planes.length) * size_of(simulation.Hull_Bounding_Plane_Bundle)) != .Ok ||
		prepared_hull_range_overlap(raw_data(destination), uint(layout.byte_count), hull.face_start_indices.memory,
			uint(hull.face_start_indices.length) * size_of(i32)) != .Ok ||
		prepared_hull_range_overlap(raw_data(destination), uint(layout.byte_count), hull.face_vertex_indices.memory,
			uint(hull.face_vertex_indices.length) * size_of(i32)) != .Ok
	{
		return 0, .Invalid_Argument;
	}
	v: int = int(hull.point_count);
	f: int = int(hull.face_start_indices.length);
	record: []byte = destination[:layout.byte_count];
	for value, index in PREPARED_HULL_MAGIC
	{
		record[index] = value;
	}
	endian.unchecked_put_u32le(record[8:], PREPARED_HULL_VERSION);
	endian.unchecked_put_u64le(record[12:], u64(layout.byte_count));
	endian.unchecked_put_u32le(record[20:], u32(v));
	endian.unchecked_put_u32le(record[24:], u32(f));
	endian.unchecked_put_u32le(record[28:], u32(hull.face_vertex_indices.length));
	endian.unchecked_put_u32le(record[32:], transmute(u32)cooked.center.x);
	endian.unchecked_put_u32le(record[36:], transmute(u32)cooked.center.y);
	endian.unchecked_put_u32le(record[40:], transmute(u32)cooked.center.z);
	for bundle: int = 0; bundle < int(hull.points.length); bundle += 1
	{
		start: int = bundle * wide.PRODUCTION_LANE_COUNT;
		count: int = min(wide.PRODUCTION_LANE_COUNT, v - start);
		point: wide.Vector3_Wide = hull.points.memory[bundle];
		prepared_hull_write_bundle(record[PREPARED_HULL_HEADER_BYTES + 4 * start:], point.x, count);
		prepared_hull_write_bundle(record[PREPARED_HULL_HEADER_BYTES + 4 * (v + start):], point.y, count);
		prepared_hull_write_bundle(record[PREPARED_HULL_HEADER_BYTES + 4 * (2 * v + start):], point.z, count);
	}
	for bundle: int = 0; bundle < int(hull.bounding_planes.length); bundle += 1
	{
		start: int = bundle * wide.PRODUCTION_LANE_COUNT;
		count: int = min(wide.PRODUCTION_LANE_COUNT, f - start);
		plane: simulation.Hull_Bounding_Plane_Bundle = hull.bounding_planes.memory[bundle];
		prepared_hull_write_bundle(record[layout.planes + 4 * start:], plane.normal.x, count);
		prepared_hull_write_bundle(record[layout.planes + 4 * (f + start):], plane.normal.y, count);
		prepared_hull_write_bundle(record[layout.planes + 4 * (2 * f + start):], plane.normal.z, count);
		prepared_hull_write_bundle(record[layout.planes + 4 * (3 * f + start):], plane.offset, count);
	}
	// native i32 topology is already nonnegative and producer-validated. endian
	// conversion preserves every bit and order. there is no u16/byte compaction
	when ODIN_ENDIAN == .Little
	{
		intrinsics.mem_copy_non_overlapping(raw_data(record[layout.face_starts:layout.face_indices]), raw_data(mem.slice_to_bytes(hull.face_start_indices.memory[:f])), len(mem.slice_to_bytes(hull.face_start_indices.memory[:f])) * size_of((mem.slice_to_bytes(hull.face_start_indices.memory[:f]))[0]));
		intrinsics.mem_copy_non_overlapping(raw_data(record[layout.face_indices:]), raw_data(mem.slice_to_bytes(hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)])), len(mem.slice_to_bytes(hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)])) * size_of((mem.slice_to_bytes(hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)]))[0]));
	}
	else
	{
		for index: int = 0; index < f; index += 1
		{
			endian.unchecked_put_u32le(record[layout.face_starts + 4 * index:], u32(hull.face_start_indices.memory[index]));
		}
		for index: int = 0; index < int(hull.face_vertex_indices.length); index += 1
		{
			endian.unchecked_put_u32le(record[layout.face_indices + 4 * index:], u32(hull.face_vertex_indices.memory[index]));
		}
	}
	return layout.byte_count, .Ok;
}
