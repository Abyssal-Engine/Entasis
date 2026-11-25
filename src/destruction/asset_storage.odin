// immutable asset delivery. the graph validator and hull codec retain ownership
// of their respective semantics. this file contains no World or filesystem work
package destruction

import wide "entasis:internal/wide"

import "base:intrinsics"

import "core:encoding/endian"
import "core:mem"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

ASSET_BUNDLE_MAGIC :: [8]byte{'E', 'N', 'T', 'D', 'S', 'T', 'R', 0};
ASSET_BUNDLE_VERSION :: u32(1);
ASSET_BUNDLE_HEADER_BYTES :: 40;
ASSET_BUNDLE_CHUNK_BYTES :: 64;
ASSET_BUNDLE_BOND_BYTES :: 40;
ASSET_BUNDLE_RENDER_BYTES :: 16;
ASSET_BUNDLE_SLOT_BYTES :: 16;

// opaque application IDs, not native handles, texture ownership, a material
// registry or a physical contact material. all 64 bits, including zero, are data.
// omit the entire column or supply exactly one reference for every hierarchy node
Asset_Bundle_Render_Reference :: struct
{
	mesh_id, material_id: u64,
}

Asset_Bundle_Render_Mode :: enum u32
{
	None,
	Per_Chunk,
}

// offsets in the canonical v1 record, never a native memory image. fields in the
// header: magic[8], version:u32, render_mode:u32, bytes:u64, chunks:u32,
// bonds:u32, slots:u32, reserved:u32=0. sections in this order: 64-byte chunks,
// 40-byte bonds, optional 16-byte render references, 16-byte slot directory,
// then consecutive prepared-hull records. a directory entry is offset:u64,
// bytes:u64, relative to the bundle start. no alignment padding or graph cache
Asset_Bundle_Layout :: struct
{
	bonds, render_references, shape_directory, hull_records, byte_count: int,
}

// count-only admission before any descriptor access. native asset identities are
// signed 32-bit. these bounds prove all fixed section products/sums fit u64.
// checked int narrowing and subtraction-based aggregate admission follow
asset_bundle_layout :: proc "contextless" (
	chunk_count, bond_count, slot_count, render_count: u64,
) -> (Asset_Bundle_Layout, physics.Status)
{
	if chunk_count == 0 || slot_count == 0 || chunk_count > 0x7fff_ffff ||
		bond_count > 0x7fff_ffff || slot_count > 0x7fff_ffff ||
		(render_count != 0 && render_count != chunk_count)
	{
		return {}, .Invalid_Description;
	}
	bonds: u64 = ASSET_BUNDLE_HEADER_BYTES + ASSET_BUNDLE_CHUNK_BYTES * chunk_count;
	render: u64 = bonds + ASSET_BUNDLE_BOND_BYTES * bond_count;
	directory: u64 = render + ASSET_BUNDLE_RENDER_BYTES * render_count;
	payload: u64 = directory + ASSET_BUNDLE_SLOT_BYTES * slot_count;
	if payload > u64(max(int))
	{
		return {}, .Capacity_Missing;
	}
	return {bonds=int(bonds), render_references=int(render), shape_directory=int(directory),
		hull_records=int(payload), byte_count=int(payload)}, .Ok;
}

// input is an asset produced by asset_create, immutable with all borrowed hulls
// and their contexts alive. do not accept raw Asset_Description here: its sole
// semantic ingestion boundary remains asset_create. no topology/CSR revalidation
// is performed by serialization. bounds and live representation are re-admitted
// because they govern record arithmetic and writes at this boundary
asset_bundle_encoding_layout :: proc "contextless" (
	asset: ^Asset, render: []Asset_Bundle_Render_Reference, maximum_bytes: u64,
) -> (Asset_Bundle_Layout, physics.Status)
{
	if asset == nil || asset.state != .Ready || asset.owner == nil || asset.owner.state != .Ready
	{
		return {}, .Invalid_Argument;
	}
	layout: Asset_Bundle_Layout;
	status: physics.Status;
	layout, status = asset_bundle_layout(u64(len(asset.chunks)), u64(len(asset.bonds)),
		u64(len(asset.shape_slots)), u64(len(render)));
	if status != .Ok
	{
		return {}, status;
	}
	limit: u64 = min(maximum_bytes, u64(max(int)));
	bytes: u64 = u64(layout.byte_count);
	if bytes > limit
	{
		return {}, .Capacity_Missing;
	}
	if len(render) != 0 && raw_data(render) == nil
	{
		return {}, .Invalid_Argument;
	}
	for hull in asset.shape_slots
	{
		size: int;
		size, status = cooking.prepared_hull_encoded_size(hull);
		if status != .Ok
		{
			return {}, status;
		}
		if u64(size) > limit - bytes
		{
			return {}, .Capacity_Missing;
		}
		bytes += u64(size);
	}
	layout.byte_count = int(bytes);
	return layout, .Ok;
}

asset_bundle_encoded_size :: proc "contextless" (
	asset: ^Asset, render: []Asset_Bundle_Render_Reference, maximum_bytes: u64,
) -> (int, physics.Status)
{
	layout: Asset_Bundle_Layout;
	status: physics.Status;
	layout, status = asset_bundle_encoding_layout(asset, render, maximum_bytes);
	return layout.byte_count, status;
}

// whole-output alias admission must precede the first hull write. checking just
// each hull's own destination would allow an earlier record to corrupt a later
// hull, its wrapper/owner, the slot table or graph descriptors before encoding it.
// range sizes below are proved by the validated asset and hull sizing pass
asset_bundle_output_admit :: proc "contextless" (
	asset: ^Asset, render: []Asset_Bundle_Render_Reference, record: []byte,
) -> physics.Status
{
	start: rawptr = raw_data(record);
	bytes: uint = uint(len(record));
	if start == nil ||
		cooking.prepared_hull_range_overlap(start, bytes, asset, size_of(Asset)) != .Ok ||
		cooking.prepared_hull_range_overlap(start, bytes, asset.owner, size_of(cooking.Cooking_Context)) != .Ok ||
		cooking.prepared_hull_range_overlap(start, bytes, asset.storage.memory, uint(asset.storage.length)) != .Ok
	{
		return .Invalid_Argument;
	}
	if len(render) != 0 && cooking.prepared_hull_range_overlap(start, bytes,
		raw_data(render), uint(len(render)) * size_of(Asset_Bundle_Render_Reference)) != .Ok
	{
		return .Invalid_Argument;
	}
	for cooked in asset.shape_slots
	{
		hull: ^simulation.Convex_Hull = &cooked.hull;
		if cooking.prepared_hull_range_overlap(start, bytes, cooked, size_of(cooking.Cooked_Hull)) != .Ok ||
			cooking.prepared_hull_range_overlap(start, bytes, cooked.owner, size_of(cooking.Cooking_Context)) != .Ok ||
			cooking.prepared_hull_range_overlap(start, bytes, hull.points.memory,
				uint(hull.points.length) * size_of(wide.Vector3_Wide)) != .Ok ||
			cooking.prepared_hull_range_overlap(start, bytes, hull.bounding_planes.memory,
				uint(hull.bounding_planes.length) * size_of(simulation.Hull_Bounding_Plane_Bundle)) != .Ok ||
			cooking.prepared_hull_range_overlap(start, bytes, hull.face_start_indices.memory,
				uint(hull.face_start_indices.length) * size_of(i32)) != .Ok ||
			cooking.prepared_hull_range_overlap(start, bytes, hull.face_vertex_indices.memory,
				uint(hull.face_vertex_indices.length) * size_of(i32)) != .Ok
		{
			return .Invalid_Argument;
		}
	}
	return .Ok;
}

// explicit words preserve bits and exclude native padding. all physics/material
// values come from the immutable producer. Chunk parent -1 encodes as ffffffff
asset_bundle_write_chunk :: proc "contextless" (chunk: Chunk, record: []byte)
{
	words: [16]u32 = {
		transmute(u32)chunk.local_pose.position.x, transmute(u32)chunk.local_pose.position.y,
		transmute(u32)chunk.local_pose.position.z, transmute(u32)chunk.local_pose.orientation.x,
		transmute(u32)chunk.local_pose.orientation.y, transmute(u32)chunk.local_pose.orientation.z,
		transmute(u32)chunk.local_pose.orientation.w, transmute(u32)chunk.mass,
		transmute(u32)chunk.material.friction, transmute(u32)chunk.material.maximum_recovery_velocity,
		transmute(u32)chunk.material.spring.angular_frequency, transmute(u32)chunk.material.spring.twice_damping_ratio,
		u32(chunk.shape_slot), u32(i32(chunk.parent)), u32(chunk.support), u32(chunk.anchor),
	};
	when ODIN_ENDIAN == .Little
	{
		intrinsics.mem_copy_non_overlapping(raw_data(record[:ASSET_BUNDLE_CHUNK_BYTES]), raw_data(mem.slice_to_bytes(words[:])), min(len(record[:ASSET_BUNDLE_CHUNK_BYTES]), len(mem.slice_to_bytes(words[:]))) * size_of((mem.slice_to_bytes(words[:]))[0]));
	}
	else
	{
		for word, index in words
		{
			endian.unchecked_put_u32le(record[4 * index:], word);
		}
	}
}

asset_bundle_write_bond :: proc "contextless" (bond: Bond, record: []byte)
{
	words: [10]u32 = {
		u32(bond.a), u32(bond.b), transmute(u32)bond.centroid.x,
		transmute(u32)bond.centroid.y, transmute(u32)bond.centroid.z,
		transmute(u32)bond.normal.x, transmute(u32)bond.normal.y, transmute(u32)bond.normal.z,
		transmute(u32)bond.area, transmute(u32)bond.strength,
	};
	when ODIN_ENDIAN == .Little
	{
		intrinsics.mem_copy_non_overlapping(raw_data(record[:ASSET_BUNDLE_BOND_BYTES]), raw_data(mem.slice_to_bytes(words[:])), min(len(record[:ASSET_BUNDLE_BOND_BYTES]), len(mem.slice_to_bytes(words[:]))) * size_of((mem.slice_to_bytes(words[:]))[0]));
	}
	else
	{
		for word, index in words
		{
			endian.unchecked_put_u32le(record[4 * index:], word);
		}
	}
}

// writes exactly the returned prefix, preserving unused destination bytes. every
// admitted failure is before the first store. Asset/render/hull data must remain
// immutable throughout. destination must be independent writable storage, not
// pool metadata or another live owner. concurrent calls require disjoint outputs.
// no allocation, mutable instance state, native handles, file I/O or recooking
asset_bundle_encode :: proc "contextless" (
	asset: ^Asset, render: []Asset_Bundle_Render_Reference, maximum_bytes: u64,
	destination: []byte,
) -> (int, physics.Status)
{
	layout: Asset_Bundle_Layout;
	status: physics.Status;
	layout, status = asset_bundle_encoding_layout(asset, render, maximum_bytes);
	if status != .Ok
	{
		return 0, status;
	}
	if len(destination) < layout.byte_count
	{
		return 0, .Capacity_Missing;
	}
	record: []byte = destination[:layout.byte_count];
	status = asset_bundle_output_admit(asset, render, record);
	if status != .Ok
	{
		return 0, status;
	}
	for value, index in ASSET_BUNDLE_MAGIC
	{
		record[index] = value;
	}
	endian.unchecked_put_u32le(record[8:], ASSET_BUNDLE_VERSION);
	mode: Asset_Bundle_Render_Mode = .None;
	if len(render) != 0
	{
		mode = .Per_Chunk;
	}
	endian.unchecked_put_u32le(record[12:], u32(mode));
	endian.unchecked_put_u64le(record[16:], u64(layout.byte_count));
	endian.unchecked_put_u32le(record[24:], u32(len(asset.chunks)));
	endian.unchecked_put_u32le(record[28:], u32(len(asset.bonds)));
	endian.unchecked_put_u32le(record[32:], u32(len(asset.shape_slots)));
	endian.unchecked_put_u32le(record[36:], 0);
	for chunk, index in asset.chunks
	{
		asset_bundle_write_chunk(chunk, record[ASSET_BUNDLE_HEADER_BYTES + ASSET_BUNDLE_CHUNK_BYTES * index:]);
	}
	for bond, index in asset.bonds
	{
		asset_bundle_write_bond(bond, record[layout.bonds + ASSET_BUNDLE_BOND_BYTES * index:]);
	}
	for reference, index in render
	{
		start: int = layout.render_references + ASSET_BUNDLE_RENDER_BYTES * index;
		endian.unchecked_put_u64le(record[start:], reference.mesh_id);
		endian.unchecked_put_u64le(record[start + 8:], reference.material_id);
	}
	position: int = layout.hull_records;
	for hull, slot in asset.shape_slots
	{
		// the identical shared codec admission already succeeded for each input,
		// including whole-output nonaliasing. under the immutable lifetime contract
		// this call cannot fail. do not duplicate its byte layout or recook geometry
		written: int;
		written, _ = cooking.prepared_hull_encode(hull, record[position:]);
		entry: int = layout.shape_directory + ASSET_BUNDLE_SLOT_BYTES * slot;
		endian.unchecked_put_u64le(record[entry:], u64(position));
		endian.unchecked_put_u64le(record[entry + 8:], u64(written));
		position += written;
	}
	return layout.byte_count, .Ok;
}

// limits cover one input bundle. hull limits remain separate from aggregate
// admission. work is a conservative operation charge, never cycles or seconds.
// live_span_bytes bounds rounded simultaneous live spans, not retained pool
// blocks, allocator metadata, caller input, owner headers or process RSS
