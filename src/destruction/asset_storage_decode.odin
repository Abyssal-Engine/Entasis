package destruction

import memory "entasis:memory"

import "core:encoding/endian"
import "core:math"
import cooking "entasis:cooking"
import physics "entasis:physics"

Asset_Bundle_Decode_Limits :: struct
{
	chunks, bonds, shape_slots: int,
	record_bytes, live_span_bytes, work: u64,
	hull: cooking.Prepared_Hull_Decode_Limits,
}

Asset_Bundle_Decode_Status :: enum u8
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
	Invalid_Asset,
	Allocation_Failed,
}

// one owner. moving the value is allowed before handing out &bundle.asset.
// hull wrappers/render IDs reside in stable pooled storage. Asset borrows these
// wrappers, never the input bytes. do not shallow-copy for independent disposal.
// keep ctx stable and alive. release instances/readers/caches before destruction
Loaded_Asset_Bundle :: struct
{
	asset: Asset,
	hulls: []cooking.Cooked_Hull,
	render_references: []Asset_Bundle_Render_Reference,
	storage: memory.Buffer(u8),
	owner: ^cooking.Cooking_Context,
	decoded_count: int,
	state: Asset_State,
}

Asset_Bundle_Decode_Admission :: struct
{
	layout: Asset_Bundle_Layout,
	asset_layout: Asset_Layout,
	chunks, bonds, slots, render_count, render_offset, storage_bytes: int,
	live_span_bytes, work: u64,
}

asset_bundle_hull_status :: proc "contextless" (
	status: cooking.Prepared_Hull_Decode_Status,
) -> Asset_Bundle_Decode_Status
{
	switch status
	{
		case .Ok: return .Ok;
		case .Invalid_Argument: return .Invalid_Argument;
		case .Invalid_Context: return .Invalid_Context;
		case .Unsupported_Version: return .Unsupported_Version;
		case .Budget_Exceeded: return .Budget_Exceeded;
		case .Invalid_Geometry: return .Invalid_Geometry;
		case .Allocation_Failed: return .Allocation_Failed;
		case .Truncated, .Bad_Magic, .Invalid_Record: return .Invalid_Record;
	}
	return .Invalid_Record;
}

asset_bundle_decode_admit :: proc "contextless" (
	data: []byte, limits: Asset_Bundle_Decode_Limits,
) -> (Asset_Bundle_Decode_Admission, Asset_Bundle_Decode_Status)
{
	if limits.chunks < 1 || limits.bonds < 0 || limits.shape_slots < 1 ||
		limits.record_bytes < ASSET_BUNDLE_HEADER_BYTES || limits.live_span_bytes == 0 || limits.work == 0
	{
		return {}, .Invalid_Argument;
	}
	if len(data) < ASSET_BUNDLE_HEADER_BYTES
	{
		return {}, .Truncated;
	}
	if raw_data(data) == nil
	{
		return {}, .Invalid_Argument;
	}
	for value, index in ASSET_BUNDLE_MAGIC
	{
		if data[index] != value
		{
			return {}, .Bad_Magic;
		}
	}
	if endian.unchecked_get_u32le(data[8:]) != ASSET_BUNDLE_VERSION
	{
		return {}, .Unsupported_Version;
	}
	mode: u32 = endian.unchecked_get_u32le(data[12:]);
	if mode > u32(Asset_Bundle_Render_Mode.Per_Chunk) || endian.unchecked_get_u32le(data[36:]) != 0
	{
		return {}, .Invalid_Record;
	}
	bytes: u64 = endian.unchecked_get_u64le(data[16:]);
	chunks: u64 = u64(endian.unchecked_get_u32le(data[24:]));
	bonds: u64 = u64(endian.unchecked_get_u32le(data[28:]));
	slots: u64 = u64(endian.unchecked_get_u32le(data[32:]));
	renders: u64;
	if mode == u32(Asset_Bundle_Render_Mode.Per_Chunk)
	{
		renders = chunks;
	}
	layout: Asset_Bundle_Layout;
	layout_status: physics.Status;
	layout, layout_status = asset_bundle_layout(chunks, bonds, slots, renders);
	if layout_status != .Ok || bytes < u64(layout.hull_records)
	{
		return {}, .Invalid_Record;
	}
	if chunks > u64(limits.chunks) || bonds > u64(limits.bonds) || slots > u64(limits.shape_slots) ||
		bytes > limits.record_bytes || bytes > u64(max(int))
	{
		return {}, .Budget_Exceeded;
	}
	if bytes > u64(len(data))
	{
		return {}, .Truncated;
	}
	layout.byte_count = int(bytes);
	asset_layout: Asset_Layout;
	asset_status: Asset_Status;
	asset_layout, asset_status = asset_storage_layout(int(chunks), int(bonds), int(slots));
	if asset_status != .Ok
	{
		return {}, .Budget_Exceeded;
	}
	// slot pointers/chunks/bonds use the exact existing descriptor layout. the
	// final Asset constructs and owns its CSR. only wrappers/render IDs persist
	// in this bundle block. temporary descriptors are returned after construction
	render_offset: u64 = (slots * size_of(cooking.Cooked_Hull) + 7) & ~u64(7);
	storage_bytes: u64 = render_offset + renders * size_of(Asset_Bundle_Render_Reference);
	requests: [3]u64 = {storage_bytes, u64(asset_layout.adjacency_offsets), u64(asset_layout.byte_count)};
	peak: u64;
	for request in requests
	{
		if request > u64(1) << memory.MAXIMUM_SPAN_SIZE_POWER || request > u64(max(int))
		{
			return {}, .Budget_Exceeded;
		}
		span: u64 = 1;
		for span < request
		{
			span <<= 1;
		}
		if span > limits.live_span_bytes - peak
		{
			return {}, .Budget_Exceeded;
		}
		peak += span;
	}
	log_edges: u64;
	for count: u64 = 2 * bonds + 1; count > 0; count >>= 1
	{
		log_edges += 1;
	}
	work: u64 = 64 * (chunks + bonds + slots) + 64 * bonds * log_edges;
	if work > limits.work
	{
		return {}, .Budget_Exceeded;
	}
	position: u64 = u64(layout.hull_records);
	maximum_scratch: u64;
	for slot: int = 0; slot < int(slots); slot += 1
	{
		entry: int = layout.shape_directory + ASSET_BUNDLE_SLOT_BYTES * slot;
		offset: u64 = endian.unchecked_get_u64le(data[entry:]);
		length: u64 = endian.unchecked_get_u64le(data[entry + 8:]);
		if offset != position || length < cooking.PREPARED_HULL_HEADER_BYTES || length > bytes - position
		{
			return {}, .Invalid_Record;
		}
		hull_limits: cooking.Prepared_Hull_Decode_Limits = limits.hull;
		// charge the query and subsequent decode conservatively. no geometric
		// validation can run before both per-record and aggregate admission
		hull_limits.work = min(hull_limits.work, (limits.work - work) / 2);
		if hull_limits.work == 0
		{
			return {}, .Budget_Exceeded;
		}
		requirements: cooking.Prepared_Hull_Decode_Requirements;
		hull_status: cooking.Prepared_Hull_Decode_Status;
		requirements, hull_status = cooking.prepared_hull_decode_requirements(data[int(position):int(position + length)], hull_limits);
		if hull_status != .Ok
		{
			return {}, asset_bundle_hull_status(hull_status);
		}
		if requirements.record_bytes != length
		{
			return {}, .Invalid_Record;
		}
		work += 2 * requirements.work;
		if requirements.retained_span_bytes > limits.live_span_bytes - peak
		{
			return {}, .Budget_Exceeded;
		}
		peak += requirements.retained_span_bytes;
		maximum_scratch = max(maximum_scratch, requirements.temporary_span_bytes);
		position += length;
	}
	if position != bytes
	{
		return {}, .Invalid_Record;
	}
	if maximum_scratch > limits.live_span_bytes - peak
	{
		return {}, .Budget_Exceeded;
	}
	return {layout=layout, asset_layout=asset_layout, chunks=int(chunks), bonds=int(bonds),
		slots=int(slots), render_count=int(renders), render_offset=int(render_offset),
		storage_bytes=int(storage_bytes), live_span_bytes=peak + maximum_scratch, work=work}, .Ok;
}

// complete record ranges were admitted above. enum words are checked before
// narrowing to native u8. IDs retain full signed 32-bit width. Asset creation
// remains the sole hierarchy/material/bond semantic validator
asset_bundle_read_chunk :: proc "contextless" (record: []byte) -> (Chunk, Asset_Bundle_Decode_Status)
{
	words: [16]u32;
	for &word, index in words
	{
		word = endian.unchecked_get_u32le(record[4 * index:]);
	}
	if words[14] > u32(Chunk_Support.Support) || words[15] > u32(Chunk_Anchor.World)
	{
		return {}, .Invalid_Record;
	}
	return {
		local_pose={position={transmute(f32)words[0], transmute(f32)words[1], transmute(f32)words[2]},
			orientation={transmute(f32)words[3], transmute(f32)words[4], transmute(f32)words[5], transmute(f32)words[6]}},
		mass=transmute(f32)words[7], material={friction=transmute(f32)words[8], maximum_recovery_velocity=transmute(f32)words[9],
			spring={angular_frequency=transmute(f32)words[10], twice_damping_ratio=transmute(f32)words[11]}},
		shape_slot=i32(words[12]), parent=Chunk_ID(i32(words[13])),
		support=Chunk_Support(words[14]), anchor=Chunk_Anchor(words[15]),
	}, .Ok;
}

asset_bundle_read_bond :: proc "contextless" (record: []byte) -> Bond
{
	words: [10]u32;
	for &word, index in words
	{
		word = endian.unchecked_get_u32le(record[4 * index:]);
	}
	return {a=Chunk_ID(i32(words[0])), b=Chunk_ID(i32(words[1])),
		centroid={transmute(f32)words[2], transmute(f32)words[3], transmute(f32)words[4]},
		normal={transmute(f32)words[5], transmute(f32)words[6], transmute(f32)words[7]},
		area=transmute(f32)words[8], strength=transmute(f32)words[9]};
}

// exclusive owner operation, after joining readers and disposing all borrowing
// instances/caches. imported World copies do not borrow these cooking arrays.
// preserve exact remaining obligations on an unexpected native cleanup failure
asset_bundle_destroy :: proc (bundle: ^Loaded_Asset_Bundle) -> physics.Status
{
	if bundle == nil || bundle.state != .Ready || bundle.owner == nil || bundle.owner.state != .Ready
	{
		return .Disposed;
	}
	if bundle.asset.state == .Ready
	{
		status: Asset_Status = asset_destroy(&bundle.asset);
		if status != .Ok
		{
			return .Capacity_Missing;
		}
	}
	for bundle.decoded_count > 0
	{
		status: physics.Status = cooking.cooked_hull_destroy(&bundle.hulls[bundle.decoded_count - 1]);
		if status != .Ok
		{
			return status;
		}
		bundle.decoded_count -= 1;
	}
	owner: ^cooking.Cooking_Context = bundle.owner;
	if memory.buffer_pool_return(&owner.pool, &bundle.storage) != .Ok
	{
		return .Capacity_Missing;
	}
	owner.live_assets -= 1;
	bundle^ = {state=.Disposed};
	return .Ok;
}

// untrusted-byte ingestion. consumes exactly one canonical bundle prefix.
// no filesystem work, hull recooking, cache restoration or World mutation.
// input must be stable independent storage throughout the call. successful
// output has no pointer into it. any failure returns an empty bundle/zero count.
// All_Owned context guarantees partial cleanup can return pool spans without
// allocation. existing live assets remain valid. retained capacity may grow
asset_bundle_decode :: proc (
	ctx: ^cooking.Cooking_Context, data: []byte, limits: Asset_Bundle_Decode_Limits,
) -> (Loaded_Asset_Bundle, int, Asset_Bundle_Decode_Status)
{
	if ctx == nil || ctx.state != .Ready || ctx.pool.allocation_scope != .All_Owned
	{
		return {}, 0, .Invalid_Context;
	}
	admission: Asset_Bundle_Decode_Admission;
	status: Asset_Bundle_Decode_Status;
	admission, status = asset_bundle_decode_admit(data, limits);
	if status != .Ok
	{
		return {}, 0, status;
	}
	if ctx.live_assets > max(int) - admission.slots - 2
	{
		return {}, 0, .Budget_Exceeded;
	}
	storage: memory.Buffer(u8);
	memory_status: memory.Memory_Status;
	storage, memory_status = memory.buffer_pool_take(&ctx.pool, u8, admission.storage_bytes);
	if memory_status != .Ok
	{
		return {}, 0, .Allocation_Failed;
	}
	bundle: Loaded_Asset_Bundle = {storage=storage, owner=ctx, state=.Ready,
		hulls=([^]cooking.Cooked_Hull)(storage.memory)[:admission.slots],
		render_references=([^]Asset_Bundle_Render_Reference)(&storage.memory[admission.render_offset])[:admission.render_count]};
	ctx.live_assets += 1;
	published: Asset_State = .Empty;
	defer if published != .Ready
	{
		_ = asset_bundle_destroy(&bundle);
	}
	temporary: memory.Buffer(u8);
	temporary, memory_status = memory.buffer_pool_take(&ctx.pool, u8, admission.asset_layout.adjacency_offsets);
	if memory_status != .Ok
	{
		return {}, 0, .Allocation_Failed;
	}
	defer _ = memory.buffer_pool_return(&ctx.pool, &temporary);
	description: Asset_Description = {
		shape_slots=([^]^cooking.Cooked_Hull)(temporary.memory)[:admission.slots],
		chunks=([^]Chunk)(&temporary.memory[admission.asset_layout.chunks])[:admission.chunks],
		bonds=([^]Bond)(&temporary.memory[admission.asset_layout.bonds])[:admission.bonds]};
	for &chunk, index in description.chunks
	{
		chunk, status = asset_bundle_read_chunk(data[ASSET_BUNDLE_HEADER_BYTES + ASSET_BUNDLE_CHUNK_BYTES * index:]);
		if status != .Ok
		{
			return {}, 0, status;
		}
	}
	for &bond, index in description.bonds
	{
		bond = asset_bundle_read_bond(data[admission.layout.bonds + ASSET_BUNDLE_BOND_BYTES * index:]);
		x: f64 = f64(bond.normal.x);
		y: f64 = f64(bond.normal.y);
		z: f64 = f64(bond.normal.z);
		// canonical stored normals use the prepared-hull unit envelope. this
		// positive admission also rejects nonfinite values before hull decoding
		if bond.a >= bond.b || !(abs(x*x + y*y + z*z - 1) <= 32*f64(math.F32_EPSILON))
		{
			return {}, 0, .Invalid_Record;
		}
	}
	for &reference, index in bundle.render_references
	{
		start: int = admission.layout.render_references + ASSET_BUNDLE_RENDER_BYTES * index;
		reference = {endian.unchecked_get_u64le(data[start:]), endian.unchecked_get_u64le(data[start + 8:])};
	}
	for slot: int = 0; slot < admission.slots; slot += 1
	{
		entry: int = admission.layout.shape_directory + ASSET_BUNDLE_SLOT_BYTES * slot;
		offset: int = int(endian.unchecked_get_u64le(data[entry:]));
		length: int = int(endian.unchecked_get_u64le(data[entry + 8:]));
		hull_status: cooking.Prepared_Hull_Decode_Status;
		bundle.hulls[slot], _, hull_status = cooking.prepared_hull_decode(ctx, data[offset:offset + length], limits.hull);
		if hull_status != .Ok
		{
			return {}, 0, asset_bundle_hull_status(hull_status);
		}
		bundle.decoded_count += 1;
		description.shape_slots[slot] = &bundle.hulls[slot];
	}
	asset_status: Asset_Status;
	bundle.asset, asset_status = asset_create(ctx, description);
	if asset_status != .Ok
	{
		if asset_status == .Capacity_Missing
		{
			return {}, 0, .Allocation_Failed;
		}
		return {}, 0, .Invalid_Asset;
	}
	// asset_create owns graph validation and CSR construction. preserve the
	// already admitted normal words instead of publishing its second rounding
	for bond, index in description.bonds
	{
		bundle.asset.bonds[index].normal = bond.normal;
	}
	published = .Ready;
	return bundle, admission.layout.byte_count, .Ok;
}
