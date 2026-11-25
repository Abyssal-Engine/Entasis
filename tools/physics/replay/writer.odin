package replay

import "base:runtime"
import "base:intrinsics"
import "core:os"
import "core:strings"
import "core:time"
import scene "entasis_tools:physics/scene"

Writer :: struct
{
	file: ^os.File,
	path, partial: string,
	index: [dynamic]Index_Entry,
	scratch: [dynamic]u8,
	offset: u64,
	geometries, entities: int,
	status: scene.Status,
	compression: Compression,
	compressed: []u8,
	encoder: []u64,
	budget, peak_bytes, raw_bytes, compressed_bytes, required_bytes: u64,
	encode_time: time.Duration,
}
writer_write :: proc(w: ^Writer, bytes: []u8) -> scene.Status
{
	if w.status != .Ok
	{
		return w.status;
	}
	written: int;
	error: os.Error;
	written, error = os.write(w.file, bytes);
	if error != nil || written != len(bytes)
	{
		w.status = .File_Error;
	}
	w.offset += u64(written);
	return w.status;
}

writer_close :: proc(w: ^Writer)
{
	if w.file != nil
	{
		os.close(w.file);
	}
	delete(w.path);
	delete(w.partial);
	delete(w.index);
	delete(w.scratch);
	delete(w.compressed);
	delete(w.encoder);
	w^ = {};
}

writer_bytes :: proc(w: ^Writer) -> u64
{
	return u64(len(w.path)+len(w.partial)+cap(w.index)*size_of(Index_Entry)+cap(w.scratch)+len(w.compressed)+len(w.encoder)*8);
}

writer_open :: proc(w: ^Writer, path: string, metadata: scene.Metadata, compression: Compression = .LZ4, budget: u64 = DEFAULT_BUDGET) -> scene.Status
{
	if os.exists(path)
	{
		return .File_Error;
	}
	if u32(compression) > u32(Compression.LZ4HC)
	{
		return .Invalid_Data;
	}
	state_words: int = (compression_state_size(compression)+7)/8;
	metadata_length: int = 48+len(metadata.scenario)+len(metadata.source)+len(metadata.revision)+len(metadata.compiler)+
		len(metadata.host)+len(metadata.configuration)+len(metadata.components)+len(metadata.settings);
	if metadata_length>65536
	{
		return .Invalid_Data;
	}
	w.required_bytes = u64(state_words*8+len(path)*2+8+metadata_length+V3_HEADER_BYTES);
	if w.required_bytes > budget
	{
		return .Budget_Exceeded;
	}
	w.budget, w.compression = budget, compression;
	allocation_error: runtime.Allocator_Error;
	w.path, allocation_error = strings.clone(path);
	if allocation_error != nil
	{
		writer_close(w);
		return .Out_Of_Memory;
	}
	w.partial, allocation_error = strings.concatenate({path, ".partial"});
	if allocation_error != nil
	{
		writer_close(w);
		return .Out_Of_Memory;
	}
	w.encoder, allocation_error = make([]u64, state_words);
	if allocation_error != nil
	{
		writer_close(w);
		return .Out_Of_Memory;
	}
	error: os.Error;
	w.file, error = os.open(w.partial, {.Write, .Create, .Excl});
	if error != nil
	{
		writer_close(w);
		return .File_Error;
	}
	if resize(&w.scratch, metadata_length+V3_HEADER_BYTES)!=nil
	{
		writer_close(w);
		return .Out_Of_Memory;
	}
	c: Codec = {bytes=w.scratch[V3_HEADER_BYTES:]};
	encode_metadata(&c, metadata);
	if c.status != .Ok
	{
		writer_close(w);
		return c.status;
	}
	intrinsics.mem_copy_non_overlapping(raw_data(w.scratch[:8]), raw_data(string("ENTRPLY\x00")), 8);
	h: Codec = {bytes=w.scratch[8:V3_HEADER_BYTES]};
	encode_u32(&h, 3);
	encode_u32(&h, u32(c.at));
	encode_u64(&h, 0);
	encode_u32(&h, 0);
	encode_u32(&h, 0);
	encode_u32(&h, BLOCK_CODEC);
	encode_u32(&h, u32(compression));
	w.peak_bytes = writer_bytes(w);
	return writer_write(w, w.scratch[:V3_HEADER_BYTES+c.at]);
}

writer_frame :: proc(w: ^Writer, p: ^scene.Scene_Packet) -> (result: scene.Status)
{
	defer if result != .Ok
	{
		w.status = result;
	}
	if w.file == nil || w.status != .Ok || p.definition_epoch != 0 || len(w.index) >= 1_000_000 ||
		len(p.geometries) < w.geometries || len(p.entities) < w.entities
	{
		return .Invalid_Data;
	}
	if len(w.index) > 0
	{
		previous: Index_Entry = w.index[len(w.index)-1];
		if p.frame.cycle < previous.cycle || (p.frame.cycle == previous.cycle && p.frame.tick <= previous.tick)
		{
			return .Invalid_Data;
		}
	}
	definitions_length: int = 8 + (len(p.entities)-w.entities)*16;
	for &g, i in p.geometries[w.geometries:]
	{
		if scene.geometry_admit(&g, w.geometries+i) != .Ok
		{
			return .Invalid_Data;
		}
		definitions_length += geometry_encoded_size(&g);
	}
	if scene.frame_admit(&p.frame, p.entities[:], p.geometries[:]) != .Ok
	{
		return .Invalid_Data;
	}
	frame_length: int = frame_encoded_size(&p.frame);
	compressed_capacity: int;
	compressed_capacity, result = compression_capacity(u64(frame_length));
	if result != .Ok
	{
		return result;
	}
	scratch_capacity: int = cap(w.scratch);
	if definitions_length+frame_length > scratch_capacity
	{
		scratch_capacity = max(definitions_length+frame_length, scratch_capacity*2);
	}
	if compressed_capacity > len(w.compressed)
	{
		compressed_capacity = max(compressed_capacity, min(int(max(i32)), len(w.compressed)*2));
	}
	index_capacity: int = cap(w.index);
	if len(w.index) == index_capacity
	{
		index_capacity = min(1_000_000, max(64, index_capacity*2));
	}
	// admit simultaneous old and replacement allocations, not only retained payloads
	required: u64 = writer_bytes(w);
	if scratch_capacity > cap(w.scratch)
	{
		required += u64(scratch_capacity);
	}
	if compressed_capacity > len(w.compressed)
	{
		required += u64(compressed_capacity);
	}
	if index_capacity > cap(w.index)
	{
		required += u64(index_capacity)*size_of(Index_Entry);
	}
	w.required_bytes = required;
	if required > w.budget
	{
		result = .Budget_Exceeded;
		return result;
	}
	w.peak_bytes = max(w.peak_bytes, required);
	if reserve(&w.scratch, scratch_capacity) != nil || reserve(&w.index, index_capacity) != nil
	{
		result = .Out_Of_Memory;
		return result;
	}
	if compressed_capacity > len(w.compressed)
	{
		replacement: []u8;
		allocation_error: runtime.Allocator_Error;
		replacement, allocation_error = make([]u8, compressed_capacity);
		if allocation_error != nil
		{
			return .Out_Of_Memory;
		}
		delete(w.compressed);
		w.compressed = replacement;
	}
	resize(&w.scratch, definitions_length+frame_length);
	c: Codec = {bytes=w.scratch[:]};
	encode_u32(&c, u32(len(p.geometries)-w.geometries));
	encode_u32(&c, u32(len(p.entities)-w.entities));
	for &g in p.geometries[w.geometries:]
	{
		encode_geometry(&c, &g);
	}
	for e in p.entities[w.entities:]
	{
		if int(e.geometry) >= len(p.geometries) || u32(e.kind) > 2
		{
			return .Invalid_Data;
		}
		encode_u32(&c, u32(e.kind));
		encode_u32(&c, u32(e.source_handle));
		encode_u32(&c, e.geometry);
		encode_u32(&c, e.group);
	}
	encode_frame(&c, &p.frame);
	if c.status != .Ok || c.at != len(w.scratch)
	{
		return .Invalid_Data;
	}
	compressed: []u8;
	compressed, result = compress_frame(w, w.scratch[definitions_length:]);
	if result != .Ok
	{
		return result;
	}
	e: Index_Entry = {w.offset, u64(definitions_length), w.offset+u64(definitions_length), u64(len(compressed)), u32(len(p.geometries)), u32(len(p.entities)), p.frame.tick, p.frame.phase, p.frame.cycle, u64(frame_length)};
	if writer_write(w, w.scratch[:definitions_length]) != .Ok || writer_write(w, compressed) != .Ok
	{
		return w.status;
	}
	append(&w.index, e);
	w.raw_bytes += u64(frame_length);
	w.compressed_bytes += u64(len(compressed));
	w.geometries, w.entities = len(p.geometries), len(p.entities);
	return .Ok;
}

writer_finish :: proc(w: ^Writer, completion: scene.Completion) -> scene.Status
{
	if len(w.index) == 0 || w.status != .Ok
	{
		return .Invalid_Data;
	}
	directory: u64 = w.offset;
	index_buffer: [V3_INDEX_BYTES]u8;
	for entry in w.index
	{
		c: Codec = {bytes=index_buffer[:]};
		encode_index(&c, entry);
		if writer_write(w, index_buffer[:]) != .Ok
		{
			return w.status;
		}
	}
	c: Codec = {bytes=index_buffer[:8]};
	encode_u64(&c, COMPLETE);
	if writer_write(w, index_buffer[:8]) != .Ok
	{
		return w.status;
	}
	header: [16]u8;
	c = {bytes=header[:]};
	encode_u64(&c, directory);
	encode_u32(&c, u32(len(w.index)));
	encode_u32(&c, u32(completion));
	written: int;
	error: os.Error;
	written, error = os.write_at(w.file, header[:], 16);
	if error != nil || written != len(header)
	{
		return .File_Error;
	}
	error = os.close(w.file);
	w.file = nil;
	if error != nil
	{
		return .File_Error;
	}
	// exclusive hard-link publication refuses a concurrently created destination
	if os.link(w.partial, w.path) != nil
	{
		return .File_Error;
	}
	if os.remove(w.partial) != nil
	{
		return .File_Error;
	}
	return .Ok;
}
