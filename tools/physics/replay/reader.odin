package replay

import "core:os"
import "core:time"
import "base:runtime"
import scene "entasis_tools:physics/scene"

Reader :: struct
{
	file: ^os.File,
	metadata: scene.Metadata,
	packet: scene.Scene_Packet,
	spare: scene.Frame,
	index: []Index_Entry,
	selected: int,
	budget, owned_bytes, required_bytes: u64,
	version: u32,
	v1: Header,
	v1_pyramid: Pyramid_Description,
	v1_stride, v1_offset: u64,
	io, decoded: []u8,
	metadata_bytes: u64,
	prepared: int,
	compression: Compression,
	decode_time: time.Duration,
}

reader_close :: proc(r: ^Reader)
{
	if r.file != nil
	{
		os.close(r.file);
	}
	metadata_destroy(&r.metadata);
	scene.packet_destroy(&r.packet);
	scene.frame_destroy(&r.spare);
	delete(r.index);
	delete(r.io);
	delete(r.decoded);
	r^ = {};
}

reader_bytes :: proc(r: ^Reader) -> u64
{
	return r.metadata_bytes + scene.packet_bytes(&r.packet) + scene.frame_bytes(&r.spare) + u64(len(r.index))*size_of(Index_Entry) + u64(len(r.io)+len(r.decoded));
}

read_region :: proc(r: ^Reader, offset, length: u64) -> ([]u8, scene.Status)
{
	if length > u64(max(int)) || offset > u64(max(i64))
	{
		return nil, .Invalid_Data;
	}
	if length > u64(len(r.io))
	{
		r.required_bytes = reader_bytes(r)+length;
		if r.required_bytes > r.budget
		{
			return nil, .Budget_Exceeded;
		}
		replacement: []u8;
		allocation_error: runtime.Allocator_Error;
		replacement, allocation_error = make([]u8, int(length));
		if allocation_error != nil
		{
			return nil, .Out_Of_Memory;
		}
		delete(r.io);
		r.io = replacement;
	}
	bytes: []u8 = r.io[:int(length)];
	read: int;
	error: os.Error;
	read, error = os.read_at(r.file, bytes, i64(offset));
	if error != nil || read != len(bytes)
	{
		return nil, .Invalid_Data;
	}
	r.owned_bytes = reader_bytes(r);
	return bytes, .Ok;
}

reader_open :: proc(r: ^Reader, path: string, budget: u64 = DEFAULT_BUDGET) -> scene.Status
{
	r.budget = budget;
	r.selected = -1;
	r.prepared = -1;
	error: os.Error;
	r.file, error = os.open(path);
	if error != nil
	{
		return .File_Error;
	}
	status: scene.Status = .Invalid_Data;
	defer if status != .Ok
	{
		required: u64 = r.required_bytes;
		reader_close(r);
		r.required_bytes, r.budget = required, budget;
	}
	size: i64;
	size_error: os.Error;
	size, size_error = os.file_size(r.file);
	if size_error != nil || size < V2_HEADER_BYTES
	{
		return status;
	}
	header: [V2_HEADER_BYTES]u8;
	read: int;
	read_error: os.Error;
	read, read_error = os.read_at(r.file, header[:], 0);
	if read_error != nil || read != len(header) || string(header[:8]) != "ENTRPLY\x00"
	{
		return status;
	}
	c: Codec = {bytes=header[8:]};
	r.version = decode_u32(&c);
	if r.version == 1
	{
		status = reader_open_v1(r, u64(size));
		return status;
	}
	if r.version != 2 && r.version != 3
	{
		return status;
	}
	meta_length: u64 = u64(decode_u32(&c));
	directory: u64 = decode_u64(&c);
	count: u64 = u64(decode_u32(&c));
	r.metadata.completion = scene.Completion(decode_u32(&c));
	header_length: u64 = V2_HEADER_BYTES;
	index_length: u64 = INDEX_BYTES;
	if r.version == 3
	{
		envelope: [8]u8;
		read, read_error = os.read_at(r.file, envelope[:], V2_HEADER_BYTES);
		if read_error != nil || read != len(envelope)
		{
			return status;
		}
		c = {bytes=envelope[:]};
		if decode_u32(&c) != BLOCK_CODEC
		{
			return status;
		}
		r.compression = Compression(decode_u32(&c));
		if u32(r.compression) > u32(Compression.LZ4HC)
		{
			return status;
		}
		header_length, index_length = V3_HEADER_BYTES, V3_INDEX_BYTES;
	}
	if meta_length > 65536 || count == 0 || count > 1_000_000 || directory < header_length+meta_length ||
		directory > u64(size) || count*index_length+8 != u64(size)-directory || u32(r.metadata.completion) > 1
	{
		return status;
	}
	completion: scene.Completion = r.metadata.completion;
	r.required_bytes = meta_length*2+count*size_of(Index_Entry);
	if r.required_bytes > budget
	{
		return .Budget_Exceeded;
	}
	metadata: []u8;
	meta_status: scene.Status;
	metadata, meta_status = read_region(r, header_length, meta_length);
	if meta_status != .Ok
	{
		return meta_status;
	}
	c = {bytes=metadata};
	r.metadata = decode_metadata(&c);
	r.metadata.completion = completion;
	if c.status != .Ok
	{
		return c.status;
	}
	if c.at != len(metadata)
	{
		return status;
	}
	r.metadata_bytes = u64(len(r.metadata.scenario)+len(r.metadata.source)+len(r.metadata.revision)+len(r.metadata.compiler)+len(r.metadata.host)+len(r.metadata.configuration)+len(r.metadata.components)+len(r.metadata.settings));
	allocation_error: runtime.Allocator_Error;
	r.index, allocation_error = make([]Index_Entry, int(count));
	if allocation_error != nil
	{
		return .Out_Of_Memory;
	}
	end: u64 = header_length+meta_length;
	maximum_io, maximum_decoded: u64;
	index_buffer: [V3_INDEX_BYTES]u8;
	for &entry, i in r.index
	{
		read, read_error = os.read_at(r.file, index_buffer[:int(index_length)], i64(directory+u64(i)*index_length));
		if read_error != nil || u64(read) != index_length
		{
			return status;
		}
		c = {bytes=index_buffer[:int(index_length)]};
		entry = decode_index(&c, r.version);
		if entry.definitions_offset != end || entry.definitions_length < 8 || entry.definitions_length > directory-end
		{
			return status;
		}
		end += entry.definitions_length;
		if entry.frame_offset != end || entry.frame_length == 0 || entry.frame_length > directory-end || entry.frame_length > u64(max(i32)) ||
			entry.decoded_length < 40 || entry.decoded_length > MAX_BLOCK_BYTES || u32(entry.phase) > u32(scene.Phase.Teardown)
		{
				return status;
		}
		end += entry.frame_length;
		if i > 0
		{
			previous: Index_Entry = r.index[i-1];
			if entry.geometries < previous.geometries || entry.entities < previous.entities ||
				entry.cycle < previous.cycle || (entry.cycle == previous.cycle && entry.tick <= previous.tick)
			{
				return status;
			}
		}
		maximum_io = max(maximum_io, entry.definitions_length, entry.frame_length);
		if r.version == 3
		{
			maximum_decoded = max(maximum_decoded, entry.decoded_length);
		}
	}
	read, read_error = os.read_at(r.file, index_buffer[:8], size-8);
	c = {bytes=index_buffer[:8]};
	if read_error != nil || read != 8 || end != directory || decode_u64(&c) != COMPLETE
	{
		return status;
	}
	last: Index_Entry = r.index[len(r.index)-1];
	required: u64 = reader_bytes(r) + maximum_io + maximum_decoded + u64(last.geometries)*size_of(scene.Geometry) + u64(last.entities)*size_of(scene.Entity);
	r.required_bytes = required;
	if required > budget
	{
		return .Budget_Exceeded;
	}
	replacement: []u8;
	replacement, allocation_error = make([]u8, int(maximum_io));
	if allocation_error != nil
	{
		return .Out_Of_Memory;
	}
	delete(r.io);
	r.io = replacement;
	r.decoded, allocation_error = make([]u8, int(maximum_decoded));
	if allocation_error != nil
	{
		return .Out_Of_Memory;
	}
	if reserve(&r.packet.geometries, int(last.geometries)) != nil || reserve(&r.packet.entities, int(last.entities)) != nil
	{
		return .Out_Of_Memory;
	}
	for entry in r.index
	{
		definition_status: scene.Status = reader_definitions(r, entry);
		if definition_status != .Ok
		{
			return definition_status;
		}
	}
	r.owned_bytes = reader_bytes(r);
	status = .Ok;
	return status;
}

reader_definitions :: proc(r: ^Reader, entry: Index_Entry) -> scene.Status
{
	bytes: []u8;
	status: scene.Status;
	bytes, status = read_region(r, entry.definitions_offset, entry.definitions_length);
	if status != .Ok
	{
		return status;
	}
	c: Codec = {bytes=bytes};
	geometries: int = int(decode_u32(&c));
	entities: int = int(decode_u32(&c));
	if geometries+len(r.packet.geometries) != int(entry.geometries) || entities+len(r.packet.entities) != int(entry.entities) ||
		geometries*52+entities*16 > len(bytes)-8
	{
			return .Invalid_Data;
	}
	// encoded geometry payload bounds vertex, index and child slices
	required: u64 = reader_bytes(r) + u64(len(bytes));
	r.required_bytes = required;
	if required > r.budget
	{
		return .Budget_Exceeded;
	}
	for _ in 0 ..< geometries
	{
		g: scene.Geometry = decode_geometry(&c);
		if c.status != .Ok || scene.geometry_admit(&g, len(r.packet.geometries)) != .Ok
		{
			scene.geometry_destroy(&g);
			return .Invalid_Data if c.status == .Ok else c.status;
		}
		append(&r.packet.geometries, g);
	}
	for _ in 0 ..< entities
	{
		e: scene.Entity;
		e.kind = scene.Object_Kind(decode_u32(&c));
		e.source_handle = i32(decode_u32(&c));
		e.geometry = decode_u32(&c);
		e.group = decode_u32(&c);
		if u32(e.kind) > 2 || int(e.geometry) >= len(r.packet.geometries)
		{
			return .Invalid_Data;
		}
		append(&r.packet.entities, e);
	}
	r.owned_bytes = reader_bytes(r);
	if c.status != .Ok || c.at != len(bytes)
	{
		return .Invalid_Data;
	}
	return .Ok;
}

reader_prepare :: proc(r: ^Reader, index: int) -> scene.Status
{
	defer r.owned_bytes = reader_bytes(r);
	r.prepared = -1;
	if index < 0 || index >= len(r.index)
	{
		return .Invalid_Data;
	}
	if r.version == 1
	{
		return reader_prepare_v1(r, index);
	}
	e: Index_Entry = r.index[index];
	r.required_bytes = reader_bytes(r);
	if r.required_bytes > r.budget
	{
		return .Budget_Exceeded;
	}
	bytes: []u8;
	status: scene.Status;
	bytes, status = read_region(r, e.frame_offset, e.frame_length);
	if status != .Ok
	{
		return status;
	}
	if r.version == 3
	{
		bytes, status = decompress_frame(r, bytes, e.decoded_length);
		if status != .Ok
		{
			return status;
		}
	}
	if len(bytes) < 40
	{
		return .Invalid_Data;
	}
	c: Codec = {bytes=bytes, at=28};
	instances: int = int(decode_u32(&c));
	overlays: int = int(decode_u32(&c));
	metrics: int = int(decode_u32(&c));
	if u64(instances)*36+u64(overlays)*60+u64(metrics)*12 != u64(len(bytes)-40)
	{
		return .Invalid_Data;
	}
	f: ^scene.Frame = &r.spare;
	instance_capacity: int = max(cap(f.ids), instances);
	overlay_capacity: int = max(cap(f.overlays), overlays);
	metric_capacity: int = max(cap(f.metrics), metrics);
	if instances > cap(f.ids)
	{
		instance_capacity = max(instances, cap(f.ids)*2);
	}
	if overlays > cap(f.overlays)
	{
		overlay_capacity = max(overlays, cap(f.overlays)*2);
	}
	if metrics > cap(f.metrics)
	{
		metric_capacity = max(metrics, cap(f.metrics)*2);
	}
	required: u64 = reader_bytes(r);
	if instance_capacity > cap(f.ids)
	{
		required += u64(instance_capacity)*4;
	}
	if instance_capacity > cap(f.poses)
	{
		required += u64(instance_capacity)*size_of(scene.Pose);
	}
	if instance_capacity > cap(f.states)
	{
		required += u64(instance_capacity)*size_of(scene.State);
	}
	if overlay_capacity > cap(f.overlays)
	{
		required += u64(overlay_capacity)*size_of(scene.Overlay);
	}
	if metric_capacity > cap(f.metrics)
	{
		required += u64(metric_capacity)*size_of(scene.Metric);
	}
	r.required_bytes = required;
	if required > r.budget
	{
		return .Budget_Exceeded;
	}
	if scene.frame_reserve(f, instance_capacity, overlay_capacity, metric_capacity) != .Ok
	{
		return .Out_Of_Memory;
	}
	c = {bytes=bytes};
	status = decode_frame(&c, &r.spare);
	if status != .Ok
	{
		return status;
	}
	if r.spare.tick != e.tick || r.spare.phase != e.phase || r.spare.cycle != e.cycle ||
		scene.frame_admit(&r.spare, r.packet.entities[:int(e.entities)], r.packet.geometries[:int(e.geometries)]) != .Ok
	{
			return .Invalid_Data;
	}
	r.prepared = index;
	return .Ok;
}

reader_commit :: proc(r: ^Reader)
{
	r.packet.frame, r.spare = r.spare, r.packet.frame;
	r.selected = r.prepared;
	r.prepared = -1;
}

reader_seek :: proc(r: ^Reader, index: int) -> scene.Status
{
	status: scene.Status = reader_prepare(r, index);
	if status != .Ok
	{
		return status;
	}
	reader_commit(r);
	return .Ok;
}

comparison_index :: proc(a, b: ^Reader, budget: u64) -> ([][2]int, scene.Status)
{
	if scene.comparison_admit(a.metadata, b.metadata) != .Ok
	{
		return nil, .Unsupported;
	}
	pairs: [][2]int;
	for pass in 0 ..< 2
	{
		i, j, count: int;
		for i<len(a.index) && j<len(b.index)
		{
			left, right: Index_Entry = a.index[i], b.index[j];
			if left.cycle<right.cycle || (left.cycle==right.cycle && left.tick<right.tick)
			{
				i+=1;
				continue;
			}
			if right.cycle<left.cycle || (left.cycle==right.cycle && right.tick<left.tick)
			{
				j+=1;
				continue;
			}
			if left.phase==right.phase
			{
				if pass==1
				{
					pairs[count]={i, j};
				}
				count+=1;
			}
			i+=1;
			j+=1;
		}
		if pass==0
		{
			if count==0
			{
				return nil, .Unsupported;
			}
			a.required_bytes = u64(count)*size_of([2]int);
			if a.required_bytes>budget
			{
				return nil, .Budget_Exceeded;
			}
			allocation_error: runtime.Allocator_Error;
			pairs, allocation_error = make([][2]int, count);
			if allocation_error != nil
			{
				return nil, .Out_Of_Memory;
			}
		}
	}
	return pairs, .Ok;
}
