package cooking_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:intrinsics"
import core_math "core:math"
import "core:mem"
import "core:simd"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// independent byte reader keeps the oracle separate from the production decoder and encoder
storage_test_word :: proc "contextless" (data: []byte, offset: int) -> u32
{
	return u32(data[offset]) | u32(data[offset+1]) << 8 |
		u32(data[offset+2]) << 16 | u32(data[offset+3]) << 24;
}

storage_test_bytes_match :: proc "contextless" (a, b: []byte) -> int
{
	if len(a) != len(b)
	{
		return -1;
	}
	for value, index in a
	{
		if value != b[index]
		{
			return index + 1;
		}
	}
	return 0;
}

storage_test_check_record :: proc (t: ^testing.T, source: ^cooking.Cooked_Hull, data: []byte)
{
	v, f, h: int = int(source.hull.point_count), int(source.hull.face_start_indices.length), int(source.hull.face_vertex_indices.length);
	expected_size: int = 44 + 12*v + 20*f + 4*h;
	testing.expect_value(t, len(data), expected_size);
	if len(data) != expected_size
	{
		return;
	}
	magic: [8]byte = {'E', 'N', 'T', 'H', 'U', 'L', 'L', 0};
	testing.expect_value(t, storage_test_bytes_match(data[:8], magic[:]), 0);
	testing.expect_value(t, storage_test_word(data, 8), u32(1));
	testing.expect_value(t, u64(storage_test_word(data, 12)) | u64(storage_test_word(data, 16)) << 32, u64(expected_size));
	testing.expect_value(t, storage_test_word(data, 20), u32(v));
	testing.expect_value(t, storage_test_word(data, 24), u32(f));
	testing.expect_value(t, storage_test_word(data, 28), u32(h));
	center: [3]f32 = {source.center.x, source.center.y, source.center.z};
	for value, index in center
	{
		testing.expect_value(t, storage_test_word(data, 32+4*index), transmute(u32)value);
	}
	for index: int = 0; index < v; index += 1
	{
		point: physics.Vector3 = simulation.convex_hull_get_point(&source.hull, index);
		coordinates: [3]f32 = {point.x, point.y, point.z};
		for value, axis in coordinates
		{
			testing.expect_value(t, storage_test_word(data, 44+4*(axis*v+index)), transmute(u32)value);
		}
	}
	for index: int = 0; index < f; index += 1
	{
		normal: physics.Vector3;
		offset: f32;
		normal, offset = simulation.convex_hull_get_face_plane(&source.hull, index);
		values: [4]f32 = {normal.x, normal.y, normal.z, offset};
		for value, axis in values
		{
			testing.expect_value(t, storage_test_word(data, 44+12*v+4*(axis*f+index)), transmute(u32)value);
		}
	}
	for index: int = 0; index < f; index += 1
	{
		testing.expect_value(t, storage_test_word(data, 44+12*v+16*f+4*index), u32(source.hull.face_start_indices.memory[index]));
	}
	for index: int = 0; index < h; index += 1
	{
		testing.expect_value(t, storage_test_word(data, 44+12*v+20*f+4*index), u32(source.hull.face_vertex_indices.memory[index]));
	}
}

@(test)
prepared_hull_encoding_is_sized_and_pointer_free :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	// borrow an existing explicitly validated cube. never destroy the wrapper
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	source: cooking.Cooked_Hull = {hull=box.hull, center={1.5, -2.5, 4}, owner=&ctx, state=.Ready};
	bytes: int;
	status: physics.Status;
	bytes, status = cooking.prepared_hull_encoded_size(&source);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, bytes, 356);
	data: [356]byte;
	written: int;
	written, status = cooking.prepared_hull_encode(&source, data[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, len(data));
	// published v1 byte-order fixture, independent of host struct layout
	header: [44]byte = {
		0x45, 0x4e, 0x54, 0x48, 0x55, 0x4c, 0x4c, 0,
		1, 0, 0, 0, 0x64, 1, 0, 0, 0, 0, 0, 0,
		8, 0, 0, 0, 6, 0, 0, 0, 24, 0, 0, 0,
		0, 0, 0xc0, 0x3f, 0, 0, 0x20, 0xc0, 0, 0, 0x80, 0x40,
	};
	testing.expect_value(t, storage_test_bytes_match(data[:44], header[:]), 0);
	storage_test_check_record(t, &source, data[:]);
	for index: int = 0; index < 8; index += 1
	{
		expected: u32 = 0xbf80_0000;
		if index & 1 != 0
		{
			expected = 0x3f80_0000;
		}
		testing.expect_value(t, storage_test_word(data[:], 44+4*index), expected);
	}
	testing.expect_value(t, ctx.live_assets, 0);
}

@(test)
prepared_hull_capacity_unaligned_records_and_concatenation :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&source);
	expected: [356]byte;
	written: int;
	written, status = cooking.prepared_hull_encode(&source, expected[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, len(expected));
	backing: [1024]byte;
	for &value in backing
	{
		value = 0xa5;
	}
	sentinel: [1024]byte = backing;
	for capacity: int = 0; capacity < len(expected); capacity += 1
	{
		written, status = cooking.prepared_hull_encode(&source, backing[1:capacity+1]);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, written, 0);
		testing.expect_value(t, storage_test_bytes_match(backing[:], sentinel[:]), 0);
	}
	for alignment: int = 0; alignment < 32; alignment += 1
	{
		backing = sentinel;
		written, status = cooking.prepared_hull_encode(&source, backing[alignment:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, written, len(expected));
		testing.expect_value(t, storage_test_bytes_match(backing[alignment:alignment+written], expected[:]), 0);
		testing.expect_value(t, storage_test_bytes_match(backing[:alignment], sentinel[:alignment]), 0);
		testing.expect_value(t, storage_test_bytes_match(backing[alignment+written:], sentinel[alignment+written:]), 0);
	}
	backing = sentinel;
	for index: int = 0; index < 2; index += 1
	{
		start: int = 1+index*len(expected);
		written, status = cooking.prepared_hull_encode(&source, backing[start:start+len(expected)]);
		testing.expect_value(t, status, physics.Status.Ok);
		storage_test_check_record(t, &source, backing[start:start+written]);
	}
	testing.expect_value(t, backing[0], byte(0xa5));
	testing.expect_value(t, backing[713], byte(0xa5));
}

@(test)
prepared_hull_size_checks_counts_before_access_or_narrowing :: proc (t: ^testing.T)
{
	invalid: [9][3]u64 = {
		{0, 4, 12}, {3, 4, 12}, {4, 3, 12}, {4, 4, 11}, {4, 5, 12},
		{0x8000_0000, 4, 12}, {4, 0x8000_0000, 12}, {4, 4, 0x8000_0000},
		{max(u64), max(u64), max(u64)},
	};
	for counts in invalid
	{
		layout: cooking.Prepared_Hull_Layout;
		status: physics.Status;
		layout, status = cooking.prepared_hull_layout(counts[0], counts[1], counts[2]);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, layout.byte_count, 0);
	}
	layout: cooking.Prepared_Hull_Layout;
	status: physics.Status;
	layout, status = cooking.prepared_hull_layout(65544, 65536, 196608);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, layout.byte_count, 44 + 12*65544 + 20*65536 + 4*196608);
	layout, status = cooking.prepared_hull_layout(0x7fff_ffff, 0x7fff_ffff/3, 0x7fff_ffff);
	when size_of(int) == 8
	{
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, u64(layout.byte_count), u64(44)+12*u64(0x7fff_ffff)+20*u64(0x7fff_ffff/3)+4*u64(0x7fff_ffff));
		testing.expect(t, u64(layout.byte_count) > u64(max(u32)));
	}
	else
	{
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
	}
}

@(test)
prepared_hull_disposed_or_inconsistent_source_leaves_output_untouched :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	source: cooking.Cooked_Hull;
	data: [512]byte;
	for &value in data
	{
		value = 0x6e;
	}
	before: [512]byte = data;
	status: physics.Status;
	written: int;
	written, status = cooking.prepared_hull_encode(nil, data[:]);
	testing.expect_value(t, status, physics.Status.Disposed);
	testing.expect_value(t, written, 0);
	written, status = cooking.prepared_hull_encode(&source, data[:]);
	testing.expect_value(t, status, physics.Status.Disposed);
	testing.expect_value(t, written, 0);
	testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok);
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	for field: int = 0; field < 4; field += 1
	{
		invalid: cooking.Cooked_Hull = source;
		switch field
		{
			case 0:
			invalid.hull.points.length = 0;
			case 1:
			invalid.hull.bounding_planes.length = 2;
			case 2:
			invalid.hull.face_start_indices.length = 20;
			case 3:
			invalid.hull.point_count = max(i32);
		}
		written, status = cooking.prepared_hull_encode(&invalid, data[:]);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, written, 0);
		testing.expect_value(t, storage_test_bytes_match(data[:], before[:]), 0);
	}
	testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	written, status = cooking.prepared_hull_encode(&source, data[:]);
	testing.expect_value(t, status, physics.Status.Disposed);
	testing.expect_value(t, written, 0);
	testing.expect_value(t, storage_test_bytes_match(data[:], before[:]), 0);
}

// one real allocation covers every overlapping destination. no fabricated slice
// extends beyond an object/allocation. prefix and tail permit both overlap orders
Storage_Alias_Fixture :: struct
{
	prefix: [512]byte,
	box: Clip_Test_Box,
	cooked: cooking.Cooked_Hull,
	ctx: cooking.Cooking_Context,
	tail: [1024]byte,
}

@(test)
prepared_hull_rejects_real_source_and_owner_overlap_before_writing :: proc (t: ^testing.T)
{
	fixture: Storage_Alias_Fixture;
	testing.expect_value(t, cooking.cooking_context_init(&fixture.ctx), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&fixture.ctx);
	clip_test_box_init(&fixture.box);
	fixture.cooked = {hull=fixture.box.hull, owner=&fixture.ctx, state=.Ready};
	bytes: []byte = (cast([^]byte)&fixture)[:size_of(Storage_Alias_Fixture)];
	before: []byte = make([]byte, len(bytes));
	defer delete(before);
	intrinsics.mem_copy_non_overlapping(raw_data(before), raw_data(bytes), len(bytes) * size_of((bytes)[0]));
	addresses: [7]rawptr = {&fixture.cooked, &fixture.ctx, &fixture.box.points[0], &fixture.box.planes[0], &fixture.box.starts[0], &fixture.box.indices[0], &fixture.box.points[0]};
	for address, index in addresses
	{
		start: int = int(uintptr(address) - uintptr(raw_data(bytes)));
		if index == 6
		{
			start -= 355;
		}
		written: int;
		status: physics.Status;
		written, status = cooking.prepared_hull_encode(&fixture.cooked, bytes[start:start+356]);
		testing.expect_value(t, status, physics.Status.Invalid_Argument);
		testing.expect_value(t, written, 0);
		testing.expect_value(t, storage_test_bytes_match(bytes, before), 0);
	}
	// use the disjoint prefix, not the native hull header preceding points
	written: int;
	status: physics.Status;
	written, status = cooking.prepared_hull_encode(&fixture.cooked, fixture.prefix[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, 356);
}

@(test)
prepared_hull_native_polygons_preserve_bits_and_ignore_every_tail :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	vertex_tails, face_tails: u32;
	cases: int;
	for sides: int = 3; sides <= 18; sides += 1
	{
		for kind: int = 0; kind < 2; kind += 1
		{
			points: [36]physics.Vector3;
			for index: int = 0; index < sides; index += 1
			{
				angle: f64 = 2 * core_math.PI * f64(index) / f64(sides);
				points[index] = {f32(core_math.cos(angle))+8, -3, f32(core_math.sin(angle))-4};
				points[index+sides] = {points[index].x, -1, points[index].z};
			}
			count: int = 2*sides;
			if kind == 0
			{
				points[sides] = {8, -1, -4};
				count = sides+1;
			}
			source: cooking.Cooked_Hull;
			status: physics.Status;
			source, status = cooking.cook_hull(&ctx, points[:count]);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				continue;
			}
			bytes: int;
			bytes, status = cooking.prepared_hull_encoded_size(&source);
			testing.expect_value(t, status, physics.Status.Ok);
			data: []byte = make([]byte, bytes);
			before: []byte = make([]byte, bytes);
			written: int;
			written, status = cooking.prepared_hull_encode(&source, before);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, written, bytes);
			v, f: int = int(source.hull.point_count), int(source.hull.face_start_indices.length);
			for slot: int = v & 7; slot != 0 && slot < 8; slot += 1
			{
				wide.vector3_wide_write_slot(&source.hull.points.memory[int(source.hull.points.length)-1], slot, {core_math.nan_f32(), core_math.inf_f32(1), core_math.inf_f32(-1)});
			}
			for slot: int = f & 7; slot != 0 && slot < 8; slot += 1
			{
				last: ^simulation.Hull_Bounding_Plane_Bundle = &source.hull.bounding_planes.memory[int(source.hull.bounding_planes.length)-1];
				wide.vector3_wide_write_slot(&last.normal, slot, {core_math.nan_f32(), core_math.inf_f32(1), core_math.inf_f32(-1)});
				last.offset = simd.replace(last.offset, slot, core_math.nan_f32());
			}
			written, status = cooking.prepared_hull_encode(&source, data);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, written, bytes);
			testing.expect_value(t, storage_test_bytes_match(data, before), 0);
			storage_test_check_record(t, &source, data);
			vertex_tails |= u32(1) << uint(v & 7);
			face_tails |= u32(1) << uint(f & 7);
			cases += 1;
			delete(data);
			delete(before);
			testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
		}
	}
	testing.expect_value(t, cases, 32);
	testing.expect_value(t, vertex_tails, u32(255));
	testing.expect_value(t, face_tails, u32(255));
}

@(test)
prepared_hull_full_width_indices_and_ieee_bits_are_not_compacted :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	count: int = 65544;
	points: []wide.Vector3_Wide = make([]wide.Vector3_Wide, count/8);
	defer delete(points);
	points[len(points)-1] = box.points[0];
	patterns: [8]u32 = {0, 0x8000_0000, 1, 0x8000_0001, 0x007f_ffff, 0x807f_ffff, 0x0080_0000, 0x8080_0000};
	for bits, index in patterns
	{
		value: f32 = transmute(f32)bits;
		wide.vector3_wide_write_slot(&points[0], index, {value, value, value});
	}
	for &index in box.indices
	{
		index += i32(count-8);
	}
	box.hull.points = {memory=raw_data(points), length=i32(len(points))};
	box.hull.point_count = i32(count);
	source: cooking.Cooked_Hull = {hull=box.hull, center={transmute(f32)u32(0x8000_0000), transmute(f32)u32(1), core_math.F32_MAX}, owner=&ctx, state=.Ready};
	bytes: int;
	status: physics.Status;
	bytes, status = cooking.prepared_hull_encoded_size(&source);
	testing.expect_value(t, status, physics.Status.Ok);
	data: []byte = make([]byte, bytes);
	defer delete(data);
	written: int;
	written, status = cooking.prepared_hull_encode(&source, data);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, bytes);
	storage_test_check_record(t, &source, data);
	for bits, index in patterns
	{
		for axis: int = 0; axis < 3; axis += 1
		{
			testing.expect_value(t, storage_test_word(data, 44+4*(axis*count+index)), bits);
		}
	}
	testing.expect_value(t, storage_test_word(data, 32), u32(0x8000_0000));
	testing.expect_value(t, storage_test_word(data, 36), u32(1));
	testing.expect_value(t, storage_test_word(data, 40), u32(0x7f7f_ffff));
	for index: int = 0; index < 24; index += 1
	{
		testing.expect(t, storage_test_word(data, 44+12*count+20*6+4*index) >= 65536);
	}
}

Storage_Test_Reader :: struct
{
	source: ^cooking.Cooked_Hull,
	expected: []byte,
	cycles, errors, requests: int,
}

storage_test_reader :: proc (raw: rawptr)
{
	data: ^Storage_Test_Reader = cast(^Storage_Test_Reader)raw;
	backing: [512]byte;
	original, original_temp: mem.Allocator = context.allocator, context.temp_allocator;
	probe: Fracture_Allocation_Probe = {backing=original, fail_at=1};
	context.allocator = {procedure=fracture_test_allocator, data=&probe};
	context.temp_allocator = context.allocator;
	defer
	{
		context.allocator = original;
		context.temp_allocator = original_temp;
	}
	for cycle: int = 0; cycle < 256; cycle += 1
	{
		bytes, written: int;
		status: physics.Status;
		bytes, status = cooking.prepared_hull_encoded_size(data.source);
		if status != .Ok || bytes != len(data.expected)
		{
			data.errors += 1;
			break;
		}
		written, status = cooking.prepared_hull_encode(data.source, backing[:bytes-1]);
		if status != .Capacity_Missing || written != 0
		{
			data.errors += 1;
			break;
		}
		written, status = cooking.prepared_hull_encode(data.source, backing[1:]);
		if status != .Ok || written != bytes || storage_test_bytes_match(backing[1:1+written], data.expected) != 0
		{
			data.errors += 1;
			break;
		}
		data.cycles += 1;
	}
	data.requests = probe.requests;
}

@(test)
prepared_hull_parallel_encoding_borrows_no_context_or_output_state :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	defer
	{
		if ctx.state == .Ready
		{
			cooking.cooking_context_destroy(&ctx);
		}
	}
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 128), physics.Status.Ok);
	source: cooking.Cooked_Hull;
	defer
	{
		if source.state == .Ready
		{
			cooking.cooked_hull_destroy(&source);
		}
	}
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	expected: [356]byte;
	written: int;
	written, status = cooking.prepared_hull_encode(&source, expected[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, len(expected));
	readers: [4]Storage_Test_Reader;
	threads: [4]^thread.Thread;
	started: int;
	defer
	{
		for worker in threads[:started]
		{
			thread.destroy(worker);
		}
	}
	for &reader, index in readers
	{
		reader = {source=&source, expected=expected[:]};
		threads[index] = thread.create_and_start_with_data(&reader, storage_test_reader);
		if threads[index] == nil
		{
			break;
		}
		started += 1;
	}
	for worker in threads[:started]
	{
		thread.join(worker);
	}
	if !testing.expect_value(t, started, len(threads))
	{
		return;
	}
	for reader in readers
	{
		testing.expect_value(t, reader.errors, 0);
		testing.expect_value(t, reader.cycles, 256);
		testing.expect_value(t, reader.requests, 0);
	}
	testing.expect_value(t, ctx.live_assets, 1);
	copy_after: [356]byte;
	written, status = cooking.prepared_hull_encode(&source, copy_after[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, storage_test_bytes_match(copy_after[:], expected[:]), 0);
	testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	testing.expect_value(t, storage_test_bytes_match(copy_after[:], expected[:]), 0);
}

@(test)
prepared_hull_recipe_and_cut_outputs_use_the_same_record :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	recipe: cooking.Cooked_Fracture_Recipe;
	report: cooking.Fracture_Recipe_Report;
	recipe, report = recipe_bond_test_build(&ctx);
	if !testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	defer cooking.cooked_fracture_recipe_destroy(&recipe);
	assets_before: int = ctx.live_assets;
	for node in recipe.nodes
	{
		wrapper: cooking.Cooked_Hull = {hull=node.hull^, owner=&ctx, state=.Ready};
		bytes: int;
		status: physics.Status;
		bytes, status = cooking.prepared_hull_encoded_size(&wrapper);
		testing.expect_value(t, status, physics.Status.Ok);
		data: []byte = make([]byte, bytes);
		written: int;
		written, status = cooking.prepared_hull_encode(&wrapper, data);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, written, bytes);
		storage_test_check_record(t, &wrapper, data);
		delete(data);
	}
	testing.expect_value(t, ctx.live_assets, assets_before);
}


storage_decode_limits :: proc "contextless" () -> cooking.Prepared_Hull_Decode_Limits
{
	return {points=100000, faces=10000, indices=200000,
		record_bytes=1 << 27, live_span_bytes=1 << 27, work=500_000_000};
}

storage_test_put_word :: proc "contextless" (data: []byte, offset: int, value: u32)
{
	for index: int = 0; index < 4; index += 1
	{
		data[offset + index] = byte(value >> uint(8 * index));
	}
}

storage_decode_record :: proc (t: ^testing.T, source: ^cooking.Cooked_Hull) -> []byte
{
	bytes: int;
	status: physics.Status;
	bytes, status = cooking.prepared_hull_encoded_size(source);
	testing.expect_value(t, status, physics.Status.Ok);
	data: []byte = make([]byte, bytes);
	written: int;
	written, status = cooking.prepared_hull_encode(source, data);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, bytes);
	return data;
}

storage_decode_check_exact :: proc (t: ^testing.T, source: ^cooking.Cooked_Hull, ctx: ^cooking.Cooking_Context)
{
	data: []byte = storage_decode_record(t, source);
	defer delete(data);
	before: int = ctx.live_assets;
	decoded: cooking.Cooked_Hull;
	consumed: int;
	status: cooking.Prepared_Hull_Decode_Status;
	decoded, consumed, status = cooking.prepared_hull_decode(ctx, data, storage_decode_limits());
	if !testing.expectf(t, status == .Ok, "V=%d F=%d decode=%v", source.hull.point_count, source.hull.face_start_indices.length, status)
	{
		return;
	}
	defer cooking.cooked_hull_destroy(&decoded);
	testing.expect_value(t, consumed, len(data));
	testing.expect_value(t, ctx.live_assets, before + 1);
	testing.expect(t, source.hull.points.memory != decoded.hull.points.memory);
	testing.expect(t, source.hull.face_vertex_indices.memory != decoded.hull.face_vertex_indices.memory);
	roundtrip: []byte = storage_decode_record(t, &decoded);
	defer delete(roundtrip);
	testing.expect_value(t, storage_test_bytes_match(data, roundtrip), 0);
	storage_test_check_record(t, &decoded, data);
	for index: int = int(decoded.hull.point_count); index < int(decoded.hull.points.length) * 8; index += 1
	{
		p: physics.Vector3 = simulation.convex_hull_get_point(&decoded.hull, index);
		first: physics.Vector3 = simulation.convex_hull_get_point(&decoded.hull, 0);
		testing.expect_value(t, transmute(u32)p.x, transmute(u32)first.x);
		testing.expect_value(t, transmute(u32)p.y, transmute(u32)first.y);
		testing.expect_value(t, transmute(u32)p.z, transmute(u32)first.z);
	}
	for index: int = int(decoded.hull.face_start_indices.length); index < int(decoded.hull.bounding_planes.length) * 8; index += 1
	{
		n: math.Vector3;
		d: f32;
		n, d = simulation.convex_hull_get_face_plane(&decoded.hull, index);
		testing.expect_value(t, n, physics.Vector3{});
		testing.expect_value(t, d, -f32(core_math.F32_MAX));
	}
	// runtime support is checked against an independent f64 maximum over source
	// vertices, not another SIMD implementation or the decoder's validation
	for index: int = 0; index < 41; index += 1
	{
		d: physics.Vector3 = {f32(core_math.sin(f64(index) * 0.7)), f32(core_math.cos(f64(index) * 1.1)), f32(core_math.sin(f64(index) * 0.3))};
		best: f64 = -core_math.F64_MAX;
		for vertex: int = 0; vertex < int(source.hull.point_count); vertex += 1
		{
			p: physics.Vector3 = simulation.convex_hull_get_point(&source.hull, vertex);
			best = max(best, f64(d.x)*f64(p.x) + f64(d.y)*f64(p.y) + f64(d.z)*f64(p.z));
		}
		p: math.Vector3;
		support_status: simulation.Physics_Status;
		p, support_status = simulation.convex_hull_support(&decoded.hull, d);
		testing.expect_value(t, support_status, physics.Status.Ok);
		actual: f64 = f64(d.x)*f64(p.x) + f64(d.y)*f64(p.y) + f64(d.z)*f64(p.z);
		testing.expect(t, abs(actual - best) <= 1e-6 * max(1, abs(best)));
	}
}

@(test)
prepared_hull_roundtrip_and_malformed_records :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	source: cooking.Cooked_Hull = {hull=box.hull, center={1.5, -2.5, 4}, owner=&ctx, state=.Ready};
	data: []byte = storage_decode_record(t, &source);
	defer delete(data);
	storage_decode_check_exact(t, &source, &ctx);
	for length: int = 0; length < len(data); length += 1
	{
		decoded: cooking.Cooked_Hull;
		consumed: int;
		status: cooking.Prepared_Hull_Decode_Status;
		decoded, consumed, status = cooking.prepared_hull_decode(&ctx, data[:length], storage_decode_limits());
		testing.expectf(t, status == .Truncated, "length=%d status=%v", length, status);
		testing.expect_value(t, consumed, 0);
		testing.expect_value(t, decoded.state, cooking.Cooked_Asset_State.Empty);
		testing.expect_value(t, ctx.live_assets, 0);
	}
	backing: [800]byte;
	for alignment: int = 0; alignment < 32; alignment += 1
	{
		for &value in backing
		{
			value = 0xa5;
		}
		intrinsics.mem_copy_non_overlapping(raw_data(backing[alignment:]), raw_data(data), len(data) * size_of((data)[0]));
		intrinsics.mem_copy_non_overlapping(raw_data(backing[alignment + len(data):]), raw_data(data), len(data) * size_of((data)[0]));
		before: [800]byte = backing;
		for record: int = 0; record < 2; record += 1
		{
			decoded: cooking.Cooked_Hull;
			consumed: int;
			status: cooking.Prepared_Hull_Decode_Status;
			decoded, consumed, status = cooking.prepared_hull_decode(&ctx, backing[alignment + record * len(data):], storage_decode_limits());
			testing.expect_value(t, status, cooking.Prepared_Hull_Decode_Status.Ok);
			testing.expect_value(t, consumed, len(data));
			if status == .Ok
			{
				storage_test_check_record(t, &decoded, data);
				testing.expect_value(t, cooking.cooking_context_clear(&ctx), physics.Status.Shape_In_Use);
				testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
			}
		}
		testing.expect_value(t, backing, before);
	}
}

@(test)
prepared_hull_decoder_rejects_headers_before_allocation :: proc (t: ^testing.T)
{
	probe: Fracture_Allocation_Probe = {backing=context.allocator};
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, {procedure=fracture_test_allocator, data=&probe}, 128), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	source: cooking.Cooked_Hull = {hull=box.hull, owner=&ctx, state=.Ready};
	original: [356]byte;
	status: physics.Status;
	_, status = cooking.prepared_hull_encode(&source, original[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	for reuse: int = 0; reuse < 2; reuse += 1
	{
		legacy: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init(&legacy, 128), physics.Status.Ok);
		if reuse != 0
		{
			prior: cooking.Cooked_Hull;
			prior, status = recipe_test_box(&legacy);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, cooking.cooked_hull_destroy(&prior), physics.Status.Ok);
		}
		before: memory.Buffer_Pool = legacy.pool;
		allocated: u64 = memory.buffer_pool_total_allocated_byte_count(&legacy.pool);
		decoded: cooking.Cooked_Hull;
		consumed: int;
		result: cooking.Prepared_Hull_Decode_Status;
		decoded, consumed, result = cooking.prepared_hull_decode(&legacy, original[:], storage_decode_limits());
		testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Invalid_Context);
		testing.expect_value(t, decoded.state, cooking.Cooked_Asset_State.Empty);
		testing.expect_value(t, decoded.owner, nil);
		testing.expect_value(t, consumed, 0);
		testing.expect_value(t, legacy.live_assets, 0);
		testing.expect_value(t, legacy.pool, before);
		testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&legacy.pool), allocated);
		testing.expect_value(t, cooking.cooking_context_destroy(&legacy), physics.Status.Ok);
	}
	probe.requests = 0;
	probe.fail_at = 1;
	for mutation: int = 0; mutation < 15; mutation += 1
	{
		data: [356]byte = original;
		expected: cooking.Prepared_Hull_Decode_Status = .Invalid_Record;
		switch mutation
		{
			case 0:
			data[0] = 0;
			expected = .Bad_Magic;
			case 1:
			storage_test_put_word(data[:], 8, 0);
			expected = .Unsupported_Version;
			case 2:
			storage_test_put_word(data[:], 8, max(u32));
			expected = .Unsupported_Version;
			case 3:
			storage_test_put_word(data[:], 16, 1);
			case 4:
			storage_test_put_word(data[:], 12, 355);
			case 5:
			storage_test_put_word(data[:], 20, 3);
			case 6:
			storage_test_put_word(data[:], 24, 3);
			case 7:
			storage_test_put_word(data[:], 28, 23);
			case 8:
			storage_test_put_word(data[:], 20, 0x8000_0000);
			case 9:
			storage_test_put_word(data[:], 24, 0xffff_ffff);
			case 10:
			storage_test_put_word(data[:], 28, 0xffff_ffff);
			case 11:
			storage_test_put_word(data[:], 236, 1);
			case 12:
			storage_test_put_word(data[:], 240, 2);
			case 13:
			storage_test_put_word(data[:], 244, 0x8000_0000);
			case 14:
			storage_test_put_word(data[:], 32, 0x7fc0_0000);
			expected = .Invalid_Geometry;
		}
		decoded: cooking.Cooked_Hull;
		consumed: int;
		result: cooking.Prepared_Hull_Decode_Status;
		decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data[:], storage_decode_limits());
		testing.expectf(t, result == expected, "mutation=%d got=%v expected=%v", mutation, result, expected);
		testing.expect_value(t, consumed, 0);
		testing.expect_value(t, decoded.state, cooking.Cooked_Asset_State.Empty);
	}
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
}

@(test)
prepared_hull_decoder_exact_limits_and_work_precede_native_allocations :: proc (t: ^testing.T)
{
	probe: Fracture_Allocation_Probe = {backing=context.allocator};
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, {procedure=fracture_test_allocator, data=&probe}, 128), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	source: cooking.Cooked_Hull = {hull=box.hull, owner=&ctx, state=.Ready};
	data: [356]byte;
	status: physics.Status;
	_, status = cooking.prepared_hull_encode(&source, data[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	// independently derived cube spans: 128+128+32+128+1024. scratch is
	// 20H + 4(2V+2H+2F) + 24V = 976 bytes, rounded to 1024
	limits: cooking.Prepared_Hull_Decode_Limits = {points=8, faces=6, indices=24,
		record_bytes=356, live_span_bytes=1440, work=4640};
	probe.requests = 0;
	probe.fail_at = 1;
	for field: int = 0; field < 6; field += 1
	{
		bad: cooking.Prepared_Hull_Decode_Limits = limits;
		switch field
		{
			case 0: bad.points -= 1;
			case 1: bad.faces -= 1;
			case 2: bad.indices -= 1;
			case 3: bad.record_bytes -= 1;
			case 4: bad.live_span_bytes -= 1;
			case 5: bad.work -= 1;
		}
		decoded: cooking.Cooked_Hull;
		consumed: int;
		result: cooking.Prepared_Hull_Decode_Status;
		decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data[:], bad);
		testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Budget_Exceeded);
		testing.expect_value(t, consumed, 0);
		testing.expect_value(t, decoded.state, cooking.Cooked_Asset_State.Empty);
	}
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
	decoded: cooking.Cooked_Hull;
	consumed: int;
	result: cooking.Prepared_Hull_Decode_Status;
	decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data[:], limits);
	testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Ok);
	testing.expect_value(t, consumed, 356);
	if result == .Ok
	{
		testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
	}
	_, _, result = cooking.prepared_hull_decode(nil, data[:], limits);
	testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Invalid_Context);
	_, _, result = cooking.prepared_hull_decode(&ctx, data[:], {});
	testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Invalid_Argument);
}

@(test)
prepared_hull_decoder_rejects_corrupt_planes_rings_and_numeric_overflow :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	source: cooking.Cooked_Hull = {hull=box.hull, owner=&ctx, state=.Ready};
	original: [356]byte;
	status: physics.Status;
	_, status = cooking.prepared_hull_encode(&source, original[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	for mutation: int = 0; mutation < 15; mutation += 1
	{
		data: [356]byte = original;
		switch mutation
		{
			case 0: storage_test_put_word(data[:], 44, 0x7fc0_0000);
			case 1: storage_test_put_word(data[:], 76, 0x7f80_0000);
			case 2: storage_test_put_word(data[:], 140, 0x7f80_0000);
			case 3: storage_test_put_word(data[:], 140, transmute(u32)f32(-2));
			case 4: storage_test_put_word(data[:], 212, 0x7fc0_0000);
			case 5: storage_test_put_word(data[:], 212, transmute(u32)f32(0.5));
			case 6: storage_test_put_word(data[:], 260, 0xffff_ffff);
			case 7: storage_test_put_word(data[:], 260, 8);
			case 8: storage_test_put_word(data[:], 264, 0);
			case 9: storage_test_put_word(data[:], 268, 0);
			case 10:
			storage_test_put_word(data[:], 264, 6);
			storage_test_put_word(data[:], 268, 4);
			case 11:
			// duplicate one face, omitting another. cardinalities still fit
			intrinsics.mem_copy_non_overlapping(raw_data(data[276:292]), raw_data(data[260:276]), len(data[260:276]) * size_of((data[260:276])[0]));
			case 12:
			for axis: int = 0; axis < 3; axis += 1
			{
				storage_test_put_word(data[:], 44 + 4 * (axis * 8 + 7), transmute(u32)f32(0.25));
			}
			case 13:
			// finite coordinates overflow native squared radii/inertia
			for index: int = 0; index < 24; index += 1
			{
				value: f32 = transmute(f32)storage_test_word(data[:], 44 + 4 * index);
				storage_test_put_word(data[:], 44 + 4 * index, transmute(u32)(value * 1e30));
			}
			for face: int = 0; face < 6; face += 1
			{
				storage_test_put_word(data[:], 212 + 4 * face, transmute(u32)f32(1e30));
			}
			case 14:
			// a translated solid is not COM-local. metadata cannot excuse it
			for index: int = 0; index < 8; index += 1
			{
				value: f32 = transmute(f32)storage_test_word(data[:], 44 + 4 * index);
				storage_test_put_word(data[:], 44 + 4 * index, transmute(u32)(value + 0.25));
			}
			storage_test_put_word(data[:], 212, transmute(u32)f32(0.75));
			storage_test_put_word(data[:], 216, transmute(u32)f32(1.25));
		}
		decoded: cooking.Cooked_Hull;
		consumed: int;
		result: cooking.Prepared_Hull_Decode_Status;
		decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data[:], storage_decode_limits());
		testing.expectf(t, result == .Invalid_Geometry, "geometry mutation=%d status=%v", mutation, result);
		testing.expect_value(t, consumed, 0);
		testing.expect_value(t, decoded.state, cooking.Cooked_Asset_State.Empty);
		testing.expect_value(t, ctx.live_assets, 0);
		if result == .Ok
		{
			_ = cooking.cooked_hull_destroy(&decoded);
		}
	}
}

@(test)
prepared_hull_decoder_exhaustive_single_bit_mutations_remain_bounded :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	source: cooking.Cooked_Hull = {hull=box.hull, owner=&ctx, state=.Ready};
	original: [356]byte;
	status: physics.Status;
	_, status = cooking.prepared_hull_encode(&source, original[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	accepted, rejected: int;
	for offset: int = 0; offset < len(original); offset += 1
	{
		for bit: uint = 0; bit < 8; bit += 1
		{
			data: [356]byte = original;
			data[offset] ~= byte(1) << bit;
			decoded: cooking.Cooked_Hull;
			consumed: int;
			result: cooking.Prepared_Hull_Decode_Status;
			decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data[:], storage_decode_limits());
			if result == .Ok
			{
				accepted += 1;
				testing.expect_value(t, consumed, len(original));
				check: [356]byte;
				native_status: physics.Status;
				_, native_status = cooking.prepared_hull_encode(&decoded, check[:]);
				testing.expect_value(t, native_status, physics.Status.Ok);
				testing.expect_value(t, data, check);
				testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
			}
			else
			{
				rejected += 1;
				testing.expect_value(t, consumed, 0);
				testing.expect_value(t, decoded.state, cooking.Cooked_Asset_State.Empty);
			}
			testing.expect_value(t, ctx.live_assets, 0);
		}
	}
	testing.expect_value(t, accepted + rejected, 2848);
	testing.expect(t, accepted > 0 && rejected > 0);
}

@(test)
prepared_hull_decoder_full_width_ids_support_only_points_and_exact_bits :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	count: int = 65547;
	base: int = count - 8;
	points: []wide.Vector3_Wide = make([]wide.Vector3_Wide, (count + 7) / 8);
	defer delete(points);
	for index: int = 0; index < 8; index += 1
	{
		point: physics.Vector3 = simulation.convex_hull_get_point(&box.hull, index);
		wide.vector3_wide_write_slot(&points[(base + index) / 8], (base + index) % 8, point);
	}
	patterns: [6]u32 = {0, 0x8000_0000, 1, 0x8000_0001, 0x0080_0000, 0x8080_0000};
	for bits, index in patterns
	{
		value: f32 = transmute(f32)bits;
		wide.vector3_wide_write_slot(&points[index / 8], index % 8, {value, value, value});
	}
	for &index in box.indices
	{
		index += i32(base);
	}
	box.hull.points = {memory=raw_data(points), length=i32(len(points))};
	box.hull.point_count = i32(count);
	source: cooking.Cooked_Hull = {hull=box.hull,
		center={transmute(f32)u32(0x8000_0000), transmute(f32)u32(1), core_math.F32_MAX}, owner=&ctx, state=.Ready};
	storage_decode_check_exact(t, &source, &ctx);
}

@(test)
prepared_hull_decoder_owns_bytes_native_arrays_and_world_imports :: proc (t: ^testing.T)
{
	ctx, loaded_ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&loaded_ctx, context.allocator), physics.Status.Ok);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	bytes: []byte = storage_decode_record(t, &source);
	decoded: cooking.Cooked_Hull;
	consumed: int;
	result: cooking.Prepared_Hull_Decode_Status;
	decoded, consumed, result = cooking.prepared_hull_decode(&loaded_ctx, bytes, storage_decode_limits());
	testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Ok);
	testing.expect_value(t, consumed, len(bytes));
	for &value in bytes
	{
		value = 0x55;
	}
	delete(bytes);
	testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, cooking_world_description()), physics.Status.Ok);
	defer physics.world_destroy(&world);
	handle: physics.Shape_Handle;
	handle, status = cooking.cooked_hull_import(&world, &decoded);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&loaded_ctx), physics.Status.Ok);
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_registered_inertia(&world, handle, 1);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, abs(inertia.inverse_inertia_tensor.xx - 1.5) < 1e-6);
	testing.expect(t, abs(inertia.inverse_inertia_tensor.yy - 1.5) < 1e-6);
	testing.expect(t, abs(inertia.inverse_inertia_tensor.zz - 1.5) < 1e-6);
	bounds: physics.Shape_Bounds;
	bounds, status = physics.shape_bounds(&world, handle, {0, 0, 0, 1});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, bounds.min, physics.Vector3{-1, -1, -1});
	testing.expect_value(t, bounds.max, physics.Vector3{1, 1, 1});
	testing.expect_value(t, physics.shape_remove(&world, handle), physics.Status.Ok);
}

@(test)
prepared_hull_decoder_every_allocation_failure_unwinds_and_retries :: proc (t: ^testing.T)
{
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	encoding_ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&encoding_ctx), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&encoding_ctx);
	source: cooking.Cooked_Hull = {hull=box.hull, owner=&encoding_ctx, state=.Ready};
	data: []byte = storage_decode_record(t, &source);
	defer delete(data);
	limit: int;
	for failure: int = 0; failure <= limit; failure += 1
	{
		tracking: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracking, context.allocator);
		probe: Fracture_Allocation_Probe = {backing=mem.tracking_allocator(&tracking)};
		ctx: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, {procedure=fracture_test_allocator, data=&probe}, 128, 1), physics.Status.Ok);
		probe.requests = 0;
		probe.fail_at = failure;
		decoded: cooking.Cooked_Hull;
		consumed: int;
		result: cooking.Prepared_Hull_Decode_Status;
		decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data, storage_decode_limits());
		if failure == 0
		{
			testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Ok);
			limit = probe.requests;
			testing.expect(t, limit > 0);
			testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
		}
		else
		{
			testing.expectf(t, result == .Allocation_Failed, "fail=%d status=%v", failure, result);
			testing.expect_value(t, consumed, 0);
			testing.expect_value(t, decoded.state, cooking.Cooked_Asset_State.Empty);
			testing.expect_value(t, ctx.live_assets, 0);
			for power: int = 0; power <= memory.MAXIMUM_SPAN_SIZE_POWER; power += 1
			{
				testing.expect_value(t, ctx.pool.pools[power].free_count, ctx.pool.pools[power].next_slot);
			}
			probe.fail_at = 0;
			decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data, storage_decode_limits());
			testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Ok);
			testing.expect_value(t, consumed, len(data));
			testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
		}
		probe.requests = 0;
		probe.fail_at = 1;
		for repeat: int = 0; repeat < 32; repeat += 1
		{
			decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data, storage_decode_limits());
			if !testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Ok)
			{
				break;
			}
			testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
			data[260] = 255;
			decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data, storage_decode_limits());
			testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Invalid_Geometry);
			testing.expect_value(t, ctx.live_assets, 0);
			data[260] = 0;
		}
		testing.expect_value(t, probe.requests, 0);
		probe.fail_at = 0;
		testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
		testing.expect_value(t, len(tracking.allocation_map), 0);
		testing.expect_value(t, len(tracking.bad_free_array), 0);
		mem.tracking_allocator_destroy(&tracking);
	}
}

storage_decode_check_mass :: proc (t: ^testing.T, hull: ^simulation.Convex_Hull)
{
	vertices: []cooking.Convex_Clip_Vertex = make([]cooking.Convex_Clip_Vertex, int(hull.point_count));
	faces: []cooking.Convex_Clip_Face = make([]cooking.Convex_Clip_Face, int(hull.face_start_indices.length));
	defer delete(vertices);
	defer delete(faces);
	for &vertex, index in vertices
	{
		vertex.position = simulation.convex_hull_get_point(hull, index);
	}
	for &face, index in faces
	{
		face.start = hull.face_start_indices.memory[index];
		end: i32 = hull.face_vertex_indices.length;
		if index + 1 < len(faces)
		{
			end = hull.face_start_indices.memory[index + 1];
		}
		face.count = end - face.start;
	}
	polytope: cooking.Convex_Clip_Polytope = {
		vertices=vertices, faces=faces, indices=hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)],
	};
	volume: f64;
	center: [3]f64;
	tensor: [3][3]f64;
	volume, center, tensor = fracture_test_mass_oracle(polytope, 1, {});
	testing.expect(t, volume > 0);
	inertia: simulation.Body_Inertia;
	status: simulation.Physics_Status;
	inertia, status = simulation.convex_hull_inertia(hull, 1);
	testing.expect_value(t, status, physics.Status.Ok);
	i: physics.Symmetric3x3 = inertia.inverse_inertia_tensor;
	inverse: [3][3]f64 = {{f64(i.xx), f64(i.yx), f64(i.zx)}, {f64(i.yx), f64(i.yy), f64(i.zy)}, {f64(i.zx), f64(i.zy), f64(i.zz)}};
	for row: int = 0; row < 3; row += 1
	{
		for column: int = 0; column < 3; column += 1
		{
			actual: f64 = tensor[row][0] * inverse[0][column] + tensor[row][1] * inverse[1][column] + tensor[row][2] * inverse[2][column];
			expected: f64 = 0;
			if row == column
			{
				expected = 1;
			}
			testing.expect(t, abs(actual - expected) <= 2e-4);
		}
	}
	bounds: simulation.Shape_Bounds = simulation.convex_hull_bounds(hull, {0, 0, 0, 1});
	extent: [3]f64 = {f64(bounds.max.x) - f64(bounds.min.x), f64(bounds.max.y) - f64(bounds.min.y), f64(bounds.max.z) - f64(bounds.min.z)};
	for axis: int = 0; axis < 3; axis += 1
	{
		testing.expect(t, abs(center[axis]) <= 16 * core_math.F32_EPSILON * extent[axis]);
	}
}

@(test)
prepared_hull_decoder_prisms_pyramids_all_tails_and_independent_mass :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	mask: u32;
	completed: int;
	for sides: int = 3; sides <= 18; sides += 1
	{
		for shape: int = 0; shape < 2; shape += 1
		{
			for scale in ([3]f32{0.1, 1, 8})
			{
				points: [36]physics.Vector3;
				for index: int = 0; index < sides; index += 1
				{
					angle: f64 = 2 * core_math.PI * f64(index) / f64(sides);
					points[index] = {f32(core_math.cos(angle)) * scale + 3, -scale - 2, f32(core_math.sin(angle)) * scale + 5};
					points[index + sides] = {points[index].x, scale - 2, points[index].z};
				}
				count: int = sides * 2;
				if shape == 0
				{
					points[sides] = {3, scale - 2, 5};
					count = sides + 1;
				}
				source: cooking.Cooked_Hull;
				native_status: physics.Status;
				source, native_status = cooking.cook_hull(&ctx, points[:count]);
				if !testing.expect_value(t, native_status, physics.Status.Ok)
				{
					continue;
				}
				storage_decode_check_exact(t, &source, &ctx);
				bytes: []byte = storage_decode_record(t, &source);
				decoded: cooking.Cooked_Hull;
				consumed: int;
				result: cooking.Prepared_Hull_Decode_Status;
				decoded, consumed, result = cooking.prepared_hull_decode(&ctx, bytes, storage_decode_limits());
				if testing.expectf(t, result == .Ok, "sides=%d shape=%d scale=%g decode=%v", sides, shape, scale, result)
				{
					testing.expect_value(t, consumed, len(bytes));
					storage_decode_check_mass(t, &decoded.hull);
					mask |= u32(1) << uint(decoded.hull.point_count & 7);
					completed += 1;
					testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
				}
				delete(bytes);
				testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
			}
		}
	}
	testing.expect_value(t, completed, 96);
	testing.expect_value(t, mask, u32(255));
}

@(test)
prepared_hull_decoder_recipes_rotated_cuts_and_collinear_rings :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	recipe: cooking.Cooked_Fracture_Recipe;
	report: cooking.Fracture_Recipe_Report;
	recipe, report = recipe_bond_test_build(&ctx);
	if !testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	for node in recipe.nodes
	{
		wrapper: cooking.Cooked_Hull = {hull=node.hull^, owner=&ctx, state=.Ready};
		storage_decode_check_exact(t, &wrapper, &ctx);
	}
	testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
	completed: int;
	for sample: int = 0; sample < 48; sample += 1
	{
		fixture: Clip_Halves_Test_Fixture;
		clip_test_box_init(&fixture.box, {1, 0.7, 1.3});
		a: f64 = 0.071 * f64(sample);
		b: f64 = 0.137 * f64(sample);
		ca, sa: f64 = core_math.cos(a), core_math.sin(a);
		cb, sb: f64 = core_math.cos(b), core_math.sin(b);
		for vertex: int = 0; vertex < 8; vertex += 1
		{
			p: physics.Vector3 = wide.vector3_wide_read_slot(fixture.box.points[0], vertex);
			x: f64 = ca * f64(p.x) - sa * f64(p.y);
			y: f64 = sa * f64(p.x) + ca * f64(p.y);
			q: physics.Vector3 = {f32(cb*x + sb*f64(p.z) + 3), f32(y - 2), f32(-sb*x + cb*f64(p.z) + 5)};
			wide.vector3_wide_write_slot(&fixture.box.points[0], vertex, q);
		}
		fixture.topology, _ = cooking.convex_clip_topology_prepare(&fixture.box.hull, fixture.topology_backing[:]);
		fixture.cut_workspace, _ = cooking.convex_clip_workspace_bind(fixture.cut_backing[:], 8, 12, 12);
		fixture.halves_workspace, _ = cooking.convex_clip_halves_bind(fixture.halves_backing[:], 20, 7, 80);
		n: physics.Vector3 = {0.231, 0.713, -0.351};
		plane: cooking.Convex_Clip_Plane = {normal=n, offset=f64(n.x)*3 - f64(n.y)*2 + f64(n.z)*5 + 0.07};
		halves: cooking.Convex_Clip_Halves;
		clip_status: cooking.Convex_Clip_Status;
		halves, clip_status = fracture_test_prepare(&fixture, plane);
		if !testing.expect_value(t, clip_status, cooking.Convex_Clip_Status.Ok)
		{
			continue;
		}
		cut: cooking.Cooked_Cut;
		native_status: physics.Status;
		cut, native_status = cooking.cook_convex_cut(&ctx, &halves, 11);
		if !testing.expect_value(t, native_status, physics.Status.Ok)
		{
			continue;
		}
		for half in ([2]^cooking.Cooked_Hull{&cut.front.cooked, &cut.back.cooked})
		{
			storage_decode_check_exact(t, half, &ctx);
			bytes: []byte = storage_decode_record(t, half);
			decoded: cooking.Cooked_Hull;
			result: cooking.Prepared_Hull_Decode_Status;
			decoded, _, result = cooking.prepared_hull_decode(&ctx, bytes, storage_decode_limits());
			if testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Ok)
			{
				storage_decode_check_mass(t, &decoded.hull);
				testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
				completed += 1;
			}
			delete(bytes);
		}
		testing.expect_value(t, cooking.cooked_cut_destroy(&cut), physics.Status.Ok);
	}
	testing.expect_value(t, completed, 96);
}

@(test)
prepared_hull_decoder_rejects_disconnected_coincident_closed_shells :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	points: [2]wide.Vector3_Wide = {box.points[0], box.points[0]};
	planes: [2]simulation.Hull_Bounding_Plane_Bundle;
	starts: [12]i32;
	indices: [48]i32;
	for face: int = 0; face < 12; face += 1
	{
		starts[face] = i32(face * 4);
		n: math.Vector3;
		d: f32;
		n, d = simulation.convex_hull_get_face_plane(&box.hull, face % 6);
		wide.vector3_wide_write_slot(&planes[face / 8].normal, face % 8, n);
		planes[face / 8].offset = simd.replace(planes[face / 8].offset, face % 8, d);
	}
	for index: int = 0; index < 48; index += 1
	{
		indices[index] = box.indices[index % 24] + i32((index / 24) * 8);
	}
	source: cooking.Cooked_Hull = {owner=&ctx, state=.Ready, hull={
		points={memory=raw_data(points[:]), length=2}, bounding_planes={memory=raw_data(planes[:]), length=2},
		face_start_indices={memory=raw_data(starts[:]), length=12}, face_vertex_indices={memory=raw_data(indices[:]), length=48}, point_count=16,
	}};
	data: []byte = storage_decode_record(t, &source);
	defer delete(data);
	decoded: cooking.Cooked_Hull;
	consumed: int;
	result: cooking.Prepared_Hull_Decode_Status;
	decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data, storage_decode_limits());
	testing.expect_value(t, result, cooking.Prepared_Hull_Decode_Status.Invalid_Geometry);
	testing.expect_value(t, consumed, 0);
	testing.expect_value(t, decoded.state, cooking.Cooked_Asset_State.Empty);
	testing.expect_value(t, ctx.live_assets, 0);
}

Storage_Decode_Reader :: struct
{
	data: []byte,
	cycles, errors, requests: int,
}

storage_decode_reader :: proc (raw: rawptr)
{
	reader: ^Storage_Decode_Reader = cast(^Storage_Decode_Reader)raw;
	probe: Fracture_Allocation_Probe = {backing=context.allocator};
	ctx: cooking.Cooking_Context;
	if cooking.cooking_context_init_with_allocator(&ctx, {procedure=fracture_test_allocator, data=&probe}, 128) != .Ok
	{
		reader.errors += 1;
		return;
	}
	defer cooking.cooking_context_destroy(&ctx);
	for cycle: int = 0; cycle < 257; cycle += 1
	{
		decoded: cooking.Cooked_Hull;
		consumed: int;
		result: cooking.Prepared_Hull_Decode_Status;
		decoded, consumed, result = cooking.prepared_hull_decode(&ctx, reader.data, storage_decode_limits());
		if result != .Ok || consumed != len(reader.data)
		{
			reader.errors += 1;
			if decoded.state == .Ready
			{
				if cooking.cooked_hull_destroy(&decoded) != .Ok
				{
					reader.errors += 1;
				}
			}
			break;
		}
		check: [356]byte;
		status: physics.Status;
		_, status = cooking.prepared_hull_encode(&decoded, check[:]);
		if status != .Ok || storage_test_bytes_match(check[:], reader.data) != 0
		{
			reader.errors += 1;
		}
		if cooking.cooked_hull_destroy(&decoded) != .Ok
		{
			reader.errors += 1;
			break;
		}
		if cycle == 0
		{
			probe.requests = 0;
			probe.fail_at = 1;
		}
		else
		{
			reader.cycles += 1;
		}
	}
	reader.requests = probe.requests;
	probe.fail_at = 0;
}

@(test)
prepared_hull_decoder_independent_workers_share_immutable_bytes :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	source: cooking.Cooked_Hull = {hull=box.hull, owner=&ctx, state=.Ready};
	data: []byte = storage_decode_record(t, &source);
	defer delete(data);
	readers: [4]Storage_Decode_Reader;
	threads: [4]^thread.Thread;
	started: int;
	defer
	{
		for worker in threads[:started]
		{
			thread.destroy(worker);
		}
	}
	for &reader, index in readers
	{
		reader.data = data;
		threads[index] = thread.create_and_start_with_data(&reader, storage_decode_reader);
		if threads[index] == nil
		{
			break;
		}
		started += 1;
	}
	for worker in threads[:started]
	{
		thread.join(worker);
	}
	if !testing.expect_value(t, started, len(threads))
	{
		return;
	}
	for reader in readers
	{
		testing.expect_value(t, reader.errors, 0);
		testing.expect_value(t, reader.requests, 0);
		testing.expect_value(t, reader.cycles, 256);
	}
	testing.expect_value(t, ctx.live_assets, 0);
}

@(test)
prepared_hull_decoder_collinear_face_prefixes_and_surface_clouds :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	points: [2]wide.Vector3_Wide;
	points[0] = box.points[0];
	wide.vector3_wide_write_slot(&points[1], 0, {-1, -1, 0});
	starts: [6]i32;
	indices: [26]i32;
	written: int;
	for face: int = 0; face < 6; face += 1
	{
		starts[face] = i32(written);
		for index: int = 0; index < 4; index += 1
		{
			a: i32 = box.indices[face * 4 + index];
			b: i32 = box.indices[face * 4 + ((index + 1) & 3)];
			indices[written] = a;
			written += 1;
			if (a == 0 && b == 4) || (a == 4 && b == 0)
			{
				indices[written] = 8;
				written += 1;
			}
		}
	}
	box.hull.points = {memory=raw_data(points[:]), length=2};
	box.hull.point_count = 9;
	box.hull.face_start_indices = {memory=raw_data(starts[:]), length=6};
	box.hull.face_vertex_indices = {memory=raw_data(indices[:]), length=26};
	wrapper: cooking.Cooked_Hull = {hull=box.hull, owner=&ctx, state=.Ready};
	// the first three vertices of one ring are collinear. loading must not
	// regenerate the plane with convex_hull_create or reorder that ring
	storage_decode_check_exact(t, &wrapper, &ctx);
	counts: [7]int = {8, 12, 32, 64, 128, 256, 512};
	completed: int;
	for count in counts
	{
		cloud: []physics.Vector3 = make([]physics.Vector3, count);
		for scale in ([3]f32{0.125, 1, 16})
		{
			for index: int = 0; index < count; index += 1
			{
				z: f64 = 1 - 2 * (f64(index) + 0.5) / f64(count);
				r: f64 = core_math.sqrt(1 - z * z);
				a: f64 = f64(index) * 2.399963229728653;
				cloud[index] = {(f32(r*core_math.cos(a)) + 17) * scale, (f32(r*core_math.sin(a)) - 23) * scale, f32(z) * scale};
			}
			source: cooking.Cooked_Hull;
			status: physics.Status;
			source, status = cooking.cook_hull(&ctx, cloud);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				continue;
			}
			data: []byte = storage_decode_record(t, &source);
			decoded: cooking.Cooked_Hull;
			result: cooking.Prepared_Hull_Decode_Status;
			decoded, _, result = cooking.prepared_hull_decode(&ctx, data, storage_decode_limits());
			if testing.expectf(t, result == .Ok, "surface count=%d scale=%g status=%v", count, scale, result)
			{
				storage_decode_check_mass(t, &decoded.hull);
				check: []byte = storage_decode_record(t, &decoded);
				testing.expect_value(t, storage_test_bytes_match(data, check), 0);
				delete(check);
				testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
				completed += 1;
			}
			delete(data);
			testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
		}
		delete(cloud);
	}
	testing.expect_value(t, completed, 21);
}

@(test)
prepared_hull_decoder_random_hostile_streams_and_existing_assets :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	original: cooking.Cooked_Hull;
	status: physics.Status;
	original, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&original);
	canonical: [356]byte;
	_, status = cooking.prepared_hull_encode(&original, canonical[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	seed: u32 = 41030;
	accepted, rejected: int;
	for iteration: int = 0; iteration < 4096; iteration += 1
	{
		data: [356]byte = canonical;
		for mutation: int = 0; mutation < 3; mutation += 1
		{
			seed = seed * 1664525 + 1013904223;
			offset: int = int(seed % u32(len(data)));
			seed = seed * 1664525 + 1013904223;
			data[offset] = byte(seed >> 24);
		}
		length: int = len(data);
		if iteration & 1 != 0
		{
			seed = seed * 1664525 + 1013904223;
			length = int(seed % u32(len(data)));
		}
		decoded: cooking.Cooked_Hull;
		consumed: int;
		result: cooking.Prepared_Hull_Decode_Status;
		decoded, consumed, result = cooking.prepared_hull_decode(&ctx, data[:length], storage_decode_limits());
		if result == .Ok
		{
			accepted += 1;
			testing.expect_value(t, consumed, len(data));
			check: [356]byte;
			_, status = cooking.prepared_hull_encode(&decoded, check[:]);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, check, data);
			testing.expect_value(t, cooking.cooked_hull_destroy(&decoded), physics.Status.Ok);
		}
		else
		{
			rejected += 1;
			testing.expect_value(t, consumed, 0);
			testing.expect_value(t, decoded.state, cooking.Cooked_Asset_State.Empty);
		}
		testing.expect_value(t, ctx.live_assets, 1);
	}
	check: [356]byte;
	_, status = cooking.prepared_hull_encode(&original, check[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, check, canonical);
	testing.expect_value(t, accepted + rejected, 4096);
}
