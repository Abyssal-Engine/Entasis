package destruction_tests

import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:intrinsics"
import "core:mem"
import "core:math"
import "core:testing"
import "core:thread"
import recipe_example "entasis_examples:api/destruction_cook"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
// independent little-endian field oracle, deliberately not an asset decoder

asset_storage_test_u32 :: proc "contextless" (bytes: []byte, at: int) -> u32
{
	return u32(bytes[at]) | u32(bytes[at+1]) << 8 | u32(bytes[at+2]) << 16 | u32(bytes[at+3]) << 24;
}

asset_storage_test_u64 :: proc "contextless" (bytes: []byte, at: int) -> u64
{
	return u64(asset_storage_test_u32(bytes, at)) | u64(asset_storage_test_u32(bytes, at+4)) << 32;
}

asset_storage_test_equal :: proc "contextless" (left, right: []byte) -> int
{
	if len(left) != len(right)
	{
		return -1;
	}
	for value, index in left
	{
		if value != right[index]
		{
			return index+1;
		}
	}
	return 0;
}

Asset_Storage_Test :: struct
{
	base: Asset_Test_Fixture,
	tetrahedron: cooking.Cooked_Hull,
	asset: destruction.Asset,
	render: [5]destruction.Asset_Bundle_Render_Reference,
}

asset_storage_test_init :: proc (t: ^testing.T, fixture: ^Asset_Storage_Test, normal: physics.Vector3 = {3, 4, 0})
{
	testing.expect_value(t, asset_test_fixture_init(&fixture.base), physics.Status.Ok);
	points: [4]physics.Vector3 = {{0, 0, 0}, {2, 0, 0}, {0, 3, 0}, {0, 0, 4}};
	status: physics.Status;
	fixture.tetrahedron, status = cooking.cook_hull(&fixture.base.ctx, points[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	// two slots explicitly share one immutable hull. they remain distinct slot
	// identities. three leaf chunks independently reuse these stable references
	slots: [3]^cooking.Cooked_Hull = {&fixture.base.hull, &fixture.tetrahedron, &fixture.base.hull};
	chunks: [5]destruction.Chunk = {
		asset_test_chunk(-1, .None), asset_test_chunk(0), asset_test_chunk(0, .None),
		asset_test_chunk(2), asset_test_chunk(2),
	};
	for &chunk, index in chunks
	{
		chunk.shape_slot = i32(index % 3);
		chunk.mass = f32(index+1);
		chunk.local_pose.position = {f32(index)*1.25, -2, 3.5};
		chunk.local_pose.orientation = {0, 0, 1, 0};
		chunk.material = {friction=0.75, maximum_recovery_velocity=4, spring={angular_frequency=12, twice_damping_ratio=1.5}};
		fixture.render[index] = {mesh_id=0xfedc_ba98_7654_3210 + u64(index), material_id=0x1234_5678_8765_4321};
	}
	chunks[1].anchor = .World;
	chunks[4].local_pose.position.x = transmute(f32)u32(0x8000_0000);
	bonds: [2]destruction.Bond = {asset_test_bond(4, 1), asset_test_bond(3, 4)};
	for &bond in bonds
	{
		bond.normal = normal;
	}
	asset_status: destruction.Asset_Status;
	fixture.asset, asset_status = destruction.asset_create(&fixture.base.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=slots[:]});
	testing.expect_value(t, asset_status, destruction.Asset_Status.Ok);
}

asset_storage_test_destroy :: proc (t: ^testing.T, fixture: ^Asset_Storage_Test)
{
	testing.expect_value(t, destruction.asset_destroy(&fixture.asset), destruction.Asset_Status.Ok);
	testing.expect_value(t, cooking.cooked_hull_destroy(&fixture.tetrahedron), physics.Status.Ok);
	testing.expect_value(t, cooking.cooked_hull_destroy(&fixture.base.hull), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&fixture.base.ctx), physics.Status.Ok);
}

asset_storage_test_fields :: proc (t: ^testing.T, fixture: ^Asset_Storage_Test, record: []byte)
{
	asset: ^destruction.Asset = &fixture.asset;
	for chunk, index in asset.chunks
	{
		start: int = 40 + 64*index;
		values: [12]f32 = {
			chunk.local_pose.position.x, chunk.local_pose.position.y, chunk.local_pose.position.z,
			chunk.local_pose.orientation.x, chunk.local_pose.orientation.y,
			chunk.local_pose.orientation.z, chunk.local_pose.orientation.w, chunk.mass,
			chunk.material.friction, chunk.material.maximum_recovery_velocity,
			chunk.material.spring.angular_frequency, chunk.material.spring.twice_damping_ratio,
		};
		for value, field in values
		{
			testing.expect_value(t, asset_storage_test_u32(record, start+field*4), transmute(u32)value);
		}
		testing.expect_value(t, asset_storage_test_u32(record, start+48), u32(chunk.shape_slot));
		testing.expect_value(t, asset_storage_test_u32(record, start+52), u32(i32(chunk.parent)));
		testing.expect_value(t, asset_storage_test_u32(record, start+56), u32(chunk.support));
		testing.expect_value(t, asset_storage_test_u32(record, start+60), u32(chunk.anchor));
	}
	for bond, index in asset.bonds
	{
		start: int = 40 + 64*len(asset.chunks) + 40*index;
		testing.expect_value(t, asset_storage_test_u32(record, start), u32(bond.a));
		testing.expect_value(t, asset_storage_test_u32(record, start+4), u32(bond.b));
		values: [8]f32 = {bond.centroid.x, bond.centroid.y, bond.centroid.z,
			bond.normal.x, bond.normal.y, bond.normal.z, bond.area, bond.strength};
		for value, field in values
		{
			testing.expect_value(t, asset_storage_test_u32(record, start+8+4*field), transmute(u32)value);
		}
	}
}

@(test)
destruction_asset_encoding_preserves_slot_references :: proc (t: ^testing.T)
{
	fixture: Asset_Storage_Test;
	asset_storage_test_init(t, &fixture);
	defer asset_storage_test_destroy(t, &fixture);
	size, written: int;
	status: physics.Status;
	size, status = destruction.asset_bundle_encoded_size(&fixture.asset, fixture.render[:], 1500);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, size, 1500);
	bytes: [1500]byte;
	written, status = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], 1500, bytes[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, 1500);
	header: [40]byte = {
		0x45, 0x4e, 0x54, 0x44, 0x53, 0x54, 0x52, 0, 1, 0, 0, 0, 1, 0, 0, 0,
		0xdc, 0x05, 0, 0, 0, 0, 0, 0, 5, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0,
	};
	testing.expect_value(t, asset_storage_test_equal(bytes[:40], header[:]), 0);
	asset_storage_test_fields(t, &fixture, bytes[:]);
	for reference, index in fixture.render
	{
		testing.expect_value(t, asset_storage_test_u64(bytes[:], 440+16*index), reference.mesh_id);
		testing.expect_value(t, asset_storage_test_u64(bytes[:], 448+16*index), reference.material_id);
	}
	offsets: [3]int = {568, 924, 1144};
	lengths: [3]int = {356, 220, 356};
	expected: [356]byte;
	for source, index in fixture.asset.shape_slots
	{
		testing.expect_value(t, asset_storage_test_u64(bytes[:], 520+16*index), u64(offsets[index]));
		testing.expect_value(t, asset_storage_test_u64(bytes[:], 528+16*index), u64(lengths[index]));
		written, status = cooking.prepared_hull_encode(source, expected[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, written, lengths[index]);
		testing.expect_value(t, asset_storage_test_equal(bytes[offsets[index]:offsets[index]+written], expected[:written]), 0);
	}
}

@(test)
asset_bundle_atomic_capacity_and_unaligned_outputs :: proc (t: ^testing.T)
{
	fixture: Asset_Storage_Test;
	asset_storage_test_init(t, &fixture);
	defer asset_storage_test_destroy(t, &fixture);
	backing, expected: [1564]byte;
	for &value in expected
	{
		value = 0xa5;
	}
	for capacity: int = 0; capacity < 1500; capacity += 1
	{
		backing = expected;
		written: int;
		status: physics.Status;
		written, status = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], max(u64), backing[1:capacity+1]);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, written, 0);
		testing.expect_value(t, asset_storage_test_equal(backing[:], expected[:]), 0);
		written, status = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], u64(capacity), backing[:]);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, written, 0);
		testing.expect_value(t, asset_storage_test_equal(backing[:], expected[:]), 0);
	}
	golden: [1500]byte;
	_, _ = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], 1500, golden[:]);
	for alignment: int = 0; alignment < 32; alignment += 1
	{
		backing = expected;
		written: int;
		status: physics.Status;
		written, status = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], 1500, backing[alignment:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, written, 1500);
		testing.expect_value(t, asset_storage_test_equal(backing[alignment:alignment+written], golden[:]), 0);
		testing.expect_value(t, asset_storage_test_equal(backing[:alignment], expected[:alignment]), 0);
		testing.expect_value(t, asset_storage_test_equal(backing[alignment+written:], expected[alignment+written:]), 0);
	}
}

@(test)
asset_bundle_count_limits_and_late_slot_failure_preserve_destination :: proc (t: ^testing.T)
{
	fixture: Asset_Storage_Test;
	asset_storage_test_init(t, &fixture);
	defer asset_storage_test_destroy(t, &fixture);
	invalid: [10][4]u64 = {
		{0, 0, 1, 0}, {1, 0, 0, 0}, {0x8000_0000, 0, 1, 0}, {1, 0x8000_0000, 1, 0},
		{1, 0, 0x8000_0000, 0}, {1, 0, 1, 2}, {max(u64), 0, 1, 0}, {1, max(u64), 1, 0},
		{1, 0, max(u64), 0}, {1, 0, 1, max(u64)},
	};
	for counts in invalid
	{
		layout: destruction.Asset_Bundle_Layout;
		status: physics.Status;
		layout, status = destruction.asset_bundle_layout(counts[0], counts[1], counts[2], counts[3]);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, layout.byte_count, 0);
	}
	largest: destruction.Asset_Bundle_Layout;
	status: physics.Status;
	largest, status = destruction.asset_bundle_layout(0x7fff_ffff, 0x7fff_ffff, 0x7fff_ffff, 0x7fff_ffff);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, u64(largest.hull_records), u64(40) + 136*u64(0x7fff_ffff));
	bytes, unchanged: [1600]byte;
	for &value in bytes
	{
		value = 0x7b;
	}
	unchanged = bytes;
	for variant: int = 0; variant < 5; variant += 1
	{
		asset: ^destruction.Asset = &fixture.asset;
		render: []destruction.Asset_Bundle_Render_Reference = fixture.render[:];
		old_state: destruction.Asset_State = fixture.asset.state;
		old_hull_state: cooking.Cooked_Asset_State = fixture.base.hull.state;
		old_slot: ^cooking.Cooked_Hull = fixture.asset.shape_slots[2];
		switch variant
		{
			case 0: asset = nil;
			case 1: fixture.asset.state = .Disposed;
			case 2: render = fixture.render[:4];
			case 3: fixture.base.hull.state = .Disposed;
			case 4: fixture.asset.shape_slots[2] = nil;
		}
		written: int;
		written, status = destruction.asset_bundle_encode(asset, render, max(u64), bytes[:]);
		testing.expect(t, status != .Ok);
		testing.expect_value(t, written, 0);
		testing.expect_value(t, asset_storage_test_equal(bytes[:], unchanged[:]), 0);
		fixture.asset.state = old_state;
		fixture.base.hull.state = old_hull_state;
		fixture.asset.shape_slots[2] = old_slot;
	}
}

// all rejected ranges are real writable subranges of this single object, not
// fabricated oversized slices into tiny heap allocations. metadata and hull
// arrays are exact borrowed copies of producer-validated data, never destroyed
Asset_Storage_Alias_Test :: struct
{
	prefix: [4096]byte,
	fixture: Asset_Test_Fixture,
	owned, view: destruction.Asset,
	hull: cooking.Cooked_Hull,
	points: [1]wide.Vector3_Wide,
	planes: [1]simulation.Hull_Bounding_Plane_Bundle,
	starts: [6]i32,
	indices: [24]i32,
	metadata: [512]u64,
	render: [1]destruction.Asset_Bundle_Render_Reference,
	suffix: [4096]byte,
}

@(test)
asset_bundle_cross_record_aliases_reject_before_any_store :: proc (t: ^testing.T)
{
	fixture: Asset_Storage_Alias_Test;
	testing.expect_value(t, asset_test_fixture_init(&fixture.fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture.fixture);
	fixture.hull = fixture.fixture.hull;
	fixture.points[0] = fixture.hull.hull.points.memory[0];
	fixture.planes[0] = fixture.hull.hull.bounding_planes.memory[0];
	intrinsics.mem_copy_non_overlapping(raw_data(fixture.starts[:]), raw_data(fixture.hull.hull.face_start_indices.memory[:6]), min(len(fixture.starts[:]), len(fixture.hull.hull.face_start_indices.memory[:6])) * size_of((fixture.hull.hull.face_start_indices.memory[:6])[0]));
	intrinsics.mem_copy_non_overlapping(raw_data(fixture.indices[:]), raw_data(fixture.hull.hull.face_vertex_indices.memory[:24]), min(len(fixture.indices[:]), len(fixture.hull.hull.face_vertex_indices.memory[:24])) * size_of((fixture.hull.hull.face_vertex_indices.memory[:24])[0]));
	fixture.hull.hull.points.memory = raw_data(fixture.points[:]);
	fixture.hull.hull.bounding_planes.memory = raw_data(fixture.planes[:]);
	fixture.hull.hull.face_start_indices.memory = raw_data(fixture.starts[:]);
	fixture.hull.hull.face_vertex_indices.memory = raw_data(fixture.indices[:]);
	slots: [2]^cooking.Cooked_Hull = {&fixture.fixture.hull, &fixture.hull};
	chunks: [1]destruction.Chunk = {asset_test_chunk()};
	status: destruction.Asset_Status;
	fixture.owned, status = destruction.asset_create(&fixture.fixture.ctx, {chunks=chunks[:], shape_slots=slots[:]});
	testing.expect_value(t, status, destruction.Asset_Status.Ok);
	defer destruction.asset_destroy(&fixture.owned);
	fixture.view = fixture.owned;
	intrinsics.mem_copy_non_overlapping(raw_data(mem.slice_to_bytes(fixture.metadata[:])), raw_data(fixture.owned.storage.memory[:fixture.owned.storage.length]), min(len(mem.slice_to_bytes(fixture.metadata[:])), len(fixture.owned.storage.memory[:fixture.owned.storage.length])) * size_of((fixture.owned.storage.memory[:fixture.owned.storage.length])[0]));
	layout: destruction.Asset_Layout;
	layout, status = destruction.asset_storage_layout(1, 0, 2);
	testing.expect_value(t, status, destruction.Asset_Status.Ok);
	data: [^]byte = cast([^]byte)raw_data(fixture.metadata[:]);
	fixture.view.storage.memory = data;
	fixture.view.shape_slots = (cast([^]^cooking.Cooked_Hull)data)[:2];
	fixture.view.chunks = (cast([^]destruction.Chunk)&data[layout.chunks])[:1];
	fixture.view.bonds = nil;
	fixture.view.adjacency_offsets = (cast([^]i32)&data[layout.adjacency_offsets])[:2];
	fixture.view.adjacency = nil;
	bytes: []byte = (cast([^]byte)&fixture)[:size_of(Asset_Storage_Alias_Test)];
	before: []byte = make([]byte, len(bytes));
	defer delete(before);
	intrinsics.mem_copy_non_overlapping(raw_data(before), raw_data(bytes), min(len(before), len(bytes)) * size_of((bytes)[0]));
	addresses: [11]rawptr = {
		&fixture.view, &fixture.fixture.ctx, &fixture.hull, &fixture.points[0],
		&fixture.planes[0], &fixture.starts[0], &fixture.indices[0], &fixture.metadata[0],
		&fixture.render[0], &fixture.points[0], &fixture.view,
	};
	// total includes two hull records: the second record's source must be
	// protected even from writes occurring in the first record's byte interval
	for address, variant in addresses
	{
		start: int = int(uintptr(address) - uintptr(raw_data(bytes)));
		if variant >= 9
		{
			start -= 863;
		}
		written: int;
		encode_status: physics.Status;
		written, encode_status = destruction.asset_bundle_encode(&fixture.view, fixture.render[:], 864, bytes[start:start+864]);
		testing.expect_value(t, encode_status, physics.Status.Invalid_Argument);
		testing.expect_value(t, written, 0);
		testing.expect_value(t, asset_storage_test_equal(bytes, before), 0);
	}
	written: int;
	encode_status: physics.Status;
	written, encode_status = destruction.asset_bundle_encode(&fixture.view, fixture.render[:], 864, fixture.prefix[:]);
	testing.expect_value(t, encode_status, physics.Status.Ok);
	testing.expect_value(t, written, 864);
}

@(test)
asset_bundle_opaque_bindings_do_not_change_physical_records :: proc (t: ^testing.T)
{
	fixture: Asset_Storage_Test;
	asset_storage_test_init(t, &fixture);
	defer asset_storage_test_destroy(t, &fixture);
	plain: [1420]byte;
	with_render, changed: [1500]byte;
	written: int;
	status: physics.Status;
	written, status = destruction.asset_bundle_encode(&fixture.asset, nil, 1420, plain[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, 1420);
	testing.expect_value(t, asset_storage_test_u32(plain[:], 12), u32(0));
	_, _ = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], 1500, with_render[:]);
	for &reference in fixture.render
	{
		reference = {mesh_id=0, material_id=max(u64)};
	}
	_, _ = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], 1500, changed[:]);
	testing.expect_value(t, asset_storage_test_equal(plain[40:440], changed[40:440]), 0);
	testing.expect_value(t, asset_storage_test_equal(with_render[:440], changed[:440]), 0);
	testing.expect_value(t, asset_storage_test_equal(with_render[520:], changed[520:]), 0);
	testing.expect_value(t, asset_storage_test_equal(plain[488:], changed[568:]), 0);
}

@(test)
asset_bundle_bytes_survive_asset_geometry_and_context_disposal :: proc (t: ^testing.T)
{
	fixture: Asset_Storage_Test;
	asset_storage_test_init(t, &fixture);
	bytes: [1500]byte;
	_, _ = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], 1500, bytes[:]);
	asset_storage_test_destroy(t, &fixture);
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	limits: cooking.Prepared_Hull_Decode_Limits = {
		points=8, faces=6, indices=24, record_bytes=356, live_span_bytes=1<<20, work=1<<20,
	};
	for slot: int = 0; slot < 3; slot += 1
	{
		offset: int = int(asset_storage_test_u64(bytes[:], 520+slot*16));
		size: int = int(asset_storage_test_u64(bytes[:], 528+slot*16));
		loaded: cooking.Cooked_Hull;
		consumed: int;
		status: cooking.Prepared_Hull_Decode_Status;
		loaded, consumed, status = cooking.prepared_hull_decode(&ctx, bytes[offset:offset+size], limits);
		testing.expect_value(t, status, cooking.Prepared_Hull_Decode_Status.Ok);
		testing.expect_value(t, consumed, size);
		if status == .Ok
		{
			encoded: [356]byte;
			written: int;
			encode_status: physics.Status;
			written, encode_status = cooking.prepared_hull_encode(&loaded, encoded[:]);
			testing.expect_value(t, encode_status, physics.Status.Ok);
			testing.expect_value(t, asset_storage_test_equal(encoded[:written], bytes[offset:offset+size]), 0);
			testing.expect_value(t, cooking.cooked_hull_destroy(&loaded), physics.Status.Ok);
		}
	}
}

@(test)
asset_bundle_full_width_chunk_bond_and_shape_slot_identities :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	count: int = 65540;
	chunks: []destruction.Chunk = make([]destruction.Chunk, count);
	bonds: []destruction.Bond = make([]destruction.Bond, count-1);
	slots: []^cooking.Cooked_Hull = make([]^cooking.Cooked_Hull, count);
	defer delete(chunks);
	defer delete(bonds);
	defer delete(slots);
	for &chunk, index in chunks
	{
		chunk = asset_test_chunk();
		chunk.shape_slot = i32(index);
		slots[index] = &fixture.hull;
		if index != 0
		{
			bonds[index-1] = asset_test_bond(destruction.Chunk_ID(index-1), destruction.Chunk_ID(index));
		}
	}
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks, bonds=bonds, shape_slots=slots});
	testing.expect_value(t, asset_status, destruction.Asset_Status.Ok);
	defer destruction.asset_destroy(&asset);
	size, written: int;
	status: physics.Status;
	size, status = destruction.asset_bundle_encoded_size(&asset, nil, max(u64));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, size, 476*count);
	bytes: []byte = make([]byte, size);
	defer delete(bytes);
	written, status = destruction.asset_bundle_encode(&asset, nil, u64(size), bytes);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, size);
	testing.expect_value(t, asset_storage_test_u32(bytes, 24), u32(count));
	testing.expect_value(t, asset_storage_test_u32(bytes, 28), u32(count-1));
	testing.expect_value(t, asset_storage_test_u32(bytes, 32), u32(count));
	for index in ([4]int{0, 65535, 65536, 65539})
	{
		testing.expect_value(t, asset_storage_test_u32(bytes, 40+index*64+48), u32(index));
		entry: int = 40+64*count+40*(count-1)+16*index;
		testing.expect_value(t, asset_storage_test_u64(bytes, entry+8), u64(356));
		testing.expect_value(t, asset_storage_test_u64(bytes, entry), u64(120*count+356*index));
	}
	testing.expect_value(t, asset_storage_test_u32(bytes, 40+64*count+40*(count-2)), u32(count-2));
	testing.expect_value(t, asset_storage_test_u32(bytes, 44+64*count+40*(count-2)), u32(count-1));
}

Asset_Storage_Reader :: struct
{
	fixture: ^Asset_Storage_Test,
	expected: []byte,
	cycles, errors, requests: int,
}

asset_storage_test_reader :: proc (data: rawptr)
{
	reader: ^Asset_Storage_Reader = cast(^Asset_Storage_Reader)data;
	allocator, temporary: mem.Allocator = context.allocator, context.temp_allocator;
	probe: Asset_Allocation_Probe = {backing=allocator, fail_at=1};
	context.allocator = {procedure=asset_test_allocator, data=&probe};
	context.temp_allocator = context.allocator;
	defer
	{
		context.allocator = allocator;
		context.temp_allocator = temporary;
	}
	output: [1532]byte;
	for cycle: int = 0; cycle < 256; cycle += 1
	{
		size, written: int;
		status: physics.Status;
		size, status = destruction.asset_bundle_encoded_size(&reader.fixture.asset, reader.fixture.render[:], 1500);
		if status != .Ok || size != len(reader.expected)
		{
			reader.errors += 1;
			break;
		}
		written, status = destruction.asset_bundle_encode(&reader.fixture.asset, reader.fixture.render[:], 1500, output[:1499]);
		if status != .Capacity_Missing || written != 0
		{
			reader.errors += 1;
			break;
		}
		written, status = destruction.asset_bundle_encode(&reader.fixture.asset, reader.fixture.render[:], 1500, output[cycle%32:]);
		if status != .Ok || written != 1500 || asset_storage_test_equal(output[cycle%32:cycle%32+1500], reader.expected) != 0
		{
			reader.errors += 1;
			break;
		}
		reader.cycles += 1;
	}
	reader.requests = probe.requests;
}

@(test)
asset_bundle_parallel_encoding_uses_only_caller_outputs :: proc (t: ^testing.T)
{
	fixture: Asset_Storage_Test;
	asset_storage_test_init(t, &fixture);
	defer asset_storage_test_destroy(t, &fixture);
	expected: [1500]byte;
	_, _ = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], 1500, expected[:]);
	readers: [4]Asset_Storage_Reader;
	workers: [4]^thread.Thread;
	started: int;
	for &reader, index in readers
	{
		reader = {fixture=&fixture, expected=expected[:]};
		workers[index] = thread.create_and_start_with_data(&reader, asset_storage_test_reader);
		if workers[index] == nil
		{
			break;
		}
		started += 1;
	}
	for worker in workers[:started]
	{
		thread.join(worker);
		thread.destroy(worker);
	}
	testing.expect_value(t, started, len(readers));
	for reader in readers[:started]
	{
		testing.expect_value(t, reader.errors, 0);
		testing.expect_value(t, reader.cycles, 256);
		testing.expect_value(t, reader.requests, 0);
	}
	testing.expect_value(t, fixture.base.ctx.live_assets, 3);
}

@(test)
asset_bundle_offline_recipe_preserves_leaf_cover_and_shared_bonds :: proc (t: ^testing.T)
{
	fixture: recipe_example.Recipe_Example;
	if !testing.expect_value(t, recipe_example.recipe_example_build(&fixture), physics.Status.Ok)
	{
		_ = recipe_example.recipe_example_destroy(&fixture);
		return;
	}
	record: []byte;
	status: physics.Status;
	record, status = recipe_example.recipe_example_encode(&fixture.recipe);
	testing.expect_value(t, status, physics.Status.Ok);
	defer delete(record);
	testing.expect_value(t, len(record), 3816);
	if status == .Ok
	{
		leaf_mass: f64;
		leaves: int;
		for node, index in fixture.recipe.nodes
		{
			start: int = 40+64*index;
			testing.expect_value(t, asset_storage_test_u32(record, start+48), u32(index));
			testing.expect_value(t, asset_storage_test_u32(record, start+52), u32(node.parent));
			if node.first_child == -1
			{
				leaves += 1;
				leaf_mass += f64(transmute(f32)asset_storage_test_u32(record, start+28));
				testing.expect_value(t, asset_storage_test_u32(record, start+56), u32(1));
			}
			else
			{
				testing.expect_value(t, asset_storage_test_u32(record, start+56), u32(0));
			}
		}
		testing.expect_value(t, leaves, 5);
		testing.expect(t, abs(leaf_mass-24) < 1e-6);
		testing.expect_value(t, asset_storage_test_u32(record, 28), u32(4));
		for bond: int = 0; bond < 4; bond += 1
		{
			start: int = 552+40*bond;
			a, b: int = int(asset_storage_test_u32(record, start)), int(asset_storage_test_u32(record, start+4));
			testing.expect(t, a < b && a >= 0 && b < 8);
			testing.expect_value(t, fixture.recipe.nodes[a].first_child, i32(-1));
			testing.expect_value(t, fixture.recipe.nodes[b].first_child, i32(-1));
			testing.expect_value(t, fixture.recipe.nodes[a].root, fixture.recipe.nodes[b].root);
		}
	}
	testing.expect_value(t, recipe_example.recipe_example_destroy(&fixture), physics.Status.Ok);
	if status == .Ok
	{
		// no source owner survives. all eight prepared record prefixes remain
		// bounded by the saved directory, including retained interior hierarchy
		for slot: int = 0; slot < 8; slot += 1
		{
			testing.expect_value(t, asset_storage_test_u64(record, 840+16*slot), u64(968+356*slot));
			testing.expect_value(t, asset_storage_test_u64(record, 848+16*slot), u64(356));
		}
	}
}

@(test)
asset_bundle_encoding_excludes_live_damage_and_pending_commands :: proc (t: ^testing.T)
{
	fixture: Asset_Storage_Test;
	asset_storage_test_init(t, &fixture);
	defer asset_storage_test_destroy(t, &fixture);
	before, after: [1500]byte;
	_, _ = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], 1500, before[:]);
	instances: [1]destruction.Instance;
	id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	id, instance_status = destruction.instance_reserve(instances[:], 0, &fixture.base.ctx, &fixture.asset);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	defer destruction.instance_release(instances[:], id);
	ring: [2]destruction.Damage_Command;
	queue: destruction.Damage_Queue;
	damage_status: destruction.Damage_Status;
	queue, damage_status = destruction.damage_queue_bind(instances[:], ring[:]);
	testing.expect_value(t, damage_status, destruction.Damage_Status.Ok);
	commands: [2]destruction.Damage_Command = {
		{instance=id, bond=0, amount=100, sequence=0xfedc_ba98_7654_3210},
		{instance=id, bond=1, amount=100, sequence=0xfedc_ba98_7654_3211},
	};
	testing.expect_value(t, destruction.damage_enqueue(&queue, commands[:]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 1).broken, 1);
	testing.expect_value(t, instances[0].bond_health[0], f32(0));
	testing.expect_value(t, queue.count, 1);
	written: int;
	status: physics.Status;
	written, status = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], 1500, after[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, len(before));
	testing.expect_value(t, asset_storage_test_equal(before[:], after[:]), 0);
}

asset_load_test_limits :: proc "contextless" () -> destruction.Asset_Bundle_Decode_Limits
{
	return {chunks=70000, bonds=70000, shape_slots=70000, record_bytes=64<<20,
		live_span_bytes=128<<20, work=1<<32,
		hull={points=70000, faces=70000, indices=500000, record_bytes=8<<20, live_span_bytes=32<<20, work=1<<30}};
}

asset_load_test_record :: proc (t: ^testing.T, bytes: []byte, normal: physics.Vector3 = {3, 4, 0})
{
	fixture: Asset_Storage_Test;
	asset_storage_test_init(t, &fixture, normal);
	defer asset_storage_test_destroy(t, &fixture);
	written: int;
	status: physics.Status;
	written, status = destruction.asset_bundle_encode(&fixture.asset, fixture.render[:], u64(len(bytes)), bytes);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, written, 1500);
}

asset_load_test_put32 :: proc "contextless" (bytes: []byte, at: int, word: u32)
{
	for index: int = 0; index < 4; index += 1
	{
		bytes[at + index] = byte(word >> u32(8 * index));
	}
}

@(test)
asset_bundle_load_owns_wrappers_geometry_render_and_record_prefix :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 128), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	for normal in ([2]physics.Vector3{{3, 4, 0}, {3, 10, 7}})
	{
		golden: [1500]byte;
		asset_load_test_record(t, golden[:], normal);
		alignment_count: int = 32 if normal.z == 0 else 1;
		for alignment: int = 0; alignment < alignment_count; alignment += 1
		{
			bytes: [1564]byte;
			intrinsics.mem_copy_non_overlapping(raw_data(bytes[alignment:alignment+len(golden)]), raw_data(golden[:]), len(golden));
			for cycle: int = 0; cycle < 3; cycle += 1
			{
				bundle: destruction.Loaded_Asset_Bundle;
				read: int;
				status: destruction.Asset_Bundle_Decode_Status;
				bundle, read, status = destruction.asset_bundle_decode(&ctx, bytes[alignment:], asset_load_test_limits());
				if !testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Ok)
				{
					return;
				}
				testing.expect_value(t, read, 1500);
				testing.expect_value(t, ctx.live_assets, 5);
				testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Shape_In_Use);
				for &value in bytes
				{
					value = 0xcc;
				}
				for hull, index in bundle.asset.shape_slots
				{
					testing.expect_value(t, hull, &bundle.hulls[index]);
				}
				testing.expect(t, bundle.hulls[0].hull.points.memory != bundle.hulls[2].hull.points.memory);
				testing.expect_value(t, bundle.render_references[4].mesh_id, u64(0xfedc_ba98_7654_3214));
				testing.expect_value(t, bundle.asset.support_chunk_count, i32(3));
				testing.expect_value(t, destruction.asset_neighbors(&bundle.asset, 4)[0].neighbor, destruction.Chunk_ID(1));
				testing.expect_value(t, destruction.asset_neighbors(&bundle.asset, 4)[1].neighbor, destruction.Chunk_ID(3));
				encoded: [1500]byte;
				written: int;
				encode_status: physics.Status;
				written, encode_status = destruction.asset_bundle_encode(&bundle.asset, bundle.render_references, 1500, encoded[:]);
				testing.expect_value(t, encode_status, physics.Status.Ok);
				testing.expect_value(t, written, 1500);
				testing.expect_value(t, asset_storage_test_equal(encoded[:], golden[:]), 0);
				testing.expect_value(t, destruction.asset_bundle_destroy(&bundle), physics.Status.Ok);
				testing.expect_value(t, destruction.asset_bundle_destroy(&bundle), physics.Status.Disposed);
				testing.expect_value(t, ctx.live_assets, 0);
				intrinsics.mem_copy_non_overlapping(raw_data(bytes[alignment:alignment+len(encoded)]), raw_data(encoded[:]), len(encoded));
			}
		}
	}
}

@(test)
asset_bundle_load_rejects_all_incomplete_prefixes_and_preserves_live_assets :: proc (t: ^testing.T)
{
	bytes: [1500]byte;
	asset_load_test_record(t, bytes[:]);
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 128), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	keeper: destruction.Loaded_Asset_Bundle;
	keeper, _, _ = destruction.asset_bundle_decode(&ctx, bytes[:], asset_load_test_limits());
	defer destruction.asset_bundle_destroy(&keeper);
	before: [1500]byte = bytes;
	for prefix: int = 0; prefix < len(bytes); prefix += 1
	{
		bundle: destruction.Loaded_Asset_Bundle;
		read: int;
		status: destruction.Asset_Bundle_Decode_Status;
		bundle, read, status = destruction.asset_bundle_decode(&ctx, bytes[:prefix], asset_load_test_limits());
		testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Truncated);
		testing.expect_value(t, read, 0);
		testing.expect_value(t, bundle.state, destruction.Asset_State.Empty);
		testing.expect_value(t, ctx.live_assets, 5);
	}
	testing.expect_value(t, asset_storage_test_equal(bytes[:], before[:]), 0);
	// failure in the final hull after two successful owning decodes must not
	// release or mutate a previously loaded bundle in the same context
	asset_load_test_put32(bytes[:], 1144 + 44, 0x7fc0_0000);
	failed: destruction.Loaded_Asset_Bundle;
	status: destruction.Asset_Bundle_Decode_Status;
	failed, _, status = destruction.asset_bundle_decode(&ctx, bytes[:], asset_load_test_limits());
	testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Invalid_Geometry);
	testing.expect_value(t, failed.state, destruction.Asset_State.Empty);
	testing.expect_value(t, ctx.live_assets, 5);
	encoded: [1500]byte;
	_, _ = destruction.asset_bundle_encode(&keeper.asset, keeper.render_references, 1500, encoded[:]);
	testing.expect_value(t, asset_storage_test_equal(encoded[:], before[:]), 0);
}

@(test)
asset_bundle_load_admits_aggregate_bounds_before_allocation :: proc (t: ^testing.T)
{
	bytes: [1500]byte;
	asset_load_test_record(t, bytes[:]);
	admission: destruction.Asset_Bundle_Decode_Admission;
	status: destruction.Asset_Bundle_Decode_Status;
	limits: destruction.Asset_Bundle_Decode_Limits = asset_load_test_limits();
	admission, status = destruction.asset_bundle_decode_admit(bytes[:], limits);
	testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Ok);
	limits.work = admission.work;
	limits.live_span_bytes = admission.live_span_bytes;
	probe: Asset_Allocation_Probe = {backing=context.allocator};
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, {procedure=asset_test_allocator, data=&probe}, 128), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	for variant: int = 0; variant < 8; variant += 1
	{
		local: destruction.Asset_Bundle_Decode_Limits = limits;
		switch variant
		{
			case 0: local.work -= 1;
			case 1: local.live_span_bytes -= 1;
			case 2: local.chunks = 4;
			case 3: local.bonds = 1;
			case 4: local.shape_slots = 2;
			case 5: local.record_bytes = 1499;
			case 6: local.hull.points = 4;
			case 7: local.hull.live_span_bytes = 1;
		}
		probe.requests = 0;
		probe.fail_at = 1;
		bundle: destruction.Loaded_Asset_Bundle;
		read: int;
		bundle, read, status = destruction.asset_bundle_decode(&ctx, bytes[:], local);
		testing.expectf(t, status == .Budget_Exceeded, "variant=%d status=%v", variant, status);
		testing.expect_value(t, bundle.state, destruction.Asset_State.Empty);
		testing.expect_value(t, read, 0);
		testing.expect_value(t, probe.requests, 0);
	}
	probe.fail_at = 0;
	bundle: destruction.Loaded_Asset_Bundle;
	bundle, _, status = destruction.asset_bundle_decode(&ctx, bytes[:], limits);
	testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Ok);
	testing.expect_value(t, destruction.asset_bundle_destroy(&bundle), physics.Status.Ok);
}

@(test)
asset_bundle_load_rejects_malformed_framing_enums_graph_and_hull :: proc (t: ^testing.T)
{
	golden: [1500]byte;
	asset_load_test_record(t, golden[:]);
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 128), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	// header/count/directory corruption and metadata that reaches D12 semantics
	locations: [27]int = {0, 8, 12, 16, 24, 28, 32, 36, 520, 528, 536, 544, 552, 560,
		96, 100, 92, 40+64+48, 40+64+28, 40+64+32, 360, 364, 392, 396, 576, 568+24, 568+44};
	values: [27]u32 = {0, 2, 256, 1499, 0, 0x8000_0000, 0, 1, 569, 355, 568, 221, 1145, 355,
		256, 256, 0, 3, 0x7fc0_0000, 0xbf80_0000, 4, 1, 0, 0, 2, 3, 0x7f80_0000};
	for at, variant in locations
	{
		bytes: [1500]byte = golden;
		asset_load_test_put32(bytes[:], at, values[variant]);
		bundle: destruction.Loaded_Asset_Bundle;
		read: int;
		status: destruction.Asset_Bundle_Decode_Status;
		bundle, read, status = destruction.asset_bundle_decode(&ctx, bytes[:], asset_load_test_limits());
		testing.expectf(t, status != .Ok, "variant=%d offset=%d", variant, at);
		if variant == 1 || variant == 24
		{
			testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Unsupported_Version);
		}
		if status == .Ok
		{
			_ = destruction.asset_bundle_destroy(&bundle);
		}
		else
		{
			testing.expect_value(t, read, 0);
			testing.expect_value(t, bundle.storage.memory, nil);
		}
		testing.expect_value(t, ctx.live_assets, 0);
	}
	// a live bundle remains independent when another record's normal is rejected
	keeper: destruction.Loaded_Asset_Bundle;
	keeper, _, _ = destruction.asset_bundle_decode(&ctx, golden[:], asset_load_test_limits());
	defer destruction.asset_bundle_destroy(&keeper);
	for normal in ([6]physics.Vector3{{}, {math.nan_f32(), 0, 1}, {math.inf_f32(1), 0, 0},
		{math.inf_f32(-1), 0, 0}, {2, 0, 0}, {1, 1, 0}})
	{
		bytes: [1500]byte = golden;
		asset_load_test_put32(bytes[:], 380, transmute(u32)normal.x);
		asset_load_test_put32(bytes[:], 384, transmute(u32)normal.y);
		asset_load_test_put32(bytes[:], 388, transmute(u32)normal.z);
		failed: destruction.Loaded_Asset_Bundle;
		consumed: int;
		decode_status: destruction.Asset_Bundle_Decode_Status;
		failed, consumed, decode_status = destruction.asset_bundle_decode(&ctx, bytes[:], asset_load_test_limits());
		testing.expect_value(t, decode_status, destruction.Asset_Bundle_Decode_Status.Invalid_Record);
		if decode_status == .Ok
		{
			testing.expect_value(t, destruction.asset_bundle_destroy(&failed), physics.Status.Ok);
		}
		else
		{
			testing.expect_value(t, consumed, 0);
			testing.expect_value(t, failed.state, destruction.Asset_State.Empty);
			testing.expect_value(t, failed.storage.memory, nil);
			testing.expect_value(t, failed.owner, nil);
			testing.expect_value(t, failed.decoded_count, 0);
		}
		testing.expect_value(t, ctx.live_assets, 5);
		encoded: [1500]byte;
		_, _ = destruction.asset_bundle_encode(&keeper.asset, keeper.render_references, 1500, encoded[:]);
		testing.expect_value(t, asset_storage_test_equal(encoded[:], golden[:]), 0);
	}
	// both endpoint records become the same valid pair: real duplicate-bond gate
	bytes: [1500]byte = golden;
	intrinsics.mem_copy_non_overlapping(raw_data(bytes[400:440]), raw_data(bytes[360:400]), min(len(bytes[400:440]), len(bytes[360:400])) * size_of((bytes[360:400])[0]));
	bundle: destruction.Loaded_Asset_Bundle;
	status: destruction.Asset_Bundle_Decode_Status;
	bundle, _, status = destruction.asset_bundle_decode(&ctx, bytes[:], asset_load_test_limits());
	testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Invalid_Asset);
	testing.expect_value(t, bundle.state, destruction.Asset_State.Empty);
	testing.expect_value(t, ctx.live_assets, 5);
}

@(test)
asset_bundle_load_mutated_records_never_leak_or_publish_partial_ownership :: proc (t: ^testing.T)
{
	golden: [1500]byte;
	asset_load_test_record(t, golden[:]);
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 128), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	limits: destruction.Asset_Bundle_Decode_Limits = asset_load_test_limits();
	limits.chunks = 16;
	limits.bonds = 16;
	limits.shape_slots = 16;
	limits.record_bytes = 1500;
	for variant: int = 0; variant < 4096; variant += 1
	{
		bytes: [1500]byte = golden;
		at: int = (variant * 739 + 17) % len(bytes);
		bytes[at] ~= byte(1 << u32(variant & 7));
		bundle: destruction.Loaded_Asset_Bundle;
		read: int;
		status: destruction.Asset_Bundle_Decode_Status;
		bundle, read, status = destruction.asset_bundle_decode(&ctx, bytes[:], limits);
		if status == .Ok
		{
			testing.expect_value(t, read, 1500);
			testing.expect_value(t, bundle.asset.state, destruction.Asset_State.Ready);
			testing.expect_value(t, bundle.decoded_count, 3);
			testing.expect_value(t, destruction.asset_bundle_destroy(&bundle), physics.Status.Ok);
		}
		else
		{
			testing.expect_value(t, read, 0);
			testing.expect_value(t, bundle.state, destruction.Asset_State.Empty);
		}
		testing.expect_value(t, ctx.live_assets, 0);
	}
}

@(test)
asset_bundle_load_allocation_failures_cleanup_and_recover_same_context :: proc (t: ^testing.T)
{
	bytes: [1500]byte;
	asset_load_test_record(t, bytes[:]);
	request_limit: int;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracking: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracking, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracking)};
		ctx: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, {procedure=asset_test_allocator, data=&probe}, 128, 1), physics.Status.Ok);
		probe.requests = 0;
		probe.fail_at = failure;
		bundle: destruction.Loaded_Asset_Bundle;
		read: int;
		status: destruction.Asset_Bundle_Decode_Status;
		bundle, read, status = destruction.asset_bundle_decode(&ctx, bytes[:], asset_load_test_limits());
		if failure == 0
		{
			request_limit = probe.requests;
			testing.expect(t, request_limit > 0);
			testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Ok);
			testing.expect_value(t, destruction.asset_bundle_destroy(&bundle), physics.Status.Ok);
		}
		else
		{
			testing.expectf(t, status == .Allocation_Failed, "failure=%d status=%v", failure, status);
			testing.expect_value(t, read, 0);
			testing.expect_value(t, bundle.storage.memory, nil);
			testing.expect_value(t, ctx.live_assets, 0);
			for power: int = 0; power <= memory.MAXIMUM_SPAN_SIZE_POWER; power += 1
			{
				testing.expect_value(t, ctx.pool.pools[power].free_count, ctx.pool.pools[power].next_slot);
			}
			probe.fail_at = 0;
			bundle, _, status = destruction.asset_bundle_decode(&ctx, bytes[:], asset_load_test_limits());
			testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Ok);
			testing.expect_value(t, destruction.asset_bundle_destroy(&bundle), physics.Status.Ok);
		}
		probe.requests = 0;
		probe.fail_at = 1;
		for repeat: int = 0; repeat < 8; repeat += 1
		{
			bundle, _, status = destruction.asset_bundle_decode(&ctx, bytes[:], asset_load_test_limits());
			if !testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Ok)
			{
				break;
			}
			testing.expect_value(t, destruction.asset_bundle_destroy(&bundle), physics.Status.Ok);
		}
		testing.expect_value(t, probe.requests, 0);
		testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
		testing.expect_value(t, tracking.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracking.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracking);
	}
}

@(test)
asset_bundle_load_preserves_high_chunk_and_bond_ids_without_narrowing :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	count: int = 65540;
	chunks: []destruction.Chunk = make([]destruction.Chunk, count);
	defer delete(chunks);
	for &chunk in chunks
	{
		chunk = asset_test_chunk();
	}
	bonds: [1]destruction.Bond = {asset_test_bond(65538, 65539)};
	asset: destruction.Asset;
	asset, _ = destruction.asset_create(&fixture.ctx, {chunks=chunks, bonds=bonds[:], shape_slots=fixture.slots[:]});
	defer destruction.asset_destroy(&asset);
	size: int;
	size, _ = destruction.asset_bundle_encoded_size(&asset, nil, max(u64));
	bytes: []byte = make([]byte, size);
	defer delete(bytes);
	_, _ = destruction.asset_bundle_encode(&asset, nil, u64(size), bytes);
	bundle: destruction.Loaded_Asset_Bundle;
	read: int;
	status: destruction.Asset_Bundle_Decode_Status;
	bundle, read, status = destruction.asset_bundle_decode(&fixture.ctx, bytes, asset_load_test_limits());
	if !testing.expect_value(t, status, destruction.Asset_Bundle_Decode_Status.Ok)
	{
		return;
	}
	defer destruction.asset_bundle_destroy(&bundle);
	testing.expect_value(t, read, size);
	testing.expect_value(t, len(bundle.asset.chunks), count);
	testing.expect_value(t, len(bundle.render_references), 0);
	testing.expect_value(t, bundle.asset.bonds[0].a, destruction.Chunk_ID(65538));
	testing.expect_value(t, destruction.asset_neighbors(&bundle.asset, 65539)[0].neighbor, destruction.Chunk_ID(65538));
}

Asset_Load_Reader :: struct
{
	data: []byte,
	cycles, requests, errors: int,
}

asset_load_test_reader :: proc (data: rawptr)
{
	reader: ^Asset_Load_Reader = (^Asset_Load_Reader)(data);
	original, temporary: mem.Allocator = context.allocator, context.temp_allocator;
	probe: Asset_Allocation_Probe = {backing=original};
	ctx: cooking.Cooking_Context;
	if cooking.cooking_context_init_with_allocator(&ctx, {procedure=asset_test_allocator, data=&probe}, 128) != .Ok
	{
		reader.errors += 1;
		return;
	}
	context.allocator = {procedure=asset_test_allocator, data=&probe};
	context.temp_allocator = context.allocator;
	defer
	{
		context.allocator = original;
		context.temp_allocator = temporary;
	}
	for cycle: int = -1; cycle < 256; cycle += 1
	{
		if cycle == 0
		{
			probe.requests = 0;
			probe.fail_at = 1;
		}
		bundle: destruction.Loaded_Asset_Bundle;
		read: int;
		status: destruction.Asset_Bundle_Decode_Status;
		bundle, read, status = destruction.asset_bundle_decode(&ctx, reader.data, asset_load_test_limits());
		if status != .Ok
		{
			reader.errors += 1;
			break;
		}
		if read != 1500 || destruction.asset_neighbors(&bundle.asset, 4)[1].neighbor != 3
		{
			reader.errors += 1;
		}
		if destruction.asset_bundle_destroy(&bundle) != .Ok
		{
			reader.errors += 1;
		}
		if reader.errors != 0
		{
			break;
		}
		if cycle >= 0
		{
			reader.cycles += 1;
		}
	}
	reader.requests = probe.requests;
	if cooking.cooking_context_destroy(&ctx) != .Ok
	{
		reader.errors += 1;
	}
}

@(test)
asset_bundle_load_parallel_contexts_share_only_immutable_input :: proc (t: ^testing.T)
{
	bytes: [1500]byte;
	asset_load_test_record(t, bytes[:]);
	readers: [4]Asset_Load_Reader;
	workers: [4]^thread.Thread;
	started: int;
	for &reader, index in readers
	{
		reader.data = bytes[:];
		workers[index] = thread.create_and_start_with_data(&reader, asset_load_test_reader);
		if workers[index] == nil
		{
			break;
		}
		started += 1;
	}
	for worker in workers[:started]
	{
		thread.join(worker);
		thread.destroy(worker);
	}
	testing.expect_value(t, started, len(readers));
	for reader in readers[:started]
	{
		testing.expect_value(t, reader.errors, 0);
		testing.expect_value(t, reader.cycles, 256);
		testing.expect_value(t, reader.requests, 0);
	}
}
