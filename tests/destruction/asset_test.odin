package destruction_tests

import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:runtime"
import "core:math"
import "core:mem"
import "core:simd"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Asset_Test_Fixture :: struct
{
	ctx: cooking.Cooking_Context,
	hull: cooking.Cooked_Hull,
	slots: [1]^cooking.Cooked_Hull,
}

asset_test_fixture_init :: proc (fixture: ^Asset_Test_Fixture) -> physics.Status
{
	status: physics.Status = cooking.cooking_context_init_with_allocator(&fixture.ctx, context.allocator, 128);
	if status != .Ok
	{
		return status;
	}
	points: [8]physics.Vector3;
	for index: int = 0; index < len(points); index += 1
	{
		points[index] = {f32(2 * (index & 1) - 1), f32(2 * ((index >> 1) & 1) - 1), f32(2 * ((index >> 2) & 1) - 1)};
	}
	fixture.hull, status = cooking.cook_hull(&fixture.ctx, points[:]);
	if status != .Ok
	{
		_ = cooking.cooking_context_destroy(&fixture.ctx);
		fixture^ = {};
		return status;
	}
	fixture.slots[0] = &fixture.hull;
	return status;
}

asset_test_fixture_destroy :: proc (fixture: ^Asset_Test_Fixture)
{
	_ = cooking.cooked_hull_destroy(&fixture.hull);
	_ = cooking.cooking_context_destroy(&fixture.ctx);
}

asset_test_chunk :: proc "contextless" (
	parent: destruction.Chunk_ID = destruction.CHUNK_ID_NONE,
	support: destruction.Chunk_Support = .Support,
) -> destruction.Chunk
{
	return {
		local_pose=physics.pose({}), mass=1, material=physics.material_default(),
		shape_slot=0, parent=parent, support=support, anchor=.Free,
	};
}

asset_test_bond :: proc "contextless" (a, b: destruction.Chunk_ID) -> destruction.Bond
{
	return {a=a, b=b, centroid={1, 2, 3}, normal={3, 4, 0}, area=2, strength=5};
}

@(test)
asset_rejects_invalid_bonds_and_overlapping_chunk_coverage :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	for variant: int = 0; variant < 39; variant += 1
	{
		// exact cover: root -> {1, 2 -> {3, 4}}. only 1, 3 and 4 are support
		chunks: [5]destruction.Chunk = {
			asset_test_chunk(destruction.CHUNK_ID_NONE, .None), asset_test_chunk(0),
			asset_test_chunk(0, .None), asset_test_chunk(2), asset_test_chunk(2),
		};
		bonds: [2]destruction.Bond = {asset_test_bond(1, 3), asset_test_bond(4, 3)};
		expected: destruction.Asset_Status = .Invalid_Bond;
		switch variant
		{
			case 0: bonds[0].a = -1;
			case 1: bonds[0].b = 5;
			case 2: bonds[0].b = bonds[0].a;
			case 3: bonds[0].a = 0;
			case 4: bonds[0].b = 2;
			case 5: bonds[0].area = 0;
			case 6: bonds[0].area = -1;
			case 7: bonds[0].area = math.inf_f32(1);
			case 8: bonds[0].area = math.nan_f32();
			case 9: bonds[0].strength = 0;
			case 10: bonds[0].strength = -1;
			case 11: bonds[0].strength = math.inf_f32(1);
			case 12: bonds[0].normal = {};
			case 13: bonds[0].normal.y = math.nan_f32();
			case 14: bonds[0].normal.z = math.inf_f32(-1);
			case 15: bonds[0].centroid.x = math.nan_f32();
			case 16: bonds[0].centroid.z = math.inf_f32(1);
			case 17:
				bonds[1] = bonds[0];
				expected = .Duplicate_Bond;
			case 18:
				bonds[1] = asset_test_bond(3, 1);
				expected = .Duplicate_Bond;
			case 19:
				chunks[0].support = .Support;
				expected = .Invalid_Hierarchy;
			case 20:
				chunks[2].support = .Support;
				expected = .Invalid_Hierarchy;
			case 21:
				chunks[3].support = .None;
				expected = .Invalid_Hierarchy;
			case 22:
				chunks[0].parent = 1;
				expected = .Invalid_Hierarchy;
			case 23:
				chunks[3].parent = 3;
				expected = .Invalid_Hierarchy;
			case 24:
				chunks[3].parent = -2;
				expected = .Invalid_Hierarchy;
			case 25:
				chunks[2].anchor = .World;
				expected = .Invalid_Hierarchy;
			case 26:
				chunks[1].shape_slot = -1;
				expected = .Invalid_Chunk;
			case 27:
				chunks[1].shape_slot = 1;
				expected = .Invalid_Chunk;
			case 28:
				chunks[1].mass = 0;
				expected = .Invalid_Chunk;
			case 29:
				chunks[1].mass = math.nan_f32();
				expected = .Invalid_Chunk;
			case 30:
				chunks[1].mass = math.inf_f32(1);
				expected = .Invalid_Chunk;
			case 31:
				chunks[1].local_pose.position.y = math.inf_f32(1);
				expected = .Invalid_Chunk;
			case 32:
				chunks[1].local_pose.orientation = {};
				expected = .Invalid_Chunk;
			case 33:
				chunks[1].local_pose.orientation.w = 2;
				expected = .Invalid_Chunk;
			case 34:
				chunks[1].support = destruction.Chunk_Support(255);
				expected = .Invalid_Chunk;
			case 35:
				chunks[1].anchor = destruction.Chunk_Anchor(255);
				expected = .Invalid_Chunk;
			case 36:
				chunks[1].material.friction = -1;
				expected = .Invalid_Material;
			case 37:
				chunks[1].material.spring.angular_frequency = 0;
				expected = .Invalid_Material;
			case 38:
				chunks[1].material.maximum_recovery_velocity = math.nan_f32();
				expected = .Invalid_Material;
		}
		asset: destruction.Asset;
		status: destruction.Asset_Status;
		asset, status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
		testing.expectf(t, status == expected, "case=%d expected=%v actual=%v", variant, expected, status);
		testing.expect_value(t, asset.state, destruction.Asset_State.Empty);
		testing.expect_value(t, asset.storage.memory, nil);
		testing.expect_value(t, fixture.ctx.live_assets, 1);
		// every rejection must permit a valid creation in the same pool
		valid_chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
		valid_bonds: [1]destruction.Bond = {asset_test_bond(0, 1)};
		asset, status = destruction.asset_create(&fixture.ctx, {chunks=valid_chunks[:], bonds=valid_bonds[:], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, status, destruction.Asset_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
	}
}

@(test)
asset_csr_preserves_bond_identity_and_copies_descriptors :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	// reversed pairs and deliberately shuffled neighbor order exercise
	// canonicalization without changing externally meaningful Bond_ID values
	chunks: [6]destruction.Chunk;
	for index: int = 0; index < len(chunks); index += 1
	{
		chunks[index] = asset_test_chunk();
		chunks[index].local_pose.position.x = f32(index * 3);
	}
	chunks[4].anchor = .World;
	bonds: [6]destruction.Bond = {
		asset_test_bond(3, 0), asset_test_bond(2, 4), asset_test_bond(0, 2),
		asset_test_bond(1, 0), asset_test_bond(4, 3), asset_test_bond(1, 4),
	};
	original_chunks: [6]destruction.Chunk = chunks;
	original_bonds: [6]destruction.Bond = bonds;
	asset: destruction.Asset;
	status: destruction.Asset_Status;
	asset, status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	testing.expect_value(t, fixture.ctx.live_assets, 2);
	testing.expect_value(t, cooking.cooking_context_clear(&fixture.ctx), physics.Status.Shape_In_Use);
	// immutable owned metadata is independent of all three input arrays
	testing.expect_value(t, chunks, original_chunks);
	testing.expect_value(t, bonds, original_bonds);
	chunks = {};
	bonds = {};
	fixture.slots[0] = nil;
	testing.expect_value(t, asset.shape_slots[0], &fixture.hull);
	testing.expect_value(t, asset.support_chunk_count, i32(6));
	testing.expect_value(t, asset.chunks[4].anchor, destruction.Chunk_Anchor.World);
	seen: [6]int;
	for node: int = 0; node < len(asset.chunks); node += 1
	{
		testing.expect_value(t, asset.chunks[node], original_chunks[node]);
		row: []destruction.Adjacency_Entry = destruction.asset_neighbors(&asset, destruction.Chunk_ID(node));
		expected_degree: int = 0;
		for input: int = 0; input < len(original_bonds); input += 1
		{
			if original_bonds[input].a == destruction.Chunk_ID(node) || original_bonds[input].b == destruction.Chunk_ID(node)
			{
				expected_degree += 1;
			}
		}
		testing.expect_value(t, len(row), expected_degree);
		previous: destruction.Chunk_ID = -1;
		for entry: int = 0; entry < len(row); entry += 1
		{
			edge: destruction.Adjacency_Entry = row[entry];
			testing.expect(t, edge.neighbor > previous);
			previous = edge.neighbor;
			bond: destruction.Bond = original_bonds[int(edge.bond)];
			expected_neighbor: destruction.Chunk_ID = bond.a;
			if bond.a == destruction.Chunk_ID(node)
			{
				expected_neighbor = bond.b;
			}
			testing.expect_value(t, edge.neighbor, expected_neighbor);
			seen[int(edge.bond)] += 1;
		}
	}
	for index: int = 0; index < len(asset.bonds); index += 1
	{
		testing.expect_value(t, seen[index], 2);
		bond: destruction.Bond = asset.bonds[index];
		testing.expect(t, bond.a < bond.b);
		sign: f64 = 1;
		if original_bonds[index].a > original_bonds[index].b
		{
			sign = -1;
		}
		testing.expect(t, math.abs(f64(bond.normal.x) - 0.6 * sign) < 1e-7);
		testing.expect(t, math.abs(f64(bond.normal.y) - 0.8 * sign) < 1e-7);
		testing.expect_value(t, bond.centroid, original_bonds[index].centroid);
		testing.expect_value(t, bond.area, original_bonds[index].area);
		testing.expect_value(t, bond.strength, original_bonds[index].strength);
	}
	// plain independent consumers share the same graph without topology copies
	first: []destruction.Adjacency_Entry = destruction.asset_neighbors(&asset, 0);
	second: []destruction.Adjacency_Entry = destruction.asset_neighbors(&asset, 0);
	testing.expect_value(t, raw_data(first), raw_data(second));
	testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
	testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Disposed);
	testing.expect_value(t, cooking.cooked_hull_validate(&fixture.hull), physics.Status.Ok);
	testing.expect_value(t, fixture.ctx.live_assets, 1);
}

@(test)
asset_accepts_exact_hierarchy_cover_and_unbonded_chunks :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	for coverage: int = 0; coverage < 3; coverage += 1
	{
		chunks: [6]destruction.Chunk = {
			asset_test_chunk(destruction.CHUNK_ID_NONE, .None), asset_test_chunk(0, .None),
			asset_test_chunk(0, .None), asset_test_chunk(1, .None), asset_test_chunk(1, .None), asset_test_chunk(2, .None),
		};
		expected_supports: i32;
		switch coverage
		{
			case 0:
				chunks[0].support = .Support;
				chunks[0].anchor = .World;
				expected_supports = 1;
			case 1:
				chunks[1].support = .Support;
				chunks[2].support = .Support;
				expected_supports = 2;
			case 2:
				chunks[3].support = .Support;
				chunks[4].support = .Support;
				chunks[5].support = .Support;
				expected_supports = 3;
		}
		asset: destruction.Asset;
		status: destruction.Asset_Status;
		asset, status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, status, destruction.Asset_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, asset.support_chunk_count, expected_supports);
		for node: int = 0; node < len(chunks); node += 1
		{
			testing.expect_value(t, len(destruction.asset_neighbors(&asset, destruction.Chunk_ID(node))), 0);
		}
		testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
	}
	// long hierarchy is iterative, with no fixed-depth or recursion limit
	deep: []destruction.Chunk = make([]destruction.Chunk, 4096);
	defer delete(deep);
	for index: int = 0; index < len(deep); index += 1
	{
		deep[index] = asset_test_chunk(destruction.Chunk_ID(index - 1), .None);
	}
	deep[len(deep) - 1].support = .Support;
	asset: destruction.Asset;
	status: destruction.Asset_Status;
	asset, status = destruction.asset_create(&fixture.ctx, {chunks=deep, shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, status, destruction.Asset_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, asset.support_chunk_count, i32(1));
	testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
}

@(test)
asset_rejects_invalid_cooked_references_and_normalizes_extreme_bonds :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	bonds: [1]destruction.Bond = {asset_test_bond(1, 0)};
	for variant: int = 0; variant < 8; variant += 1
	{
		cooked: cooking.Cooked_Hull = fixture.hull;
		slots: [1]^cooking.Cooked_Hull = {&cooked};
		saved_point: wide.Vector3_Wide = fixture.hull.hull.points.memory[0];
		saved_plane: simulation.Hull_Bounding_Plane_Bundle = fixture.hull.hull.bounding_planes.memory[0];
		switch variant
		{
			case 0: slots[0] = nil;
			case 1: cooked.state = .Disposed;
			case 2: cooked.owner = nil;
			case 3: cooked.center.x = math.nan_f32();
			case 4: cooked.hull.points.length = 0;
			case 5: cooked.hull.bounding_planes.length = 0;
			case 6: cooked.hull.points.memory[0].x = simd.replace(cooked.hull.points.memory[0].x, 0, math.inf_f32(1));
			case 7: cooked.hull.bounding_planes.memory[0].offset = simd.replace(cooked.hull.bounding_planes.memory[0].offset, 0, math.nan_f32());
		}
		asset: destruction.Asset;
		status: destruction.Asset_Status;
		asset, status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=slots[:]});
		testing.expectf(t, status == .Invalid_Shape, "shape case=%d status=%v", variant, status);
		testing.expect_value(t, asset.state, destruction.Asset_State.Empty);
		testing.expect_value(t, fixture.ctx.live_assets, 1);
		fixture.hull.hull.points.memory[0] = saved_point;
		fixture.hull.hull.bounding_planes.memory[0] = saved_plane;
	}
	scales: [4]f32 = {1e-38, 1, 1e30, f32(math.F32_MAX)};
	for index: int = 0; index < len(scales); index += 1
	{
		bonds[0].normal = {scales[index], -scales[index], scales[index]};
		asset: destruction.Asset;
		status: destruction.Asset_Status;
		asset, status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, status, destruction.Asset_Status.Ok)
		{
			return;
		}
		expected: f64 = 1 / math.sqrt(f64(3));
		testing.expect(t, math.abs(f64(asset.bonds[0].normal.x) + expected) < 1e-7);
		testing.expect(t, math.abs(f64(asset.bonds[0].normal.y) - expected) < 1e-7);
		testing.expect(t, math.abs(f64(asset.bonds[0].normal.z) + expected) < 1e-7);
		testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
	}
}

Asset_Allocation_Probe :: struct
{
	backing: mem.Allocator,
	requests: int,
	fail_at: int,
}

asset_test_allocator :: proc (
	data: rawptr, mode: mem.Allocator_Mode, size, alignment: int,
	old_memory: rawptr, old_size: int,
	location: runtime.Source_Code_Location = #caller_location,
) -> ([]byte, mem.Allocator_Error)
{
	probe: ^Asset_Allocation_Probe = (^Asset_Allocation_Probe)(data);
	if mode == .Alloc || mode == .Alloc_Non_Zeroed || mode == .Resize || mode == .Resize_Non_Zeroed
	{
		probe.requests += 1;
		if probe.fail_at > 0 && probe.requests >= probe.fail_at
		{
			return nil, .Out_Of_Memory;
		}
	}
	return probe.backing.procedure(probe.backing.data, mode, size, alignment, old_memory, old_size, location);
}

@(test)
asset_capacity_failure_cleanup_and_warm_reuse_preserve_ownership :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	setup_requests: int;
	for failure: int = 0; failure <= setup_requests; failure += 1
	{
		tracking: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracking, context.allocator);
		defer mem.tracking_allocator_destroy(&tracking);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracking), fail_at=failure};
		candidate: Asset_Test_Fixture;
		status: physics.Status;
		{
			context.allocator = {procedure=asset_test_allocator, data=&probe};
			status = asset_test_fixture_init(&candidate);
		}
		if failure == 0
		{
			setup_requests = probe.requests;
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect(t, setup_requests > 0);
		}
		else
		{
			testing.expectf(t, status != .Ok, "fixture setup failure=%d status=%v", failure, status);
		}
		if status == .Ok
		{
			asset_test_fixture_destroy(&candidate);
		}
		else
		{
			testing.expect_value(t, candidate.ctx.state, cooking.Cooking_Context_State.Uninitialized);
			testing.expect_value(t, candidate.hull.state, cooking.Cooked_Asset_State.Empty);
			testing.expect_value(t, candidate.slots[0], nil);
		}
		testing.expect_value(t, tracking.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracking.allocation_map), 0);
		testing.expect_value(t, len(tracking.bad_free_array), 0);
	}
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	bonds: [1]destruction.Bond = {asset_test_bond(0, 1)};
	request_limit: int = 0;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		ctx: cooking.Cooking_Context;
		if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, {procedure=asset_test_allocator, data=&probe}, 128, 1), physics.Status.Ok)
		{
			mem.tracking_allocator_destroy(&tracker);
			return;
		}
		probe.requests = 0;
		probe.fail_at = failure;
		asset: destruction.Asset;
		status: destruction.Asset_Status;
		asset, status = destruction.asset_create(&ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
		if failure == 0
		{
			testing.expect_value(t, status, destruction.Asset_Status.Ok);
			request_limit = probe.requests;
			testing.expect(t, request_limit > 0);
			testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
		}
		else
		{
			testing.expectf(t, status == .Capacity_Missing, "failure=%d status=%v", failure, status);
			testing.expect_value(t, asset.storage.memory, nil);
			testing.expect_value(t, ctx.live_assets, 0);
			for power: int = 0; power <= memory.MAXIMUM_SPAN_SIZE_POWER; power += 1
			{
				testing.expect_value(t, ctx.pool.pools[power].free_count, ctx.pool.pools[power].next_slot);
			}
			probe.fail_at = 0;
			asset, status = destruction.asset_create(&ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
			testing.expect_value(t, status, destruction.Asset_Status.Ok);
			testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
		}
		// warm create, graph reads, invalid-input cleanup and destruction need
		// no allocation. a rejecting allocator makes hidden requests observable
		probe.requests = 0;
		probe.fail_at = 1;
		for repeat: int = 0; repeat < 32; repeat += 1
		{
			asset, status = destruction.asset_create(&ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
			if !testing.expect_value(t, status, destruction.Asset_Status.Ok)
			{
				break;
			}
			testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Shape_In_Use);
			for read: int = 0; read < 64; read += 1
			{
				testing.expect_value(t, destruction.asset_neighbors(&asset, 0)[0].neighbor, destruction.Chunk_ID(1));
			}
			testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
			bonds[0].b = 0;
			asset, status = destruction.asset_create(&ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
			testing.expect_value(t, status, destruction.Asset_Status.Invalid_Bond);
			bonds[0].b = 1;
		}
		testing.expect_value(t, probe.requests, 0);
		testing.expect_value(t, ctx.live_assets, 0);
		testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
		testing.expect_value(t, tracker.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracker.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
	// the default legacy context cannot guarantee allocation-free returns
	legacy: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&legacy, 128), physics.Status.Ok);
	asset: destruction.Asset;
	status: destruction.Asset_Status;
	asset, status = destruction.asset_create(&legacy, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	testing.expect_value(t, status, destruction.Asset_Status.Invalid_Context);
	testing.expect_value(t, asset.state, destruction.Asset_State.Empty);
	testing.expect_value(t, cooking.cooking_context_destroy(&legacy), physics.Status.Ok);
}

@(test)
asset_large_ids_and_byte_limits_do_not_narrow_or_wrap :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	count: int = 65540;
	chunks: []destruction.Chunk = make([]destruction.Chunk, count);
	bonds: []destruction.Bond = make([]destruction.Bond, count - 1);
	defer delete(chunks);
	defer delete(bonds);
	for index: int = 0; index < count; index += 1
	{
		chunks[index] = asset_test_chunk();
		if index > 0
		{
			// reverse order forces actual sorting of a high-degree CSR row
			bonds[index - 1] = asset_test_bond(destruction.Chunk_ID(count - index), 0);
		}
	}
	asset: destruction.Asset;
	status: destruction.Asset_Status;
	asset, status = destruction.asset_create(&fixture.ctx, {chunks=chunks, bonds=bonds, shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, status, destruction.Asset_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, len(asset.adjacency), 2 * len(bonds));
	center: []destruction.Adjacency_Entry = destruction.asset_neighbors(&asset, 0);
	testing.expect_value(t, len(center), count - 1);
	for index: int = 1; index < count; index += 1
	{
		expected_bond: destruction.Bond_ID = destruction.Bond_ID(count - index - 1);
		testing.expect_value(t, center[index - 1].neighbor, destruction.Chunk_ID(index));
		testing.expect_value(t, center[index - 1].bond, expected_bond);
		leaf: []destruction.Adjacency_Entry = destruction.asset_neighbors(&asset, destruction.Chunk_ID(index));
		if !testing.expect_value(t, len(leaf), 1)
		{
			break;
		}
		testing.expect_value(t, leaf[0].neighbor, destruction.Chunk_ID(0));
		testing.expect_value(t, leaf[0].bond, expected_bond);
	}
	testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
	// count-only sizing rejects extreme inputs before multiplication/read
	limits: [5]int = {1 << 30, int(max(i32)), int(max(i32)) + 1, max(int) / 2 + 1, max(int)};
	for index: int = 0; index < len(limits); index += 1
	{
		layout: destruction.Asset_Layout;
		layout, status = destruction.asset_storage_layout(limits[index], 0, 1);
		testing.expect_value(t, status, destruction.Asset_Status.Capacity_Missing);
		testing.expect_value(t, layout.byte_count, 0);
		_, status = destruction.asset_storage_layout(1, limits[index], 1);
		testing.expect_value(t, status, destruction.Asset_Status.Capacity_Missing);
		_, status = destruction.asset_storage_layout(1, 0, limits[index]);
		testing.expect_value(t, status, destruction.Asset_Status.Capacity_Missing);
	}
	// each individually valid stream can still exceed the combined byte cap
	maximum_bytes: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	_, status = destruction.asset_storage_layout(maximum_bytes / size_of(destruction.Chunk), 1, 1);
	testing.expect_value(t, status, destruction.Asset_Status.Capacity_Missing);
	_, status = destruction.asset_storage_layout(0, 0, 1);
	testing.expect_value(t, status, destruction.Asset_Status.Invalid_Description);
	_, status = destruction.asset_storage_layout(1, -1, 1);
	testing.expect_value(t, status, destruction.Asset_Status.Invalid_Description);
	_, status = destruction.asset_storage_layout(1, 0, 0);
	testing.expect_value(t, status, destruction.Asset_Status.Invalid_Description);
}

Asset_Read_Job :: struct
{
	asset: ^destruction.Asset,
	checksum: u64,
}

asset_test_read_worker :: proc (data: rawptr)
{
	job: ^Asset_Read_Job = (^Asset_Read_Job)(data);
	sum: u64 = 0;
	for repetition: int = 0; repetition < 256; repetition += 1
	{
		for node: int = 0; node < len(job.asset.chunks); node += 1
		{
			row: []destruction.Adjacency_Entry = destruction.asset_neighbors(job.asset, destruction.Chunk_ID(node));
			for index: int = 0; index < len(row); index += 1
			{
				sum += u64(node + 1) * u64(i32(row[index].neighbor) + 1) + u64(i32(row[index].bond) + 1);
			}
		}
	}
	job.checksum = sum;
}

@(test)
asset_shared_readers_and_multiple_assets_have_independent_lifetimes :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [32]destruction.Chunk;
	bonds: [31]destruction.Bond;
	for index: int = 0; index < len(chunks); index += 1
	{
		chunks[index] = asset_test_chunk();
		if index > 0
		{
			bonds[index - 1] = asset_test_bond(destruction.Chunk_ID(index), destruction.Chunk_ID(index - 1));
		}
	}
	asset_a, asset_b: destruction.Asset;
	status: destruction.Asset_Status;
	asset_a, status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset_a);
	asset_b, status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset_b);
	testing.expect_value(t, fixture.ctx.live_assets, 3);
	testing.expect(t, asset_a.storage.memory != asset_b.storage.memory);
	testing.expect_value(t, asset_a.shape_slots[0], asset_b.shape_slots[0]);
	testing.expect_value(t, destruction.asset_destroy(&asset_a), destruction.Asset_Status.Ok);
	// reusing the released metadata must not change the other asset or hull
	chunks[0].anchor = .World;
	asset_a, status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	testing.expect_value(t, status, destruction.Asset_Status.Ok);
	testing.expect_value(t, asset_b.chunks[0].anchor, destruction.Chunk_Anchor.Free);
	jobs: [4]Asset_Read_Job;
	workers: [4]^thread.Thread;
	started: int = 0;
	for index: int = 0; index < len(jobs); index += 1
	{
		jobs[index].asset = &asset_b;
		workers[index] = thread.create_and_start_with_data(&jobs[index], asset_test_read_worker);
		if !testing.expect(t, workers[index] != nil)
		{
			break;
		}
		started += 1;
	}
	// every directed edge contributes this independently derived amount
	expected: u64 = 0;
	for edge: int = 0; edge < len(bonds); edge += 1
	{
		expected += 2 * (u64(i32(bonds[edge].a) + 1) * u64(i32(bonds[edge].b) + 1) + u64(edge + 1));
	}
	expected *= 256;
	for index: int = 0; index < started; index += 1
	{
		thread.join(workers[index]);
		thread.destroy(workers[index]);
		testing.expect_value(t, jobs[index].checksum, expected);
	}
	testing.expect_value(t, cooking.cooked_hull_validate(&fixture.hull), physics.Status.Ok);
}
