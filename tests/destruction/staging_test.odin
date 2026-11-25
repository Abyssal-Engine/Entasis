package destruction_tests

import "core:mem"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Staging_Test_Topology :: enum u8
{
	Connected,
	Separate_Pairs,
}

Staging_Test_Fixture :: struct
{
	cooked: Asset_Test_Fixture,
	split: Split_Test_State,
	pool: physics.Buffer_Pool,
	world: physics.World,
	parent: physics.Body_Handle,
	parent_child_count: int,
	parent_hull, parent_shape: physics.Shape_Handle,
	plan: destruction.Split_Plan,
	target: destruction.Staging_Target,
	cache: destruction.Shape_Cache,
	stage: destruction.Shape_Stage,
	cache_backing: [2]physics.Shape_Handle,
	body_backing: [4]physics.Body_State,
	shape_backing: [4]physics.Shape_Handle,
	slot_backing: [2]i32,
	child_backing: [4]physics.Compound_Child,
}

staging_test_init :: proc (
	t: ^testing.T, state: ^Staging_Test_Fixture, allocator: mem.Allocator = context.allocator,
	topology: Staging_Test_Topology = .Connected,
	anchor_mask: u32 = 0, anchor_policy: destruction.Anchor_Policy = .Reject_Anchored,
	first_breaks: []destruction.Bond_ID = nil, gravity: physics.Vector3 = {},
) -> physics.Status
{
	status: physics.Status = asset_test_fixture_init(&state.cooked);
	if status != .Ok
	{
		return status;
	}
	_ = cooking.cooked_hull_destroy(&state.cooked.hull);
	points: [8]physics.Vector3;
	for index: int = 0; index < 8; index += 1
	{
		points[index] = {19 + f32(2 * (index & 1) - 1) * 0.5,
			-11 + f32(2 * ((index >> 1) & 1) - 1), 7 + f32(2 * ((index >> 2) & 1) - 1) * 1.5};
	}
	state.cooked.hull, status = cooking.cook_hull(&state.cooked.ctx, points[:]);
	if status != .Ok
	{
		return status;
	}
	chunks: [4]destruction.Chunk;
	positions: [4]physics.Vector3 = {{4093, -2048, 8192}, {4095, -2047, 8192}, {4098, -2048, 8193}, {4101, -2049, 8192}};
	rotations: [4]physics.Quaternion = {{0, 0, 0.25881904, 0.9659258}, {0.38268343, 0, 0, 0.9238795}, {0, 0.5, 0, 0.8660254}, {w=1}};
	for index: int = 0; index < 4; index += 1
	{
		chunks[index] = asset_test_chunk();
		chunks[index].local_pose = physics.pose(positions[index], rotations[index]);
		chunks[index].mass = f32(index + 1);
		chunks[index].shape_slot = i32(index / 2);
		if anchor_mask & (u32(1) << uint(index)) != 0
		{
			chunks[index].anchor = .World;
		}
	}
	slots: [2]^cooking.Cooked_Hull = {&state.cooked.hull, &state.cooked.hull};
	bonds: [3]destruction.Bond = {asset_test_bond(0, 1), asset_test_bond(1, 2), asset_test_bond(2, 3)};
	bond_count: int = 3;
	if topology == .Separate_Pairs
	{
		bonds[1] = asset_test_bond(2, 3);
		bond_count = 2;
	}
	if split_test_setup(t, &state.split, &state.cooked.ctx, slots[:], chunks[:], bonds[:bond_count]) != .Ok
	{
		return .Invalid_Description;
	}
	status = physics.buffer_pool_init_with_allocator(&state.pool, allocator, 128, 1);
	if status != .Ok
	{
		return status;
	}
	description: physics.World_Description = physics.world_description_default();
	description.gravity = gravity;
	description.threading.worker_count = 1;
	description.allocator = allocator;
	description.capacity.shapes_per_type = 1;
	status = physics.world_init_with_pool_and_allocation_scope(&state.world, description, &state.pool, .All_Owned);
	if status != .Ok
	{
		return status;
	}
	state.parent_hull, status = physics.shape_import_convex_hull(&state.world, &state.cooked.hull.hull);
	if status != .Ok
	{
		return status;
	}
	members: [4]destruction.Chunk_ID = {0, 1, 2, 3};
	state.parent_child_count = 2 if topology == .Separate_Pairs else 4;
	mass: f64;
	center: Split_Test_Vector;
	tensor: Split_Test_Matrix;
	mass, center, tensor = split_test_reference(chunks[:], members[:state.parent_child_count], {0.5, 1, 1.5});
	children: [4]physics.Compound_Child;
	for chunk, index in chunks[:state.parent_child_count]
	{
		children[index] = physics.compound_child(state.parent_hull, {
			position={f32(f64(chunk.local_pose.position.x) - center[0]), f32(f64(chunk.local_pose.position.y) - center[1]), f32(f64(chunk.local_pose.position.z) - center[2])},
			orientation=chunk.local_pose.orientation,
		});
	}
	state.parent_shape, status = physics.shape_import_compound(&state.world, children[:state.parent_child_count]);
	if status != .Ok
	{
		return status;
	}
	parent: physics.Body_State = split_test_parent(chunks[:], members[:state.parent_child_count], {0.5, 1, 1.5},
		physics.pose({10, 20, 30}, {0, 0.25881904, 0, 0.9659258}), physics.velocity({1, 2, 3}, {-0.1, 0.2, 0.3}));
	parent.collidable.shape = state.parent_shape;
	if anchor_policy != .Reject_Anchored
	{
		parent.local_inertia = {};
		if anchor_policy == .Fixed
		{
			parent.velocity = {};
		}
	}
	state.parent, status = physics.body_add(&state.world, parent);
	if status != .Ok
	{
		return status;
	}
	stage_status: destruction.Staging_Status;
	state.cache, stage_status = destruction.shape_cache_bind(&state.world, &state.split.asset, state.cache_backing[:]);
	if !testing.expect_value(t, stage_status, destruction.Staging_Status.Ok)
	{
		return .Invalid_Description;
	}
	state.stage = {bodies=state.body_backing[:], shapes=state.shape_backing[:], new_slots=state.slot_backing[:], children=state.child_backing[:]};
	state.target, parent, stage_status = destruction.staging_target_capture(&state.world, state.parent);
	testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
	breaks: [2]destruction.Bond_ID = {1, 2};
	break_count: int = 2;
	if topology == .Separate_Pairs
	{
		breaks[0] = 0;
		break_count = 1;
	}
	selected_breaks: []destruction.Bond_ID = breaks[:break_count];
	if len(first_breaks) > 0
	{
		selected_breaks = first_breaks;
	}
	changes: []destruction.Component_Change = split_test_break(t, &state.split, selected_breaks);
	split_status: destruction.Split_Status;
	state.plan, split_status = destruction.split_plan_prepare(state.split.instances[:], state.split.id, state.split.mass_data, parent, changes, state.split.workspace, anchor_policy);
	testing.expect_value(t, split_status, destruction.Split_Status.Ok);
	return .Ok if split_status == .Ok else .Invalid_Description;
}

staging_test_destroy :: proc (state: ^Staging_Test_Fixture)
{
	if state.stage.state != .Empty
	{
		_ = destruction.shape_stage_discard(&state.world, &state.stage);
	}
	if state.cache.state == .Ready
	{
		_ = destruction.shape_cache_destroy(&state.world, &state.cache);
	}
	if state.world != nil
	{
		_ = physics.world_destroy(&state.world);
	}
	if state.pool.state == .Ready
	{
		_ = physics.buffer_pool_destroy(&state.pool);
	}
	split_test_destroy(&state.split);
	asset_test_fixture_destroy(&state.cooked);
}

staging_test_prepare :: proc (state: ^Staging_Test_Fixture) -> destruction.Staging_Status
{
	return destruction.shape_stage_prepare(&state.world, &state.cache, state.target,
		state.split.instances[:], state.plan, state.split.workspace, &state.stage);
}

staging_test_refresh :: proc (t: ^testing.T, state: ^Staging_Test_Fixture)
{
	parent: physics.Body_State;
	status: destruction.Staging_Status;
	state.target, parent, status = destruction.staging_target_capture(&state.world, state.parent);
	testing.expect_value(t, status, destruction.Staging_Status.Ok);
	testing.expect_value(t, parent, state.plan.parent);
}

staging_test_counts :: proc (t: ^testing.T, state: ^Staging_Test_Fixture) -> [3]int
{
	simulation_value: ^physics.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&state.world);
	testing.expect_value(t, status, physics.Status.Ok);
	registry: ^simulation.Shape_Registry = simulation.simulation_shape_registry(simulation_value);
	view: physics.Active_Body_View;
	view, status = physics.active_body_view(&state.world);
	testing.expect_value(t, status, physics.Status.Ok);
	return {registry.batches[simulation.CONVEX_HULL_TYPE_ID].active_count,
		registry.batches[simulation.COMPOUND_TYPE_ID].active_count, view.count};
}

staging_test_parent_intact :: proc (t: ^testing.T, state: ^Staging_Test_Fixture)
{
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&state.world, state.parent);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, body, state.plan.parent);
	info: physics.Shape_Info;
	info, status = physics.shape_inspect(&state.world, state.parent_hull);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, info.reference_count, state.parent_child_count);
	info, status = physics.shape_inspect(&state.world, state.parent_shape);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, info.reference_count, 1);
}

@(test)
staged_shapes_preserve_local_rotation_mass_motion_and_parent :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	if !testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, state.stage.body_count, 3);
	testing.expect_value(t, state.stage.shape_count, 2);
	testing.expect_value(t, state.stage.new_count, 2);
	testing.expect_value(t, state.cache.state, destruction.Shape_Cache_State.In_Use);
	testing.expect_value(t, destruction.shape_cache_destroy(&state.world, &state.cache), destruction.Staging_Status.In_Use);
	for piece, index in state.split.workspace.pieces[:int(state.plan.piece_count)]
	{
		body: physics.Body_State = state.stage.bodies[index];
		handle: physics.Shape_Handle = body.collidable.shape;
		body.collidable.shape = physics.shape_handle_invalid();
		testing.expect_value(t, body, piece.body);
		info: physics.Shape_Info;
		status: physics.Status;
		info, status = physics.shape_inspect(&state.world, handle);
		testing.expect_value(t, status, physics.Status.Ok);
		if index == 2
		{
			testing.expect_value(t, info.type_id, physics.SHAPE_TYPE_CONVEX_HULL);
			testing.expect_value(t, handle, state.cache.handles[1]);
		}
		else
		{
			compound: ^physics.Compound;
			compound, status = physics.shape_borrow_typed(&state.world, handle, physics.Compound);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, compound.children.length, piece.members.count);
			for child: int = 0; child < int(piece.members.count); child += 1
			{
				chunk: destruction.Chunk = state.split.asset.chunks[int(state.split.workspace.members[int(piece.members.start) + child])];
				testing.expect_value(t, compound.children.memory[child].local_orientation, chunk.local_pose.orientation);
			}
		}
		// independent f64 corner transforms, not the production bounds method
		minimum: Split_Test_Vector = {1e30, 1e30, 1e30};
		maximum: Split_Test_Vector = {-1e30, -1e30, -1e30};
		for member: int = 0; member < int(piece.members.count); member += 1
		{
			chunk: destruction.Chunk = state.split.asset.chunks[int(state.split.workspace.members[int(piece.members.start) + member])];
			local: Split_Test_Vector = split_test_vector(chunk.local_pose.position) - split_test_vector(state.plan.asset_origin) - split_test_vector(piece.local_center);
			for corner: int = 0; corner < 8; corner += 1
			{
				point: Split_Test_Vector = {f64(2 * (corner & 1) - 1) * 0.5, f64(2 * ((corner >> 1) & 1) - 1), f64(2 * ((corner >> 2) & 1) - 1) * 1.5};
				point = split_test_transform(split_test_rotation(body.pose.orientation), local + split_test_transform(split_test_rotation(chunk.local_pose.orientation), point));
				for axis: int = 0; axis < 3; axis += 1
				{
					minimum[axis] = min(minimum[axis], point[axis]);
					maximum[axis] = max(maximum[axis], point[axis]);
				}
			}
		}
		bounds: physics.Shape_Bounds;
		bounds, status = physics.shape_bounds(&state.world, handle, body.pose.orientation);
		testing.expect_value(t, status, physics.Status.Ok);
		actual_min: Split_Test_Vector = split_test_vector(bounds.min);
		actual_max: Split_Test_Vector = split_test_vector(bounds.max);
		for axis: int = 0; axis < 3; axis += 1
		{
			split_test_close(t, actual_min[axis], minimum[axis], 1);
			split_test_close(t, actual_max[axis], maximum[axis], 1);
		}
	}
	for handle in state.cache.handles
	{
		imported: ^physics.Convex_Hull;
		status: physics.Status;
		imported, status = physics.shape_borrow_typed(&state.world, handle, physics.Convex_Hull);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, imported.points.memory != state.cooked.hull.hull.points.memory);
		testing.expect(t, imported.bounding_planes.memory != state.cooked.hull.hull.bounding_planes.memory);
		testing.expect(t, imported.face_start_indices.memory != state.cooked.hull.hull.face_start_indices.memory);
		testing.expect(t, imported.face_vertex_indices.memory != state.cooked.hull.hull.face_vertex_indices.memory);
	}
	staging_test_parent_intact(t, &state);
	testing.expect_value(t, staging_test_counts(t, &state), [3]int{3, 3, 1});
	testing.expect_value(t, destruction.shape_stage_discard(&state.world, &state.stage), destruction.Staging_Status.Ok);
	testing.expect_value(t, staging_test_counts(t, &state), [3]int{3, 1, 1});
	staging_test_refresh(t, &state);
	cached: [2]physics.Shape_Handle = state.cache_backing;
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, state.stage.new_count, 0);
	testing.expect_value(t, state.cache_backing, cached);
}

@(test)
staged_shape_failure_leaves_parent_and_references_valid :: proc (t: ^testing.T)
{
	request_limit: int = 0;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		state: Staging_Test_Fixture;
		if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
		{
			staging_test_destroy(&state);
			mem.tracking_allocator_destroy(&tracker);
			return;
		}
		before: [3]int = staging_test_counts(t, &state);
		staging_test_refresh(t, &state);
		probe.requests = 0;
		probe.fail_at = failure;
		status: destruction.Staging_Status = staging_test_prepare(&state);
		if failure == 0
		{
			request_limit = probe.requests;
			testing.expect_value(t, status, destruction.Staging_Status.Ok);
			testing.expect(t, request_limit > 0);
		}
		else
		{
			testing.expect_value(t, status, destruction.Staging_Status.Import_Failed);
			testing.expect_value(t, state.stage.state, destruction.Shape_Stage_State.Empty);
			testing.expect_value(t, state.stage.body_count, 0);
			testing.expect_value(t, state.stage.shape_count, 0);
			testing.expect_value(t, state.stage.new_count, 0);
			testing.expect_value(t, state.cache_backing, [2]physics.Shape_Handle{});
			testing.expect_value(t, staging_test_counts(t, &state), before);
			staging_test_parent_intact(t, &state);
			// failed allocator remains rejecting through cleanup. re-enable only
			// for a fresh target and the same-pool retry, without reapplying damage
			probe.fail_at = 0;
			staging_test_refresh(t, &state);
			testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		}
		probe.fail_at = 0;
		staging_test_destroy(&state);
		testing.expect_value(t, len(tracker.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
}

@(test)
staging_capacity_and_stale_targets_reject_before_import :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	for field: int = 0; field < 4; field += 1
	{
		state.stage = {bodies=state.body_backing[:], shapes=state.shape_backing[:], new_slots=state.slot_backing[:], children=state.child_backing[:]};
		switch field
		{
			case 0: state.stage.bodies = state.body_backing[:2];
			case 1: state.stage.shapes = state.shape_backing[:2];
			case 2: state.stage.new_slots = state.slot_backing[:1];
			case 3: state.stage.children = state.child_backing[:1];
		}
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Capacity_Missing);
		testing.expect_value(t, state.cache_backing, [2]physics.Shape_Handle{});
		staging_test_parent_intact(t, &state);
	}
	state.stage = {bodies=state.body_backing[:], shapes=state.shape_backing[:], new_slots=state.slot_backing[:], children=state.child_backing[:]};
	// reused body number, byte-identical description, different existing epoch
	testing.expect_value(t, physics.body_remove(&state.world, state.parent), physics.Status.Ok);
	replacement: physics.Body_Handle;
	status: physics.Status;
	replacement, status = physics.body_add(&state.world, state.plan.parent);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, replacement, state.parent);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Stale_Target);
	staging_test_refresh(t, &state);
	// a reused destruction slot with the same asset must still reject old plans
	testing.expect_value(t, destruction.instance_release(state.split.instances[:], state.split.id), destruction.Instance_Status.Ok);
	new_id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	new_id, instance_status = destruction.instance_reserve(state.split.instances[:], 0, &state.cooked.ctx, &state.split.asset);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	testing.expect(t, new_id.generation != state.split.id.generation);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Stale_Instance);
	testing.expect_value(t, state.cache_backing, [2]physics.Shape_Handle{});
}

@(test)
staging_warm_cache_and_discard_make_zero_allocator_requests :: proc (t: ^testing.T)
{
	probe: Asset_Allocation_Probe = {backing=context.allocator};
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, destruction.shape_stage_discard(&state.world, &state.stage), destruction.Staging_Status.Ok);
	cached: [2]physics.Shape_Handle = state.cache_backing;
	probe.requests = 0;
	probe.fail_at = 1;
	for iteration: int = 0; iteration < 128; iteration += 1
	{
		staging_test_refresh(t, &state);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		testing.expect_value(t, state.stage.new_count, 0);
		testing.expect_value(t, state.cache_backing, cached);
		testing.expect_value(t, destruction.shape_stage_discard(&state.world, &state.stage), destruction.Staging_Status.Ok);
	}
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
	staging_test_parent_intact(t, &state);
}

@(test)
staging_cleanup_stops_at_references_and_resumes_exact_remaining_prefix :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	first: physics.Shape_Handle = state.stage.shapes[0];
	last: physics.Shape_Handle = state.stage.shapes[1];
	// deliberately pin the first new compound. reverse cleanup must remove the
	// later one exactly once and expose the remaining blocked ownership
	pin: physics.Body_Handle;
	status: physics.Status;
	pin, status = physics.body_add(&state.world, state.stage.bodies[0]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, destruction.shape_stage_discard(&state.world, &state.stage), destruction.Staging_Status.Cleanup_Blocked);
	testing.expect_value(t, state.stage.shape_count, 1);
	testing.expect_value(t, state.stage.body_count, 0);
	testing.expect_value(t, state.stage.state, destruction.Shape_Stage_State.Releasing);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.In_Use);
	info: physics.Shape_Info;
	info, status = physics.shape_inspect(&state.world, last);
	testing.expect_value(t, status, physics.Status.Not_Found);
	info, status = physics.shape_inspect(&state.world, first);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, info.reference_count, 1);
	testing.expect_value(t, physics.body_remove(&state.world, pin), physics.Status.Ok);
	testing.expect_value(t, destruction.shape_stage_discard(&state.world, &state.stage), destruction.Staging_Status.Ok);
	testing.expect_value(t, state.stage.shape_count, 0);
	// cache teardown has the same exact-progress property for shared imports
	body: physics.Body_State = state.plan.parent;
	body.collidable.shape = state.cache.handles[0];
	pin, status = physics.body_add(&state.world, body);
	testing.expect_value(t, status, physics.Status.Ok);
	cached_first: physics.Shape_Handle = state.cache.handles[0];
	testing.expect_value(t, destruction.shape_cache_destroy(&state.world, &state.cache), destruction.Staging_Status.Cleanup_Blocked);
	testing.expect_value(t, state.cache.handles[1], physics.shape_handle_invalid());
	testing.expect_value(t, state.cache.handles[0], cached_first);
	testing.expect_value(t, physics.body_remove(&state.world, pin), physics.Status.Ok);
	testing.expect_value(t, destruction.shape_cache_destroy(&state.world, &state.cache), destruction.Staging_Status.Ok);
	staging_test_parent_intact(t, &state);
}

@(test)
staging_rejects_dirty_or_republished_source_without_reapplying_damage :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	commands: [1]destruction.Damage_Command = {{instance=state.split.id, bond=0, amount=100}};
	ring: [1]destruction.Damage_Command;
	queue: destruction.Damage_Queue;
	damage_status: destruction.Damage_Status;
	queue, damage_status = destruction.damage_queue_bind(state.split.instances[:], ring[:]);
	testing.expect_value(t, damage_status, destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_enqueue(&queue, commands[:]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 1).status, destruction.Damage_Status.Ok);
	health: f32 = state.split.instances[0].bond_health[0];
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Changed_Partition);
	testing.expect_value(t, state.cache_backing, [2]physics.Shape_Handle{});
	testing.expect_value(t, destruction.connectivity_update(state.split.instances[:], state.split.id, &state.split.graph, max(int)).status, destruction.Connectivity_Status.Ok);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Changed_Partition);
	testing.expect_value(t, state.split.instances[0].bond_health[0], health);
	staging_test_parent_intact(t, &state);
}

// switch the authoritative parent to the second initially disconnected source
// the first cache slot was genuinely warmed by a completed/discarded first plan
// there is no forged cache record or hidden import in this setup
staging_test_second_source :: proc (t: ^testing.T, state: ^Staging_Test_Fixture)
{
	members: [2]destruction.Chunk_ID = {2, 3};
	mass: f64;
	center: Split_Test_Vector;
	tensor: Split_Test_Matrix;
	mass, center, tensor = split_test_reference(state.split.asset.chunks, members[:], {0.5, 1, 1.5});
	children: [2]physics.Compound_Child;
	for id, index in members
	{
		chunk: destruction.Chunk = state.split.asset.chunks[int(id)];
		children[index] = physics.compound_child(state.parent_hull, {
			position={f32(f64(chunk.local_pose.position.x)-center[0]), f32(f64(chunk.local_pose.position.y)-center[1]), f32(f64(chunk.local_pose.position.z)-center[2])},
			orientation=chunk.local_pose.orientation,
		});
	}
	new_shape: physics.Shape_Handle;
	status: physics.Status;
	new_shape, status = physics.shape_import_compound(&state.world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	parent: physics.Body_State = split_test_parent(state.split.asset.chunks, members[:], {0.5, 1, 1.5},
		physics.pose({10, 20, 30}, {0, 0.25881904, 0, 0.9659258}), physics.velocity({1, 2, 3}, {-0.1, 0.2, 0.3}));
	parent.collidable.shape = new_shape;
	testing.expect_value(t, physics.body_apply(&state.world, state.parent, parent), physics.Status.Ok);
	testing.expect_value(t, physics.shape_remove(&state.world, state.parent_shape), physics.Status.Ok);
	state.parent_shape = new_shape;
	stage_status: destruction.Staging_Status;
	state.target, parent, stage_status = destruction.staging_target_capture(&state.world, state.parent);
	testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
	changes: []destruction.Component_Change = split_test_break(t, &state.split, []destruction.Bond_ID{1});
	split_status: destruction.Split_Status;
	state.plan, split_status = destruction.split_plan_prepare(state.split.instances[:], state.split.id, state.split.mass_data,
		parent, changes, state.split.workspace);
	testing.expect_value(t, split_status, destruction.Split_Status.Ok);
}

@(test)
staging_failed_later_source_keeps_previously_cached_geometry :: proc (t: ^testing.T)
{
	request_limit: int = 0;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		state: Staging_Test_Fixture;
		if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe}, .Separate_Pairs), physics.Status.Ok)
		{
			staging_test_destroy(&state);
			mem.tracking_allocator_destroy(&tracker);
			return;
		}
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		testing.expect_value(t, state.stage.new_count, 1);
		testing.expect_value(t, destruction.shape_stage_discard(&state.world, &state.stage), destruction.Staging_Status.Ok);
		cached: physics.Shape_Handle = state.cache.handles[0];
		testing.expect_value(t, state.cache.handles[1], physics.shape_handle_invalid());
		staging_test_second_source(t, &state);
		before: [3]int = staging_test_counts(t, &state);
		staging_test_refresh(t, &state);
		probe.requests = 0;
		probe.fail_at = failure;
		status: destruction.Staging_Status = staging_test_prepare(&state);
		if failure == 0
		{
			request_limit = probe.requests;
			testing.expect_value(t, status, destruction.Staging_Status.Ok);
			testing.expect(t, request_limit > 0);
		}
		else
		{
			testing.expect_value(t, status, destruction.Staging_Status.Import_Failed);
			testing.expect_value(t, state.stage.state, destruction.Shape_Stage_State.Empty);
			testing.expect_value(t, state.cache.handles[0], cached);
			testing.expect_value(t, state.cache.handles[1], physics.shape_handle_invalid());
			testing.expect_value(t, staging_test_counts(t, &state), before);
			info: physics.Shape_Info;
			shape_status: physics.Status;
			info, shape_status = physics.shape_inspect(&state.world, cached);
			testing.expect_value(t, shape_status, physics.Status.Ok);
			testing.expect_value(t, info.reference_count, 0);
			staging_test_parent_intact(t, &state);
			probe.fail_at = 0;
			staging_test_refresh(t, &state);
			testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
			testing.expect_value(t, state.cache.handles[0], cached);
		}
		probe.fail_at = 0;
		staging_test_destroy(&state);
		testing.expect_value(t, len(tracker.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
}

@(test)
staging_setup_and_reservation_reject_unowned_or_unrepresentable_capacity :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	before: destruction.Staging_Target = state.target;
	testing.expect_value(t, destruction.staging_reserve_shapes(&state.world, max(int), 1), physics.Status.Capacity_Missing);
	testing.expect_value(t, destruction.staging_reserve_shapes(&state.world, 1, -1), physics.Status.Capacity_Missing);
	staging_test_refresh(t, &state);
	testing.expect_value(t, state.target, before);
	backing: [1]physics.Shape_Handle = {state.parent_hull};
	cache: destruction.Shape_Cache;
	status: destruction.Staging_Status;
	cache, status = destruction.shape_cache_bind(&state.world, &state.split.asset, backing[:]);
	testing.expect_value(t, status, destruction.Staging_Status.Capacity_Missing);
	testing.expect_value(t, backing[0], state.parent_hull);
	empty: destruction.Asset;
	cache, status = destruction.shape_cache_bind(&state.world, &empty, backing[:]);
	testing.expect_value(t, status, destruction.Staging_Status.Invalid_Asset);
	legacy: physics.World;
	description: physics.World_Description = physics.world_description_default();
	description.threading.worker_count = 1;
	testing.expect_value(t, physics.world_init(&legacy, description), physics.Status.Ok);
	defer physics.world_destroy(&legacy);
	full_backing: [2]physics.Shape_Handle;
	cache, status = destruction.shape_cache_bind(&legacy, &state.split.asset, full_backing[:]);
	testing.expect_value(t, status, destruction.Staging_Status.Invalid_World);
	testing.expect_value(t, destruction.shape_stage_prepare(&legacy, &state.cache, state.target,
		state.split.instances[:], state.plan, state.split.workspace, &state.stage), destruction.Staging_Status.Invalid_World);
}

@(test)
staging_uses_full_width_asset_slots_without_asset_sized_stage_scratch :: proc (t: ^testing.T)
{
	cooked: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&cooked), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&cooked);
	slot_count: int = 65540;
	slots: []^cooking.Cooked_Hull = make([]^cooking.Cooked_Hull, slot_count);
	defer delete(slots);
	for index: int = 0; index < slot_count; index += 1
	{
		slots[index] = &cooked.hull;
	}
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	chunks[0].local_pose.position.x = -2;
	chunks[1].local_pose.position.x = 2;
	chunks[1].shape_slot = i32(slot_count - 1);
	bonds: [1]destruction.Bond = {asset_test_bond(0, 1)};
	split: Split_Test_State;
	defer split_test_destroy(&split);
	if !testing.expect_value(t, split_test_setup(t, &split, &cooked.ctx, slots, chunks[:], bonds[:]), destruction.Split_Status.Ok)
	{
		return;
	}
	world: physics.World;
	description: physics.World_Description = physics.world_description_default();
	description.threading.worker_count = 1;
	testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok);
	defer physics.world_destroy(&world);
	parent_shape: physics.Shape_Handle;
	status: physics.Status;
	parent_shape, status = physics.shape_add(&world, physics.box(6, 2, 2));
	testing.expect_value(t, status, physics.Status.Ok);
	parent_state: physics.Body_State = split_test_parent(chunks[:], []destruction.Chunk_ID{0, 1}, {1, 1, 1}, physics.pose({}));
	parent_state.collidable.shape = parent_shape;
	parent: physics.Body_Handle;
	parent, status = physics.body_add(&world, parent_state);
	testing.expect_value(t, status, physics.Status.Ok);
	target: destruction.Staging_Target;
	stage_status: destruction.Staging_Status;
	target, parent_state, stage_status = destruction.staging_target_capture(&world, parent);
	testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
	changes: []destruction.Component_Change = split_test_break(t, &split, []destruction.Bond_ID{0});
	plan: destruction.Split_Plan;
	split_status: destruction.Split_Status;
	plan, split_status = destruction.split_plan_prepare(split.instances[:], split.id, split.mass_data, parent_state, changes, split.workspace);
	testing.expect_value(t, split_status, destruction.Split_Status.Ok);
	cache_backing: []physics.Shape_Handle = make([]physics.Shape_Handle, slot_count);
	defer delete(cache_backing);
	cache: destruction.Shape_Cache;
	cache, stage_status = destruction.shape_cache_bind(&world, &split.asset, cache_backing);
	testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
	defer destruction.shape_cache_destroy(&world, &cache);
	bodies: [2]physics.Body_State;
	shapes: [2]physics.Shape_Handle;
	journal: [2]i32;
	children: [1]physics.Compound_Child;
	stage: destruction.Shape_Stage = {bodies=bodies[:], shapes=shapes[:], new_slots=journal[:], children=children[:]};
	testing.expect_value(t, destruction.shape_stage_prepare(&world, &cache, target, split.instances[:], plan, split.workspace, &stage), destruction.Staging_Status.Ok);
	defer destruction.shape_stage_discard(&world, &stage);
	testing.expect_value(t, stage.shape_count, 0);
	testing.expect_value(t, stage.new_count, 2);
	testing.expect_value(t, journal, [2]i32{0, 65539});
	testing.expect_value(t, bodies[0].collidable.shape, cache.handles[0]);
	testing.expect_value(t, bodies[1].collidable.shape, cache.handles[65539]);
	for index: int = 1; index < slot_count - 1; index += 1
	{
		testing.expect_value(t, cache.handles[index], physics.shape_handle_invalid());
	}
}
