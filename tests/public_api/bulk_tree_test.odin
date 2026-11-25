package public_api_tests

import memory "entasis:memory"

import "core:mem"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

bulk_tree_signature :: proc(tree: ^simulation.Tree) -> u64
{
	hash := u64(1469598103934665603);
	for byte in mem.slice_to_bytes(tree.nodes.memory[:tree.node_count])
	{
		hash = (hash ~ u64(byte)) * 1099511628211;
	}
	for byte in mem.slice_to_bytes(tree.metanodes.memory[:tree.node_count])
	{
		hash = (hash ~ u64(byte)) * 1099511628211;
	}
	for byte in mem.slice_to_bytes(tree.leaves.memory[:tree.leaf_count])
	{
		hash = (hash ~ u64(byte)) * 1099511628211;
	}
	return hash;
}

bulk_test_descriptions :: proc(shape: physics.Shape_Handle, values: []physics.Static_Description)
{
	for &value, index in values
	{
		value = physics.static_body(shape, physics.pose({f32(index % 16) * 4, f32(index / 16) * 4, 10}));
	}
}

@(test)
bulk_static_rebuild_preserves_handles_bounds_queries_and_storage :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize(&pool, 4096, 4), memory.Memory_Status.Ok)
	{
		return;
	}
	defer memory.buffer_pool_dispose(&pool);
	world: physics.World;
	description := batch_world_description();
	description.capacity.statics = 512;
	if !testing.expect_value(t, physics.world_init_with_pool(&world, description, &pool), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	shape, shape_status := physics.shape_add(&world, physics.box(1, 1, 1));
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return;
	}
	descriptions: [256]physics.Static_Description;
	handles: [256]physics.Static_Handle;
	bulk_test_descriptions(shape, descriptions[:]);
	bytes_before := memory.buffer_pool_total_allocated_byte_count(&pool);
	written, status := physics.static_add_batch(&world, descriptions[:], handles[:], .None);
	if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect_value(t, written, len(handles))
	{
		return;
	}
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), bytes_before);
	simulation_value, borrow_status := physics.world_borrow_simulation(&world);
	if !testing.expect_value(t, borrow_status, physics.Status.Ok)
	{
		return;
	}
	tree := &simulation_value.broad_phase.static_tree;
	testing.expect_value(t, simulation.tree_validate(tree), simulation.Physics_Status.Ok);
	// the committed bulk boundary has already produced the deterministic binned tree
	built := bulk_tree_signature(tree);
	testing.expect_value(t, simulation.tree_rebuild_binned(tree), simulation.Physics_Status.Ok);
	testing.expect_value(t, bulk_tree_signature(tree), built);
	for handle, index in handles
	{
		state, get_status := physics.static_get(&world, handle);
		testing.expect_value(t, get_status, physics.Status.Ok);
		testing.expect_value(t, state, descriptions[index]);
		hit, hit_status := physics.ray_cast_closest(&world, physics.ray({state.pose.position.x, state.pose.position.y, state.pose.position.z - 3}, {0, 0, 1}, 6));
		testing.expect_value(t, hit_status, physics.Status.Ok);
		actual, handle_status := physics.collidable_static_handle(hit.collidable);
		testing.expect_value(t, handle_status, physics.Status.Ok);
		testing.expect_value(t, actual, handle);
		testing.expect_value(t, hit.t, f32(2.5));
	}
	// read-only queries neither rebuild nor mutate any tree topology
	testing.expect_value(t, bulk_tree_signature(tree), built);
	for index in 0 ..< 32
	{
		testing.expect_value(t, physics.static_remove(&world, handles[index], .None), physics.Status.Ok);
	}
	for index in 32 ..< 64
	{
		moved := descriptions[index].pose;
		moved.position.z += 5;
		testing.expect_value(t, physics.static_set_pose(&world, handles[index], moved, .None), physics.Status.Ok);
		hit, hit_status := physics.ray_cast_closest(&world, physics.ray({moved.position.x, moved.position.y, moved.position.z - 3}, {0, 0, 1}, 6));
		testing.expect_value(t, hit_status, physics.Status.Ok);
		actual, handle_status := physics.collidable_static_handle(hit.collidable);
		testing.expect_value(t, handle_status, physics.Status.Ok);
		testing.expect_value(t, actual, handles[index]);
	}
	testing.expect_value(t, simulation.tree_validate(tree), simulation.Physics_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), bytes_before);
}

@(test)
bulk_static_small_edits_match_incremental_topology :: proc(t: ^testing.T)
{
	worlds: [2]physics.World;
	for &world in worlds
	{
		if !testing.expect_value(t, physics.world_init(&world, batch_world_description()), physics.Status.Ok)
		{
			return;
		}
	}
	defer physics.world_destroy(&worlds[0]);
	defer physics.world_destroy(&worlds[1]);
	for &world, version in worlds
	{
		shape, shape_status := physics.shape_add(&world, physics.box(1, 1, 1));
		testing.expect_value(t, shape_status, physics.Status.Ok);
		descriptions: [64]physics.Static_Description;
		handles: [64]physics.Static_Handle;
		bulk_test_descriptions(shape, descriptions[:]);
		written, status := physics.static_add_batch(&world, descriptions[:32], handles[:32], .None);
		testing.expect_value(t, written, 32);
		testing.expect_value(t, status, physics.Status.Ok);
		if version == 0
		{
			written, status = physics.static_add_batch(&world, descriptions[32:40], handles[32:40], .None);
			testing.expect_value(t, written, 8);
			testing.expect_value(t, status, physics.Status.Ok);
		}
		else
		{
			for index in 32 ..< 40
			{
				_, add_status := physics.static_add(&world, descriptions[index], .None);
				testing.expect_value(t, add_status, physics.Status.Ok);
			}
		}
	}
	a, a_status := physics.world_borrow_simulation(&worlds[0]);
	b, b_status := physics.world_borrow_simulation(&worlds[1]);
	testing.expect_value(t, a_status, physics.Status.Ok);
	testing.expect_value(t, b_status, physics.Status.Ok);
	testing.expect_value(t, bulk_tree_signature(&a.broad_phase.static_tree), bulk_tree_signature(&b.broad_phase.static_tree));
	before := bulk_tree_signature(&a.broad_phase.static_tree);
	written, status := physics.static_add_batch(&worlds[0], nil, nil, .None);
	testing.expect_value(t, written, 0);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, bulk_tree_signature(&a.broad_phase.static_tree), before);
	// at the exact population boundary, the bulk tree must match the existing
	// binned rebuild on the same successfully committed incremental additions
	for &world, version in worlds
	{
		extra: [40]physics.Static_Description;
		extra_handles: [40]physics.Static_Handle;
		shape, shape_status := physics.shape_add(&world, physics.sphere(0.5));
		testing.expect_value(t, shape_status, physics.Status.Ok);
		bulk_test_descriptions(shape, extra[:]);
		for &value in extra
		{
			value.pose.position.z += 20;
		}
		if version == 0
		{
			count, add_status := physics.static_add_batch(&world, extra[:], extra_handles[:], .None);
			testing.expect_value(t, count, len(extra));
			testing.expect_value(t, add_status, physics.Status.Ok);
		}
		else
		{
			for value in extra
			{
				_, add_status := physics.static_add(&world, value, .None);
				testing.expect_value(t, add_status, physics.Status.Ok);
			}
			testing.expect_value(t, simulation.tree_rebuild_binned(&b.broad_phase.static_tree), simulation.Physics_Status.Ok);
		}
	}
	testing.expect_value(t, bulk_tree_signature(&a.broad_phase.static_tree), bulk_tree_signature(&b.broad_phase.static_tree));
}

@(test)
bulk_static_failure_keeps_committed_prefix_without_rebuild :: proc(t: ^testing.T)
{
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, batch_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	shape, shape_status := physics.shape_add(&world, physics.box(1, 1, 1));
	testing.expect_value(t, shape_status, physics.Status.Ok);
	descriptions: [4]physics.Static_Description;
	handles: [4]physics.Static_Handle;
	bulk_test_descriptions(shape, descriptions[:]);
	written, status := physics.static_add_batch(&world, descriptions[:], handles[:3], .None);
	testing.expect_value(t, written, 0);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	descriptions[2].pose.orientation = {};
	written, status = physics.static_add_batch(&world, descriptions[:], handles[:], .None);
	testing.expect_value(t, written, 2);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	for index in 0 ..< 4
	{
		testing.expect_value(t, physics.static_handle_is_valid(handles[index]), index < 2);
	}
	simulation_value, borrow_status := physics.world_borrow_simulation(&world);
	testing.expect_value(t, borrow_status, physics.Status.Ok);
	testing.expect_value(t, simulation_value.statics.count, 2);
	testing.expect_value(t, simulation.tree_validate(&simulation_value.broad_phase.static_tree), simulation.Physics_Status.Ok);
	// invalid first item leaves the existing topology and all handles untouched/invalid
	before := bulk_tree_signature(&simulation_value.broad_phase.static_tree);
	written, status = physics.static_add_batch(&world, descriptions[2:], handles[2:], .None);
	testing.expect_value(t, written, 0);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, bulk_tree_signature(&simulation_value.broad_phase.static_tree), before);
}

@(test)
bulk_static_rebuild_keeps_sleeping_mapping_and_awakening_policy :: proc(t: ^testing.T)
{
	for policy in ([2]physics.Awakening_Policy{.None, .Overlaps})
	{
		world: physics.World;
		if !testing.expect_value(t, physics.world_init(&world, sleeping_world_description()), physics.Status.Ok)
		{
			return;
		}
		shape, shape_status := physics.shape_add(&world, physics.sphere(0.5));
		testing.expect_value(t, shape_status, physics.Status.Ok);
		body, body_status := physics.body_add(&world, sleeping_body_description(shape));
		testing.expect_value(t, body_status, physics.Status.Ok);
		if sleep_body_automatically(t, &world, body) != .Sleeping
		{
			_ = physics.world_destroy(&world);
			return;
		}
		descriptions: [64]physics.Static_Description;
		handles: [64]physics.Static_Handle;
		bulk_test_descriptions(shape, descriptions[:]);
		// a grazing overlap tests awakening without touching the closest test ray
		descriptions[63].pose.position = {0.9, 0, 0};
		written, status := physics.static_add_batch(&world, descriptions[:], handles[:], policy);
		testing.expect_value(t, written, len(handles));
		testing.expect_value(t, status, physics.Status.Ok);
		sleeping, sleeping_status := physics.body_is_sleeping(&world, body);
		testing.expect_value(t, sleeping_status, physics.Status.Ok);
		testing.expect_value(t, sleeping, policy == .None);
		hit, hit_status := physics.ray_cast_closest(&world, physics.ray({-3, 0, 0}, {1, 0, 0}, 6));
		testing.expect_value(t, hit_status, physics.Status.Ok);
		actual, handle_status := physics.collidable_body_handle(hit.collidable);
		testing.expect_value(t, handle_status, physics.Status.Ok);
		testing.expect_value(t, actual, body);
		testing.expect_value(t, hit.t, f32(2.5));
		testing.expect_value(t, physics.body_awaken(&world, body), physics.Status.Ok);
		testing.expect_value(t, physics.static_remove(&world, handles[9], .None), physics.Status.Ok);
		simulation_value, borrow_status := physics.world_borrow_simulation(&world);
		testing.expect_value(t, borrow_status, physics.Status.Ok);
		testing.expect_value(t, simulation.tree_validate(&simulation_value.broad_phase.static_tree), simulation.Physics_Status.Ok);
		testing.expect_value(t, simulation.tree_validate(&simulation_value.broad_phase.active_tree), simulation.Physics_Status.Ok);
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	}
}
