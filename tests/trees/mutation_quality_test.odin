package trees_tests

import memory "entasis:memory"

import "core:testing"
import simulation "entasis:internal/simulation"

rotation_check_leaves :: proc(t: ^testing.T, tree: ^simulation.Tree, expected: []simulation.Tree_Bounds)
{
	testing.expect_value(t, simulation.tree_validate(tree), simulation.Physics_Status.Ok);
	testing.expect_value(t, tree.leaf_count, len(expected));
	for bounds, index in expected
	{
		actual, status := simulation.tree_get_leaf_bounds(tree, index);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		testing.expect_value(t, actual, bounds);
	}
}

@(test)
rotation_add_remove_move_rebuild_preserves_bounds_and_query_sets :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	COUNT :: 128;
	tree: simulation.Tree;
	testing.expect_value(t, simulation.tree_initialize(&tree, COUNT, &pool), simulation.Physics_Status.Ok);
	defer simulation.tree_dispose(&tree);
	bounds: [COUNT]simulation.Tree_Bounds;
	state := u32(0xa03bb469);
	for index in 0 ..< COUNT
	{
		bounds[index] = random_bounds(&state, index);
		if index & 1 == 0
		{
			leaf, status := simulation.tree_add(&tree, bounds[index]);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			testing.expect_value(t, leaf, index);
		}
		else
		{
			testing.expect_value(t, simulation.tree_add_trusted(&tree, bounds[index]), index);
		}
	}
	for iteration in 0 ..< 256
	{
		index := int(next_random(&state) % COUNT);
		_, status := simulation.tree_remove_at(&tree, index);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		bounds[index] = bounds[COUNT - 1];
		bounds[COUNT - 1] = random_bounds(&state, iteration);
		leaf, add_status := simulation.tree_add(&tree, bounds[COUNT - 1]);
		testing.expect_value(t, add_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, leaf, COUNT - 1);
		index = int(next_random(&state) % COUNT);
		bounds[index] = random_bounds(&state, iteration + COUNT);
		testing.expect_value(t, simulation.tree_update_bounds(&tree, index, bounds[index]), simulation.Physics_Status.Ok);
		if iteration % 32 == 0
		{
			testing.expect_value(t, simulation.tree_rebuild_binned(&tree), simulation.Physics_Status.Ok);
		}
		rotation_check_leaves(t, &tree, bounds[:]);
		query := random_bounds(&state, iteration);
		storage: [COUNT]i32;
		output := memory.Buffer(i32){memory=&storage[0], length=COUNT, id=memory.BUFFER_CALLER_OWNED_ID};
		count, query_status := simulation.tree_query_overlaps(&tree, query, output);
		testing.expect_value(t, query_status, simulation.Physics_Status.Ok);
		seen: [COUNT]simulation.Reference_State;
		for result in storage[:count]
		{
			testing.expect(t, seen[result] == .Missing);
			seen[result] = .Present;
		}
		for value, model_index in bounds
		{
			testing.expect_value(t, seen[model_index], simulation.tree_bounds_intersect(value, query));
		}
	}
}

@(test)
rotation_coincident_and_sorted_insertions_do_not_form_chains :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	COUNT :: 512;
	for layout in 0 ..< 3
	{
		tree: simulation.Tree;
		testing.expect_value(t, simulation.tree_initialize(&tree, COUNT, &pool), simulation.Physics_Status.Ok);
		for index in 0 ..< COUNT
		{
			bounds := simulation.Tree_Bounds{min={-1, -1, -1}, max={1, 1, 1}};
			if layout == 1
			{
				bounds.min.x += simulation.Tree_Scalar(index) * 3;
				bounds.max.x += simulation.Tree_Scalar(index) * 3;
			}
			else if layout == 2
			{
				bounds = {};
			}
			leaf, status := simulation.tree_add(&tree, bounds);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			testing.expect_value(t, leaf, index);
		}
		testing.expect_value(t, simulation.tree_validate(&tree), simulation.Physics_Status.Ok);
		for index in 0 ..< COUNT
		{
			depth := 1;
			node := simulation.tree_leaf_node_index(tree.leaves.memory[index]);
			for tree.metanodes.memory[node].parent >= 0 && depth <= COUNT
			{
				depth += 1;
				node = int(tree.metanodes.memory[node].parent);
			}
			testing.expect(t, depth <= 32);
		}
		testing.expect_value(t, simulation.tree_dispose(&tree), simulation.Physics_Status.Ok);
	}
}
