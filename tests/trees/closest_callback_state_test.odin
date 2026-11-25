package trees_tests

import memory "entasis:memory"

import "core:testing"
import simulation "entasis:internal/simulation"

R18_Callback_State :: struct
{
	ids: [512]int,
	limits: [512]simulation.Tree_Bits,
	count: int,
	policy: int,
	fail_after: int,
}

r18_stateful_leaf :: proc "contextless" (
	user: rawptr, leaf: int, maximum_t: ^simulation.Tree_Scalar,
) -> simulation.Physics_Status
{
	state := (^R18_Callback_State)(user);
	state.ids[state.count] = leaf;
	state.limits[state.count] = transmute(simulation.Tree_Bits)maximum_t^;
	state.count += 1;
	switch state.policy
	{
	case 1:
		maximum_t^ *= 0.75;
	case 2:
		maximum_t^ = 0;
	case 3:
		maximum_t^ = min(maximum_t^, simulation.Tree_Scalar(leaf % 5));
	}
	if state.count == state.fail_after
	{
		return .Invalid_Argument;
	}
	return .Ok;
}

// recursive scalar oracle: each callback's limit update is visible to deferred
// children. errors stop the traversal immediately, with the updated limit
r18_reference_closest :: proc "contextless" (
	tree: ^simulation.Tree, index: i32, prepared: simulation.Tree_Ray_Traversal_Data,
	expansion: simulation.Tree_Position, maximum_t: ^simulation.Tree_Scalar, state: ^R18_Callback_State,
) -> simulation.Physics_Status
{
	if index < 0
	{
		return r18_stateful_leaf(state, simulation.tree_decode_leaf(index), maximum_t);
	}
	node := &tree.nodes.memory[index];
	a := simulation.Tree_Bounds{min=simulation.tree_position_subtract(node.a.min, expansion), max=simulation.tree_position_add(node.a.max, expansion)};
	b := simulation.Tree_Bounds{min=simulation.tree_position_subtract(node.b.min, expansion), max=simulation.tree_position_add(node.b.max, expansion)};
	ta, ha := simulation.tree_ray_intersection_prepared(a, prepared, maximum_t^);
	tb, hb := simulation.tree_ray_intersection_prepared(b, prepared, maximum_t^);
	if ha == .Present && hb == .Present
	{
		near, far, far_t := node.b.index, node.a.index, ta;
		if ta < tb
		{
			near, far, far_t = node.a.index, node.b.index, tb;
		}
		status := r18_reference_closest(tree, near, prepared, expansion, maximum_t, state);
		if status != .Ok
		{
			return status;
		}
		if far_t <= maximum_t^
		{
			return r18_reference_closest(tree, far, prepared, expansion, maximum_t, state);
		}
	}
	else if ha == .Present
	{
		return r18_reference_closest(tree, node.a.index, prepared, expansion, maximum_t, state);
	}
	else if hb == .Present
	{
		return r18_reference_closest(tree, node.b.index, prepared, expansion, maximum_t, state);
	}
	return .Ok;
}

@(test)
closest_traversal_refreshes_callback_limits_and_propagates_errors :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	testing.expect_value(t, memory.buffer_pool_initialize(&pool, 128), memory.Memory_Status.Ok);
	for power in 0 ..= 16
	{
		testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(&pool, 131072, power), memory.Memory_Status.Ok);
	}
	defer memory.buffer_pool_dispose(&pool);
	for count in ([6]int{0, 1, 2, 8, 32, 64})
	{
		tree: simulation.Tree;
		testing.expect_value(t, simulation.tree_initialize(&tree, 64, &pool), simulation.Physics_Status.Ok);
		for i in 0 ..< count
		{
			center := simulation.Tree_Position{simulation.Tree_Scalar(i % 8) * 0.75, simulation.Tree_Scalar((i / 8) % 4) * 0.75, simulation.Tree_Scalar(i / 32) * 0.75};
			extent := simulation.Tree_Position{0.625, 0.625, 0.625};
			_, status := simulation.tree_add_without_refinement(&tree, {min=simulation.tree_position_subtract(center, extent), max=simulation.tree_position_add(center, extent)});
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
		}
		for sample in 0 ..< 64
		{
			directions := [8]simulation.Tree_Position{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}, {0.8, 0.3, -0.5}, {-0.5, 0.7, 0.4}};
			ray := simulation.Tree_Coordinate_Ray{origin={simulation.Tree_Scalar(sample % 8) * 0.75 - 0.5, simulation.Tree_Scalar((sample / 8) % 4) * 0.75, simulation.Tree_Scalar(sample / 32) * 0.75}, direction=directions[sample % len(directions)], maximum_t=16};
			for sweep_index in 0 ..< 2
			{
				expansion := simulation.Tree_Position{};
				if sweep_index != 0
				{
					expansion = {0.25, 0.5, 0.75};
				}
				sweep_bounds := simulation.Tree_Bounds{min=simulation.tree_position_subtract(ray.origin, expansion), max=simulation.tree_position_add(ray.origin, expansion)};
				for policy in 0 ..< 4
				{
					for fail_after in ([3]int{0, 1, 3})
					{
						expected := R18_Callback_State{policy=policy, fail_after=fail_after};
						actual := expected;
						limit := ray.maximum_t;
						expected_status := simulation.Physics_Status.Ok;
						prepared := simulation.tree_ray_traversal_data(ray);
						if count == 1
						{
							a := tree.nodes.memory[0].a;
							_, hit := simulation.tree_ray_intersection_prepared({min=simulation.tree_position_subtract(a.min, expansion), max=simulation.tree_position_add(a.max, expansion)}, prepared, limit);
							if hit == .Present
							{
								expected_status = r18_stateful_leaf(&expected, 0, &limit);
							}
						}
						else if count > 1
						{
							expected_status = r18_reference_closest(&tree, 0, prepared, expansion, &limit, &expected);
						}
						actual_limit: simulation.Tree_Scalar;
						status: simulation.Physics_Status;
						if sweep_index == 0
						{
							actual_limit, status = simulation.tree_ray_traverse_closest(&tree, ray, r18_stateful_leaf, &actual, &pool);
						}
						else
						{
							actual_limit, status = simulation.tree_sweep_traverse_closest(&tree, sweep_bounds, ray.direction, ray.maximum_t, r18_stateful_leaf, &actual, &pool);
						}
						testing.expect_value(t, status, expected_status);
						testing.expect_value(t, transmute(simulation.Tree_Bits)actual_limit, transmute(simulation.Tree_Bits)limit);
						testing.expect_value(t, actual.count, expected.count);
						for i in 0 ..< min(actual.count, expected.count)
						{
							testing.expect_value(t, actual.ids[i], expected.ids[i]);
							testing.expect_value(t, actual.limits[i], expected.limits[i]);
						}
					}
				}
			}
		}
		simulation.tree_dispose(&tree);
	}
}

@(test)
closest_ray_subtree_continuation_preserves_order_and_live_limits :: proc(t: ^testing.T)
{
	nodes: [300]simulation.Tree_Node;
	metas: [300]simulation.Tree_Metanode;
	leaves: [301]simulation.Tree_Leaf;
	for &node, i in nodes
	{
		node.a = {min={1, -1, -1}, max={2, 1, 1}, index=simulation.tree_encode_leaf(i), leaf_count=1};
		node.b = {min={1, -1, -1}, max={2, 1, 1}, index=i32(i+1), leaf_count=i32(300-i)};
		metas[i] = {parent=i32(i-1), index_in_parent=1};
		leaves[i] = simulation.tree_leaf_create(i, 0);
	}
	nodes[299].b.index = simulation.tree_encode_leaf(300);
	leaves[300] = simulation.tree_leaf_create(299, 1);
	tree := simulation.Tree{
		nodes={memory=&nodes[0], length=300, id=-1}, metanodes={memory=&metas[0], length=300, id=-1},
		leaves={memory=&leaves[0], length=301, id=-1}, node_count=300, leaf_count=301, state=.Ready,
	};
	ray := simulation.Tree_Coordinate_Ray{origin={}, direction={1, 0, 0}, maximum_t=10};
	for policy in 0 ..< 4
	{
		for fail_after in ([4]int{0, 1, 2, 270})
		{
			expected := R18_Callback_State{policy=policy, fail_after=fail_after};
			actual := expected;
			limit := ray.maximum_t;
			expected_status := r18_reference_closest(&tree, 0, simulation.tree_ray_traversal_data(ray), {}, &limit, &expected);
			actual_limit, status := simulation.tree_ray_traverse_closest(&tree, ray, r18_stateful_leaf, &actual, nil);
			testing.expect_value(t, status, expected_status);
			testing.expect_value(t, actual_limit, limit);
			testing.expect_value(t, actual, expected);
		}
	}
}
