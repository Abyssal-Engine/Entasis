// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"


query_sweep_targets :: proc "contextless" (
	query_shape: Typed_Index, query_pose: Rigid_Pose, query_velocity: Body_Velocity,
	tree: ^Tree, targets: memory.Buffer(Shape_Query_Target),
	maximum_t, minimum_progression, convergence_threshold: f32, maximum_iteration_count: int,
	shapes: ^Shape_Registry, collision_tasks: ^Collision_Task_Registry, sweep_tasks: ^Sweep_Task_Registry,
	collector: ^Sweep_Query_Collector, pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	if tree == nil ||
	targets.memory == nil ||
	int(targets.length) < tree.leaf_count ||
	shapes == nil ||
	collision_tasks == nil ||
	sweep_tasks == nil ||
	collector == nil || collector.hits.memory == nil
	{
		return .Invalid_Argument;
	}
	resolver_context := Query_Buffer_Target_Context{targets=targets};
	_, status := query_sweep_resolved(
		query_shape, query_pose, query_velocity, tree,
		{user_context=&resolver_context, resolve=query_buffer_target_resolve},
		maximum_t, minimum_progression, convergence_threshold, maximum_iteration_count,
		shapes, collision_tasks, sweep_tasks, collector, pool,
	);
	return status;
}

query_sweep_resolved :: proc "contextless" (
	query_shape: Typed_Index, query_pose: Rigid_Pose, query_velocity: Body_Velocity,
	tree: ^Tree, resolver: Query_Target_Resolver,
	maximum_t, minimum_progression, convergence_threshold: f32, maximum_iteration_count: int,
	shapes: ^Shape_Registry, collision_tasks: ^Collision_Task_Registry, sweep_tasks: ^Sweep_Task_Registry,
	collector: ^Sweep_Query_Collector, pool: ^memory.Buffer_Pool,
) -> (f32, Physics_Status)
{
	if tree == nil || query_target_resolver_valid(resolver) != .Present || shapes == nil ||
	collision_tasks == nil || sweep_tasks == nil || collector == nil || collector.hits.memory == nil
	{
		return maximum_t, .Invalid_Argument;
	}
	shape_bounds, bounds_status := shape_registry_compute_bounds(shapes, query_shape, query_pose.orientation);
	if bounds_status != .Ok
	{
		return maximum_t, bounds_status;
	}
	query_context := Query_Sweep_Tree_Context{
		query_shape=query_shape, query_pose=query_pose, query_velocity=query_velocity,
		resolver=resolver, maximum_t=maximum_t, minimum_progression=minimum_progression,
		convergence_threshold=convergence_threshold, maximum_iteration_count=maximum_iteration_count,
		shapes=shapes, collision_tasks=collision_tasks, sweep_tasks=sweep_tasks,
		collector=collector, pool=pool,
	};
	return query_sweep_prepared(tree, &shape_bounds, &query_context, maximum_t);
}

// shape bounds and query state are query-local, not recreated for each tree.
// recompute angular expansion using the current closest time for every traversal
@(private="package")
query_sweep_prepared :: proc "contextless" (
	tree: ^Tree, shape_bounds: ^Shape_Bounds,
	query_context: ^Query_Sweep_Tree_Context, maximum_t: f32,
) -> (f32, Physics_Status)
{
	query_bounds := math.Bounding_Box{
		min=math.vector3_add(shape_bounds.min, query_context.query_pose.position),
		max=math.vector3_add(shape_bounds.max, query_context.query_pose.position),
	};
	angular_expansion := min(
		shape_bounds.maximum_angular_expansion,
		maximum_t * math.vector3_length(query_context.query_velocity.angular) * shape_bounds.maximum_radius,
	);
	if angular_expansion > 0
	{
		expansion := math.Vector3{angular_expansion, angular_expansion, angular_expansion};
		query_bounds.min = math.vector3_subtract(query_bounds.min, expansion);
		query_bounds.max = math.vector3_add(query_bounds.max, expansion);
	}
	collector := query_context.collector;
	if collector.mode == .Earliest || collector.callbacks.hit != nil ||
	collector.callbacks.hit_at_zero != nil
	{
		return tree_sweep_traverse_closest(
			tree, query_bounds, query_context.query_velocity.linear, maximum_t,
			query_sweep_tree_leaf, query_context, query_context.pool,
		);
	}
	// do not merge the all-hit traversal stack into the closest-query frame
	return #force_no_inline tree_sweep_traverse(
		tree, query_bounds, query_context.query_velocity.linear, maximum_t,
		query_sweep_tree_leaf, query_context, query_context.pool,
	);
}

Query_Sweep_Tree_Context :: struct
{
	query_shape:             Typed_Index,
	query_pose:              Rigid_Pose,
	query_velocity:          Body_Velocity,
	resolver:                Query_Target_Resolver,
	maximum_t:               f32,
	minimum_progression:     f32,
	convergence_threshold:   f32,
	maximum_iteration_count: int,
	shapes:                  ^Shape_Registry,
	collision_tasks:         ^Collision_Task_Registry,
	sweep_tasks:             ^Sweep_Task_Registry,
	collector:               ^Sweep_Query_Collector,
	pool:                    ^memory.Buffer_Pool,
	current_target_id:       i32,
}

query_sweep_child_filter :: proc "contextless" (
	user_context: rawptr, _pair_id, _child_a, child_b: i32,
) -> Collision_Testing_State
{
	query_context := (^Query_Sweep_Tree_Context)(user_context);
	if query_context == nil
	{
		return .Reject;
	}
	if query_filter_child(
		query_context.collector.callbacks.filter, query_context.collector.callbacks.user_context,
		query_context.current_target_id, child_b,
	) != .Allow
	{
		return .Reject;
	}
	return .Allow;
}

query_sweep_tree_leaf :: proc "contextless" (
	user_context: rawptr, leaf_index: int, maximum_t: ^f32,
) -> Physics_Status
{
	query_context := (^Query_Sweep_Tree_Context)(user_context);
	if query_context == nil || maximum_t == nil || leaf_index < 0
	{
		return .Invalid_Argument;
	}
	target, resolve_status := query_context.resolver.resolve(query_context.resolver.user_context, leaf_index);
	if resolve_status != .Ok
	{
		return resolve_status;
	}
	if query_filter_target(
		query_context.collector.callbacks.filter, query_context.collector.callbacks.user_context, target.target_id,
	) != .Allow
	{
		return .Ok;
	}
	query_context.current_target_id = target.target_id;
	result, status := sweep_task_registry_test(
		query_context.sweep_tasks, query_context.query_shape, target.shape,
		query_context.query_pose, target.pose, query_context.query_velocity, {},
		maximum_t^, query_context.minimum_progression, query_context.convergence_threshold,
		query_context.maximum_iteration_count, query_context.shapes, query_context.collision_tasks,
		query_sweep_child_filter, query_context, query_context.pool,
	);
	if status == .Not_Found
	{
		return .Ok;
	}
	if status != .Ok
	{
		return status;
	}
	if result.state == .Hit
	{
		hit := Sweep_Query_Hit{target_id=target.target_id, sweep=result};
		if query_context.collector.mode == .Earliest
		{
			if query_context.collector.count == 0 || result.t1 < query_context.collector.hits.memory[0].sweep.t1
			{
				query_context.collector.hits.memory[0] = hit;
				query_context.collector.count = 1;
				maximum_t^ = result.t1;
			}
		}
		else
		{
			if query_context.collector.count >= int(query_context.collector.hits.length)
			{
				return .Capacity_Missing;
			}
			query_context.collector.hits.memory[query_context.collector.count] = hit;
			query_context.collector.count += 1;
		}
		callback_maximum := maximum_t^;
		if result.t1 > 0
		{
			if query_context.collector.callbacks.hit != nil
			{
				status = query_context.collector.callbacks.hit(
					query_context.collector.callbacks.user_context, &hit, &callback_maximum,
				);
			}
		}
		else if query_context.collector.callbacks.hit_at_zero != nil
		{
			status = query_context.collector.callbacks.hit_at_zero(
				query_context.collector.callbacks.user_context, target.target_id, &callback_maximum,
			);
		}
		if status != .Ok
		{
			return status;
		}
		maximum_t^ = min(maximum_t^, callback_maximum);
	}
	return .Ok;
}
