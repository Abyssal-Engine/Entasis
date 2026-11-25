// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"


query_overlap_pair_completed :: proc "contextless" (
	user_context: rawptr, _pair_id: i32, manifold: ^Manifold_Result,
) -> Physics_Status
{
	batcher := (^Query_Overlap_Batcher)(user_context);
	if batcher == nil || batcher.state != .Ready || batcher.collector == nil || manifold == nil
	{
		return .Invalid_Argument;
	}
	// presence depends only on the active count. do not search depths or copy
	// a deepest-contact result that this collector never consumes
	contact_count: i32 = manifold.convex.count;
	if manifold.kind != .Convex
	{
		contact_count = manifold.nonconvex.count;
	}
	if contact_count <= 0
	{
		return .Ok;
	}
	if batcher.collector.count >= int(batcher.collector.hits.length)
	{
		return .Capacity_Missing;
	}
	hit: ^Overlap_Query_Hit = &batcher.collector.hits.memory[batcher.collector.count];
	hit.manifold = manifold^;
	hit.target_id = batcher.current_target_id;
	batcher.collector.count += 1;
	return .Ok;
}

query_overlap_allow_child :: proc "contextless" (
	user_context: rawptr, _pair_id, _child_a, child_b: i32,
) -> Collision_Testing_State
{
	batcher := (^Query_Overlap_Batcher)(user_context);
	if batcher == nil || batcher.collector == nil
	{
		return .Reject;
	}
	if query_filter_child(
		batcher.collector.filter, batcher.collector.user_context, batcher.current_target_id, child_b,
	) != .Allow
	{
		return .Reject;
	}
	return .Allow;
}

query_overlap_batcher_bind :: proc "contextless" (
	batcher: ^Query_Overlap_Batcher, narrow: ^Narrow_Phase,
) -> Physics_Status
{
	if batcher == nil || batcher.state != .Uninitialized || narrow == nil || narrow.state != .Ready ||
	narrow.active_worker_count <= 0
	{
		return .Invalid_Argument;
	}
	if narrow.batchers[0].state != .Ready
	{
		status := narrow_phase_prepare_batchers(narrow, narrow.active_worker_count);
		if status != .Ok
		{
			return status;
		}
	}
	batcher^ = {collision=&narrow.batchers[0], narrow=narrow, state=.Ready};
	return .Ok;
}

query_overlap_batcher_dispose :: proc (batcher: ^Query_Overlap_Batcher) -> Physics_Status
{
	if batcher == nil || batcher.state != .Ready
	{
		return .Disposed;
	}
	batcher^ = {state=.Disposed};
	return .Ok;
}

query_overlap_batcher_test :: proc "contextless" (
	batcher: ^Query_Overlap_Batcher, query_shape, target_shape: Typed_Index,
	query_pose, target_pose: Rigid_Pose, target_id: i32, collector: ^Overlap_Query_Collector,
) -> Physics_Status
{
	if batcher == nil || batcher.state != .Ready || batcher.narrow == nil ||
	batcher.narrow.state != .Ready || batcher.collision == nil || batcher.collision.state != .Ready ||
	batcher.collision.pair_count != 0 || collector == nil
	{
		return .Invalid_Argument;
	}
	procedures := batcher.collision.procedures;
	stored_pair_completed := batcher.collision.stored_pair_completed;
	user_context := batcher.collision.user_context;
	batcher.collector = collector;
	batcher.current_target_id = target_id;
	batcher.collision.procedures = {
		pair_completed=query_overlap_pair_completed,
		allow_child_pair=query_overlap_allow_child,
	};
	batcher.collision.stored_pair_completed = nil;
	batcher.collision.user_context = batcher;
	status := collision_batcher_add(
		batcher.collision, query_shape, target_shape, query_pose, target_pose, 0, 0,
	);
	if status == .Ok
	{
		status = collision_batcher_flush(batcher.collision);
	}
	if batcher.collision.state == .Faulted
	{
		_ = collision_batcher_reset_fault(batcher.collision);
	}
	batcher.collision.procedures = procedures;
	batcher.collision.stored_pair_completed = stored_pair_completed;
	batcher.collision.user_context = user_context;
	batcher.collector = nil;
	return status;
}

query_overlap :: proc "contextless" (
	query_shape: Typed_Index, query_pose: Rigid_Pose,
	tree: ^Tree, targets: memory.Buffer(Shape_Query_Target),
	shapes: ^Shape_Registry, collision_tasks: ^Collision_Task_Registry,
	collector: ^Overlap_Query_Collector, pool: ^memory.Buffer_Pool,
	batcher: ^Query_Overlap_Batcher = nil,
) -> Physics_Status
{
	if tree == nil ||
	targets.memory == nil ||
	int(targets.length) < tree.leaf_count ||
	shapes == nil ||
	collision_tasks == nil ||
	collector == nil ||
	collector.hits.memory == nil
	{
		return .Invalid_Argument;
	}
	resolver_context := Query_Buffer_Target_Context{targets=targets};
	return query_overlap_resolved(
		query_shape, query_pose, tree,
		{user_context=&resolver_context, resolve=query_buffer_target_resolve},
		shapes, collision_tasks, collector, pool, batcher,
	);
}

query_overlap_resolved :: proc "contextless" (
	query_shape: Typed_Index, query_pose: Rigid_Pose,
	tree: ^Tree, resolver: Query_Target_Resolver,
	shapes: ^Shape_Registry, collision_tasks: ^Collision_Task_Registry,
	collector: ^Overlap_Query_Collector, pool: ^memory.Buffer_Pool,
	batcher: ^Query_Overlap_Batcher = nil,
) -> Physics_Status
{
	if tree == nil || query_target_resolver_valid(resolver) != .Present || shapes == nil ||
	collision_tasks == nil || collector == nil || collector.hits.memory == nil
	{
		return .Invalid_Argument;
	}
	query_raw: rawptr;
	query_batch: ^Shape_Batch;
	query_status: Physics_Status;
	query_raw, query_batch, query_status = shape_registry_resolve(shapes, query_shape);
	if query_status != .Ok
	{
		return query_status;
	}
	local_bounds: Shape_Bounds;
	bounds_status: Physics_Status;
	local_bounds, bounds_status = shape_batch_compute_bounds(query_batch, query_raw, query_pose.orientation, shapes);
	if bounds_status != .Ok
	{
		return bounds_status;
	}
	query_bounds: math.Bounding_Box = {
		min=math.vector3_add(local_bounds.min, query_pose.position),
		max=math.vector3_add(local_bounds.max, query_pose.position),
	};
	query_context := Query_Overlap_Tree_Context{
		query_shape=query_shape, query_raw=query_raw, query_pose=query_pose,
		resolver=resolver, shapes=shapes, collision_tasks=collision_tasks,
		collector=collector, pool=pool, batcher=batcher,
	};
	if batcher != nil
	{
		if batcher.state != .Ready || batcher.collision == nil ||
		batcher.collision.state != .Ready
		{
			return .Invalid_Argument;
		}
		previous_pool := batcher.collision.traversal_pool;
		batcher.collision.traversal_pool = pool;
		defer batcher.collision.traversal_pool = previous_pool;
		return tree_volume_traverse(
			tree, tree_bounds_from_local(query_bounds), query_overlap_tree_leaf, &query_context, query_context.pool,
		);
	}
	return tree_volume_traverse(
		tree, tree_bounds_from_local(query_bounds), query_overlap_tree_leaf, &query_context, query_context.pool,
	);
}

Query_Overlap_Tree_Context :: struct
{
	query_shape:     Typed_Index,
	query_raw:       rawptr,
	query_pose:      Rigid_Pose,
	resolver:        Query_Target_Resolver,
	shapes:          ^Shape_Registry,
	collision_tasks: ^Collision_Task_Registry,
	collector:       ^Overlap_Query_Collector,
	pool:            ^memory.Buffer_Pool,
	batcher:         ^Query_Overlap_Batcher,
}

query_overlap_tree_leaf :: proc "contextless" (user_context: rawptr, leaf_index: int) -> Physics_Status
{
	query_context := (^Query_Overlap_Tree_Context)(user_context);
	if query_context == nil || leaf_index < 0
	{
		return .Invalid_Argument;
	}
	target, resolve_status := query_context.resolver.resolve(query_context.resolver.user_context, leaf_index);
	if resolve_status != .Ok
	{
		return resolve_status;
	}
	if query_filter_target(
		query_context.collector.filter, query_context.collector.user_context, target.target_id,
	) != .Allow
	{
		return .Ok;
	}
	target_raw, _, target_status := shape_registry_resolve(query_context.shapes, target.shape);
	if target_status != .Ok
	{
		return target_status;
	}
	query_type := int(typed_index_type(query_context.query_shape));
	target_type := int(typed_index_type(target.shape));
	task, _, lookup_status := collision_task_registry_lookup(query_context.collision_tasks, query_type, target_type);
	if lookup_status != .Ok
	{
		return lookup_status;
	}
	if task.kind == .Convex
	{
		if query_filter_child(query_context.collector.filter, query_context.collector.user_context, target.target_id, 0) != .Allow
		{
			return .Ok;
		}
		manifold, status := collision_task_registry_test_convex(
			query_context.collision_tasks, query_type, target_type, query_context.query_raw, target_raw,
			query_context.query_pose, target.pose, 0, query_context.shapes,
		);
		if status != .Ok
		{
			return status;
		}
		if manifold.count > 0
		{
			if query_context.collector.count >= int(query_context.collector.hits.length)
			{
				return .Capacity_Missing;
			}
			hit: ^Overlap_Query_Hit = &query_context.collector.hits.memory[query_context.collector.count];
			hit.manifold.kind = .Convex;
			hit.manifold.convex = manifold;
			hit.manifold.nonconvex = {};
			hit.target_id = target.target_id;
			query_context.collector.count += 1;
		}
		return .Ok;
	}
	if query_context.batcher == nil || query_context.batcher.state != .Ready
	{
		return .Capacity_Missing;
	}
	return query_overlap_batcher_test(
		query_context.batcher, query_context.query_shape, target.shape,
		query_context.query_pose, target.pose, target.target_id, query_context.collector,
	);
}

// separate any-hit execution preserves the old all-hit collector and hot paths.
// only a completed nonnegative-depth manifold terminates scene traversal. a
// task error is never interpreted as a hit, including Not_Found from a callback
Overlap_Query_State :: enum u8
{
	Separated,
	Intersecting,
}

Query_Overlap_Any_Context :: struct
{
	query_shape: Typed_Index,
	query_raw: rawptr,
	query_pose: Rigid_Pose,
	resolver: Query_Target_Resolver,
	shapes: ^Shape_Registry,
	collision_tasks: ^Collision_Task_Registry,
	filter: Query_Filter_Procedures,
	user_context: rawptr,
	batcher: ^Query_Overlap_Batcher,
	target_id: i32,
	target_raw: rawptr,
	target_type: int,
	child_status: Physics_Status,
	pair_state: Overlap_Query_State,
	state: Overlap_Query_State,
}

query_overlap_any_completed :: proc "contextless" (
	user_context: rawptr, _pair_id: i32, manifold: ^Manifold_Result,
) -> Physics_Status
{
	query: ^Query_Overlap_Any_Context = cast(^Query_Overlap_Any_Context)user_context;
	if manifold.kind == .Convex
	{
		for i: i32 = 0; i < manifold.convex.count; i += 1
		{
			if manifold.convex.contacts[i].depth >= 0
			{
				query.pair_state = .Intersecting;
				break;
			}
		}
	}
	else
	{
		for i: i32 = 0; i < manifold.nonconvex.count; i += 1
		{
			if manifold.nonconvex.contacts[i].depth >= 0
			{
				query.pair_state = .Intersecting;
				break;
			}
		}
	}
	return .Ok;
}

// child indices are supplied by the admitted compound traversal in original
// pair order. recover only the type ID. no geometry or pose is copied here
query_overlap_any_child_type :: #force_inline proc "contextless" (
	shape: rawptr, type_id, child_index: int,
) -> int
{
	switch type_id
	{
		case COMPOUND_TYPE_ID:
		return int(typed_index_type((cast(^Compound)shape).children.memory[child_index].shape_index));
		case BIG_COMPOUND_TYPE_ID:
		return int(typed_index_type((cast(^Big_Compound)shape).children.memory[child_index].shape_index));
		case MESH_TYPE_ID:
		return TRIANGLE_TYPE_ID;
	}
	return type_id;
}

query_overlap_any_allow_child :: proc "contextless" (
	user_context: rawptr, _pair_id, child_a, child_b: i32,
) -> Collision_Testing_State
{
	query: ^Query_Overlap_Any_Context = cast(^Query_Overlap_Any_Context)user_context;
	if query.child_status != .Ok || query_filter_child(query.filter, query.user_context, query.target_id, child_b) != .Allow
	{
		return .Reject;
	}
	type_a: int = query_overlap_any_child_type(query.query_raw, int(typed_index_type(query.query_shape)), int(child_a));
	type_b: int = query_overlap_any_child_type(query.target_raw, query.target_type, int(child_b));
	// the ordinary collision batcher intentionally treats an absent child route
	// as an empty contact. the any-query contract instead reports it explicitly,
	// without adding a branch to existing collision/solver processing
	_, _, query.child_status = collision_task_registry_lookup(query.collision_tasks, type_a, type_b);
	if query.child_status != .Ok
	{
		return .Reject;
	}
	return .Allow;
}

query_overlap_any_tree_leaf :: proc "contextless" (user_context: rawptr, leaf_index: int) -> Physics_Status
{
	query: ^Query_Overlap_Any_Context = cast(^Query_Overlap_Any_Context)user_context;
	target: Shape_Query_Target;
	status: Physics_Status;
	target, status = query.resolver.resolve(query.resolver.user_context, leaf_index);
	if status != .Ok
	{
		return status;
	}
	if query_filter_target(query.filter, query.user_context, target.target_id) != .Allow
	{
		return .Ok;
	}
	target_raw: rawptr;
	target_raw, _, status = shape_registry_resolve(query.shapes, target.shape);
	if status != .Ok
	{
		return status;
	}
	query_type: int = int(typed_index_type(query.query_shape));
	target_type: int = int(typed_index_type(target.shape));
	task: ^Collision_Task;
	task, _, status = collision_task_registry_lookup(query.collision_tasks, query_type, target_type);
	if status != .Ok
	{
		return status;
	}
	if task.kind == .Convex
	{
		if query_filter_child(query.filter, query.user_context, target.target_id, 0) != .Allow
		{
			return .Ok;
		}
		manifold: Convex_Contact_Manifold;
		manifold, status = collision_task_registry_test_convex(query.collision_tasks, query_type, target_type,
			query.query_raw, target_raw, query.query_pose, target.pose, 0, query.shapes);
		if status != .Ok
		{
			return status;
		}
		for i: i32 = 0; i < manifold.count; i += 1
		{
			if manifold.contacts[i].depth >= 0
			{
				query.state = .Intersecting;
				return .Not_Found;
				// private traversal termination, paired with state
			}
		}
		return .Ok;
	}
	if query.batcher == nil || query.batcher.state != .Ready
	{
		return .Capacity_Missing;
	}
	batcher: ^Collision_Batcher = query.batcher.collision;
	if batcher == nil || batcher.state != .Ready || batcher.pair_count != 0
	{
		return .Invalid_Argument;
	}
	procedures: Collision_Result_Procedures = batcher.procedures;
	stored: Collision_Stored_Pair_Result_Proc = batcher.stored_pair_completed;
	previous_context: rawptr = batcher.user_context;
	defer
	{
		if batcher.state == .Faulted
		{
			_ = collision_batcher_reset_fault(batcher);
		}
		batcher.procedures = procedures;
		batcher.stored_pair_completed = stored;
		batcher.user_context = previous_context;
	}
	query.target_id = target.target_id;
	query.target_raw = target_raw;
	query.target_type = target_type;
	query.child_status = .Ok;
	query.pair_state = .Separated;
	batcher.procedures = {pair_completed=query_overlap_any_completed, allow_child_pair=query_overlap_any_allow_child};
	batcher.stored_pair_completed = nil;
	batcher.user_context = query;
	status = collision_batcher_add(batcher, query.query_shape, target.shape, query.query_pose, target.pose, 0, 0);
	if status == .Ok
	{
		status = collision_batcher_flush(batcher);
	}
	if status != .Ok
	{
		return status;
	}
	if query.child_status != .Ok
	{
		return query.child_status;
	}
	if query.pair_state == .Intersecting
	{
		query.state = .Intersecting;
		return .Not_Found;
	}
	return .Ok;
}

// resolve query geometry once, then reuse it across active and static trees.
// only a complete parent result ends traversal. no output list is constructed
query_overlap_any_resolved :: proc "contextless" (
	query_shape: Typed_Index, query_pose: Rigid_Pose,
	tree: ^Tree, resolver: Query_Target_Resolver,
	second_tree: ^Tree, second_resolver: Query_Target_Resolver,
	shapes: ^Shape_Registry, collision_tasks: ^Collision_Task_Registry,
	filter: Query_Filter_Procedures, user_context: rawptr,
	pool: ^memory.Buffer_Pool, batcher: ^Query_Overlap_Batcher,
) -> (Overlap_Query_State, Physics_Status)
{
	query_raw: rawptr;
	status: Physics_Status;
	query_raw, _, status = shape_registry_resolve(shapes, query_shape);
	if status != .Ok
	{
		return .Separated, status;
	}
	bounds: math.Bounding_Box;
	bounds, status = shape_registry_compute_world_bounds(shapes, query_shape, query_pose);
	if status != .Ok
	{
		return .Separated, status;
	}
	query: Query_Overlap_Any_Context = {query_shape=query_shape, query_raw=query_raw, query_pose=query_pose,
		resolver=resolver, shapes=shapes, collision_tasks=collision_tasks, filter=filter, user_context=user_context, batcher=batcher};
	collision: ^Collision_Batcher;
	previous_pool: ^memory.Buffer_Pool;
	if batcher != nil
	{
		collision = batcher.collision;
		if collision != nil
		{
			previous_pool = collision.traversal_pool;
			collision.traversal_pool = pool;
		}
	}
	defer
	{
		if collision != nil
		{
			collision.traversal_pool = previous_pool;
		}
	}
	status = tree_volume_traverse(tree, tree_bounds_from_local(bounds), query_overlap_any_tree_leaf, &query, pool);
	if status == .Ok
	{
		query.resolver = second_resolver;
		status = tree_volume_traverse(second_tree, tree_bounds_from_local(bounds), query_overlap_any_tree_leaf, &query, pool);
	}
	if query.state == .Intersecting && status == .Not_Found
	{
		return .Intersecting, .Ok;
	}
	return .Separated, status;
}
