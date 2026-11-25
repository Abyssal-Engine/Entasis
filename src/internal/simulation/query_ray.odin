// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"


ray_query_collector_initialize :: proc "contextless" (
	collector: ^Ray_Query_Collector, storage: memory.Buffer(Ray_Query_Hit), mode: Query_Collection_Mode,
	callbacks: Ray_Query_Callbacks = {},
) -> Physics_Status
{
	if collector == nil || storage.memory == nil || storage.length <= 0
	{
		return .Invalid_Argument;
	}
	collector^ = {hits=storage, mode=mode, callbacks=callbacks};
	return .Ok;
}

ray_query_collector_add :: #force_inline proc "contextless" (
	collector: ^Ray_Query_Collector, hit: Ray_Query_Hit,
) -> Physics_Status
{
	if collector == nil || collector.hits.memory == nil
	{
		return .Invalid_Argument;
	}
	if collector.mode == .Earliest
	{
		if collector.count == 0
		{
			collector.hits.memory[0] = hit;
			collector.count = 1;
		}
		else if hit.t < collector.hits.memory[0].t
		{
			collector.hits.memory[0] = hit;
		}
		return .Ok;
	}
	if collector.count >= int(collector.hits.length)
	{
		return .Capacity_Missing;
	}
	collector.hits.memory[collector.count] = hit;
	collector.count += 1;
	return .Ok;
}

ray_query_collector_report :: #force_inline proc "contextless" (
	collector: ^Ray_Query_Collector, ray: Tree_Ray, hit: Ray_Query_Hit, maximum_t: ^f32,
) -> Physics_Status
{
	if collector == nil || maximum_t == nil
	{
		return .Invalid_Argument;
	}
	// a callback-only collector streams local hits into a differently typed
	// caller-owned result (the high-coordinate query path). ordinary stored
	// collectors and their initializer retain the existing capacity contract
	if collector.delivery == .Callback
	{
		if collector.callbacks.hit == nil
		{
			return .Invalid_Argument;
		}
		callback_hit: Ray_Query_Hit = hit;
		callback_maximum: f32 = maximum_t^;
		status: Physics_Status = collector.callbacks.hit(
			collector.callbacks.user_context, ray, &callback_hit, &callback_maximum,
		);
		maximum_t^ = min(maximum_t^, callback_maximum);
		return status;
	}
	status := ray_query_collector_add(collector, hit);
	if status != .Ok
	{
		return status;
	}
	if collector.mode == .Earliest
	{
		maximum_t^ = min(maximum_t^, hit.t);
	}
	if collector.callbacks.hit != nil
	{
		callback_maximum := maximum_t^;
		callback_hit := hit;
		status = collector.callbacks.hit(collector.callbacks.user_context, ray, &callback_hit, &callback_maximum);
		if status != .Ok
		{
			return status;
		}
		maximum_t^ = min(maximum_t^, callback_maximum);
	}
	return .Ok;
}

query_ray_tree_traverse :: #force_inline proc "contextless" (
	tree: ^Tree, ray: Tree_Ray, leaf: Tree_Ray_Leaf_Proc, user_context: rawptr,
	collector: ^Ray_Query_Collector, pool: ^memory.Buffer_Pool,
) -> (f32, Physics_Status)
{
	if collector.mode == .Earliest || collector.callbacks.hit != nil
	{
		return tree_ray_traverse_closest(tree, ray, leaf, user_context, pool);
	}
	return tree_ray_traverse(tree, ray, leaf, user_context, pool);
}

Query_Compound_Ray_Context :: struct
{
	shapes:    ^Shape_Registry,
	children:  memory.Buffer(Compound_Child),
	pose:      Rigid_Pose,
	ray:       Tree_Ray,
	target_id: i32,
	ray_id:    i32,
	collector: ^Ray_Query_Collector,
}

query_compound_ray_leaf :: proc "contextless" (
	user_context: rawptr, leaf_index: int, maximum_t: ^f32,
) -> Physics_Status
{
	query_context := (^Query_Compound_Ray_Context)(user_context);
	if query_context == nil || maximum_t == nil || leaf_index < 0 || leaf_index >= int(query_context.children.length)
	{
		return .Invalid_Argument;
	}
	if query_filter_child(
		query_context.collector.callbacks.filter, query_context.collector.callbacks.user_context,
		query_context.target_id, i32(leaf_index),
	) != .Allow
	{
		return .Ok;
	}
	child := query_context.children.memory[leaf_index];
	child_pose := rigid_pose_concatenate(
		{orientation=child.local_orientation, position=child.local_position}, query_context.pose,
	);
	ray := query_context.ray;
	ray.maximum_t = maximum_t^;
	hit, status := shape_registry_ray_test(query_context.shapes, child.shape_index, child_pose, ray);
	if status != .Ok
	{
		return status;
	}
	if hit.state == .Present
	{
		status = ray_query_collector_report(query_context.collector, ray, {
				t=hit.t,
				location=math.vector3_add(ray.origin, math.vector3_scale(ray.direction, hit.t)),
				normal=hit.normal,
				target_id=query_context.target_id,
				child_index=i32(leaf_index),
				ray_id=query_context.ray_id,
			}, maximum_t);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

Query_Mesh_Ray_Context :: struct
{
	mesh:      ^Mesh,
	pose:      Rigid_Pose,
	world_ray: Tree_Ray,
	local_ray: Tree_Ray,
	target_id: i32,
	ray_id:    i32,
	collector: ^Ray_Query_Collector,
}

query_mesh_ray_leaf :: proc "contextless" (
	user_context: rawptr, leaf_index: int, maximum_t: ^f32,
) -> Physics_Status
{
	query_context := (^Query_Mesh_Ray_Context)(user_context);
	if query_context == nil ||
	maximum_t == nil ||
	leaf_index < 0 ||
	leaf_index >= int(query_context.mesh.triangles.length)
	{
		return .Invalid_Argument;
	}
	if query_filter_child(
		query_context.collector.callbacks.filter, query_context.collector.callbacks.user_context,
		query_context.target_id, i32(leaf_index),
	) != .Allow
	{
		return .Ok;
	}
	triangle := query_context.mesh.triangles.memory[leaf_index];
	a := math.vector3_multiply(triangle.a, query_context.mesh.scale);
	b := math.vector3_multiply(triangle.b, query_context.mesh.scale);
	c := math.vector3_multiply(triangle.c, query_context.mesh.scale);
	t, local_normal, state := triangle_ray_test_local(
		a, b, c, query_context.local_ray.origin, query_context.local_ray.direction,
	);
	if state == .Present && t <= maximum_t^
	{
		status := ray_query_collector_report(query_context.collector, query_context.world_ray, {
				t=t,
				location=math.vector3_add(
					query_context.world_ray.origin, math.vector3_scale(query_context.world_ray.direction, t),
				),
				normal=math.quaternion_transform(local_normal, query_context.pose.orientation),
				target_id=query_context.target_id,
				child_index=i32(leaf_index),
				ray_id=query_context.ray_id,
			}, maximum_t);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

query_ray_shape_with_maximum_filtered :: proc "contextless" (
	shapes: ^Shape_Registry, target: Shape_Query_Target, ray: Tree_Ray,
	collector: ^Ray_Query_Collector, maximum_t: ^f32, ray_id: i32,
	target_filter_applied: Reference_State, pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	if shapes == nil || collector == nil || maximum_t == nil
	{
		return .Invalid_Argument;
	}
	if target_filter_applied == .Missing && query_filter_target(
		collector.callbacks.filter, collector.callbacks.user_context, target.target_id,
	) != .Allow
	{
		return .Ok;
	}
	shape, batch, resolve_status := shape_registry_resolve(shapes, target.shape);
	if resolve_status != .Ok
	{
		return resolve_status;
	}
	type_id := int(typed_index_type(target.shape));
	if type_id == COMPOUND_TYPE_ID
	{
		children := (^Compound)(shape).children;
		for child_index in 0 ..< children.length
		{
			if query_filter_child(
				collector.callbacks.filter, collector.callbacks.user_context,
				target.target_id, i32(child_index),
			) != .Allow
			{
				continue;
			}
			child := children.memory[child_index];
			child_pose := rigid_pose_concatenate(
				{orientation=child.local_orientation, position=child.local_position}, target.pose,
			);
			bounded_ray := ray;
			bounded_ray.maximum_t = maximum_t^;
			hit, status := shape_registry_ray_test(shapes, child.shape_index, child_pose, bounded_ray);
			if status != .Ok
			{
				return status;
			}
			if hit.state == .Present
			{
				status = ray_query_collector_report(collector, bounded_ray, {
						t=hit.t,
						location=math.vector3_add(bounded_ray.origin, math.vector3_scale(bounded_ray.direction, hit.t)),
						normal=hit.normal,
						target_id=target.target_id,
						child_index=i32(child_index),
						ray_id=ray_id,
					}, maximum_t);
				if status != .Ok
				{
					return status;
				}
			}
		}
		return .Ok;
	}
	if type_id == BIG_COMPOUND_TYPE_ID
	{
		compound := (^Big_Compound)(shape);
		inverse_orientation := math.quaternion_conjugate(target.pose.orientation);
		local_ray := Tree_Ray{
			origin=math.quaternion_transform(
				math.vector3_subtract(ray.origin, target.pose.position),
				inverse_orientation
			),
			direction=math.quaternion_transform(ray.direction, inverse_orientation),
			maximum_t=ray.maximum_t,
		};
		query_context := Query_Compound_Ray_Context{
			shapes=shapes, children=compound.children, pose=target.pose, ray=ray,
			target_id=target.target_id, ray_id=ray_id, collector=collector,
		};
		local_ray.maximum_t = maximum_t^;
		final_maximum, status := query_ray_tree_traverse(
			&compound.tree, local_ray, query_compound_ray_leaf, &query_context, collector, pool,
		);
		maximum_t^ = min(maximum_t^, final_maximum);
		return status;
	}
	if type_id == MESH_TYPE_ID
	{
		mesh := (^Mesh)(shape);
		inverse_orientation := math.quaternion_conjugate(target.pose.orientation);
		local_ray := Tree_Ray{
			origin=math.quaternion_transform(
				math.vector3_subtract(ray.origin, target.pose.position),
				inverse_orientation
			),
			direction=math.quaternion_transform(ray.direction, inverse_orientation),
			maximum_t=ray.maximum_t,
		};
		query_context := Query_Mesh_Ray_Context{
			mesh=mesh, pose=target.pose, world_ray=ray, local_ray=local_ray,
			target_id=target.target_id, ray_id=ray_id, collector=collector,
		};
		local_ray.maximum_t = maximum_t^;
		final_maximum, status := query_ray_tree_traverse(
			&mesh.tree, local_ray, query_mesh_ray_leaf, &query_context, collector, pool,
		);
		maximum_t^ = min(maximum_t^, final_maximum);
		return status;
	}
	if query_filter_child(
		collector.callbacks.filter, collector.callbacks.user_context, target.target_id, 0,
	) != .Allow
	{
		return .Ok;
	}
	bounded_ray := ray;
	bounded_ray.maximum_t = maximum_t^;
	// reuse the resolved slot and its registered procedure. query callbacks are read-only
	hit: Shape_Ray_Hit;
	status: Physics_Status;
	hit, status = shape_batch_ray_test(batch, shape, target.pose, bounded_ray, shapes);
	if status != .Ok
	{
		return status;
	}
	if hit.state == .Present
	{
		return ray_query_collector_report(collector, bounded_ray, {
				t=hit.t,
				location=math.vector3_add(bounded_ray.origin, math.vector3_scale(bounded_ray.direction, hit.t)),
				normal=hit.normal,
				target_id=target.target_id,
				child_index=hit.child_index,
				ray_id=ray_id,
			}, maximum_t);
	}
	return .Ok;
}

query_ray_shape_with_maximum :: proc "contextless" (
	shapes: ^Shape_Registry, target: Shape_Query_Target, ray: Tree_Ray,
	collector: ^Ray_Query_Collector, maximum_t: ^f32, ray_id: i32,
	pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	return query_ray_shape_with_maximum_filtered(
		shapes, target, ray, collector, maximum_t, ray_id, .Missing, pool,
	);
}

query_ray_shape :: proc "contextless" (
	shapes: ^Shape_Registry, target: Shape_Query_Target, ray: Tree_Ray,
	collector: ^Ray_Query_Collector, pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	maximum_t := ray.maximum_t;
	return query_ray_shape_with_maximum(
		shapes, target, ray, collector, &maximum_t, 0, pool,
	);
}

query_ray_targets :: proc "contextless" (
	shapes: ^Shape_Registry, tree: ^Tree, targets: memory.Buffer(Shape_Query_Target), ray: Tree_Ray,
	collector: ^Ray_Query_Collector, pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	if shapes == nil || tree == nil || targets.memory == nil || int(targets.length) < tree.leaf_count ||
	collector == nil || shape_ray_valid(ray) != .Ok
	{
		return .Invalid_Argument;
	}
	resolver_context := Query_Buffer_Target_Context{targets=targets};
	_, status := query_ray_resolved(
		shapes, tree, {user_context=&resolver_context, resolve=query_buffer_target_resolve}, ray, collector,
		pool,
	);
	return status;
}

Query_Ray_Tree_Context :: struct
{
	shapes:    ^Shape_Registry,
	resolver:  Query_Target_Resolver,
	ray:       Tree_Ray,
	collector: ^Ray_Query_Collector,
	pool:      ^memory.Buffer_Pool,
}

query_ray_tree_leaf :: proc "contextless" (
	user_context: rawptr, leaf_index: int, maximum_t: ^f32,
) -> Physics_Status
{
	query_context := (^Query_Ray_Tree_Context)(user_context);
	if query_context == nil || maximum_t == nil || leaf_index < 0
	{
		return .Invalid_Argument;
	}
	target, resolve_status := query_context.resolver.resolve(
		query_context.resolver.user_context, leaf_index,
	);
	if resolve_status != .Ok
	{
		return resolve_status;
	}
	return query_ray_shape_with_maximum_filtered(
		query_context.shapes, target, query_context.ray, query_context.collector,
		maximum_t, 0, .Missing, query_context.pool,
	);
}

query_ray_resolved_validated :: #force_inline proc "contextless" (
	shapes: ^Shape_Registry, tree: ^Tree, resolver: Query_Target_Resolver, ray: Tree_Ray,
	collector: ^Ray_Query_Collector, pool: ^memory.Buffer_Pool,
) -> (f32, Physics_Status)
{
	query_context := Query_Ray_Tree_Context{
		shapes=shapes, resolver=resolver, ray=ray, collector=collector, pool=pool,
	};
	return query_ray_tree_traverse(
		tree, ray, query_ray_tree_leaf, &query_context, collector, pool,
	);
}

query_ray_resolved :: proc "contextless" (
	shapes: ^Shape_Registry, tree: ^Tree, resolver: Query_Target_Resolver, ray: Tree_Ray,
	collector: ^Ray_Query_Collector, pool: ^memory.Buffer_Pool,
) -> (f32, Physics_Status)
{
	if shapes == nil || tree == nil || query_target_resolver_valid(resolver) != .Present ||
	collector == nil || shape_ray_valid(ray) != .Ok
	{
		return ray.maximum_t, .Invalid_Argument;
	}
	return query_ray_resolved_validated(
		shapes, tree, resolver, ray, collector, pool,
	);
}
