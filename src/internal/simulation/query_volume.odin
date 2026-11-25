// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"


query_volume :: proc "contextless" (
	volume: math.Bounding_Box, tree: ^Tree, targets: memory.Buffer(Shape_Query_Target),
	shapes: ^Shape_Registry, collector: ^Volume_Query_Collector,
	pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	if tree == nil ||
	targets.memory == nil ||
	int(targets.length) < tree.leaf_count ||
	shapes == nil ||
	collector == nil ||
	collector.hits.memory == nil ||
	volume.min.x > volume.max.x || volume.min.y > volume.max.y || volume.min.z > volume.max.z
	{
		return .Invalid_Argument;
	}
	resolver_context := Query_Buffer_Target_Context{targets=targets};
	return query_volume_resolved(
		volume, tree, {user_context=&resolver_context, resolve=query_buffer_target_resolve},
		shapes, collector, pool,
	);
}

query_volume_resolved :: proc "contextless" (
	volume: math.Bounding_Box, tree: ^Tree, resolver: Query_Target_Resolver,
	shapes: ^Shape_Registry, collector: ^Volume_Query_Collector,
	pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	if tree == nil || query_target_resolver_valid(resolver) != .Present || shapes == nil ||
	collector == nil || collector.hits.memory == nil ||
	volume.min.x > volume.max.x || volume.min.y > volume.max.y || volume.min.z > volume.max.z
	{
		return .Invalid_Argument;
	}
	query_context := Query_Volume_Tree_Context{resolver=resolver, collector=collector};
	return tree_volume_traverse(
		tree, tree_bounds_from_local(volume), query_volume_tree_leaf, &query_context, pool,
	);
}

Query_Volume_Tree_Context :: struct
{
	resolver:  Query_Target_Resolver,
	collector: ^Volume_Query_Collector,
}

query_volume_tree_leaf :: proc "contextless" (user_context: rawptr, leaf_index: int) -> Physics_Status
{
	query_context := (^Query_Volume_Tree_Context)(user_context);
	if query_context == nil || leaf_index < 0
	{
		return .Invalid_Argument;
	}
	target, status := query_context.resolver.resolve(query_context.resolver.user_context, leaf_index);
	if status != .Ok
	{
		return status;
	}
	if query_filter_target(
		query_context.collector.filter, query_context.collector.user_context, target.target_id,
	) != .Allow
	{
		return .Ok;
	}
	if query_context.collector.count >= int(query_context.collector.hits.length)
	{
		return .Capacity_Missing;
	}
	query_context.collector.hits.memory[query_context.collector.count] = {target.target_id};
	query_context.collector.count += 1;
	return .Ok;
}
