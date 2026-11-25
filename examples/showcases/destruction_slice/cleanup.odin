// reverse partial setup and preserve any blocked deletion obligation for retry
package destruction_slice

import memory "entasis:memory"

import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import threading "entasis:threading"
import mesh_cut "mesh_cut"

case_destroy :: proc (c: ^Case) -> physics.Status
{
	if c.state == .Empty
	{
		return .Ok;
	}
	if case_path_discard(c) != .Ok
	{
		return .Shape_In_Use;
	}
	if destruction.session_destroy(&c.session) != .Ok
	{
		return .Shape_In_Use;
	}
	case_visual_pending_destroy(c);
	for index: int = 0; index < c.node_count; index += 1
	{
		node: ^Fracture_Node = case_node(c, index);
		if node.geometry != .Hull && case_owned_release(c, node) != .Ok
		{
			return .Shape_In_Use;
		}
		if node.geometry == .Convex_Compound && case_convex_node_destroy(c, node) != .Ok
		{
			return .Shape_In_Use;
		}
		mesh_cut.destroy(&node.visual);
		mesh_cut.destroy(&node.proxy);
	}
	for &parent in c.parents
	{
		if parent != physics.body_handle_invalid()
		{
			if physics.body_awaken(&c.world, parent) != .Ok || physics.body_remove(&c.world, parent) != .Ok
			{
				return .Invalid_Argument;
			}
			parent = physics.body_handle_invalid();
		}
	}
	if c.floor != physics.body_handle_invalid()
	{
		if physics.body_awaken(&c.world, c.floor) != .Ok || physics.body_remove(&c.world, c.floor) != .Ok
		{
			return .Invalid_Argument;
		}
		c.floor = physics.body_handle_invalid();
	}
	for &shape in c.original_shapes
	{
		if shape != physics.shape_handle_invalid()
		{
			status: physics.Status = physics.shape_remove(&c.world, shape);
			if status != .Ok
			{
				return status;
			}
			shape = physics.shape_handle_invalid();
		}
	}
	if c.floor_shape != physics.shape_handle_invalid()
	{
		status: physics.Status = physics.shape_remove(&c.world, c.floor_shape);
		if status != .Ok
		{
			return status;
		}
		c.floor_shape = physics.shape_handle_invalid();
	}
	if c.world != nil && physics.world_destroy(&c.world) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.pool.state == .Ready && physics.buffer_pool_destroy(&c.pool) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.dispatcher.lifecycle == u32(threading.Dispatcher_Lifecycle.Ready) &&
		threading.thread_dispatcher_shutdown(&c.dispatcher) != .Ok
	{
		return .Shape_In_Use;
	}
	for &root in c.roots
	{
		if root.state == .Ready && cooking.cooked_hull_destroy(&root) != .Ok
		{
			return .Shape_In_Use;
		}
	}
	if convex_partition_workspace_destroy(&c.convex, &c.storage_pool) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.convex_publication.children.memory != nil
	{
		_ = memory.buffer_pool_return(&c.storage_pool, &c.convex_publication.children);
	}
	if c.convex_publication.masses.memory != nil
	{
		_ = memory.buffer_pool_return(&c.storage_pool, &c.convex_publication.masses);
	}
	if c.source_context.state == .Ready && cooking.cooking_context_destroy(&c.source_context) != .Ok
	{
		return .Shape_In_Use;
	}
	for &block in c.record_blocks[:c.block_count]
	{
		if block.memory != nil && memory.buffer_pool_return(&c.storage_pool, &block) != .Ok
		{
			return .Shape_In_Use;
		}
	}
	if c.path.rays.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.path.rays) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.path.coordinates.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.path.coordinates) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.path.points.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.path.points) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.path.positions.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.path.positions) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.path.seams.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.path.seams) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.path.cap_indices.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.path.cap_indices) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.path.proxy_vertices.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.path.proxy_vertices) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.path.proxy_faces.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.path.proxy_faces) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.path.proxy_links.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.path.proxy_links) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.path.proxy_identities.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.path.proxy_identities) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.collision_bodies.memory != nil && memory.buffer_pool_return(&c.storage_pool, &c.collision_bodies) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.storage_pool.state == .Ready && memory.buffer_pool_dispose(&c.storage_pool) != .Ok
	{
		return .Shape_In_Use;
	}
	c.state = .Empty;
	c.body_count = 0;
	c.mesh_body_count = 0;
	c.convex_body_count = 0;
	c.operation = "destroyed";
	return .Ok;
}
