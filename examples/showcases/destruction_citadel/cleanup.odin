// reverse every acquisition, preserving blocked native obligations for retry
package destruction_citadel

import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import threading "entasis:threading"

case_destroy :: proc (c: ^Case) -> physics.Status
{
	if c.state == .Empty
	{
		return .Ok;
	}
	c.operation = "cleanup contacts";
	if .Tracker in c.contact_owners
	{
		status: physics.Status = physics.contact_tracker_destroy(&c.tracker);
		if status != .Ok
		{
			return status;
		}
		c.contact_owners -= {.Tracker};
	}
	if len(c.contact_events) > 0
	{
		if delete(c.contact_events, c.snapshot_allocator) != nil
		{
			return .Capacity_Missing;
		}
		c.contact_events = nil;
	}
	if .Users in c.contact_owners
	{
		status: physics.Status = physics.contact_user_table_destroy(&c.users);
		if status != .Ok
		{
			return status;
		}
		c.contact_owners -= {.Users};
	}
	c.operation = "cleanup destruction session";
	if destruction.session_destroy(&c.session) != .Ok
	{
		return .Shape_In_Use;
	}
	c.operation = "remove original bodies";
	for &parent in c.parents
	{
		if parent != physics.body_handle_invalid()
		{
			status: physics.Status = physics.body_awaken(&c.world, parent);
			if status == .Ok
			{
				status = physics.body_remove(&c.world, parent);
			}
			if status != .Ok
			{
				return status;
			}
			parent = physics.body_handle_invalid();
		}
	}
	if c.projectile != physics.body_handle_invalid()
	{
		status: physics.Status = physics.body_awaken(&c.world, c.projectile);
		if status == .Ok
		{
			status = physics.body_remove(&c.world, c.projectile);
		}
		if status != .Ok
		{
			return status;
		}
		c.projectile = physics.body_handle_invalid();
	}
	if c.floor != physics.static_handle_invalid()
	{
		status: physics.Status = physics.static_remove(&c.world, c.floor, .None);
		if status != .Ok
		{
			return status;
		}
		c.floor = physics.static_handle_invalid();
	}
	c.operation = "remove original registrations";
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
	shapes: [2]^physics.Shape_Handle = {&c.projectile_shape, &c.floor_shape};
	for handle in shapes
	{
		if handle^ != physics.shape_handle_invalid()
		{
			status: physics.Status = physics.shape_remove(&c.world, handle^);
			if status != .Ok
			{
				return status;
			}
			handle^ = physics.shape_handle_invalid();
		}
	}
	c.operation = "destroy world and pool";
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
	c.operation = "release source geometry";
	for &root in c.roots
	{
		if root.state == .Ready && cooking.cooked_hull_destroy(&root) != .Ok
		{
			return .Shape_In_Use;
		}
	}
	if c.source_context.state == .Ready && cooking.cooking_context_destroy(&c.source_context) != .Ok
	{
		return .Shape_In_Use;
	}
	c.state = .Empty;
	c.body_count = 0;
	c.operation = "destroyed";
	return .Ok;
}
