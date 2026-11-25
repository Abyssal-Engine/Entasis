package destruction_prefractured

import cooking "entasis:cooking"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"

case_destroy :: proc (c: ^Case) -> physics.Status
{
	if c.state == .Empty
	{
		return .Ok;
	}
	start: Phase_Start = case_phase_begin(c);
	defer case_phase_end(c, .Shutdown, start);
	if c.adapter.state != .Unbound && c.adapter.state != .Idle
	{
		contact_status: destruction.Contact_Damage_Status = destruction.contact_damage_discard(&c.adapter,
			len(c.adapter.events) - c.adapter.event_index);
		if contact_status != .Ok
		{
			return case_failure(c, "cancel contact snapshot", int(contact_status));
		}
	}
	if c.queue.count > 0
	{
		_ = destruction.damage_discard(&c.queue, c.queue.count);
	}
	status: physics.Status;
	if .Tracker in c.contact_owners
	{
		status = physics.contact_tracker_destroy(&c.tracker);
		if status != .Ok
		{
			return case_failure(c, "destroy tracker", int(status));
		}
		c.contact_owners -= {.Tracker};
	}
	c.adapter = {};
	if .Users in c.contact_owners
	{
		status = physics.contact_user_table_destroy(&c.users);
		if status != .Ok
		{
			return case_failure(c, "destroy users", int(status));
		}
		c.contact_owners -= {.Users};
	}
	if c.transaction.state != .Empty
	{
		commit_status: destruction.Commit_Status = destruction.replacement_cleanup(&c.world, &c.transaction);
		if commit_status != .Ok
		{
			return case_failure(c, "transaction cleanup", int(commit_status));
		}
	}
	if c.stage.state != .Empty
	{
		stage_status: destruction.Staging_Status = destruction.shape_stage_discard(&c.world, &c.stage);
		if stage_status != .Ok
		{
			return case_failure(c, "stage discard", int(stage_status));
		}
	}
	if c.mapping.state == .Ready
	{
		for index: int = 0; index < len(c.mapping.entries); index += 1
		{
			handle: physics.Body_Handle = c.mapping.entries[index].body;
			if handle != physics.body_handle_invalid()
			{
				status = physics.body_awaken(&c.world, handle);
				if status != .Ok
				{
					return case_failure(c, "teardown awaken", int(status));
				}
			}
			commit_status: destruction.Commit_Status = destruction.body_map_remove(&c.world, &c.mapping, destruction.Component_ID(index));
			if c.mapping.entries[index].body == physics.body_handle_invalid() && handle == c.original_body
			{
				c.original_body = physics.body_handle_invalid();
			}
			if commit_status != .Ok
			{
				return case_failure(c, "remove mapped owner", int(commit_status));
			}
		}
	}
	if c.output.event_count > 0
	{
		commit_status: destruction.Commit_Status = destruction.replacement_output_release(&c.world, &c.output);
		if commit_status != .Ok
		{
			return case_failure(c, "release events", int(commit_status));
		}
	}
	if c.cache.state == .Ready
	{
		stage_status: destruction.Staging_Status = destruction.shape_cache_destroy(&c.world, &c.cache);
		if stage_status != .Ok
		{
			return case_failure(c, "destroy cache", int(stage_status));
		}
	}
	if c.original_body != physics.body_handle_invalid()
	{
		status = physics.body_remove(&c.world, c.original_body);
		if status != .Ok
		{
			return case_failure(c, "remove original", int(status));
		}
		c.original_body = physics.body_handle_invalid();
	}
	if c.floor != physics.static_handle_invalid()
	{
		status = physics.static_remove(&c.world, c.floor, .None);
		if status != .Ok
		{
			return case_failure(c, "remove floor", int(status));
		}
		c.floor = physics.static_handle_invalid();
	}
	owned: [3]^physics.Shape_Handle = {&c.original_shape, &c.original_hull, &c.floor_shape};
	for handle in owned
	{
		if handle^ != physics.shape_handle_invalid()
		{
			status = physics.shape_remove(&c.world, handle^);
			if status != .Ok
			{
				return case_failure(c, "remove source shape", int(status));
			}
			handle^ = physics.shape_handle_invalid();
		}
	}
	if c.world != nil
	{
		status = physics.world_destroy(&c.world);
		if status != .Ok
		{
			return case_failure(c, "destroy world", int(status));
		}
	}
	if c.pool.state == .Ready
	{
		if c.route.handles.memory != nil
		{
			returned: memory.Memory_Status = memory.buffer_pool_return(&c.pool, &c.route.handles);
			if returned != .Ok
			{
				return case_failure(c, "return contact handles", int(returned));
			}
		}
		status = physics.buffer_pool_destroy(&c.pool);
		if status != .Ok
		{
			return case_failure(c, "destroy pool", int(status));
		}
	}
	if c.instances[0].state == .Live
	{
		instance_status: destruction.Instance_Status = destruction.instance_release(c.instances[:], c.id);
		if instance_status != .Ok
		{
			return case_failure(c, "release instance", int(instance_status));
		}
	}
	if c.asset.state == .Ready
	{
		asset_status: destruction.Asset_Status = destruction.asset_destroy(&c.asset);
		if asset_status != .Ok
		{
			return case_failure(c, "destroy asset", int(asset_status));
		}
	}
	if c.hull.state == .Ready
	{
		status = cooking.cooked_hull_destroy(&c.hull);
		if status != .Ok
		{
			return case_failure(c, "destroy hull", int(status));
		}
	}
	if c.ctx.state == .Ready
	{
		status = cooking.cooking_context_destroy(&c.ctx);
		if status != .Ok
		{
			return case_failure(c, "destroy cooking", int(status));
		}
	}
	c.state = .Empty;
	return .Ok;
}
