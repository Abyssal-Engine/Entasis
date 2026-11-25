package destruction_connectivity

import assets "entasis_examples:showcases/destruction_assets"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

case_destroy :: proc(c: ^Case) -> physics.Status
{
	if c.state == .Empty
	{
		return .Ok;
	}
	if .Tracker in c.contact_owners
	{
		status: physics.Status = physics.contact_tracker_destroy(&c.tracker);
		if status != .Ok
		{
			return status;
		}
		c.contact_owners -= {.Tracker};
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
	status: physics.Status = assets.fracture_scene_destroy(&c.world, &c.world_pool, &c.session, &c.dispatcher, &c.live);
	if status != .Ok
	{
		return status;
	}
	if .Properties in c.contact_owners
	{
		status = physics.collision_property_destroy(&c.properties);
		if status != .Ok
		{
			return status;
		}
		c.contact_owners -= {.Properties};
	}
	if c.asset.state == .Ready && destruction.asset_destroy(&c.asset) != .Ok
	{
		return .Shape_In_Use;
	}
	for &hull in c.hulls
	{
		if hull.state == .Ready && cooking.cooked_hull_destroy(&hull) != .Ok
		{
			return .Shape_In_Use;
		}
	}
	if c.cooking_context.state == .Ready && cooking.cooking_context_destroy(&c.cooking_context) != .Ok
	{
		return .Shape_In_Use;
	}
	case_release_rows(c, &c.rows);
	case_release_rows(c, &c.next_rows);
	delete(c.contact_events, c.contact_allocator);
	delete(c.impact_roots, c.contact_allocator);
	delete(c.impact_regions, c.contact_allocator);
	delete(c.impact_handles, c.contact_allocator);
	delete(c.impact_pressure, c.contact_allocator);
	delete(c.shot_loads, c.contact_allocator);
	delete(c.motions, c.contact_allocator);
	delete(c.commands, c.contact_allocator);
	delete(c.cut_proposals, c.contact_allocator);
	delete(c.cut_events, c.contact_allocator);
	delete(c.cut_members, c.contact_allocator);
	c^ = {};
	return .Ok;
}
