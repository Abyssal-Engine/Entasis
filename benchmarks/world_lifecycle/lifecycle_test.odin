package world_lifecycle

import "core:testing"
import physics "entasis:physics"
import cooking "entasis:cooking"

@(test)
world_lifecycle_teardown_releases_imported_assets :: proc(t: ^testing.T)
{
	Setup_Phase :: enum u8
	{
		Incomplete,
		Complete,
	}
	owner: Owner;
	setup_phase: Setup_Phase = .Incomplete;
	defer
	{
		destruction_statuses: [5]physics.Status;
		destroy(&owner, &destruction_statuses);
		if setup_phase == .Complete
		{
			for status, index in destruction_statuses
			{
				testing.expectf(t, status == .Ok, "teardown operation %d returned %v", index, status);
			}
			testing.expect(t, owner.world == nil);
			testing.expect_value(t, owner.cooking.live_assets, 0);
			testing.expect_value(t, owner.cooking.state, cooking.Cooking_Context_State.Disposed);
		}
	}
	initialization_statuses: [2]physics.Status;
	initialize(&owner, world_description(1), &initialization_statuses);
	for status, index in initialization_statuses
	{
		if !testing.expectf(t, status == .Ok, "initialization operation %d returned %v", index, status)
		{
			return;
		}
	}
	box_status: physics.Status;
	owner.box, box_status = physics.shape_add(&owner.world, physics.box(1, 1, 1));
	if !testing.expect_value(t, box_status, physics.Status.Ok)
	{
		return;
	}
	geometry: Geometry = fixture_geometry();
	cooking_statuses: [6]physics.Status;
	import_cooked(&owner, &geometry, &cooking_statuses);
	for status, index in cooking_statuses
	{
		if !testing.expectf(t, status == .Ok, "cook/import operation %d returned %v", index, status)
		{
			return;
		}
	}
	setup_phase = .Complete;
	testing.expect_value(t, owner.cooking.live_assets, 3);
}
