// package cooking provides optional cold collision-asset preparation.
// it owns no scheduler and never mutates a live physics world while cooking
package cooking

import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Cooked_Hull :: struct
{
	hull:   simulation.Convex_Hull,
	center: physics.Vector3,
	owner:  ^Cooking_Context,
	state:  Cooked_Asset_State,
}

// cook_hull builds immutable convex-hull topology from one point cloud. safe on
// a background worker when the ctx and input are owned by that worker
cook_hull :: proc (
	ctx: ^Cooking_Context,
	points: []physics.Vector3,
) -> (Cooked_Hull, physics.Status)
{
	if ctx == nil || ctx.state != .Ready || len(points) < 4
	{
		return {}, .Invalid_Description;
	}
	cooked: Cooked_Hull;
	status := simulation.convex_hull_create_from_point_cloud(
		&cooked.hull, &cooked.center, raw_data(points), len(points), &ctx.pool,
	);
	if status != .Ok
	{
		return {}, status;
	}
	cooked.owner = ctx;
	cooked.state = .Ready;
	ctx.live_assets += 1;
	return cooked, .Ok;
}

cooked_hull_validate :: #force_inline proc "contextless" (
	cooked: ^Cooked_Hull,
) -> physics.Status
{
	if cooked == nil || cooked.state != .Ready || cooked.owner == nil ||
	cooked.owner.state != .Ready
	{
		return .Disposed;
	}
	return simulation.convex_hull_validate(&cooked.hull);
}

cooked_hull_import :: proc (
	world: ^physics.World,
	cooked: ^Cooked_Hull,
) -> (physics.Shape_Handle, physics.Status)
{
	validation := cooked_hull_validate(cooked);
	if validation != .Ok
	{
		return physics.shape_handle_invalid(), validation;
	}
	return physics.shape_import_convex_hull(world, &cooked.hull);
}

cooked_hull_destroy :: proc (cooked: ^Cooked_Hull) -> physics.Status
{
	if cooked == nil || cooked.state != .Ready || cooked.owner == nil ||
	cooked.owner.state != .Ready
	{
		return .Disposed;
	}
	owner := cooked.owner;
	status := simulation.convex_hull_dispose(&cooked.hull, &owner.pool);
	if status != .Ok
	{
		return status;
	}
	owner.live_assets -= 1;
	cooked^ = {state=.Disposed};
	return .Ok;
}
