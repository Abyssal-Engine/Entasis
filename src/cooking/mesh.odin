// package cooking provides optional cold collision-asset preparation.
// it owns no scheduler and never mutates a live physics world while cooking
package cooking

import physics "entasis:physics"
import memory "entasis:memory"
import simulation "entasis:internal/simulation"

Cooked_Mesh :: struct
{
	mesh:  simulation.Mesh,
	owner: ^Cooking_Context,
	state: Cooked_Asset_State,
}

// cook_mesh builds the immutable mesh bounds tree in the cooking context
// backing optionally limits new blocks held by that context
cook_mesh :: proc (
	ctx: ^Cooking_Context,
	triangles: []physics.Triangle,
	scale: physics.Vector3 = {1, 1, 1},
	backing: ^memory.Backing_Budget = nil,
) -> (Cooked_Mesh, physics.Status)
{
	if ctx == nil || ctx.state != .Ready || len(triangles) <= 0
	{
		return {}, .Invalid_Description;
	}
	cooked: Cooked_Mesh;
	status := simulation.mesh_create(
		&cooked.mesh, raw_data(triangles), len(triangles), scale, &ctx.pool, backing,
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

cooked_mesh_import :: proc (
	world: ^physics.World,
	cooked: ^Cooked_Mesh,
) -> (physics.Shape_Handle, physics.Status)
{
	if cooked == nil || cooked.state != .Ready || cooked.owner == nil ||
	cooked.owner.state != .Ready
	{
		return physics.shape_handle_invalid(), .Disposed;
	}
	return physics.shape_import_mesh(world, &cooked.mesh);
}

cooked_mesh_destroy :: proc (cooked: ^Cooked_Mesh) -> physics.Status
{
	if cooked == nil || cooked.state != .Ready || cooked.owner == nil ||
	cooked.owner.state != .Ready
	{
		return .Disposed;
	}
	owner := cooked.owner;
	status := simulation.mesh_dispose(&cooked.mesh, &owner.pool);
	if status != .Ok
	{
		return status;
	}
	owner.live_assets -= 1;
	cooked^ = {state=.Disposed};
	return .Ok;
}

// cooked_mesh_closed_mass_properties computes closed-solid mass properties.
// when recenter is true, the cooked mesh geometry and acceleration tree are
// shifted so the returned center becomes the body pose offset
cooked_mesh_closed_mass_properties :: proc (
	cooked: ^Cooked_Mesh, mass: f32, recenter: bool = true,
) -> (physics.Mesh_Mass_Properties, physics.Status)
{
	if cooked == nil || cooked.state != .Ready || cooked.owner == nil ||
	cooked.owner.state != .Ready
	{
		return {}, .Disposed;
	}
	if recenter
	{
		inertia, center, status := simulation.mesh_closed_inertia_recenter(&cooked.mesh, mass);
		if status != .Ok
		{
			return {}, status;
		}
		volume, _, center_status := simulation.mesh_closed_center_of_mass(&cooked.mesh);
		if center_status != .Ok
		{
			return {}, center_status;
		}
		return {inertia=inertia, center=center, volume=volume}, .Ok;
	}
	inertia, inertia_status := simulation.mesh_closed_inertia(&cooked.mesh, mass);
	if inertia_status != .Ok
	{
		return {}, inertia_status;
	}
	volume, center, center_status := simulation.mesh_closed_center_of_mass(&cooked.mesh);
	if center_status != .Ok
	{
		return {}, center_status;
	}
	return {inertia=inertia, center=center, volume=volume}, .Ok;
}

// cooked_mesh_open_mass_properties computes triangle-soup mass properties
cooked_mesh_open_mass_properties :: proc (
	cooked: ^Cooked_Mesh, mass: f32, recenter: bool = true,
) -> (physics.Mesh_Mass_Properties, physics.Status)
{
	if cooked == nil || cooked.state != .Ready || cooked.owner == nil ||
	cooked.owner.state != .Ready
	{
		return {}, .Disposed;
	}
	if recenter
	{
		inertia, center, status := simulation.mesh_open_inertia_recenter(&cooked.mesh, mass);
		if status != .Ok
		{
			return {}, status;
		}
		return {inertia=inertia, center=center}, .Ok;
	}
	inertia, inertia_status := simulation.mesh_open_inertia(&cooked.mesh, mass);
	if inertia_status != .Ok
	{
		return {}, inertia_status;
	}
	center, center_status := simulation.mesh_open_center_of_mass(&cooked.mesh);
	if center_status != .Ok
	{
		return {}, center_status;
	}
	return {inertia=inertia, center=center}, .Ok;
}
