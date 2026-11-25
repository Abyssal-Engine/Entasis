// compound ring geometry for native destruction regression fixtures
package destruction_architecture

import "core:mem"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"

Asset_Kit_State :: enum u8
{
	Empty,
	Building,
	Ready,
}

// the caller keeps this owner at one address until every asset, hull and
// interface borrower has finished. the cooking pool owns all backing spans
// construction failures retain their exact prefix for asset_kit_destroy
Asset_Kit :: struct
{
	state: Asset_Kit_State,
	ctx: cooking.Cooking_Context,
	asset: destruction.Asset,
	hulls: []cooking.Cooked_Hull,
	interfaces: []destruction.Bond_Interface,
	interface_vertices: []physics.Vector3,
	mass_children: []physics.Compound_Mass_Child,
	mass: destruction.Split_Mass_Data,
	properties: physics.Compound_Mass_Properties,
}

// setup for this kit's convex pieces and four-vertex authored interfaces
asset_kit_init :: proc (
	kit: ^Asset_Kit, hull_count, bond_count: int, allocator: mem.Allocator,
) -> physics.Status
{
	if kit == nil || kit.state != .Empty || hull_count <= 0 || bond_count < 0 || bond_count > int(max(i32)) / 4
	{
		return .Invalid_Argument;
	}
	status: physics.Status = cooking.cooking_context_init_with_allocator(&kit.ctx, allocator, 4096);
	if status != .Ok
	{
		return status;
	}
	kit.state = .Building;
	hulls: memory.Buffer(cooking.Cooked_Hull);
	hull_status: memory.Memory_Status;
	hulls, hull_status = memory.buffer_pool_take(&kit.ctx.pool, cooking.Cooked_Hull, hull_count);
	if hull_status != .Ok
	{
		return .Capacity_Missing;
	}
	kit.hulls = hulls.memory[:hull_count];
	for &hull in kit.hulls
	{
		hull = {};
	}
	if bond_count > 0
	{
		interfaces: memory.Buffer(destruction.Bond_Interface);
		interface_status: memory.Memory_Status;
		interfaces, interface_status = memory.buffer_pool_take(&kit.ctx.pool, destruction.Bond_Interface, bond_count);
		if interface_status != .Ok
		{
			return .Capacity_Missing;
		}
		kit.interfaces = interfaces.memory[:bond_count];
		vertices: memory.Buffer(physics.Vector3);
		vertex_status: memory.Memory_Status;
		vertices, vertex_status = memory.buffer_pool_take(&kit.ctx.pool, physics.Vector3, bond_count * 4);
		if vertex_status != .Ok
		{
			return .Capacity_Missing;
		}
		kit.interface_vertices = vertices.memory[:bond_count * 4];
		for &interface, index in kit.interfaces
		{
			interface = {vertices=kit.interface_vertices[index * 4:index * 4 + 4]};
		}
	}
	children: memory.Buffer(physics.Compound_Mass_Child);
	child_status: memory.Memory_Status;
	children, child_status = memory.buffer_pool_take(&kit.ctx.pool, physics.Compound_Mass_Child, hull_count);
	if child_status != .Ok
	{
		return .Capacity_Missing;
	}
	kit.mass_children = children.memory[:hull_count];
	return .Ok;
}

// the descriptor arrays are borrowed only for construction. immutable asset
// metadata and all mass tensors are produced by the existing native APIs
asset_kit_finish :: proc (
	kit: ^Asset_Kit, chunks: []destruction.Chunk, bonds: []destruction.Bond,
	slots: []^cooking.Cooked_Hull,
) -> physics.Status
{
	asset_status: destruction.Asset_Status;
	kit.asset, asset_status = destruction.asset_create(&kit.ctx, {chunks=chunks, bonds=bonds, shape_slots=slots});
	if asset_status != .Ok
	{
		return .Capacity_Missing if asset_status == .Capacity_Missing else .Invalid_Description;
	}
	mass_status: destruction.Split_Status;
	kit.mass, mass_status = destruction.split_mass_prepare(&kit.asset, kit.mass_children);
	if mass_status != .Ok
	{
		return .Invalid_Description;
	}
	status: physics.Status;
	kit.properties, status = physics.compound_mass_properties_precomputed(kit.mass.children);
	if status != .Ok
	{
		return status;
	}
	kit.state = .Ready;
	return .Ok;
}

// release scene/session borrowers first. each successful destruction clears its
// own native owner, so a failed cleanup can resume from the retained prefix
asset_kit_destroy :: proc (kit: ^Asset_Kit) -> physics.Status
{
	if kit == nil
	{
		return .Invalid_Argument;
	}
	if kit.state == .Empty
	{
		return .Ok;
	}
	if kit.asset.state == .Ready
	{
		status: destruction.Asset_Status = destruction.asset_destroy(&kit.asset);
		if status != .Ok
		{
			return .Shape_In_Use;
		}
	}
	for &hull in kit.hulls
	{
		if hull.state == .Ready
		{
			status: physics.Status = cooking.cooked_hull_destroy(&hull);
			if status != .Ok
			{
				return status;
			}
		}
	}
	status: physics.Status = cooking.cooking_context_destroy(&kit.ctx);
	if status == .Ok
	{
		kit^ = {};
	}
	return status;
}
