// optional, world-independent destruction assets. construction is cold work
package destruction

import memory "entasis:memory"

import "base:intrinsics"

import cooking "entasis:cooking"
import physics "entasis:physics"

Chunk_ID :: distinct i32;
Bond_ID :: distinct i32;
CHUNK_ID_NONE :: Chunk_ID(-1);

Chunk_Support :: enum u8
{
	None,
	Support,
}

Chunk_Anchor :: enum u8
{
	Free,
	World,
}

Asset_State :: enum u8
{
	Empty,
	Ready,
	Disposed,
}

Asset_Status :: enum u8
{
	Ok,
	Invalid_Context,
	Invalid_Description,
	Invalid_Shape,
	Invalid_Chunk,
	Invalid_Material,
	Invalid_Hierarchy,
	Invalid_Bond,
	Duplicate_Bond,
	Capacity_Missing,
	Disposed,
}

// local_pose transforms the centered cooked hull into the common asset frame.
// parent describes hierarchy only. it does not compose transforms. a parent
// must precede its children. exactly one support chunk covers each leaf path.
// mass is declared physical mass, not inverse mass. contact materials reuse the
// existing engine value and validation. there is no second material registry
Chunk :: struct
{
	local_pose: physics.Rigid_Pose,
	mass: f32,
	material: physics.Material,
	shape_slot: i32,
	parent: Chunk_ID,
	support: Chunk_Support,
	anchor: Chunk_Anchor,
}

// normal points from a toward b. centroid and normal use the asset frame.
// construction orders a < b, reverses the normal on a swap, and normalizes it.
// Bond_ID remains the input array index, irrespective of neighbor row sorting
Bond :: struct
{
	a, b: Chunk_ID,
	centroid: physics.Vector3,
	normal: physics.Vector3,
	area: f32,
	strength: f32,
}

Adjacency_Entry :: struct
{
	neighbor: Chunk_ID,
	bond: Bond_ID,
}

Asset_Description :: struct
{
	chunks: []Chunk,
	bonds: []Bond,
	shape_slots: []^cooking.Cooked_Hull,
}

// one owning handle, never shallow-copy for independent destruction. share a
// stable ^Asset between readers. all arrays are immutable after publication.
// the descriptors and slot table are copied. the hull objects/topology are not.
// keep every borrowed hull and its context stable, alive and unchanged until
// this asset and all readers are finished. asset_destroy does not destroy hulls.
// the metadata owner must be initialized with cooking_context_init_with_allocator
// (All_Owned pool), ensuring failure cleanup and valid returns cannot allocate
Asset :: struct
{
	storage: memory.Buffer(u8),
	chunks: []Chunk,
	bonds: []Bond,
	shape_slots: []^cooking.Cooked_Hull,
	adjacency_offsets: []i32,
	adjacency: []Adjacency_Entry,
	owner: ^cooking.Cooking_Context,
	support_chunk_count: i32,
	state: Asset_State,
}

// byte offsets are setup-only data. they are not retained in an asset
Asset_Layout :: struct
{
	chunks, bonds, adjacency_offsets, adjacency, byte_count: int,
}

// counts are admitted before any input dereference or pool request. all offsets
// are 8-byte aligned. the existing pool supplies 128-byte aligned storage
asset_storage_layout :: proc "contextless" (
	chunk_count, bond_count, shape_count: int,
) -> (Asset_Layout, Asset_Status)
{
	if chunk_count <= 0 || bond_count < 0 || shape_count <= 0
	{
		return {}, .Invalid_Description;
	}
	maximum_bytes: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if chunk_count > maximum_bytes / size_of(Chunk) ||
		bond_count > maximum_bytes / size_of(Bond) ||
		shape_count > maximum_bytes / size_of(^cooking.Cooked_Hull)
	{
		return {}, .Capacity_Missing;
	}
	// the independently bounded counts make every intermediate safe in int on
	// the supported AMD64 target, including two directed entries and C + 1
	layout: Asset_Layout;
	layout.chunks = (shape_count * size_of(^cooking.Cooked_Hull) + 7) & ~int(7);
	layout.bonds = (layout.chunks + chunk_count * size_of(Chunk) + 7) & ~int(7);
	layout.adjacency_offsets = (layout.bonds + bond_count * size_of(Bond) + 7) & ~int(7);
	layout.adjacency = (layout.adjacency_offsets + (chunk_count + 1) * size_of(i32) + 7) & ~int(7);
	layout.byte_count = layout.adjacency + 2 * bond_count * size_of(Adjacency_Entry);
	if layout.byte_count > maximum_bytes
	{
		return {}, .Capacity_Missing;
	}
	return layout, .Ok;
}

// one allocation of metadata, no topology clone, no scheduler or world access.
// call only on the owner of ctx. do not concurrently mutate the descriptors or
// borrowed hulls. a failure returns an empty result and no live asset reference
asset_create :: proc (
	ctx: ^cooking.Cooking_Context, description: Asset_Description, allocation: ^memory.Memory_Status = nil,
) -> (Asset, Asset_Status)
{
	if ctx == nil || ctx.state != .Ready || ctx.pool.allocation_scope != .All_Owned
	{
		return {}, .Invalid_Context;
	}
	layout: Asset_Layout;
	status: Asset_Status;
	layout, status = asset_storage_layout(len(description.chunks), len(description.bonds), len(description.shape_slots));
	if status != .Ok
	{
		return {}, status;
	}
	status = asset_validate_shape_slots(description.shape_slots);
	if status != .Ok
	{
		return {}, status;
	}
	storage: memory.Buffer(u8);
	memory_status: memory.Memory_Status;
	storage, memory_status = memory.buffer_pool_take(&ctx.pool, u8, layout.byte_count);
	if memory_status != .Ok
	{
		memory.record_allocator_refusal(memory_status, allocation);
		return {}, .Capacity_Missing;
	}
	asset: Asset = {
		storage=storage,
		shape_slots=([^]^cooking.Cooked_Hull)(storage.memory)[:len(description.shape_slots)],
		chunks=([^]Chunk)(&storage.memory[layout.chunks])[:len(description.chunks)],
		bonds=([^]Bond)(&storage.memory[layout.bonds])[:len(description.bonds)],
		adjacency_offsets=([^]i32)(&storage.memory[layout.adjacency_offsets])[:len(description.chunks) + 1],
		adjacency=([^]Adjacency_Entry)(&storage.memory[layout.adjacency])[:2 * len(description.bonds)],
		owner=ctx,
	};
	intrinsics.mem_copy_non_overlapping(raw_data(asset.shape_slots), raw_data(description.shape_slots), min(len(asset.shape_slots), len(description.shape_slots)) * size_of((description.shape_slots)[0]));
	intrinsics.mem_copy_non_overlapping(raw_data(asset.chunks), raw_data(description.chunks), min(len(asset.chunks), len(description.chunks)) * size_of((description.chunks)[0]));
	intrinsics.mem_copy_non_overlapping(raw_data(asset.bonds), raw_data(description.bonds), min(len(asset.bonds), len(description.bonds)) * size_of((description.bonds)[0]));
	status = asset_validate_chunks(&asset);
	if status == .Ok
	{
		status = asset_build_adjacency(&asset);
	}
	if status != .Ok
	{
		// All_Owned reserves return metadata when allocating each pool block.
		// no intervening owner mutation is allowed during this construction
		_ = memory.buffer_pool_return(&ctx.pool, &storage);
		return {}, status;
	}
	asset.state = .Ready;
	ctx.live_assets += 1;
	return asset, .Ok;
}

// trusted graph read. chunk must belong to this asset. external readers require
// Ready. the builder also uses this after initializing the private CSR layout.
// no revalidation, allocation or shared mutation occurs on the traversal path
asset_neighbors :: proc "contextless" (asset: ^Asset, chunk: Chunk_ID) -> []Adjacency_Entry
{
	index: int = int(chunk);
	return asset.adjacency[int(asset.adjacency_offsets[index]):int(asset.adjacency_offsets[index + 1])];
}

// the caller must join all asset readers and destroy instances first. only the
// metadata block is returned. cooked shape destruction remains caller owned
asset_destroy :: proc (asset: ^Asset) -> Asset_Status
{
	if asset == nil || asset.state != .Ready || asset.owner == nil || asset.owner.state != .Ready
	{
		return .Disposed;
	}
	owner: ^cooking.Cooking_Context = asset.owner;
	status: memory.Memory_Status = memory.buffer_pool_return(&owner.pool, &asset.storage);
	if status != .Ok
	{
		return .Capacity_Missing;
	}
	owner.live_assets -= 1;
	asset^ = {state=.Disposed};
	return .Ok;
}

// cold recipe adapter scratch. hulls/slots remain stable for the lifetime of a
// borrowing Asset. chunks/bonds are copied by asset_create and can be reused.
// hulls are nonowning Cooked_Hull views of recipe geometry. never destroy these
// views independently. release assets/readers before the recipe and its context
Asset_Recipe_Workspace :: struct
{
	hulls: []cooking.Cooked_Hull,
	slots: []^cooking.Cooked_Hull,
	chunks: []Chunk,
	bonds: []Bond,
}

// preserves all hierarchy nodes and uses exactly the leaf cover for support.
// no new asset/cooking owner: customize returned leaf anchors/materials, then use
// the ordinary asset_create boundary for validation, copy and CSR construction
asset_recipe_description :: proc "contextless" (
	generated: cooking.Fracture_Bonds, material: physics.Material,
	workspace: Asset_Recipe_Workspace,
) -> (Asset_Description, Asset_Status)
{
	recipe: ^cooking.Cooked_Fracture_Recipe = generated.recipe;
	if recipe == nil || recipe.state != .Ready
	{
		return {}, .Invalid_Description;
	}
	nodes, bonds: int = len(recipe.nodes), len(generated.bonds);
	if len(workspace.hulls) < nodes || len(workspace.slots) < nodes ||
		len(workspace.chunks) < nodes || len(workspace.bonds) < bonds
	{
		return {}, .Capacity_Missing;
	}
	for node, index in recipe.nodes
	{
		workspace.hulls[index] = {hull=node.hull^, owner=recipe.owner, state=.Ready};
		workspace.slots[index] = &workspace.hulls[index];
		workspace.chunks[index] = {
			local_pose=node.local_pose, mass=node.mass, material=material,
			shape_slot=i32(index), parent=Chunk_ID(node.parent), anchor=.Free,
		};
		if node.first_child == -1
		{
			workspace.chunks[index].support = .Support;
		}
	}
	for bond, index in generated.bonds
	{
		workspace.bonds[index] = {
			a=Chunk_ID(bond.a), b=Chunk_ID(bond.b), centroid=bond.centroid,
			normal=bond.normal, area=bond.area, strength=bond.strength,
		};
	}
	return {
		chunks=workspace.chunks[:nodes], bonds=workspace.bonds[:bonds],
		shape_slots=workspace.slots[:nodes],
	}, .Ok;
}
