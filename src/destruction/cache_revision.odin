// one exclusive successor lease for imported hull registration ownership
package destruction

import "base:intrinsics"

import physics "entasis:physics"

// inherited slot identities are asset_revision_create's exact preserved prefix. freezes the old
// cache at Lent. old bodies/compounds and read-only metadata may remain live.
// only the successor may stage/import during the lease, so missing old slots
// cannot be independently imported by two owners. its new slots are private.
// no native references, import, copy of topology or allocation occurs here
//
// keep the predecessor and all backing/metadata stable until cancellation or
// adoption. never shallow-copy a live cache. complete an outstanding successor
// lease before beginning another revision. arbitrary ownership chains are not
// introduced. World mutation and cache stages remain single-owner operations
shape_cache_revision_bind :: proc (
	world: ^physics.World, predecessor: ^Shape_Cache, revision: ^Asset_Revision,
	backing: []physics.Shape_Handle,
) -> (Shape_Cache, Staging_Status)
{
	if predecessor == nil || predecessor.state != .Ready || predecessor.predecessor != nil
	{
		return {}, .In_Use;
	}
	if world == nil || world^ == nil || world^ != predecessor.world
	{
		return {}, .Invalid_World;
	}
	if revision == nil || revision.asset.state != .Ready || revision.source_asset != predecessor.asset ||
		revision.inherited_shape_slots != len(predecessor.handles)
	{
		return {}, .Invalid_Asset;
	}
	if len(backing) < len(revision.asset.shape_slots)
	{
		return {}, .Capacity_Missing;
	}
	source: uintptr = uintptr(raw_data(predecessor.handles));
	target: uintptr = uintptr(raw_data(backing));
	if (target >= source && target - source < uintptr(len(predecessor.handles) * size_of(physics.Shape_Handle))) ||
		(source > target && source - target < uintptr(len(revision.asset.shape_slots) * size_of(physics.Shape_Handle)))
	{
		return {}, .Invalid_Argument;
	}
	cache: Shape_Cache;
	status: Staging_Status;
	cache, status = shape_cache_bind(world, &revision.asset, backing);
	if status != .Ok
	{
		return {}, status;
	}
	if revision.shape_slot_parents != nil
	{
		for parent, index in revision.shape_slot_parents
		{
			if parent >= 0
			{
				cache.handles[index] = predecessor.handles[int(parent)];
			}
		}
	}
	else
	{
		intrinsics.mem_copy_non_overlapping(raw_data(cache.handles), raw_data(predecessor.handles), len(predecessor.handles) * size_of(physics.Shape_Handle));
	}
	cache.predecessor = predecessor;
	cache.slot_parents = revision.shape_slot_parents;
	cache.inherited_slots = revision.inherited_shape_slots;
	predecessor.state = .Lent;
	return cache, .Ok;
}

// join old cache readers before adoption. all old deletion obligations transfer
// to the successor without native removal: older bodies/compounds may still hold
// references, which the existing native registry protects. old metadata can be
// released only after its own readers/instances have joined, and the new asset's
// borrowed cooked geometry must still live. this is ownership transfer, not a
// body-map/instance publication or a successful revision activation claim
//
// shape_cache_destroy on the successor cancels instead: it removes only private
// acquisitions and restores the predecessor to Ready. a blocked native removal
// retains the lease and exact remaining ownership for retry. the predecessor
// cannot be destroyed while Lent. adopt before beginning the next revision
shape_cache_revision_adopt :: proc "contextless" (cache: ^Shape_Cache) -> Staging_Status
{
	if cache == nil || cache.state != .Ready || cache.predecessor == nil || cache.predecessor.state != .Lent
	{
		return .In_Use;
	}
	predecessor: ^Shape_Cache = cache.predecessor;
	if cache.slot_parents != nil
	{
		for parent in cache.slot_parents
		{
			if parent >= 0
			{
				predecessor.handles[int(parent)] = physics.shape_handle_invalid();
			}
		}
		predecessor.state = .Ready;
	}
	else
	{
		for &handle in predecessor.handles
		{
			handle = physics.shape_handle_invalid();
		}
		predecessor^ = {};
	}
	cache.slot_parents = nil;
	cache.predecessor = nil;
	cache.inherited_slots = 0;
	return .Ok;
}
