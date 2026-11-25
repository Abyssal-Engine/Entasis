// a new instance generation from immutable revision lineage and frozen old state
package destruction

import "base:intrinsics"

import cooking "entasis:cooking"
import memory "entasis:memory"

// producer receipt associates the target generation with the exact migrated
// source, without adding revision fields to every ordinary Instance. borrowed
// revision/slot lifetimes are the same as the new instance's asset lifetime
Revision_Instance :: struct
{
	source, target: Instance_ID,
	revision: ^Asset_Revision,
}

Revision_Health_Policy :: enum u8
{
	Unspecified,
	Conserve_By_Area,
}

// positive finite f32 health rounded toward zero, not above its f64 allowance.
// zero is exactly broken. inputs here come from validated nonnegative residual
// budgets bounded by source f32 health and positive finite authored strength
revision_health_narrow :: proc "contextless" (allowance: f64) -> f32
{
	health: f32 = f32(allowance);
	if f64(health) > allowance
	{
		bits: u32 = transmute(u32)health;
		health = transmute(f32)(bits - 1);
	}
	return health;
}

// one owner phase: finish/cancel queued input and join all mutable source users
// before this call, then keep that source frozen through activation or discard.
// old read-only observers may coexist. no source state, ID or asset is changed.
// the target uses another vacant slot. failure leaves its generation unchanged.
// the revision's source_asset association and actual current application token
// must match. keep revision, borrowed hulls and target context alive for the new
// instance's lifetime, exactly as for an ordinary instance_reserve
//
// unedited bonds preserve health bits. edited descendants receive at most
// min(new strength, old residual * new area / original area). group residuals
// cap the sum at old health, rounded down. detached area loses its share. broken
// ancestors never heal, even if replacement strength is larger. this is explicit
// application damage policy, not a physical material law or repeated damage
//
// source component IDs and per-component existing member order are preserved.
// descendants append to their parent's component. the new member stream is repacked,
// so its range offsets need not equal the old instance's offsets. source ranges
// are unchanged. only inherited dirty groups and cut-containing groups become
// dirty. connectivity_update performs the real edge-deletion partition, with no second graph
//
// live_bytes bounds rounded old+new mutable blocks only, not immutable revision,
// job, native World, pool retention or allocator overhead. combine these with
// the revision's admitted bytes at the concrete activation owner's boundary
instance_revision_reserve :: proc (
	instances: []Instance, source_id: Instance_ID, slot: int,
	ctx: ^cooking.Cooking_Context, revision: ^Asset_Revision,
	current: Fracture_Token, policy: Revision_Health_Policy, live_bytes: u64,
	target_instances: []Instance = nil, allocation: ^memory.Memory_Status = nil,
) -> (Revision_Instance, Asset_Update_Status)
{
	destination_instances: []Instance = target_instances;
	if destination_instances == nil
	{
		destination_instances = instances;
	}
	if policy != .Conserve_By_Area
	{
		return {}, .Invalid_Argument;
	}
	source: ^Instance;
	instance_status: Instance_Status;
	source, instance_status = instance_resolve(instances, source_id);
	if instance_status != .Ok || revision == nil || revision.asset.state != .Ready ||
		source.asset != revision.source_asset || fracture_token_matches(current, revision.parent_token) == .Missing
	{
		return {}, .Stale;
	}
	layout: Instance_Layout;
	layout, instance_status = instance_storage_layout(len(revision.asset.chunks), len(revision.asset.bonds), int(revision.asset.support_chunk_count));
	if instance_status != .Ok || fracture_span_bytes(layout.byte_count) +
		fracture_span_bytes(int(source.storage.length)) > live_bytes
	{
		return {}, .Capacity_Missing;
	}
	target: Instance;
	target, instance_status = instance_reserve_storage(destination_instances, slot, ctx, &revision.asset, allocation=allocation);
	if instance_status != .Ok
	{
		if instance_status == .Capacity_Missing
		{
			return {}, .Capacity_Missing;
		}
		return {}, .Invalid_Argument;
	}
	revision_populate_instance(source, &target, revision);
	destination_instances[slot] = target;
	ctx.live_assets += 1;
	return {source=source_id, target={generation=target.generation, slot=i32(slot)}, revision=revision}, .Ok;
}

@(private)
revision_populate_instance :: proc "contextless" (source, target: ^Instance, revision: ^Asset_Revision)
{
	for &word in target.broken_bonds
	{
		word = 0;
	}
	for &word in target.dirty_component_bits
	{
		word = 0;
	}
	parent_bond: Bond_ID = ASSET_BOND_PARENT_NONE;
	remaining: f64;
	for original_id, id in revision.bond_parents
	{
		bond: Bond = revision.asset.bonds[id];
		if original_id == ASSET_BOND_PARENT_NONE
		{
			target.bond_health[id] = bond.strength;
			continue;
		}
		original: Bond = source.asset.bonds[int(original_id)];
		old_health: f32 = source.bond_health[int(original_id)];
		if original_id != parent_bond
		{
			parent_bond = original_id;
			remaining = f64(old_health);
		}
		health: f32;
		if asset_revision_chunk_changed(revision, original.a) == .Missing &&
			asset_revision_chunk_changed(revision, original.b) == .Missing
		{
			health = old_health;
		}
		else
		{
			allowance: f64 = min(remaining, min(f64(bond.strength), f64(old_health) * f64(bond.area) / f64(original.area)));
			health = revision_health_narrow(allowance);
			remaining -= f64(health);
		}
		target.bond_health[id] = health;
		if health == 0
		{
			target.broken_bonds[id >> 6] |= u64(1) << uint(id & 63);
		}
	}
	if revision.component_parents != nil
	{
		revision_map_members(source, target, revision);
		return;
	}
	target.component_count = source.component_count;
	for index: int = 0; index < int(source.component_count); index += 1
	{
		target.components[index].count = source.components[index].count;
	}
	intrinsics.mem_copy_non_overlapping(raw_data(target.component_by_chunk), raw_data(source.component_by_chunk), min(len(target.component_by_chunk), len(source.component_by_chunk)) * size_of((source.component_by_chunk)[0]));
	old_chunks: int = len(source.asset.chunks);
	for parent, offset in revision.chunk_parents[old_chunks:]
	{
		component: Component_ID = source.component_by_chunk[int(parent)];
		target.component_by_chunk[old_chunks + offset] = component;
		target.components[int(component)].count += 1;
	}
	cursor: i32;
	for index: int = 0; index < int(source.component_count); index += 1
	{
		old: Component_Range = source.components[index];
		target.components[index].start = cursor;
		intrinsics.mem_copy_non_overlapping(raw_data(target.component_members[int(cursor):int(cursor + old.count)]), raw_data(source.component_members[int(old.start):int(old.start + old.count)]), min(len(target.component_members[int(cursor):int(cursor + old.count)]), len(source.component_members[int(old.start):int(old.start + old.count)])) * size_of((source.component_members[int(old.start):int(old.start + old.count)])[0]));
		// reuse the not-yet-published dirty queue as component append cursors
		target.dirty_components[index] = Component_ID(cursor + old.count);
		cursor += target.components[index].count;
	}
	for chunk: int = old_chunks; chunk < len(revision.chunk_parents); chunk += 1
	{
		component: int = int(target.component_by_chunk[chunk]);
		target.component_members[int(target.dirty_components[component])] = Chunk_ID(chunk);
		target.dirty_components[component] += 1;
	}
	intrinsics.mem_copy_non_overlapping(raw_data(target.dirty_component_bits), raw_data(source.dirty_component_bits), min(len(target.dirty_component_bits), len(source.dirty_component_bits)) * size_of((source.dirty_component_bits)[0]));
	intrinsics.mem_copy_non_overlapping(raw_data(target.dirty_components), raw_data(source.dirty_components[:int(source.dirty_count)]), min(len(target.dirty_components), len(source.dirty_components[:int(source.dirty_count)])) * size_of((source.dirty_components[:int(source.dirty_count)])[0]));
	target.dirty_count = source.dirty_count;
	for chunk: int = 0; chunk < old_chunks; chunk += 1
	{
		if asset_revision_chunk_changed(revision, Chunk_ID(chunk)) == .Missing
		{
			continue;
		}
		component: Component_ID = target.component_by_chunk[chunk];
		index: int = int(component);
		bit: u64 = u64(1) << uint(index & 63);
		if target.dirty_component_bits[index >> 6] & bit == 0
		{
			target.dirty_component_bits[index >> 6] |= bit;
			target.dirty_components[int(target.dirty_count)] = component;
			target.dirty_count += 1;
		}
	}
}

// keep each surviving component's published member order. additional halves
// follow the previously existing members in successor chunk order
@(private)
revision_map_members :: proc "contextless" (source, target: ^Instance, revision: ^Asset_Revision)
{
	target.component_count = i32(len(revision.component_parents));
	target.dirty_count = 0;
	for &range in target.components[:int(target.component_count)]
	{
		range = {};
	}
	for parent, chunk in revision.chunk_parents
	{
		source_id := source.component_by_chunk[int(parent)];
		component := revision.component_successors[int(source_id)];
		target.component_by_chunk[chunk] = component;
		target.components[int(component)].count += 1;
	}
	cursor: i32;
	for parent, index in revision.component_parents
	{
		range := source.components[int(parent)];
		target.components[index].start = cursor;
		written := cursor;
		for chunk in source.component_members[int(range.start):int(range.start + range.count)]
		{
			child := revision.chunk_successors[int(chunk)];
			target.component_members[int(written)] = child;
			written += 1;
		}
		target.dirty_components[index] = Component_ID(written);
		cursor += target.components[index].count;
	}
	for parent, chunk in revision.chunk_parents
	{
		if revision.chunk_successors[int(parent)] == Chunk_ID(chunk)
		{
			continue;
		}
		component := target.component_by_chunk[chunk];
		target.component_members[int(target.dirty_components[int(component)])] = Chunk_ID(chunk);
		target.dirty_components[int(component)] += 1;
	}
	for parent, index in revision.component_parents
	{
		range := source.components[int(parent)];
		dirty := source.dirty_component_bits[int(parent) >> 6] & (u64(1) << uint(int(parent) & 63));
		for chunk in source.component_members[int(range.start):int(range.start + range.count)]
		{
			if asset_revision_chunk_changed(revision, chunk) == .Present
			{
				dirty = 1;
				break;
			}
		}
		if dirty != 0
		{
			target.dirty_component_bits[index >> 6] |= u64(1) << uint(index & 63);
			target.dirty_components[int(target.dirty_count)] = Component_ID(index);
			target.dirty_count += 1;
		}
	}
}
