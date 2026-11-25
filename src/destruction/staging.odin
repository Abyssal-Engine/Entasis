// idle owner-thread geometry preparation. body replacement belongs to commit
package destruction

import math "entasis:math"
import memory "entasis:memory"

import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Staging_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Invalid_World,
	Invalid_Asset,
	Stale_Target,
	Stale_Instance,
	Changed_Partition,
	Capacity_Missing,
	In_Use,
	Import_Failed,
	Cleanup_Blocked,
}

Shape_Cache_State :: enum u8
{
	Empty,
	Ready,
	In_Use,
	Lent,
}

// one caller-backed asset/world mapping. it owns the registered hulls, not their
// cooking inputs. never remove its handles externally or shallow-copy ownership.
// one stage at a time per cache. keep World, asset, cooked hulls and backing alive.
// clear/destroy World only after destroying this cache and all consuming bodies.
// imports copy topology once per used slot. unused slots remain invalid
Shape_Cache :: struct
{
	world: physics.World,
	asset: ^Asset,
	handles: []physics.Shape_Handle,
	state: Shape_Cache_State,
	// at most one successor lease. the predecessor is frozen Lent until this
	// cache is cancelled or adopts its deletion obligations. see cache_revision
	predecessor: ^Shape_Cache,
	inherited_slots: int,
	slot_parents: []i32,
}

// each published component uses its own first member as the geometry origin
// retaining a previous source group's origin changes f32 rounding after a split
// and makes the same immutable component fail exact native geometry matching
component_geometry_frame :: proc "contextless" (asset: ^Asset, members: []Chunk_ID) -> (physics.Vector3, physics.Vector3)
{
	origin: physics.Vector3 = asset.chunks[int(members[0])].local_pose.position;
	mass: f64;
	weighted: [3]f64;
	for member in members
	{
		chunk: Chunk = asset.chunks[int(member)];
		offset: physics.Vector3 = math.vector3_subtract(chunk.local_pose.position, origin);
		mass += f64(chunk.mass);
		weighted += [3]f64{f64(offset.x), f64(offset.y), f64(offset.z)} * f64(chunk.mass);
	}
	return origin, {f32(weighted[0] / mass), f32(weighted[1] / mass), f32(weighted[2] / mass)};
}

// capture before preparing the physical plan. a scalar epoch rejects facade
// mutation (including remove/reuse of the same body handle). no body view or
// registry pointer is retained. the caller owns the source-component/body map.
// this does not invent a body generation or prove that external association
Staging_Target :: struct
{
	world: physics.World,
	parent: physics.Body_Handle,
	epoch: u64,
}

staging_target_capture :: proc "contextless" (
	world: ^physics.World, parent: physics.Body_Handle,
) -> (Staging_Target, physics.Body_State, Staging_Status)
{
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return {}, {}, .Invalid_Argument;
	}
	view: physics.Active_Body_View;
	status: physics.Status;
	view, status = physics.active_body_view(world);
	if status != .Ok
	{
		return {}, {}, .Invalid_World;
	}
	body: physics.Body_State;
	body, status = physics.body_get(world, parent);
	if status != .Ok
	{
		return {}, {}, .Stale_Target;
	}
	return {world=world^, parent=parent, epoch=view.epoch}, body, .Ok;
}

// backing must be disjoint and not already owned by a live cache
shape_cache_bind :: proc (
	world: ^physics.World, asset: ^Asset, backing: []physics.Shape_Handle,
) -> (Shape_Cache, Staging_Status)
{
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return {}, .Invalid_Argument;
	}
	if asset == nil || asset.state != .Ready
	{
		return {}, .Invalid_Asset;
	}
	pool: ^physics.Buffer_Pool;
	status: physics.Status;
	pool, status = physics.world_borrow_pool(world);
	// All_Owned reserves return bookkeeping on allocation, so returning an
	// admitted buffer during OOM cleanup cannot request another allocation
	if status != .Ok || pool.allocation_scope != .All_Owned
	{
		return {}, .Invalid_World;
	}
	if len(backing) < len(asset.shape_slots)
	{
		return {}, .Capacity_Missing;
	}
	for index: int = 0; index < len(asset.shape_slots); index += 1
	{
		backing[index] = physics.shape_handle_invalid();
	}
	return {world=world^, asset=asset, handles=backing[:len(asset.shape_slots)], state=.Ready}, .Ok;
}

// teardown only, after every stage and body using the cache is gone. a referenced
// slot stops cleanup. already removed slots stay invalid and a retry skips them
shape_cache_destroy :: proc (world: ^physics.World, cache: ^Shape_Cache) -> Staging_Status
{
	if cache == nil || world == nil || world^ == nil || world^ != cache.world
	{
		return .Invalid_World;
	}
	if cache.state != .Ready
	{
		return .In_Use;
	}
	for index: int = len(cache.handles) - 1; index >= 0; index -= 1
	{
		if cache.handles[index] == physics.shape_handle_invalid()
		{
			continue;
		}
		parent: int = int(cache.slot_parents[index]) if cache.slot_parents != nil else index;
		if cache.predecessor != nil && parent >= 0 && parent < cache.inherited_slots &&
			cache.predecessor.handles[parent] != physics.shape_handle_invalid()
		{
			// keep this copied handle intact until complete cleanup. a blocked
			// later owned slot may still require retry or ownership adoption
			continue;
		}
		if physics.shape_remove(world, cache.handles[index]) != .Ok
		{
			return .Cleanup_Blocked;
		}
		cache.handles[index] = physics.shape_handle_invalid();
	}
	if cache.predecessor != nil
	{
		cache.predecessor.state = .Ready;
	}
	cache^ = {};
	return .Ok;
}

Shape_Stage_State :: enum u8
{
	Empty,
	Preparing,
	Ready,
	Rolling_Back,
	Releasing,
}

// caller-owned arrays, disjoint from cache/plan/instance data. body output publishes
// only at Ready. shapes journals only new compounds. new_slots journals only hulls
// first imported by this attempt. retried cleanup never replays a removed item.
// keep the prepared plan/backing alive through staging/commit. no shape, body or
// capacity mutation may interleave between successful staging and its consumer
Shape_Stage :: struct
{
	bodies: []physics.Body_State,
	shapes: []physics.Shape_Handle,
	new_slots: []i32,
	children: []physics.Compound_Child,
	cache: ^Shape_Cache,
	target: Staging_Target,
	state: Shape_Stage_State,
	body_count, shape_count, new_count: i32,
	cause: physics.Status,
}

// no body/event transaction or general World reservation is implied. this grows
// only hull/compound registry slots and their ID return capacity. cooking copies
// and compound child buffers may still allocate and are journaled by the caller.
// the stable Simulation owner is scoped here. no batch/shape data view crosses a
// reserve, and the borrow is discarded before geometry imports. borrow advances
// the existing World epoch even when a reserve fails
staging_reserve_shapes :: proc (
	world: ^physics.World, hull_count, compound_count: int,
) -> physics.Status
{
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return .Invalid_Argument;
	}
	maximum_slots: int = int(simulation.TYPED_INDEX_INDEX_MASK) + 1;
	if hull_count < 0 || compound_count < 0 || hull_count > maximum_slots || compound_count > maximum_slots
	{
		return .Capacity_Missing;
	}
	simulation_value: ^physics.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(world);
	if status != .Ok
	{
		return status;
	}
	registry: ^simulation.Shape_Registry = simulation.simulation_shape_registry(simulation_value);
	types: [2]int = {simulation.CONVEX_HULL_TYPE_ID, simulation.COMPOUND_TYPE_ID};
	counts: [2]int = {hull_count, compound_count};
	required: [2]int;
	for type_id, index in types
	{
		required[index] = int(registry.batches[type_id].ids.next_index) +
			max(0, counts[index] - registry.batches[type_id].ids.available_id_count);
		if required[index] > maximum_slots
		{
			return .Capacity_Missing;
		}
	}
	for type_id, index in types
	{
		status = simulation.shape_batch_ensure_capacity(registry, type_id, required[index]);
		if status != .Ok
		{
			return status;
		}
		// includes all existing IDs, not merely this attempt's output, so reverse
		// removals cannot fail after disposing a shape due to ID-stack growth
		if memory.id_pool_ensure_capacity(&registry.batches[type_id].ids, required[index], registry.pool) != .Ok
		{
			return .Capacity_Missing;
		}
	}
	return .Ok;
}

// revalidate only values that may have changed since split_plan_prepare. counts/ranges in the
// successful, immutable physical plan remain producer-owned invariants
staging_validate_plan :: proc "contextless" (
	world: ^physics.World, cache: ^Shape_Cache, target: Staging_Target,
	instances: []Instance, plan: Split_Plan, workspace: Split_Plan_Workspace,
) -> Staging_Status
{
	if world == nil || world^ == nil || world^ != cache.world || world^ != target.world
	{
		return .Invalid_World;
	}
	current: Staging_Target;
	body: physics.Body_State;
	status: Staging_Status;
	current, body, status = staging_target_capture(world, target.parent);
	if status != .Ok || current.epoch != target.epoch || body != plan.parent
	{
		return .Stale_Target;
	}
	instance: ^Instance;
	instance_status: Instance_Status;
	instance, instance_status = instance_resolve(instances, plan.instance);
	if instance_status != .Ok
	{
		return .Stale_Instance;
	}
	if instance.asset != cache.asset
	{
		return .Invalid_Asset;
	}
	for piece in workspace.pieces[:int(plan.piece_count)]
	{
		component: int = int(piece.component);
		if component >= int(instance.component_count) ||
			instance.dirty_component_bits[component >> 6] & (u64(1) << uint(component & 63)) != 0
		{
			return .Changed_Partition;
		}
		live: Component_Range = instance.components[component];
		if live.count != piece.members.count
		{
			return .Changed_Partition;
		}
		for index: int = 0; index < int(live.count); index += 1
		{
			if instance.component_members[int(live.start) + index] != workspace.members[int(piece.members.start) + index]
			{
				return .Changed_Partition;
			}
		}
	}
	return .Ok;
}

// discard Ready geometry without evicting reusable cached hulls. import failure
// enters Rolling_Back and additionally removes only this attempt's new imports.
// cleanup failure keeps exact remaining counts and cache exclusivity. remove
// any improperly attached body reference before retry. never start another stage
// or clear the arrays. shapes in Ready are not replacement bodies in World
shape_stage_discard :: proc (world: ^physics.World, stage: ^Shape_Stage) -> Staging_Status
{
	if stage == nil || stage.state == .Empty
	{
		return .Invalid_Argument;
	}
	if world == nil || world^ == nil || world^ != stage.cache.world
	{
		return .Invalid_World;
	}
	if stage.state == .Ready
	{
		stage.state = .Releasing;
	}
	else if stage.state == .Preparing
	{
		stage.state = .Rolling_Back;
	}
	stage.body_count = 0;
	for stage.shape_count > 0
	{
		index: int = int(stage.shape_count) - 1;
		if physics.shape_remove(world, stage.shapes[index]) != .Ok
		{
			return .Cleanup_Blocked;
		}
		stage.shape_count -= 1;
	}
	if stage.state == .Rolling_Back
	{
		for stage.new_count > 0
		{
			slot: int = int(stage.new_slots[int(stage.new_count) - 1]);
			if physics.shape_remove(world, stage.cache.handles[slot]) != .Ok
			{
				return .Cleanup_Blocked;
			}
			stage.cache.handles[slot] = physics.shape_handle_invalid();
			stage.new_count -= 1;
		}
	}
	stage.new_count = 0;
	stage.cache.state = .Ready;
	stage.cache = nil;
	stage.state = .Empty;
	return .Ok;
}

// owner thread only, idle World, no callbacks/query/step/readers. supply a complete
// successful split_plan_prepare plan and unchanged backing. staging admits only its actual shape
// journals and body-description output, not replacement_commit body-map/event/contact capacity.
// reserve those at the later transaction owner before replacement. this function
// may allocate via existing shape imports. failure is not a zero-copy fallback
shape_stage_prepare :: proc (
	world: ^physics.World, cache: ^Shape_Cache, target: Staging_Target,
	instances: []Instance, plan: Split_Plan, workspace: Split_Plan_Workspace,
	stage: ^Shape_Stage,
) -> Staging_Status
{
	if stage == nil || cache == nil
	{
		return .Invalid_Argument;
	}
	if stage.state != .Empty || cache.state != .Ready
	{
		return .In_Use;
	}
	status: Staging_Status = staging_validate_plan(world, cache, target, instances, plan, workspace);
	if status != .Ok
	{
		return status;
	}
	piece_count: int = int(plan.piece_count);
	maximum_new: int = 0;
	maximum_children: int = 0;
	for piece in workspace.pieces[:piece_count]
	{
		maximum_children = max(maximum_children, int(piece.members.count));
		for member: int = int(piece.members.start); member < int(piece.members.start + piece.members.count); member += 1
		{
			slot: int = int(cache.asset.chunks[int(workspace.members[member])].shape_slot);
			if cache.handles[slot] == physics.shape_handle_invalid()
			{
				maximum_new += 1;
			}
		}
	}
	// missing occurrences bound the number of unique new slots without a second
	// slot table or quadratic search. fully cached requests reserve zero hulls
	maximum_new = min(maximum_new, len(cache.handles));
	if len(stage.bodies) < piece_count || len(stage.shapes) < piece_count ||
		len(stage.new_slots) < maximum_new || len(stage.children) < maximum_children
	{
		return .Capacity_Missing;
	}
	stage.cause = staging_reserve_shapes(world, maximum_new, piece_count);
	if stage.cause != .Ok
	{
		return .Import_Failed;
	}
	cache.state = .In_Use;
	stage.cache = cache;
	stage.state = .Preparing;
	for piece, piece_index in workspace.pieces[:piece_count]
	{
		count: int = int(piece.members.count);
		origin, center: physics.Vector3;
		origin, center = component_geometry_frame(cache.asset,
			workspace.members[int(piece.members.start):int(piece.members.start) + count]);
		for index: int = 0; index < count; index += 1
		{
			chunk: Chunk = cache.asset.chunks[int(workspace.members[int(piece.members.start) + index])];
			slot: int = int(chunk.shape_slot);
			if cache.handles[slot] == physics.shape_handle_invalid()
			{
				handle: physics.Shape_Handle;
				handle, stage.cause = physics.shape_import_convex_hull(world, &cache.asset.shape_slots[slot].hull);
				if stage.cause != .Ok
				{
					break;
				}
				cache.handles[slot] = handle;
				stage.new_slots[int(stage.new_count)] = i32(slot);
				stage.new_count += 1;
			}
			stage.children[index] = physics.compound_child(cache.handles[slot], {
				position=math.vector3_subtract(math.vector3_subtract(chunk.local_pose.position, origin), center),
				orientation=chunk.local_pose.orientation,
			});
		}
		if stage.cause != .Ok
		{
			break;
		}
		handle: physics.Shape_Handle;
		if count == 1 && stage.children[0].local_position == (physics.Vector3{}) &&
			stage.children[0].local_orientation == (physics.Quaternion{w=1})
		{
			handle = stage.children[0].shape_index;
		}
		else
		{
			handle, stage.cause = physics.shape_import_compound(world, stage.children[:count]);
			if stage.cause != .Ok
			{
				break;
			}
			stage.shapes[int(stage.shape_count)] = handle;
			stage.shape_count += 1;
		}
		stage.bodies[piece_index] = piece.body;
		stage.bodies[piece_index].collidable.shape = handle;
	}
	if stage.cause != .Ok
	{
		status = shape_stage_discard(world, stage);
		return .Import_Failed if status == .Ok else status;
	}
	// imports are done. discard all intermediate views and publish pointer-free
	// body descriptions plus the refreshed epoch for the immediate replacement_commit consumer
	parent: physics.Body_State;
	stage.target, parent, status = staging_target_capture(world, target.parent);
	stage.body_count = plan.piece_count;
	stage.state = .Ready;
	return .Ok;
}

// commit-only transfer after every body has been added and the parent retired.
// the caller has copied each compound obligation into its fragment body map.
// no removal, allocation or fallible operation occurs after that commit point.
// this is not cancellation: cached hulls and live compounds remain registered
shape_stage_transfer :: proc "contextless" (stage: ^Shape_Stage)
{
	stage.shape_count = 0;
	stage.new_count = 0;
	stage.body_count = 0;
	stage.cache.state = .Ready;
	stage.cache = nil;
	stage.state = .Empty;
}
