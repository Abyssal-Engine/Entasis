// idle owner-thread replacement. no readers, stepping or callbacks may interleave
package destruction

import collections "entasis:collections"
import memory "entasis:memory"

import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Commit_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Invalid_World,
	Stale_Target,
	Stale_Instance,
	Changed_Partition,
	Capacity_Missing,
	In_Use,
	Sleeping_Parent,
	External_Constraint,
	Anchored_Component,
	Structural_Failure,
	Cleanup_Blocked,
}

Body_Map_State :: enum u8
{
	Empty,
	Ready,
	In_Use,
}

// a valid owned_shape is a registry-deletion obligation, not a body reference.
// initial application bodies/shapes are borrowed. authored fragment compounds
// are owned here. their cache owns shared imported hulls. runtime-cut activation
// can transfer a private imported hull here instead. both use shape_remove, not
// a second deletion path. after its temporary instance is released, that runtime
// mapping supports teardown or the explicit runtime-cut source lease. it must
// not enter another authored commit against the retired temporary instance
Component_Body :: struct
{
	body: physics.Body_Handle,
	owned_shape: physics.Shape_Handle,
}

// one mapping per instance slot generation. disjoint caller backing has room for all
// possible component IDs. never clear/rebind or shallow-copy a populated mapping.
// do not remove/apply mapped bodies or reuse their shape ownership externally.
// source-component/body association is supplied by the application at attach
Body_Map :: struct
{
	world: physics.World,
	instance: Instance_ID,
	entries: []Component_Body,
	state: Body_Map_State,
}

body_map_bind :: proc "contextless" (
	world: ^physics.World, instances: []Instance, id: Instance_ID,
	backing: []Component_Body,
) -> (Body_Map, Commit_Status)
{
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return {}, .Invalid_Argument;
	}
	instance: ^Instance;
	status: Instance_Status;
	instance, status = instance_resolve(instances, id);
	if status != .Ok
	{
		return {}, .Stale_Instance;
	}
	view: physics.Active_Body_View;
	world_status: physics.Status;
	view, world_status = physics.active_body_view(world);
	if world_status != .Ok
	{
		return {}, .Invalid_World;
	}
	if len(backing) < len(instance.components)
	{
		return {}, .Capacity_Missing;
	}
	for index: int = 0; index < len(instance.components); index += 1
	{
		backing[index] = {body=physics.body_handle_invalid()};
	}
	return {world=world^, instance=id, entries=backing[:len(instance.components)], state=.Ready}, .Ok;
}

// cold initial association only. checks uniqueness against existing associations.
// this O(capacity) setup operation is not part of the O(piece_count) commit path.
// an initial parent can still represent a source group just partitioned by connectivity_update
body_map_attach :: proc "contextless" (
	world: ^physics.World, mapping: ^Body_Map, instances: []Instance,
	component: Component_ID, body: physics.Body_Handle,
) -> Commit_Status
{
	if mapping == nil || world == nil || world^ == nil || world^ != mapping.world
	{
		return .Invalid_World;
	}
	if mapping.state != .Ready
	{
		return .In_Use;
	}
	instance: ^Instance;
	status: Instance_Status;
	instance, status = instance_resolve(instances, mapping.instance);
	if status != .Ok
	{
		return .Stale_Instance;
	}
	if component < 0 || int(component) >= int(instance.component_count)
	{
		return .Invalid_Argument;
	}
	entry: Component_Body = mapping.entries[int(component)];
	if entry.body != physics.body_handle_invalid() || entry.owned_shape != physics.shape_handle_invalid()
	{
		return .In_Use;
	}
	parent: physics.Body_State;
	world_status: physics.Status;
	parent, world_status = physics.body_get(world, body);
	if world_status != .Ok
	{
		return .Stale_Target;
	}
	for existing in mapping.entries
	{
		if existing.body == body
		{
			return .In_Use;
		}
	}
	mapping.entries[int(component)].body = body;
	return .Ok;
}

Published_Fragment :: struct
{
	component: Component_ID,
	body: physics.Body_Handle,
}

// pointer-free publication. fragments indexes the output's immutable published
// prefix. retired_shape owns the removed source's private registration, when
// applicable: an authored compound or a runtime-cut private hull. release it
// before resetting this event buffer. shared cache hulls are never transferred
Replacement_Event :: struct
{
	instance: Instance_ID,
	source: Component_ID,
	parent: physics.Body_Handle,
	fragments: Component_Range,
	detached: Component_Range,
	retired_shape: physics.Shape_Handle,
}

// single owner, disjoint caller backing, no concurrent consumer. observe published
// prefixes after commit returns, never from an allocator/callback during mutation.
// capacity failure leaves all published prefixes and the mapping unchanged
Replacement_Output :: struct
{
	world: physics.World,
	events: []Replacement_Event,
	fragments: []Published_Fragment,
	// historical identity/type/endpoint snapshots, not live handles or recipes.
	// only the published prefix is readable. an unsuccessful preflight may write
	// the unused suffix without detaching anything or publishing a report
	detached: []physics.Constraint_Info,
	event_count, fragment_count, detached_count: i32,
}

Commit_State :: enum u8
{
	Empty,
	Rolling_Back,
	Faulted,
}

// actual added-body journal, not a capacity certificate. an unfinished cleanup
// owns the stage/cache/mapping lock. do not step, mutate the World, or retry commit.
// finish replacement_cleanup first. backing and referenced owners stay stable
Replacement_Transaction :: struct
{
	handles: []physics.Body_Handle,
	stage: ^Shape_Stage,
	mapping: ^Body_Map,
	remaining: i32,
	epoch: u64,
	state: Commit_State,
}

Commit_Result :: struct
{
	status: Commit_Status,
	cause: physics.Status,
	added: i32,
}

@(private)
Commit_Parent_Constraints :: struct
{
	active: []simulation.Body_Constraint_Reference,
	inactive: []simulation.Inactive_Constraint_Record,
	parent: physics.Body_Handle,
	set_index: i32,
}

@(private)
commit_parent_constraints :: proc "contextless" (
	native: ^physics.Simulation, parent: physics.Body_Handle, location: simulation.Body_Memory_Location,
) -> Commit_Parent_Constraints
{
	if location.set_index == simulation.BODIES_ACTIVE_SET_INDEX
	{
		list: ^collections.Quick_List(simulation.Body_Constraint_Reference) =
			&native.bodies.sets.memory[location.set_index].constraints.memory[location.index];
		return {active=list.span.memory[:list.count]};
	}
	// the sleeper stores parked constraints separately and clears the body's
	// list until the island wakes. only this set's exact endpoints belong here
	return {inactive=native.sleeper.inactive_constraints.memory[:native.sleeper.inactive_constraint_count],
		parent=parent, set_index=location.set_index};
}

@(private)
commit_parent_constraint_next :: proc "contextless" (constraints: ^Commit_Parent_Constraints) -> (physics.Constraint_Handle, collections.Presence_Status)
{
	if len(constraints.active) > 0
	{
		handle: physics.Constraint_Handle = constraints.active[0].connecting_constraint_handle;
		constraints.active = constraints.active[1:];
		return handle, .Present;
	}
	for len(constraints.inactive) > 0
	{
		record: ^simulation.Inactive_Constraint_Record = &constraints.inactive[0];
		constraints.inactive = constraints.inactive[1:];
		if record.set_index != constraints.set_index
		{
			continue;
		}
		for body in record.body_handles[:record.body_count]
		{
			if body == constraints.parent
			{
				return record.handle, .Present;
			}
		}
	}
	return physics.constraint_handle_invalid(), .Missing;
}

@(private)
Commit_Constraint_Selection :: enum u8
{
	All,
	External,
}

commit_implicit_contact :: proc "contextless" (type_id: i32) -> collections.Presence_Status
{
	switch type_id
	{
	case simulation.CONTACT_1_ONE_BODY_TYPE_ID ..= simulation.CONTACT_4_NONCONVEX_ONE_BODY_TYPE_ID,
		simulation.CONTACT_2_NONCONVEX_TYPE_ID ..= simulation.CONTACT_4_NONCONVEX_TYPE_ID:
		return .Present;
	}
	return .Missing;
}

@(private)
commit_parent_constraint_count :: proc "contextless" (
	world: ^physics.World, parent: physics.Body_Handle, selection: Commit_Constraint_Selection = .All,
) -> (int, physics.Status)
{
	native, status := physics.world_borrow_simulation(world);
	if status != .Ok
	{
		return 0, status;
	}
	location, location_status := simulation.bodies_resolve(&native.bodies, parent);
	if location_status != .Ok
	{
		return 0, location_status;
	}
	constraints: Commit_Parent_Constraints = commit_parent_constraints(native, parent, location);
	if selection == .All && location.set_index == simulation.BODIES_ACTIVE_SET_INDEX
	{
		return len(constraints.active), .Ok;
	}
	count: int;
	for handle, presence := commit_parent_constraint_next(&constraints); presence == .Present; handle, presence = commit_parent_constraint_next(&constraints)
	{
		if selection == .External
		{
			info, inspected := physics.constraint_inspect(world, handle);
			if inspected != .Ok
			{
				return 0, inspected;
			}
			if commit_implicit_contact(i32(info.type_id)) == .Present
			{
				continue;
			}
		}
		count += 1;
	}
	return count, .Ok;
}

// admit deletion before any replacement add. late activation can admit an
// inactive parent without waking it. only built-in contacts are implicit.
// external removal requires reserved snapshots
// and Detach_And_Report. type IDs 11-14 are not contact types.
// return-stack capacity prevents body/contact retirement from allocating after
// mutation. per-body constraint lists can still allocate during body_add_batch.
// its documented failed prefix is compensated while the parent remains live
commit_reserve_removal :: proc (
	world: ^physics.World, parent: physics.Body_Handle, additional_bodies: int,
	external_policy: External_Constraint_Policy = .Reject_Connected,
	detached: []physics.Constraint_Info = nil,
	activation_policy: Parent_Activation_Policy = .Require_Active,
) -> (Commit_Status, physics.Status, int)
{
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return .Invalid_Argument, .Invalid_Argument, 0;
	}
	if (external_policy != .Reject_Connected && external_policy != .Detach_And_Report) ||
		(activation_policy != .Require_Active && activation_policy != .Wake_Before_Remove)
	{
		return .Invalid_Argument, .Invalid_Argument, 0;
	}
	maximum_bodies: int = int(simulation.BODY_REFERENCE_INDEX_MASK) + 1;
	if additional_bodies < 0 || additional_bodies > maximum_bodies
	{
		return .Capacity_Missing, .Capacity_Missing, 0;
	}
	simulation_value: ^physics.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(world);
	if status != .Ok
	{
		return .Invalid_World, status, 0;
	}
	if simulation_value.pool.allocation_scope != .All_Owned
	{
		return .Invalid_World, .Invalid_Argument, 0;
	}
	location: simulation.Body_Memory_Location;
	location, status = simulation.bodies_resolve(&simulation_value.bodies, parent);
	if status != .Ok
	{
		return .Stale_Target, status, 0;
	}
	if location.set_index != simulation.BODIES_ACTIVE_SET_INDEX && activation_policy == .Require_Active
	{
		return .Sleeping_Parent, .Invalid_Argument, 0;
	}
	constraint_state: physics.Constraint_State = .Active if location.set_index == simulation.BODIES_ACTIVE_SET_INDEX else .Inactive;
	// no body-data view crosses a reservation. the stable Simulation owner does
	constraints: Commit_Parent_Constraints = commit_parent_constraints(simulation_value, parent, location);
	detached_count, constraint_count: int;
	for handle, presence := commit_parent_constraint_next(&constraints); presence == .Present; handle, presence = commit_parent_constraint_next(&constraints)
	{
		constraint_count += 1;
		info: physics.Constraint_Info;
		info, status = physics.constraint_inspect(world, handle);
		if status != .Ok || info.state != constraint_state
		{
			return .Structural_Failure, .Invalid_Argument, 0;
		}
		if commit_implicit_contact(i32(info.type_id)) == .Missing
		{
			if external_policy == .Reject_Connected
			{
				return .External_Constraint, .Invalid_Argument, 0;
			}
			if detached_count >= len(detached)
			{
				return .Capacity_Missing, .Capacity_Missing, 0;
			}
			detached[detached_count] = info;
			detached_count += 1;
		}
	}
	available: int = simulation_value.bodies.handle_pool.available_id_count;
	new_ids: int = max(0, additional_bodies - available);
	next_index: int = int(simulation_value.bodies.handle_pool.next_index);
	if new_ids > maximum_bodies - next_index || additional_bodies > maximum_bodies -
		simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX].count
	{
		return .Capacity_Missing, .Capacity_Missing, 0;
	}
	// a failed addition returns its claimed ID before prefix rollback. at most
	// max(available, additional_bodies) IDs then need slots. on success only
	// the parent is returned after the adds consume available IDs. teardown
	// (additional_bodies=0) therefore needs available+1. do not reserve next_index
	return_capacity: int = max(max(available, additional_bodies), max(0, available - additional_bodies) + 1);
	if memory.id_pool_ensure_capacity(&simulation_value.bodies.handle_pool, return_capacity, simulation_value.pool) != .Ok
	{
		return .Structural_Failure, .Capacity_Missing, 0;
	}
	if constraint_count > 0 && memory.id_pool_ensure_capacity(&simulation_value.solver.handle_pool,
		simulation_value.solver.handle_pool.available_id_count + constraint_count, simulation_value.pool) != .Ok
	{
		return .Structural_Failure, .Capacity_Missing, 0;
	}
	return .Ok, .Ok, detached_count;
}

// retain exact progress if a structural/shape operation cannot finish. a body
// journal cannot survive unrelated World mutation because handles are reusable.
// once bodies are gone, shape_stage_discard permits removal of blocking refs
replacement_cleanup :: proc (world: ^physics.World, transaction: ^Replacement_Transaction) -> Commit_Status
{
	if transaction == nil || transaction.state != .Rolling_Back
	{
		return .Invalid_Argument;
	}
	if world == nil || world^ == nil || world^ != transaction.mapping.world
	{
		return .Invalid_World;
	}
	if transaction.remaining > 0
	{
		view: physics.Active_Body_View;
		status: physics.Status;
		view, status = physics.active_body_view(world);
		if status != .Ok || view.epoch != transaction.epoch
		{
			return .Stale_Target;
		}
		for transaction.remaining > 0
		{
			index: int = int(transaction.remaining) - 1;
			status = physics.body_remove(world, transaction.handles[index]);
			if status != .Ok
			{
				view, _ = physics.active_body_view(world);
				transaction.epoch = view.epoch;
				return .Cleanup_Blocked;
			}
			transaction.handles[index] = physics.body_handle_invalid();
			transaction.remaining -= 1;
		}
	}
	if shape_stage_discard(world, transaction.stage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	transaction.mapping.state = .Ready;
	transaction.stage = nil;
	transaction.mapping = nil;
	transaction.state = .Empty;
	return .Ok;
}

@(private)
replacement_compensate :: proc (
	world: ^physics.World, transaction: ^Replacement_Transaction, cause: physics.Status,
) -> Commit_Result
{
	view, _ := physics.active_body_view(world);
	transaction.epoch = view.epoch;
	result: Commit_Result = {status=.Structural_Failure, cause=cause, added=transaction.remaining};
	if replacement_cleanup(world, transaction) != .Ok
	{
		result.status = .Cleanup_Blocked;
	}
	return result;
}

// actual activation and publication. the parent stays alive through every add.
// body_add_batch owns body/solver-index/active-tree preflight. the local preflight
// owns removal returns and caller arrays. no physics step/observer may interleave.
// the native removal path is allocation-free for an admitted active parent with
// native contacts/declared external constraints and All_Owned storage. an
// unexpected invariant failure is Faulted, not a claim that arbitrary low-level
// mutation rolls back. custom callbacks still obey the no-reentry contract
replacement_commit :: proc (
	world: ^physics.World, mapping: ^Body_Map, instances: []Instance,
	plan: Split_Plan, workspace: Split_Plan_Workspace, stage: ^Shape_Stage,
	transaction: ^Replacement_Transaction, output: ^Replacement_Output,
	external_policy: External_Constraint_Policy = .Reject_Connected,
	activation_policy: Parent_Activation_Policy = .Require_Active,
) -> Commit_Result
{
	if mapping == nil || stage == nil || transaction == nil || output == nil
	{
		return {status=.Invalid_Argument};
	}
	if mapping.state != .Ready || stage.state != .Ready || transaction.state != .Empty
	{
		return {status=.In_Use};
	}
	if world == nil || world^ == nil || world^ != mapping.world || (output.world != nil && output.world != world^)
	{
		return {status=.Invalid_World};
	}
	if mapping.instance != plan.instance
	{
		return {status=.Stale_Instance};
	}
	stage_status: Staging_Status = staging_validate_plan(world, stage.cache, stage.target, instances, plan, workspace);
	#partial switch stage_status
	{
		case .Ok:
		case .Stale_Instance:
			return {status=.Stale_Instance};
		case .Changed_Partition:
			return {status=.Changed_Partition};
		case:
			return {status=.Stale_Target};
	}
	count: int = int(plan.piece_count);
	if stage.body_count != plan.piece_count || mapping.entries[int(plan.source)].body != stage.target.parent
	{
		return {status=.Stale_Target};
	}
	if output.event_count < 0 || int(output.event_count) >= len(output.events) ||
		output.fragment_count < 0 || int(output.fragment_count) > len(output.fragments) ||
		count > len(output.fragments) - int(output.fragment_count) ||
		count > int(max(i32)) - int(output.fragment_count) || output.event_count == max(i32) ||
		len(transaction.handles) < count || output.detached_count < 0 ||
		int(output.detached_count) > len(output.detached)
	{
		return {status=.Capacity_Missing};
	}
	for piece in workspace.pieces[:count]
	{
		if piece.anchor != .Free && plan.anchor_policy == .Reject_Anchored
		{
			return {status=.Anchored_Component};
		}
		if piece.component != plan.source
		{
			entry: Component_Body = mapping.entries[int(piece.component)];
			if entry.body != physics.body_handle_invalid() || entry.owned_shape != physics.shape_handle_invalid()
			{
				return {status=.Changed_Partition};
			}
		}
	}
	result: Commit_Result;
	detached_count: int;
	detached_start: int = int(output.detached_count);
	detached_capacity: int = min(len(output.detached) - detached_start, int(max(i32)) - detached_start);
	result.status, result.cause, detached_count = commit_reserve_removal(world, stage.target.parent, count,
		external_policy, output.detached[detached_start:detached_start + detached_capacity], activation_policy);
	if result.status == .Ok && plan.anchor_policy != .Reject_Anchored && activation_policy == .Require_Active
	{
		// removing anchored geometry can remove support beneath a sleeper.
		// complete report/caller/storage admission precedes this local wake
		result.cause = anchor_awaken_overlaps(world, stage.target.parent);
		if result.cause != .Ok
		{
			result.status = .Structural_Failure;
		}
	}
	if result.status != .Ok
	{
		// our borrow invalidated the epoch, even if it only checked constraints.
		// the parent is unchanged. refreshing permits an immediate valid retry
		parent: physics.Body_State;
		stage.target, parent, stage_status = staging_target_capture(world, stage.target.parent);
		return result;
	}
	mapping.state = .In_Use;
	transaction.mapping = mapping;
	transaction.stage = stage;
	transaction.state = .Rolling_Back;
	added: int;
	added, result.cause = physics.body_add_batch(world, stage.bodies[:count], transaction.handles[:count]);
	result.added = i32(added);
	transaction.remaining = i32(added);
	if result.cause != .Ok
	{
		return replacement_compensate(world, transaction, result.cause);
	}
	if activation_policy == .Wake_Before_Remove
	{
		if plan.anchor_policy != .Reject_Anchored
		{
			result.cause = anchor_awaken_overlaps(world, stage.target.parent);
			if result.cause != .Ok
			{
				return replacement_compensate(world, transaction, result.cause);
			}
		}
		result.cause = physics.body_awaken(world, stage.target.parent);
		if result.cause != .Ok
		{
			return replacement_compensate(world, transaction, result.cause);
		}
		for &info in output.detached[detached_start:detached_start + detached_count]
		{
			current, status := physics.constraint_inspect(world, info.handle);
			info.state = .Active;
			if status != .Ok || info != current
			{
				transaction.state = .Faulted;
				return {status=.Cleanup_Blocked, cause=.Invalid_Argument, added=i32(added)};
			}
		}
	}
	retired: Component_Body = mapping.entries[int(plan.source)];
	result.cause = physics.body_remove(world, stage.target.parent);
	if result.cause != .Ok
	{
		// cannot call an already partially retired parent an intact rollback.
		// admission eliminates allocation failures here. corrupt native state or
		// forbidden reentrant mutation requires repair before any further use
		transaction.state = .Faulted;
		return {status=.Cleanup_Blocked, cause=result.cause, added=i32(added)};
	}
	start: int = int(output.fragment_count);
	shape_index: int = 0;
	for piece, index in workspace.pieces[:count]
	{
		shape: physics.Shape_Handle = stage.bodies[index].collidable.shape;
		owned: physics.Shape_Handle = physics.shape_handle_invalid();
		// shape_stage_prepare journals new compounds in piece order, skipping borrowed hulls
		if shape_index < int(stage.shape_count) && stage.shapes[shape_index] == shape
		{
			owned = shape;
			shape_index += 1;
		}
		mapping.entries[int(piece.component)] = {body=transaction.handles[index], owned_shape=owned};
		output.fragments[start + index] = {component=piece.component, body=transaction.handles[index]};
	}
	output.events[int(output.event_count)] = {
		instance=plan.instance, source=plan.source, parent=stage.target.parent,
		fragments={start=i32(start), count=plan.piece_count},
		detached={start=i32(detached_start), count=i32(detached_count)}, retired_shape=retired.owned_shape,
	};
	shape_stage_transfer(stage);
	transaction.remaining = 0;
	transaction.mapping = nil;
	transaction.stage = nil;
	transaction.state = .Empty;
	mapping.state = .Ready;
	output.world = world^;
	output.fragment_count += plan.piece_count;
	output.detached_count += i32(detached_count);
	output.event_count += 1;
	return {status=.Ok, cause=.Ok, added=i32(added)};
}

// consume event snapshots first, then reclaim retired source registrations. already
// released obligations are invalidated on failure. retry never removes them twice.
// do not externally remove these registered shapes or clear the output prefix
replacement_output_release :: proc (world: ^physics.World, output: ^Replacement_Output) -> Commit_Status
{
	if output == nil || world == nil || world^ == nil || world^ != output.world
	{
		return .Invalid_World;
	}
	for index: int = 0; index < int(output.event_count); index += 1
	{
		event: ^Replacement_Event = &output.events[index];
		if event.retired_shape == physics.shape_handle_invalid()
		{
			continue;
		}
		if physics.shape_remove(world, event.retired_shape) != .Ok
		{
			return .Cleanup_Blocked;
		}
		event.retired_shape = physics.shape_handle_invalid();
	}
	output.event_count = 0;
	output.fragment_count = 0;
	output.detached_count = 0;
	return .Ok;
}

// explicit fragment teardown. body removal and registry ownership are different.
// cached hulls stay owned by Shape_Cache. a blocked owned-shape deletion retains
// the shape obligation with body invalid, so a retry cannot remove a reused body.
// awake the body first. teardown keeps Reject_Connected. explicitly remove or
// transfer external joints before deleting a mapped piece
body_map_remove :: proc (world: ^physics.World, mapping: ^Body_Map, component: Component_ID) -> Commit_Status
{
	if mapping == nil || world == nil || world^ == nil || world^ != mapping.world
	{
		return .Invalid_World;
	}
	if mapping.state != .Ready
	{
		return .In_Use;
	}
	if component < 0 || int(component) >= len(mapping.entries)
	{
		return .Invalid_Argument;
	}
	entry: ^Component_Body = &mapping.entries[int(component)];
	if entry.body != physics.body_handle_invalid()
	{
		status: Commit_Status;
		cause: physics.Status;
		status, cause, _ = commit_reserve_removal(world, entry.body, 0);
		if status != .Ok
		{
			return status;
		}
		// a mapped zero-inverse-mass support can also disappear on explicit
		// teardown. do not leave nearby sleepers suspended after its removal.
		// joint rejection and return capacity admission above precede the wake
		parent: physics.Body_State;
		parent, cause = physics.body_get(world, entry.body);
		if cause != .Ok
		{
			return .Stale_Target;
		}
		if parent.local_inertia.inverse_mass == 0 && anchor_awaken_overlaps(world, entry.body) != .Ok
		{
			return .Structural_Failure;
		}
		if physics.body_remove(world, entry.body) != .Ok
		{
			return .Cleanup_Blocked;
		}
		entry.body = physics.body_handle_invalid();
	}
	if entry.owned_shape != physics.shape_handle_invalid()
	{
		if physics.shape_remove(world, entry.owned_shape) != .Ok
		{
			return .Cleanup_Blocked;
		}
		entry.owned_shape = physics.shape_handle_invalid();
	}
	return .Ok;
}
