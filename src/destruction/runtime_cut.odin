// two-piece runtime activation. all structural mutation stays in staged commit
package destruction

import collections "entasis:collections"

import "core:sync"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Runtime_Cut_Status :: enum u8
{
	Ok,
	No_Cut,
	Invalid_Argument,
	Invalid_World,
	Job_Not_Ready,
	Stale,
	Cancelled,
	Source_Mismatch,
	Physical_Rejected,
	Capacity_Missing,
	In_Use,
	Staging_Failed,
	Commit_Failed,
	Cleanup_Blocked,
}

Runtime_Cut_State :: enum u8
{
	Empty,
	Preparing,
	Ready,
	Active,
	Discarding,
}

// one plane yields exactly two pieces. stable caller storage. do not copy a live
// value. preparation borrows publication.job exclusively until finish/discard
// clears it. workers and cancellation writers must be joined before owner-phase
// preparation/commit/cleanup. no reader, World step or reentry may interleave
//
// the temporary metadata context is separate from the fracture worker's context and byte
// budget. imported hulls become private Body_Map owners on commit. after finish,
// the job, worker and metadata context may be released even while children live.
// Replacement_Output remains an independent caller owner. consume/release its
// event prefixes normally. original parent registrations remain application-owned.
// the inline instance generation is preserved across reuse. never zero it while
// historical events survive. component IDs here are local to this adapter only.
// mapped recuts retire the source's private hull through Replacement_Output.
// source-map siblings remain live. application token/provenance storage must
// distinguish descendant identities from reusable native Body_Handle values.
// an exclusive borrowed lease, not a second deletion owner. the mapping and its
// backing must stay at stable addresses until commit/discard. In_Use prevents
// ordinary removal/rebinding of that source map during the staged interval.
// only the selected entry is read or consumed. unrelated entries are untouched
Runtime_Cut_Source :: struct
{
	mapping: ^Body_Map,
	world: physics.World,
	instance: Instance_ID,
	entries: []Component_Body,
	component: Component_ID,
	entry: Component_Body,
}

// pointer-free receipt, published only after successful replacement. copy it
// before reusing the cut workspace. the request token and sequence identify the
// operation. child 0/1 correspond to front/back in that operation, not reusable
// native body IDs. Instance/component fields are local Body_Map keys, not global
// object identities. for an application-owned parent, parent_component is -1.
// this records lineage. it does not allocate child tokens or change asset/bond
// revisions. the caller assigns authoritative tokens before scheduling recuts
Runtime_Cut_Lineage :: struct
{
	parent_token: Fracture_Token,
	sequence, plane_id: u64,
	parent_instance, child_instance: Instance_ID,
	parent_component: Component_ID,
	source_depth: u32,
}

Runtime_Cut :: struct
{
	state: Runtime_Cut_State,
	source: Runtime_Cut_Source,
	lineage: Runtime_Cut_Lineage,
	publication: Fracture_Publication,
	plane_id: u64,
	asset: Asset,
	instances: [1]Instance,
	id: Instance_ID,
	plan: Split_Plan,
	cache: Shape_Cache,
	stage: Shape_Stage,
	mapping: Body_Map,
	transaction: Replacement_Transaction,
	split_status: Split_Status,
	staging_status: Staging_Status,
	commit_result: Commit_Result,
	mass_children, plan_children: [2]physics.Compound_Mass_Child,
	members: [2]Chunk_ID,
	pieces: [2]Split_Piece,
	cache_handles, stage_shapes: [2]physics.Shape_Handle,
	stage_bodies: [2]physics.Body_State,
	stage_slots: [2]i32,
	stage_children: [1]physics.Compound_Child,
	map_entries: [2]Component_Body,
	transaction_handles: [2]physics.Body_Handle,
}

// new boundary: a queued publication and caller identity may have changed since
// collection. the caller owns address/lifetime and supplies its actual current
// token, not the captured value again. no-cut tombstones are successful no-ops
runtime_cut_publication_status :: proc "contextless" (
	publication: Fracture_Publication, current: Fracture_Token,
) -> Runtime_Cut_Status
{
	if fracture_token_matches(publication.token, current) == .Missing
	{
		return .Stale;
	}
	#partial switch publication.state
	{
		case .No_Cut:
			return .No_Cut;
		case .Cancelled:
			return .Cancelled;
		case .Stale:
			return .Stale;
		case .Ready:
		case:
			return .Job_Not_Ready;
	}
	job: ^Fracture_Job = publication.job;
	if job == nil || job.state != .Published || job.worker == nil ||
		publication.sequence != job.request.sequence ||
		fracture_token_matches(job.request.token, publication.token) == .Missing
	{
		return .Job_Not_Ready;
	}
	if sync.atomic_load_explicit(&job.cancel_requested, .Relaxed) != 0
	{
		return .Cancelled;
	}
	return .Ok;
}

// ordered source identity, not an approximate shape-equivalence test. ignore
// SIMD padding and allocator IDs: only physical points, planes and topology
// belong to this association. the typed borrow cannot survive shape imports
runtime_cut_source_matches :: proc "contextless" (
	world: ^physics.World, shape: physics.Shape_Handle, snapshot: ^simulation.Convex_Hull,
) -> collections.Presence_Status
{
	live: ^simulation.Convex_Hull;
	status: physics.Status;
	live, status = physics.shape_borrow_typed(world, shape, simulation.Convex_Hull);
	if status != .Ok || live.point_count != snapshot.point_count ||
		live.face_start_indices.length != snapshot.face_start_indices.length ||
		live.face_vertex_indices.length != snapshot.face_vertex_indices.length
	{
		return .Missing;
	}
	for index: int = 0; index < int(live.point_count); index += 1
	{
		if simulation.convex_hull_get_point(live, index) != simulation.convex_hull_get_point(snapshot, index)
		{
			return .Missing;
		}
	}
	for index: int = 0; index < int(live.face_start_indices.length); index += 1
	{
		if live.face_start_indices.memory[index] != snapshot.face_start_indices.memory[index]
		{
			return .Missing;
		}
		a, b: physics.Vector3;
		x, y: f32;
		a, x = simulation.convex_hull_get_face_plane(live, index);
		b, y = simulation.convex_hull_get_face_plane(snapshot, index);
		if a != b || x != y
		{
			return .Missing;
		}
	}
	for index: int = 0; index < int(live.face_vertex_indices.length); index += 1
	{
		if live.face_vertex_indices.memory[index] != snapshot.face_vertex_indices.memory[index]
		{
			return .Missing;
		}
	}
	return .Present;
}

// checks only the leased entry and backing identity, not every live component.
// direct external mutation invalidates the lease. do not overwrite a changed
// owner during cleanup. current token and native epoch have separate owners
runtime_cut_source_status :: proc "contextless" (source: Runtime_Cut_Source) -> Runtime_Cut_Status
{
	mapping: ^Body_Map = source.mapping;
	if mapping == nil
	{
		return .Ok;
	}
	if mapping.state != .In_Use || mapping.world != source.world ||
		mapping.instance.generation != source.instance.generation || mapping.instance.slot != source.instance.slot ||
		raw_data(mapping.entries) != raw_data(source.entries) || len(mapping.entries) != len(source.entries)
	{
		return .Stale;
	}
	entry: Component_Body = mapping.entries[int(source.component)];
	if entry.body.value != source.entry.body.value || entry.owned_shape.packed != source.entry.owned_shape.packed
	{
		return .Stale;
	}
	return .Ok;
}

runtime_cut_workspace :: proc "contextless" (cut: ^Runtime_Cut) -> Split_Plan_Workspace
{
	return {children=cut.plan_children[:], members=cut.members[:], pieces=cut.pieces[:]};
}

// common metadata retirement, after all readers/imports have finished. it never
// releases the borrowed job. the original caller remains that exact owner
runtime_cut_release_metadata :: proc (cut: ^Runtime_Cut) -> Runtime_Cut_Status
{
	if cut.instances[0].state == .Live && instance_release(cut.instances[:], cut.id) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cut.asset.state == .Ready && asset_destroy(&cut.asset) != .Ok
	{
		return .Cleanup_Blocked;
	}
	cut.publication.job = nil;
	return .Ok;
}

// cancel only this adapter's temporary resources. the original body, previously
// published events and the borrowed job are untouched. on success the caller
// may retry with the same cooked job or explicitly release it. never use this
// on active: those bodies are already committed, not a rollback candidate
runtime_cut_discard :: proc (world: ^physics.World, cut: ^Runtime_Cut) -> Runtime_Cut_Status
{
	if cut == nil || cut.state == .Empty || cut.state == .Active
	{
		return .Invalid_Argument;
	}
	if runtime_cut_source_status(cut.source) != .Ok
	{
		return .Cleanup_Blocked;
	}
	cut.state = .Discarding;
	if cut.transaction.state != .Empty
	{
		if cut.transaction.state != .Rolling_Back || replacement_cleanup(world, &cut.transaction) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	if cut.stage.state != .Empty && shape_stage_discard(world, &cut.stage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if cut.cache.state != .Empty && shape_cache_destroy(world, &cut.cache) != .Ok
	{
		return .Cleanup_Blocked;
	}
	status: Runtime_Cut_Status = runtime_cut_release_metadata(cut);
	if status == .Ok
	{
		if cut.source.mapping != nil
		{
			cut.source.mapping.state = .Ready;
			cut.source = {};
		}
		cut.mapping = {};
		cut.state = .Empty;
	}
	return status;
}

// admission and staging only. no parent/body mutation. the two unbonded chunks
// reuse the normal asset, initial partition, physical plan and shape staging.
// source is a freely rotating dynamic convex hull. awaken before calling if
// necessary. without source_mapping the parent/shape are borrowed from the
// application. a mapped recut instead leases an exact private-hull map entry.
// success consumes it into the retirement event, failure/discard preserves it.
// the source map is disjoint from cut and remains exclusively borrowed while
// Preparing/Ready/Discarding. use a separate cut or take_bodies before reuse.
// source associations/tokens are application-owned, not inferred from handles.
// no support/compound decomposition policy is invented.
// material describes new chunk metadata. external contact callback/user-property
// routing remains application-owned just as in authored replacement.
// failure retains a discardable owner. call discard before reuse or job release
runtime_cut_prepare :: proc (
	world: ^physics.World, owner: ^cooking.Cooking_Context,
	publication: Fracture_Publication, current: Fracture_Token,
	parent: physics.Body_Handle, material: physics.Material, cut: ^Runtime_Cut,
	source_mapping: ^Body_Map = nil, source_component: Component_ID = 0,
) -> Runtime_Cut_Status
{
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return .Invalid_Argument;
	}
	if cut == nil || owner == nil
	{
		return .Invalid_Argument;
	}
	if cut.state != .Empty
	{
		return .In_Use;
	}
	status: Runtime_Cut_Status = runtime_cut_publication_status(publication, current);
	if status != .Ok
	{
		return status;
	}
	if owner == &publication.job.worker.ctx || owner.state != .Ready || owner.pool.allocation_scope != .All_Owned
	{
		return .Invalid_Argument;
	}
	target: Staging_Target;
	body: physics.Body_State;
	target, body, cut.staging_status = staging_target_capture(world, parent);
	if cut.staging_status != .Ok
	{
		return .Stale if cut.staging_status == .Stale_Target else .Invalid_World;
	}
	if runtime_cut_source_matches(world, body.collidable.shape, &publication.job.snapshot) != .Present
	{
		return .Source_Mismatch;
	}
	// a mapped source must own this exact private hull. borrowed authored
	// cache hulls/compound children require the asset revision's separate lifetime policy.
	// admission precedes both map locking and metadata allocation
	source: Runtime_Cut_Source;
	if source_mapping != nil
	{
		if source_mapping == &cut.mapping || source_mapping.state != .Ready
		{
			return .In_Use;
		}
		if source_mapping.world != world^ || source_component < 0 ||
			int(source_component) >= len(source_mapping.entries)
		{
			return .Stale;
		}
		entry: Component_Body = source_mapping.entries[int(source_component)];
		if entry.body != parent || entry.owned_shape != body.collidable.shape
		{
			return .Source_Mismatch;
		}
		source = {mapping=source_mapping, world=source_mapping.world, instance=source_mapping.instance,
			entries=source_mapping.entries, component=source_component, entry=entry};
		source_mapping.state = .In_Use;
	}
	cut.source = source;
	cut.lineage = {};
	cut.state = .Preparing;
	cut.publication = publication;
	cut.plane_id = publication.job.request.plane_id;
	cut.commit_result = {};
	halves: [2]^cooking.Cooked_Cut_Half = {&publication.job.result.front, &publication.job.result.back};
	chunks: [2]Chunk;
	slots: [2]^cooking.Cooked_Hull;
	for half, index in halves
	{
		slots[index] = &half.cooked;
		chunks[index] = {local_pose=physics.pose(half.cooked.center), mass=half.mass,
			material=material, shape_slot=i32(index), parent=CHUNK_ID_NONE, support=.Support};
	}
	asset_status: Asset_Status;
	cut.asset, asset_status = asset_create(owner, {chunks=chunks[:], shape_slots=slots[:]});
	if asset_status != .Ok
	{
		return .Capacity_Missing if asset_status == .Capacity_Missing else .Invalid_Argument;
	}
	instance_status: Instance_Status;
	cut.id, instance_status = instance_reserve(cut.instances[:], 0, owner, &cut.asset);
	if instance_status != .Ok
	{
		return .Capacity_Missing;
	}
	mass: Split_Mass_Data;
	mass, cut.split_status = split_mass_prepare(&cut.asset, cut.mass_children[:]);
	if cut.split_status != .Ok
	{
		return .Physical_Rejected;
	}
	changes: [2]Component_Change;
	for index: int = 0; index < 2; index += 1
	{
		changes[index] = {source=0, component=Component_ID(index), range=cut.instances[0].components[index], anchor=.Free};
	}
	workspace: Split_Plan_Workspace = runtime_cut_workspace(cut);
	cut.plan, cut.split_status = split_plan_prepare(cut.instances[:], cut.id, mass, body, changes[:], workspace);
	if cut.split_status != .Ok
	{
		return .Physical_Rejected;
	}
	cut.cache, cut.staging_status = shape_cache_bind(world, &cut.asset, cut.cache_handles[:]);
	if cut.staging_status != .Ok
	{
		return .Invalid_World;
	}
	map_status: Commit_Status;
	cut.mapping, map_status = body_map_bind(world, cut.instances[:], cut.id, cut.map_entries[:]);
	if map_status != .Ok || body_map_attach(world, &cut.mapping, cut.instances[:], 0, parent) != .Ok
	{
		return .Stale;
	}
	cut.stage = {bodies=cut.stage_bodies[:], shapes=cut.stage_shapes[:], new_slots=cut.stage_slots[:], children=cut.stage_children[:]};
	cut.transaction = {handles=cut.transaction_handles[:]};
	cut.staging_status = shape_stage_prepare(world, &cut.cache, target, cut.instances[:], cut.plan, workspace, &cut.stage);
	if cut.staging_status != .Ok
	{
		return .Staging_Failed;
	}
	// these centered identity singletons must be native hulls. if physical
	// narrowing cannot retain that frame, reject before any body mutation rather
	// than creating a hidden compound with a different deletion obligation
	if cut.stage.shape_count != 0 || cut.stage.bodies[0].collidable.shape != cut.cache.handles[0] ||
		cut.stage.bodies[1].collidable.shape != cut.cache.handles[1]
	{
		return .Physical_Rejected;
	}
	cut.state = .Ready;
	return .Ok;
}

// complete metadata retirement after an already successful shared commit. a
// blocked result does not undo published bodies/events. retry finish, not commit.
// after Ok the caller can release the original job and its worker/context
runtime_cut_finish :: proc (cut: ^Runtime_Cut) -> Runtime_Cut_Status
{
	if cut == nil || cut.state != .Active
	{
		return .Invalid_Argument;
	}
	return runtime_cut_release_metadata(cut);
}

// one explicit idle boundary. current token/cancellation is checked after worker
// collection and after any staged interval. the common commit checks its epoch,
// parent state and partition. cancellation writers must already be joined, so a
// cancellation cannot race the irreversible publication point. no extra impulse.
// keep the exact stage/journal on failure and either retry or discard explicitly
runtime_cut_commit :: proc (
	world: ^physics.World, cut: ^Runtime_Cut, current: Fracture_Token,
	output: ^Replacement_Output, external_policy: External_Constraint_Policy = .Reject_Connected,
) -> Runtime_Cut_Status
{
	if cut == nil || cut.state != .Ready
	{
		return .In_Use;
	}
	status: Runtime_Cut_Status = runtime_cut_publication_status(cut.publication, current);
	if status != .Ok
	{
		return status;
	}
	status = runtime_cut_source_status(cut.source);
	if status != .Ok
	{
		return status;
	}
	if cut.source.mapping != nil
	{
		// feed retirement into the existing atomic publication path. until
		// successful parent removal the source lease is still the sole owner.
		// common failed-add cleanup never deletes this retired-source field
		cut.mapping.entries[0].owned_shape = cut.source.entry.owned_shape;
	}
	cut.commit_result = replacement_commit(world, &cut.mapping, cut.instances[:], cut.plan,
		runtime_cut_workspace(cut), &cut.stage, &cut.transaction, output, external_policy);
	if cut.commit_result.status != .Ok
	{
		if cut.source.mapping != nil && cut.transaction.state != .Faulted
		{
			cut.mapping.entries[0].owned_shape = physics.shape_handle_invalid();
		}
		return .Cleanup_Blocked if cut.commit_result.status == .Cleanup_Blocked else .Commit_Failed;
	}
	cut.lineage = {parent_token=cut.publication.token, sequence=cut.publication.sequence,
		plane_id=cut.plane_id, child_instance=cut.id, parent_component=Component_ID(-1),
		source_depth=cut.publication.job.request.source_depth};
	if cut.source.mapping != nil
	{
		cut.lineage.parent_instance = cut.source.instance;
		cut.lineage.parent_component = cut.source.component;
		// no calls, allocations or failure points after native retirement.
		// only this source entry is consumed. its private hull now belongs to
		// the published event. siblings keep their original bodies/shapes
		cut.source.mapping.entries[int(cut.source.component)] = {body=physics.body_handle_invalid()};
		cut.source.mapping.state = .Ready;
		cut.source = {};
	}
	// same deletion owner, now owning each private imported hull. no registry
	// operation, allocation, or fallible mutation occurs in this transfer. there
	// are no shared imports or generated compounds in this admitted two-piece cut
	for index: int = 0; index < 2; index += 1
	{
		cut.mapping.entries[index].owned_shape = cut.cache.handles[index];
		cut.cache.handles[index] = physics.shape_handle_invalid();
	}
	cut.cache = {};
	cut.state = .Active;
	return runtime_cut_finish(cut);
}

// explicit terminal teardown through the existing map deletion owner. awaken
// sleeping children before calling. external joints must be removed/transferred
// by the caller. blocked shape deletion retains its exact map entry for retry.
// Replacement_Output is independent and is never silently cleared here
runtime_cut_destroy :: proc (world: ^physics.World, cut: ^Runtime_Cut) -> Runtime_Cut_Status
{
	if cut == nil || cut.state != .Active
	{
		return .Invalid_Argument;
	}
	for index: int = 0; index < 2; index += 1
	{
		if body_map_remove(world, &cut.mapping, Component_ID(index)) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	status: Runtime_Cut_Status = runtime_cut_finish(cut);
	if status == .Ok
	{
		cut.mapping = {};
		cut.state = .Empty;
	}
	return status;
}

// move the two live deletion obligations into ordinary caller-backed Body_Map
// storage, so a per-in-flight cut workspace need not live as long as its debris.
// backing is unused and disjoint from cut and every live map. failed capacity
// admission leaves ownership unchanged. consume/release events independently.
// the returned map supports teardown and the explicit source_mapping recut
// boundary. it still cannot enter an authored commit with its retired instance
runtime_cut_take_bodies :: proc "contextless" (
	cut: ^Runtime_Cut, backing: []Component_Body,
) -> (Body_Map, Runtime_Cut_Status)
{
	if cut == nil || cut.state != .Active || cut.publication.job != nil || cut.mapping.state != .Ready
	{
		return {}, .In_Use;
	}
	if len(backing) < 2
	{
		return {}, .Capacity_Missing;
	}
	mapping: Body_Map = cut.mapping;
	// exactly two entries by active-state admission, not a dynamic slice copy
	backing[0] = mapping.entries[0];
	backing[1] = mapping.entries[1];
	mapping.entries = backing[:2];
	cut.mapping = {};
	cut.state = .Empty;
	return mapping, .Ok;
}
