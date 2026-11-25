// stable owner of native fracture jobs and their physical replacement lifetimes
package destruction

import "base:intrinsics"
import "core:mem"
import "core:time"
import collections "entasis:collections"
import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"
import threading "entasis:threading"

Session_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Busy,
	Stale,
	Capacity_Missing,
	Pending,
	Cleanup_Blocked,
	Invalid_World,
}

Session_State :: enum u8
{
	Empty,
	Ready,
	Executing,
	Destroying,
}

Session_Object_State :: enum u8
{
	Empty,
	Live,
	Queued,
	Retired,
	Retiring,
	Reserved,
}

Session_Ownership :: enum u8
{
	Borrowed,
	Transferred,
}

Session_Execution :: enum u8
{
	Caller,
	Mailbox,
}

Session_Revision_Storage :: enum u8
{
	Inherited_Prefix,
	Current_Material,
}

Session_Shape_Identity :: struct
{
	sequence: u64,
	ordinal: i32,
}

Session_Face_Kind :: enum u8
{
	Exterior,
	Fracture,
}

Session_Operation :: enum u8
{
	Cut,
	Damage,
	Hierarchy,
	Compound_Cut,
	Member_Fracture,
}

// the World and native dispatcher outlive the session. only the idle caller may
// admit, commit, acknowledge or destroy. execute joins every worker before return
Session_Description :: struct
{
	world: ^physics.World,
	dispatcher: ^threading.Thread_Dispatcher,
	worker_count: int,
	allocator: mem.Allocator,
	jobs_per_worker: int,
	bytes_per_worker: u64,
	revision_storage: Session_Revision_Storage,
}

// Transferred moves the cooked owner into stable session storage and clears the
// supplied wrapper after successful admission. it also transfers body/shape
// deletion. Borrowed leaves geometry and original shape disposal with the caller
// but permits replacing its body. neither form permits external body removal
Session_Registration :: struct
{
	geometry: ^cooking.Cooked_Hull,
	// exactly one of geometry or asset. asset registrations borrow the immutable
	// asset and its hulls. ownership controls the original body/shape obligation
	asset: ^Asset,
	body: physics.Body_Handle,
	ownership: Session_Ownership,
	material: physics.Material,
	application: u64,
}

Session_Geometry :: struct
{
	hull: ^cooking.Cooked_Hull,
	asset: ^Asset,
	members: []Chunk_ID,
	local_center: physics.Vector3,
	faces: []Session_Face_Kind,
	mass: f32,
	depth: u32,
	application: u64,
	slot_identities: []Session_Shape_Identity,
	authored_chunk_ids: []Chunk_ID,
}

// result/provenance and replacement reports remain borrowed until acknowledgement
// child IDs are valid only for Ready publications whose cut_status is Ok.
// for each physical replacement, children[i] identifies output.fragments[i].body
// within the published fragment prefix
Session_Change :: struct
{
	sequence: u64,
	operation: Session_Operation,
	parent: Fracture_Token,
	children: []Fracture_Token,
	fracture_chip: Fracture_Token,
	publication: Fracture_Publication,
	cut_status: Runtime_Cut_Status,
	clip_status: cooking.Convex_Clip_Status,
	cook_status: physics.Status,
	cook_rejection: cooking.Cooked_Cut_Rejection_Reason,
	bond_status: Cut_Bonds_Status,
	asset_update_status: Asset_Update_Status,
	lineage: Runtime_Cut_Lineage,
	asset_revision: ^Asset_Revision,
	output: ^Replacement_Output,
	fracture_chips: []Fracture_Token,
	// a proposed member fracture failed its minimum fragment diameter rule
	material_limited: collections.Presence_Status,
}

// interpret a published change. the outcome does not release its borrowed views
session_change_outcome :: proc "contextless" (change: Session_Change) -> cooking.Cut_Outcome
{
	if change.cut_status == .Cleanup_Blocked || change.publication.status == .Cleanup_Failed ||
		change.cut_status == .Capacity_Missing || change.publication.status == .Capacity_Missing ||
		change.cook_status == .Capacity_Missing
	{
		return .Failed;
	}
	#partial switch change.publication.state
	{
	case .Ready:
		if change.operation == .Damage || change.cut_status == .Ok
		{
			return .Complete;
		}
		if change.cut_status == .No_Cut
		{
			return .No_Cut;
		}
	case .No_Cut:
		return .No_Cut;
	case .Failed:
		#partial switch change.publication.status
		{
		case .Cooking_Failed:
			return cooking.cooked_cut_outcome(.Rejected, change.cook_status, change.cook_rejection);
		case .Geometry_Rejected:
			if change.bond_status == .Sliver || change.bond_status == .Ambiguous_Cut ||
				change.bond_status == .Narrowing_Failure || change.asset_update_status == .Physical_Rejected
			{
				return .Numerical_Refusal;
			}
			if change.bond_status == .Ok && change.asset_update_status == .Ok &&
				(change.clip_status == .Ambiguous_Cut || change.clip_status == .Numerical_Failure)
			{
				return .Numerical_Refusal;
			}
		}
	}
	return .Failed;
}

Session_Worker :: struct
{
	fracture: Fracture_Worker,
	head, tail: int,
	work: u64,
	elapsed_ns, last_phase_ns: i64,
	last_finish: time.Tick,
	last_phase_operations: int,
	compound_head, compound_tail: ^Session_Cut_Job,
}

// never move these records. embedded results and map backing are borrowed by
// descendants. retired records retain identity, but release unborrowed geometry
Session_Object :: struct
{
	state: Session_Object_State,
	job_allocation: memory.Memory_Status,
	token: Fracture_Token,
	geometry: Session_Geometry,
	owned_geometry: cooking.Cooked_Hull,
	owned_half: Session_Hull_Holder,
	ownership: Session_Ownership,
	body: physics.Body_Handle,
	original_shape: physics.Shape_Handle,
	material: physics.Material,
	parent: int,
	component: Component_ID,
	children: [2]int,
	slot: int,
	child_slots: memory.Buffer(int),
	child_tokens: [2]Fracture_Token,
	operation: Session_Operation,
	cluster: ^Session_Cluster,
	owned_cluster: memory.Buffer(Session_Cluster),
	revision: memory.Buffer(Session_Revision),
	expansion: memory.Buffer(Session_Cluster),
	faces: memory.Buffer(Session_Face_Kind),
	job: Fracture_Job,
	publication: Fracture_Publication,
	lineage: Runtime_Cut_Lineage,
	mapping: Body_Map,
	entries: [2]Component_Body,
	output: Replacement_Output,
	events: [1]Replacement_Event,
	fragments: [2]Published_Fragment,
	detached: memory.Buffer(physics.Constraint_Info),
	next: int,
	worker: int,
}

Session :: struct
{
	state: Session_State,
	description: Session_Description,
	pool: memory.Buffer_Pool,
	metadata: cooking.Cooking_Context,
	workers: memory.Buffer(Session_Worker),
	blocks: [8 * size_of(int)]memory.Buffer(Session_Object),
	block_count, object_capacity, object_count: int,
	used_slots, free_slot, unpublished_ids: int,
	last_object_id: u64,
	object_ids: collections.Quick_Dictionary(u64, int),
	material_clusters: memory.Buffer(Session_Cluster),
	clear_state: Session_Material_Clear_State,
	unregister_slot: int, // selected while clear_state is Unregister
	queue: memory.Buffer(int),
	queued, committed: int,
	changes: memory.Buffer(Session_Change),
	change_count: int,
	body_ids: physics.Body_Property_Table(Fracture_Token),
	cut: Runtime_Cut,
	sequence: u64,
	dispatch_status: threading.Threading_Status,
	last_commit_result: Commit_Result,
	execution_ns, commit_ns: i64,
	// sums over the joined phases of the latest execute, zero for W1
	owner_join_wait_ns: i64,
	tail_worker_imbalance_ns: f64,
}

SESSION_INITIAL_OBJECT_COUNT :: max(1, (16 << 10) / size_of(Session_Object));

session_object_at :: proc "contextless" (session: ^Session, index: int) -> ^Session_Object
{
	// exact geometric block lengths are admitted by session_reserve. block b
	// starts at initial_count * (2^b - 1), so no preceding block walk is needed
	group: uint = uint(index / SESSION_INITIAL_OBJECT_COUNT) + 1;
	block: int = 8 * size_of(uint) - 1 - int(intrinsics.count_leading_zeros(group));
	start: int = SESSION_INITIAL_OBJECT_COUNT * ((1 << uint(block)) - 1);
	return &session.blocks[block].memory[index - start];
}

session_resolve :: proc "contextless" (session: ^Session, token: Fracture_Token) -> (^Session_Object, Session_Status)
{
	if session == nil || session.state != .Ready
	{
		return nil, .Busy;
	}
	slot: int = session_identity_slot(session, token);
	if slot < 0
	{
		return nil, .Stale;
	}
	object: ^Session_Object = session_object_at(session, slot);
	if object.state != .Live && object.state != .Queued
	{
		return nil, .Stale;
	}
	return object, .Ok;
}

session_geometry :: proc "contextless" (session: ^Session, token: Fracture_Token) -> (Session_Geometry, Session_Status)
{
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve(session, token);
	if status != .Ok
	{
		return {}, status;
	}
	if object.cluster != nil
	{
		return session_cluster_geometry(object), .Ok;
	}
	return object.geometry, .Ok;
}

session_body :: proc "contextless" (session: ^Session, token: Fracture_Token) -> (physics.Body_Handle, Session_Status)
{
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve(session, token);
	if status != .Ok
	{
		return physics.body_handle_invalid(), status;
	}
	return object.body, .Ok;
}

@(private)
session_resolve_body :: proc "contextless" (session: ^Session, body: physics.Body_Handle) -> (^Session_Object, Session_Status)
{
	if session == nil || session.state != .Ready
	{
		return nil, .Busy;
	}
	value: ^Fracture_Token;
	status: physics.Status;
	value, status = physics.body_property_get(&session.body_ids, body);
	if status != .Ok
	{
		return nil, .Stale;
	}
	object: ^Session_Object;
	resolved: Session_Status;
	object, resolved = session_resolve(session, value^);
	if resolved != .Ok || object.body != body
	{
		return nil, .Stale;
	}
	return object, .Ok;
}

// numeric body handles are routed once at event ingestion. retained token values
// must still pass generation validation when an intent is admitted
session_body_identity :: proc "contextless" (session: ^Session, body: physics.Body_Handle) -> (Fracture_Token, Session_Status)
{
	object: ^Session_Object;
	status: Session_Status;
	object, status = session_resolve_body(session, body);
	if status != .Ok
	{
		return {}, status;
	}
	return object.token, .Ok;
}

// committed requests remain outstanding until the complete batch is acknowledged
session_has_outstanding_requests :: proc "contextless" (session: ^Session) -> bool
{
	return session != nil && session.queued != 0;
}

session_changes :: proc "contextless" (session: ^Session) -> []Session_Change
{
	if session == nil || session.state != .Ready
	{
		return nil;
	}
	return session.changes.memory[:session.change_count];
}
