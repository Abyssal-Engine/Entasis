// in-memory three-chunk application. stable storage. one idle mutation owner
package destruction_prefractured

import cooking "entasis:cooking"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"

STEPS :: 240;
TIMESTEP :: f32(1.0 / 60.0);
FLOOR_USER :: u64(1);
SOURCE_USER :: u64(100);
FRAGMENT_USER_BASE :: u64(1000);

Scene :: enum u8
{
	Free,
	Fixed,
}

Case_State :: enum u8
{
	Empty,
	Building,
	Ready,
}

Contact_Owner :: enum u8
{
	Tracker,
	Users,
}

Route_State :: enum u8
{
	None,
	Bond,
}

Contact_Route :: struct
{
	instance: destruction.Instance_ID,
	target_user: u64,
	state: Route_State,
	world: ^physics.World,
	body: physics.Body_Handle,
	handles: memory.Buffer(physics.Constraint_Handle),
	handle_count: int,
}

// three chunks, two bonds, one transaction at a time. do not copy a live Case:
// views and callbacks refer to its own stable storage. each reserved working
// span is disjoint
Case :: struct
{
	state: Case_State,
	scene: Scene,
	error_operation: string,
	error_code: int,
	observer: Allocation_Observer,
	metrics: [Phase]Phase_Metrics,
	ctx: cooking.Cooking_Context,
	hull: cooking.Cooked_Hull,
	asset: destruction.Asset,
	instances: [1]destruction.Instance,
	id: destruction.Instance_ID,
	mass_data: destruction.Split_Mass_Data,
	mass_backing: [3]physics.Compound_Mass_Child,
	queue: destruction.Damage_Queue,
	ring: [16]destruction.Damage_Command,
	graph: destruction.Connectivity_Workspace,
	visited: [1]u64,
	graph_members: [3]destruction.Chunk_ID,
	changes: [3]destruction.Component_Change,
	workspace: destruction.Split_Plan_Workspace,
	plan_children: [3]physics.Compound_Mass_Child,
	plan_members: [3]destruction.Chunk_ID,
	pieces: [3]destruction.Split_Piece,
	pool: physics.Buffer_Pool,
	world: physics.World,
	original_body: physics.Body_Handle,
	original_hull, original_shape, floor_shape: physics.Shape_Handle,
	floor: physics.Static_Handle,
	cache: destruction.Shape_Cache,
	cache_handles: [1]physics.Shape_Handle,
	stage: destruction.Shape_Stage,
	stage_bodies: [3]physics.Body_State,
	stage_shapes: [3]physics.Shape_Handle,
	stage_slots: [1]i32,
	stage_children: [3]physics.Compound_Child,
	mapping: destruction.Body_Map,
	map_entries: [3]destruction.Component_Body,
	transaction: destruction.Replacement_Transaction,
	added_handles: [3]physics.Body_Handle,
	output: destruction.Replacement_Output,
	events: [1]destruction.Replacement_Event,
	fragments: [3]destruction.Published_Fragment,
	contact_owners: bit_set[Contact_Owner],
	users: physics.Contact_User_Table,
	tracker: physics.Contact_Tracker,
	adapter: destruction.Contact_Damage_Adapter,
	contact_events: [32]physics.Contact_Event,
	contact_commands: [1]destruction.Damage_Command,
	route: Contact_Route,
	tick, replacements, published_fragments, contact_commands_enqueued: int,
}
