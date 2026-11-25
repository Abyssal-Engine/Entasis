// floating convex spheres and explicit runtime plane cuts, with one idle owner
package destruction_slice

import memory "entasis:memory"

import "core:math"
import "core:time"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import threading "entasis:threading"
import mesh_cut "mesh_cut"

ROOT_COUNT :: 9;
TIMESTEP :: f32(1.0 / 60.0);
ROOT_MASS :: f32(4);

Case_State :: enum u8
{
	Empty,
	Building,
	Ready,
}

Node_State :: enum u8
{
	Live,
	Retired,
}

Node_Geometry :: enum u8
{
	Hull,
	Mesh,
	Convex_Compound,
}

Fragment_Collider :: enum u8
{
	Mesh,
	Convex_Compound,
}

Node_Release :: enum u8
{
	Live,
	Body_Removed,
	Shape_Removed,
}

Face_Kind :: destruction.Session_Face_Kind;

Slice_Extent :: enum u8
{
	Parallel,
	Perspective,
}

// both directions are unit vectors and perpendicular. legacy and demo requests
// use world coordinates, frozen pointer paths use the original root frame.
// offset is dot(normal, position), parallel bounds are tangent projections.
// perspective boundaries are inward unit normals in the cut plane, through origin
Slice_Request :: struct
{
	normal: physics.Vector3,
	offset: f64,
	tangent: physics.Vector3,
	minimum, maximum: f32,
	extent: Slice_Extent,
	origin: physics.Vector3,
	boundaries: [2]physics.Vector3,
}

// hull sources borrow roots or session jobs. mesh nodes own their body, shape
// and original-frame proxy. historical identities survive native body ID reuse
Fracture_Node :: struct
{
	state: Node_State,
	geometry: Node_Geometry,
	release: Node_Release,
	body: physics.Body_Handle,
	shape: physics.Shape_Handle,
	source: ^cooking.Cooked_Hull,
	face_kinds: []Face_Kind,
	root, parent: int,
	pending_next: int,
	depth: u32,
	mass: f32,
	root_offset: physics.Vector3,
	visual: mesh_cut.Mesh,
	proxy: mesh_cut.Mesh,
	cells: memory.Buffer(Convex_Cell),
	cell_count: int,
	native_leaves: memory.Buffer(physics.Shape_Handle),
	leaf_count: int,
	token: destruction.Fracture_Token,
}

// stable records own presentation lineage and mesh replacements. the session
// retains the existing native hull job and face ancestry ownership
Cut_Record :: struct
{
	nodes: [2]Fracture_Node,
}

// keep this owner at one address from create through destroy. the single pending
// gesture captures existing live nodes, never children created by that gesture
Case :: struct
{
	state: Case_State,
	fragment_collider: Fragment_Collider,
	operation: string,
	world: physics.World,
	description: physics.World_Description,
	pool: physics.Buffer_Pool,
	source_context: cooking.Cooking_Context,
	roots: [ROOT_COUNT]cooking.Cooked_Hull,
	parents: [ROOT_COUNT]physics.Body_Handle,
	original_shapes: [ROOT_COUNT]physics.Shape_Handle,
	floor: physics.Body_Handle,
	floor_shape: physics.Shape_Handle,
	session: destruction.Session,
	dispatcher: threading.Thread_Dispatcher,
	storage_pool: memory.Buffer_Pool,
	record_blocks: [8*size_of(int)]memory.Buffer(Cut_Record),
	block_count, record_capacity, record_count: int,
	root_nodes: [ROOT_COUNT]Fracture_Node,
	node_count, cut_count: int,
	pending_node: int,
	pending_head, pending_count: int,
	pending_visual: [2]mesh_cut.Mesh,
	path: Path_Cut,
	convex: Convex_Partition_Workspace,
	convex_publication: Convex_Publication,
	request: Slice_Request,
	initial_bodies: [ROOT_COUNT+1]physics.Body_Handle,
	body_count: int,
	mesh_body_count: int,
	convex_body_count: int,
	collision_bodies: memory.Buffer(Slice_Collision_Body),
	topology_revision: u32,
	latest_cut_parent: int,
	latest_cut_children: [2]int,
	last_cut_status: destruction.Fracture_Job_Status,
	last_clip_status: cooking.Convex_Clip_Status,
	scripted_ordinal: int,
	tick: int,
	physics_ns, cut_ns: i64,
}

// borrowed startup handles are valid before the first cut. later observations
// publish only each replacement's actual children through their stable nodes
case_initial_bodies :: proc "contextless" (c: ^Case) -> []physics.Body_Handle
{
	return c.initial_bodies[:];
}

case_body_node :: proc "contextless" (c: ^Case, body: physics.Body_Handle) -> int
{
	// convex and mesh nodes share the case's ordered presentation records
	for index: int = 0; index < c.node_count; index += 1
	{
		node: ^Fracture_Node = case_node(c, index);
		if node.state == .Live && node.body == body
		{
			return index;
		}
	}
	return -1;
}

case_step :: proc (c: ^Case, step_budget: u64 = max(u64), admission: ^Case_Admission = nil) -> physics.Status
{
	case_admission_clear(admission);
	if c.state != .Ready || c.tick == max(int)
	{
		return .Invalid_Argument;
	}
	if c.path.state == .Retirement_Blocked
	{
		return .Shape_In_Use;
	}
	budget: Case_Budget = UNBOUNDED_CASE_BUDGET;
	budget.admission = admission;
	if step_budget != max(u64)
	{
		budget.step_limit = case_byte_limit(case_path_admitted_bytes(c)+case_staged_bytes(c), step_budget);
	}
	c.physics_ns, c.cut_ns = -1, 0;
	c.operation = "physics step";
	started: time.Tick;
	status: physics.Status = .Ok;
	if !destruction.session_has_outstanding_requests(&c.session)
	{
		if c.mesh_body_count > 0 || c.convex_body_count > 0
		{
			c.operation = "mesh collision capacity";
			status = case_collision_prepare(c, budget);
		}
		if status == .Ok
		{
			c.operation = "physics step";
			started = time.tick_now();
			status = physics.world_step(&c.world, TIMESTEP);
			c.physics_ns = i64(time.tick_since(started));
		}
	}
	if status != .Ok
	{
		return status;
	}
	c.tick += 1;
	if c.pending_head < c.pending_count
	{
		node: ^Fracture_Node = case_node(c, c.pending_node);
		started = time.tick_now();
		status = case_cut_next(c, budget);
		c.cut_ns = i64(time.tick_since(started));
		if status != .Ok
		{
			return status;
		}
		c.pending_node = node.pending_next;
		node.pending_next = -1;
		c.pending_head += 1;
		if c.pending_head == c.pending_count
		{
			c.path.scratch_byte_limit = 0;
		}
	}
	return .Ok;
}

// callable while ready, with mass and ownership checked against actual live nodes
case_check :: proc (c: ^Case) -> physics.Status
{
	if c.state != .Ready || c.cut_count < 0 ||
		c.node_count != ROOT_COUNT + 2 * c.cut_count ||
		c.body_count != ROOT_COUNT + c.cut_count + 1 || c.session.metadata.live_assets != 0
	{
		return .Invalid_Description;
	}
	mass: f64;
	live: int;
	for index: int = 0; index < c.node_count; index += 1
	{
		node: ^Fracture_Node = case_node(c, index);
		if node.state != .Live
		{
			continue;
		}
		if node.geometry == .Hull && cooking.cooked_hull_validate(node.source) != .Ok
		{
			return .Invalid_Description;
		}
		if node.geometry == .Mesh && (node.proxy.ownership != .Owned ||
			node.visual.ownership != .Owned || node.shape == physics.shape_handle_invalid())
		{
			return .Invalid_Description;
		}
		if node.geometry == .Convex_Compound
		{
			if node.cell_count <= 0 || node.cell_count != node.leaf_count || node.shape == physics.shape_handle_invalid() || node.visual.ownership != .Owned
			{
				return .Invalid_Description;
			}
			for &cell in node.cells.memory[:node.cell_count]
			{
				if cooking.cooked_hull_validate(&cell.cooked) != .Ok || !(cell.mass > 0 && cell.volume > 0) || physics.compound_mass_tensor_validate(cell.tensor) != .Ok
				{
					return .Invalid_Description;
				}
			}
		}
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&c.world, node.body);
		if status != .Ok || !(body.local_inertia.inverse_mass > 0)
		{
			return .Invalid_Description;
		}
		for value in ([10]f32{body.pose.position.x, body.pose.position.y, body.pose.position.z,
			body.pose.orientation.x, body.pose.orientation.y, body.pose.orientation.z, body.pose.orientation.w,
			body.velocity.linear.x, body.velocity.linear.y, body.velocity.linear.z})
		{
			if !(abs(value) <= math.F32_MAX)
			{
				return .Invalid_Description;
			}
		}
		for value in ([3]f32{body.velocity.angular.x, body.velocity.angular.y, body.velocity.angular.z})
		{
			if !(abs(value) <= math.F32_MAX)
			{
				return .Invalid_Description;
			}
		}
		mass += 1 / f64(body.local_inertia.inverse_mass);
		live += 1;
	}
	if live != ROOT_COUNT + c.cut_count || abs(mass - f64(ROOT_COUNT) * f64(ROOT_MASS)) > 1e-3
	{
		return .Invalid_Description;
	}
	return .Ok;
}
