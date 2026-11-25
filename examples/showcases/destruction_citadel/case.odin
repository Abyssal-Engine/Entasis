// the scene owns real runtime-cut hulls, their lineage and native body maps
package destruction_citadel

import "core:math"
import "core:mem"
import "core:time"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import threading "entasis:threading"

ROOT_COUNT :: 8;
MAX_CUTS :: 64;
MAX_NODES :: ROOT_COUNT + 2 * MAX_CUTS;
MAX_LEAVES :: ROOT_COUNT + MAX_CUTS;
MAX_BODIES :: MAX_LEAVES + 1;
MAX_PAIRS :: MAX_BODIES * (MAX_BODIES + 1) / 2;
MAX_FACES :: 128;
STEPS :: 960;
TIMESTEP :: f32(1.0 / 60.0);
PROJECTILE_USER :: u64(1);
FLOOR_USER :: u64(2);
NODE_USER_BASE :: u64(100);

Case_State :: enum u8
{
	Empty,
	Building,
	Ready,
}

Case_Phase :: enum u8
{
	Approach,
	Impact,
	Collapse,
	Aftermath,
	Completed,
}

Contact_Owner :: enum u8
{
	Users,
	Tracker,
}

Node_State :: enum u8
{
	Whole,
	Queued,
	Retired,
}

Surface_Kind :: destruction.Session_Face_Kind;

// source borrows an original root or a retained job result. maps own imported
// descendant hulls independently. node identity never reuses a body number
Fracture_Node :: struct
{
	state: Node_State,
	root, parent: int,
	depth: u32,
	token: destruction.Fracture_Token,
	source: ^cooking.Cooked_Hull,
	body: physics.Body_Handle,
	mass: f32,
	face_kinds: []Surface_Kind,
}

Cut_Record :: struct
{
	parent: int,
	children: [2]int,
	tick: int,
	parent_body: physics.Body_Handle,
	parent_pose: physics.Rigid_Pose,
	lineage: destruction.Runtime_Cut_Lineage,
}

// all borrowed backing and cooking owners stay at one address until cleanup.
// pair/event capacities cover the actual 73-body, one-static scene bound
Case :: struct
{
	state: Case_State,
	phase: Case_Phase,
	operation: string,
	description: physics.World_Description,
	world: physics.World,
	pool: physics.Buffer_Pool,
	source_context: cooking.Cooking_Context,
	roots: [ROOT_COUNT]cooking.Cooked_Hull,
	parents: [ROOT_COUNT]physics.Body_Handle,
	original_shapes: [ROOT_COUNT]physics.Shape_Handle,
	initial_poses: [ROOT_COUNT]physics.Rigid_Pose,
	session: destruction.Session,
	dispatcher: threading.Thread_Dispatcher,
	nodes: [MAX_NODES]Fracture_Node,
	node_count: int,
	cut_records: [MAX_CUTS]Cut_Record,
	pending: [MAX_CUTS]int,
	pending_head, pending_count: int,
	root_damage: [ROOT_COUNT]f32,
	root_cut_depth: [ROOT_COUNT]u32,
	projectile: physics.Body_Handle,
	projectile_shape, floor_shape: physics.Shape_Handle,
	floor: physics.Static_Handle,
	users: physics.Contact_User_Table,
	tracker: physics.Contact_Tracker,
	contact_owners: bit_set[Contact_Owner; u8],
	contact_events: []physics.Contact_Event,
	snapshot_allocator: mem.Allocator,
	bodies: [MAX_BODIES]physics.Body_Handle,
	body_count: int,
	topology_revision: u32,
	tick, impact_tick, impact_root: int,
	cut_count, current_leaf_count, impacted_root_count: int,
	latest_cut_parent, latest_cut_tick: int,
	latest_cut_children: [2]int,
	impact_position, impact_normal: physics.Vector3,
	impact_impulse: f32,
	physics_ns, cut_ns: i64,
}

case_body_handles :: proc "contextless" (c: ^Case) -> []physics.Body_Handle
{
	return c.bodies[:c.body_count];
}

case_body_node :: proc "contextless" (c: ^Case, body: physics.Body_Handle) -> int
{
	id, status := physics.body_property_get(&c.users.bodies, body);
	if status != .Ok || id^ < NODE_USER_BASE || id^ - NODE_USER_BASE >= u64(c.node_count)
	{
		return -1;
	}
	return int(id^ - NODE_USER_BASE);
}

case_publish_bodies :: proc "contextless" (c: ^Case)
{
	c.body_count = 0;
	for node in c.nodes[:c.node_count]
	{
		if node.state != .Retired
		{
			c.bodies[c.body_count] = node.body;
			c.body_count += 1;
		}
	}
	c.bodies[c.body_count] = c.projectile;
	c.body_count += 1;
}

case_step :: proc (c: ^Case) -> physics.Status
{
	if c.state != .Ready || c.tick >= STEPS
	{
		return .Invalid_Argument;
	}
	c.operation = "physics step";
	c.physics_ns, c.cut_ns = 0, 0;
	physics_started: time.Tick = time.tick_now();
	status: physics.Status = physics.world_step(&c.world, TIMESTEP);
	c.physics_ns = i64(time.tick_since(physics_started));
	if status != .Ok
	{
		return status;
	}
	c.tick += 1;
	status = case_contact_damage(c);
	if status != .Ok
	{
		return status;
	}
	if c.impact_tick != 0
	{
		status = case_collapse_damage(c);
		if status != .Ok
		{
			return status;
		}
		if c.pending_head < c.pending_count
		{
			cut_started: time.Tick = time.tick_now();
			status = case_cut_next(c);
			c.cut_ns = i64(time.tick_since(cut_started));
			if status != .Ok
			{
				return status;
			}
		}
		else if c.tick - c.latest_cut_tick > 90
		{
			c.phase = .Aftermath;
		}
	}
	else if c.tick >= 180
	{
		c.operation = "projectile missed the monument";
		return .Invalid_Description;
	}
	if c.tick == STEPS
	{
		c.phase = .Completed;
		return case_check(c);
	}
	return .Ok;
}

// final native population, ownership, mass and finite-state checks
case_check :: proc (c: ^Case) -> physics.Status
{
	c.operation = "final runtime fracture state";
	if c.state != .Ready || c.tick != STEPS || c.phase != .Completed ||
		c.impact_tick <= 0 || c.impact_impulse <= 0 || c.cut_count < 24 || c.cut_count > MAX_CUTS ||
		c.current_leaf_count != ROOT_COUNT + c.cut_count || c.impacted_root_count < 3 ||
		c.body_count != c.current_leaf_count + 1 || c.topology_revision != u32(c.cut_count) ||
		c.pending_head != c.pending_count || c.session.cut.state != .Empty || len(destruction.session_changes(&c.session)) != 0
	{
		return .Invalid_Description;
	}
	count: int;
	mass: f64;
	for node in c.nodes[:c.node_count]
	{
		if node.state == .Retired
		{
			continue;
		}
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&c.world, node.body);
		if status != .Ok || body.local_inertia.inverse_mass <= 0
		{
			return .Invalid_Description;
		}
		mapped_body: physics.Body_Handle;
		identity_status: destruction.Session_Status;
		mapped_body, identity_status = destruction.session_body(&c.session, node.token);
		if identity_status != .Ok || mapped_body != node.body ||
			destruction.runtime_cut_source_matches(&c.world, body.collidable.shape, &node.source.hull) != .Present
		{
			return .Invalid_Description;
		}
		values: [13]f32 = {body.pose.position.x, body.pose.position.y, body.pose.position.z,
			body.pose.orientation.x, body.pose.orientation.y, body.pose.orientation.z, body.pose.orientation.w,
			body.velocity.linear.x, body.velocity.linear.y, body.velocity.linear.z,
			body.velocity.angular.x, body.velocity.angular.y, body.velocity.angular.z};
		for value in values
		{
			if !(abs(value) <= math.F32_MAX)
			{
				return .Invalid_Description;
			}
		}
		mass += 1 / f64(body.local_inertia.inverse_mass);
		count += 1;
	}
	stats: physics.World_Stats;
	status: physics.Status;
	stats, status = physics.world_stats(&c.world);
	if status != .Ok || count != c.current_leaf_count ||
		stats.active_bodies + stats.sleeping_bodies != c.body_count || abs(mass - 8600) > 0.001 * 8600
	{
		return .Invalid_Description;
	}
	return .Ok;
}
