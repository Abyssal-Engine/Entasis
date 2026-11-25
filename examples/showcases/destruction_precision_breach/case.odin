package destruction_precision_breach

import "core:time"
import assets "entasis_examples:showcases/destruction_assets"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"
import threading "entasis:threading"

TIMESTEP :: f32(1.0/60.0);
STEPS :: 900;
PROBE_RADIUS :: f32(0.19);
PROBE_MASS :: f32(3.2);
PROBE_SPEED :: f32(16.12);
PROBE_CHANNEL_Y :: f32(1.67);
PROBE_ORIGIN :: physics.Vector3{0.06, 1.90, -2.65};
PROBE_PARKED :: physics.Vector3{1.55, PROBE_RADIUS+0.015, -2.8};
PROBE_REAR_PLANE :: assets.VAULT_HALF_DEPTH;

BREACH_DEMO_STRIKES :: [14]u64{92, 126, 160, 194, 228, 262, 296, 330, 364, 398, 432, 466, 486, 506};
BREACH_DEMO_AIM :: [14][2]f32{{0, 0}, {-0.08, 0.13}, {-0.23, 0.12}, {0.065, -0.055}, {0.24, -0.19},
	{-0.16, -0.16}, {0.06, 0.25}, {-0.31, -0.06}, {0.28, 0.13}, {0.01, -0.25}, {-0.25, -0.18}, {0.24, 0.25},
	{0.144, 0.047}, {0.077, 0.267}};
BREACH_DEMO_PROBE :: 548;

State :: enum u8
{
	Empty, Building, Ready,
}

Breach_Contact :: struct
{
	point, normal: physics.Vector3,
}

Case :: struct
{
	world: physics.World,
	world_pool: memory.Buffer_Pool,
	allocator: assets.Fracture_Allocator,
	description: physics.World_Description,
	contact_policy: physics.Default_Narrow_Policy,
	physics_ns: i64,
	session: destruction.Session,
	dispatcher: threading.Thread_Dispatcher,
	ctx: cooking.Cooking_Context,
	assembly: assets.Fracture_Assembly,
	using live: assets.Fracture_Live_Bodies,
	clear: assets.Fracture_Clear,
	probe_body: physics.Body_Handle,
	guide: [2]physics.Static_Handle,
	probe_launch_count: int,
	probe_pass_tick: u64,
	member_fracture_count, successful_member_count, loose_recut_count, operation_count, last_action_chips: int,
	no_cut_count, numerical_refusal_count: int,
	last_chip: destruction.Fracture_Token,
	event_tick: u64,
	contacts: [1+len(BREACH_CONTACT_OFFSETS)]Breach_Contact,
	contact_count: int,
	topology_revision, collision_revision: u32,
	tick: u64,
	state: State,
	stop: assets.Fracture_Stop,
}

case_storage_bytes :: proc(c: ^Case) -> u64
{
	return c.allocator.retained;
}

case_step :: proc(c: ^Case, backing: ^memory.Backing_Budget = nil) -> physics.Status
{
	status: physics.Status = assets.fracture_live_collision_capacity(&c.world, &c.description, &c.session, &c.live,
		&c.collision_revision, c.topology_revision, 1, 0);
	if status != .Ok
	{
		return status;
	}
	started: time.Tick = time.tick_now();
	status = physics.world_step(&c.world, TIMESTEP);
	c.physics_ns = i64(time.tick_since(started));
	if status != .Ok
	{
		return status;
	}
	c.tick += 1;
	if c.probe_launch_count > 0 && c.probe_pass_tick == 0
	{
		probe: physics.Body_State;
		probe, status = physics.body_get(&c.world, c.probe_body);
		if status == .Ok && probe.pose.position.z >= PROBE_REAR_PLANE+PROBE_RADIUS &&
			abs(probe.pose.position.x) <= 0.55 && abs(probe.pose.position.y-PROBE_CHANNEL_Y) <= 0.55
		{
			c.probe_pass_tick = c.tick;
		}
	}
	return status;
}

case_target_ray :: proc "contextless" (x: f32 = 0, y: f32 = PROBE_CHANNEL_Y) -> physics.Ray
{
	return physics.ray({x, y, -6}, {0, 0, 1}, 14);
}

case_scripted_step :: proc(c: ^Case, backing: ^memory.Backing_Budget = nil) -> physics.Status
{
	status: physics.Status = .Ok;
	if c.tick == 12 || c.tick == BREACH_DEMO_PROBE
	{
		status = case_test_opening(c);
	}
	else
	{
		aims: [len(BREACH_DEMO_AIM)][2]f32 = BREACH_DEMO_AIM;
		for tick, index in BREACH_DEMO_STRIKES
		{
			if c.tick == tick
			{
				aim: [2]f32 = aims[index];
				ray: physics.Ray = case_target_ray(aim[0], PROBE_CHANNEL_Y+aim[1]);
				if index == 1 || index == 4 || index == 10 || index == 11
				{
					ray.origin.z = 6;
					ray.direction.z = -1;
				}
				status = case_hit(c, ray, backing=backing);
				if status == .Not_Found
				{
					status = .Ok;
				}
				break;
			}
		}
	}
	if status != .Ok
	{
		return status;
	}
	return case_step(c, backing);
}

case_body_handles :: proc(c: ^Case) -> []physics.Body_Handle
{
	return c.body_handles[:c.token_count];
}
