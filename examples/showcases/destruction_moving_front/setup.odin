package destruction_moving_front

import assets "entasis_examples:showcases/destruction_assets"
import collections "entasis:collections"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"
import threading "entasis:threading"

BREAKER_HEAD_CHILD :: 0;

Case :: struct
{
	state: Case_State,
	stop: assets.Fracture_Stop,
	material_limited: collections.Presence_Status,
	world: physics.World,
	world_pool: memory.Buffer_Pool,
	allocator: assets.Fracture_Allocator,
	description: physics.World_Description,
	physics_ns: i64,
	dispatcher: threading.Thread_Dispatcher,
	cooking_context: cooking.Cooking_Context,
	assembly: assets.Fracture_Assembly,
	initial_decks: [3]assets.Deck_Load,
	selected_deck: int,
	head_hull: cooking.Cooked_Hull,
	tool_shape: physics.Shape_Handle,
	head_body: physics.Body_Handle,
	drive: physics.Constraint_Handle,
	session: destruction.Session,
	using live: assets.Fracture_Live_Bodies,
	clear: assets.Fracture_Clear,
	front_position: f32,
	front_direction: i32,
	front_motion: Front_Motion,
	tick: u64,
	topology_revision, collision_revision: u32,
	operation_count, member_fracture_count, support_release_count, contact_count: int,
	loose_recut_count, no_cut_count, numerical_refusal_count: int,
	last_chip: destruction.Fracture_Token,
	obstruction: destruction.Fracture_Token,
	obstruction_member: destruction.Chunk_ID,
	fixed_obstruction: collections.Presence_Status,
	event_tick: u64,
	event_point, event_normal: physics.Vector3,
	event_chips: int,
}

case_create :: proc(c: ^Case, workers: int = 1, budget_bytes: u64 = max(u64)) -> physics.Status
{
	if c.state != .Empty || workers < 1 || workers > 32
	{
		return .Invalid_Argument;
	}
	c.state = .Building;
	c.front_position, c.front_direction = FRONT_START, 1;
	context.allocator = assets.fracture_allocator_init(&c.allocator, context.allocator, budget_bytes);
	status: physics.Status = cooking.cooking_context_init_with_allocator(&c.cooking_context, context.allocator, 4096);
	if status == .Ok
	{
		status = assets.quarry_create(&c.assembly, &c.cooking_context);
	}
	if status == .Ok
	{
		status = assets.fracture_scene_init(&c.world, &c.world_pool, &c.dispatcher, &c.session, &c.description,
			&c.live, workers, assets.QUARRY_MEMBERS+1, 3, budget_bytes);
	}
	if status != .Ok
	{
		return status;
	}
	session_status: destruction.Session_Status;
	c.tokens[0], session_status = destruction.session_create_compound(&c.session,
		{asset=&c.assembly.asset, interfaces=assets.fracture_assembly_interfaces(&c.assembly), pose=physics.pose(),
			material=physics.material_default(), activity=physics.body_activity(0.01, 64)}, pose_frame=.Asset_Origin);
	if session_status != .Ok
	{
		return assets.fracture_session_status(session_status);
	}
	c.body_handles[0], _ = destruction.session_body(&c.session, c.tokens[0]);
	c.token_count = 1;
	c.initial_decks, status = case_decks(c);
	if status != .Ok
	{
		return status;
	}
	status = case_create_breaker(c);
	if status != .Ok
	{
		return status;
	}
	if case_storage_bytes(c) > budget_bytes
	{
		return .Capacity_Missing;
	}
	c.state = .Ready;
	return .Ok;
}

case_create_breaker :: proc(c: ^Case) -> physics.Status
{
	sizes: [3]physics.Vector3 = {{26, 1, 14}, {17.5, 0.18, .38}, {17.5, 0.14, .12}};
	positions: [3]physics.Vector3 = {{0, -0.5, 0}, {0, .09, -.93}, {0, .25, -.93}};
	for size, i in sizes
	{
		shape: physics.Shape_Handle;
		status: physics.Status;
		shape, status = physics.shape_add(&c.world, physics.box(size.x, size.y, size.z));
		if status == .Ok
		{
			_, status = physics.static_add(&c.world, physics.static_body(shape, physics.pose(positions[i])), .None);
		}
		if status != .Ok
		{
			return status;
		}
	}
	points: [12]physics.Vector3 = {
		{-.46, -.16, -.08}, {-.46, -.16, .09}, {-.46, .16, -.08}, {-.46, .16, .09},
		{.46, -.16, -.08}, {.46, -.16, .09}, {.46, .16, -.08}, {.46, .16, .09},
		{0, -.24, -.27}, {0, -.24, .29}, {0, .24, -.27}, {0, .24, .29},
	};
	status: physics.Status;
	c.head_hull, status = cooking.cook_hull(&c.cooking_context, points[:]);
	if status != .Ok
	{
		return status;
	}
	head_shape: physics.Shape_Handle;
	head_shape, status = cooking.cooked_hull_import(&c.world, &c.head_hull);
	if status != .Ok
	{
		return status;
	}
	carriage: physics.Shape_Handle;
	carriage, status = physics.shape_add(&c.world, physics.box(0.84, 0.54, 0.27));
	if status != .Ok
	{
		return status;
	}
	children: [2]physics.Compound_Child;
	children[BREAKER_HEAD_CHILD] = physics.compound_child(head_shape, physics.pose());
	children[1] = physics.compound_child(carriage, physics.pose({0, -0.47, -0.66}));
	c.tool_shape, status = physics.shape_import_compound(&c.world, children[:]);
	if status == .Ok
	{
		c.drive = physics.constraint_handle_invalid();
		c.head_body, status = physics.body_add(&c.world, physics.body_kinematic(c.tool_shape,
			physics.pose({FRONT_START, HEAD_Y, HEAD_Z}), activity=physics.body_activity(-1, 255)));
	}
	return status;
}

case_destroy :: proc(c: ^Case) -> physics.Status
{
	if c.state == .Empty
	{
		return .Ok;
	}
	status: physics.Status = assets.fracture_scene_destroy(&c.world, &c.world_pool, &c.session, &c.dispatcher, &c.live);
	if status == .Ok
	{
		status = assets.fracture_assembly_destroy(&c.assembly);
	}
	if status != .Ok
	{
		return status;
	}
	if c.head_hull.state == .Ready && cooking.cooked_hull_destroy(&c.head_hull) != .Ok
	{
		return .Shape_In_Use;
	}
	if c.cooking_context.state == .Ready && cooking.cooking_context_destroy(&c.cooking_context) != .Ok
	{
		return .Shape_In_Use;
	}
	c^ = {};
	return .Ok;
}
