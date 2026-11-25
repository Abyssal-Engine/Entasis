package physics_visuals

import "core:fmt"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import moving_front "entasis_examples:showcases/destruction_moving_front"
import scene "entasis_tools:physics/scene"

visual_input_front_continues :: proc(t: ^testing.T) -> physics.Status
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 4096), physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	assembly: assets.Fracture_Assembly;
	defer testing.expect_value(t, assets.fracture_assembly_destroy(&assembly), physics.Status.Ok);
	stones: [1]assets.Fracture_Stone = {assets.fracture_stone_box(-1.4, 1.4, -0.80, 0.80, -0.90, 0.90)};
	owner: moving_front.Case;
	defer testing.expect_value(t, moving_front.case_destroy(&owner), physics.Status.Ok);
	if !testing.expect_value(t, assets.fracture_assembly_create(&assembly, &ctx, stones[:], 14), physics.Status.Ok) ||
		!testing.expect_value(t, moving_front.case_create(&owner, 1, scene.DEFAULT_BUDGET), physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	// keep the production actuator and rail while isolating the replaced stock
	quarry, quarry_status := physics.body_get(&owner.world, owner.body_handles[0]);
	quarry.pose.position.z += 30;
	if !testing.expect_value(t, quarry_status, physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_pose(&owner.world, owner.body_handles[0], quarry.pose), physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	initial_cuts, initial_recuts, initial_overlaps: int;
	last: destruction.Fracture_Token = owner.tokens[0];
	for stock in 0 ..< 20
	{
		// each piece of fresh stock uses the same physical placement. retire its
		// descendants afterward so consecutive sweeps see the same isolated site
		position: physics.Vector3 = {0, moving_front.HEAD_Y, moving_front.HEAD_Z};
		token, created := destruction.session_create_compound(&owner.session,
			{asset=&assembly.asset, pose=physics.pose(position), material=physics.material_default(), activity=physics.body_activity(0.01, 64)});
		if !testing.expect_value(t, created, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, assets.fracture_live_reserve(&owner.live, &owner.world_pool, owner.token_count+1), physics.Status.Ok)
		{
			return .Invalid_Description;
		}
		body, resolve := destruction.session_body(&owner.session, token);
		if !testing.expect_value(t, resolve, destruction.Session_Status.Ok) || !testing.expect(t, token.object > last.object)
		{
			return .Invalid_Description;
		}
		owner.tokens[owner.token_count], owner.body_handles[owner.token_count], owner.token_sources[owner.token_count] = token, body, 0;
		owner.token_count += 1;
		before: int = owner.operation_count;
		gap: f32 = -0.0005 if stock == 1 else 0.04;
		status: physics.Status = visual_input_front_stock_hit(t, &owner, body, 1, gap, &initial_overlaps);
		if !testing.expectf(t, status == .Ok && owner.operation_count == before+1,
			"continued Front stock=%d initial cuts=%d status=%v stop=%v", stock, owner.operation_count-before, status, owner.stop)
		{
			return .Invalid_Description;
		}
		initial_cuts += 1;
		_, stale := destruction.session_body(&owner.session, token);
		if !testing.expect_value(t, stale, destruction.Session_Status.Stale)
		{
			return .Invalid_Description;
		}
		remnant: physics.Body_Handle;
		largest: f32;
		last = token;
		for child, index in owner.tokens[:owner.token_count]
		{
			if child.object <= token.object
			{
				continue;
			}
			geometry, read := destruction.session_geometry(&owner.session, child);
			if !testing.expect_value(t, read, destruction.Session_Status.Ok) || !testing.expect(t, geometry.depth > 0)
			{
				return .Invalid_Description;
			}
			if geometry.mass > largest
			{
				largest, remnant = geometry.mass, owner.body_handles[index];
			}
			if child.object > last.object
			{
				last = child;
			}
		}
		if !testing.expect(t, largest > 0)
		{
			return .Invalid_Description;
		}
		for child, index in owner.body_handles[:owner.token_count]
		{
			if owner.tokens[index].object <= token.object || child == remnant
			{
				continue;
			}
			parked, got := physics.body_get(&owner.world, child);
			parked.pose.position.z += 15;
			if !testing.expect_value(t, got, physics.Status.Ok) ||
				!testing.expect_value(t, physics.body_set_pose(&owner.world, child, parked.pose), physics.Status.Ok)
			{
				return .Invalid_Description;
			}
		}
		if stock == 0 && (visual_input_front_hold_control(t, &owner) != .Ok ||
			visual_input_front_separating_stock(t, &owner, remnant) != .Ok)
		{
			return .Invalid_Description;
		}
		before = owner.loose_recut_count;
		status = visual_input_front_stock_hit(t, &owner, remnant, -1, 0.04, &initial_overlaps);
		if !testing.expectf(t, status == .Ok && owner.loose_recut_count == before+1,
			"continued Front stock=%d descendant recuts=%d status=%v stop=%v", stock, owner.loose_recut_count-before, status, owner.stop)
		{
			return .Invalid_Description;
		}
		initial_recuts += 1;
		if !testing.expect(t, !destruction.session_has_outstanding_requests(&owner.session))
		{
			return .Invalid_Description;
		}
		for owner.token_count > 1
		{
			index: int = owner.token_count-1;
			child: destruction.Fracture_Token = owner.tokens[index];
			if !testing.expect_value(t, destruction.session_unregister(&owner.session, child), destruction.Session_Status.Ok)
			{
				return .Invalid_Description;
			}
			if child.object > last.object
			{
				last = child;
			}
			owner.token_count = index;
		}
	}
	fmt.printfln("Front continuation authored_stock_hits=%d actual_generated_descendant_recuts=%d initial_overlap_hits=%d completed=%d",
		initial_cuts, initial_recuts, initial_overlaps, owner.operation_count);
	if !testing.expect(t, owner.operation_count > 32 && initial_recuts > 16 && initial_overlaps > 0)
	{
		return .Invalid_Description;
	}
	return .Ok;
}

visual_input_front_stock_start :: proc(t: ^testing.T, owner: ^moving_front.Case, body: physics.Body_Handle,
	direction, gap: f32, velocity: physics.Body_Velocity = {}) -> physics.Status
{
	state, read := physics.body_get(&owner.world, body);
	if !testing.expect_value(t, read, physics.Status.Ok) ||
		!testing.expect_value(t, moving_front.case_front_motion(owner, .Paused), physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	state.pose.position = {0, moving_front.HEAD_Y, moving_front.HEAD_Z};
	state.velocity = velocity;
	if !testing.expect_value(t, physics.body_apply(&owner.world, body, state), physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	position: physics.Vector3 = state.pose.position;
	position.x -= direction*3.4;
	target: physics.Body_Handle = body;
	filter: physics.Query_Filter = {allow=visual_input_stock_body, user_context=&target};
	sweep, found := physics.sweep_closest(&owner.world, owner.tool_shape, physics.pose(position),
		physics.velocity({direction, 0, 0}), 5, filter);
	if !testing.expect_value(t, found, physics.Status.Ok) ||
		!testing.expect_value(t, sweep.sweep.child_a, i32(moving_front.BREAKER_HEAD_CHILD)) ||
		!testing.expect(t, sweep.sweep.t1 > 0 && sweep.sweep.t1 < 5)
	{
		return .Invalid_Description;
	}
	position.x += direction*(sweep.sweep.t0-gap);
	if !testing.expect_value(t, physics.body_set_pose(&owner.world, owner.head_body, physics.pose(position)), physics.Status.Ok) ||
		!testing.expect_value(t, moving_front.case_front_set(owner, position.x, i32(direction)), physics.Status.Ok) ||
		!testing.expect_value(t, moving_front.case_front_motion(owner, .Advancing), physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	return .Ok;
}

visual_input_front_stock_hit :: proc(t: ^testing.T, owner: ^moving_front.Case, body: physics.Body_Handle,
	direction, gap: f32, initial_overlaps: ^int) -> physics.Status
{
	started: physics.Status = visual_input_front_stock_start(t, owner, body, direction, gap);
	if started != .Ok
	{
		return started;
	}
	before: int = owner.operation_count;
	for step in 0 ..< 12
	{
		start, read := physics.body_get(&owner.world, owner.head_body);
		if !testing.expect_value(t, read, physics.Status.Ok)
		{
			return read;
		}
		stroke, prospective := moving_front.case_breaker_stroke(owner, start.pose, direction, moving_front.FRONT_SPEED*moving_front.TIMESTEP);
		status: physics.Status = moving_front.case_step(owner);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return status;
		}
		head, solved := physics.body_get(&owner.world, owner.head_body);
		if !testing.expect_value(t, solved, physics.Status.Ok) || !testing.expect_value(t, owner.front_position, head.pose.position.x)
		{
			return .Invalid_Description;
		}
		if step == 0 && gap > 0 && !testing.expect_value(t, owner.operation_count, before)
		{
			return .Invalid_Description;
		}
		if owner.operation_count != before
		{
			testing.expect_value(t, prospective, physics.Status.Ok);
			testing.expect_value(t, stroke.contact.body, body);
			initial_overlaps^ += 1 if stroke.entry == 0 else 0;
			break;
		}
	}
	return moving_front.case_front_motion(owner, .Paused);
}

visual_input_front_hold_control :: proc(t: ^testing.T, owner: ^moving_front.Case) -> physics.Status
{
	before, read := physics.body_get(&owner.world, owner.head_body);
	cuts, contacts: int = owner.operation_count, owner.contact_count;
	for _ in 0 ..< 3
	{
		if !testing.expect_value(t, moving_front.case_step(owner), physics.Status.Ok)
		{
			return .Invalid_Description;
		}
		head, solved := physics.body_get(&owner.world, owner.head_body);
		if !testing.expect_value(t, solved, read) || !testing.expect_value(t, head, before) ||
			!testing.expect_value(t, owner.operation_count, cuts) || !testing.expect_value(t, owner.contact_count, contacts)
		{
			return .Invalid_Description;
		}
	}
	return moving_front.case_front_reverse(owner);
}

visual_input_front_separating_stock :: proc(t: ^testing.T, owner: ^moving_front.Case, body: physics.Body_Handle) -> physics.Status
{
	direction: f32 = -1;
	velocity: physics.Body_Velocity = physics.velocity({direction*2*moving_front.FRONT_SPEED, 0, 1});
	status: physics.Status = visual_input_front_stock_start(t, owner, body, direction, -0.005, velocity);
	if status != .Ok
	{
		return status;
	}
	start, read := physics.body_get(&owner.world, owner.head_body);
	stroke, prospective := moving_front.case_breaker_stroke(owner, start.pose, direction, moving_front.FRONT_SPEED*moving_front.TIMESTEP);
	admitted, cuts: int = owner.contact_count, owner.operation_count;
	if !testing.expect_value(t, read, physics.Status.Ok) ||
		!testing.expect_value(t, prospective, physics.Status.Ok) ||
		!testing.expect_value(t, stroke.contact.body, body) || !testing.expect_value(t, stroke.entry, f32(0)) ||
		!testing.expect_value(t, moving_front.case_step(owner), physics.Status.Ok) ||
		!testing.expect_value(t, owner.contact_count, admitted) || !testing.expect_value(t, owner.operation_count, cuts)
	{
		return .Invalid_Description;
	}
	solved: f32 = owner.front_position;
	if !testing.expect_value(t, moving_front.case_front_reverse(owner), physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	for _ in 0 ..< 3
	{
		if !testing.expect_value(t, moving_front.case_step(owner), physics.Status.Ok)
		{
			return .Invalid_Description;
		}
	}
	if !testing.expect(t, owner.front_position > solved) || !testing.expect_value(t, owner.operation_count, cuts)
	{
		return .Invalid_Description;
	}
	return moving_front.case_front_motion(owner, .Paused);
}

visual_input_stock_body :: proc "contextless" (user: rawptr, collidable: physics.Collidable_Reference) -> bool
{
	handle, status := physics.collidable_body_handle(collidable);
	return status == .Ok && handle == (^physics.Body_Handle)(user)^;
}
