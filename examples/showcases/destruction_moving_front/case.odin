package destruction_moving_front

import "core:math"
import "core:time"
import assets "entasis_examples:showcases/destruction_assets"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"

STEPS :: 900;
TIMESTEP :: f32(1.0/60.0);
FRONT_SPEED :: f32(3.15);
FRONT_FORCE :: f32(5000);
FRONT_LIMIT :: f32(8.45);
FRONT_START :: f32(-8.42);
HEAD_Y :: f32(1.08);
HEAD_Z :: f32(-0.27);
DEMO_FIRST_CHIP_HOLD_STEPS :: 24;
MINIMUM_DECK_DROP :: f32(0.75);

Front_Motion :: enum u8
{
	Paused, Advancing,
}

Case_State :: enum u8
{
	Empty, Building, Ready,
}

case_storage_bytes :: proc(c: ^Case) -> u64
{
	return c.allocator.retained;
}

case_front_set :: proc(c: ^Case, position: f32, direction: i32) -> physics.Status
{
	if c.state != .Ready || !(position >= -FRONT_LIMIT && position <= FRONT_LIMIT) ||
		(direction != -1 && direction != 1) || c.front_motion != .Paused
	{
		return .Invalid_Argument;
	}
	body, status := physics.body_get(&c.world, c.head_body);
	if status != .Ok
	{
		return status;
	}
	pose: physics.Rigid_Pose = body.pose;
	start: f32 = pose.position.x;
	if position != start
	{
		distance: f32 = abs(position-start);
		sign: f32 = 1 if position > start else -1;
		hit, swept := case_breaker_sweep(c, pose, sign, distance);
		if swept == .Ok
		{
			pose.position.x += sign*max(0, hit.sweep.t0-0.003);
		}
		else if swept == .Not_Found
		{
			pose.position.x = position;
		}
		else
		{
			return swept;
		}
		if pose.position.x != start
		{
			status = physics.body_set_pose(&c.world, c.head_body, pose);
			if status != .Ok
			{
				return status;
			}
		}
	}
	if pose.position.x != start || c.front_direction != direction
	{
		case_clear_front_contact(c);
	}
	c.front_position, c.front_direction = pose.position.x, direction;
	return .Ok;
}

case_front_place :: proc(c: ^Case, ray: physics.Ray) -> physics.Status
{
	hit: physics.Ray_Hit;
	status: physics.Status;
	hit, status = physics.ray_cast_closest(&c.world, ray);
	if status != .Ok
	{
		return status;
	}
	return case_front_set(c, clamp(hit.location.x, -FRONT_LIMIT, FRONT_LIMIT), c.front_direction);
}

case_front_motion :: proc(c: ^Case, motion: Front_Motion) -> physics.Status
{
	if c.state != .Ready
	{
		return .Invalid_Argument;
	}
	if motion == c.front_motion || (motion == .Advancing && (c.stop == .Foundation ||
		(c.fixed_obstruction == .Present && c.material_limited == .Present)))
	{
		return .Ok;
	}
	body, status := physics.body_get(&c.world, c.head_body);
	if status != .Ok
	{
		return status;
	}
	if motion == .Paused
	{
		body.local_inertia, body.velocity = {}, {};
		status = physics.body_apply(&c.world, c.head_body, body);
		if status != .Ok
		{
			return status;
		}
		c.drive = physics.constraint_handle_invalid();
	}
	else
	{
		held: physics.Body_State = body;
		body.local_inertia = {inverse_mass=0.02};
		status = physics.body_apply(&c.world, c.head_body, body);
		if status != .Ok
		{
			return status;
		}
		drive: physics.Constraint_Handle;
		drive, status = physics.constraint_add_1(&c.world, c.head_body, case_front_servo(body.pose.position));
		if status != .Ok
		{
			rollback: physics.Status = physics.body_apply(&c.world, c.head_body, held);
			return rollback if rollback != .Ok else status;
		}
		c.drive = drive;
		if c.stop == .Precision_Limit
		{
			case_clear_front_contact(c);
		}
	}
	c.front_motion = motion;
	return .Ok;
}

case_front_servo :: proc "contextless" (target: physics.Vector3) -> physics.One_Body_Linear_Servo
{
	return {target=target, spring_settings=physics.spring_settings(60, 1),
		servo_settings=physics.servo_settings(FRONT_SPEED, 0, FRONT_FORCE)};
}

case_clear_front_contact :: proc "contextless" (c: ^Case)
{
	c.stop, c.material_limited = .None, .Missing;
	c.obstruction, c.obstruction_member, c.fixed_obstruction = {}, {}, .Missing;
}

case_front_reverse :: proc(c: ^Case) -> physics.Status
{
	if c.state != .Ready
	{
		return .Invalid_Argument;
	}
	c.front_direction = -c.front_direction;
	case_clear_front_contact(c);
	return .Ok;
}

case_step :: proc(c: ^Case, backing: ^memory.Backing_Budget = nil) -> physics.Status
{
	head, status := physics.body_get(&c.world, c.head_body);
	if status != .Ok
	{
		return status;
	}
	direction: f32 = f32(c.front_direction);
	stroke: Breaker_Stroke;
	if c.front_motion == .Advancing
	{
		target: f32 = clamp(head.pose.position.x+direction*FRONT_SPEED*TIMESTEP, -FRONT_LIMIT, FRONT_LIMIT);
		status = physics.constraint_apply(&c.world, c.drive, case_front_servo({target, HEAD_Y, HEAD_Z}));
		if status != .Ok
		{
			return status;
		}
		distance: f32 = direction*(target-head.pose.position.x);
		if distance > 0
		{
			stroke, status = case_breaker_stroke(c, head.pose, direction, distance);
			if status != .Ok
			{
				return status;
			}
		}
	}
	status = assets.fracture_live_collision_capacity(&c.world, &c.description, &c.session, &c.live,
		&c.collision_revision, c.topology_revision, 2, 0);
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
	solved: physics.Body_State;
	solved, status = physics.body_get(&c.world, c.head_body);
	if status != .Ok
	{
		return status;
	}
	c.front_position = solved.pose.position.x;
	if c.front_motion == .Paused
	{
		return .Ok;
	}
	status = case_breaker_pay_stroke(c, stroke, head.pose, solved.pose, direction, backing);
	roundoff: f64 = 2*f64(math.F32_EPSILON)*max(f64(FRONT_LIMIT), abs(f64(c.front_position)));
	if f64(direction)*f64(c.front_position)+roundoff >= f64(FRONT_LIMIT)
	{
		held: physics.Status = case_front_motion(c, .Paused);
		if held != .Ok
		{
			return held;
		}
	}
	return status;
}

case_scripted_step :: proc(c: ^Case, backing: ^memory.Backing_Budget = nil) -> physics.Status
{
	status: physics.Status = .Ok;
	switch c.tick
	{
	case 45:
		status = case_front_set(c, -8.10, 1);
		if status == .Ok
		{
			status = case_front_reverse(c);
		}
		if status == .Ok
		{
			status = case_front_motion(c, .Advancing);
		}
	case 49:
		status = case_front_reverse(c);
	case 540:
		status = case_front_motion(c, .Paused);
	case:
		if c.operation_count == 1
		{
			if c.tick == c.event_tick
			{
				status = case_front_motion(c, .Paused);
			}
			else if c.tick == c.event_tick+DEMO_FIRST_CHIP_HOLD_STEPS
			{
				status = case_front_motion(c, .Advancing);
			}
		}
	}
	return case_step(c, backing) if status == .Ok else status;
}

case_body_handles :: proc(c: ^Case) -> []physics.Body_Handle
{
	return c.body_handles[:c.token_count];
}

case_decks :: proc(c: ^Case) -> ([3]assets.Deck_Load, physics.Status)
{
	decks: [3]assets.Deck_Load;
	for token, i in c.tokens[:c.token_count]
	{
		state, status := physics.body_get(&c.world, c.body_handles[i]);
		if status != .Ok
		{
			return {}, status;
		}
		geometry, route := destruction.session_geometry(&c.session, token);
		if route != .Ok
		{
			return {}, assets.fracture_session_status(route);
		}
		for member in geometry.members
		{
			origin: int = int(geometry.authored_chunk_ids[member]);
			if origin >= 33 && origin < 42
			{
				assets.deck_load_add(&decks[(origin-33)/3], geometry, member, state);
			}
		}
	}
	return decks, .Ok;
}

case_deck_drop :: proc(c: ^Case) -> f32
{
	if c.selected_deck == 0
	{
		return 0;
	}
	decks, status := case_decks(c);
	bay: int = c.selected_deck-1;
	initial, deck: assets.Deck_Load = c.initial_decks[bay], decks[bay];
	if status != .Ok || deck.released_mass < 0.75*initial.mass
	{
		return 0;
	}
	drop, measured := assets.deck_load_drop(initial, deck);
	return f32(drop) if measured == .Ok else 0;
}
