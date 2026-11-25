package public_api_tests

import threading "entasis:threading"

import "core:testing"
import "base:runtime"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Trigger_Test_Sleep_State :: enum u8
{
	Awake,
	Asleep,
}

Trigger_Test_Shape_Kind :: enum u8
{
	Convex,
	Compound,
}

Trigger_Test_Capacity_Limit :: enum u8
{
	Pairs,
	Candidates,
}

Trigger_Test_Scene :: struct
{
	world:physics.World, shape:physics.Shape_Handle, sensor:physics.Static_Handle, body:physics.Body_Handle, sensor_ref:physics.Collidable_Reference, body_ref:physics.Collidable_Reference
}

trigger_test_scene :: proc(t:^testing.T, s:^Trigger_Test_Scene, workers:i32=1, scope:physics.Allocation_Scope=.Legacy, mobility:physics.Body_Mobility=.Dynamic)->physics.Status
{
	d: physics.World_Description = small_world_description();
	d.gravity={};
	d.damping={};
	d.threading.worker_count=workers;
	d.capacity.pairs=64;
	d.capacity.pending_pairs_per_worker=32;
	st: physics.Status = physics.world_init_with_allocation_scope(&s.world, d, scope);
	if !testing.expect_value(t, st, physics.Status.Ok)
	{
		return st;
	}
	shape: physics.Shape_Handle;
	shape, st=physics.shape_add(&s.world, physics.sphere(1));
	if !testing.expect_value(t, st, physics.Status.Ok)
	{
		return st;
	};
	s.shape=shape;
	s.sensor, st=physics.static_add(&s.world, physics.static_body(shape, physics.pose()), .None);
	if !testing.expect_value(t, st, physics.Status.Ok)
	{
		return st;
	}
	s.sensor_ref, _=simulation.collidable_reference_static(s.sensor);
	inertia: physics.Body_Inertia;
	inertia, _ = physics.shape_inertia(physics.sphere(1), 1);
	description: physics.Body_Description = physics.body_dynamic(shape, inertia, physics.pose({1, 0, 0}), {}, physics.body_activity(-1, 255));
	if mobility == .Kinematic
	{
		description=physics.body_kinematic(shape, physics.pose({1, 0, 0}), {}, physics.body_activity(-1, 255));
	}
	s.body, st=physics.body_add(&s.world, description);
	if !testing.expect_value(t, st, physics.Status.Ok)
	{
		return st;
	}
	s.body_ref, _=simulation.collidable_reference_body(mobility, s.body);
	st=physics.world_enable_triggers(&s.world, {pair_capacity=32, candidates_per_worker=64, child_capacity=128});
	if !testing.expect_value(t, st, physics.Status.Ok)
	{
		return st;
	}
	st=physics.trigger_set(&s.world, s.sensor_ref, {user_id=42});
	testing.expect_value(t, st, physics.Status.Ok);
	return st;
}

@(test)
triggers_enter_exit_stay_retry_without_solver_response :: proc(t:^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		s:Trigger_Test_Scene;
		if trigger_test_scene(t, &s, workers) != .Ok
		{
			return;
		};
		defer physics.world_destroy(&s.world);
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&s.world);
		testing.expect_value(t, physics.trigger_set_user_id(&s.world, s.body_ref, 12345), physics.Status.Ok);
		before: physics.Body_State;
		before, _ = physics.body_get(&s.world, s.body);
		if !testing.expect_value(t, physics.world_step(&s.world, 1.0/60), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 0);
		after: physics.Body_State;
		after, _ = physics.body_get(&s.world, s.body);
		testing.expect_value(t, after.pose, before.pose);
		testing.expect_value(t, after.velocity, before.velocity);
		n: int;
		required: int;
		status: physics.Status;
		n, required, status = physics.trigger_events_drain(&s.world, nil);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, n, 0);
		testing.expect_value(t, required, 1);
		index: u64 = sim.step_index;
		testing.expect_value(t, physics.world_step(&s.world, 1.0/60), physics.Status.Invalid_Argument);
		testing.expect_value(t, sim.step_index, index);
		events:[8]physics.Trigger_Event;
		n, required, status=physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, n, 1);
		testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter);
		testing.expect_value(t, events[0].pair.user_a, u64(42));
		testing.expect_value(t, events[0].pair.user_b, u64(12345));
		token: u64 = events[0].pair.token_a;
		testing.expect(t, token!=0&&events[0].pair.token_b!=0);
		testing.expect_value(t, physics.world_step(&s.world, 1.0/60), physics.Status.Ok);
		n, _, status=physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, n, 0);
		testing.expect_value(t, physics.trigger_set(&s.world, s.sensor_ref, {user_id=42, stay=.Enabled}), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&s.world, 1.0/60), physics.Status.Ok);
		n, _, status=physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, n, 1);
		testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Stay);
		testing.expect_value(t, events[0].pair.token_a, token);
		testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({8, 0, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&s.world, 1.0/60), physics.Status.Ok);
		n, _, status=physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, n, 1);
		testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Exit);
	}
}

@(test)
triggers_kinematic_static_and_static_static_optin :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if trigger_test_scene(t, &s, 2, .All_Owned, .Kinematic) != .Ok
	{
		return;
	};
	defer physics.world_destroy(&s.world);
	events:[8]physics.Trigger_Event;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n: int;
	st: physics.Status;
	n, _, st = physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, st, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, physics.body_remove(&s.world, s.body), physics.Status.Ok);
	other: physics.Static_Handle;
	add: physics.Status;
	other, add = physics.static_add(&s.world, physics.static_body(s.shape, physics.pose({1, 0, 0})), .None);
	testing.expect_value(t, add, physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, _=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Exit);
	testing.expect_value(t, physics.trigger_set(&s.world, s.sensor_ref, {static_static=.Enabled}), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, _=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter);
	testing.expect_value(t, physics.static_set_pose(&s.world, other, physics.pose({10, 0, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, _=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Exit);
}

@(test)
triggers_handle_reuse_does_not_reuse_overlap_lifetime :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if trigger_test_scene(t, &s) != .Ok
	{
		return;
	};
	defer physics.world_destroy(&s.world);
	events:[8]physics.Trigger_Event;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	_, _, _=physics.trigger_events_drain(&s.world, events[:]);
	old: physics.Trigger_Pair = events[0].pair;
	description: physics.Body_State;
	description, _ = physics.body_get(&s.world, s.body);
	testing.expect_value(t, physics.body_remove(&s.world, s.body), physics.Status.Ok);
	next: physics.Body_Handle;
	st: physics.Status;
	next, st = physics.body_add(&s.world, description);
	testing.expect_value(t, st, physics.Status.Ok);
	testing.expect_value(t, next, s.body);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n: int;
	n, _, _ = physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 2);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Exit);
	testing.expect_value(t, events[0].pair, old);
	testing.expect_value(t, events[1].kind, physics.Trigger_Event_Kind.Enter);
	testing.expect(t, events[1].pair.token_b!=old.token_b);
}

@(test)
triggers_unchanged_sleepers_retained_moving_static_does_not_wake :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if trigger_test_scene(t, &s) != .Ok
	{
		return;
	};
	defer physics.world_destroy(&s.world);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	events:[8]physics.Trigger_Event;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	_, _, _=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, physics.bodies_sleep_group(&s.world, []physics.Body_Handle{s.body}), physics.Status.Ok);
	loc: simulation.Body_Memory_Location;
	loc, _ = simulation.bodies_resolve(&sim.bodies, s.body);
	testing.expect(t, loc.set_index>0);
	for _ in 0..<3
	{
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
		n: int;
		n, _, _ = physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, n, 0);
	}
	testing.expect_value(t, physics.static_set_pose(&s.world, s.sensor, physics.pose({10, 0, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n: int;
	n, _, _ = physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Exit);
	loc, _=simulation.bodies_resolve(&sim.bodies, s.body);
	testing.expect(t, loc.set_index>0);
	testing.expect_value(t, physics.static_set_pose(&s.world, s.sensor, physics.pose()), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, _=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter);
	loc, _=simulation.bodies_resolve(&sim.bodies, s.body);
	testing.expect(t, loc.set_index>0);
}

@(test)
triggers_stepper_consumes_physics_once_on_backpressure :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if trigger_test_scene(t, &s) != .Ok
	{
		return;
	};
	defer physics.world_destroy(&s.world);
	stepper: physics.Fixed_Stepper = physics.fixed_stepper(0.01, 8);
	events:[8]physics.Trigger_Event;
	result: physics.Trigger_Update_Result;
	status: physics.Status;
	result, status = physics.trigger_stepper_update(&stepper, &s.world, 0.025, nil);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, result.completed_steps, i32(1));
	testing.expect(t, result.notification_pending == .Pending);
	result, status=physics.trigger_stepper_update(&stepper, &s.world, 0, events[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.completed_steps, i32(1));
	testing.expect_value(t, result.events_written, i32(1));
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	testing.expect_value(t, sim.step_index, u64(2));
}

Trigger_Filter_Test :: struct
{
	allow, child: physics.Collision_Testing_State, configured:int
}

trigger_test_allow :: proc "contextless" (user:rawptr, worker:int, a, b:physics.Collidable_Reference, margin:^f32) -> physics.Collision_Testing_State
{
	_=worker;
	_=a;
	_=b;
	margin^=100;
	return (^Trigger_Filter_Test)(user).allow;
}

trigger_test_allow_child :: proc "contextless" (user:rawptr, worker:int, a, b:physics.Collidable_Reference, ca, cb:int) -> physics.Collision_Testing_State
{
	_=worker;
	_=a;
	_=b;
	_=ca;
	_=cb;
	return (^Trigger_Filter_Test)(user).child;
}

trigger_test_configure :: proc "contextless" (user:rawptr, worker:int, a, b:physics.Collidable_Reference, manifold:^physics.Manifold_Result, material:^physics.Contact_Material) -> physics.Collision_Testing_State
{
	_=worker;
	_=a;
	_=b;
	_=manifold;
	_=material;
	(^Trigger_Filter_Test)(user).configured+=1;
	return .Allow;
}

@(test)
triggers_geometry_filters_and_compound_parent_reduction :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if trigger_test_scene(t, &s) != .Ok
	{
		return;
	};
	defer physics.world_destroy(&s.world);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	policy: Trigger_Filter_Test = Trigger_Filter_Test{allow=.Allow, child=.Allow};
	saved: simulation.Narrow_Phase_Callbacks = sim.narrow_phase.callbacks;
	defer sim.narrow_phase.callbacks=saved;
	sim.narrow_phase.callbacks={user_context=&policy, allow=trigger_test_allow, allow_child=trigger_test_allow_child, configure=trigger_test_configure};
	events:[8]physics.Trigger_Event;
	testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({1.5, 1.5, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n: int;
	n, _, _ = physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 0);
	// speculative margin from an application callback must not turn separation into Enter
	testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({2.01, 0, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, _=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 0);
	children: [2]physics.Compound_Child = [2]physics.Compound_Child{physics.compound_child(s.shape, physics.pose({-0.3, 0, 0})), physics.compound_child(s.shape, physics.pose({0.3, 0, 0}))};
	compound: physics.Shape_Handle;
	st: physics.Status;
	compound, st = physics.shape_import_compound(&s.world, children[:]);
	testing.expect_value(t, st, physics.Status.Ok);
	testing.expect_value(t, physics.static_apply(&s.world, s.sensor, physics.static_body(compound, physics.pose()), .None), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({0, 0, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, _=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter);
	testing.expect_value(t, policy.configured, 0);
	testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 0);
	policy.child=.Reject;
	testing.expect_value(t, physics.trigger_mark_filters_dirty(&s.world), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, _=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Exit);
	testing.expect_value(t, events[0].reason, physics.Trigger_Exit_Reason.Filter_Changed);
	policy.child=.Allow;
	policy.allow=.Reject;
	testing.expect_value(t, physics.trigger_mark_filters_dirty(&s.world), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, _=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 0);
}

trigger_test_regional_conversion :: proc (t: ^testing.T, workers: i32, sleep_state: Trigger_Test_Sleep_State)
{
	world: physics.World;
	description := small_world_description();
	description.gravity = {};
	description.damping = {};
	description.threading.worker_count = workers;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	body, floor, create_status := contact_region_fixture_add(&world);
	if !testing.expect_value(t, create_status, physics.Status.Ok) ||
		!testing.expect_value(t, physics.world_enable_triggers(&world, {pair_capacity=4, candidates_per_worker=16, child_capacity=64}), physics.Status.Ok) ||
		!testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
	{
		return;
	}
	regions: [2]physics.Solver_Contact_Data = contact_region_fixture_read(t, &world, body);
	if testing.failed(t)
	{
		return;
	}
	floor_reference, floor_status := physics.static_collidable_reference(&world, floor);
	body_reference, body_status := physics.body_collidable_reference(&world, body);
	if !testing.expect_value(t, floor_status, physics.Status.Ok) || !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, regions[0].pair_a, body_reference);
	testing.expect_value(t, regions[0].pair_b, floor_reference);
	if !testing.expect_value(t, physics.body_set_velocity(&world, body, {}), physics.Status.Ok)
	{
		return;
	}
	motor := physics.One_Body_Linear_Motor{settings=physics.motor_settings(100, 1)};
	joint, joint_status := physics.constraint_add_1(&world, body, motor);
	if !testing.expect_value(t, joint_status, physics.Status.Ok)
	{
		return;
	}
	if sleep_state == .Asleep
	{
		native, borrow_status := physics.world_borrow_simulation(&world);
		if !testing.expect_value(t, borrow_status, physics.Status.Ok)
		{
			return;
		}
		scaffold := &native.sleeper.scaffold;
		scaffold.island_bodies.memory[0] = body;
		scaffold.island_constraints.memory[0] = regions[0].constraint;
		scaffold.island_constraints.memory[1] = regions[1].constraint;
		scaffold.island_constraints.memory[2] = joint;
		if !testing.expect_value(t, simulation.island_sleeper_sleep_island(&native.sleeper, scaffold, 1, 3), physics.Status.Ok)
		{
			return;
		}
		for active in regions
		{
			sleeping, read_status := physics.solver_contact_data(&world, active.constraint);
			testing.expect_value(t, read_status, physics.Status.Ok);
			testing.expect_value(t, sleeping, active);
		}
	}

	if !testing.expect_value(t, physics.trigger_set(&world, floor_reference, {user_id=42}), physics.Status.Ok)
	{
		return;
	}
	for region in regions
	{
		_, read_status := physics.solver_contact_data(&world, region.constraint);
		testing.expect_value(t, read_status, physics.Status.Not_Found);
	}
	remaining, count_status := physics.constraint_count(&world);
	testing.expect_value(t, count_status, physics.Status.Ok);
	testing.expect_value(t, remaining, 1);
	info, inspect_status := physics.constraint_inspect(&world, joint);
	testing.expect_value(t, inspect_status, physics.Status.Ok);
	testing.expect_value(t, info.bodies[0], body);
	expected_state := physics.Constraint_State.Inactive if sleep_state == .Asleep else physics.Constraint_State.Active;
	testing.expect_value(t, info.state, expected_state);
	sleeping, activation_status := physics.body_is_sleeping(&world, body);
	testing.expect_value(t, activation_status, physics.Status.Ok);
	testing.expect_value(t, sleeping, sleep_state == .Asleep);
	if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
	{
		return;
	}
	events: [1]physics.Trigger_Event;
	written, required, drain_status := physics.trigger_events_drain(&world, events[:]);
	testing.expect_value(t, drain_status, physics.Status.Ok);
	testing.expect_value(t, written, 1);
	testing.expect_value(t, required, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter);
	testing.expect(t, (events[0].pair.a == floor_reference && events[0].pair.b == body_reference) ||
		(events[0].pair.a == body_reference && events[0].pair.b == floor_reference));

	// waking reconstructs body links from the survivor after inactive compaction
	if !testing.expect_value(t, physics.body_awaken(&world, body), physics.Status.Ok)
	{
		return;
	}
	connected: [1]physics.Constraint_Handle;
	written, required, drain_status = physics.body_constraints(&world, body, connected[:]);
	testing.expect_value(t, drain_status, physics.Status.Ok);
	testing.expect_value(t, written, 1);
	testing.expect_value(t, required, 1);
	testing.expect_value(t, connected[0], joint);
	read_motor: physics.One_Body_Linear_Motor;
	testing.expect_value(t, physics.constraint_get(&world, joint, &read_motor), physics.Status.Ok);
	testing.expect_value(t, read_motor, motor);
}

@(test)
triggers_switch_existing_contact_to_sensor_including_sleeping_contact :: proc(t:^testing.T)
{
	for sleep_state in ([2]Trigger_Test_Sleep_State{.Awake, .Asleep})
	{
		s:Trigger_Test_Scene;
		if trigger_test_scene(t, &s) != .Ok
		{
			return;
		};
		defer physics.world_destroy(&s.world);
		testing.expect_value(t, physics.trigger_remove(&s.world, s.sensor_ref), physics.Status.Ok);
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&s.world);
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
		testing.expect(t, sim.narrow_phase.pair_cache.mapping.count>0);
		if sleep_state == .Asleep
		{
			scaffold: ^simulation.Island_Scaffold = &sim.sleeper.scaffold;
			scaffold.island_bodies.memory[0]=s.body;
			scaffold.island_constraints.memory[0]=sim.narrow_phase.pair_cache.mapping.values.memory[0].constraint_handle;
			testing.expect_value(t, simulation.island_sleeper_sleep_island(&sim.sleeper, scaffold, 1, 1, nil), simulation.Physics_Status.Ok);
			testing.expect(t, sim.narrow_phase.pair_cache.inactive_count>0);
		}
		testing.expect_value(t, physics.trigger_set(&s.world, s.sensor_ref), physics.Status.Ok);
		testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 0);
		testing.expect_value(t, sim.narrow_phase.pair_cache.inactive_count, 0);
		if sleep_state == .Asleep
		{
			loc: simulation.Body_Memory_Location;
			loc, _ = simulation.bodies_resolve(&sim.bodies, s.body);
			testing.expect(t, loc.set_index>0);
		}
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
		events:[8]physics.Trigger_Event;
		n: int;
		status: physics.Status;
		n, _, status = physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, n, 1);
		// waking after inactive-contact compaction must not resolve a freed contact handle
		testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({1, 0, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
		_, _, _=physics.trigger_events_drain(&s.world, events[:]);
	}
	for workers in ([2]i32{1, 8})
	{
		for state in ([2]Trigger_Test_Sleep_State{.Awake, .Asleep})
		{
			trigger_test_regional_conversion(t, workers, state);
		}
	}
}

@(test)
triggers_published_batch_survives_removal_and_clear_resets_epoch :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if trigger_test_scene(t, &s) != .Ok
	{
		return;
	};
	defer physics.world_destroy(&s.world);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	testing.expect_value(t, physics.body_remove(&s.world, s.body), physics.Status.Ok);
	events:[8]physics.Trigger_Event;
	n: int;
	st: physics.Status;
	n, _, st = physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, st, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter);
	old: physics.Trigger_Pair = events[0].pair;
	epoch: u64 = events[0].epoch;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, _=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].pair, old);
	testing.expect_value(t, events[0].reason, physics.Trigger_Exit_Reason.Removed);
	testing.expect_value(t, physics.world_clear(&s.world), physics.Status.Ok);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	testing.expect(t, sim.triggers.epoch>epoch);
	testing.expect_value(t, sim.triggers.event_count, 0);
}

@(test)
triggers_all_owned_failure_cleanup_and_reuse :: proc(t:^testing.T)
{
	tracker:allocation_test_tracker;
	world:physics.World;
	d: physics.World_Description = small_world_description();
	d.allocator=allocation_test_allocator(&tracker);
	d.threading.worker_count=2;
	if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, d, .All_Owned), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
	c: physics.Trigger_Configuration = physics.Trigger_Configuration{pair_capacity=8, candidates_per_worker=16, child_capacity=64};
	before: int = tracker.requests;
	if !testing.expect_value(t, physics.world_enable_triggers(&world, c), physics.Status.Ok)
	{
		_=physics.world_destroy(&world);
		return;
	}
	allocations: int = tracker.requests-before;
	before = tracker.requests;
	testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
	testing.expect_value(t, tracker.requests, before);
	for _ in 0..<3
	{
		before=tracker.requests;
		testing.expect_value(t, physics.trigger_reserve(&world, c), physics.Status.Ok);
		testing.expect_value(t, tracker.requests, before);
	}
	tracker.fail_from=tracker.requests+1;
	testing.expect_value(t, physics.world_disable_triggers(&world), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	allocation_test_empty(t, &tracker);
	for fail in 1..=allocations
	{
		tracker={};
		world=nil;
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, d, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		tracker.fail_from=tracker.requests+fail;
		status: physics.Status = physics.world_enable_triggers(&world, c);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&world);
		testing.expect(t, sim.triggers==nil);
		before=tracker.requests;
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		testing.expect_value(t, tracker.requests, before);
		allocation_test_empty(t, &tracker);
	}
}

@(test)
triggers_native_custom_shape_uses_registered_collision_route :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if trigger_test_scene(t, &s, 2) != .Ok
	{
		return;
	};
	defer physics.world_destroy(&s.world);
	type_id: physics.Shape_Type_ID;
	registration_status: physics.Status;
	type_id, registration_status = register_custom_sphere(t, &s.world);
	if registration_status != .Ok
	{
		return;
	}
	custom: physics.Shape_Handle;
	st: physics.Status;
	custom, st = physics.custom_shape_add(&s.world, type_id, &Custom_Sphere{radius=1});
	if !testing.expect_value(t, st, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.body_set_shape(&s.world, s.body, custom), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	events:[4]physics.Trigger_Event;
	n: int;
	status: physics.Status;
	n, _, status = physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter);
}

Trigger_Custom_Step :: struct
{
	mode:int, sleep_handle:physics.Body_Handle
}

trigger_test_step :: proc "contextless" (user:rawptr, sim:^simulation.Simulation, dt:f32, dispatcher:^threading.Thread_Dispatcher_Boundary) -> simulation.Physics_Status
{
	context=runtime.default_context();
	state: ^Trigger_Custom_Step = (^Trigger_Custom_Step)(user);
	if state.mode==1
	{
		sim.step_index+=1;
		return .Ok;
	}
	status: simulation.Physics_Status = simulation.simulation_predict_bounding_boxes(sim, dt, dispatcher);
	if status!=.Ok
	{
		return status;
	}
	status=simulation.simulation_collision_detection(sim, dt, dispatcher);
	if status!=.Ok
	{
		return status;
	}
	if state.mode==2
	{
		return .Invalid_Description;
	}
	if state.mode==3
	{
		status=simulation.simulation_collision_detection(sim, dt, dispatcher);
		if status!=.Ok
		{
			return status;
		}
	}
	if state.mode==4
	{
		status=simulation.simulation_solve(sim, dt, dispatcher);
		if status!=.Ok
		{
			return status;
		}
		scaffold: ^simulation.Island_Scaffold = &sim.sleeper.scaffold;
		status=simulation.island_scaffold_ensure_capacity(scaffold, 1, max(1, int(scaffold.island_constraints.length)));
		if status!=.Ok
		{
			return status;
		}
		scaffold.island_bodies.memory[0]=state.sleep_handle;
		status=simulation.island_sleeper_sleep_island(&sim.sleeper, scaffold, 1, 0, dispatcher);
		if status!=.Ok
		{
			return status;
		}
	}
	sim.step_index+=1;
	return .Ok;
}

@(test)
triggers_custom_step_sampling_errors_and_recovery :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if trigger_test_scene(t, &s) != .Ok
	{
		return;
	};
	defer physics.world_destroy(&s.world);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	state:Trigger_Custom_Step;
	sim.timestepper={step=trigger_test_step, user_context=&state};
	events:[8]physics.Trigger_Event;
	state.mode=2;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Invalid_Description);
	testing.expect_value(t, sim.step_index, u64(0));
	n: int;
	st: physics.Status;
	n, _, st = physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, st, physics.Status.Ok);
	testing.expect_value(t, n, 0);
	state.mode=3;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, st=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, st, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	state.mode=1;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	testing.expect_value(t, sim.step_index, u64(2));
	_, _, st=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, st, physics.Status.Invalid_Argument);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Invalid_Argument);
	testing.expect_value(t, sim.step_index, u64(2));
	testing.expect_value(t, physics.trigger_reset_history(&s.world), physics.Status.Ok);
	state.mode=0;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, st=physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, st, physics.Status.Ok);
	testing.expect_value(t, n, 1);
}

@(test)
triggers_trigger_pair_and_explicit_joint_remain_distinct :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if trigger_test_scene(t, &s, 2) != .Ok
	{
		return;
	};
	defer physics.world_destroy(&s.world);
	type_id: physics.Constraint_Type_ID;
	registration_status: physics.Status;
	type_id, registration_status = register_velocity_target_constraint(t, &s.world);
	if registration_status != .Ok
	{
		return;
	}
	handles: [4]physics.Body_Handle = [4]physics.Body_Handle{s.body, physics.body_handle_invalid(), physics.body_handle_invalid(), physics.body_handle_invalid()};
	target: Velocity_Target_Constraint = Velocity_Target_Constraint{target_speed=0.2};
	joint: physics.Constraint_Handle;
	st: physics.Status;
	joint, st = physics.custom_constraint_add_typed(&s.world, handles[:1], type_id, &target);
	if !testing.expect_value(t, st, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.trigger_set(&s.world, s.body_ref, {user_id=99}), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	events:[8]physics.Trigger_Event;
	n: int;
	status: physics.Status;
	n, _, status = physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].pair.flags&3, u32(3));
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	_, status=simulation.solver_resolve(&sim.solver, joint);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 0);
	body: physics.Body_State;
	body, _ = physics.body_get(&s.world, s.body);
	testing.expect(t, body.velocity.linear.x>0);
}

@(test)
triggers_reserved_warm_steps_and_failed_growth_preserve_history :: proc(t:^testing.T)
{
	for fail in 1..=16
	{
		tracker:allocation_test_tracker;
		world:physics.World;
		d: physics.World_Description = small_world_description();
		d.allocator=allocation_test_allocator(&tracker);
		d.gravity={};
		d.threading.worker_count=2;
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, d, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		shape: physics.Shape_Handle;
		shape, _ = physics.shape_add(&world, physics.sphere(1));
		sensor: physics.Static_Handle;
		sensor, _ = physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
		ref: physics.Collidable_Reference;
		ref, _ = physics.static_collidable_reference(&world, sensor);
		add: physics.Status;
		_, add = physics.body_add(&world, physics.body_kinematic(shape, physics.pose({1, 0, 0}), {}, physics.body_activity(-1, 255)));
		testing.expect_value(t, add, physics.Status.Ok);
		c: physics.Trigger_Configuration = physics.Trigger_Configuration{8, 32, 64};
		testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
		testing.expect_value(t, physics.world_enable_triggers(&world, c), physics.Status.Ok);
		testing.expect_value(t, physics.trigger_set(&world, ref), physics.Status.Ok);
		events:[4]physics.Trigger_Event;
		first_requests: int = tracker.requests;
		testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
		testing.expect_value(t, tracker.requests, first_requests);
		_, _, _=physics.trigger_events_drain(&world, events[:]);
		first: physics.Trigger_Pair = events[0].pair;
		testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
		requests: int = tracker.requests;
		tracker.fail_from=requests+1;
		for _ in 0..<3
		{
			testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
		}
		testing.expect_value(t, tracker.requests, requests);
		tracker.fail_from=tracker.requests+fail;
		growth: physics.Status = physics.trigger_reserve(&world, {64, 256, 512});
		testing.expect(t, growth==.Ok||growth==.Capacity_Missing);
		tracker.fail_from=0;
		testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
		pairs:[4]physics.Trigger_Pair;
		n: int;
		st: physics.Status;
		n, _, st = physics.trigger_overlaps(&world, pairs[:]);
		testing.expect_value(t, st, physics.Status.Ok);
		testing.expect_value(t, n, 1);
		testing.expect_value(t, pairs[0], first);
		tracker.fail_from=tracker.requests+1;
		requests=tracker.requests;
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		testing.expect_value(t, tracker.requests, requests);
		allocation_test_empty(t, &tracker);
	}
}

@(test)
triggers_sleep_transition_revalidates_post_solve_pose :: proc(t: ^testing.T)
{
	for transition in ([2]physics.Trigger_Event_Kind{.Exit, .Enter})
	{
		s: Trigger_Test_Scene;
		if trigger_test_scene(t, &s) != .Ok
		{
			return;
		}
		defer physics.world_destroy(&s.world);
		start: f32 = 1;
		speed: f32 = 400;
		if transition == .Enter
		{
			start = 5;
			speed = -400;
		}
		testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({start, 0, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_velocity(&s.world, s.body, {linear={speed, 0, 0}}), physics.Status.Ok);
		if !testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok)
		{
			return;
		}
		events: [4]physics.Trigger_Event;
		first: int;
		status: physics.Status;
		first, _, status = physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, first, 0 if transition == .Enter else 1);
		body: physics.Body_State;
		body, _ = physics.body_get(&s.world, s.body);
		testing.expect(t, body.pose.position.x < 2 if transition == .Enter else body.pose.position.x > 2);
		testing.expect_value(t, physics.bodies_sleep_group(&s.world, []physics.Body_Handle{s.body}), physics.Status.Ok);
		if !testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok)
		{
			return;
		}
		count: int;
		result: physics.Status;
		count, _, result = physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, result, physics.Status.Ok);
		testing.expect_value(t, count, 1);
		if count == 1
		{
			testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter if transition == .Enter else physics.Trigger_Event_Kind.Exit);
		}
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&s.world);
		loc: simulation.Body_Memory_Location;
		loc, _ = simulation.bodies_resolve(&sim.bodies, s.body);
		testing.expect(t, loc.set_index > 0);
	}
}

@(test)
triggers_single_unique_candidate_fits_exact_capacity :: proc(t: ^testing.T)
{
	world: physics.World;
	d: physics.World_Description = small_world_description();
	d.gravity = {};
	d.damping = {};
	if !testing.expect_value(t, physics.world_init(&world, d), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	shape: physics.Shape_Handle;
	shape, _ = physics.shape_add(&world, physics.sphere(1));
	sensor: physics.Static_Handle;
	sensor, _ = physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
	reference: physics.Collidable_Reference;
	reference, _ = physics.static_collidable_reference(&world, sensor);
	add: physics.Status;
	_, add = physics.body_add(&world, physics.body_kinematic(shape, physics.pose({1, 0, 0}), {}, physics.body_activity(-1, 255)));
	testing.expect_value(t, add, physics.Status.Ok);
	testing.expect_value(t, physics.world_enable_triggers(&world, {pair_capacity=1, candidates_per_worker=1, child_capacity=16}), physics.Status.Ok);
	testing.expect_value(t, physics.trigger_set(&world, reference), physics.Status.Ok);
	if !testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok)
	{
		return;
	}
	events: [1]physics.Trigger_Event;
	count: int;
	status: physics.Status;
	count, _, status = physics.trigger_events_drain(&world, events[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, count, 1);
	testing.expect_value(t, physics.trigger_mark_filters_dirty(&world), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
}

Trigger_Discovery_Count :: struct
{
	calls: int
}

trigger_discovery_allow :: proc "contextless" (user: rawptr, worker: int, a, b: physics.Collidable_Reference, margin: ^f32) -> physics.Collision_Testing_State
{
	_ = worker;
	_ = a;
	_ = b;
	_ = margin;
	(^Trigger_Discovery_Count)(user).calls += 1;
	return .Allow;
}

@(test)
triggers_dormant_dirty_pair_is_discovered_once :: proc(t: ^testing.T)
{
	world: physics.World;
	d: physics.World_Description = small_world_description();
	d.gravity = {};
	if !testing.expect_value(t, physics.world_init(&world, d), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	shape: physics.Shape_Handle;
	shape, _ = physics.shape_add(&world, physics.sphere(1));
	a: physics.Static_Handle;
	a, _ = physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
	b: physics.Static_Handle;
	b, _ = physics.static_add(&world, physics.static_body(shape, physics.pose({1, 0, 0})), .None);
	ra: physics.Collidable_Reference;
	ra, _ = physics.static_collidable_reference(&world, a);
	rb: physics.Collidable_Reference;
	rb, _ = physics.static_collidable_reference(&world, b);
	testing.expect_value(t, physics.world_enable_triggers(&world, {pair_capacity=1, candidates_per_worker=1, child_capacity=16}), physics.Status.Ok);
	testing.expect_value(t, physics.trigger_set(&world, ra, {static_static=.Enabled, stay=.Enabled}), physics.Status.Ok);
	testing.expect_value(t, physics.trigger_set(&world, rb, {static_static=.Enabled}), physics.Status.Ok);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&world);
	calls: Trigger_Discovery_Count;
	saved: simulation.Narrow_Phase_Callbacks = sim.narrow_phase.callbacks;
	defer sim.narrow_phase.callbacks = saved;
	sim.narrow_phase.callbacks = {user_context=&calls, allow=trigger_discovery_allow};
	events: [1]physics.Trigger_Event;
	for iteration in 0..<4
	{
		calls.calls = 0;
		if iteration == 1
		{
			testing.expect_value(t, physics.trigger_mark_filters_dirty(&world), physics.Status.Ok);
		}
		if iteration == 2
		{
			testing.expect_value(t, physics.trigger_mark_geometry_dirty(&world, rb), physics.Status.Ok);
			testing.expect_value(t, physics.trigger_mark_geometry_dirty(&world, ra), physics.Status.Ok);
		}
		if !testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, calls.calls, 0 if iteration == 3 else 1);
		n: int;
		status: physics.Status;
		n, _, status = physics.trigger_events_drain(&world, events[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, n, 1);
		testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter if iteration == 0 else physics.Trigger_Event_Kind.Stay);
	}
}

@(test)
triggers_empty_route_preserves_mode_lifecycle :: proc(t: ^testing.T)
{
	s: Trigger_Test_Scene;
	if trigger_test_scene(t, &s, 2) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	events: [4]physics.Trigger_Event;
	testing.expect_value(t, physics.trigger_set(&s.world, s.sensor_ref), physics.Status.Ok);
	testing.expect_value(t, sim.triggers.enabled_count, 1);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	_, _, _ = physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, physics.trigger_remove(&s.world, s.sensor_ref), physics.Status.Ok);
	testing.expect_value(t, sim.triggers.enabled_count, 0);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n: int;
	st: physics.Status;
	n, _, st = physics.trigger_events_drain(&s.world, events[:]);
	testing.expect_value(t, st, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Exit);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	testing.expect(t, sim.narrow_phase.pair_cache.mapping.count > 0);
	testing.expect_value(t, physics.trigger_set(&s.world, s.sensor_ref), physics.Status.Ok);
	testing.expect_value(t, physics.trigger_reset_history(&s.world), physics.Status.Ok);
	testing.expect_value(t, sim.triggers.enabled_count, 1);
	testing.expect_value(t, physics.static_remove(&s.world, s.sensor), physics.Status.Ok);
	testing.expect_value(t, sim.triggers.enabled_count, 0);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	testing.expect_value(t, physics.world_clear(&s.world), physics.Status.Ok);
	testing.expect_value(t, sim.triggers.enabled_count, 0);
}

@(test)
triggers_custom_step_late_sleep_preserves_invalidation :: proc(t: ^testing.T)
{
	for transition in ([2]physics.Trigger_Event_Kind{.Exit, .Enter})
	{
		s: Trigger_Test_Scene;
		if trigger_test_scene(t, &s) != .Ok
		{
			return;
		}
		defer physics.world_destroy(&s.world);
		start: f32 = 1;
		speed: f32 = 400;
		if transition == .Enter
		{
			start=5;
			speed=-400;
		}
		testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({start, 0, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_velocity(&s.world, s.body, {linear={speed, 0, 0}}), physics.Status.Ok);
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&s.world);
		state: Trigger_Custom_Step = Trigger_Custom_Step{mode=4, sleep_handle=s.body};
		sim.timestepper={step=trigger_test_step, user_context=&state};
		if !testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok)
		{
			return;
		}
		events:[4]physics.Trigger_Event;
		n: int;
		st: physics.Status;
		n, _, st = physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, st, physics.Status.Ok);
		testing.expect_value(t, n, 0 if transition == .Enter else 1);
		loc: simulation.Body_Memory_Location;
		loc, _ = simulation.bodies_resolve(&sim.bodies, s.body);
		testing.expect(t, loc.set_index>0);
		state.mode=0;
		if !testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok)
		{
			return;
		}
		n, _, st=physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, st, physics.Status.Ok);
		testing.expect_value(t, n, 1);
		if n==1
		{
			testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter if transition == .Enter else physics.Trigger_Event_Kind.Exit);
		}
	}
}

// more parent pairs than a worker's bounded batch scratch. candidate IDs must
// remain global across flushes, including compound child reduction and retries
@(test)
triggers_dense_candidates_stream_through_bounded_scratch :: proc(t: ^testing.T)
{
	pair_count :: 1025;
	for workers in ([3]i32{1, 2, 4})
	{
		for shape_kind in ([2]Trigger_Test_Shape_Kind{.Convex, .Compound})
		{
			world: physics.World;
			tracker: allocation_test_tracker;
			d: physics.World_Description = small_world_description();
			d.gravity = {};
			d.threading.worker_count = workers;
			d.capacity.statics = 2*pair_count;
			d.allocator = allocation_test_allocator(&tracker);
			if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, d, .All_Owned), physics.Status.Ok)
			{
				return;
			}
			defer
			{
				requests: int = tracker.requests;
				testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
				testing.expect_value(t, tracker.requests, requests);
				allocation_test_empty(t, &tracker);
			}
			shape: physics.Shape_Handle;
			st: physics.Status;
			shape, st = physics.shape_add(&world, physics.sphere(1));
			if !testing.expect_value(t, st, physics.Status.Ok)
			{
				return;
			}
			sensor_shape: physics.Shape_Handle = shape;
			if shape_kind == .Compound
			{
				children: [2]physics.Compound_Child = [2]physics.Compound_Child{
					physics.compound_child(shape, physics.pose({-0.25, 0, 0})),
					physics.compound_child(shape, physics.pose({0.25, 0, 0})),
				};
				sensor_shape, st = physics.shape_import_compound(&world, children[:]);
				if !testing.expect_value(t, st, physics.Status.Ok)
				{
					return;
				}
			}
			c: physics.Trigger_Configuration = physics.Trigger_Configuration{pair_capacity=pair_count, candidates_per_worker=pair_count, child_capacity=4096};
			testing.expect_value(t, physics.world_enable_triggers(&world, c), physics.Status.Ok);
			for i in 0..<pair_count
			{
				sensor: physics.Static_Handle;
				ss: physics.Status;
				sensor, ss = physics.static_add(&world, physics.static_body(sensor_shape, physics.pose({f32(6*i), 0, 0})), .None);
				if !testing.expect_value(t, ss, physics.Status.Ok)
				{
					return;
				}
				vs: physics.Status;
				_, vs = physics.static_add(&world, physics.static_body(shape, physics.pose({f32(6*i)+1, 0, 0})), .None);
				if !testing.expect_value(t, vs, physics.Status.Ok)
				{
					return;
				}
				ref: physics.Collidable_Reference;
				ref, _ = physics.static_collidable_reference(&world, sensor);
				testing.expect_value(t, physics.trigger_set(&world, ref, {static_static=.Enabled, stay=.Enabled, user_id=u64(i+1)}), physics.Status.Ok);
			}
			sim: ^physics.Simulation;
			sim, _ = physics.world_borrow_simulation(&world);
			events: []physics.Trigger_Event = make([]physics.Trigger_Event, pair_count);
			defer delete(events);
			for iteration in 0..<3
			{
				if iteration == 2
				{
					testing.expect_value(t, physics.trigger_mark_filters_dirty(&world), physics.Status.Ok);
				}
				step_status: physics.Status = physics.world_step(&world, 0.01);
				if !testing.expectf(t, step_status == .Ok, "workers=%d compound=%v iteration=%d status=%v failure_threshold=%d requests=%d narrow=%v", workers, shape_kind, iteration, step_status, tracker.fail_from, tracker.requests, sim.narrow_phase.last_stage)
				{
					return;
				}
				if iteration != 1
				{
					streamed: int = 0;
					for &w in sim.triggers.workers
					{
						if w.count > int(w.storage.length)
						{
							streamed += 1;
						}
					}
					testing.expect(t, streamed > 0);
				}
				n: int;
				required: int;
				status: physics.Status;
				n, required, status = physics.trigger_events_drain(&world, events[:pair_count-1]);
				testing.expect_value(t, status, physics.Status.Capacity_Missing);
				testing.expect_value(t, n, 0);
				testing.expect_value(t, required, pair_count);
				n, required, status = physics.trigger_events_drain(&world, events);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, n, pair_count);
				seen: [pair_count]simulation.Reference_State;
				for &event in events[:n]
				{
					testing.expect_value(t, event.kind, physics.Trigger_Event_Kind.Enter if iteration == 0 else physics.Trigger_Event_Kind.Stay);
					id: u64 = event.pair.user_a if event.pair.flags&1 != 0 else event.pair.user_b;
					if !testing.expect(t, id >= 1 && id <= pair_count)
					{
						return;
					}
					testing.expect(t, seen[id-1] == .Missing);
					seen[id-1] = .Present;
				}
				testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 0);
				for &w in sim.triggers.workers
				{
					testing.expect_value(t, w.batcher.pair_count, 0);
				}
			}
			// isolate trigger geometry from unrelated default tree-optimization warmup.
			// reusing the same immutable candidates must need no allocator request
			requests: int = tracker.requests;
			tracker.fail_from = requests+1;
			for &w in sim.triggers.workers
			{
				if w.count == 0
				{
					continue;
				}
				testing.expect_value(t, simulation.trigger_geometry(&w), physics.Status.Ok);
				testing.expect_value(t, w.batcher.pair_count, 0);
				for hit in w.hits[:w.count]
				{
					testing.expect(t, hit == .Present);
				}
			}
			testing.expect_value(t, tracker.requests, requests);
		}
	}
}

@(test)
triggers_dormant_history_does_not_touch_reserved_hash_capacity :: proc(t: ^testing.T)
{
	world: physics.World;
	d: physics.World_Description = small_world_description();
	d.gravity = {};
	d.capacity.statics = 8;
	if !testing.expect_value(t, physics.world_init(&world, d), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	shape: physics.Shape_Handle;
	shape, _ = physics.shape_add(&world, physics.sphere(1));
	testing.expect_value(t, physics.world_enable_triggers(&world, {pair_capacity=65536, candidates_per_worker=8, child_capacity=16}), physics.Status.Ok);
	refs: [3]physics.Collidable_Reference;
	for i in 0..<3
	{
		sensor: physics.Static_Handle;
		sensor, _ = physics.static_add(&world, physics.static_body(shape, physics.pose({f32(i*6), 0, 0})), .None);
		_, _ = physics.static_add(&world, physics.static_body(shape, physics.pose({f32(i*6)+1, 0, 0})), .None);
		refs[i], _ = physics.static_collidable_reference(&world, sensor);
		testing.expect_value(t, physics.trigger_set(&world, refs[i], {static_static=.Enabled, stay=.Enabled}), physics.Status.Ok);
	}
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&world);
	events: [4]physics.Trigger_Event;
	testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
	n: int;
	status: physics.Status;
	n, _, status = physics.trigger_events_drain(&world, events[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 3);
	// this index is scratch, not retained identity. a candidate-free sample must
	// neither clear nor query it. the next actual candidate pass rebuilds it
	for &slot in sim.triggers.pair_slots
	{
		slot = -1;
	}
	for iteration in 0..<2
	{
		if iteration == 1
		{
			testing.expect_value(t, physics.trigger_remove(&world, refs[1]), physics.Status.Ok);
		}
		testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
		n, _, status = physics.trigger_events_drain(&world, events[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, n, 3);
		for slot in sim.triggers.pair_slots
		{
			if !testing.expect_value(t, slot, i32(-1))
			{
				return;
			}
		}
		exits: int = 0;
		for event in events[:n]
		{
			if event.kind == .Exit
			{
				exits += 1;
				testing.expect_value(t, event.reason, physics.Trigger_Exit_Reason.Disabled);
			}
		}
		testing.expect_value(t, exits, iteration);
	}
	testing.expect_value(t, physics.trigger_mark_filters_dirty(&world), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
	n, _, status = physics.trigger_events_drain(&world, events[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 2);
	for slot in sim.triggers.pair_slots
	{
		if !testing.expect(t, slot >= 0)
		{
			return;
		}
	}
}

@(test)
triggers_stepper_pending_capacity_and_limit_validation :: proc(t: ^testing.T)
{
	s: Trigger_Test_Scene;
	if trigger_test_scene(t, &s) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	stepper: physics.Fixed_Stepper = physics.fixed_stepper(0.01, 8);
	events: [4]physics.Trigger_Event;
	result: physics.Trigger_Update_Result;
	status: physics.Status;
	result, status = physics.trigger_stepper_update(&stepper, &s.world, 0.01, nil);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, result.required, i32(1));
	testing.expect(t, result.notification_pending == .Pending);
	result, status = physics.trigger_stepper_update(&stepper, &s.world, 0, events[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.completed_steps, i32(0));
	testing.expect_value(t, result.events_written, i32(1));
	testing.expect_value(t, result.required, i32(0));
	testing.expect(t, result.notification_pending == .Ready);
	stepper.maximum_steps = 0;
	before: physics.Fixed_Stepper = stepper;
	result, status = physics.trigger_stepper_update(&stepper, &s.world, 0.01, events[:]);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, stepper, before);
	testing.expect_value(t, result.completed_steps, i32(0));
}

@(test)
triggers_real_capacity_failure_preserves_committed_history :: proc(t: ^testing.T)
{
	initial_pairs :: 512;
	for capacity_limit in ([2]Trigger_Test_Capacity_Limit{.Pairs, .Candidates})
	{
		world: physics.World;
		d: physics.World_Description = small_world_description();
		d.gravity = {};
		d.capacity.statics = 2*(initial_pairs+1);
		if !testing.expect_value(t, physics.world_init(&world, d), physics.Status.Ok)
		{
			return;
		}
		defer physics.world_destroy(&world);
		shape: physics.Shape_Handle;
		shape, _ = physics.shape_add(&world, physics.sphere(1));
		c: physics.Trigger_Configuration = physics.Trigger_Configuration{
			pair_capacity=initial_pairs+1 if capacity_limit == .Candidates else initial_pairs,
			candidates_per_worker=initial_pairs if capacity_limit == .Candidates else initial_pairs+1,
			child_capacity=64,
		};
		testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
		testing.expect_value(t, physics.world_enable_triggers(&world, c), physics.Status.Ok);
		events: []physics.Trigger_Event = make([]physics.Trigger_Event, initial_pairs+1);
		defer delete(events);
		pairs: []physics.Trigger_Pair = make([]physics.Trigger_Pair, initial_pairs+1);
		defer delete(pairs);
		for i in 0..=initial_pairs
		{
			if i == initial_pairs
			{
				if !testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok)
				{
					return;
				}
				n: int;
				st: physics.Status;
				n, _, st = physics.trigger_events_drain(&world, events);
				testing.expect_value(t, st, physics.Status.Ok);
				testing.expect_value(t, n, initial_pairs);
			}
			sensor: physics.Static_Handle;
			sensor, _ = physics.static_add(&world, physics.static_body(shape, physics.pose({f32(6*i), 0, 0})), .None);
			_, _ = physics.static_add(&world, physics.static_body(shape, physics.pose({f32(6*i)+1, 0, 0})), .None);
			reference: physics.Collidable_Reference;
			reference, _ = physics.static_collidable_reference(&world, sensor);
			testing.expect_value(t, physics.trigger_set(&world, reference, {static_static=.Enabled}), physics.Status.Ok);
		}
		testing.expect_value(t, physics.trigger_mark_filters_dirty(&world), physics.Status.Ok);
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&world);
		index: u64 = sim.step_index;
		testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Capacity_Missing);
		testing.expect_value(t, sim.step_index, index);
		count: int;
		required: int;
		status: physics.Status;
		count, required, status = physics.trigger_events_drain(&world, nil);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, 0);
		testing.expect_value(t, required, 0);
		count, _, status = physics.trigger_overlaps(&world, pairs);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, initial_pairs);
		for i in 0..<count
		{
			testing.expect_value(t, pairs[i], events[i].pair);
		}
		c.pair_capacity=initial_pairs+1;
		c.candidates_per_worker=initial_pairs+1;
		testing.expect_value(t, physics.trigger_reserve(&world, c), physics.Status.Ok);
		if !testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok)
		{
			return;
		}
		count, _, status = physics.trigger_events_drain(&world, events);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, 1);
		testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter);
		count, _, status = physics.trigger_overlaps(&world, pairs);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, initial_pairs+1);
	}
}
