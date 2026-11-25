package public_api_tests

import math "entasis:math"

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Compound_Test_Layout :: enum u8
{
	Flat,
	Nested,
}

@(test)
triggers_mixed_ownership_identity_and_mode_conflicts :: proc(t: ^testing.T)
{
	s: Trigger_Test_Scene;
	if trigger_test_scene(t, &s) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	sim: ^simulation.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	testing.expect_value(t, simulation.mixed_colliders_initialize(sim.triggers, {instance_capacity=4, part_capacity=8}), physics.Status.Ok);
	storage: ^simulation.Mixed_Collider_Storage = sim.triggers.mixed;
	info: simulation.Collider_Part_Info;
	status: physics.Status;
	info, status = simulation.mixed_colliders_part_set(storage, s.sensor_ref, 0, {role=.Trigger});
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, physics.trigger_remove(&s.world, s.sensor_ref), physics.Status.Ok);
	info, status = simulation.mixed_colliders_part_set(storage, s.sensor_ref, 1, {role=.Trigger});
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	info, status = simulation.mixed_colliders_part_set(storage, s.sensor_ref, 0, {role=.Trigger, user_id=72});
	testing.expect_value(t, status, physics.Status.Ok);
	first: simulation.Collider_Part_Info = info;
	testing.expect_value(t, physics.trigger_set(&s.world, s.sensor_ref), physics.Status.Invalid_Argument);
	info, status = simulation.mixed_colliders_part_set(storage, s.sensor_ref, 0, {role=.Solid, user_id=77});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, info.identity, first.identity);
	testing.expect_value(t, physics.static_set_pose(&s.world, s.sensor, physics.pose({10, 0, 0})), physics.Status.Ok);
	info, status = simulation.mixed_colliders_part_get(storage, s.sensor_ref, 0);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, info.identity, first.identity);
	testing.expect_value(t, simulation.mixed_colliders_part_remove(storage, s.sensor_ref, 0), physics.Status.Ok);
	info, status = simulation.mixed_colliders_part_set(storage, s.sensor_ref, 0, {role=.Trigger});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, info.identity.serial > first.identity.serial);
	testing.expect_value(t, info.identity.incarnation, first.identity.incarnation);
	shape: physics.Shape_Handle;
	shape, status = physics.shape_add(&s.world, physics.sphere(2));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.static_apply(&s.world, s.sensor, physics.static_body(shape, physics.pose()), .None), physics.Status.Ok);
	info, status = simulation.mixed_colliders_part_get(storage, s.sensor_ref, 0);
	testing.expect_value(t, status, physics.Status.Not_Found);
	info, status = simulation.mixed_colliders_part_set(storage, s.sensor_ref, 0, {role=.Trigger});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, info.identity.incarnation > first.identity.incarnation);
	testing.expect_value(t, info.identity.instance, first.identity.instance);
	testing.expect_value(t, physics.static_remove(&s.world, s.sensor, .None), physics.Status.Ok);
	info, status = simulation.mixed_colliders_part_get(storage, s.sensor_ref, 0);
	testing.expect_value(t, status, physics.Status.Not_Found);
	next: physics.Static_Handle;
	next, status = physics.static_add(&s.world, physics.static_body(s.shape, physics.pose()), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, next, s.sensor);
	info, status = simulation.mixed_colliders_part_set(storage, s.sensor_ref, 0, {role=.Trigger});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, info.identity.instance > first.identity.instance);
}

@(test)
triggers_mixed_solid_sensor_reduction :: proc(t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		s: Trigger_Test_Scene;
		if trigger_test_scene(t, &s, workers) != .Ok
		{
			return;
		}
		defer physics.world_destroy(&s.world);
		testing.expect_value(t, physics.trigger_remove(&s.world, s.sensor_ref), physics.Status.Ok);
		children: [2]physics.Compound_Child = {physics.compound_child(s.shape, physics.pose()), physics.compound_child(s.shape, physics.pose({3, 0, 0}))};
		shape: physics.Shape_Handle;
		status: physics.Status;
		shape, status = physics.shape_import_compound(&s.world, children[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, physics.static_apply(&s.world, s.sensor, physics.static_body(shape, physics.pose()), .None), physics.Status.Ok);
		sim: ^simulation.Simulation;
		sim, _ = physics.world_borrow_simulation(&s.world);
		testing.expect_value(t, simulation.mixed_colliders_initialize(sim.triggers, {instance_capacity=4, part_capacity=8}), physics.Status.Ok);
		_, status = simulation.mixed_colliders_part_set(sim.triggers.mixed, s.sensor_ref, 1, {role=.Trigger});
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({3.5, 0, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
		testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 0);
		after: physics.Body_Description;
		after, _ = physics.body_get(&s.world, s.body);
		testing.expect_value(t, after.velocity.linear, math.Vector3{});
		events: [8]physics.Trigger_Event;
		written, required: int;
		written, required, status=physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, written, 1);
		testing.expect_value(t, required, 1);
		testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Enter);
		testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({0.5, 0, 0})), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
		testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 1);
		after, _ = physics.body_get(&s.world, s.body);
		testing.expect(t, after.velocity.linear.x > 0);
		written, required, status=physics.trigger_events_drain(&s.world, events[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, written, 1);
		testing.expect_value(t, events[0].kind, physics.Trigger_Event_Kind.Exit);
	}
}

mixed_test_scene :: proc(t:^testing.T, s:^Trigger_Test_Scene, workers:i32=1, mobility:physics.Body_Mobility=.Dynamic)->physics.Status
{
	if trigger_test_scene(t, s, workers, .Legacy, mobility) != .Ok
	{
		return .Invalid_Argument;
	}
	if !testing.expect_value(t, physics.trigger_remove(&s.world, s.sensor_ref), physics.Status.Ok)
	{
		return .Invalid_Argument;
	}
	children:[2]physics.Compound_Child={physics.compound_child(s.shape, physics.pose()), physics.compound_child(s.shape, physics.pose({3, 0, 0}))};
	shape: physics.Shape_Handle;
	status: physics.Status;
	shape, status = physics.shape_import_compound(&s.world, children[:]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return .Invalid_Argument;
	}
	if !testing.expect_value(t, physics.static_apply(&s.world, s.sensor, physics.static_body(shape, physics.pose()), .None), physics.Status.Ok)
	{
		return .Invalid_Argument;
	}
	if !testing.expect_value(t, physics.collider_parts_reserve(&s.world, {instance_capacity=16, part_capacity=64,
				pair_capacity=32, observations_per_worker=128, event_subscription=.Enabled}), physics.Status.Ok)
	{
		return .Invalid_Argument;
	}
	_, status=physics.collider_part_set(&s.world, s.sensor_ref, 1, {role=.Trigger, user_id=91});
	return .Ok if testing.expect_value(t, status, physics.Status.Ok) else .Invalid_Argument;
}

@(test)
triggers_mixed_part_stream_atomic_retry_and_both_responses :: proc(t:^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		s:Trigger_Test_Scene;
		if mixed_test_scene(t, &s, workers) != .Ok
		{
			return;
		}
		defer physics.world_destroy(&s.world);
		testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({1.5, 0, 0})), physics.Status.Ok);
		if !testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok)
		{
			return;
		}
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&s.world);
		testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 1);
		body: physics.Body_State;
		body, _ = physics.body_get(&s.world, s.body);
		testing.expect(t, body.velocity.linear.x>0);
		n: int;
		required: int;
		status: physics.Status;
		n, required, status = physics.trigger_part_events_drain(&s.world, nil);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, n, 0);
		testing.expect_value(t, required, 1);
		parent:[8]physics.Trigger_Event;
		parts:[8]physics.Collider_Part_Event;
		n, _, status=physics.trigger_events_drain(&s.world, parent[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, n, 1);
		step: u64 = sim.step_index;
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Invalid_Argument);
		testing.expect_value(t, sim.step_index, step);
		testing.expect_value(t, physics.world_disable_triggers(&s.world), physics.Status.Invalid_Argument);
		// a pending event is immutable even when its originating override is removed
		testing.expect_value(t, physics.collider_part_remove(&s.world, s.sensor_ref, 1), physics.Status.Ok);
		n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, n, 1);
		testing.expect_value(t, parts[0].kind, physics.Trigger_Event_Kind.Enter);
		sensor: physics.Collider_Part_Endpoint = parts[0].pair.a;
		if sensor.reference.packed!=s.sensor_ref.packed
		{
			sensor=parts[0].pair.b;
		}
		testing.expect_value(t, sensor.child_index, i32(1));
		testing.expect_value(t, sensor.user_id, u64(91));
		testing.expect(t, sensor.serial!=0&&sensor.incarnation!=0&&sensor.instance!=0);
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
		n, _, _=physics.trigger_events_drain(&s.world, parent[:]);
		testing.expect_value(t, n, 1);
		testing.expect_value(t, parent[0].kind, physics.Trigger_Event_Kind.Exit);
		n, _, _=physics.trigger_part_events_drain(&s.world, parts[:]);
		testing.expect_value(t, n, 1);
		testing.expect_value(t, parts[0].kind, physics.Trigger_Event_Kind.Exit);
	}
}

@(test)
triggers_mixed_stepper_two_stream_backpressure :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if mixed_test_scene(t, &s, 2, .Kinematic) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({3.5, 0, 0})), physics.Status.Ok);
	stepper: physics.Fixed_Stepper = physics.fixed_stepper(0.01, 4);
	parent:[8]physics.Trigger_Event;
	parts:[8]physics.Collider_Part_Event;
	result: physics.Collider_Part_Update_Result;
	status: physics.Status;
	result, status = physics.collider_part_stepper_update(&stepper, &s.world, 0.02, parent[:], nil);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, result.completed_steps, i32(1));
	testing.expect_value(t, result.events_written, i32(0));
	testing.expect_value(t, result.part_required, i32(1));
	testing.expect(t, .Part in result.pending);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	testing.expect_value(t, sim.step_index, u64(1));
	result, status=physics.collider_part_stepper_update(&stepper, &s.world, 0, parent[:], parts[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.completed_steps, i32(1));
	testing.expect_value(t, result.events_written, i32(1));
	testing.expect_value(t, result.part_events_written, i32(1));
	testing.expect_value(t, result.required, i32(0));
	testing.expect_value(t, result.part_required, i32(0));
	testing.expect_value(t, sim.step_index, u64(2));
	testing.expect_value(t, stepper.accumulator, f32(0));
	testing.expect_value(t, parts[0].step, parent[0].step);
}

@(test)
triggers_mixed_part_lifetimes_and_dormant_history :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if mixed_test_scene(t, &s) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	testing.expect_value(t, physics.body_remove(&s.world, s.body), physics.Status.Ok);
	other: physics.Static_Handle;
	status: physics.Status;
	other, status = physics.static_add(&s.world, physics.static_body(s.shape, physics.pose({3.5, 0, 0})), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	_, status=physics.collider_part_set(&s.world, s.sensor_ref, 1, {role=.Trigger, user_id=13, options={.Static_Static}});
	testing.expect_value(t, status, physics.Status.Ok);
	parent:[8]physics.Trigger_Event;
	parts:[8]physics.Collider_Part_Event;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	_, _, _=physics.trigger_events_drain(&s.world, parent[:]);
	n:int;
	n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, status, physics.Status.Ok);
	old: physics.Collider_Part_Pair = parts[0].pair;
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	for index in 0..<int(sim.triggers.mixed.pair_slots.length)
	{
		sim.triggers.mixed.pair_slots.memory[index]=i32(0x55aa);
	}
	for _ in 0..<3
	{
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
		_, _, _=physics.trigger_events_drain(&s.world, parent[:]);
		n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
		testing.expect_value(t, n, 0);
		testing.expect_value(t, status, physics.Status.Ok);
	}
	for index in 0..<int(sim.triggers.mixed.pair_slots.length)
	{
		testing.expect_value(t, sim.triggers.mixed.pair_slots.memory[index], i32(0x55aa));
	}
	testing.expect_value(t, physics.static_remove(&s.world, other, .None), physics.Status.Ok);
	replacement: physics.Static_Handle;
	replacement, status=physics.static_add(&s.world, physics.static_body(s.shape, physics.pose({3.5, 0, 0})), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, replacement, other);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	_, _, _=physics.trigger_events_drain(&s.world, parent[:]);
	n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, n, 2);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, parts[0].kind, physics.Trigger_Event_Kind.Exit);
	testing.expect_value(t, parts[0].pair, old);
	testing.expect_value(t, parts[0].reason, physics.Trigger_Exit_Reason.Removed);
	testing.expect_value(t, parts[1].kind, physics.Trigger_Event_Kind.Enter);
	testing.expect_value(t, physics.trigger_reset_history(&s.world), physics.Status.Ok);
	overlaps:[8]physics.Collider_Part_Pair;
	n, _, status=physics.trigger_part_overlaps(&s.world, overlaps[:]);
	testing.expect_value(t, n, 0);
	testing.expect_value(t, status, physics.Status.Ok);
}

@(test)
triggers_mixed_static_mutation_wakes_only_solid_bounds :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if mixed_test_scene(t, &s) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({7, 0, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.bodies_sleep_group(&s.world, []physics.Body_Handle{s.body}), physics.Status.Ok);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	location: simulation.Body_Memory_Location;
	location, _ = simulation.bodies_resolve(&sim.bodies, s.body);
	testing.expect(t, location.set_index>0);
	// at x=3 the solid child spans [2,4], sensor spans [5,7]. only the sensor reaches the sleeper
	testing.expect_value(t, physics.static_set_pose(&s.world, s.sensor, physics.pose({3, 0, 0})), physics.Status.Ok);
	location, _=simulation.bodies_resolve(&sim.bodies, s.body);
	testing.expect(t, location.set_index>0);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	parent:[8]physics.Trigger_Event;
	parts:[8]physics.Collider_Part_Event;
	n: int;
	status: physics.Status;
	n, _, status = physics.trigger_events_drain(&s.world, parent[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	location, _=simulation.bodies_resolve(&sim.bodies, s.body);
	testing.expect(t, location.set_index>0);
	// moving the solid child into the actor now must awaken its island
	testing.expect_value(t, physics.static_set_pose(&s.world, s.sensor, physics.pose({7, 0, 0})), physics.Status.Ok);
	location, _=simulation.bodies_resolve(&sim.bodies, s.body);
	testing.expect_value(t, location.set_index, i32(0));

	// an ordinary solid static must also ignore the sleeping body's sensor side
	reversed: Trigger_Test_Scene;
	if trigger_test_scene(t, &reversed) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&reversed.world);
	testing.expect_value(t, physics.trigger_remove(&reversed.world, reversed.sensor_ref), physics.Status.Ok);
	testing.expect_value(t, physics.collider_parts_reserve(&reversed.world,
		{instance_capacity=4, part_capacity=8, pair_capacity=4, observations_per_worker=8, event_subscription=.Enabled}), physics.Status.Ok);
	children: [2]physics.Compound_Child = {
		physics.compound_child(reversed.shape, physics.pose()),
		physics.compound_child(reversed.shape, physics.pose({3, 0, 0})),
	};
	compound: physics.Shape_Handle;
	compound, status = physics.shape_import_compound(&reversed.world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_inertia(physics.sphere(1), 1);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.body_apply(&reversed.world, reversed.body,
		physics.body_dynamic(compound, inertia, physics.pose(), {}, physics.body_activity(-1, 255))), physics.Status.Ok);
	_, status = physics.collider_part_set(&reversed.world, reversed.body_ref, 1, {role=.Trigger});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.static_set_pose(&reversed.world, reversed.sensor, physics.pose({3, 0, 0}), .None), physics.Status.Ok);
	testing.expect_value(t, physics.bodies_sleep_group(&reversed.world, []physics.Body_Handle{reversed.body}), physics.Status.Ok);
	reversed_sim: ^physics.Simulation;
	reversed_sim, _ = physics.world_borrow_simulation(&reversed.world);
	testing.expect_value(t, physics.static_set_pose(&reversed.world, reversed.sensor, physics.pose({4, 0, 0})), physics.Status.Ok);
	location, _ = simulation.bodies_resolve(&reversed_sim.bodies, reversed.body);
	testing.expect(t, location.set_index > 0);
	testing.expect_value(t, physics.static_remove(&reversed.world, reversed.sensor), physics.Status.Ok);
	location, _ = simulation.bodies_resolve(&reversed_sim.bodies, reversed.body);
	testing.expect(t, location.set_index > 0);
	reversed.sensor, status = physics.static_add(&reversed.world, physics.static_body(reversed.shape, physics.pose({4, 0, 0})), .None);
	testing.expect_value(t, status, physics.Status.Ok);

	// explicit no-awakening and a rejecting filter remain authoritative
	testing.expect_value(t, physics.static_set_pose(&reversed.world, reversed.sensor, physics.pose(), .None), physics.Status.Ok);
	location, _ = simulation.bodies_resolve(&reversed_sim.bodies, reversed.body);
	testing.expect(t, location.set_index > 0);
	filter_calls: int;
	testing.expect_value(t, physics.static_apply_filtered(&reversed.world, reversed.sensor,
		physics.static_body(reversed.shape, physics.pose()),
		proc "contextless" (user: rawptr, body: physics.Body_Handle) -> physics.Collision_Testing_State
		{
			(^int)(user)^ += 1;
			return .Reject;
		}, &filter_calls), physics.Status.Ok);
	testing.expect_value(t, filter_calls, 1);
	location, _ = simulation.bodies_resolve(&reversed_sim.bodies, reversed.body);
	testing.expect(t, location.set_index > 0);
	testing.expect_value(t, physics.static_set_pose(&reversed.world, reversed.sensor, physics.pose()), physics.Status.Ok);
	location, _ = simulation.bodies_resolve(&reversed_sim.bodies, reversed.body);
	testing.expect_value(t, location.set_index, i32(0));
	testing.expect_value(t, physics.bodies_sleep_group(&reversed.world, []physics.Body_Handle{reversed.body}), physics.Status.Ok);
	testing.expect_value(t, physics.static_remove(&reversed.world, reversed.sensor), physics.Status.Ok);
	location, _ = simulation.bodies_resolve(&reversed_sim.bodies, reversed.body);
	testing.expect_value(t, location.set_index, i32(0));

}

@(test)
triggers_mixed_reservation_failure_and_warmed_ownership :: proc(t:^testing.T)
{
	for fail in 0..<24
	{
		tracker:allocation_test_tracker;
		world:physics.World;
		d: physics.World_Description = small_world_description();
		d.gravity={};
		d.damping={};
		d.threading.worker_count=2;
		d.allocator=allocation_test_allocator(&tracker);
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, d, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
		testing.expect_value(t, physics.world_enable_triggers(&world, {pair_capacity=8, candidates_per_worker=16, child_capacity=64}), physics.Status.Ok);
		worker_requests: int;
		if fail == 0
		{
			before: int = tracker.requests;
			testing.expect_value(t, physics.trigger_reserve(&world, {pair_capacity=8, candidates_per_worker=256, child_capacity=64}), physics.Status.Ok);
			worker_requests = tracker.requests-before;
		}

		if fail>0
		{
			tracker.fail_from=tracker.requests+fail;
		}
		status: physics.Status = physics.collider_parts_reserve(&world, {instance_capacity=8, part_capacity=16, pair_capacity=8, observations_per_worker=32, event_subscription=.Enabled});
		if status==.Ok
		{
			tracker.fail_from=0;
			shape: physics.Shape_Handle;
			ss: physics.Status;
			shape, ss = physics.shape_add(&world, physics.sphere(1));
			testing.expect_value(t, ss, physics.Status.Ok);
			a: physics.Static_Handle;
			as: physics.Status;
			a, as = physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
			testing.expect_value(t, as, physics.Status.Ok);
			bs: physics.Status;
			_, bs = physics.static_add(&world, physics.static_body(shape, physics.pose({1, 0, 0})), .None);
			testing.expect_value(t, bs, physics.Status.Ok);
			reference: simulation.Collidable_Reference;
			reference, _ = simulation.collidable_reference_static(a);
			_, status=physics.collider_part_set(&world, reference, 0, {role=.Trigger, options={.Static_Static, .Stay}});
			testing.expect_value(t, status, physics.Status.Ok);
			parent_sensor: physics.Static_Handle;
			parent_sensor, _ = physics.static_add(&world, physics.static_body(shape, physics.pose({10, 0, 0})), .None);
			_, _ = physics.static_add(&world, physics.static_body(shape, physics.pose({11, 0, 0})), .None);
			parent_reference: physics.Collidable_Reference;
			parent_reference, _ = physics.static_collidable_reference(&world, parent_sensor);
			testing.expect_value(t, physics.trigger_set(&world, parent_reference, {static_static=.Enabled}), physics.Status.Ok);
			testing.expect_value(t, physics.trigger_reserve(&world, {pair_capacity=8, candidates_per_worker=16, child_capacity=64}), physics.Status.Ok);
			parent:[8]physics.Trigger_Event;
			parts:[8]physics.Collider_Part_Event;
			for _ in 0..<3
			{
				testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
				_, _, _=physics.trigger_events_drain(&world, parent[:]);
				_, _, _=physics.trigger_part_events_drain(&world, parts[:]);
			}
			requests: int = tracker.requests;
			tracker.fail_from=requests+1;
			for _ in 0..<20
			{
				testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
				_, _, _=physics.trigger_events_drain(&world, parent[:]);
				_, _, _=physics.trigger_part_events_drain(&world, parts[:]);
			}
			testing.expect_value(t, tracker.requests, requests);
			if fail == 0
			{
				sim: ^physics.Simulation;
				sim, _ = physics.world_borrow_simulation(&world);
				parent_count: int = sim.triggers.previous_count;
				part_count: int = sim.triggers.mixed.previous_count;
				testing.expect(t, parent_count > 0 && part_count > 0);
				parent_first: physics.Trigger_Pair = sim.triggers.previous[0];
				part_first: simulation.Collider_Part_Pair = sim.triggers.mixed.previous.memory[0];
				index: u64 = sim.step_index;
				// both reservations construct fresh workers with the same capped 256-pair scratch
				tracker.fail_from = tracker.requests+worker_requests+1;
				status = physics.trigger_reserve(&world, {pair_capacity=8, candidates_per_worker=1048576, child_capacity=64});
				testing.expect_value(t, status, physics.Status.Capacity_Missing);
				testing.expect_value(t, len(sim.triggers.workers[0].candidates), 1048576);
				testing.expect(t, int(sim.triggers.mixed.workers.memory[0].roles.length) < len(sim.triggers.workers[0].candidates));
				testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Capacity_Missing);
				testing.expect_value(t, sim.step_index, index);
				testing.expect_value(t, sim.triggers.previous_count, parent_count);
				testing.expect_value(t, sim.triggers.previous[0], parent_first);
				testing.expect_value(t, sim.triggers.mixed.previous_count, part_count);
				testing.expect_value(t, sim.triggers.mixed.previous.memory[0], part_first);
				tracker.fail_from = 0;
				testing.expect_value(t, physics.trigger_reserve(&world, {pair_capacity=8, candidates_per_worker=1048576, child_capacity=64}), physics.Status.Ok);
				requests = tracker.requests;
				testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok);
				testing.expect_value(t, tracker.requests, requests);
			}

		}
		else
		{
			testing.expect_value(t, status, physics.Status.Capacity_Missing);
			sim: ^physics.Simulation;
			sim, _ = physics.world_borrow_simulation(&world);
			testing.expect(t, sim.triggers.mixed==nil);
		}
		tracker.fail_from=tracker.requests+1;
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		allocation_test_empty(t, &tracker);
	}
}

@(test)
triggers_mixed_filters_custom_routes_and_failed_sample :: proc(t: ^testing.T)
{
	triggers_test_filters_custom_routes_and_failed_sample(t, .Flat);
}

triggers_test_filters_custom_routes_and_failed_sample :: proc(t: ^testing.T, layout: Compound_Test_Layout)
{
	s:Trigger_Test_Scene;
	if mixed_test_scene(t, &s, 2, .Kinematic) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	if layout == .Nested
	{
		inner: physics.Shape_Handle;
		inner_status: physics.Status;
		inner, inner_status = physics.shape_import_compound(&s.world, []physics.Compound_Child{physics.compound_child(s.shape, physics.pose())});
		testing.expect_value(t, inner_status, physics.Status.Ok);
		outer: physics.Shape_Handle;
		outer_status: physics.Status;
		outer, outer_status = physics.shape_import_compound(&s.world, []physics.Compound_Child{
			physics.compound_child(inner, physics.pose()), physics.compound_child(inner, physics.pose({3, 0, 0})),
		});
		testing.expect_value(t, outer_status, physics.Status.Ok);
		testing.expect_value(t, physics.static_apply(&s.world, s.sensor, physics.static_body(outer, physics.pose()), .None), physics.Status.Ok);
		bind_status: physics.Status;
		_, bind_status = physics.collider_part_set(&s.world, s.sensor_ref, 1, {role=.Trigger});
		testing.expect_value(t, bind_status, physics.Status.Ok);
	}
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
	testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({3.5, 0, 0})), physics.Status.Ok);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	// register the pre-existing compound traversal for the selected native type
	_, st=physics.collision_task_register(&s.world, physics.collision_task_compound(type_id, physics.SHAPE_TYPE_COMPOUND, 16, .Convex_Compound, {.Subtask_Generator, .Child_Order}));
	if !testing.expect_value(t, st, physics.Status.Ok)
	{
		return;
	}
	parent:[8]physics.Trigger_Event;
	parts:[8]physics.Collider_Part_Event;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	_, _, _=physics.trigger_events_drain(&s.world, parent[:]);
	n: int;
	status: physics.Status;
	n, _, status = physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	committed: physics.Collider_Part_Pair = parts[0].pair;
	policy: Trigger_Filter_Test = Trigger_Filter_Test{allow=.Allow, child=.Reject};
	saved: simulation.Narrow_Phase_Callbacks = sim.narrow_phase.callbacks;
	defer sim.narrow_phase.callbacks=saved;
	sim.narrow_phase.callbacks={user_context=&policy, allow=trigger_test_allow, allow_child=trigger_test_allow_child, configure=trigger_test_configure};
	testing.expect_value(t, physics.trigger_mark_filters_dirty(&s.world), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	_, _, _=physics.trigger_events_drain(&s.world, parent[:]);
	n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, parts[0].reason, physics.Trigger_Exit_Reason.Filter_Changed);
	policy.child=.Allow;
	custom_step: Trigger_Custom_Step = Trigger_Custom_Step{mode=2};
	saved_step: simulation.Timestepper = sim.timestepper;
	defer sim.timestepper=saved_step;
	sim.timestepper={user_context=&custom_step, step=trigger_test_step};
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Invalid_Description);
	n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 0);
	custom_step.mode=3;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	_, _, _=physics.trigger_events_drain(&s.world, parent[:]);
	n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, parts[0].pair.a.serial, committed.a.serial);
	testing.expect_value(t, parts[0].pair.b.serial, committed.b.serial);
	testing.expect_value(t, policy.configured, 0);
}

@(test)
triggers_mixed_shared_geometry_is_instance_owned :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if mixed_test_scene(t, &s, 2) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	sensor: physics.Static_State;
	sensor, _ = physics.static_get(&s.world, s.sensor);
	sensor.pose=physics.pose({20, 0, 0});
	other: physics.Static_Handle;
	st: physics.Status;
	other, st = physics.static_add(&s.world, sensor, .None);
	testing.expect_value(t, st, physics.Status.Ok);
	body: physics.Body_State;
	body, _ = physics.body_get(&s.world, s.body);
	body.pose=physics.pose({23.5, 0, 0});
	visitor: physics.Body_Handle;
	bs: physics.Status;
	visitor, bs = physics.body_add(&s.world, body);
	testing.expect_value(t, bs, physics.Status.Ok);
	testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({3.5, 0, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 1);
	a: physics.Body_State;
	a, _ = physics.body_get(&s.world, s.body);
	b: physics.Body_State;
	b, _ = physics.body_get(&s.world, visitor);
	testing.expect_value(t, a.velocity.linear, math.Vector3{});
	testing.expect(t, b.velocity.linear.x>0);
	other_reference: physics.Collidable_Reference;
	other_reference, _ = physics.static_collidable_reference(&s.world, other);
	status: physics.Status;
	_, status = physics.collider_part_get(&s.world, other_reference, 1);
	testing.expect_value(t, status, physics.Status.Not_Found);
	parent:[4]physics.Trigger_Event;
	parts:[4]physics.Collider_Part_Event;
	n:int;
	n, _, status=physics.trigger_events_drain(&s.world, parent[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, status, physics.Status.Ok);
	n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, n, 1);
	testing.expect_value(t, status, physics.Status.Ok);
}

@(test)
triggers_mixed_dense_chunks_and_part_capacity_retry :: proc(t: ^testing.T)
{
	triggers_test_dense_chunks_and_part_capacity_retry(t, .Flat);
}

triggers_test_dense_chunks_and_part_capacity_retry :: proc(t: ^testing.T, layout: Compound_Test_Layout)
{
	pair_count :: 1025;
	for workers in ([3]i32{1, 2, 4})
	{
		world:physics.World;
		d: physics.World_Description = small_world_description();
		d.gravity={};
		d.threading.worker_count=workers;
		d.capacity.statics=2*pair_count;
		if !testing.expect_value(t, physics.world_init(&world, d), physics.Status.Ok)
		{
			return;
		}
		defer physics.world_destroy(&world);
		shape: physics.Shape_Handle;
		st: physics.Status;
		shape, st = physics.shape_add(&world, physics.sphere(1));
		testing.expect_value(t, st, physics.Status.Ok);
		child: physics.Shape_Handle = shape;
		if layout == .Nested
		{
			child, st = physics.shape_import_compound(&world, []physics.Compound_Child{physics.compound_child(shape, physics.pose())});
			testing.expect_value(t, st, physics.Status.Ok);
		}
		compound: physics.Shape_Handle;
		cs: physics.Status;
		compound, cs = physics.shape_import_compound(&world, []physics.Compound_Child{
			physics.compound_child(child, physics.pose()), physics.compound_child(child, physics.pose({3, 0, 0})),
		});
		testing.expect_value(t, cs, physics.Status.Ok);
		testing.expect_value(t, physics.world_enable_triggers(&world, {pair_capacity=pair_count, candidates_per_worker=2*pair_count, child_capacity=4096}), physics.Status.Ok);
		configuration: physics.Collider_Part_Configuration = physics.Collider_Part_Configuration{instance_capacity=2*pair_count, part_capacity=2*pair_count, pair_capacity=pair_count-1, observations_per_worker=2*pair_count, event_subscription=.Enabled};
		testing.expect_value(t, physics.collider_parts_reserve(&world, configuration), physics.Status.Ok);
		for index in 0..<pair_count
		{
			a: physics.Static_Handle;
			as: physics.Status;
			a, as = physics.static_add(&world, physics.static_body(compound, physics.pose({f32(index*8), 0, 0})), .None);
			testing.expect_value(t, as, physics.Status.Ok);
			bs: physics.Status;
			_, bs = physics.static_add(&world, physics.static_body(shape, physics.pose({f32(index*8)+3.5, 0, 0})), .None);
			testing.expect_value(t, bs, physics.Status.Ok);
			reference: physics.Collidable_Reference;
			reference, _ = physics.static_collidable_reference(&world, a);
			status: physics.Status;
			_, status = physics.collider_part_set(&world, reference, 1, {role=.Trigger, user_id=u64(index+1), options={.Static_Static, .Stay}});
			testing.expect_value(t, status, physics.Status.Ok);
		}
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&world);
		testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Capacity_Missing);
		testing.expect_value(t, sim.step_index, u64(0));
		testing.expect_value(t, sim.triggers.event_count, 0);
		testing.expect_value(t, sim.triggers.mixed.event_count, 0);
		testing.expect_value(t, sim.triggers.previous_count, 0);
		testing.expect_value(t, sim.triggers.mixed.previous_count, 0);
		configuration.pair_capacity=pair_count;
		testing.expect_value(t, physics.collider_parts_reserve(&world, configuration), physics.Status.Ok);
		parent: []physics.Trigger_Event = make([]physics.Trigger_Event, pair_count);
		defer delete(parent);
		parts: []physics.Collider_Part_Event = make([]physics.Collider_Part_Event, pair_count);
		defer delete(parts);
		for iteration in 0..<3
		{
			if iteration==2
			{
				testing.expect_value(t, physics.trigger_mark_filters_dirty(&world), physics.Status.Ok);
			}
			if !testing.expect_value(t, physics.world_step(&world, 0.01), physics.Status.Ok)
			{
				return;
			}
			n: int;
			required: int;
			status: physics.Status;
			n, required, status = physics.trigger_events_drain(&world, parent);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, n, pair_count);
			testing.expect_value(t, required, pair_count);
			n, required, status=physics.trigger_part_events_drain(&world, parts[:pair_count-1]);
			testing.expect_value(t, status, physics.Status.Capacity_Missing);
			testing.expect_value(t, n, 0);
			testing.expect_value(t, required, pair_count);
			n, required, status=physics.trigger_part_events_drain(&world, parts);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, n, pair_count);
			for &event in parts
			{
				testing.expect_value(t, event.kind, physics.Trigger_Event_Kind.Enter if iteration==0 else physics.Trigger_Event_Kind.Stay);
			}
			testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 0);
		}
	}
}

@(test)
triggers_mixed_static_options_are_per_part :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if mixed_test_scene(t, &s) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	testing.expect_value(t, physics.body_remove(&s.world, s.body), physics.Status.Ok);
	// only the far child opts into static/static. the nearer sensor must not inherit it
	st: physics.Status;
	_, st = physics.collider_part_set(&s.world, s.sensor_ref, 0, {role=.Trigger});
	testing.expect_value(t, st, physics.Status.Ok);
	_, st=physics.collider_part_set(&s.world, s.sensor_ref, 1, {role=.Trigger, options={.Static_Static}});
	testing.expect_value(t, st, physics.Status.Ok);
	visitor: physics.Static_Handle;
	vs: physics.Status;
	visitor, vs = physics.static_add(&s.world, physics.static_body(s.shape, physics.pose({0.5, 0, 0})), .None);
	testing.expect_value(t, vs, physics.Status.Ok);
	parent:[4]physics.Trigger_Event;
	parts:[4]physics.Collider_Part_Event;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n: int;
	status: physics.Status;
	n, _, status = physics.trigger_events_drain(&s.world, parent[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 0);
	n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 0);
	testing.expect_value(t, physics.static_set_pose(&s.world, visitor, physics.pose({3.5, 0, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	n, _, status=physics.trigger_events_drain(&s.world, parent[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	n, _, status=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, n, 1);
	testing.expect(t, parts[0].pair.a.child_index==1 || parts[0].pair.b.child_index==1);
}

@(test)
triggers_mixed_mesh_surface_parts_follow_reduced_contacts :: proc(t:^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		s:Trigger_Test_Scene;
		if trigger_test_scene(t, &s, workers, .All_Owned, .Kinematic) != .Ok
		{
			return;
		}
		defer physics.world_destroy(&s.world);
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&s.world);
		triangles: [2]simulation.Triangle = [2]simulation.Triangle{{{-4, 0, -4}, {-4, 0, 4}, {4, 0, 4}}, {{-4, 0, -4}, {4, 0, 4}, {4, 0, -4}}};
		mesh:simulation.Mesh;
		testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], 2, {1, 1, 1}, sim.pool), physics.Status.Ok);
		shape: physics.Shape_Handle;
		st: physics.Status;
		shape, st = physics.shape_import_mesh(&s.world, &mesh);
		testing.expect_value(t, st, physics.Status.Ok);
		testing.expect_value(t, simulation.mesh_dispose(&mesh, sim.pool), physics.Status.Ok);
		testing.expect_value(t, physics.trigger_remove(&s.world, s.sensor_ref), physics.Status.Ok);
		testing.expect_value(t, physics.static_apply(&s.world, s.sensor, physics.static_body(shape, physics.pose()), .None), physics.Status.Ok);
		testing.expect_value(t, physics.collider_parts_reserve(&s.world, {instance_capacity=8, part_capacity=16, pair_capacity=16, observations_per_worker=64, event_subscription=.Enabled}), physics.Status.Ok);
		_, st=physics.collider_part_set(&s.world, s.sensor_ref, 0, {role=.Trigger, options={.Stay}, user_id=81});
		testing.expect_value(t, st, physics.Status.Ok);
		parent:[8]physics.Trigger_Event;
		parts:[8]physics.Collider_Part_Event;
		for pos in ([5]math.Vector3{{0, -0.5, 0}, {1, -0.5, 0}, {3.9, -0.5, 0}, {8, -0.5, 0}, {0, -0.5, 0}})
		{
			testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose(pos)), physics.Status.Ok);
			if !testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok)
			{
				return;
			}
			n: int;
			status: physics.Status;
			n, _, status = physics.trigger_events_drain(&s.world, parent[:]);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, n, 1);
			m: int;
			status2: physics.Status;
			m, _, status2 = physics.trigger_part_events_drain(&s.world, parts[:]);
			testing.expect_value(t, status2, physics.Status.Ok);
			testing.expect_value(t, m, n);
			if n>0 && m>0
			{
				testing.expect_value(t, parts[0].kind, parent[0].kind);
				testing.expect_value(t, parts[0].pair.a.child_index, i32(0));
				testing.expect_value(t, parts[0].pair.b.child_index, i32(0));
			}
			testing.expect_value(t, sim.narrow_phase.pair_cache.mapping.count, 0);
		}
	}
}

@(test)
triggers_mixed_big_compound_missing_child_route_preserves_history :: proc(t: ^testing.T)
{
	triggers_test_missing_child_route_preserves_history(t, .Flat);
}

triggers_test_missing_child_route_preserves_history :: proc(t: ^testing.T, layout: Compound_Test_Layout)
{
	s:Trigger_Test_Scene;
	if mixed_test_scene(t, &s, 2) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	child: physics.Shape_Handle = s.shape;
	big: physics.Shape_Handle;
	status: physics.Status;
	if layout == .Nested
	{
		child, status = physics.shape_import_compound(&s.world, []physics.Compound_Child{physics.compound_child(s.shape, physics.pose())});
		testing.expect_value(t, status, physics.Status.Ok);
	}
	big, status = physics.shape_import_big_compound(&s.world, []physics.Compound_Child{
		physics.compound_child(child, physics.pose()), physics.compound_child(child, physics.pose({3, 0, 0})),
	});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.static_apply(&s.world, s.sensor, physics.static_body(big, physics.pose()), .None), physics.Status.Ok);
	_, status=physics.collider_part_set(&s.world, s.sensor_ref, 1, {role=.Trigger});
	testing.expect_value(t, status, physics.Status.Ok);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	route_index: int = simulation.collision_task_matrix_index(int(physics.SHAPE_TYPE_SPHERE), int(physics.SHAPE_TYPE_SPHERE));
	saved: simulation.Collision_Task_Reference = sim.collision_tasks.routes[route_index];
	defer sim.collision_tasks.routes[route_index]=saved;
	parent:[8]physics.Trigger_Event;
	parts:[8]physics.Collider_Part_Event;
	for x in ([2]f32{3.5, 0.5})
	{
		testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({x, 0, 0})), physics.Status.Ok);
		step: u64 = sim.step_index;
		retained: int = sim.triggers.previous_count;
		part_retained: int = sim.triggers.mixed.previous_count;
		sim.collision_tasks.routes[route_index].task_id=-1;
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Not_Found);
		testing.expect_value(t, sim.step_index, step);
		testing.expect_value(t, sim.triggers.previous_count, retained);
		testing.expect_value(t, sim.triggers.mixed.previous_count, part_retained);
		sim.collision_tasks.routes[route_index]=saved;
		testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
		n: int;
		drain: physics.Status;
		n, _, drain = physics.trigger_events_drain(&s.world, parent[:]);
		testing.expect_value(t, drain, physics.Status.Ok);
		testing.expect_value(t, n, 1);
		m: int;
		part_drain: physics.Status;
		m, _, part_drain = physics.trigger_part_events_drain(&s.world, parts[:]);
		testing.expect_value(t, part_drain, physics.Status.Ok);
		testing.expect_value(t, m, 1);
		if n==1 && m==1
		{
			testing.expect_value(t, parent[0].kind, physics.Trigger_Event_Kind.Enter if x>3 else physics.Trigger_Event_Kind.Exit);
			testing.expect_value(t, parts[0].kind, parent[0].kind);
		}
	}
}

@(test)
triggers_mixed_last_sensor_returns_to_solid_workers :: proc(t:^testing.T)
{
	s:Trigger_Test_Scene;
	if mixed_test_scene(t, &s) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	sim: ^physics.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({3.5, 0, 0})), physics.Status.Ok);
	parent:[8]physics.Trigger_Event;
	parts:[8]physics.Collider_Part_Event;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	_, _, _=physics.trigger_events_drain(&s.world, parent[:]);
	_, _, _=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect_value(t, sim.triggers.mixed.trigger_count, 1);
	testing.expect_value(t, physics.collider_part_remove(&s.world, s.sensor_ref, 1), physics.Status.Ok);
	testing.expect_value(t, sim.triggers.mixed.trigger_count, 0);
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	_, _, _=physics.trigger_events_drain(&s.world, parent[:]);
	_, _, _=physics.trigger_part_events_drain(&s.world, parts[:]);
	testing.expect(t, sim.triggers.mixed.parts.count>0);
	// retained visitor lifetime is not a sensor
	sim.triggers.workers[0].status=.Not_Found;
	testing.expect_value(t, physics.world_step(&s.world, 0.01), physics.Status.Ok);
	testing.expect_value(t, sim.triggers.workers[0].status, physics.Status.Not_Found);
	// no trigger worker touched it
	st: physics.Status;
	_, st = physics.collider_part_set(&s.world, s.sensor_ref, 1, {role=.Trigger});
	testing.expect_value(t, st, physics.Status.Ok);
	testing.expect_value(t, sim.triggers.mixed.trigger_count, 1);
	testing.expect_value(t, physics.static_remove(&s.world, s.sensor, .None), physics.Status.Ok);
	testing.expect_value(t, sim.triggers.mixed.trigger_count, 0);
}

@(test)
triggers_mixed_contact_stepper_three_stream_retry :: proc(t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		s: Trigger_Test_Scene;
		if mixed_test_scene(t, &s, workers) != .Ok
		{
			return;
		}
		defer physics.world_destroy(&s.world);
		testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({1.5, 0, 0})), physics.Status.Ok);
		settings_status: physics.Status;
		_, settings_status = physics.collider_part_set(&s.world, s.sensor_ref, 1, {role=.Trigger, options={.Stay}});
		testing.expect_value(t, settings_status, physics.Status.Ok);
		tracker: physics.Contact_Tracker;
		testing.expect_value(t, physics.contact_tracker_init(&tracker, 8), physics.Status.Ok);
		defer physics.contact_tracker_destroy(&tracker);
		testing.expect_value(t, physics.contact_tracker_bind(&tracker, &s.world), physics.Status.Ok);
		stepper: physics.Fixed_Stepper = physics.fixed_stepper(1.0/64, 4);
		parent: [8]physics.Trigger_Event;
		parts: [8]physics.Collider_Part_Event;
		contacts: [8]physics.Contact_Event;
		sim: ^physics.Simulation;
		sim, _ = physics.world_borrow_simulation(&s.world);
		result: physics.Collider_Part_Contact_Update_Result;
		status: physics.Status;
		result, status = physics.collider_part_stepper_update_with_contacts(
			&stepper, &s.world, 3.0/64, parent[:], parts[:], &tracker, nil,
		);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, result.completed_steps, i32(1));
		testing.expect_value(t, result.contact_required, i32(1));
		testing.expect_value(t, result.pending, physics.Collider_Part_Pending_Streams{.Parent, .Part, .Contact});
		testing.expect_value(t, result.events_written + result.part_events_written + result.contact_events_written, i32(0));
		testing.expect_value(t, sim.step_index, u64(1));
		testing.expect_value(t, tracker.last_step_index, u64(0));
		testing.expect_value(t, stepper.accumulator, f32(2.0/64));
		for attempt in 0..<3
		{
			result, status = physics.collider_part_stepper_update_with_contacts(
				&stepper, &s.world, 0, parent[:], parts[:], &tracker, nil,
			);
			testing.expect_value(t, status, physics.Status.Capacity_Missing);
			testing.expect_value(t, result.completed_steps, i32(0));
			testing.expect_value(t, sim.step_index, u64(1));
			_ = attempt;
		}
		result, status = physics.collider_part_stepper_update_with_contacts(
			&stepper, &s.world, 0, parent[:], nil, &tracker, contacts[:],
		);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, result.contact_events_written, i32(1));
		testing.expect_value(t, result.completed_steps, i32(0));
		testing.expect_value(t, result.pending, physics.Collider_Part_Pending_Streams{.Parent, .Part});
		testing.expect_value(t, tracker.last_step_index, u64(1));
		testing.expect_value(t, contacts[0].kind, physics.Contact_Event_Kind.Begin);
		result, status = physics.collider_part_stepper_update_with_contacts(
			&stepper, &s.world, 0, parent[:], parts[:], &tracker, contacts[:],
		);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, result.completed_steps, i32(2));
		testing.expect_value(t, result.contact_events_written, i32(2));
		testing.expect_value(t, result.events_written, i32(3));
		testing.expect_value(t, result.part_events_written, i32(3));
		testing.expect_value(t, result.required + result.part_required + result.contact_required, i32(0));
		testing.expect_value(t, result.pending, physics.Collider_Part_Pending_Streams{});
		testing.expect_value(t, sim.step_index, u64(3));
		testing.expect_value(t, tracker.last_step_index, u64(3));
		testing.expect_value(t, stepper.accumulator, f32(0));
		for index in 0..<3
		{
			testing.expect_value(t, parts[index].step, u64(index + 1));
			testing.expect_value(t, parts[index].step, parent[index].step);
		}
		result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &s.world, 0, nil, nil, &tracker, nil);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, result.completed_steps + result.contact_events_written, i32(0));
	}
}

@(test)
triggers_mixed_contact_history_capacity_and_manual_drain :: proc(t: ^testing.T)
{
	s: Trigger_Test_Scene;
	if mixed_test_scene(t, &s, 2) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({1.5, 0, 0})), physics.Status.Ok);
	tracker: physics.Contact_Tracker;
	testing.expect_value(t, physics.contact_tracker_init(&tracker, 0), physics.Status.Ok);
	defer physics.contact_tracker_destroy(&tracker);
	testing.expect_value(t, physics.contact_tracker_bind(&tracker, &s.world), physics.Status.Ok);
	stepper: physics.Fixed_Stepper = physics.fixed_stepper(1.0/64, 4);
	parent: [8]physics.Trigger_Event;
	parts: [8]physics.Collider_Part_Event;
	contacts: [8]physics.Contact_Event;
	result: physics.Collider_Part_Contact_Update_Result;
	status: physics.Status;
	result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &s.world, 1.0/64, parent[:], parts[:], &tracker, contacts[:]);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	testing.expect_value(t, result.completed_steps, i32(1));
	testing.expect_value(t, result.contact_required, i32(1));
	testing.expect_value(t, tracker.last_step_index, u64(0));
	testing.expect_value(t, physics.contact_tracker_ensure_capacity(&tracker, 8), physics.Status.Ok);
	count: int;
	drain_status: physics.Status;
	count, _, drain_status = physics.contact_events_drain(&tracker, contacts[:]);
	testing.expect_value(t, drain_status, physics.Status.Ok);
	testing.expect_value(t, count, 1);
	result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &s.world, 0, parent[:], parts[:], &tracker, nil);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.contact_events_written + result.completed_steps, i32(0));
	testing.expect_value(t, result.events_written, i32(1));
	testing.expect_value(t, result.part_events_written, i32(1));
	testing.expect_value(t, result.contact_required, i32(0));
}

@(test)
triggers_mixed_contact_stepper_rejects_wrong_or_skipped_history :: proc(t: ^testing.T)
{
	s: Trigger_Test_Scene;
	other: Trigger_Test_Scene;
	if mixed_test_scene(t, &s) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	if mixed_test_scene(t, &other) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&other.world);
	tracker: physics.Contact_Tracker;
	testing.expect_value(t, physics.contact_tracker_init(&tracker, 8), physics.Status.Ok);
	defer physics.contact_tracker_destroy(&tracker);
	testing.expect_value(t, physics.contact_tracker_bind(&tracker, &other.world), physics.Status.Ok);
	stepper: physics.Fixed_Stepper = physics.fixed_stepper(1.0/64, 4);
	result: physics.Collider_Part_Contact_Update_Result;
	status: physics.Status;
	result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &s.world, 1.0/64, nil, nil, &tracker, nil);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, result.completed_steps, i32(0));
	testing.expect_value(t, stepper.accumulator, f32(0));
	testing.expect_value(t, physics.contact_tracker_unbind(&tracker), physics.Status.Ok);
	testing.expect_value(t, physics.contact_tracker_bind(&tracker, &s.world), physics.Status.Ok);
	for _ in 0..<2
	{
		testing.expect_value(t, physics.world_step(&s.world, 1.0/64), physics.Status.Ok);
		testing.expect_value(t, physics.trigger_events_discard(&s.world), physics.Status.Ok);
		testing.expect_value(t, physics.trigger_part_events_discard(&s.world), physics.Status.Ok);
	}
	result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &s.world, 1.0/64, nil, nil, &tracker, nil);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, tracker.last_step_index, u64(0));
	testing.expect_value(t, stepper.accumulator, f32(0));
}

@(test)
triggers_mixed_contact_stepper_failed_and_missing_samples :: proc(t: ^testing.T)
{
	s: Trigger_Test_Scene;
	if mixed_test_scene(t, &s, 2) != .Ok
	{
		return;
	}
	defer physics.world_destroy(&s.world);
	testing.expect_value(t, physics.body_set_pose(&s.world, s.body, physics.pose({1.5, 0, 0})), physics.Status.Ok);
	tracker: physics.Contact_Tracker;
	testing.expect_value(t, physics.contact_tracker_init(&tracker, 8), physics.Status.Ok);
	defer physics.contact_tracker_destroy(&tracker);
	testing.expect_value(t, physics.contact_tracker_bind(&tracker, &s.world), physics.Status.Ok);
	sim: ^simulation.Simulation;
	sim, _ = physics.world_borrow_simulation(&s.world);
	custom: Trigger_Custom_Step = {mode=2};
	sim.timestepper = {step=trigger_test_step, user_context=&custom};
	parents: [8]physics.Trigger_Event;
	parts: [8]physics.Collider_Part_Event;
	contacts: [8]physics.Contact_Event;
	stepper: physics.Fixed_Stepper = physics.fixed_stepper(1.0/64, 4);
	result: physics.Collider_Part_Contact_Update_Result;
	status: physics.Status;
	result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &s.world, 1.0/64, parents[:], parts[:], &tracker, contacts[:]);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, result.completed_steps + result.events_written + result.part_events_written + result.contact_events_written, i32(0));
	testing.expect_value(t, stepper.accumulator, f32(1.0/64));
	testing.expect_value(t, sim.step_index, u64(0));
	// a failed stage does not publish history. a recovered custom step may sample
	// twice, but publishes and consumes the completed time exactly once
	custom.mode = 3;
	result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &s.world, 0, parents[:], parts[:], &tracker, contacts[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.completed_steps, i32(1));
	testing.expect_value(t, result.events_written, i32(1));
	testing.expect_value(t, result.part_events_written, i32(1));
	testing.expect_value(t, result.contact_events_written, i32(1));
	testing.expect_value(t, tracker.last_step_index, u64(1));
	// the custom step reports completion without sampling. its successful time
	// is consumed, then notification failure blocks catch-up until explicit reset
	custom.mode = 1;
	result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &s.world, 2.0/64, parents[:], parts[:], &tracker, contacts[:]);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, result.completed_steps, i32(1));
	testing.expect_value(t, stepper.accumulator, f32(1.0/64));
	testing.expect_value(t, sim.step_index, u64(2));
	result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &s.world, 0, parents[:], parts[:], &tracker, contacts[:]);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, result.completed_steps, i32(0));
	testing.expect_value(t, sim.step_index, u64(2));
	testing.expect_value(t, physics.trigger_reset_history(&s.world), physics.Status.Ok);
	testing.expect_value(t, physics.contact_tracker_clear(&tracker), physics.Status.Ok);
	custom.mode = 0;
	result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &s.world, 0, parents[:], parts[:], &tracker, contacts[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, result.completed_steps, i32(1));
	testing.expect_value(t, sim.step_index, u64(3));
	testing.expect_value(t, stepper.accumulator, f32(0));
}

@(test)
triggers_mixed_contact_stepper_warmed_all_owned :: proc(t: ^testing.T)
{
	allocations: allocation_test_tracker;
	description: physics.World_Description = small_world_description();
	description.gravity = {};
	description.damping = {};
	description.threading.worker_count = 2;
	description.allocator = allocation_test_allocator(&allocations);
	world: physics.World;
	if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.world_enable_triggers(&world, {pair_capacity=8, candidates_per_worker=32, child_capacity=64}), physics.Status.Ok);
	testing.expect_value(t, physics.collider_parts_reserve(&world, {instance_capacity=8, part_capacity=16, pair_capacity=8, observations_per_worker=32, event_subscription=.Enabled}), physics.Status.Ok);
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	shape: physics.Shape_Handle;
	status: physics.Status;
	shape, status = physics.shape_add(&world, physics.sphere(1));
	testing.expect_value(t, status, physics.Status.Ok);
	children: [2]physics.Compound_Child = {physics.compound_child(shape, physics.pose()), physics.compound_child(shape, physics.pose({3, 0, 0}))};
	compound: physics.Shape_Handle;
	compound, status = physics.shape_import_compound(&world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	stat: physics.Static_Handle;
	stat, status = physics.static_add(&world, physics.static_body(compound, physics.pose()), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	reference: physics.Collidable_Reference;
	reference, status = physics.static_collidable_reference(&world, stat);
	testing.expect_value(t, status, physics.Status.Ok);
	_, status = physics.collider_part_set(&world, reference, 1, {role=.Trigger, options={.Stay}});
	testing.expect_value(t, status, physics.Status.Ok);
	mass: physics.Body_Inertia;
	mass, status = physics.shape_inertia(physics.sphere(1), 1);
	testing.expect_value(t, status, physics.Status.Ok);
	body: physics.Body_Handle;
	body, status = physics.body_add(&world, physics.body_dynamic(shape, mass, physics.pose({1.5, 0, 0}), {}, physics.body_activity(-1, 255)));
	testing.expect_value(t, status, physics.Status.Ok);
	lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(physics.pose({1.5, 0, 0}));
	lock.linear_axes = {.X, .Y, .Z};
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
	// the tracker keeps its independently selected allocator. its fixed arrays
	// are allocated at initialization, not through the world's All_Owned scope
	tracker: physics.Contact_Tracker;
	testing.expect_value(t, physics.contact_tracker_init(&tracker, 8), physics.Status.Ok);
	testing.expect_value(t, physics.contact_tracker_bind(&tracker, &world), physics.Status.Ok);
	parents: [4]physics.Trigger_Event;
	parts: [4]physics.Collider_Part_Event;
	contacts: [4]physics.Contact_Event;
	stepper: physics.Fixed_Stepper = physics.fixed_stepper(1.0/64, 4);
	result: physics.Collider_Part_Contact_Update_Result;
	for _ in 0..<8
	{
		result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &world, 1.0/64, parents[:], parts[:], &tracker, contacts[:]);
		testing.expect_value(t, status, physics.Status.Ok);
	}
	first_entries: rawptr = tracker.tables[0].entries;
	second_entries: rawptr = tracker.tables[1].entries;
	requests: int = allocations.requests;
	allocations.fail_from = requests+1;
	for iteration in 0..<100
	{
		result, status = physics.collider_part_stepper_update_with_contacts(&stepper, &world, 1.0/64, parents[:], parts[:], &tracker, contacts[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, result.completed_steps, i32(1));
		if result.events_written != 1 || result.part_events_written != 1 || result.contact_events_written != 1
		{
			state: physics.Body_State;
			state, _ = physics.body_get(&world, body);
			testing.expectf(t, false, "sample=%d position=%v velocity=%v result=%v", iteration, state.pose.position, state.velocity.linear, result);
			break;
		}
	}
	testing.expect_value(t, allocations.requests, requests);
	testing.expect_value(t, rawptr(tracker.tables[0].entries), first_entries);
	testing.expect_value(t, rawptr(tracker.tables[1].entries), second_entries);
	testing.expect_value(t, physics.contact_tracker_destroy(&tracker), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	testing.expect_value(t, allocations.requests, requests);
	allocation_test_empty(t, &allocations);
}
