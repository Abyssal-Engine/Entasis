package destruction_tests

import "core:math"
import "core:mem"
import "core:testing"
import destruction "entasis:destruction"
import physics "entasis:physics"

Contact_Test_Law_Mode :: enum u8
{
	Normal,
	Skip,
	Reject,
	Zero_Count,
	Large_Count,
	Invalid_Amount,
	Invalid_Bond,
	Stale_Target,
	Invalid_Skip,
	Invalid_Capacity,
}

Contact_Test_Law :: struct
{
	ids: [2]destruction.Instance_ID,
	users: [2]u64,
	scale: f64,
	mode: Contact_Test_Law_Mode,
	// observer-only instrumentation, never consulted to choose gameplay output
	calls: int,
	last_step: u64,
	last_event: int,
}

// deliberately simple test calibration, not a material model or production default
// sum only per-contact normal impulses, weighted to expose accidental use of a
// manifold summary or friction impulses. route both explicitly identified sides
contact_test_law :: proc "contextless" (
	user: rawptr, sample: destruction.Contact_Damage_Sample, output: []destruction.Damage_Command,
) -> destruction.Contact_Damage_Law_Result
{
	state: ^Contact_Test_Law = (^Contact_Test_Law)(user);
	state.calls += 1;
	state.last_step = sample.step_index;
	state.last_event = sample.event_index;
	#partial switch state.mode
	{
		case .Skip: return {};
		case .Reject: return {status=.Rejected};
		case .Zero_Count: return {status=.Emit};
		case .Large_Count: return {status=.Emit, count=len(output) + 1};
		case .Invalid_Skip: return {status=.Skip, count=1};
		case .Invalid_Capacity: return {status=.Capacity_Missing, count=len(output)};
		case:
	}
	value: f64 = 0;
	for index: int = 0; index < int(sample.event.contact_data.contact_count); index += 1
	{
		value += f64(sample.event.contact_data.contacts[index].normal_impulse) * f64(index + 1);
	}
	amount: f32 = f32(value * state.scale);
	if amount == 0
	{
		return {};
	}
	count: int = 0;
	selected: [2]int;
	if .User_A_Available in sample.event.flags && sample.event.user_a == state.users[0]
	{
		selected[count] = 0;
		count += 1;
	}
	if .User_B_Available in sample.event.flags && sample.event.user_b == state.users[1]
	{
		selected[count] = 1;
		count += 1;
	}
	if count == 0
	{
		return {};
	}
	if len(output) < count
	{
		return {status=.Capacity_Missing, count=count};
	}
	for index: int = 0; index < count; index += 1
	{
		output[index] = {instance=state.ids[selected[index]], bond=0, sequence=max(u64), amount=amount};
	}
	#partial switch state.mode
	{
		case .Invalid_Amount: output[count - 1].amount = math.nan_f32();
		case .Invalid_Bond: output[count - 1].bond = 500;
		case .Stale_Target: output[count - 1].instance.generation += 1;
		case:
	}
	return {status=.Emit, count=count};
}

Contact_Test_Fixture :: struct
{
	cooked: Asset_Test_Fixture,
	asset: destruction.Asset,
	instances: [2]destruction.Instance,
	law: Contact_Test_Law,
	queue: destruction.Damage_Queue,
	ring: [16]destruction.Damage_Command,
	scratch: [16]destruction.Damage_Command,
	events: [16]physics.Contact_Event,
	adapter: destruction.Contact_Damage_Adapter,
	world: physics.World,
	users: physics.Contact_User_Table,
	tracker: physics.Contact_Tracker,
	shape: physics.Shape_Handle,
	bodies: [4]physics.Body_Handle,
	statics: [4]physics.Static_Handle,
	pair_count: int,
}

contact_test_init :: proc (
	t: ^testing.T, fixture: ^Contact_Test_Fixture, pair_count: int = 1,
	queue_capacity: int = 16, scratch_capacity: int = 16,
	policy: destruction.Persistent_Contact_Policy = .Begin_Only,
	tracker_capacity: int = 8, workers: i32 = 1, substeps: i32 = 1,
	allocator: mem.Allocator = {},
) -> physics.Status
{
	status: physics.Status = asset_test_fixture_init(&fixture.cooked);
	if status != .Ok
	{
		return status;
	}
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	bonds: [1]destruction.Bond = {asset_test_bond(0, 1)};
	bonds[0].strength = 1000;
	asset_status: destruction.Asset_Status;
	fixture.asset, asset_status = destruction.asset_create(&fixture.cooked.ctx, {
		chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.cooked.slots[:],
	});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return .Invalid_Description;
	}
	for index: int = 0; index < len(fixture.instances); index += 1
	{
		instance_status: destruction.Instance_Status;
		fixture.law.ids[index], instance_status = destruction.instance_reserve(fixture.instances[:], index, &fixture.cooked.ctx, &fixture.asset);
		if !testing.expect_value(t, instance_status, destruction.Instance_Status.Ok)
		{
			return .Invalid_Description;
		}
	}
	fixture.law.users = {101, 202};
	fixture.law.scale = 0.01;
	queue_status: destruction.Damage_Status;
	fixture.queue, queue_status = destruction.damage_queue_bind(fixture.instances[:], fixture.ring[:queue_capacity]);
	if !testing.expect_value(t, queue_status, destruction.Damage_Status.Ok)
	{
		return .Invalid_Description;
	}
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	description.damping = {};
	description.threading.worker_count = workers;
	description.solve.substeps = substeps;
	description.allocator = allocator;
	status = physics.world_init(&fixture.world, description);
	if status != .Ok
	{
		return status;
	}
	status = physics.contact_user_table_init(&fixture.users, 8, 8, allocator);
	if status != .Ok
	{
		return status;
	}
	status = physics.contact_tracker_init(&fixture.tracker, tracker_capacity, allocator);
	if status != .Ok
	{
		return status;
	}
	status = physics.contact_tracker_bind(&fixture.tracker, &fixture.world, &fixture.users);
	if status != .Ok
	{
		return status;
	}
	shape: physics.Sphere = physics.sphere(1);
	fixture.shape, status = physics.shape_add(&fixture.world, shape);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_inertia(shape, 1);
	if status != .Ok
	{
		return status;
	}
	for index: int = 0; index < pair_count; index += 1
	{
		fixture.bodies[index], status = physics.body_add(&fixture.world, physics.body_dynamic(
			fixture.shape, inertia, physics.pose({0, f32(index * 6), 0}),
			{linear={3, 0, 0}}, physics.body_activity(-1, 255),
		));
		if status != .Ok
		{
			return status;
		}
		fixture.statics[index], status = physics.static_add(&fixture.world,
			physics.static_body(fixture.shape, physics.pose({1.75, f32(index * 6), 0})), .None);
		if status != .Ok
		{
			return status;
		}
		status = physics.contact_user_set_body(&fixture.users, fixture.bodies[index], fixture.law.users[0]);
		if status != .Ok
		{
			return status;
		}
		status = physics.contact_user_set_static(&fixture.users, fixture.statics[index], fixture.law.users[1]);
		if status != .Ok
		{
			return status;
		}
	}
	fixture.pair_count = pair_count;
	adapter_status: destruction.Contact_Damage_Status;
	fixture.adapter, adapter_status = destruction.contact_damage_bind(&fixture.tracker, &fixture.queue,
		fixture.scratch[:scratch_capacity], contact_test_law, &fixture.law, policy);
	if !testing.expect_value(t, adapter_status, destruction.Contact_Damage_Status.Ok)
	{
		return .Invalid_Description;
	}
	return .Ok;
}

contact_test_destroy :: proc (fixture: ^Contact_Test_Fixture)
{
	_ = physics.contact_tracker_destroy(&fixture.tracker);
	_ = physics.contact_user_table_destroy(&fixture.users);
	_ = physics.world_destroy(&fixture.world);
	damage_test_release_instances(fixture.instances[:]);
	_ = destruction.asset_destroy(&fixture.asset);
	asset_test_fixture_destroy(&fixture.cooked);
}

contact_test_reset :: proc (fixture: ^Contact_Test_Fixture, x: f32 = 0) -> physics.Status
{
	for index: int = 0; index < fixture.pair_count; index += 1
	{
		status: physics.Status = physics.body_set_pose(&fixture.world, fixture.bodies[index], physics.pose({x, f32(index * 6), 0}));
		if status != .Ok
		{
			return status;
		}
		status = physics.body_set_velocity(&fixture.world, fixture.bodies[index], {linear={3, 0, 0}});
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

contact_test_step_capture :: proc (t: ^testing.T, fixture: ^Contact_Test_Fixture) -> destruction.Contact_Damage_Result
{
	status: physics.Status = physics.world_step(&fixture.world, 1.0 / 60.0);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return {status=.Read_Failed, read_status=status};
	}
	return destruction.contact_damage_capture(&fixture.adapter, fixture.events[:]);
}

@(test)
contact_damage_uses_available_solver_data_once :: proc (t: ^testing.T)
{
	fixture: Contact_Test_Fixture;
	defer contact_test_destroy(&fixture);
	if !testing.expect_value(t, contact_test_init(t, &fixture), physics.Status.Ok)
	{
		return;
	}
	result: destruction.Contact_Damage_Result = contact_test_step_capture(t, &fixture);
	testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Ok);
	testing.expect_value(t, result.step_index, u64(1));
	testing.expect_value(t, result.events_required, 1);
	before: physics.Body_State;
	status: physics.Status;
	before, status = physics.body_get(&fixture.world, fixture.bodies[0]);
	testing.expect_value(t, status, physics.Status.Ok);
	data: physics.Solver_Contact_Data;
	data, status = physics.solver_contact_data(&fixture.world, fixture.events[0].constraint);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, data, fixture.events[0].contact_data);
	testing.expect(t, data.contacts[0].normal_impulse > 0);
	testing.expect_value(t, destruction.contact_damage_capture(&fixture.adapter, fixture.events[:]).status,
		destruction.Contact_Damage_Status.Snapshot_Pending);
	testing.expect_value(t, destruction.contact_damage_emit(&fixture.adapter, 0).status,
		destruction.Contact_Damage_Status.Work_Remaining);
	testing.expect_value(t, fixture.law.calls, 0);
	result = destruction.contact_damage_emit(&fixture.adapter, 1);
	testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Ok);
	testing.expect_value(t, result.processed, 1);
	testing.expect_value(t, result.enqueued, 2);
	testing.expect_value(t, fixture.law.calls, 1);
	testing.expect_value(t, fixture.law.last_step, u64(1));
	testing.expect_value(t, fixture.law.last_event, 0);
	amount: f32 = f32(f64(data.contacts[0].normal_impulse) * 0.01);
	for index: int = 0; index < 2; index += 1
	{
		testing.expect_value(t, fixture.ring[index].sequence, u64(1));
		testing.expect_value(t, fixture.ring[index].amount, amount);
		testing.expect_value(t, fixture.ring[index].instance, fixture.law.ids[index]);
		testing.expect_value(t, fixture.instances[index].bond_health[0], f32(1000));
	}
	testing.expect_value(t, destruction.contact_damage_emit(&fixture.adapter, 20).enqueued, 0);
	testing.expect_value(t, fixture.law.calls, 1);
	result = destruction.contact_damage_capture(&fixture.adapter, fixture.events[:]);
	testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Read_Failed);
	testing.expect_value(t, result.read_status, physics.Status.Invalid_Argument);
	testing.expect_value(t, fixture.queue.count, 2);
	testing.expect_value(t, destruction.damage_apply(&fixture.queue, 2).processed, 2);
	for index: int = 0; index < 2; index += 1
	{
		testing.expect_value(t, fixture.instances[index].bond_health[0], f32(1000) - amount);
	}
	after: physics.Body_State;
	after, status = physics.body_get(&fixture.world, fixture.bodies[0]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, after, before);
	// neither adapting nor applying damage added the physical contact impulse again
	testing.expect_value(t, destruction.damage_apply(&fixture.queue, 2).processed, 0);
}

@(test)
contact_damage_backpressure_keeps_evaluated_batch_and_fifo_prefix :: proc (t: ^testing.T)
{
	fixture: Contact_Test_Fixture;
	defer contact_test_destroy(&fixture);
	if !testing.expect_value(t, contact_test_init(t, &fixture, pair_count=3, queue_capacity=3, scratch_capacity=2), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, contact_test_step_capture(t, &fixture).events_required, 3);
	result: destruction.Contact_Damage_Result = destruction.contact_damage_emit(&fixture.adapter, 10);
	testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Queue_Rejected);
	testing.expect_value(t, result.queue_status, destruction.Damage_Status.Capacity_Missing);
	testing.expect_value(t, result.processed, 1);
	testing.expect_value(t, result.enqueued, 2);
	testing.expect_value(t, fixture.law.calls, 2);
	pending: [2]destruction.Damage_Command = {fixture.scratch[0], fixture.scratch[1]};
	// change law inputs, proving a queue retry uses the retained output instead
	fixture.law.mode = .Reject;
	for retry: int = 0; retry < 4; retry += 1
	{
		result = destruction.contact_damage_emit(&fixture.adapter, 10);
		testing.expect_value(t, result.queue_status, destruction.Damage_Status.Capacity_Missing);
		testing.expect_value(t, result.enqueued, 0);
		testing.expect_value(t, fixture.law.calls, 2);
	}
	bigger: [3]destruction.Damage_Command;
	testing.expect_value(t, destruction.contact_damage_set_workspace(&fixture.adapter, bigger[:]), destruction.Contact_Damage_Status.Ok);
	testing.expect_value(t, bigger[0], pending[0]);
	testing.expect_value(t, bigger[1], pending[1]);
	testing.expect_value(t, destruction.contact_damage_set_workspace(&fixture.adapter, fixture.ring[:2]), destruction.Contact_Damage_Status.Invalid_Argument);
	testing.expect_value(t, destruction.contact_damage_set_workspace(&fixture.adapter, fixture.scratch[:1]), destruction.Contact_Damage_Status.Capacity_Missing);
	testing.expect_value(t, destruction.damage_apply(&fixture.queue, 1).processed, 1);
	result = destruction.contact_damage_emit(&fixture.adapter, 1);
	testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Work_Remaining);
	testing.expect_value(t, result.processed, 1);
	testing.expect_value(t, result.enqueued, 2);
	testing.expect_value(t, fixture.law.calls, 2);
	testing.expect_value(t, fixture.queue.count, 3);
	testing.expect_value(t, fixture.ring[2], pending[0]);
	testing.expect_value(t, fixture.ring[0], pending[1]);
	result = destruction.contact_damage_emit(&fixture.adapter, 1);
	testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Law_Rejected);
	testing.expect_value(t, fixture.law.calls, 3);
	// cancelling the remaining event must not cancel queued damage from earlier ones
	testing.expect_value(t, destruction.contact_damage_discard(&fixture.adapter, 2), destruction.Contact_Damage_Status.Invalid_Argument);
	testing.expect_value(t, destruction.contact_damage_discard(&fixture.adapter, 1), destruction.Contact_Damage_Status.Ok);
	testing.expect_value(t, fixture.queue.count, 3);
	testing.expect_value(t, destruction.damage_apply(&fixture.queue, 3).processed, 3);
	testing.expect_value(t, destruction.contact_damage_emit(&fixture.adapter, 10).enqueued, 0);
	for index: int = 0; index < 2; index += 1
	{
		testing.expect_value(t, fixture.instances[index].bond_health[0], (f32(1000) - pending[index].amount) - pending[index].amount);
	}
}

@(test)
contact_damage_workspace_retry_and_law_output_admission_are_atomic :: proc (t: ^testing.T)
{
	fixture: Contact_Test_Fixture;
	defer contact_test_destroy(&fixture);
	if !testing.expect_value(t, contact_test_init(t, &fixture, scratch_capacity=0), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, contact_test_step_capture(t, &fixture).status, destruction.Contact_Damage_Status.Ok);
	result: destruction.Contact_Damage_Result = destruction.contact_damage_emit(&fixture.adapter, 1);
	testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Capacity_Missing);
	testing.expect_value(t, result.commands_required, 2);
	testing.expect_value(t, fixture.queue.count, 0);
	testing.expect_value(t, fixture.adapter.event_index, 0);
	testing.expect_value(t, fixture.law.calls, 1);
	testing.expect_value(t, destruction.contact_damage_set_workspace(&fixture.adapter, fixture.scratch[:]), destruction.Contact_Damage_Status.Ok);
	result = destruction.contact_damage_emit(&fixture.adapter, 1);
	testing.expect_value(t, result.enqueued, 2);
	testing.expect_value(t, fixture.law.calls, 2);
	testing.expect_value(t, destruction.damage_apply(&fixture.queue, 2).processed, 2);
	modes: [8]Contact_Test_Law_Mode = {.Zero_Count, .Large_Count, .Invalid_Skip, .Invalid_Capacity,
		.Invalid_Amount, .Invalid_Bond, .Stale_Target, .Reject};
	fixture.adapter.policy = .Begin_And_Persist;
	for mode in modes
	{
		testing.expect_value(t, contact_test_reset(&fixture), physics.Status.Ok);
		testing.expect_value(t, contact_test_step_capture(t, &fixture).status, destruction.Contact_Damage_Status.Ok);
		fixture.law.mode = mode;
		before: [16]destruction.Damage_Command = fixture.ring;
		calls: int = fixture.law.calls;
		result = destruction.contact_damage_emit(&fixture.adapter, 1);
		#partial switch mode
		{
			case .Reject: testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Law_Rejected);
			case .Invalid_Amount, .Invalid_Bond, .Stale_Target:
				testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Queue_Rejected);
				testing.expect_value(t, result.queue_status, destruction.Damage_Status.Stale_Instance if mode == .Stale_Target else destruction.Damage_Status.Invalid_Command);
				testing.expect_value(t, destruction.contact_damage_emit(&fixture.adapter, 1).status, destruction.Contact_Damage_Status.Queue_Rejected);
			case: testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Invalid_Law_Output);
		}
		testing.expect_value(t, fixture.law.calls, calls + 1);
		testing.expect_value(t, fixture.ring, before);
		testing.expect_value(t, fixture.queue.count, 0);
		testing.expect_value(t, fixture.adapter.event_index, 0);
		testing.expect_value(t, destruction.contact_damage_discard(&fixture.adapter, 1), destruction.Contact_Damage_Status.Ok);
	}
}

@(test)
contact_damage_availability_never_invents_missing_or_energy_data :: proc (t: ^testing.T)
{
	event: physics.Contact_Event;
	// deliberately poison optional fields. missing availability must win first
	event.contact_data.contact_count = 255;
	event.contact_data.contacts[0].normal_impulse = math.nan_f32();
	testing.expect_value(t, destruction.contact_damage_availability(&event, .Begin_Only), destruction.Contact_Damage_Availability.Solver_Unavailable);
	event.kind = .End;
	event.flags = {.Solver_Data_Available, .User_A_Available, .User_B_Available};
	testing.expect_value(t, destruction.contact_damage_availability(&event, .Begin_And_Persist), destruction.Contact_Damage_Availability.Ended);
	event.kind = .Persist;
	testing.expect_value(t, destruction.contact_damage_availability(&event, .Begin_Only), destruction.Contact_Damage_Availability.Sustained);
	event.kind = .Begin;
	event.flags = {.Solver_Data_Available};
	testing.expect_value(t, destruction.contact_damage_availability(&event, .Begin_Only), destruction.Contact_Damage_Availability.User_ID_Unavailable);
	for user_flag in ([2]physics.Contact_Event_Flag{.User_A_Available, .User_B_Available})
	{
		event.flags = {.Solver_Data_Available, user_flag};
		for count: int = 1; count <= physics.MAXIMUM_SOLVER_CONTACT_COUNT; count += 1
		{
			event.contact_data.contact_count = u8(count);
			for index: int = 0; index < count; index += 1
			{
				event.contact_data.contacts[index].normal_impulse = f32(index);
			}
			testing.expect_value(t, destruction.contact_damage_availability(&event, .Begin_Only), destruction.Contact_Damage_Availability.Eligible);
			for invalid in ([4]f32{-1, math.nan_f32(), math.inf_f32(1), math.inf_f32(-1)})
			{
				event.contact_data.contacts[count - 1].normal_impulse = invalid;
				testing.expect_value(t, destruction.contact_damage_availability(&event, .Begin_Only), destruction.Contact_Damage_Availability.Invalid_Solver_Data);
			}
		}
	}
	for invalid_count in ([2]u8{0, u8(physics.MAXIMUM_SOLVER_CONTACT_COUNT + 1)})
	{
		event.contact_data.contact_count = invalid_count;
		testing.expect_value(t, destruction.contact_damage_availability(&event, .Begin_Only), destruction.Contact_Damage_Availability.Invalid_Solver_Data);
	}
}

@(test)
contact_damage_persistent_policy_and_zero_user_ids_are_explicit :: proc (t: ^testing.T)
{
	for policy in ([2]destruction.Persistent_Contact_Policy{.Begin_Only, .Begin_And_Persist})
	{
		fixture: Contact_Test_Fixture;
		if !testing.expect_value(t, contact_test_init(t, &fixture, policy=policy), physics.Status.Ok)
		{
			contact_test_destroy(&fixture);
			return;
		}
		fixture.law.users = {0, max(u64)};
		testing.expect_value(t, physics.contact_user_set_body(&fixture.users, fixture.bodies[0], 0), physics.Status.Ok);
		testing.expect_value(t, physics.contact_user_set_static(&fixture.users, fixture.statics[0], max(u64)), physics.Status.Ok);
		for step: int = 1; step <= 3; step += 1
		{
			testing.expect_value(t, contact_test_reset(&fixture), physics.Status.Ok);
			testing.expect_value(t, contact_test_step_capture(t, &fixture).step_index, u64(step));
			result: destruction.Contact_Damage_Result = destruction.contact_damage_emit(&fixture.adapter, 5);
			testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Ok);
			if step > 1 && policy == .Begin_Only
			{
				testing.expect_value(t, result.sustained, 1);
				testing.expect_value(t, result.enqueued, 0);
			}
			else
			{
				testing.expect_value(t, result.enqueued, 2);
			}
			_ = destruction.damage_apply(&fixture.queue, 16);
		}
		testing.expect_value(t, fixture.law.calls, 1 if policy == .Begin_Only else 3);
		// a changed user lifetime creates end + begin for the same numeric pair
		fixture.law.users[0] = 999;
		testing.expect_value(t, physics.contact_user_remove_body(&fixture.users, fixture.bodies[0]), physics.Status.Ok);
		testing.expect_value(t, physics.contact_user_set_body(&fixture.users, fixture.bodies[0], 999), physics.Status.Ok);
		testing.expect_value(t, contact_test_reset(&fixture), physics.Status.Ok);
		testing.expect_value(t, contact_test_step_capture(t, &fixture).events_required, 2);
		result: destruction.Contact_Damage_Result = destruction.contact_damage_emit(&fixture.adapter, 5);
		testing.expect_value(t, result.ended, 1);
		testing.expect_value(t, result.enqueued, 2);
		testing.expect_value(t, fixture.law.last_event, 1);
		testing.expect_value(t, fixture.law.last_step, u64(4));
		_ = destruction.damage_apply(&fixture.queue, 16);
		testing.expect_value(t, contact_test_reset(&fixture, 20), physics.Status.Ok);
		testing.expect_value(t, contact_test_step_capture(t, &fixture).events_required, 1);
		result = destruction.contact_damage_emit(&fixture.adapter, 5);
		testing.expect_value(t, result.ended, 1);
		testing.expect_value(t, result.enqueued, 0);
		contact_test_destroy(&fixture);
	}
}

@(test)
contact_damage_native_read_failures_do_not_commit_or_relabel_steps :: proc (t: ^testing.T)
{
	fixture: Contact_Test_Fixture;
	defer contact_test_destroy(&fixture);
	if !testing.expect_value(t, contact_test_init(t, &fixture, tracker_capacity=0), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, destruction.contact_damage_emit(&fixture.adapter, -1).status, destruction.Contact_Damage_Status.Invalid_Argument);
	testing.expect_value(t, destruction.contact_damage_discard(&fixture.adapter, 1), destruction.Contact_Damage_Status.Invalid_Argument);
	testing.expect_value(t, physics.world_step(&fixture.world, 1.0 / 60.0), physics.Status.Ok);
	result: destruction.Contact_Damage_Result = destruction.contact_damage_capture(&fixture.adapter, fixture.events[:0]);
	testing.expect_value(t, result.read_status, physics.Status.Capacity_Missing);
	testing.expect_value(t, fixture.tracker.last_step_index, u64(0));
	testing.expect_value(t, physics.contact_tracker_ensure_capacity(&fixture.tracker, 8), physics.Status.Ok);
	result = destruction.contact_damage_capture(&fixture.adapter, fixture.events[:0]);
	testing.expect_value(t, result.read_status, physics.Status.Capacity_Missing);
	testing.expect_value(t, result.events_required, 1);
	testing.expect_value(t, fixture.tracker.last_step_index, u64(0));
	result = destruction.contact_damage_capture(&fixture.adapter, fixture.events[:]);
	testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Ok);
	testing.expect_value(t, destruction.contact_damage_discard(&fixture.adapter, 1), destruction.Contact_Damage_Status.Ok);
	testing.expect_value(t, fixture.law.calls, 0);
	// two unobserved steps are not combined or falsely assigned one new stamp
	testing.expect_value(t, physics.world_step(&fixture.world, 1.0 / 60.0), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&fixture.world, 1.0 / 60.0), physics.Status.Ok);
	result = destruction.contact_damage_capture(&fixture.adapter, fixture.events[:]);
	testing.expect_value(t, result.read_status, physics.Status.Invalid_Argument);
	testing.expect_value(t, fixture.adapter.step_index, u64(1));
	// an outside history mutation is detected, not treated as new damage input
	testing.expect_value(t, physics.contact_tracker_clear(&fixture.tracker), physics.Status.Ok);
	testing.expect_value(t, destruction.contact_damage_capture(&fixture.adapter, fixture.events[:]).status,
		destruction.Contact_Damage_Status.Tracker_Changed);
	testing.expect_value(t, fixture.queue.count, 0);
}

@(test)
contact_damage_native_missing_ids_and_unmapped_targets_are_reported :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 3; variant += 1
	{
		fixture: Contact_Test_Fixture;
		if !testing.expect_value(t, contact_test_init(t, &fixture), physics.Status.Ok)
		{
			contact_test_destroy(&fixture);
			return;
		}
		testing.expect_value(t, physics.contact_user_remove_body(&fixture.users, fixture.bodies[0]), physics.Status.Ok);
		if variant == 0
		{
			testing.expect_value(t, physics.contact_user_remove_static(&fixture.users, fixture.statics[0]), physics.Status.Ok);
		}
		if variant == 2
		{
			fixture.law.users[1] = 444;
		}
		testing.expect_value(t, contact_test_step_capture(t, &fixture).status, destruction.Contact_Damage_Status.Ok);
		result: destruction.Contact_Damage_Result = destruction.contact_damage_emit(&fixture.adapter, 1);
		testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Ok);
		switch variant
		{
			case 0:
				testing.expect_value(t, result.user_unavailable, 1);
				testing.expect_value(t, fixture.law.calls, 0);
			case 1:
				testing.expect_value(t, result.enqueued, 1);
				testing.expect_value(t, fixture.ring[0].instance, fixture.law.ids[1]);
			case 2:
				testing.expect_value(t, result.law_skipped, 1);
				testing.expect_value(t, fixture.law.calls, 1);
		}
		contact_test_destroy(&fixture);
	}
}

@(test)
contact_damage_pending_batch_rejects_reused_instance_before_publication :: proc (t: ^testing.T)
{
	fixture: Contact_Test_Fixture;
	defer contact_test_destroy(&fixture);
	if !testing.expect_value(t, contact_test_init(t, &fixture, queue_capacity=2, scratch_capacity=2), physics.Status.Ok)
	{
		return;
	}
	prior: [1]destruction.Damage_Command = {{instance=fixture.law.ids[1], bond=0, amount=1}};
	testing.expect_value(t, destruction.damage_enqueue(&fixture.queue, prior[:]), destruction.Damage_Status.Ok);
	testing.expect_value(t, contact_test_step_capture(t, &fixture).status, destruction.Contact_Damage_Status.Ok);
	testing.expect_value(t, destruction.contact_damage_emit(&fixture.adapter, 1).queue_status, destruction.Damage_Status.Capacity_Missing);
	testing.expect_value(t, destruction.instance_release(fixture.instances[:], fixture.law.ids[0]), destruction.Instance_Status.Ok);
	new_id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	new_id, instance_status = destruction.instance_reserve(fixture.instances[:], 0, &fixture.cooked.ctx, &fixture.asset);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	testing.expect_value(t, new_id.generation, fixture.law.ids[0].generation + 1);
	testing.expect_value(t, destruction.damage_apply(&fixture.queue, 1).processed, 1);
	testing.expect_value(t, destruction.contact_damage_emit(&fixture.adapter, 1).queue_status, destruction.Damage_Status.Stale_Instance);
	testing.expect_value(t, fixture.law.calls, 1);
	testing.expect_value(t, fixture.instances[0].bond_health[0], f32(1000));
	testing.expect_value(t, fixture.instances[1].bond_health[0], f32(999));
	testing.expect_value(t, fixture.queue.count, 0);
	testing.expect_value(t, destruction.contact_damage_discard(&fixture.adapter, 1), destruction.Contact_Damage_Status.Ok);
}

@(test)
contact_damage_actual_solver_substeps_workers_preserve_snapshot_semantics :: proc (t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		for substeps in ([3]i32{1, 2, 4})
		{
			fixture: Contact_Test_Fixture;
			if !testing.expect_value(t, contact_test_init(t, &fixture, pair_count=3, workers=workers, substeps=substeps), physics.Status.Ok)
			{
				contact_test_destroy(&fixture);
				return;
			}
			testing.expect_value(t, contact_test_step_capture(t, &fixture).events_required, 3);
			before: [3]physics.Body_State;
			for index: int = 0; index < 3; index += 1
			{
				status: physics.Status;
				before[index], status = physics.body_get(&fixture.world, fixture.bodies[index]);
				testing.expect_value(t, status, physics.Status.Ok);
			}
			expected: [2]f32 = {1000, 1000};
			expected_count: int = 0;
			for index: int = 0; index < 3; index += 1
			{
				event: ^physics.Contact_Event = &fixture.events[index];
				data: physics.Solver_Contact_Data;
				status: physics.Status;
				data, status = physics.solver_contact_data(&fixture.world, event.constraint);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, data, event.contact_data);
				amount: f64 = 0;
				for point: int = 0; point < int(data.contact_count); point += 1
				{
					amount += f64(data.contacts[point].normal_impulse) * f64(point + 1);
				}
				converted: f32 = f32(amount * fixture.law.scale);
				if converted > 0
				{
					expected_count += 2;
					for side: int = 0; side < 2; side += 1
					{
						expected[side] -= converted;
					}
				}
			}
			result: destruction.Contact_Damage_Result = destruction.contact_damage_emit(&fixture.adapter, 3);
			testing.expect_value(t, result.enqueued, expected_count);
			testing.expect_value(t, result.processed, 3);
			testing.expect_value(t, fixture.law.calls, 3);
			_ = destruction.damage_apply(&fixture.queue, 16);
			for side: int = 0; side < 2; side += 1
			{
				testing.expect_value(t, fixture.instances[side].bond_health[0], expected[side]);
			}
			for index: int = 0; index < 3; index += 1
			{
				after: physics.Body_State;
				status: physics.Status;
				after, status = physics.body_get(&fixture.world, fixture.bodies[index]);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, after, before[index]);
			}
			contact_test_destroy(&fixture);
		}
	}
}

@(test)
contact_damage_warmed_capture_emit_retry_and_discard_allocate_nothing :: proc (t: ^testing.T)
{
	probe: Asset_Allocation_Probe = {backing=context.allocator};
	allocator: mem.Allocator = {procedure=asset_test_allocator, data=&probe};
	fixture: Contact_Test_Fixture;
	defer contact_test_destroy(&fixture);
	if !testing.expect_value(t, contact_test_init(t, &fixture, pair_count=3, queue_capacity=3, scratch_capacity=2,
		policy=.Begin_And_Persist, allocator=allocator), physics.Status.Ok)
	{
		return;
	}
	for cycle: int = 0; cycle < 64; cycle += 1
	{
		testing.expect_value(t, contact_test_reset(&fixture), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&fixture.world, 1.0 / 60.0), physics.Status.Ok);
		probe.requests = 0;
		probe.fail_at = 1;
		result: destruction.Contact_Damage_Result = destruction.contact_damage_capture(&fixture.adapter, fixture.events[:]);
		testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Ok);
		result = destruction.contact_damage_emit(&fixture.adapter, 3);
		testing.expect_value(t, result.queue_status, destruction.Damage_Status.Capacity_Missing);
		testing.expect_value(t, result.processed, 1);
		testing.expect_value(t, destruction.damage_apply(&fixture.queue, 3).processed, 2);
		result = destruction.contact_damage_emit(&fixture.adapter, 1);
		testing.expect_value(t, result.enqueued, 2);
		testing.expect_value(t, destruction.damage_apply(&fixture.queue, 3).processed, 2);
		testing.expect_value(t, destruction.contact_damage_discard(&fixture.adapter, 1), destruction.Contact_Damage_Status.Ok);
		testing.expect_value(t, destruction.contact_damage_emit(&fixture.adapter, 4).enqueued, 0);
		testing.expect_value(t, destruction.contact_damage_capture(&fixture.adapter, fixture.events[:]).read_status, physics.Status.Invalid_Argument);
		testing.expect_value(t, probe.requests, 0);
		probe.fail_at = 0;
	}
}

@(test)
contact_damage_multicontact_convex_nonconvex_and_two_body_snapshots :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 3; variant += 1
	{
		fixture: Contact_Test_Fixture;
		if !testing.expect_value(t, contact_test_init(t, &fixture), physics.Status.Ok)
		{
			contact_test_destroy(&fixture);
			return;
		}
		shape: physics.Shape_Handle;
		inertia: physics.Body_Inertia;
		status: physics.Status;
		if variant == 1
		{
			children: [2]physics.Compound_Child = {
				physics.compound_child(fixture.shape, physics.pose({0, -1.1, 0})),
				physics.compound_child(fixture.shape, physics.pose({0, 1.1, 0})),
			};
			masses: [2]f32 = {0.5, 0.5};
			builder: physics.Compound_Builder = physics.compound_builder(children[:], masses[:]);
			inertia, status = physics.compound_inertia_weighted(&fixture.world, builder);
			testing.expect_value(t, status, physics.Status.Ok);
			shape, status = physics.shape_import_compound(&fixture.world, children[:]);
			testing.expect_value(t, status, physics.Status.Ok);
		}
		else
		{
			box: physics.Box = physics.box(2, 2, 2);
			shape, status = physics.shape_add(&fixture.world, box);
			testing.expect_value(t, status, physics.Status.Ok);
			inertia, status = physics.shape_inertia(box, 1);
			testing.expect_value(t, status, physics.Status.Ok);
		}
		testing.expect_value(t, physics.body_set_shape(&fixture.world, fixture.bodies[0], shape), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_inertia(&fixture.world, fixture.bodies[0], inertia), physics.Status.Ok);
		if variant == 2
		{
			testing.expect_value(t, physics.contact_user_remove_static(&fixture.users, fixture.statics[0]), physics.Status.Ok);
			testing.expect_value(t, physics.static_remove(&fixture.world, fixture.statics[0], .None), physics.Status.Ok);
			fixture.bodies[1], status = physics.body_add(&fixture.world, physics.body_dynamic(
				shape, inertia, physics.pose({1.75, 0, 0}), {}, physics.body_activity(-1, 255),
			));
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, physics.contact_user_set_body(&fixture.users, fixture.bodies[1], fixture.law.users[1]), physics.Status.Ok);
		}
		else
		{
			testing.expect_value(t, physics.static_set_shape(&fixture.world, fixture.statics[0], shape, .None), physics.Status.Ok);
		}
		testing.expect_value(t, contact_test_step_capture(t, &fixture).events_required, 1);
		data: ^physics.Solver_Contact_Data = &fixture.events[0].contact_data;
		testing.expect_value(t, data.kind, physics.Contact_Constraint_Kind.Nonconvex if variant == 1 else physics.Contact_Constraint_Kind.Convex);
		testing.expect_value(t, data.body_count, u8(2) if variant == 2 else u8(1));
		testing.expect(t, data.contact_count >= 2);
		amount: f64 = 0;
		for point: int = 0; point < int(data.contact_count); point += 1
		{
			amount += f64(data.contacts[point].normal_impulse) * f64(point + 1);
		}
		testing.expect(t, amount > 0);
		result: destruction.Contact_Damage_Result = destruction.contact_damage_emit(&fixture.adapter, 1);
		testing.expect_value(t, result.enqueued, 2);
		for side: int = 0; side < 2; side += 1
		{
			testing.expect_value(t, fixture.ring[side].amount, f32(amount * fixture.law.scale));
		}
		contact_test_destroy(&fixture);
	}
}

@(test)
contact_damage_sparse_high_instance_route_touches_only_explicit_targets :: proc (t: ^testing.T)
{
	fixture: Contact_Test_Fixture;
	defer contact_test_destroy(&fixture);
	if !testing.expect_value(t, contact_test_init(t, &fixture), physics.Status.Ok)
	{
		return;
	}
	instances: []destruction.Instance = make([]destruction.Instance, 65540);
	defer delete(instances);
	defer damage_test_release_instances(instances);
	status: destruction.Instance_Status;
	fixture.law.ids[0], status = destruction.instance_reserve(instances, 65539, &fixture.cooked.ctx, &fixture.asset);
	testing.expect_value(t, status, destruction.Instance_Status.Ok);
	fixture.law.ids[1], status = destruction.instance_reserve(instances, 65536, &fixture.cooked.ctx, &fixture.asset);
	testing.expect_value(t, status, destruction.Instance_Status.Ok);
	queue: destruction.Damage_Queue;
	queue_status: destruction.Damage_Status;
	queue, queue_status = destruction.damage_queue_bind(instances, fixture.ring[:]);
	testing.expect_value(t, queue_status, destruction.Damage_Status.Ok);
	adapter_status: destruction.Contact_Damage_Status;
	// end the unused idle adapter lifetime, retaining the same tracker at step 0
	fixture.adapter, adapter_status = destruction.contact_damage_bind(&fixture.tracker, &queue,
		fixture.scratch[:], contact_test_law, &fixture.law);
	testing.expect_value(t, adapter_status, destruction.Contact_Damage_Status.Ok);
	testing.expect_value(t, contact_test_step_capture(t, &fixture).events_required, 1);
	testing.expect_value(t, destruction.contact_damage_emit(&fixture.adapter, 1).enqueued, 2);
	testing.expect_value(t, destruction.damage_apply(&queue, 2).processed, 2);
	testing.expect(t, instances[65539].bond_health[0] < 1000);
	testing.expect(t, instances[65536].bond_health[0] < 1000);
	for index: int = 0; index < len(instances); index += 1
	{
		if index != 65539 && index != 65536
		{
			testing.expect_value(t, instances[index].state, destruction.Instance_State.Vacant);
			testing.expect_value(t, instances[index].generation, u64(0));
			testing.expect_value(t, instances[index].asset, nil);
			testing.expect_value(t, len(instances[index].bond_health), 0);
			testing.expect_value(t, instances[index].storage.memory, nil);
		}
	}
	testing.expect_value(t, fixture.law.calls, 1);
}

@(test)
contact_damage_bind_and_empty_step_keep_explicit_boundaries :: proc (t: ^testing.T)
{
	fixture: Contact_Test_Fixture;
	defer contact_test_destroy(&fixture);
	if !testing.expect_value(t, contact_test_init(t, &fixture), physics.Status.Ok)
	{
		return;
	}
	unused: destruction.Contact_Damage_Adapter;
	status: destruction.Contact_Damage_Status;
	unused, status = destruction.contact_damage_bind(nil, &fixture.queue, fixture.scratch[:], contact_test_law);
	testing.expect_value(t, status, destruction.Contact_Damage_Status.Invalid_Argument);
	unused, status = destruction.contact_damage_bind(&fixture.tracker, nil, fixture.scratch[:], contact_test_law);
	testing.expect_value(t, status, destruction.Contact_Damage_Status.Invalid_Argument);
	unused, status = destruction.contact_damage_bind(&fixture.tracker, &fixture.queue, fixture.scratch[:], nil);
	testing.expect_value(t, status, destruction.Contact_Damage_Status.Invalid_Argument);
	unused, status = destruction.contact_damage_bind(&fixture.tracker, &fixture.queue, fixture.ring[:], contact_test_law);
	testing.expect_value(t, status, destruction.Contact_Damage_Status.Invalid_Argument);
	testing.expect_value(t, unused.state, destruction.Contact_Damage_State.Unbound);
	testing.expect_value(t, destruction.contact_damage_emit(&unused, 1).status, destruction.Contact_Damage_Status.Invalid_Argument);
	testing.expect_value(t, destruction.contact_damage_capture(&unused, fixture.events[:]).status, destruction.Contact_Damage_Status.Invalid_Argument);
	testing.expect_value(t, destruction.contact_damage_set_workspace(&unused, nil), destruction.Contact_Damage_Status.Invalid_Argument);
	testing.expect_value(t, destruction.contact_damage_discard(&unused, 0), destruction.Contact_Damage_Status.Invalid_Argument);
	// empty completed frames still advance native step identity, without law calls
	testing.expect_value(t, contact_test_reset(&fixture, 20), physics.Status.Ok);
	for index: int = 0; index < 3; index += 1
	{
		result: destruction.Contact_Damage_Result = contact_test_step_capture(t, &fixture);
		testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Ok);
		testing.expect_value(t, result.events_required, 0);
		testing.expect_value(t, result.step_index, u64(index + 1));
		testing.expect_value(t, destruction.contact_damage_emit(&fixture.adapter, 1).processed, 0);
		testing.expect_value(t, fixture.adapter.state, destruction.Contact_Damage_State.Idle);
	}
	testing.expect_value(t, fixture.law.calls, 0);
}
