package destruction_tests

import "core:math"
import "core:mem"
import "core:testing"
import example "entasis_examples:api/destruction_prefractured"
import destruction "entasis:destruction"
import physics "entasis:physics"

// reuse the earlier independent f64 oracle, not production split calculations
prefractured_check_inherited_state :: proc (t: ^testing.T, c: ^example.Case, parent: physics.Body_State)
{
	full_mass: f64;
	full_center: Split_Test_Vector;
	full_tensor: Split_Test_Matrix;
	all: [3]destruction.Chunk_ID = {0, 1, 2};
	full_mass, full_center, full_tensor = split_test_reference(c.asset.chunks, all[:], {0.5, 0.5, 0.5});
	rotation: Split_Test_Matrix = split_test_rotation(parent.pose.orientation);
	for component: int = 0; component < int(c.instances[0].component_count); component += 1
	{
		range: destruction.Component_Range = c.instances[0].components[component];
		members: []destruction.Chunk_ID = c.instances[0].component_members[int(range.start):int(range.start + range.count)];
		mass: f64;
		center: Split_Test_Vector;
		tensor: Split_Test_Matrix;
		mass, center, tensor = split_test_reference(c.asset.chunks, members, {0.5, 0.5, 0.5});
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&c.world, c.mapping.entries[component].body);
		testing.expect_value(t, status, physics.Status.Ok);
		offset: Split_Test_Vector = split_test_transform(rotation, center - full_center);
		expected_position: Split_Test_Vector = split_test_vector(parent.pose.position) + offset;
		expected_velocity: Split_Test_Vector = split_test_vector(parent.velocity.linear) + split_test_cross(split_test_vector(parent.velocity.angular), offset);
		actual_position: Split_Test_Vector = split_test_vector(body.pose.position);
		actual_velocity: Split_Test_Vector = split_test_vector(body.velocity.linear);
		for axis: int = 0; axis < 3; axis += 1
		{
			split_test_close(t, actual_position[axis], expected_position[axis], 1);
			split_test_close(t, actual_velocity[axis], expected_velocity[axis], 1);
		}
		testing.expect_value(t, body.velocity.angular, parent.velocity.angular);
		if c.scene == .Fixed && component == int(c.instances[0].component_by_chunk[0])
		{
			testing.expect_value(t, body.local_inertia.inverse_mass, f32(0));
		}
		else
		{
			split_test_close(t, f64(body.local_inertia.inverse_mass), 1 / mass, 1);
			inverse: Split_Test_Matrix = split_test_invert(tensor);
			actual: Split_Test_Matrix = split_test_matrix(body.local_inertia.inverse_inertia_tensor);
			for row: int = 0; row < 3; row += 1
			{
				for column: int = 0; column < 3; column += 1
				{
					split_test_close(t, actual[row][column], inverse[row][column], 1);
				}
			}
		}
	}
}

@(test)
prefractured_components_detach_and_continue_simulating :: proc (t: ^testing.T)
{
	for scene in example.Scene
	{
		worker_counts: [3]i32 = {1, 2, 4};
		for workers in worker_counts
		{
			tracking: mem.Tracking_Allocator;
			mem.tracking_allocator_init(&tracking, context.allocator);
			c: example.Case;
			status: physics.Status = example.case_create(&c, scene, workers, mem.tracking_allocator(&tracking));
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				_ = example.case_destroy(&c);
				mem.tracking_allocator_destroy(&tracking);
				return;
			}
			parent: physics.Body_State;
			parent, status = physics.body_get(&c.world, c.original_body);
			testing.expect_value(t, status, physics.Status.Ok);
			status = example.case_damage(&c);
			if testing.expect_value(t, status, physics.Status.Ok)
			{
				testing.expect_value(t, c.replacements, 1);
				prefractured_check_inherited_state(t, &c, parent);
				for status == .Ok && c.tick < example.STEPS
				{
					status = example.case_step(&c);
				}
				testing.expectf(t, status == .Ok, "scene=%v workers=%d step=%d op=%s code=%d", scene, workers, c.tick, c.error_operation, c.error_code);
				testing.expect_value(t, c.replacements, 2);
				testing.expect_value(t, c.published_fragments, 4);
				testing.expect_value(t, c.instances[0].component_count, i32(3));
				testing.expect_value(t, c.contact_commands_enqueued, 1);
				testing.expect_value(t, c.adapter.state, destruction.Contact_Damage_State.Idle);
				testing.expect_value(t, c.metrics[.Contact_Input].requests, u64(0));
				testing.expect_value(t, c.metrics[.Damage_Graph].requests, u64(0));
				for chunk: int = 0; chunk < 3; chunk += 1
				{
					component: int = int(c.instances[0].component_by_chunk[chunk]);
					body: physics.Body_State;
					body, status = physics.body_get(&c.world, c.mapping.entries[component].body);
					testing.expect_value(t, status, physics.Status.Ok);
					testing.expect_value(t, c.instances[0].components[component].count, i32(1));
					if scene == .Fixed && chunk == 0
					{
						testing.expect_value(t, body.pose, physics.pose({-1.1, 4, 0}));
						testing.expect_value(t, body.velocity.linear, physics.Vector3{});
					}
					else
					{
						testing.expectf(t, body.pose.position.y > 0.44 && body.pose.position.y < 1.05,
							"scene=%v workers=%d chunk=%d settled_y=%g", scene, workers, chunk, body.pose.position.y);
						testing.expect(t, math.abs(body.velocity.linear.y) < 0.1);
					}
				}
			}
			testing.expect_value(t, example.case_destroy(&c), physics.Status.Ok);
			testing.expect_value(t, len(tracking.allocation_map), 0);
			testing.expect_value(t, len(tracking.bad_free_array), 0);
			mem.tracking_allocator_destroy(&tracking);
		}
	}
}

@(test)
prefractured_shutdown_cancels_pending_input_and_retries_blocked_owner :: proc (t: ^testing.T)
{
	tracking: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracking, context.allocator);
	defer mem.tracking_allocator_destroy(&tracking);
	c: example.Case;
	if !testing.expect_value(t, example.case_create(&c, .Fixed, 1, mem.tracking_allocator(&tracking)), physics.Status.Ok)
	{
		_ = example.case_destroy(&c);
		return;
	}
	external: physics.Shape_Handle;
	status: physics.Status;
	children: [1]physics.Compound_Child = {physics.compound_child(c.original_hull, physics.pose())};
	external, status = physics.shape_import_compound(&c.world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, example.case_damage(&c), physics.Status.Ok);
	for step: int = 0; step < example.STEPS && c.adapter.state == .Idle; step += 1
	{
		testing.expect_value(t, physics.world_step(&c.world, example.TIMESTEP), physics.Status.Ok);
		result: destruction.Contact_Damage_Result = destruction.contact_damage_capture(&c.adapter, c.contact_events[:]);
		testing.expect_value(t, result.status, destruction.Contact_Damage_Status.Ok);
	}
	testing.expect_value(t, c.adapter.state, destruction.Contact_Damage_State.Snapshot);
	commands: [1]destruction.Damage_Command = {{instance=c.id, bond=1, amount=1}};
	testing.expect_value(t, destruction.damage_enqueue(&c.queue, commands[:]), destruction.Damage_Status.Ok);
	testing.expect(t, example.case_destroy(&c) != .Ok);
	testing.expect(t, c.world != nil);
	testing.expect_value(t, c.queue.count, 0);
	testing.expect_value(t, c.contact_owners, bit_set[example.Contact_Owner]{});
	info: physics.Shape_Info;
	info, status = physics.shape_inspect(&c.world, c.original_hull);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, info.reference_count, 1);
	testing.expect_value(t, physics.shape_remove(&c.world, external), physics.Status.Ok);
	testing.expect_value(t, example.case_destroy(&c), physics.Status.Ok);
	testing.expect_value(t, example.case_destroy(&c), physics.Status.Ok);
	testing.expect_value(t, len(tracking.allocation_map), 0);
	testing.expect_value(t, len(tracking.bad_free_array), 0);
}

@(test)
prefractured_cold_replacement_failures_keep_parent_and_cleanup :: proc (t: ^testing.T)
{
	for phase: int = 0; phase < 2; phase += 1
	{
		request_count: int;
		for failure: int = 0; failure <= request_count; failure += 1
		{
			tracking: mem.Tracking_Allocator;
			mem.tracking_allocator_init(&tracking, context.allocator);
			probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracking)};
			c: example.Case;
			if !testing.expect_value(t, example.case_create(&c, .Free, 1, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
			{
				_ = example.case_destroy(&c);
				mem.tracking_allocator_destroy(&tracking);
				return;
			}
			parent_handle: physics.Body_Handle = c.original_body;
			if phase == 1
			{
				testing.expect_value(t, example.case_damage(&c), physics.Status.Ok);
				component: int = int(c.instances[0].component_by_chunk[1]);
				parent_handle = c.mapping.entries[component].body;
				commands: [1]destruction.Damage_Command = {{instance=c.id, bond=1, amount=1}};
				testing.expect_value(t, destruction.damage_enqueue(&c.queue, commands[:]), destruction.Damage_Status.Ok);
			}
			parent: physics.Body_State;
			status: physics.Status;
			parent, status = physics.body_get(&c.world, parent_handle);
			testing.expect_value(t, status, physics.Status.Ok);
			probe.requests = 0;
			probe.fail_at = failure;
			if phase == 0
			{
				status = example.case_damage(&c);
			}
			else
			{
				status = example.case_apply_pending(&c);
			}
			if failure == 0
			{
				testing.expect_value(t, status, physics.Status.Ok);
				request_count = probe.requests;
				testing.expect(t, request_count > 0);
			}
			else
			{
				testing.expectf(t, status != .Ok, "phase=%d failure=%d accepted unexpectedly", phase, failure);
				testing.expect_value(t, c.replacements, phase);
				actual: physics.Body_State;
				actual, status = physics.body_get(&c.world, parent_handle);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, actual, parent);
			}
			probe.fail_at = 0;
			testing.expectf(t, example.case_destroy(&c) == .Ok, "phase=%d failure=%d cleanup=%s code=%d", phase, failure, c.error_operation, c.error_code);
			testing.expect_value(t, len(tracking.allocation_map), 0);
			testing.expect_value(t, len(tracking.bad_free_array), 0);
			mem.tracking_allocator_destroy(&tracking);
		}
	}
}

@(test)
prefractured_partial_setup_failures_release_owned_storage :: proc (t: ^testing.T)
{
	pilot: example.Case;
	probe: Asset_Allocation_Probe = {backing=context.allocator};
	testing.expect_value(t, example.case_create(&pilot, .Free, 1, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok);
	requests: int = probe.requests;
	testing.expect_value(t, example.case_destroy(&pilot), physics.Status.Ok);
	failures: [20]int = {1, 2, 3, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096,
		requests - 5, requests - 4, requests - 3, requests - 2, requests - 1, requests};
	for failure in failures
	{
		tracking: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracking, context.allocator);
		allocation: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracking), fail_at=failure};
		c: example.Case;
		status: physics.Status = example.case_create(&c, .Free, 1, {procedure=asset_test_allocator, data=&allocation});
		testing.expectf(t, status != .Ok, "setup fail=%d unexpectedly accepted", failure);
		allocation.fail_at = 0;
		testing.expectf(t, example.case_destroy(&c) == .Ok, "setup fail=%d cleanup=%s code=%d", failure, c.error_operation, c.error_code);
		testing.expect_value(t, len(tracking.allocation_map), 0);
		testing.expect_value(t, len(tracking.bad_free_array), 0);
		mem.tracking_allocator_destroy(&tracking);
	}
}
