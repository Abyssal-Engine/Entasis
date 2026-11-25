package destruction_tests

import "core:mem"
import "core:testing"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// refresh only outside an in-flight stage. all changes are the current complete
// D14 source group, not a synthesized subset or a replay of damage
lifecycle_replan :: proc (
	t: ^testing.T, state: ^Staging_Test_Fixture, changes: []destruction.Component_Change,
	policy: destruction.Anchor_Policy,
)
{
	parent: physics.Body_State;
	status: destruction.Staging_Status;
	state.target, parent, status = destruction.staging_target_capture(&state.world, state.parent);
	testing.expect_value(t, status, destruction.Staging_Status.Ok);
	split_status: destruction.Split_Status;
	state.plan, split_status = destruction.split_plan_prepare(state.split.instances[:], state.split.id,
		state.split.mass_data, parent, changes, state.split.workspace, policy);
	testing.expect_value(t, split_status, destruction.Split_Status.Ok);
}

// independent analytic f64 box tensors, centers and rigid velocity field. zero
// physical inverse on a support does not erase its finite material mass
lifecycle_check_physics :: proc (t: ^testing.T, state: ^Staging_Test_Fixture)
{
	mass: f64;
	center: Split_Test_Vector;
	tensor: Split_Test_Matrix;
	mass, center, tensor = split_test_reference(state.split.asset.chunks,
		state.split.workspace.members[:int(state.plan.member_count)], {0.5, 1, 1.5});
	split_test_close(t, f64(state.plan.mass), mass, mass);
	rotation: Split_Test_Matrix = split_test_rotation(state.plan.parent.pose.orientation);
	for piece in state.split.workspace.pieces[:int(state.plan.piece_count)]
	{
		members: []destruction.Chunk_ID = state.split.workspace.members[int(piece.members.start):int(piece.members.start + piece.members.count)];
		piece_mass: f64;
		piece_center: Split_Test_Vector;
		piece_tensor: Split_Test_Matrix;
		piece_mass, piece_center, piece_tensor = split_test_reference(state.split.asset.chunks, members, {0.5, 1, 1.5});
		split_test_close(t, f64(piece.mass), piece_mass, piece_mass);
		r: Split_Test_Vector = split_test_transform(rotation, piece_center - center);
		position: Split_Test_Vector = split_test_vector(state.plan.parent.pose.position) + r;
		velocity: Split_Test_Vector = split_test_vector(state.plan.parent.velocity.linear) +
			split_test_cross(split_test_vector(state.plan.parent.velocity.angular), r);
		for axis: int = 0; axis < 3; axis += 1
		{
			split_test_close(t, split_test_vector(piece.body.pose.position)[axis], position[axis], 1);
			split_test_close(t, split_test_vector(piece.body.velocity.linear)[axis], velocity[axis], 1);
		}
		testing.expect_value(t, piece.body.velocity.angular, state.plan.parent.velocity.angular);
		expected_anchor: destruction.Chunk_Anchor = .Free;
		for member in members
		{
			if state.split.asset.chunks[int(member)].anchor == .World
			{
				expected_anchor = .World;
			}
		}
		testing.expect_value(t, piece.anchor, expected_anchor);
		if expected_anchor == .World
		{
			testing.expect_value(t, piece.body.local_inertia, physics.Body_Inertia{});
		}
		else
		{
			split_test_close(t, f64(piece.body.local_inertia.inverse_mass), 1 / piece_mass, 1 / piece_mass);
			expected: Split_Test_Matrix = split_test_invert(piece_tensor);
			actual: Split_Test_Matrix = split_test_matrix(piece.body.local_inertia.inverse_inertia_tensor);
			for row: int = 0; row < 3; row += 1
			{
				for column: int = 0; column < 3; column += 1
				{
					split_test_close(t, actual[row][column], expected[row][column], 1);
				}
			}
		}
	}
}

@(test)
anchor_release_and_external_constraint_policy_are_observable :: proc (t: ^testing.T)
{
	policies: [2]destruction.Anchor_Policy = {.Fixed, .Kinematic};
	masks: [3]u32 = {1, 9, 15};
	for policy in policies
	{
		for mask in masks
		{
			state: Staging_Test_Fixture;
			if !testing.expect_value(t, staging_test_init(t, &state, anchor_mask=mask, anchor_policy=policy), physics.Status.Ok)
			{
				staging_test_destroy(&state);
				return;
			}
			lifecycle_check_physics(t, &state);
			publication: Commit_Test_Publication;
			commit_test_bind(t, &state, &publication);
			testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
			expected: [4]physics.Body_State = state.body_backing;
			testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
			for fragment, index in publication.fragments[:int(publication.output.fragment_count)]
			{
				body: physics.Body_State;
				status: physics.Status;
				body, status = physics.body_get(&state.world, fragment.body);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, body, expected[index]);
			}
			testing.expect_value(t, publication.events[0].detached.count, 0);
			commit_test_release(t, &state, &publication);
			staging_test_destroy(&state);
		}
	}
}

@(test)
anchored_component_releases_only_after_last_world_path_breaks :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state, anchor_mask=9, anchor_policy=.Fixed,
		first_breaks=[]destruction.Bond_ID{0}), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	lifecycle_check_physics(t, &state);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	for fragment in publication.fragments[:2]
	{
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&state.world, fragment.body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, body.local_inertia, physics.Body_Inertia{});
	}
	unrelated: destruction.Component_Body = publication.entries[0];
	first_event: destruction.Replacement_Event = publication.events[0];
	state.parent = publication.entries[1].body;
	changes: []destruction.Component_Change = split_test_break(t, &state.split, []destruction.Bond_ID{2});
	lifecycle_replan(t, &state, changes, .Fixed);
	lifecycle_check_physics(t, &state);
	testing.expect_value(t, state.split.workspace.pieces[0].anchor, destruction.Chunk_Anchor.Free);
	testing.expect_value(t, state.split.workspace.pieces[1].anchor, destruction.Chunk_Anchor.World);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	testing.expect_value(t, publication.entries[0], unrelated);
	testing.expect_value(t, publication.events[0], first_event);
	// the released group subsequently uses the unchanged freely rotating path
	state.parent = publication.entries[1].body;
	changes = split_test_break(t, &state.split, []destruction.Bond_ID{1});
	lifecycle_replan(t, &state, changes, .Reject_Anchored);
	lifecycle_check_physics(t, &state);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	testing.expect_value(t, publication.output.event_count, 3);
	testing.expect_value(t, publication.output.fragment_count, 6);
	testing.expect_value(t, publication.events[0], first_event);
	testing.expect_value(t, publication.entries[0], unrelated);
	commit_test_release(t, &state, &publication);
}

@(test)
anchor_planning_rejects_incompatible_motion_inertia_and_unrooted_sources :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state, anchor_mask=1, anchor_policy=.Fixed), physics.Status.Ok)
	{
		return;
	}
	changes: []destruction.Component_Change = state.split.graph.changes[:int(state.plan.piece_count)];
	for variant: int = 0; variant < 8; variant += 1
	{
		parent: physics.Body_State = state.plan.parent;
		policy: destruction.Anchor_Policy = .Fixed;
		expected: destruction.Split_Status = .Parent_Mismatch;
		switch variant
		{
			case 0:
				policy = .Reject_Anchored;
			case 1:
				parent.velocity.linear.x = 0.01;
			case 2:
				parent.velocity.angular.y = 0.01;
			case 3:
				parent.local_inertia.inverse_mass = 1;
			case 4:
				parent.local_inertia.inverse_inertia_tensor.xx = 1;
			case 5:
				policy = destruction.Anchor_Policy(255);
				expected = .Invalid_Argument;
			case 6:
				parent.velocity.linear.z = 1e-30;
			case 7:
				parent.local_inertia.inverse_inertia_tensor.zy = 1;
		}
		plan: destruction.Split_Plan;
		status: destruction.Split_Status;
		plan, status = destruction.split_plan_prepare(state.split.instances[:], state.split.id, state.split.mass_data,
			parent, changes, state.split.workspace, policy);
		testing.expect_value(t, status, expected);
		testing.expect_value(t, plan.piece_count, 0);
		staging_test_parent_intact(t, &state);
	}
	// padding carries no physical inertia or motion. admission must inspect the
	// actual fields, not generated equality over named ABI padding members
	policies: [2]destruction.Anchor_Policy = {.Fixed, .Kinematic};
	for policy in policies
	{
		parent: physics.Body_State = state.plan.parent;
		parent.local_inertia._padding = 19;
		parent.velocity._linear_padding = -7;
		parent.velocity._angular_padding = 3;
		plan: destruction.Split_Plan;
		status: destruction.Split_Status;
		plan, status = destruction.split_plan_prepare(state.split.instances[:], state.split.id, state.split.mass_data,
			parent, changes, state.split.workspace, policy);
		testing.expect_value(t, status, destruction.Split_Status.Ok);
		testing.expect_value(t, plan.piece_count, state.plan.piece_count);
	}
	free: Staging_Test_Fixture;
	defer staging_test_destroy(&free);
	testing.expect_value(t, staging_test_init(t, &free), physics.Status.Ok);
	parent: physics.Body_State = free.plan.parent;
	parent.local_inertia = {};
	plan: destruction.Split_Plan;
	status: destruction.Split_Status;
	plan, status = destruction.split_plan_prepare(free.split.instances[:], free.split.id, free.split.mass_data,
		parent, free.split.graph.changes[:int(free.plan.piece_count)], free.split.workspace, .Kinematic);
	testing.expect_value(t, status, destruction.Split_Status.Parent_Mismatch);
	testing.expect_value(t, plan.piece_count, 0);
}

// build one-, two-, three- and four-endpoint native constraints. the last two
// body-pair joints deliberately have equal endpoints but independent identities
lifecycle_add_joints :: proc (
	t: ^testing.T, state: ^Staging_Test_Fixture, neighbors: ^[3]physics.Body_Handle,
	joints: ^[5]physics.Constraint_Info,
)
{
	status: physics.Status;
	inertia: physics.Body_Inertia = {inverse_mass=1, inverse_inertia_tensor={xx=1, yy=1, zz=1}};
	for index: int = 0; index < 3; index += 1
	{
		neighbors[index], status = physics.body_add(&state.world,
			physics.body_shapeless(inertia, physics.pose({f32(100 + index), 50, 0}), {}, physics.body_activity(-1)));
		testing.expect_value(t, status, physics.Status.Ok);
	}
	handles: [5]physics.Constraint_Handle;
	handles[0], status = physics.constraint_add_1(&state.world, state.parent,
		physics.One_Body_Linear_Motor{settings=physics.motor_settings(100, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	handles[1], status = physics.constraint_add_2(&state.world, state.parent, neighbors[0],
		physics.Ball_Socket{spring_settings=physics.spring_settings(30, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	handles[2], status = physics.constraint_add_3(&state.world, state.parent, neighbors[0], neighbors[1],
		physics.Area_Constraint{target_scaled_area=1, spring_settings=physics.spring_settings(30, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	handles[3], status = physics.constraint_add_4(&state.world, state.parent, neighbors[0], neighbors[1], neighbors[2],
		physics.Volume_Constraint{target_scaled_volume=1, spring_settings=physics.spring_settings(30, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	handles[4], status = physics.constraint_add_2(&state.world, state.parent, neighbors[0],
		physics.Ball_Socket{local_offset_a={1, 0, 0}, spring_settings=physics.spring_settings(30, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	for handle, index in handles
	{
		joints[index], status = physics.constraint_inspect(&state.world, handle);
		testing.expect_value(t, status, physics.Status.Ok);
	}
	staging_test_refresh(t, state);
}

@(test)
external_detachment_reports_all_endpoints_and_reserves_before_removal :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	neighbors: [3]physics.Body_Handle;
	expected: [5]physics.Constraint_Info;
	lifecycle_add_joints(t, &state, &neighbors, &expected);
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	reports: [5]physics.Constraint_Info;
	publication.output.detached = reports[:];
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.External_Constraint);
	for capacity: int = 0; capacity < len(reports); capacity += 1
	{
		publication.output.detached = reports[:capacity];
		testing.expect_value(t, commit_test_apply(&state, &publication, .Detach_And_Report).status, destruction.Commit_Status.Capacity_Missing);
		testing.expect_value(t, publication.output.detached_count, 0);
		testing.expect_value(t, publication.output.event_count, 0);
		staging_test_parent_intact(t, &state);
		for info in expected
		{
			actual: physics.Constraint_Info;
			status: physics.Status;
			actual, status = physics.constraint_inspect(&state.world, info.handle);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, actual, info);
		}
	}
	publication.output.detached = reports[:];
	testing.expect_value(t, commit_test_apply(&state, &publication, destruction.External_Constraint_Policy(255)).status, destruction.Commit_Status.Invalid_Argument);
	testing.expect_value(t, commit_test_apply(&state, &publication, .Detach_And_Report).status, destruction.Commit_Status.Ok);
	testing.expect_value(t, publication.output.detached_count, 5);
	testing.expect_value(t, publication.events[0].detached, destruction.Component_Range{count=5});
	testing.expect_value(t, reports, expected);
	for report in reports
	{
		info: physics.Constraint_Info;
		status: physics.Status;
		info, status = physics.constraint_inspect(&state.world, report.handle);
		testing.expect_value(t, status, physics.Status.Not_Found);
	}
	for neighbor in neighbors
	{
		count: int;
		status: physics.Status;
		count, status = physics.body_constraint_count(&state.world, neighbor);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, count, 0);
		testing.expect_value(t, physics.body_remove(&state.world, neighbor), physics.Status.Ok);
	}
	// an old numeric handle may already name a new joint. snapshots stay historical
	new_joint: physics.Constraint_Handle;
	status: physics.Status;
	new_joint, status = physics.constraint_add_1(&state.world, publication.entries[0].body,
		physics.One_Body_Linear_Motor{settings=physics.motor_settings(100, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	matches: int = 0;
	for info in expected
	{
		if info.handle == new_joint
		{
			matches += 1;
		}
	}
	testing.expect_value(t, matches, 1);
	testing.expect_value(t, reports, expected);
	testing.expect_value(t, physics.constraint_remove(&state.world, new_joint), physics.Status.Ok);
	commit_test_release(t, &state, &publication);
	testing.expect_value(t, publication.output.detached_count, 0);
}

@(test)
external_constraint_reuse_invalidates_prepared_target_before_detachment :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	joint: physics.Constraint_Handle;
	status: physics.Status;
	joint, status = physics.constraint_add_1(&state.world, state.parent,
		physics.One_Body_Linear_Motor{settings=physics.motor_settings(10, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	staging_test_refresh(t, &state);
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	reports: [1]physics.Constraint_Info;
	publication.output.detached = reports[:];
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, physics.constraint_remove(&state.world, joint), physics.Status.Ok);
	reused: physics.Constraint_Handle;
	reused, status = physics.constraint_add_1(&state.world, state.parent,
		physics.One_Body_Angular_Motor{settings=physics.motor_settings(10, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, reused, joint);
	testing.expect_value(t, commit_test_apply(&state, &publication, .Detach_And_Report).status, destruction.Commit_Status.Stale_Target);
	testing.expect_value(t, publication.output.detached_count, 0);
	testing.expect_value(t, publication.output.event_count, 0);
	current: physics.Constraint_Info;
	current, status = physics.constraint_inspect(&state.world, reused);
	testing.expect_value(t, status, physics.Status.Ok);
	staging_test_parent_intact(t, &state);
	testing.expect_value(t, destruction.shape_stage_discard(&state.world, &state.stage), destruction.Staging_Status.Ok);
	staging_test_refresh(t, &state);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication, .Detach_And_Report).status, destruction.Commit_Status.Ok);
	testing.expect_value(t, reports[0], current);
	commit_test_release(t, &state, &publication);
}

@(test)
failed_anchored_additions_keep_joints_and_published_prefixes_intact :: proc (t: ^testing.T)
{
	request_limit: int = 0;
	prefix_failures: int = 0;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		state: Staging_Test_Fixture;
		if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe},
			anchor_mask=1, anchor_policy=.Fixed), physics.Status.Ok)
		{
			staging_test_destroy(&state);
			mem.tracking_allocator_destroy(&tracker);
			return;
		}
		neighbors: [3]physics.Body_Handle;
		expected: [5]physics.Constraint_Info;
		lifecycle_add_joints(t, &state, &neighbors, &expected);
		simulation_value: ^physics.Simulation;
		status: physics.Status;
		simulation_value, status = physics.world_borrow_simulation(&state.world);
		testing.expect_value(t, status, physics.Status.Ok);
		simulation_value.bodies.minimum_constraint_capacity_per_body = 4097;
		staging_test_refresh(t, &state);
		publication: Commit_Test_Publication;
		commit_test_bind(t, &state, &publication);
		reports: [5]physics.Constraint_Info;
		publication.output.detached = reports[:];
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		before: [4]destruction.Component_Body = publication.entries;
		probe.requests = 0;
		probe.fail_at = failure;
		result: destruction.Commit_Result = commit_test_apply(&state, &publication, .Detach_And_Report);
		if failure == 0
		{
			request_limit = probe.requests;
			testing.expect_value(t, result.status, destruction.Commit_Status.Ok);
			testing.expect(t, request_limit > 0);
		}
		else
		{
			testing.expect_value(t, result.status, destruction.Commit_Status.Structural_Failure);
			if result.added > 0
			{
				prefix_failures += 1;
			}
			testing.expect_value(t, publication.entries, before);
			testing.expect_value(t, publication.output.event_count, 0);
			testing.expect_value(t, publication.output.fragment_count, 0);
			testing.expect_value(t, publication.output.detached_count, 0);
			testing.expect_value(t, publication.transaction.state, destruction.Commit_State.Empty);
			staging_test_parent_intact(t, &state);
			for info in expected
			{
				actual: physics.Constraint_Info;
				actual, status = physics.constraint_inspect(&state.world, info.handle);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, actual, info);
			}
			probe.fail_at = 0;
			if state.stage.state == .Empty
			{
				staging_test_refresh(t, &state);
				testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
			}
			testing.expect_value(t, commit_test_apply(&state, &publication, .Detach_And_Report).status, destruction.Commit_Status.Ok);
		}
		probe.fail_at = 0;
		testing.expect_value(t, reports, expected);
		testing.expect_value(t, publication.output.detached_count, 5);
		commit_test_release(t, &state, &publication);
		for neighbor in neighbors
		{
			testing.expect_value(t, physics.body_remove(&state.world, neighbor), physics.Status.Ok);
		}
		staging_test_destroy(&state);
		testing.expect_value(t, len(tracker.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
	testing.expect(t, prefix_failures >= 2);
}

@(test)
anchored_replacement_wakes_overlapping_sleepers_not_unrelated_islands :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state, anchor_mask=1, anchor_policy=.Fixed), physics.Status.Ok)
	{
		return;
	}
	shape: physics.Shape_Handle;
	status: physics.Status;
	shape, status = physics.shape_add(&state.world, physics.box(0.25, 0.25, 0.25));
	testing.expect_value(t, status, physics.Status.Ok);
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_inertia(physics.box(0.25, 0.25, 0.25), 1);
	testing.expect_value(t, status, physics.Status.Ok);
	near: physics.Body_Handle;
	near, status = physics.body_add(&state.world, physics.body_dynamic(shape, inertia, state.plan.parent.pose));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.bodies_sleep_group(&state.world, []physics.Body_Handle{near}), physics.Status.Ok);
	far: []physics.Body_Handle = make([]physics.Body_Handle, 1024);
	defer delete(far);
	for index: int = 0; index < len(far); index += 1
	{
		far[index], status = physics.body_add(&state.world, physics.body_dynamic(shape, inertia,
			physics.pose({1000 + f32(index), -1000, 2000})));
		testing.expect_value(t, status, physics.Status.Ok);
	}
	testing.expect_value(t, physics.bodies_sleep_group(&state.world, far), physics.Status.Ok);
	activation: physics.Body_Activation_State;
	activation, status = physics.body_activation_state(&state.world, near);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, activation, physics.Body_Activation_State.Sleeping);
	staging_test_refresh(t, &state);
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	activation, status = physics.body_activation_state(&state.world, near);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, activation, physics.Body_Activation_State.Active);
	for body in far
	{
		activation, status = physics.body_activation_state(&state.world, body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, activation, physics.Body_Activation_State.Sleeping);
	}
	commit_test_release(t, &state, &publication);
	testing.expect_value(t, physics.body_remove(&state.world, near), physics.Status.Ok);
	for body in far
	{
		testing.expect_value(t, physics.body_remove(&state.world, body), physics.Status.Ok);
	}
	testing.expect_value(t, physics.shape_remove(&state.world, shape), physics.Status.Ok);
}

@(test)
fixed_supports_remain_stationary_while_released_fragments_fall :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state, anchor_mask=1, anchor_policy=.Fixed,
		gravity={0, -9.81, 0}), physics.Status.Ok)
	{
		return;
	}
	collidable: physics.Collidable_Description = state.plan.parent.collidable;
	collidable.continuity = physics.ccd_continuous();
	testing.expect_value(t, physics.body_set_collidable(&state.world, state.parent, collidable), physics.Status.Ok);
	lifecycle_replan(t, &state, state.split.graph.changes[:int(state.plan.piece_count)], .Fixed);
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	expected: [4]physics.Body_State = state.body_backing;
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	for step: int = 0; step < 120; step += 1
	{
		testing.expect_value(t, physics.world_step(&state.world, 1.0 / 120.0), physics.Status.Ok);
	}
	for fragment, index in publication.fragments[:int(publication.output.fragment_count)]
	{
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&state.world, fragment.body);
		testing.expect_value(t, status, physics.Status.Ok);
		if state.split.workspace.pieces[index].anchor == .World
		{
			testing.expect_value(t, body.pose, expected[index].pose);
			testing.expect_value(t, body.velocity, physics.Body_Velocity{});
			testing.expect_value(t, body.local_inertia, physics.Body_Inertia{});
		}
		else
		{
			testing.expect(t, body.pose.position.y < expected[index].pose.position.y - 0.1);
			testing.expect(t, body.velocity.linear.y < 0);
			testing.expect_value(t, body.local_inertia, expected[index].local_inertia);
		}
	}
	commit_test_release(t, &state, &publication);
}

@(test)
warmed_anchored_detachment_and_cleanup_request_no_allocations :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
	state: Staging_Test_Fixture;
	if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe},
		anchor_mask=1, anchor_policy=.Fixed), physics.Status.Ok)
	{
		staging_test_destroy(&state);
		mem.tracking_allocator_destroy(&tracker);
		return;
	}
	for cycle: int = 0; cycle < 35; cycle += 1
	{
		neighbors: [3]physics.Body_Handle;
		expected: [5]physics.Constraint_Info;
		lifecycle_add_joints(t, &state, &neighbors, &expected);
		publication: Commit_Test_Publication;
		commit_test_bind(t, &state, &publication);
		reports: [5]physics.Constraint_Info;
		publication.output.detached = reports[:];
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		testing.expect_value(t, commit_test_apply(&state, &publication, .Detach_And_Report).status, destruction.Commit_Status.Ok);
		testing.expect_value(t, reports, expected);
		commit_test_release(t, &state, &publication);
		for neighbor in neighbors
		{
			testing.expect_value(t, physics.body_remove(&state.world, neighbor), physics.Status.Ok);
		}
		if cycle == 2
		{
			probe.requests = 0;
			probe.fail_at = 1;
		}
		if cycle < 34
		{
			status: physics.Status;
			state.parent, status = physics.body_add(&state.world, state.plan.parent);
			testing.expect_value(t, status, physics.Status.Ok);
			staging_test_refresh(t, &state);
		}
	}
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
	staging_test_destroy(&state);
	testing.expect_value(t, len(tracker.allocation_map), 0);
	mem.tracking_allocator_destroy(&tracker);
}

@(test)
detachment_prefix_survives_repeated_commit_capacity_and_cleanup :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state), physics.Status.Ok)
	{
		return;
	}
	neighbors: [3]physics.Body_Handle;
	first: [5]physics.Constraint_Info;
	lifecycle_add_joints(t, &state, &neighbors, &first);
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	reports: [10]physics.Constraint_Info;
	publication.output.detached = reports[:5];
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication, .Detach_And_Report).status, destruction.Commit_Status.Ok);
	first_event: destruction.Replacement_Event = publication.events[0];
	for neighbor in neighbors
	{
		testing.expect_value(t, physics.body_remove(&state.world, neighbor), physics.Status.Ok);
	}
	state.parent = publication.entries[0].body;
	retired_shape: physics.Shape_Handle = publication.entries[0].owned_shape;
	parent: physics.Body_State;
	status: physics.Status;
	parent, status = physics.body_get(&state.world, state.parent);
	testing.expect_value(t, status, physics.Status.Ok);
	blocker: physics.Body_Handle;
	blocker, status = physics.body_add(&state.world, parent);
	testing.expect_value(t, status, physics.Status.Ok);
	changes: []destruction.Component_Change = split_test_break(t, &state.split, []destruction.Bond_ID{0});
	lifecycle_replan(t, &state, changes, .Reject_Anchored);
	second: [5]physics.Constraint_Info;
	lifecycle_add_joints(t, &state, &neighbors, &second);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	before: [4]destruction.Component_Body = publication.entries;
	testing.expect_value(t, commit_test_apply(&state, &publication, .Detach_And_Report).status, destruction.Commit_Status.Capacity_Missing);
	testing.expect_value(t, publication.entries, before);
	testing.expect_value(t, publication.output.event_count, 1);
	testing.expect_value(t, publication.output.detached_count, 5);
	testing.expect_value(t, publication.events[0], first_event);
	for info, index in first
	{
		testing.expect_value(t, reports[index], info);
	}
	for info in second
	{
		actual: physics.Constraint_Info;
		actual, status = physics.constraint_inspect(&state.world, info.handle);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, actual, info);
	}
	publication.output.detached = reports[:];
	testing.expect_value(t, commit_test_apply(&state, &publication, .Detach_And_Report).status, destruction.Commit_Status.Ok);
	testing.expect_value(t, publication.output.detached_count, 10);
	testing.expect_value(t, publication.output.event_count, 2);
	testing.expect_value(t, publication.events[0], first_event);
	testing.expect_value(t, publication.events[1].detached, destruction.Component_Range{start=5, count=5});
	testing.expect_value(t, publication.events[1].retired_shape, retired_shape);
	testing.expect_value(t, destruction.replacement_output_release(&state.world, &publication.output), destruction.Commit_Status.Cleanup_Blocked);
	testing.expect_value(t, publication.output.detached_count, 10);
	testing.expect_value(t, publication.output.event_count, 2);
	for index: int = 0; index < 5; index += 1
	{
		testing.expect_value(t, reports[index], first[index]);
		testing.expect_value(t, reports[index + 5], second[index]);
	}
	testing.expect_value(t, physics.body_remove(&state.world, blocker), physics.Status.Ok);
	testing.expect_value(t, destruction.replacement_output_release(&state.world, &publication.output), destruction.Commit_Status.Ok);
	testing.expect_value(t, publication.output.detached_count, 0);
	commit_test_release(t, &state, &publication);
	for neighbor in neighbors
	{
		testing.expect_value(t, physics.body_remove(&state.world, neighbor), physics.Status.Ok);
	}
}

@(test)
anchor_wake_capacity_failure_retains_ready_stage_and_source :: proc (t: ^testing.T)
{
	request_limit: int = 0;
	pre_add_failures: int = 0;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracker: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracker, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
		state: Staging_Test_Fixture;
		if !testing.expect_value(t, staging_test_init(t, &state, {procedure=asset_test_allocator, data=&probe},
			anchor_mask=1, anchor_policy=.Fixed), physics.Status.Ok)
		{
			staging_test_destroy(&state);
			mem.tracking_allocator_destroy(&tracker);
			return;
		}
		shape: physics.Shape_Handle;
		status: physics.Status;
		shape, status = physics.shape_add(&state.world, physics.box(0.25, 0.25, 0.25));
		testing.expect_value(t, status, physics.Status.Ok);
		inertia: physics.Body_Inertia;
		inertia, status = physics.shape_inertia(physics.box(0.25, 0.25, 0.25), 1);
		testing.expect_value(t, status, physics.Status.Ok);
		near: [64]physics.Body_Handle;
		for index: int = 0; index < len(near); index += 1
		{
			near[index], status = physics.body_add(&state.world,
				physics.body_dynamic(shape, inertia, state.plan.parent.pose));
			testing.expect_value(t, status, physics.Status.Ok);
		}
		testing.expect_value(t, physics.bodies_sleep_group(&state.world, near[:]), physics.Status.Ok);
		// fill, but do not resize, the actual active set after the island sleeps.
		// its subsequent local awakening has to grow real native active storage
		simulation_value: ^physics.Simulation;
		simulation_value, status = physics.world_borrow_simulation(&state.world);
		testing.expect_value(t, status, physics.Status.Ok);
		capacity: int = simulation.body_set_capacity(&simulation_value.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX]);
		for index: int = 1; index < capacity - 1; index += 1
		{
			_, status = physics.body_add(&state.world, physics.body_shapeless(inertia, physics.pose({f32(index), 1000, 0})));
			testing.expect_value(t, status, physics.Status.Ok);
		}
		staging_test_refresh(t, &state);
		publication: Commit_Test_Publication;
		commit_test_bind(t, &state, &publication);
		testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
		before: [4]destruction.Component_Body = publication.entries;
		probe.requests = 0;
		probe.fail_at = failure;
		result: destruction.Commit_Result = commit_test_apply(&state, &publication);
		if failure == 0
		{
			request_limit = probe.requests;
			testing.expect_value(t, result.status, destruction.Commit_Status.Ok);
			testing.expect(t, request_limit > 0);
		}
		else
		{
			testing.expect_value(t, result.status, destruction.Commit_Status.Structural_Failure);
			testing.expect_value(t, publication.entries, before);
			testing.expect_value(t, publication.output.event_count, 0);
			testing.expect_value(t, publication.output.detached_count, 0);
			staging_test_parent_intact(t, &state);
			probe.fail_at = 0;
			if state.stage.state == .Ready
			{
				// own failed wake/reserve refreshed the epoch. no plan/damage replay
				testing.expect_value(t, result.added, 0);
				pre_add_failures += 1;
			}
			else
			{
				// once awakening succeeds, later native body-add growth can fail.
				// D17 removes that prefix and discards geometry before retry
				testing.expect_value(t, state.stage.state, destruction.Shape_Stage_State.Empty);
				staging_test_refresh(t, &state);
				testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
			}
			testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
		}
		probe.fail_at = 0;
		for body in near
		{
			activation: physics.Body_Activation_State;
			activation, status = physics.body_activation_state(&state.world, body);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, activation, physics.Body_Activation_State.Active);
		}
		commit_test_release(t, &state, &publication);
		staging_test_destroy(&state);
		testing.expect_value(t, len(tracker.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracker);
	}
	testing.expect(t, pre_add_failures > 0);
}

@(test)
mapped_support_teardown_checks_joints_then_wakes_neighbors :: proc (t: ^testing.T)
{
	state: Staging_Test_Fixture;
	defer staging_test_destroy(&state);
	if !testing.expect_value(t, staging_test_init(t, &state, anchor_mask=1, anchor_policy=.Fixed), physics.Status.Ok)
	{
		return;
	}
	publication: Commit_Test_Publication;
	commit_test_bind(t, &state, &publication);
	testing.expect_value(t, staging_test_prepare(&state), destruction.Staging_Status.Ok);
	testing.expect_value(t, commit_test_apply(&state, &publication).status, destruction.Commit_Status.Ok);
	support: physics.Body_Handle = publication.entries[0].body;
	parent: physics.Body_State;
	status: physics.Status;
	parent, status = physics.body_get(&state.world, support);
	testing.expect_value(t, status, physics.Status.Ok);
	shape: physics.Shape_Handle;
	shape, status = physics.shape_add(&state.world, physics.box(0.25, 0.25, 0.25));
	testing.expect_value(t, status, physics.Status.Ok);
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_inertia(physics.box(0.25, 0.25, 0.25), 1);
	testing.expect_value(t, status, physics.Status.Ok);
	neighbor: physics.Body_Handle;
	neighbor, status = physics.body_add(&state.world, physics.body_dynamic(shape, inertia, parent.pose));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.bodies_sleep_group(&state.world, []physics.Body_Handle{neighbor}), physics.Status.Ok);
	joint: physics.Constraint_Handle;
	joint, status = physics.constraint_add_1(&state.world, support,
		physics.One_Body_Linear_Motor{settings=physics.motor_settings(10, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, destruction.body_map_remove(&state.world, &publication.mapping, 0), destruction.Commit_Status.External_Constraint);
	activation: physics.Body_Activation_State;
	activation, status = physics.body_activation_state(&state.world, neighbor);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, activation, physics.Body_Activation_State.Sleeping);
	testing.expect_value(t, publication.entries[0].body, support);
	testing.expect_value(t, physics.constraint_remove(&state.world, joint), physics.Status.Ok);
	testing.expect_value(t, destruction.body_map_remove(&state.world, &publication.mapping, 0), destruction.Commit_Status.Ok);
	activation, status = physics.body_activation_state(&state.world, neighbor);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, activation, physics.Body_Activation_State.Active);
	testing.expect_value(t, publication.entries[0].body, physics.body_handle_invalid());
	commit_test_release(t, &state, &publication);
	testing.expect_value(t, physics.body_remove(&state.world, neighbor), physics.Status.Ok);
	testing.expect_value(t, physics.shape_remove(&state.world, shape), physics.Status.Ok);
}
