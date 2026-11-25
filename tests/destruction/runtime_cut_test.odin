package destruction_tests

import "core:mem"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Runtime_Cut_Test_Fixture :: struct
{
	source: Asset_Test_Fixture,
	metadata: cooking.Cooking_Context,
	worker: destruction.Fracture_Worker,
	jobs: [1]destruction.Fracture_Job,
	publications: [1]destruction.Fracture_Publication,
	pool: physics.Buffer_Pool,
	world: physics.World,
	parent: physics.Body_Handle,
	shape: physics.Shape_Handle,
	original: physics.Body_State,
	cut: destruction.Runtime_Cut,
	output: destruction.Replacement_Output,
	events: [2]destruction.Replacement_Event,
	fragments: [4]destruction.Published_Fragment,
	detached: [4]physics.Constraint_Info,
	extents: physics.Vector3,
	offset: f64,
}

runtime_cut_test_init :: proc (
	t: ^testing.T, f: ^Runtime_Cut_Test_Fixture,
	allocator: mem.Allocator = context.allocator, workers: i32 = 1,
	extents: physics.Vector3 = {1, 1, 1}, offset: f64 = 0.25,
	rotation: physics.Quaternion = {0, 0.25881904, 0, 0.9659258},
	point_count: int = 8,
) -> physics.Status
{
	f.parent = physics.body_handle_invalid();
	f.shape = physics.shape_handle_invalid();
	f.extents = extents;
	f.offset = offset;
	status: physics.Status = cooking.cooking_context_init_with_allocator(&f.source.ctx, allocator, 128);
	if status != .Ok
	{
		return status;
	}
	points: [8]physics.Vector3;
	for index: int = 0; index < 8; index += 1
	{
		// nonzero cooking-input origin must not be applied to the body twice
		points[index] = {17 + f32(2 * (index & 1) - 1) * extents.x,
			-9 + f32(2 * ((index >> 1) & 1) - 1) * extents.y,
			4 + f32(2 * ((index >> 2) & 1) - 1) * extents.z};
	}
	f.source.hull, status = cooking.cook_hull(&f.source.ctx, points[:]);
	if status != .Ok
	{
		return status;
	}
	if point_count > 8
	{
		testing.expect_value(t, cooking.cooked_hull_destroy(&f.source.hull), physics.Status.Ok);
		wide: []physics.Vector3 = make([]physics.Vector3, point_count);
		defer delete(wide);
		for index: int = 0; index < 8; index += 1
		{
			wide[point_count - 8 + index] = {f32(2 * (index & 1) - 1) * extents.x,
				f32(2 * ((index >> 1) & 1) - 1) * extents.y,
				f32(2 * ((index >> 2) & 1) - 1) * extents.z};
		}
		starts: [6]i32 = {0, 4, 8, 12, 16, 20};
		indices: [24]i32 = {0, 4, 6, 2, 1, 3, 7, 5, 0, 1, 5, 4, 2, 6, 7, 3, 0, 2, 3, 1, 4, 5, 7, 6};
		for &index in indices
		{
			index += i32(point_count - 8);
		}
		status = simulation.convex_hull_create(&f.source.hull.hull, raw_data(wide), point_count,
			raw_data(starts[:]), 6, raw_data(indices[:]), 24, &f.source.ctx.pool);
		if status != .Ok
		{
			return status;
		}
		f.source.hull.state = .Ready;
		f.source.hull.owner = &f.source.ctx;
		f.source.hull.center = {17, -9, 4};
		f.source.ctx.live_assets += 1;
	}
	status = cooking.cooking_context_init_with_allocator(&f.metadata, allocator, 128);
	if status != .Ok
	{
		return status;
	}
	status = destruction.fracture_worker_init(&f.worker, allocator, 1, 1 << 30, 128);
	if status != .Ok
	{
		return status;
	}
	status = physics.buffer_pool_init_with_allocator(&f.pool, allocator, 128, 1);
	if status != .Ok
	{
		return status;
	}
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {0, -9.81, 0};
	description.threading.worker_count = workers;
	description.allocator = allocator;
	description.capacity.shapes_per_type = 1;
	status = physics.world_init_with_pool_and_allocation_scope(&f.world, description, &f.pool, .All_Owned);
	if status != .Ok
	{
		return status;
	}
	f.shape, status = physics.shape_import_convex_hull(&f.world, &f.source.hull.hull);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = simulation.convex_hull_inertia(&f.source.hull.hull, 12);
	if status != .Ok
	{
		return status;
	}
	f.original = physics.body_dynamic(f.shape, inertia, physics.pose({10, 20, 30}, rotation),
		physics.velocity({1, 2, -3}, {0.1, -0.2, 0.3}), physics.body_activity(-1, 255));
	f.parent, status = physics.body_add(&f.world, f.original);
	if status != .Ok
	{
		return status;
	}
	request: destruction.Fracture_Request = jobs_test_request();
	request.plane.offset = offset;
	if destruction.fracture_job_prepare(&f.worker, &f.jobs[0], &f.source.hull, request, jobs_test_limits()) != .Ok
	{
		return .Invalid_Description;
	}
	job_status: destruction.Fracture_Job_Status;
	job_status, _ = destruction.fracture_job_advance(&f.jobs[0], 4);
	if job_status != .Ok
	{
		return .Invalid_Description;
	}
	current: [1]destruction.Fracture_Token = {request.token};
	collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(f.jobs[:], current[:], 0, f.publications[:], 1);
	testing.expect_value(t, collection.count, 1);
	f.output = {events=f.events[:], fragments=f.fragments[:], detached=f.detached[:]};
	return .Ok if collection.status == .Ok else .Invalid_Description;
}

runtime_cut_test_prepare :: proc (f: ^Runtime_Cut_Test_Fixture) -> destruction.Runtime_Cut_Status
{
	return destruction.runtime_cut_prepare(&f.world, &f.metadata, f.publications[0],
		f.publications[0].token, f.parent, physics.material_default(), &f.cut);
}

runtime_cut_test_commit :: proc (f: ^Runtime_Cut_Test_Fixture) -> destruction.Runtime_Cut_Status
{
	status: destruction.Runtime_Cut_Status = destruction.runtime_cut_commit(&f.world, &f.cut, f.publications[0].token, &f.output);
	if f.cut.state == .Active
	{
		f.parent = physics.body_handle_invalid();
	}
	return status;
}

runtime_cut_test_destroy :: proc (t: ^testing.T, f: ^Runtime_Cut_Test_Fixture)
{
	if f.cut.state == .Active
	{
		for entry in f.cut.mapping.entries
		{
			if entry.body != physics.body_handle_invalid()
			{
				testing.expect_value(t, physics.body_awaken(&f.world, entry.body), physics.Status.Ok);
			}
		}
		testing.expect_value(t, destruction.runtime_cut_destroy(&f.world, &f.cut), destruction.Runtime_Cut_Status.Ok);
	}
	else if f.cut.state != .Empty
	{
		testing.expect_value(t, destruction.runtime_cut_discard(&f.world, &f.cut), destruction.Runtime_Cut_Status.Ok);
	}
	if f.output.world != nil
	{
		testing.expect_value(t, destruction.replacement_output_release(&f.world, &f.output), destruction.Commit_Status.Ok);
	}
	if f.parent != physics.body_handle_invalid()
	{
		testing.expect_value(t, physics.body_remove(&f.world, f.parent), physics.Status.Ok);
		f.parent = physics.body_handle_invalid();
	}
	if f.shape != physics.shape_handle_invalid()
	{
		testing.expect_value(t, physics.shape_remove(&f.world, f.shape), physics.Status.Ok);
		f.shape = physics.shape_handle_invalid();
	}
	if f.world != nil
	{
		testing.expect_value(t, physics.world_destroy(&f.world), physics.Status.Ok);
	}
	if f.pool.state == .Ready
	{
		testing.expect_value(t, physics.buffer_pool_destroy(&f.pool), physics.Status.Ok);
	}
	if f.jobs[0].worker != nil
	{
		testing.expect_value(t, destruction.fracture_job_release(&f.jobs[0]), destruction.Fracture_Job_Status.Ok);
	}
	if f.worker.ctx.state == .Ready
	{
		testing.expect_value(t, destruction.fracture_worker_destroy(&f.worker), physics.Status.Ok);
	}
	if f.metadata.state == .Ready
	{
		testing.expect_value(t, cooking.cooking_context_destroy(&f.metadata), physics.Status.Ok);
	}
	if f.source.hull.state == .Ready
	{
		testing.expect_value(t, cooking.cooked_hull_destroy(&f.source.hull), physics.Status.Ok);
	}
	if f.source.ctx.state == .Ready
	{
		testing.expect_value(t, cooking.cooking_context_destroy(&f.source.ctx), physics.Status.Ok);
	}
}

// analytic boxes and full f64 matrices, independent of cut/planner mass routines
runtime_cut_test_motion :: proc (t: ^testing.T, f: ^Runtime_Cut_Test_Fixture, parent: physics.Body_State)
{
	r: Split_Test_Matrix = split_test_rotation(parent.pose.orientation);
	linear_momentum, angular_momentum: Split_Test_Vector;
	total_mass: f64 = 0;
	for index: int = 0; index < 2; index += 1
	{
		hx: f64 = f64(f.extents.x);
		length: f64 = hx - f.offset;
		center: f64 = (hx + f.offset) / 2;
		if index == 1
		{
			length = hx + f.offset;
			center = (f.offset - hx) / 2;
		}
		mass: f64 = 12 * length / (2 * hx);
		local: Split_Test_Vector = {center, 0, 0};
		displacement: Split_Test_Vector = split_test_transform(r, local);
		expected_velocity: Split_Test_Vector = split_test_vector(parent.velocity.linear) +
			split_test_cross(split_test_vector(parent.velocity.angular), displacement);
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&f.world, f.cut.mapping.entries[index].body);
		testing.expect_value(t, status, physics.Status.Ok);
		for axis: int = 0; axis < 3; axis += 1
		{
			split_test_close(t, split_test_vector(body.pose.position)[axis], split_test_vector(parent.pose.position)[axis] + displacement[axis], 1);
			split_test_close(t, split_test_vector(body.velocity.linear)[axis], expected_velocity[axis], 1);
		}
		testing.expect_value(t, body.pose.orientation, parent.pose.orientation);
		testing.expect_value(t, body.velocity.angular, parent.velocity.angular);
		split_test_close(t, f64(body.local_inertia.inverse_mass), 1 / mass, 1);
		ly: f64 = 2 * f64(f.extents.y);
		lz: f64 = 2 * f64(f.extents.z);
		tensor: Split_Test_Matrix = {{mass * (ly * ly + lz * lz) / 12, 0, 0},
			{0, mass * (length * length + lz * lz) / 12, 0}, {0, 0, mass * (length * length + ly * ly) / 12}};
		expected_inverse: Split_Test_Matrix = split_test_invert(tensor);
		actual_inverse: Split_Test_Matrix = split_test_matrix(body.local_inertia.inverse_inertia_tensor);
		for row: int = 0; row < 3; row += 1
		{
			for column: int = 0; column < 3; column += 1
			{
				split_test_close(t, actual_inverse[row][column], expected_inverse[row][column], 1);
			}
		}
		actual_mass: f64 = 1 / f64(body.local_inertia.inverse_mass);
		velocity: Split_Test_Vector = split_test_vector(body.velocity.linear);
		linear_momentum += actual_mass * velocity;
		actual_tensor: Split_Test_Matrix = split_test_invert(actual_inverse);
		angular_momentum += split_test_transform(split_test_rotate_tensor(r, actual_tensor), split_test_vector(body.velocity.angular)) +
			split_test_cross(split_test_vector(body.pose.position) - split_test_vector(parent.pose.position), actual_mass * velocity);
		total_mass += actual_mass;
		testing.expect_value(t, f.cut.mapping.entries[index].owned_shape, body.collidable.shape);
	}
	split_test_close(t, total_mass, 12, 12);
	before_linear: Split_Test_Vector = 12 * split_test_vector(parent.velocity.linear);
	before_angular: Split_Test_Vector = split_test_transform(split_test_rotate_tensor(r,
		split_test_invert(split_test_matrix(parent.local_inertia.inverse_inertia_tensor))), split_test_vector(parent.velocity.angular));
	for axis: int = 0; axis < 3; axis += 1
	{
		split_test_close(t, linear_momentum[axis], before_linear[axis], 12);
		split_test_close(t, angular_momentum[axis], before_angular[axis], 12);
	}
}

@(test)
runtime_cut_reuses_atomic_publication_and_motion :: proc (t: ^testing.T)
{
	rotations: [4]physics.Quaternion = {{w=1}, {0, 0.25881904, 0, 0.9659258}, {0.38268343, 0, 0, 0.9238795}, {0, 0, 0.5, 0.8660254}};
	extents: [3]physics.Vector3 = {{1, 1, 1}, {0.5, 2, 1.5}, {2, 0.25, 0.5}};
	for size in extents
	{
		for rotation in rotations
		{
			for fraction in ([2]f64{-0.375, 0.25})
			{
				f: Runtime_Cut_Test_Fixture;
				if !testing.expect_value(t, runtime_cut_test_init(t, &f, extents=size, offset=fraction * f64(size.x), rotation=rotation), physics.Status.Ok)
				{
					runtime_cut_test_destroy(t, &f);
					return;
				}
				testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
				testing.expect_value(t, f.output.event_count, 0);
				old: physics.Body_State;
				status: physics.Status;
				_, status = physics.body_get(&f.world, f.parent);
				testing.expect_value(t, status, physics.Status.Ok);
				parent: physics.Body_Handle = f.parent;
				if testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok)
				{
					old, status = physics.body_get(&f.world, parent);
					testing.expect(t, status != .Ok);
					_ = old;
					testing.expect_value(t, f.output.event_count, 1);
					testing.expect_value(t, f.output.fragment_count, 2);
					testing.expect_value(t, f.events[0].parent, parent);
					testing.expect_value(t, f.events[0].instance, f.cut.id);
					runtime_cut_test_motion(t, &f, f.original);
					testing.expect(t, f.cut.publication.job == nil);
					testing.expect_value(t, f.metadata.live_assets, 0);
				}
				runtime_cut_test_destroy(t, &f);
			}
		}
	}
}

@(test)
runtime_cut_uses_current_motion_and_survives_job_context_release :: proc (t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		f: Runtime_Cut_Test_Fixture;
		if !testing.expect_value(t, runtime_cut_test_init(t, &f, workers=workers), physics.Status.Ok)
		{
			runtime_cut_test_destroy(t, &f);
			return;
		}
		// the body may move while geometry is being prepared. idle admission must
		// use this current pose/motion, never the scheduling-time world transform
		for step: int = 0; step < 8; step += 1
		{
			testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
		}
		parent: physics.Body_State;
		status: physics.Status;
		parent, status = physics.body_get(&f.world, f.parent);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
		if testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok)
		{
			runtime_cut_test_motion(t, &f, parent);
			testing.expect_value(t, destruction.fracture_job_release(&f.jobs[0]), destruction.Fracture_Job_Status.Ok);
			testing.expect_value(t, destruction.fracture_worker_destroy(&f.worker), physics.Status.Ok);
			testing.expect_value(t, cooking.cooking_context_destroy(&f.metadata), physics.Status.Ok);
			asset_test_fixture_destroy(&f.source);
			for step: int = 0; step < 120; step += 1
			{
				testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
			}
			for entry in f.cut.mapping.entries
			{
				body: physics.Body_State;
				body, status = physics.body_get(&f.world, entry.body);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect(t, abs(body.pose.position.y) < 100 && body.pose.position.y < parent.pose.position.y - 10);
				testing.expect(t, body.velocity.linear.y < -10);
			}
		}
		runtime_cut_test_destroy(t, &f);
	}
}

@(test)
runtime_cut_rechecks_token_cancellation_and_native_epoch_at_commit :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 6; variant += 1
	{
		f: Runtime_Cut_Test_Fixture;
		testing.expect_value(t, runtime_cut_test_init(t, &f), physics.Status.Ok);
		testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
		current: destruction.Fracture_Token = f.publications[0].token;
		expected: destruction.Runtime_Cut_Status = .Stale;
		switch variant
		{
			case 0: current.object += 1;
			case 1: current.generation += 1;
			case 2: current.revision += 1;
			case 3:
				destruction.fracture_job_request_cancel(&f.jobs[0]);
				expected = .Cancelled;
			case 4:
				testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
				expected = .Commit_Failed;
			case 5:
				testing.expect_value(t, physics.body_remove(&f.world, f.parent), physics.Status.Ok);
				reused: physics.Body_Handle;
				status: physics.Status;
				reused, status = physics.body_add(&f.world, f.original);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, reused, f.parent);
				expected = .Commit_Failed;
		}
		testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, current, &f.output), expected);
		testing.expect_value(t, f.output.event_count, 0);
		testing.expect_value(t, f.output.fragment_count, 0);
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&f.world, f.parent);
		testing.expect_value(t, status, physics.Status.Ok);
		if variant != 4
		{
			testing.expect_value(t, body, f.original);
		}
		testing.expect_value(t, destruction.runtime_cut_discard(&f.world, &f.cut), destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, f.jobs[0].state, destruction.Fracture_Job_State.Published);
		runtime_cut_test_destroy(t, &f);
	}
}

@(test)
runtime_cut_rejects_noop_unready_geometry_and_physical_mismatch :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 10; variant += 1
	{
		probe: Asset_Allocation_Probe = {backing=context.allocator};
		f: Runtime_Cut_Test_Fixture;
		testing.expect_value(t, runtime_cut_test_init(t, &f, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok);
		expected: destruction.Runtime_Cut_Status = .Job_Not_Ready;
		saved: destruction.Fracture_Publication = f.publications[0];
		invalid_world: physics.World;
		world: ^physics.World = &f.world;
		switch variant
		{
			case 0:
				f.publications[0].state = .No_Cut;
				expected = .No_Cut;
			case 1: f.publications[0].state = .Failed;
			case 2: f.publications[0].sequence += 1;
			case 3: f.publications[0].job = nil;
			case 4:
				f.publications[0].state = .Cancelled;
				expected = .Cancelled;
			case 5:
				f.jobs[0].snapshot.face_vertex_indices.memory[0] = 123;
				expected = .Source_Mismatch;
			case 6, 7:
				changed: physics.Body_State = f.original;
				if variant == 6
				{
					changed.local_inertia = {};
				}
				else
				{
					changed.local_inertia.inverse_mass *= 2;
				}
				testing.expect_value(t, physics.body_apply(&f.world, f.parent, changed), physics.Status.Ok);
				expected = .Physical_Rejected;
			case 8:
				testing.expect_value(t, physics.body_remove(&f.world, f.parent), physics.Status.Ok);
				expected = .Stale;
			case 9:
				world = &invalid_world;
				expected = .Invalid_World;
		}
		requests: int = probe.requests;
		live_assets: int = f.metadata.live_assets;
		reserved_bytes: u64 = f.worker.reserved_bytes;
		testing.expect_value(t, destruction.runtime_cut_prepare(world, &f.metadata, f.publications[0],
			f.publications[0].token, f.parent, physics.material_default(), &f.cut), expected);
		testing.expect_value(t, f.output.event_count, 0);
		if variant >= 8
		{
			testing.expect_value(t, f.cut.state, destruction.Runtime_Cut_State.Empty);
			testing.expect(t, f.cut.publication.job == nil);
			testing.expect_value(t, f.publications[0], saved);
			testing.expect_value(t, f.jobs[0].state, destruction.Fracture_Job_State.Published);
			testing.expect_value(t, f.worker.job_count, 1);
			testing.expect_value(t, f.worker.reserved_bytes, reserved_bytes);
			testing.expect_value(t, f.metadata.live_assets, live_assets);
			testing.expect_value(t, probe.requests, requests);
			testing.expect_value(t, f.output.fragment_count, 0);
			testing.expect_value(t, f.output.detached_count, 0);
			testing.expect(t, f.output.world == nil);
			if variant == 8
			{
				f.parent = physics.body_handle_invalid();
			}
			else
			{
				body: physics.Body_State;
				status: physics.Status;
				body, status = physics.body_get(&f.world, f.parent);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, body, f.original);
			}
		}
		f.publications[0] = saved;
		runtime_cut_test_destroy(t, &f);
	}
}

@(test)
runtime_cut_output_pressure_preserves_prefix_and_ready_job :: proc (t: ^testing.T)
{
	f: Runtime_Cut_Test_Fixture;
	testing.expect_value(t, runtime_cut_test_init(t, &f), physics.Status.Ok);
	defer runtime_cut_test_destroy(t, &f);
	testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
	f.events[0] = {source=99, parent=physics.body_handle_invalid()};
	f.fragments[0] = {component=99, body=physics.body_handle_invalid()};
	f.output.event_count = 1;
	f.output.fragment_count = 1;
	f.output.events = f.events[:1];
	testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Commit_Failed);
	testing.expect_value(t, f.cut.commit_result.status, destruction.Commit_Status.Capacity_Missing);
	testing.expect_value(t, f.cut.stage.state, destruction.Shape_Stage_State.Ready);
	f.output.events = f.events[:];
	f.output.fragments = f.fragments[:2];
	testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Commit_Failed);
	f.output.fragments = f.fragments[:];
	testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, f.output.event_count, 2);
	testing.expect_value(t, f.output.fragment_count, 3);
	testing.expect_value(t, f.events[0].source, destruction.Component_ID(99));
	testing.expect_value(t, f.fragments[0].component, destruction.Component_ID(99));
	testing.expect_value(t, f.events[1].fragments, destruction.Component_Range{start=1, count=2});
	testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.In_Use);
}

@(test)
runtime_cut_joint_policy_uses_common_detachment_reports :: proc (t: ^testing.T)
{
	f: Runtime_Cut_Test_Fixture;
	testing.expect_value(t, runtime_cut_test_init(t, &f), physics.Status.Ok);
	defer runtime_cut_test_destroy(t, &f);
	joint: physics.Constraint_Handle;
	status: physics.Status;
	joint, status = physics.constraint_add_1(&f.world, f.parent,
		physics.One_Body_Linear_Motor{settings=physics.motor_settings(100, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	expected: physics.Constraint_Info;
	expected, status = physics.constraint_inspect(&f.world, joint);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Commit_Failed);
	testing.expect_value(t, f.cut.commit_result.status, destruction.Commit_Status.External_Constraint);
	f.output.detached = nil;
	testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, f.publications[0].token,
		&f.output, .Detach_And_Report), destruction.Runtime_Cut_Status.Commit_Failed);
	testing.expect_value(t, f.cut.commit_result.status, destruction.Commit_Status.Capacity_Missing);
	f.output.detached = f.detached[:];
	testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, f.publications[0].token,
		&f.output, .Detach_And_Report), destruction.Runtime_Cut_Status.Ok);
	f.parent = physics.body_handle_invalid();
	testing.expect_value(t, f.output.detached_count, 1);
	testing.expect_value(t, f.detached[0], expected);
	_, status = physics.constraint_inspect(&f.world, joint);
	testing.expect(t, status != .Ok);
}

@(test)
runtime_cut_blocked_discard_and_live_cleanup_keep_exact_owners :: proc (t: ^testing.T)
{
	for active: int = 0; active < 2; active += 1
	{
		f: Runtime_Cut_Test_Fixture;
		testing.expect_value(t, runtime_cut_test_init(t, &f), physics.Status.Ok);
		testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
		hull: physics.Shape_Handle = f.cut.cache.handles[0];
		if active == 1
		{
			testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok);
		}
		children: [1]physics.Compound_Child = {physics.compound_child(hull, physics.pose())};
		external: physics.Shape_Handle;
		status: physics.Status;
		external, status = physics.shape_import_compound(&f.world, children[:]);
		testing.expect_value(t, status, physics.Status.Ok);
		if active == 0
		{
			testing.expect_value(t, destruction.runtime_cut_discard(&f.world, &f.cut), destruction.Runtime_Cut_Status.Cleanup_Blocked);
			testing.expect(t, f.cut.publication.job != nil);
			testing.expect_value(t, f.cut.asset.state, destruction.Asset_State.Ready);
			testing.expect_value(t, f.cut.cache.handles[0], hull);
		}
		else
		{
			testing.expect_value(t, destruction.runtime_cut_destroy(&f.world, &f.cut), destruction.Runtime_Cut_Status.Cleanup_Blocked);
			testing.expect_value(t, f.cut.mapping.entries[0].body, physics.body_handle_invalid());
			testing.expect_value(t, f.cut.mapping.entries[0].owned_shape, hull);
		}
		testing.expect_value(t, physics.shape_remove(&f.world, external), physics.Status.Ok);
		runtime_cut_test_destroy(t, &f);
	}
}

@(test)
runtime_cut_real_no_cut_is_allocation_free_and_leaves_parent_live :: proc (t: ^testing.T)
{
	probe: Asset_Allocation_Probe = {backing=context.allocator};
	f: Runtime_Cut_Test_Fixture;
	testing.expect_value(t, runtime_cut_test_init(t, &f, {procedure=asset_test_allocator, data=&probe}, offset=2), physics.Status.Ok);
	defer runtime_cut_test_destroy(t, &f);
	testing.expect_value(t, f.publications[0].state, destruction.Fracture_Job_State.No_Cut);
	testing.expect(t, f.publications[0].job == nil);
	probe.requests = 0;
	probe.fail_at = 1;
	testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.No_Cut);
	testing.expect_value(t, f.cut.state, destruction.Runtime_Cut_State.Empty);
	testing.expect_value(t, f.output.event_count, 0);
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&f.world, f.parent);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, body, f.original);
}

@(test)
runtime_cut_allocation_failure_retries_do_not_replay_publication :: proc (t: ^testing.T)
{
	prefix_failures: int = 0;
	for phase: int = 0; phase < 2; phase += 1
	{
		request_count: int = 0;
		for failure: int = 0; failure <= request_count; failure += 1
		{
			tracker: mem.Tracking_Allocator;
			mem.tracking_allocator_init(&tracker, context.allocator);
			probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
			f: Runtime_Cut_Test_Fixture;
			if !testing.expect_value(t, runtime_cut_test_init(t, &f, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
			{
				runtime_cut_test_destroy(t, &f);
				mem.tracking_allocator_destroy(&tracker);
				return;
			}
			// exercise a genuine late add failure rather than only import reserve
			if phase == 1
			{
				simulation_value: ^physics.Simulation;
				status: physics.Status;
				simulation_value, status = physics.world_borrow_simulation(&f.world);
				testing.expect_value(t, status, physics.Status.Ok);
				simulation_value.bodies.minimum_constraint_capacity_per_body = 4097;
				testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
			}
			f.events[0] = {source=71, parent=physics.body_handle_invalid()};
			f.fragments[0] = {component=71, body=physics.body_handle_invalid()};
			f.output.event_count = 1;
			f.output.fragment_count = 1;
			probe.requests = 0;
			probe.fail_at = failure;
			result: destruction.Runtime_Cut_Status;
			if phase == 0
			{
				result = runtime_cut_test_prepare(&f);
			}
			else
			{
				result = runtime_cut_test_commit(&f);
			}
			if failure == 0
			{
				request_count = probe.requests;
				testing.expect(t, request_count > 0);
				testing.expect_value(t, result, destruction.Runtime_Cut_Status.Ok);
				if phase == 0
				{
					testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok);
				}
			}
			else
			{
				testing.expectf(t, result != .Ok, "phase=%d failure=%d result=%v", phase, failure, result);
				if f.cut.commit_result.added > 0
				{
					prefix_failures += 1;
				}
				testing.expect_value(t, f.output.event_count, 1);
				testing.expect_value(t, f.output.fragment_count, 1);
				testing.expect_value(t, f.events[0].source, destruction.Component_ID(71));
				testing.expect_value(t, f.fragments[0].component, destruction.Component_ID(71));
				body: physics.Body_State;
				status: physics.Status;
				body, status = physics.body_get(&f.world, f.parent);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, body, f.original);
				view: physics.Active_Body_View;
				view, status = physics.active_body_view(&f.world);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, view.count, 1);
				// keep the allocator rejecting throughout all rollback/discard work
				testing.expect_value(t, destruction.runtime_cut_discard(&f.world, &f.cut), destruction.Runtime_Cut_Status.Ok);
				testing.expect_value(t, f.jobs[0].state, destruction.Fracture_Job_State.Published);
				testing.expect_value(t, f.metadata.live_assets, 0);
				probe.fail_at = 0;
				testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
				testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok);
			}
			testing.expect_value(t, f.output.event_count, 2);
			testing.expect_value(t, f.output.fragment_count, 3);
			probe.fail_at = 0;
			runtime_cut_test_destroy(t, &f);
			testing.expect_value(t, len(tracker.allocation_map), 0);
			testing.expect_value(t, len(tracker.bad_free_array), 0);
			mem.tracking_allocator_destroy(&tracker);
		}
	}
	testing.expect(t, prefix_failures > 0);
}

@(test)
runtime_cut_warm_prepare_commit_retirement_has_no_allocator_requests :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
	f: Runtime_Cut_Test_Fixture;
	testing.expect_value(t, runtime_cut_test_init(t, &f, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok);
	previous_generation: u64 = 0;
	for cycle: int = 0; cycle <= 64; cycle += 1
	{
		if cycle > 0
		{
			status: physics.Status;
			f.parent, status = physics.body_add(&f.world, f.original);
			testing.expect_value(t, status, physics.Status.Ok);
			request: destruction.Fracture_Request = jobs_test_request(u64(cycle) + 100);
			request.token.generation += u64(cycle);
			request.plane.offset = f.offset;
			testing.expect_value(t, destruction.fracture_job_prepare(&f.worker, &f.jobs[0], &f.source.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
			job_status: destruction.Fracture_Job_Status;
			job_status, _ = destruction.fracture_job_advance(&f.jobs[0], 4);
			testing.expect_value(t, job_status, destruction.Fracture_Job_Status.Ok);
			current: [1]destruction.Fracture_Token = {request.token};
			testing.expect_value(t, destruction.fracture_jobs_collect(f.jobs[:], current[:], 0, f.publications[:], 1).status, destruction.Fracture_Job_Status.Ok);
		}
		testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
		testing.expect(t, f.cut.id.generation > previous_generation);
		previous_generation = f.cut.id.generation;
		testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, destruction.replacement_output_release(&f.world, &f.output), destruction.Commit_Status.Ok);
		testing.expect_value(t, destruction.runtime_cut_destroy(&f.world, &f.cut), destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, destruction.fracture_job_release(&f.jobs[0]), destruction.Fracture_Job_Status.Ok);
		if cycle == 0
		{
			probe.requests = 0;
			probe.fail_at = 1;
		}
	}
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
	runtime_cut_test_destroy(t, &f);
	testing.expect_value(t, len(tracker.allocation_map), 0);
	testing.expect_value(t, len(tracker.bad_free_array), 0);
	mem.tracking_allocator_destroy(&tracker);
}

@(test)
runtime_cut_removes_solved_parent_contacts_and_simulates_imported_halves :: proc (t: ^testing.T)
{
	f: Runtime_Cut_Test_Fixture;
	testing.expect_value(t, runtime_cut_test_init(t, &f, rotation={w=1}), physics.Status.Ok);
	floor_shape: physics.Shape_Handle;
	floor: physics.Static_Handle;
	status: physics.Status;
	floor_shape, status = physics.shape_add(&f.world, physics.box(30, 1, 30));
	testing.expect_value(t, status, physics.Status.Ok);
	floor, status = physics.static_add(&f.world, physics.static_body(floor_shape, physics.pose({10, 0, 30})));
	testing.expect_value(t, status, physics.Status.Ok);
	f.original.pose = physics.pose({10, 1.45, 30});
	f.original.velocity = physics.velocity({0.1, -0.1, 0}, {});
	testing.expect_value(t, physics.body_apply(&f.world, f.parent, f.original), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
	parent: physics.Body_State;
	parent, status = physics.body_get(&f.world, f.parent);
	testing.expect_value(t, status, physics.Status.Ok);
	count: int;
	count, status = physics.body_constraint_count(&f.world, f.parent);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, count > 0);
	testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok);
	runtime_cut_test_motion(t, &f, parent);
	simulation_value: ^physics.Simulation;
	simulation_value, status = physics.world_borrow_simulation(&f.world);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, simulation_value.narrow_phase.pair_cache.mapping.count, 0);
	testing.expect_value(t, simulation_value.solver.active_set.constraint_count, 0);
	for step: int = 0; step < 180; step += 1
	{
		testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
	}
	for entry in f.cut.mapping.entries
	{
		body: physics.Body_State;
		body, status = physics.body_get(&f.world, entry.body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, body.pose.position.y > 0.65 && body.pose.position.y < 2);
		testing.expect(t, abs(body.velocity.linear.y) < 0.2);
	}
	testing.expect_value(t, physics.static_remove(&f.world, floor), physics.Status.Ok);
	testing.expect_value(t, physics.shape_remove(&f.world, floor_shape), physics.Status.Ok);
	runtime_cut_test_destroy(t, &f);
}

@(test)
runtime_cut_transferred_bodies_do_not_pin_preparation_storage :: proc (t: ^testing.T)
{
	probe: Asset_Allocation_Probe = {backing=context.allocator};
	f: Runtime_Cut_Test_Fixture;
	testing.expect_value(t, runtime_cut_test_init(t, &f, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok);
	testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok);
	backing: [2]destruction.Component_Body;
	mapping: destruction.Body_Map;
	status: destruction.Runtime_Cut_Status;
	worker: destruction.Fracture_Worker;
	jobs: [1]destruction.Fracture_Job;
	publications: [1]destruction.Fracture_Publication;
	successor: destruction.Runtime_Cut;
	testing.expect_value(t, destruction.fracture_worker_init(&worker,
		{procedure=asset_test_allocator, data=&probe}, 1, 1 << 30, 128), physics.Status.Ok);
	lease_request: destruction.Fracture_Request = jobs_test_request(101);
	lease_request.token.revision += 1;
	lease_request.source_depth = 1;
	lease_request.mass = f.jobs[0].result.front.mass;
	lease_request.plane = {normal={0, 1, 0}, offset=0.125};
	testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[0],
		&f.jobs[0].result.front.cooked, lease_request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
	lease_status: destruction.Fracture_Job_Status;
	lease_status, _ = destruction.fracture_job_advance(&jobs[0], 4);
	testing.expect_value(t, lease_status, destruction.Fracture_Job_Status.Ok);
	lease_tokens: [1]destruction.Fracture_Token = {lease_request.token};
	collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(jobs[:], lease_tokens[:], 0, publications[:], 1);
	testing.expect_value(t, collection.status, destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, collection.count, 1);
	entries: [2]destruction.Component_Body = f.cut.map_entries;
	testing.expect_value(t, destruction.runtime_cut_prepare(&f.world, &f.metadata, publications[0],
		lease_request.token, entries[0].body, physics.material_default(), &successor, &f.cut.mapping, 0), destruction.Runtime_Cut_Status.Ok);
	requests: int = probe.requests;
	mapping, status = destruction.runtime_cut_take_bodies(&f.cut, backing[:]);
	testing.expect_value(t, status, destruction.Runtime_Cut_Status.In_Use);
	testing.expect_value(t, mapping.state, destruction.Body_Map_State.Empty);
	testing.expect(t, mapping.world == nil && len(mapping.entries) == 0);
	testing.expect_value(t, backing, [2]destruction.Component_Body{});
	testing.expect_value(t, f.cut.state, destruction.Runtime_Cut_State.Active);
	testing.expect_value(t, f.cut.mapping.state, destruction.Body_Map_State.In_Use);
	testing.expect_value(t, f.cut.mapping.world, f.world);
	testing.expect_value(t, f.cut.mapping.instance, f.cut.id);
	testing.expect_value(t, raw_data(f.cut.mapping.entries), raw_data(f.cut.map_entries[:]));
	testing.expect_value(t, f.cut.map_entries, entries);
	testing.expect_value(t, successor.state, destruction.Runtime_Cut_State.Ready);
	testing.expect_value(t, successor.stage.state, destruction.Shape_Stage_State.Ready);
	testing.expect(t, successor.publication.job == &jobs[0]);
	testing.expect_value(t, destruction.runtime_cut_source_status(successor.source), destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, probe.requests, requests);
	testing.expect_value(t, destruction.runtime_cut_discard(&f.world, &successor), destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, f.cut.mapping.state, destruction.Body_Map_State.Ready);
	testing.expect_value(t, f.cut.map_entries, entries);
	testing.expect_value(t, successor.state, destruction.Runtime_Cut_State.Empty);
	testing.expect_value(t, destruction.fracture_job_release(&jobs[0]), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, destruction.fracture_worker_destroy(&worker), physics.Status.Ok);
	mapping, status = destruction.runtime_cut_take_bodies(&f.cut, backing[:1]);
	testing.expect_value(t, status, destruction.Runtime_Cut_Status.Capacity_Missing);
	testing.expect_value(t, f.cut.state, destruction.Runtime_Cut_State.Active);
	mapping, status = destruction.runtime_cut_take_bodies(&f.cut, backing[:]);
	testing.expect_value(t, status, destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, f.cut.state, destruction.Runtime_Cut_State.Empty);
	previous_id: destruction.Instance_ID = mapping.instance;
	previous_bodies: [2]destruction.Component_Body = backing;
	testing.expect_value(t, destruction.fracture_job_release(&f.jobs[0]), destruction.Fracture_Job_Status.Ok);
	world_status: physics.Status;
	f.parent, world_status = physics.body_add(&f.world, f.original);
	testing.expect_value(t, world_status, physics.Status.Ok);
	request: destruction.Fracture_Request = jobs_test_request(101);
	request.token.generation += 1;
	request.plane.offset = f.offset;
	testing.expect_value(t, destruction.fracture_job_prepare(&f.worker, &f.jobs[0], &f.source.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
	job_status: destruction.Fracture_Job_Status;
	job_status, _ = destruction.fracture_job_advance(&f.jobs[0], 4);
	testing.expect_value(t, job_status, destruction.Fracture_Job_Status.Ok);
	current: [1]destruction.Fracture_Token = {request.token};
	testing.expect_value(t, destruction.fracture_jobs_collect(f.jobs[:], current[:], 0, f.publications[:], 1).status, destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok);
	testing.expect(t, f.cut.id.generation > previous_id.generation);
	testing.expect_value(t, backing, previous_bodies);
	testing.expect_value(t, f.events[0].instance, previous_id);
	testing.expect_value(t, f.events[1].instance, f.cut.id);
	testing.expect_value(t, f.output.fragment_count, 4);
	for index: int = 0; index < 2; index += 1
	{
		testing.expect_value(t, destruction.body_map_remove(&f.world, &mapping, destruction.Component_ID(index)), destruction.Commit_Status.Ok);
	}
	runtime_cut_test_destroy(t, &f);
}

@(test)
runtime_cut_large_source_ids_reach_live_native_shapes :: proc (t: ^testing.T)
{
	f: Runtime_Cut_Test_Fixture;
	defer runtime_cut_test_destroy(t, &f);
	if !testing.expect_value(t, runtime_cut_test_init(t, &f, point_count=65544), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, f.jobs[0].snapshot.face_vertex_indices.memory[0], i32(65536));
	testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Ok);
	if !testing.expect_value(t, runtime_cut_test_commit(&f), destruction.Runtime_Cut_Status.Ok)
	{
		return;
	}
	runtime_cut_test_motion(t, &f, f.original);
	hull: ^simulation.Convex_Hull;
	status: physics.Status;
	hull, status = physics.shape_borrow_typed(&f.world, f.cut.mapping.entries[1].owned_shape, simulation.Convex_Hull);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, hull.point_count, i32(65544));
	maximum_index: i32 = 0;
	for index in hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)]
	{
		maximum_index = max(maximum_index, index);
	}
	testing.expect(t, maximum_index > 65535);
}

@(test)
runtime_cut_does_not_guess_compound_or_primitive_source_equivalence :: proc (t: ^testing.T)
{
	for kind: int = 0; kind < 2; kind += 1
	{
		f: Runtime_Cut_Test_Fixture;
		testing.expect_value(t, runtime_cut_test_init(t, &f), physics.Status.Ok);
		replacement: physics.Shape_Handle;
		status: physics.Status;
		if kind == 0
		{
			children: [1]physics.Compound_Child = {physics.compound_child(f.shape, physics.pose())};
			replacement, status = physics.shape_import_compound(&f.world, children[:]);
		}
		else
		{
			replacement, status = physics.shape_add(&f.world, physics.box(2, 2, 2));
		}
		testing.expect_value(t, status, physics.Status.Ok);
		changed: physics.Body_State = f.original;
		changed.collidable.shape = replacement;
		testing.expect_value(t, physics.body_apply(&f.world, f.parent, changed), physics.Status.Ok);
		testing.expect_value(t, runtime_cut_test_prepare(&f), destruction.Runtime_Cut_Status.Source_Mismatch);
		testing.expect_value(t, f.cut.state, destruction.Runtime_Cut_State.Empty);
		testing.expect_value(t, physics.body_apply(&f.world, f.parent, f.original), physics.Status.Ok);
		testing.expect_value(t, physics.shape_remove(&f.world, replacement), physics.Status.Ok);
		runtime_cut_test_destroy(t, &f);
	}
}

// the recut job snapshots the transferred private hull before the first job is freed
Runtime_Recut_Test_Fixture :: struct
{
	first: Runtime_Cut_Test_Fixture,
	worker: destruction.Fracture_Worker,
	jobs: [1]destruction.Fracture_Job,
	publications: [1]destruction.Fracture_Publication,
	mapping: destruction.Body_Map,
	entries: [2]destruction.Component_Body,
	component: destruction.Component_ID,
	parent, sibling: physics.Body_State,
	source, untouched: destruction.Component_Body,
}

runtime_recut_test_init :: proc (
	t: ^testing.T, r: ^Runtime_Recut_Test_Fixture,
	allocator: mem.Allocator = context.allocator, side: int = 0,
	workers: i32 = 1, rotation: physics.Quaternion = {0, 0.25881904, 0, 0.9659258},
) -> physics.Status
{
	f: ^Runtime_Cut_Test_Fixture = &r.first;
	status: physics.Status = runtime_cut_test_init(t, f, allocator, workers, rotation=rotation);
	if status != .Ok
	{
		return status;
	}
	if runtime_cut_test_prepare(f) != .Ok || runtime_cut_test_commit(f) != .Ok
	{
		return .Invalid_Description;
	}
	cut_status: destruction.Runtime_Cut_Status;
	r.mapping, cut_status = destruction.runtime_cut_take_bodies(&f.cut, r.entries[:]);
	if cut_status != .Ok
	{
		return .Invalid_Description;
	}
	r.component = destruction.Component_ID(side);
	r.source = r.entries[side];
	r.untouched = r.entries[1 - side];
	r.parent, status = physics.body_get(&f.world, r.source.body);
	if status != .Ok
	{
		return status;
	}
	r.sibling, status = physics.body_get(&f.world, r.untouched.body);
	if status != .Ok
	{
		return status;
	}
	status = destruction.fracture_worker_init(&r.worker, allocator, 1, 1 << 30, 128);
	if status != .Ok
	{
		return status;
	}
	half: ^cooking.Cooked_Cut_Half = &f.jobs[0].result.front;
	if side == 1
	{
		half = &f.jobs[0].result.back;
	}
	request: destruction.Fracture_Request = jobs_test_request(101);
	request.token.revision += 1;
	request.token.object += u64(side);
	request.source_depth = 1;
	request.mass = half.mass;
	request.plane = {normal={0, 1, 0}, offset=0.125};
	request.plane_id += 1;
	if destruction.fracture_job_prepare(&r.worker, &r.jobs[0], &half.cooked, request, jobs_test_limits()) != .Ok
	{
		return .Invalid_Description;
	}
	// neither a prior publication nor its source context pins native children
	testing.expect_value(t, destruction.fracture_job_release(&f.jobs[0]), destruction.Fracture_Job_Status.Ok);
	job_status: destruction.Fracture_Job_Status;
	job_status, _ = destruction.fracture_job_advance(&r.jobs[0], 4);
	if job_status != .Ok
	{
		return .Invalid_Description;
	}
	current: [1]destruction.Fracture_Token = {request.token};
	collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(r.jobs[:], current[:], 0, r.publications[:], 1);
	return .Ok if collection.status == .Ok && collection.count == 1 else .Invalid_Description;
}

runtime_recut_test_prepare :: proc (r: ^Runtime_Recut_Test_Fixture) -> destruction.Runtime_Cut_Status
{
	f: ^Runtime_Cut_Test_Fixture = &r.first;
	return destruction.runtime_cut_prepare(&f.world, &f.metadata, r.publications[0], r.publications[0].token,
		r.source.body, physics.material_default(), &f.cut, &r.mapping, r.component);
}

runtime_recut_test_destroy :: proc (t: ^testing.T, r: ^Runtime_Recut_Test_Fixture)
{
	f: ^Runtime_Cut_Test_Fixture = &r.first;
	if f.cut.state == .Active
	{
		for entry in f.cut.mapping.entries
		{
			if entry.body != physics.body_handle_invalid()
			{
				testing.expect_value(t, physics.body_awaken(&f.world, entry.body), physics.Status.Ok);
			}
		}
		testing.expect_value(t, destruction.runtime_cut_destroy(&f.world, &f.cut), destruction.Runtime_Cut_Status.Ok);
	}
	else if f.cut.state != .Empty
	{
		testing.expect_value(t, destruction.runtime_cut_discard(&f.world, &f.cut), destruction.Runtime_Cut_Status.Ok);
	}
	if r.mapping.state != .Empty
	{
		for entry, index in r.mapping.entries
		{
			if entry.body != physics.body_handle_invalid()
			{
				testing.expect_value(t, physics.body_awaken(&f.world, entry.body), physics.Status.Ok);
			}
			testing.expect_value(t, destruction.body_map_remove(&f.world, &r.mapping, destruction.Component_ID(index)), destruction.Commit_Status.Ok);
		}
	}
	testing.expect_value(t, destruction.fracture_job_release(&r.jobs[0]), destruction.Fracture_Job_Status.Ok);
	if r.worker.ctx.state == .Ready
	{
		testing.expect_value(t, destruction.fracture_worker_destroy(&r.worker), physics.Status.Ok);
	}
	runtime_cut_test_destroy(t, f);
}

runtime_recut_test_preserved :: proc (t: ^testing.T, r: ^Runtime_Recut_Test_Fixture)
{
	f: ^Runtime_Cut_Test_Fixture = &r.first;
	testing.expect_value(t, r.mapping.entries[int(r.component)], r.source);
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&f.world, r.source.body);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, body, r.parent);
	body, status = physics.body_get(&f.world, r.untouched.body);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, body, r.sibling);
	testing.expect_value(t, f.output.event_count, 1);
	testing.expect_value(t, f.output.fragment_count, 2);
	testing.expect_value(t, f.events[0].retired_shape, physics.shape_handle_invalid());
}

// independent analytic box lengths and full f64 rigid-body conservation. no
// job output masses/centers or implementation-side split helpers are the oracle
runtime_recut_test_motion :: proc (t: ^testing.T, r: ^Runtime_Recut_Test_Fixture, side: int)
{
	f: ^Runtime_Cut_Test_Fixture = &r.first;
	width: f64 = 0.75 if side == 0 else 1.25;
	parent_mass: f64 = 6 * width;
	rotation: Split_Test_Matrix = split_test_rotation(r.parent.pose.orientation);
	p, l: Split_Test_Vector;
	m: f64;
	for entry, half in f.cut.mapping.entries
	{
		length: f64 = 0.875 if half == 0 else 1.125;
		center: f64 = 0.5625 if half == 0 else -0.4375;
		mass: f64 = parent_mass * length / 2;
		tensor: Split_Test_Matrix = {{mass * (length * length + 4) / 12, 0, 0},
			{0, mass * (width * width + 4) / 12, 0}, {0, 0, mass * (width * width + length * length) / 12}};
		expected_inverse: Split_Test_Matrix = split_test_invert(tensor);
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&f.world, entry.body);
		testing.expect_value(t, status, physics.Status.Ok);
		displacement: Split_Test_Vector = split_test_transform(rotation, {0, center, 0});
		expected_velocity: Split_Test_Vector = split_test_vector(r.parent.velocity.linear) +
			split_test_cross(split_test_vector(r.parent.velocity.angular), displacement);
		actual_inverse: Split_Test_Matrix = split_test_matrix(body.local_inertia.inverse_inertia_tensor);
		for axis: int = 0; axis < 3; axis += 1
		{
			split_test_close(t, split_test_vector(body.pose.position)[axis], split_test_vector(r.parent.pose.position)[axis] + displacement[axis], 1);
			split_test_close(t, split_test_vector(body.velocity.linear)[axis], expected_velocity[axis], 1);
			for column: int = 0; column < 3; column += 1
			{
				split_test_close(t, actual_inverse[axis][column], expected_inverse[axis][column], 1);
			}
		}
		split_test_close(t, f64(body.local_inertia.inverse_mass), 1 / mass, 1);
		testing.expect_value(t, body.pose.orientation, r.parent.pose.orientation);
		testing.expect_value(t, body.velocity.angular, r.parent.velocity.angular);
		actual_mass: f64 = 1 / f64(body.local_inertia.inverse_mass);
		momentum: Split_Test_Vector = actual_mass * split_test_vector(body.velocity.linear);
		p += momentum;
		l += split_test_transform(split_test_rotate_tensor(rotation, split_test_invert(actual_inverse)), split_test_vector(body.velocity.angular)) +
			split_test_cross(split_test_vector(body.pose.position) - split_test_vector(r.parent.pose.position), momentum);
		m += actual_mass;
	}
	split_test_close(t, m, parent_mass, parent_mass);
	expected_p: Split_Test_Vector = parent_mass * split_test_vector(r.parent.velocity.linear);
	expected_l: Split_Test_Vector = split_test_transform(split_test_rotate_tensor(rotation,
		split_test_invert(split_test_matrix(r.parent.local_inertia.inverse_inertia_tensor))), split_test_vector(r.parent.velocity.angular));
	for axis: int = 0; axis < 3; axis += 1
	{
		split_test_close(t, p[axis], expected_p[axis], parent_mass);
		split_test_close(t, l[axis], expected_l[axis], parent_mass);
	}
}

@(test)
runtime_recut_preserves_untouched_owned_sibling_and_rigid_motion :: proc (t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		for side: int = 0; side < 2; side += 1
		{
			for rotation in ([3]physics.Quaternion{{w=1}, {0, 0.25881904, 0, 0.9659258}, {0.38268343, 0, 0, 0.9238795}})
			{
				r: Runtime_Recut_Test_Fixture;
				if !testing.expect_value(t, runtime_recut_test_init(t, &r, side=side, workers=workers, rotation=rotation), physics.Status.Ok)
				{
					runtime_recut_test_destroy(t, &r);
					return;
				}
				f: ^Runtime_Cut_Test_Fixture = &r.first;
				testing.expect_value(t, runtime_recut_test_prepare(&r), destruction.Runtime_Cut_Status.Ok);
				testing.expect_value(t, r.mapping.state, destruction.Body_Map_State.In_Use);
				testing.expect_value(t, destruction.body_map_remove(&f.world, &r.mapping, r.component), destruction.Commit_Status.In_Use);
				runtime_recut_test_preserved(t, &r);
				testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, r.publications[0].token, &f.output), destruction.Runtime_Cut_Status.Ok);
				testing.expect_value(t, r.mapping.state, destruction.Body_Map_State.Ready);
				testing.expect_value(t, r.mapping.entries[side].body, physics.body_handle_invalid());
				testing.expect_value(t, r.mapping.entries[side].owned_shape, physics.shape_handle_invalid());
				testing.expect_value(t, r.mapping.entries[1 - side], r.untouched);
				testing.expect_value(t, f.events[1].retired_shape, r.source.owned_shape);
				testing.expect_value(t, f.events[1].parent, r.source.body);
				testing.expect_value(t, f.output.event_count, 2);
				testing.expect_value(t, f.output.fragment_count, 4);
				testing.expect_value(t, f.cut.lineage.parent_token, r.publications[0].token);
				testing.expect_value(t, f.cut.lineage.parent_instance, r.mapping.instance);
				testing.expect_value(t, f.cut.lineage.parent_component, r.component);
				testing.expect_value(t, f.cut.lineage.child_instance, f.cut.id);
				testing.expect_value(t, f.cut.lineage.source_depth, u32(1));
				testing.expect_value(t, f.cut.lineage.plane_id, r.jobs[0].request.plane_id);
				runtime_recut_test_motion(t, &r, side);
				body: physics.Body_State;
				status: physics.Status;
				body, status = physics.body_get(&f.world, r.untouched.body);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, body, r.sibling);
				testing.expect_value(t, destruction.replacement_output_release(&f.world, &f.output), destruction.Commit_Status.Ok);
				testing.expect_value(t, destruction.fracture_job_release(&r.jobs[0]), destruction.Fracture_Job_Status.Ok);
				testing.expect_value(t, destruction.fracture_worker_destroy(&r.worker), physics.Status.Ok);
				for step: int = 0; step < 24; step += 1
				{
					testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
				}
				runtime_recut_test_destroy(t, &r);
			}
		}
	}
}

@(test)
runtime_recut_stale_tokens_and_cancellation_preserve_leased_parent :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 5; variant += 1
	{
		r: Runtime_Recut_Test_Fixture;
		testing.expect_value(t, runtime_recut_test_init(t, &r), physics.Status.Ok);
		f: ^Runtime_Cut_Test_Fixture = &r.first;
		testing.expect_value(t, runtime_recut_test_prepare(&r), destruction.Runtime_Cut_Status.Ok);
		current: destruction.Fracture_Token = r.publications[0].token;
		expected: destruction.Runtime_Cut_Status = .Stale;
		switch variant
		{
			case 0: current.object += 1;
			case 1: current.generation += 1;
			case 2: current.revision += 1;
			case 3:
				destruction.fracture_job_request_cancel(&r.jobs[0]);
				expected = .Cancelled;
			case 4:
				// even identical reapplied state changes the native epoch
				testing.expect_value(t, physics.body_apply(&f.world, r.source.body, r.parent), physics.Status.Ok);
				expected = .Commit_Failed;
		}
		testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, current, &f.output), expected);
		runtime_recut_test_preserved(t, &r);
		testing.expect_value(t, r.mapping.state, destruction.Body_Map_State.In_Use);
		testing.expect_value(t, destruction.runtime_cut_discard(&f.world, &f.cut), destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, r.mapping.state, destruction.Body_Map_State.Ready);
		runtime_recut_test_destroy(t, &r);
	}
}

@(test)
runtime_recut_rejects_changed_mapping_without_losing_ownership :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 6; variant += 1
	{
		r: Runtime_Recut_Test_Fixture;
		testing.expect_value(t, runtime_recut_test_init(t, &r), physics.Status.Ok);
		f: ^Runtime_Cut_Test_Fixture = &r.first;
		testing.expect_value(t, runtime_recut_test_prepare(&r), destruction.Runtime_Cut_Status.Ok);
		// deliberate forbidden mutation tests rejection, not supported concurrent
		// map editing. restore the exact lease before legitimate cleanup/retry
		instance: destruction.Instance_ID = r.mapping.instance;
		entries: []destruction.Component_Body = r.mapping.entries;
		world: physics.World = r.mapping.world;
		alternate: [2]destruction.Component_Body = r.entries;
		// test every bit of both scalar identities without using a synthetic
		// handle to access World storage. restore the sole live owner each time
		for bit: u32 = 0; bit < 32; bit += 1
		{
			r.entries[0].body.value = i32(u32(r.source.body.value) ~ (u32(1) << bit));
			testing.expect_value(t, destruction.runtime_cut_source_status(f.cut.source), destruction.Runtime_Cut_Status.Stale);
			r.entries[0] = r.source;
			r.entries[0].owned_shape.packed = r.source.owned_shape.packed ~ (u32(1) << bit);
			testing.expect_value(t, destruction.runtime_cut_source_status(f.cut.source), destruction.Runtime_Cut_Status.Stale);
			r.entries[0] = r.source;
			testing.expect_value(t, destruction.runtime_cut_source_status(f.cut.source), destruction.Runtime_Cut_Status.Ok);
		}
		switch variant
		{
			case 0: r.mapping.instance.generation += 1;
			case 1: r.mapping.entries = alternate[:];
			case 2: r.mapping.entries = r.entries[:1];
			case 3: r.entries[0].body = physics.body_handle_invalid();
			case 4: r.entries[0].owned_shape = physics.shape_handle_invalid();
			case 5: r.mapping.world = nil;
		}
		testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, r.publications[0].token, &f.output), destruction.Runtime_Cut_Status.Stale);
		testing.expect_value(t, destruction.runtime_cut_discard(&f.world, &f.cut), destruction.Runtime_Cut_Status.Cleanup_Blocked);
		testing.expect_value(t, f.output.event_count, 1);
		r.mapping.instance = instance;
		r.mapping.entries = entries;
		r.mapping.world = world;
		r.entries[0] = r.source;
		runtime_recut_test_preserved(t, &r);
		testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, r.publications[0].token, &f.output), destruction.Runtime_Cut_Status.Ok);
		runtime_recut_test_destroy(t, &r);
	}
}

@(test)
runtime_recut_output_backpressure_and_retirement_reference_retry :: proc (t: ^testing.T)
{
	r: Runtime_Recut_Test_Fixture;
	testing.expect_value(t, runtime_recut_test_init(t, &r), physics.Status.Ok);
	f: ^Runtime_Cut_Test_Fixture = &r.first;
	// an external shape reference deliberately prevents registry deletion after
	// the old body is gone. the exact output event must retain that obligation
	children: [1]physics.Compound_Child = {physics.compound_child(r.source.owned_shape, physics.pose())};
	external: physics.Shape_Handle;
	status: physics.Status;
	external, status = physics.shape_import_compound(&f.world, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, runtime_recut_test_prepare(&r), destruction.Runtime_Cut_Status.Ok);
	for capacity: int = 0; capacity < 2; capacity += 1
	{
		if capacity == 0
		{
			f.output.events = f.events[:1];
		}
		else
		{
			f.output.events = f.events[:];
			f.output.fragments = f.fragments[:3];
		}
		testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, r.publications[0].token, &f.output), destruction.Runtime_Cut_Status.Commit_Failed);
		testing.expect_value(t, f.cut.commit_result.status, destruction.Commit_Status.Capacity_Missing);
		testing.expect_value(t, f.cut.mapping.entries[0].owned_shape, physics.shape_handle_invalid());
		testing.expect_value(t, f.cut.stage.state, destruction.Shape_Stage_State.Ready);
		runtime_recut_test_preserved(t, &r);
	}
	f.output.fragments = f.fragments[:];
	testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, r.publications[0].token, &f.output), destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, destruction.replacement_output_release(&f.world, &f.output), destruction.Commit_Status.Cleanup_Blocked);
	testing.expect_value(t, f.events[1].retired_shape, r.source.owned_shape);
	testing.expect_value(t, f.output.event_count, 2);
	testing.expect_value(t, r.entries[0].body, physics.body_handle_invalid());
	// recycle the retired native body number. emptying the old map entry makes
	// teardown a no-op, rather than accidentally deleting this unrelated body
	reused: physics.Body_Handle;
	reused, status = physics.body_add(&f.world, r.parent);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, reused, r.source.body);
	testing.expect_value(t, destruction.body_map_remove(&f.world, &r.mapping, 0), destruction.Commit_Status.Ok);
	_, status = physics.body_get(&f.world, reused);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.body_remove(&f.world, reused), physics.Status.Ok);
	testing.expect_value(t, physics.shape_remove(&f.world, external), physics.Status.Ok);
	testing.expect_value(t, destruction.replacement_output_release(&f.world, &f.output), destruction.Commit_Status.Ok);
	testing.expect_value(t, f.output.event_count, 0);
	testing.expect_value(t, destruction.replacement_output_release(&f.world, &f.output), destruction.Commit_Status.Ok);
	runtime_recut_test_destroy(t, &r);
}

@(test)
runtime_recut_failed_allocations_keep_source_and_prior_events :: proc (t: ^testing.T)
{
	prefix_failures: int = 0;
	for phase: int = 0; phase < 2; phase += 1
	{
		request_count: int = 0;
		for failure: int = 0; failure <= request_count; failure += 1
		{
			tracker: mem.Tracking_Allocator;
			mem.tracking_allocator_init(&tracker, context.allocator);
			probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
			r: Runtime_Recut_Test_Fixture;
			if !testing.expect_value(t, runtime_recut_test_init(t, &r, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
			{
				runtime_recut_test_destroy(t, &r);
				mem.tracking_allocator_destroy(&tracker);
				return;
			}
			f: ^Runtime_Cut_Test_Fixture = &r.first;
			if phase == 1
			{
				simulation_value: ^physics.Simulation;
				status: physics.Status;
				simulation_value, status = physics.world_borrow_simulation(&f.world);
				testing.expect_value(t, status, physics.Status.Ok);
				simulation_value.bodies.minimum_constraint_capacity_per_body = 4097;
				testing.expect_value(t, runtime_recut_test_prepare(&r), destruction.Runtime_Cut_Status.Ok);
			}
			probe.requests = 0;
			probe.fail_at = failure;
			result: destruction.Runtime_Cut_Status;
			if phase == 0
			{
				result = runtime_recut_test_prepare(&r);
			}
			else
			{
				result = destruction.runtime_cut_commit(&f.world, &f.cut, r.publications[0].token, &f.output);
			}
			if failure == 0
			{
				request_count = probe.requests;
				testing.expect(t, request_count > 0);
				testing.expect_value(t, result, destruction.Runtime_Cut_Status.Ok);
				if phase == 0
				{
					testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, r.publications[0].token, &f.output), destruction.Runtime_Cut_Status.Ok);
				}
			}
			else
			{
				testing.expectf(t, result != .Ok, "recut phase=%d failure=%d result=%v", phase, failure, result);
				if f.cut.commit_result.added > 0
				{
					prefix_failures += 1;
				}
				runtime_recut_test_preserved(t, &r);
				view: physics.Active_Body_View;
				status: physics.Status;
				view, status = physics.active_body_view(&f.world);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, view.count, 2);
				testing.expect_value(t, destruction.runtime_cut_discard(&f.world, &f.cut), destruction.Runtime_Cut_Status.Ok);
				testing.expect_value(t, r.mapping.state, destruction.Body_Map_State.Ready);
				testing.expect_value(t, f.metadata.live_assets, 0);
				probe.fail_at = 0;
				testing.expect_value(t, runtime_recut_test_prepare(&r), destruction.Runtime_Cut_Status.Ok);
				testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, r.publications[0].token, &f.output), destruction.Runtime_Cut_Status.Ok);
			}
			testing.expect_value(t, f.output.event_count, 2);
			testing.expect_value(t, f.events[1].retired_shape, r.source.owned_shape);
			probe.fail_at = 0;
			runtime_recut_test_destroy(t, &r);
			testing.expect_value(t, len(tracker.allocation_map), 0);
			testing.expect_value(t, len(tracker.bad_free_array), 0);
			mem.tracking_allocator_destroy(&tracker);
		}
	}
	testing.expect(t, prefix_failures > 0);
}

@(test)
runtime_recut_warm_staging_discard_is_allocation_free_at_high_component_id :: proc (t: ^testing.T)
{
	probe: Asset_Allocation_Probe = {backing=context.allocator};
	r: Runtime_Recut_Test_Fixture;
	testing.expect_value(t, runtime_recut_test_init(t, &r, {procedure=asset_test_allocator, data=&probe}), physics.Status.Ok);
	f: ^Runtime_Cut_Test_Fixture = &r.first;
	wide: []destruction.Component_Body = make([]destruction.Component_Body, 65540);
	defer delete(wide);
	for &entry in wide
	{
		entry.body = physics.body_handle_invalid();
	}
	wide[0] = r.untouched;
	wide[65539] = r.source;
	r.entries = {};
	r.mapping.entries = wide;
	r.component = 65539;
	for cycle: int = 0; cycle <= 64; cycle += 1
	{
		testing.expect_value(t, runtime_recut_test_prepare(&r), destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, destruction.runtime_cut_discard(&f.world, &f.cut), destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, wide[0], r.untouched);
		testing.expect_value(t, wide[65539], r.source);
		if cycle == 0
		{
			probe.requests = 0;
			probe.fail_at = 1;
		}
	}
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
	testing.expect_value(t, runtime_recut_test_prepare(&r), destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, r.publications[0].token, &f.output), destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, wide[65539].body, physics.body_handle_invalid());
	testing.expect_value(t, f.cut.lineage.parent_component, destruction.Component_ID(65539));
	testing.expect_value(t, wide[0], r.untouched);
	for entry in wide[1:65539]
	{
		testing.expect_value(t, entry.body, physics.body_handle_invalid());
		testing.expect_value(t, entry.owned_shape, physics.shape_handle_invalid());
	}
	runtime_recut_test_destroy(t, &r);
}

@(test)
runtime_recut_checks_private_ownership_before_locking_source :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 7; variant += 1
	{
		r: Runtime_Recut_Test_Fixture;
		testing.expect_value(t, runtime_recut_test_init(t, &r), physics.Status.Ok);
		f: ^Runtime_Cut_Test_Fixture = &r.first;
		world: physics.World = r.mapping.world;
		expected: destruction.Runtime_Cut_Status = .Source_Mismatch;
		switch variant
		{
			case 0: r.entries[0].owned_shape = physics.shape_handle_invalid();
			case 1: r.entries[0].owned_shape = r.untouched.owned_shape;
			case 2: r.entries[0].body = r.untouched.body;
			case 3:
				r.component = -1;
				expected = .Stale;
			case 4:
				r.component = 2;
				expected = .Stale;
			case 5:
				r.mapping.world = nil;
				expected = .Stale;
			case 6:
				r.mapping.state = .In_Use;
				expected = .In_Use;
		}
		testing.expect_value(t, runtime_recut_test_prepare(&r), expected);
		testing.expect_value(t, f.cut.state, destruction.Runtime_Cut_State.Empty);
		testing.expect_value(t, f.metadata.live_assets, 0);
		r.entries[0] = r.source;
		r.component = 0;
		r.mapping.world = world;
		r.mapping.state = .Ready;
		runtime_recut_test_preserved(t, &r);
		runtime_recut_test_destroy(t, &r);
	}
}

@(test)
runtime_recut_tree_keeps_lineage_after_jobs_and_workspace_reuse :: proc (t: ^testing.T)
{
	r: Runtime_Recut_Test_Fixture;
	testing.expect_value(t, runtime_recut_test_init(t, &r, workers=4), physics.Status.Ok);
	f: ^Runtime_Cut_Test_Fixture = &r.first;
	worker: destruction.Fracture_Worker;
	testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 2, 1 << 30, 128), physics.Status.Ok);
	jobs: [3]destruction.Fracture_Job;
	publications: [3]destruction.Fracture_Publication;
	maps: [4]destruction.Body_Map;
	backing: [4][2]destruction.Component_Body;
	receipts: [4]destruction.Runtime_Cut_Lineage;
	publication: destruction.Fracture_Publication = r.publications[0];
	source_map: ^destruction.Body_Map = &r.mapping;
	source_component: destruction.Component_ID = r.component;
	previous_job: ^destruction.Fracture_Job = &r.jobs[0];
	for turn: int = 0; turn < 4; turn += 1
	{
		if turn > 0
		{
			request: destruction.Fracture_Request = previous_job.request;
			request.sequence += 1;
			request.token.generation += 1;
			request.token.revision += 1;
			request.plane_id += 1;
			request.source_depth += 1;
			request.mass = previous_job.result.back.mass;
			request.plane.offset = 0;
			request.plane.normal = {0, 0, 1};
			if turn == 2
			{
				request.plane.normal = {1, 0, 0};
			}
			if turn == 3
			{
				request.plane.normal = {0, 1, 0};
			}
			testing.expect_value(t, destruction.fracture_job_prepare(&worker, &jobs[turn - 1],
				&previous_job.result.back.cooked, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
			testing.expect_value(t, destruction.fracture_job_release(previous_job), destruction.Fracture_Job_Status.Ok);
			previous_job = &jobs[turn - 1];
			job_status: destruction.Fracture_Job_Status;
			job_status, _ = destruction.fracture_job_advance(previous_job, 4);
			testing.expect_value(t, job_status, destruction.Fracture_Job_Status.Ok);
			current: [1]destruction.Fracture_Token = {request.token};
			testing.expect_value(t, destruction.fracture_jobs_collect(jobs[turn - 1:turn], current[:], 0,
				publications[turn - 1:turn], 1).status, destruction.Fracture_Job_Status.Ok);
			publication = publications[turn - 1];
			source_map = &maps[turn - 1];
			source_component = 1;
		}
		source: destruction.Component_Body = source_map.entries[int(source_component)];
		sibling: destruction.Component_Body = source_map.entries[1 - int(source_component)];
		sibling_state: physics.Body_State;
		status: physics.Status;
		sibling_state, status = physics.body_get(&f.world, sibling.body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, destruction.runtime_cut_prepare(&f.world, &f.metadata, publication, publication.token,
			source.body, physics.material_default(), &f.cut, source_map, source_component), destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, destruction.runtime_cut_commit(&f.world, &f.cut, publication.token, &f.output), destruction.Runtime_Cut_Status.Ok);
		receipts[turn] = f.cut.lineage;
		testing.expect_value(t, receipts[turn].parent_component, source_component);
		testing.expect_value(t, receipts[turn].parent_instance, source_map.instance);
		testing.expect_value(t, receipts[turn].parent_token, publication.token);
		testing.expect_value(t, receipts[turn].source_depth, u32(turn + 1));
		cut_status: destruction.Runtime_Cut_Status;
		maps[turn], cut_status = destruction.runtime_cut_take_bodies(&f.cut, backing[turn][:]);
		testing.expect_value(t, cut_status, destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, receipts[turn].child_instance, maps[turn].instance);
		testing.expect_value(t, source_map.entries[int(source_component)].body, physics.body_handle_invalid());
		testing.expect_value(t, source_map.entries[1 - int(source_component)], sibling);
		testing.expect_value(t, f.output.events[int(f.output.event_count) - 1].retired_shape, source.owned_shape);
		testing.expect_value(t, destruction.replacement_output_release(&f.world, &f.output), destruction.Commit_Status.Ok);
		actual: physics.Body_State;
		actual, status = physics.body_get(&f.world, sibling.body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, actual, sibling_state);
	}
	testing.expect_value(t, destruction.fracture_job_release(previous_job), destruction.Fracture_Job_Status.Ok);
	testing.expect_value(t, destruction.fracture_worker_destroy(&worker), physics.Status.Ok);
	testing.expect_value(t, destruction.fracture_worker_destroy(&r.worker), physics.Status.Ok);
	// receipts contain no job/owner pointers. reused buffers did not alter them
	for receipt, index in receipts
	{
		testing.expect_value(t, receipt.sequence, u64(101 + index));
		testing.expect_value(t, receipt.plane_id, u64(0x8899_aabb_ccdd_ef00) + u64(index));
		if index > 0
		{
			testing.expect_value(t, receipt.parent_instance, receipts[index - 1].child_instance);
			testing.expect(t, receipt.parent_token.revision > receipts[index - 1].parent_token.revision);
			testing.expect(t, receipt.child_instance.generation > receipts[index - 1].child_instance.generation);
		}
	}
	mass: f64 = 0;
	live: int = 0;
	for mapping in maps
	{
		for entry in mapping.entries
		{
			if entry.body == physics.body_handle_invalid()
			{
				continue;
			}
			body: physics.Body_State;
			status: physics.Status;
			body, status = physics.body_get(&f.world, entry.body);
			testing.expect_value(t, status, physics.Status.Ok);
			mass += 1 / f64(body.local_inertia.inverse_mass);
			live += 1;
		}
	}
	split_test_close(t, mass, 4.5, 4.5);
	testing.expect_value(t, live, 5);
	for step: int = 0; step < 120; step += 1
	{
		testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
	}
	for &mapping in maps
	{
		for entry, index in mapping.entries
		{
			if entry.body != physics.body_handle_invalid()
			{
				testing.expect_value(t, physics.body_awaken(&f.world, entry.body), physics.Status.Ok);
			}
			testing.expect_value(t, destruction.body_map_remove(&f.world, &mapping, destruction.Component_ID(index)), destruction.Commit_Status.Ok);
		}
	}
	runtime_recut_test_destroy(t, &r);
}
