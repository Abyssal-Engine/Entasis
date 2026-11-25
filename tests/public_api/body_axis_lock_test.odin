package public_api_tests

import core_math "core:math"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
body_axis_locks_all_masks_full_and_partial_bundles :: proc (t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		d: physics.World_Description = small_world_description();
		d.gravity = {};
		d.damping = {};
		d.threading.worker_count = workers;
		d.solve.velocity_iterations = 8;
		world: physics.World;
		if !testing.expect_value(t, physics.world_init(&world, d), physics.Status.Ok)
		{
			return;
		}
		defer physics.world_destroy(&world);
		testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
		bodies: [63]physics.Body_Handle;
		for mask in 1 ..< 64
		{
			body: physics.Body_Description = physics.body_shapeless({inverse_mass=1, inverse_inertia_tensor={xx=1, yy=1, zz=1}},
				physics.pose({f32(mask)*10, 0, 0}), physics.velocity({1, 2, 3}, {0.2, 0.3, 0.4}), physics.body_activity(-1, 255));
			bodies[mask-1], _ = physics.body_add(&world, body);
			lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(body.pose);
			lock.linear_axes = transmute(physics.Body_Lock_Axes)u8(mask & 7);
			lock.angular_axes = transmute(physics.Body_Lock_Axes)u8(mask >> 3);
			if !testing.expect_value(t, physics.body_set_axis_lock(&world, bodies[mask-1], lock), physics.Status.Ok)
			{
				return;
			}
			read: physics.Body_Axis_Lock;
			status: physics.Status;
			read, status = physics.body_get_axis_lock(&world, bodies[mask-1]);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, read, lock);
		}
		dt: f32 = 1.0/64;
		testing.expect_value(t, physics.world_step(&world, dt), physics.Status.Ok);
		spring: physics.Spring_Settings = physics.spring_settings(30, 1);
		w_dt: f32 = spring.angular_frequency*dt;
		softness: f32 = 1/(1+w_dt*(w_dt+spring.twice_damping_ratio));
		for mask in 1 ..< 64
		{
			actual: physics.Body_Description;
			status: physics.Status;
			actual, status = physics.body_get(&world, bodies[mask-1]);
			testing.expect_value(t, status, physics.Status.Ok);
			linear: [3]f32 = {actual.velocity.linear.x, actual.velocity.linear.y, actual.velocity.linear.z};
			angular: [3]f32 = {actual.velocity.angular.x, actual.velocity.angular.y, actual.velocity.angular.z};
			for axis in 0 ..< 3
			{
				linear_expected: f32 = f32(axis+1)*(softness if mask & (1<<uint(axis)) != 0 else 1);
				angular_expected: f32 = (f32(axis)+2)*0.1*(softness if mask & (8<<uint(axis)) != 0 else 1);
				testing.expect(t, abs(linear[axis]-linear_expected)<3e-5);
				testing.expect(t, abs(angular[axis]-angular_expected)<3e-5);
			}
		}
	}
}

@(test)
body_axis_lock_lifetime_sleep_reuse_and_disable :: proc (t: ^testing.T)
{
	d: physics.World_Description = small_world_description();
	d.gravity={};
	d.damping={};
	world:physics.World;
	if !testing.expect_value(t, physics.world_init(&world, d), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	body: physics.Body_Handle;
	body, _ = body_control_test_body(&world);
	lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(physics.pose({}));
	lock.linear_axes={.X, .Y, .Z};
	lock.angular_axes={.X, .Y, .Z};
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
	joint: physics.Constraint_Handle;
	status: physics.Status;
	joint, status = physics.constraint_add_1(&world, body, physics.One_Body_Angular_Motor{target_velocity={}, settings=physics.motor_settings(10, 0)});
	testing.expect_value(t, status, physics.Status.Ok);
	// caller-selected group sleeping is explicitly for disconnected bodies.
	// locks must not make an unsupported migration silently lose joints
	testing.expect_value(t, physics.bodies_sleep_group(&world, []physics.Body_Handle{body}), physics.Status.Invalid_Argument);
	_, status=physics.constraint_inspect(&world, joint);
	testing.expect_value(t, status, physics.Status.Ok);
	body_axis_lock_test_sleep(t, &world, body);
	read: physics.Body_Axis_Lock;
	get_status: physics.Status;
	read, get_status = physics.body_get_axis_lock(&world, body);
	testing.expect_value(t, get_status, physics.Status.Ok);
	testing.expect_value(t, read, lock);
	sleeping: bool;
	sleeping, _ = physics.body_is_sleeping(&world, body);
	testing.expect(t, sleeping);
	testing.expect_value(t, physics.body_clear_axis_lock(&world, body), physics.Status.Ok);
	_, get_status=physics.body_get_axis_lock(&world, body);
	testing.expect_value(t, get_status, physics.Status.Not_Found);
	info: physics.Constraint_Info;
	info_status: physics.Status;
	info, info_status = physics.constraint_inspect(&world, joint);
	_ = info;
	testing.expect_value(t, info_status, physics.Status.Ok);
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
	body_axis_lock_test_sleep(t, &world, body);
	testing.expect_value(t, physics.world_disable_body_control(&world), physics.Status.Ok);
	_, info_status=physics.constraint_inspect(&world, joint);
	testing.expect_value(t, info_status, physics.Status.Ok);
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	_, get_status=physics.body_get_axis_lock(&world, body);
	testing.expect_value(t, get_status, physics.Status.Not_Found);
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_inertia(&world, body, {}), physics.Status.Ok);
	_, get_status=physics.body_get_axis_lock(&world, body);
	testing.expect_value(t, get_status, physics.Status.Not_Found);
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Invalid_Argument);
	inertia: physics.Body_Inertia;
	inertia, _ = physics.shape_inertia(physics.sphere(1), 2);
	testing.expect_value(t, physics.body_set_inertia(&world, body, inertia), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
	testing.expect_value(t, physics.body_remove(&world, body), physics.Status.Ok);
	reused: physics.Body_Handle;
	reused, _ = body_control_test_body(&world);
	testing.expect_value(t, reused, body);
	_, get_status=physics.body_get_axis_lock(&world, reused);
	testing.expect_value(t, get_status, physics.Status.Not_Found);
	testing.expect_value(t, physics.body_set_axis_lock(&world, reused, lock), physics.Status.Ok);
	testing.expect_value(t, physics.world_clear(&world), physics.Status.Ok);
}

@(test)
body_axis_lock_reference_frame_and_coupled_contacts :: proc (t: ^testing.T)
{
	for substeps in ([2]i32{1, 4})
	{
		d: physics.World_Description = small_world_description();
		d.gravity={0, -9.81, 0};
		d.damping={};
		d.solve.substeps=substeps;
		d.solve.velocity_iterations=16;
		world:physics.World;
		if !testing.expect_value(t, physics.world_init(&world, d), physics.Status.Ok)
		{
			return;
		}
		defer physics.world_destroy(&world);
		testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
		body: physics.Body_Handle;
		body, _ = body_control_test_body(&world, {0, 5, 0});
		orientation:physics.Quaternion={0, 0, 0.70710677, 0.70710677};
		testing.expect_value(t, physics.body_set_pose(&world, body, physics.pose({0, 5, 0}, orientation)), physics.Status.Ok);
		lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(physics.pose({0, 5, 0}, orientation));
		lock.linear_axes={.Y};
		lock.angular_axes={.X};
		testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
		// reference X rotates onto world Y. torque about Y must react, while
		// translation X remains unconstrained. contacts push from below
		visitor: physics.Body_Handle;
		visitor, _ = body_control_test_body(&world, {0, 3.1, 0});
		testing.expect_value(t, physics.body_set_velocity(&world, visitor, physics.velocity({0, 3, 0}, {})), physics.Status.Ok);
		for step in 0 ..< 120
		{
			_ = step;
			testing.expect_value(t, physics.body_add_force(&world, body, {1, 0, 0}), physics.Status.Ok);
			testing.expect_value(t, physics.body_add_torque(&world, body, {0, 1, 0}), physics.Status.Ok);
			testing.expect_value(t, physics.world_step(&world, 1.0/120), physics.Status.Ok);
		}
		actual: physics.Body_Description;
		status: physics.Status;
		actual, status = physics.body_get(&world, body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, abs(actual.pose.position.y-5)<0.02);
		testing.expect(t, actual.pose.position.x>0.15);
		testing.expect(t, abs(actual.velocity.angular.y)<0.02);
		testing.expect_value(t, physics.body_clear_axis_lock(&world, body), physics.Status.Ok);
		for step in 0 ..< 30
		{
			_ = step;
			testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok);
		}
		actual, status=physics.body_get(&world, body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, actual.pose.position.y<4.5);
	}
}

body_axis_lock_test_sleep :: proc (t: ^testing.T, world: ^physics.World, body: physics.Body_Handle)
{
	testing.expect_value(t, physics.body_set_activity(world, body, physics.body_activity(0.1, 1)), physics.Status.Ok);
	for _ in 0 ..< 512
	{
		testing.expect_value(t, physics.world_step(world, 1.0/64), physics.Status.Ok);
		sleeping: bool;
		status: physics.Status;
		sleeping, status = physics.body_is_sleeping(world, body);
		testing.expect_value(t, status, physics.Status.Ok);
		if sleeping
		{
			return;
		}
	}
	testing.expect(t, false, "constrained body did not sleep");
}

@(test)
body_axis_lock_fallback_substeps_and_reanchor :: proc (t: ^testing.T)
{
	for substeps in ([2]i32{1, 4})
	{
		description: physics.World_Description = small_world_description();
		description.gravity = {};
		description.damping = {};
		description.threading.worker_count = 2;
		description.solve = {velocity_iterations=8, substeps=substeps, fallback_batch_threshold=1};
		world:physics.World;
		if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
		{
			return;
		}
		defer physics.world_destroy(&world);
		testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
		bodies:[9]physics.Body_Handle;
		for index in 0..<len(bodies)
		{
			body: physics.Body_Handle;
			status: physics.Status;
			body, status = body_control_test_body(&world, {f32(index)*8, 0, 0});
			testing.expect_value(t, status, physics.Status.Ok);
			bodies[index]=body;
			_, status=physics.constraint_add_1(&world, body, physics.One_Body_Angular_Motor{target_velocity={}, settings=physics.motor_settings(1, 0)});
			testing.expect_value(t, status, physics.Status.Ok);
			lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(physics.pose({f32(index)*8, 0, 0}));
			lock.linear_axes={.Y};
			testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
		}
		simulation_value: ^simulation.Simulation;
		simulation_value, _ = physics.world_borrow_simulation(&world);
		testing.expect_value(t, simulation_value.solver.sequential_batch.constraint_count, i32(9));
		for _ in 0..<32
		{
			for body in bodies
			{
				testing.expect_value(t, physics.body_add_force(&world, body, {2, 8, 0}, .Acceleration), physics.Status.Ok);
			}
			testing.expect_value(t, physics.world_step(&world, 1.0/64), physics.Status.Ok);
		}
		for body in bodies
		{
			value: physics.Body_Description;
			value, _ = physics.body_get(&world, body);
			testing.expect(t, abs(value.pose.position.y)<0.01);
			testing.expect(t, value.velocity.linear.x>0.99);
			lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(value.pose);
			lock.linear_axes={.X};
			testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
			restored: physics.Body_Axis_Lock;
			status: physics.Status;
			restored, status = physics.body_get_axis_lock(&world, body);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, restored, lock);
		}
		testing.expect_value(t, physics.world_disable_body_control(&world), physics.Status.Ok);
		testing.expect_value(t, simulation_value.solver.active_set.constraint_count, i32(9));
		testing.expect_value(t, simulation_value.solver.sequential_batch.constraint_count, i32(0));
	}
}

@(test)
body_axis_lock_orientation_error_validation_and_zero_mask :: proc (t: ^testing.T)
{
	d: physics.World_Description = small_world_description();
	d.gravity={};
	d.damping={};
	world:physics.World;
	testing.expect_value(t, physics.world_init(&world, d), physics.Status.Ok);
	defer physics.world_destroy(&world);
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	body: physics.Body_Handle;
	body, _ = body_control_test_body(&world);
	lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(physics.pose());
	lock.angular_axes={.X};
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
	bad: physics.Body_Axis_Lock = lock;
	bad.linear_axes=transmute(physics.Body_Lock_Axes)u8(128);
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, bad), physics.Status.Invalid_Argument);
	bad=lock;
	bad.reference.orientation={};
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, bad), physics.Status.Invalid_Argument);
	bad=lock;
	bad.spring_settings.angular_frequency=-1;
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, bad), physics.Status.Invalid_Argument);
	pose: physics.Rigid_Pose = physics.pose();
	pose.orientation={core_math.sin(f32(0.2)), 0, 0, core_math.cos(f32(0.2))};
	testing.expect_value(t, physics.body_set_pose(&world, body, pose), physics.Status.Ok);
	for _ in 0..<80
	{
		testing.expect_value(t, physics.world_step(&world, 1.0/64), physics.Status.Ok);
	}
	value: physics.Body_Description;
	status: physics.Status;
	value, status = physics.body_get(&world, body);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect(t, abs(value.pose.orientation.x)<0.001);
	lock.angular_axes={};
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
	_, status=physics.body_get_axis_lock(&world, body);
	testing.expect_value(t, status, physics.Status.Not_Found);
}

@(test)
body_axis_lock_all_owned_failures_and_allocation_free_steps :: proc (t: ^testing.T)
{
	tracker:allocation_test_tracker;
	description: physics.World_Description = small_world_description();
	description.gravity={};
	description.damping={};
	// guarantee genuine allocation boundaries instead of vacuous failure
	// coverage from small buffers that happen to fit pre-existing pool blocks
	description.capacity.initial_constraints_per_type_batch=4096;
	description.threading.worker_count=2;
	description.solve.substeps=4;
	description.allocator=allocation_test_allocator(&tracker);
	world:physics.World;
	if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	body: physics.Body_Handle;
	body, _ = body_control_test_body(&world);
	lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(physics.pose());
	lock.linear_axes={.Y};
	lock.angular_axes={.X, .Y, .Z};
	before: int = tracker.requests;
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
	requests: int = tracker.requests-before;
	testing.expect(t, requests>0);
	testing.expect_value(t, physics.body_add_force(&world, body, {1, 2, 0}), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 1.0/64), physics.Status.Ok);
	tracker.fail_from=tracker.requests+1;
	before=tracker.requests;
	for _ in 0..<100
	{
		testing.expect_value(t, physics.body_add_force(&world, body, {1, 2, 0}), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&world, 1.0/64), physics.Status.Ok);
	}
	testing.expect_value(t, tracker.requests, before);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	allocation_test_empty(t, &tracker);
	for fail in 1..=requests
	{
		tracker={};
		world=nil;
		testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok);
		testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
		body, _=body_control_test_body(&world);
		tracker.fail_from=tracker.requests+fail;
		status: physics.Status = physics.body_set_axis_lock(&world, body, lock);
		testing.expect(t, status==.Ok || status==.Capacity_Missing);
		get_status: physics.Status;
		_, get_status = physics.body_get_axis_lock(&world, body);
		testing.expect_value(t, get_status, physics.Status.Ok if status==.Ok else physics.Status.Not_Found);
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		allocation_test_empty(t, &tracker);
	}
	// destroying an already-sleeping lock owner must not awaken the island
	// (and allocate) merely to remove rows the solver itself will dispose
	tracker={};
	world=nil;
	testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok);
	testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
	body, _=body_control_test_body(&world);
	testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
	body_axis_lock_test_sleep(t, &world, body);
	tracker.fail_from=tracker.requests+1;
	before=tracker.requests;
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	testing.expect_value(t, tracker.requests, before);
	allocation_test_empty(t, &tracker);
}

@(test)
body_axis_lock_restitution_keeps_unlocked_normal_response :: proc (t: ^testing.T)
{
	for workers in ([2]i32{1, 2})
	{
		d: physics.World_Description = small_world_description();
		d.gravity={};
		d.damping={};
		d.threading.worker_count=workers;
		world:physics.World;
		testing.expect_value(t, physics.world_init(&world, d), physics.Status.Ok);
		defer physics.world_destroy(&world);
		testing.expect_value(t, physics.world_enable_body_control(&world), physics.Status.Ok);
		configuration: physics.Restitution_Configuration = physics.restitution_configuration_default();
		configuration.fallback={0.75, 1};
		testing.expect_value(t, physics.world_enable_restitution(&world, configuration), physics.Status.Ok);
		shape: physics.Shape_Handle;
		shape_status: physics.Status;
		shape, shape_status = physics.shape_add(&world, physics.sphere(1));
		testing.expect_value(t, shape_status, physics.Status.Ok);
		static_status: physics.Status;
		_, static_status = physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
		testing.expect_value(t, static_status, physics.Status.Ok);
		inertia: physics.Body_Inertia;
		inertia, _ = physics.shape_inertia(physics.sphere(1), 1);
		body: physics.Body_Handle;
		status: physics.Status;
		body, status = physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({0, 2, 0}), physics.velocity({2, -10, 0}), physics.body_activity(-1, 255)));
		testing.expect_value(t, status, physics.Status.Ok);
		lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(physics.pose({0, 2, 0}));
		lock.linear_axes={.X};
		testing.expect_value(t, physics.body_set_axis_lock(&world, body, lock), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&world, 1.0/64), physics.Status.Ok);
		value: physics.Body_Description;
		value, _ = physics.body_get(&world, body);
		testing.expect(t, abs(value.velocity.linear.y-7.5)<0.0005);
		testing.expect(t, abs(value.velocity.linear.x)<0.3);
	}
}
