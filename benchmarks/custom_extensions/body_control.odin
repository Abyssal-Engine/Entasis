package custom_extensions

@(require)
import memory "entasis:memory"
@(require)
import threading "entasis:threading"

import workload "entasis_tools:benchmark/workload"

@(require)
import "core:fmt"
@(require)
import "core:math"
@(require)
import "core:time"
@(require)
import physics "entasis:physics"
when workload.BENCHMARK_COMPONENTS == "all"
{
	Body_Control_Case :: enum u8
	{
		Disabled,
		Enabled_Empty,
		Force_Damping,
		Kinematic_Target,
		Axis_Locks,
	}
	BODY_CONTROL_NAMES: [5]string = {"disabled", "enabled_empty", "force_damping", "kinematic_target", "axis_locks"};
	// independent scalar evaluation retains the engine's binary32 rational
	// approximations: near identity, one rounded w bit changes the lock response
	body_control_oracle_angle :: proc "contextless" (qx, qw: f32) -> f32
	{
		x: f32 = min(f32(1), abs(qw));
		numerator: f32 = f32(math.sqrt(f32(1)-x)) *
			(f32(62.95741097600742)+x*(f32(69.6550664543659)+x*(f32(17.54512349463405)+x*f32(0.6022076120669532))));
		denominator: f32 = f32(40.07993264439811)+x*(f32(49.81949855726789)+x*(f32(15.703851745284796)+x));
		angle: f32 = 2*(numerator/denominator);
		return -angle if qx*qw < 0 else angle;
	}

	body_control_oracle_orientation :: proc "contextless" (qx, qw, angular, h: f32) -> (f32, f32)
	{
		speed: f32 = f32(math.sqrt(angular*angular));
		if speed <= 1e-15
		{
			return qx, qw;
		}
		// this isolated lock's half angles remain in the first approximation quadrant
		y: f32 = speed*(h*f32(0.5));
		sine_numerator: f32 = (((((f32(0.0040507708755727605)*y+f32(-0.006685815219853882))*y+
			f32(-0.13993701695343166))*y+f32(0.06174562337697123))*y+f32(1.00000000151466040))*y);
		sine_denominator: f32 = ((((f32(0.00009018370615921334)*y+f32(0.0001700784176413186))*y+
			f32(0.003606014457152456))*y+f32(0.02672943625500751))*y+f32(0.061745651499203795))*y+1;
		cosine_numerator: f32 = ((((f32(-0.003436308368583229)*y+f32(0.021317031205957775))*y+
			f32(0.06955843390178032))*y-f32(0.4578088075324152))*y+f32(-0.15082367674208508))*y+1;
		cosine_denominator: f32 = ((((f32(-0.00007650398834677185)*y+f32(0.0007451378206294365))*y+
			f32(-0.00585321045829395))*y+f32(0.04219116713777847))*y+f32(-0.15082367538305258))*y+1;
		dx: f32 = angular*((sine_numerator/sine_denominator)/speed);
		dw: f32 = cosine_numerator/cosine_denominator;
		next_x: f32 = qw*dx+qx*dw;
		next_w: f32 = qw*dw-qx*dx;
		inverse_length: f32 = 1/f32(math.sqrt(next_x*next_x+next_w*next_w));
		return next_x*inverse_length, next_w*inverse_length;
	}

	Body_Control_Owner :: struct
	{
		world: physics.World,
		description: physics.World_Description,
		bodies: [BODY_COUNT]physics.Body_Handle,
		origins: [BODY_COUNT]physics.Vector3,
	}
	Body_Control_Result :: struct
	{
		submission_ms, step_ms: f64,
		submissions, active_bodies, active_constraints: int,
		position_checksum, velocity_checksum: f64,
		world_pool_bytes, worker_pool_bytes: u64,
	}

	body_control_owner_init :: proc(owner: ^Body_Control_Owner, workers: int, mode: Body_Control_Case) -> physics.Status
	{
		description: physics.World_Description = physics.world_description_default();
		description.gravity = {};
		description.damping = {};
		description.threading.worker_count = i32(workers);
		description.capacity.bodies = BODY_COUNT;
		description.capacity.constraints = BODY_COUNT;
		description.capacity.initial_constraints_per_type_batch = BODY_COUNT;
		description.solve = {velocity_iterations=1, substeps=4, fallback_batch_threshold=64};
		owner.description = description;
		if failure: physics.Status = physics.world_init(&owner.world, description); failure != .Ok
		{
			return failure;
		}
		if mode != .Disabled
		{
			if failure: physics.Status = physics.world_enable_body_control(&owner.world, {BODY_COUNT, BODY_COUNT}); failure != .Ok
			{
				return failure;
			}
		}
		shape: physics.Shape_Handle;
		status: physics.Status;
		shape, status = physics.shape_add(&owner.world, physics.sphere(0.5));
		if status != .Ok
		{
			return status;
		}
		inertia: physics.Body_Inertia;
		inertia, status = physics.shape_inertia(physics.sphere(0.5), 1);
		if status != .Ok
		{
			return status;
		}
		for &body, index in owner.bodies
		{
			owner.origins[index] = {f32(index%32)*4, 0, f32(index/32)*4};
			pose: physics.Rigid_Pose = physics.pose(owner.origins[index]);
			body_description: physics.Body_Description;
			if mode == .Kinematic_Target
			{
				body_description = physics.body_kinematic(shape, pose, {}, physics.body_activity(-1, 255));
			}
			else
			{
				body_description = physics.body_dynamic(shape, inertia, pose, physics.velocity({1, 0, 0}), physics.body_activity(-1, 255));
			}
			body, status = physics.body_add(&owner.world, body_description);
			if status != .Ok
			{
				return status;
			}
			if mode == .Force_Damping
			{
				if failure: physics.Status = physics.body_set_damping(&owner.world, body, {linear=0.5, angular=0.25, mode=.Additional}); failure != .Ok
				{
					return failure;
				}
			}
			if mode == .Axis_Locks
			{
				lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(pose);
				lock.linear_axes = {.Y};
				lock.angular_axes = {.X, .Y, .Z};
				if failure: physics.Status = physics.body_set_axis_lock(&owner.world, body, lock); failure != .Ok
				{
					return failure;
				}
			}
		}
		if mode != .Disabled
		{
			if failure: physics.Status = physics.body_control_reserve(&owner.world, BODY_COUNT, BODY_COUNT); failure != .Ok
			{
				return failure;
			}
		}
		return .Ok;
	}

	body_control_validate :: proc(owner: ^Body_Control_Owner, mode: Body_Control_Case, steps: int, axis_before: physics.Body_State, result: ^Body_Control_Result) -> physics.Status
	{
		stats: physics.World_Stats;
		status: physics.Status;
		stats, status = physics.world_stats(&owner.world);
		if status != .Ok
		{
			return status;
		}
		expected_constraints: int = 0;
		if mode == .Axis_Locks
		{
			expected_constraints = BODY_COUNT;
		}
		if stats.active_bodies != BODY_COUNT || stats.sleeping_bodies != 0 || stats.active_pairs != 0 || stats.active_constraints != expected_constraints
		{
			return .Invalid_Argument;
		}
		result.active_bodies = stats.active_bodies;
		result.active_constraints = stats.active_constraints;
		expected_velocity: f32 = 1;
		if mode == .Force_Damping
		{
			factor: f32 = f32(math.exp(-0.5*f64(DT)));
			for _ in 0..<steps
			{
				expected_velocity = (expected_velocity+2*DT)*factor;
			}
		}
		else if mode == .Axis_Locks
		{
			expected_velocity += 2*f32(steps)*DT;
		}
		expected_axis_linear, expected_axis_angular, axis_response_tolerance: f64;
		if mode == .Axis_Locks
		{
			lock: physics.Body_Axis_Lock = physics.body_axis_lock_default(physics.pose());
			h: f64 = f64(DT/4);
			omega: f64 = f64(lock.spring_settings.angular_frequency);
			omega_dt: f64 = omega*h;
			damping: f64 = f64(lock.spring_settings.twice_damping_ratio);
			softness: f64 = 1/(1+omega_dt*(omega_dt+damping));
			position_scale: f64 = min(omega/(omega_dt+damping), 1/h);
			position_y: f64 = f64(axis_before.pose.position.y);
			qx: f32 = axis_before.pose.orientation.x;
			qw: f32 = axis_before.pose.orientation.w;
			expected_axis_linear = f64(axis_before.velocity.linear.y);
			expected_axis_angular = f64(axis_before.velocity.angular.x);
			for _ in 0..<4
			{
				angle: f64 = f64(body_control_oracle_angle(qx, qw));
				// isolated rows cancel warmstart algebraically before each substep solve
				expected_axis_linear = f64(f32(softness*(expected_axis_linear+3*h) - (1-softness)*position_scale*position_y));
				expected_axis_angular = f64(f32(softness*(expected_axis_angular+10*h) - (1-softness)*position_scale*angle));
				position_y = f64(f32(position_y+f64(f32(f32(expected_axis_linear)*f32(h)))));
				qx, qw = body_control_oracle_orientation(qx, qw, f32(expected_axis_angular), f32(h));
			}
			axis_response_tolerance = 64*math.F32_EPSILON*max(f64(1), abs(f64(axis_before.velocity.angular.x)+10*f64(DT)));
		}
		for body, index in owner.bodies
		{
			state: physics.Body_State;
			state, status = physics.body_get(&owner.world, body);
			if status != .Ok
			{
				return status;
			}
			displacement: f32 = state.pose.position.x-owner.origins[index].x;
			if !(displacement > 0 && abs(state.velocity.linear.x-expected_velocity) < 0.002) ||
				abs(state.pose.position.z-owner.origins[index].z) > 0.0002
			{
				fmt.eprintfln("body_control_motion_failed mode=%v body=%d displacement=%v velocity=%v expected=%v", mode, index, displacement, state.velocity.linear.x, expected_velocity);
				return .Invalid_Argument;
			}
			if mode == .Disabled || mode == .Enabled_Empty || mode == .Kinematic_Target
			{
				if abs(displacement-f32(steps)*DT) > 0.004
				{
					return .Invalid_Argument;
				}
			}
			if mode == .Axis_Locks
			{
				if math.is_nan(axis_response_tolerance) || math.is_inf(axis_response_tolerance) ||
					!(abs(state.pose.position.y) <= 0.002 &&
					abs(state.pose.orientation.x)+abs(state.pose.orientation.y)+abs(state.pose.orientation.z) <= 0.002 &&
					abs(abs(state.pose.orientation.w)-1) <= 0.002 &&
					abs(f64(state.velocity.linear.y)-expected_axis_linear) <= axis_response_tolerance &&
					abs(f64(state.velocity.angular.x)-expected_axis_angular)+abs(f64(state.velocity.angular.y))+abs(f64(state.velocity.angular.z)) <= axis_response_tolerance)
				{
					fmt.eprintfln("body_control_lock_failed body=%d steps=%d dt=%v position=%v orientation=%v linear_velocity=%v angular_velocity=%v origin=%v expected_linear_y=%v expected_angular_x=%v response_tolerance=%v before=%v",
						index, steps, DT, state.pose.position, state.pose.orientation, state.velocity.linear, state.velocity.angular, owner.origins[index], expected_axis_linear, expected_axis_angular, axis_response_tolerance, axis_before);
					return .Invalid_Argument;
				}
			}
			result.position_checksum += f64(displacement);
			result.velocity_checksum += f64(state.velocity.linear.x);
		}
		pool: ^physics.Buffer_Pool;
		pool, status = physics.world_borrow_pool(&owner.world);
		if status != .Ok
		{
			return status;
		}
		result.world_pool_bytes = memory.buffer_pool_total_allocated_byte_count(pool);
		dispatcher: ^physics.Dispatcher;
		dispatcher, status = physics.world_borrow_dispatcher(&owner.world);
		if status != .Ok
		{
			return status;
		}
		if dispatcher != nil
		{
			for index in 0..<dispatcher.worker_count
			{
				worker: ^memory.Buffer_Pool;
				pool_status: threading.Threading_Status;
				worker, pool_status = dispatcher.worker_pool(dispatcher, index);
				if pool_status != .Ok
				{
					return .Invalid_Argument;
				}
				result.worker_pool_bytes += memory.buffer_pool_total_allocated_byte_count(worker);
			}
		}
		return .Ok;
	}

	body_control_targets :: proc(owner: ^Body_Control_Owner, step: int, targets: []physics.Rigid_Pose)
	{
		for &target, index in targets
		{
			target = physics.pose({owner.origins[index].x+f32(step+1)*DT, 0, owner.origins[index].z});
		}
	}

	body_control_submit :: #force_inline proc(owner: ^Body_Control_Owner, mode: Body_Control_Case, targets: []physics.Rigid_Pose, submission_statuses: []physics.Status) -> int
	{
		submission_count: int;
		switch mode
		{
		case .Force_Damping:
			for body, index in owner.bodies
			{
				submission_statuses[index] = physics.body_add_force(&owner.world, body, {2, 0, 0});
			}
			submission_count = BODY_COUNT;
		case .Kinematic_Target:
			for body, index in owner.bodies
			{
				submission_statuses[index] = physics.body_set_kinematic_target(&owner.world, body, targets[index]);
			}
			submission_count = BODY_COUNT;
		case .Axis_Locks:
			for body, index in owner.bodies
			{
				submission_statuses[index*2] = physics.body_add_force(&owner.world, body, {2, 3, 0});
				submission_statuses[index*2+1] = physics.body_add_torque(&owner.world, body, {1, 0, 0});
			}
			submission_count = BODY_COUNT*2;
		case .Disabled, .Enabled_Empty:
		}
		return submission_count;
	}

	body_control_measure_scene :: proc(workers: int, mode: Body_Control_Case, steps: int) -> Body_Control_Result
	{
		owner: Body_Control_Owner;
		workload.extension_require(body_control_owner_init(&owner, workers, mode), "body control create");
		result: Body_Control_Result;
		submission_statuses: [BODY_COUNT*2]physics.Status;
		targets: [BODY_COUNT]physics.Rigid_Pose;
		axis_before: physics.Body_State;
		for step in 0..<steps
		{
			if mode == .Axis_Locks && step == steps-1
			{
				status: physics.Status;
				axis_before, status = physics.body_get(&owner.world, owner.bodies[0]);
				workload.extension_require(status, "body control spring oracle input");
			}
			if mode == .Kinematic_Target
			{
				body_control_targets(&owner, step, targets[:]);
			}
			submission_count: int = 0;
			if mode == .Force_Damping || mode == .Kinematic_Target || mode == .Axis_Locks
			{
				start: time.Tick = time.tick_now();
				submission_count = body_control_submit(&owner, mode, targets[:], submission_statuses[:]);
				result.submission_ms += f64(time.tick_diff(start, time.tick_now()))/1e6;
			}
			for status in submission_statuses[:submission_count]
			{
				workload.extension_require(status, "body control submission");
			}
			result.submissions += submission_count;
			start: time.Tick = time.tick_now();
			status: physics.Status = physics.world_step(&owner.world, DT);
			result.step_ms += f64(time.tick_diff(start, time.tick_now()))/1e6;
			workload.extension_require(status, "body control measured step");
		}
		workload.extension_require(body_control_validate(&owner, mode, steps, axis_before, &result), "body control validation");
		workload.extension_require(physics.world_destroy(&owner.world), "body control destroy");
		if result.step_ms <= 0 || (result.submissions > 0 && result.submission_ms <= 0)
		{
			panic("invalid body control timing");
		}
		return result;
	}

	measure_body_control_components :: proc(workers: int) -> [5]Body_Control_Result
	{
		results: [5]Body_Control_Result;
		for &result, index in results
		{
			mode: Body_Control_Case = Body_Control_Case(index);
			_ = body_control_measure_scene(workers, mode, WARMUP_STEPS);
			result = body_control_measure_scene(workers, mode, MEASURED_STEPS);
		}
		return results;
	}
}
