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
	JOINT_BREAK_PAIR_COUNT :: 1024;
	Joint_Break_Case :: enum u8
	{
		Disabled,
		Enabled_Empty,
		Sparse,
		Dense,
		Crossing,
	}
	JOINT_BREAK_NAMES: [5]string = {"disabled", "enabled_empty", "sparse", "dense", "crossing"};
	Joint_Break_Benchmark_Owner :: struct
	{
		world: physics.World,
		description: physics.World_Description,
		bodies: [JOINT_BREAK_PAIR_COUNT*2]physics.Body_Handle,
		joints: [JOINT_BREAK_PAIR_COUNT]physics.Constraint_Handle,
		oracle_impulses: [JOINT_BREAK_PAIR_COUNT]f32,
	}
	Joint_Break_Component :: struct
	{
		step_ms, drain_ms, rebuild_ms: f64,
		watches, events, remaining_constraints: int,
		maximum_force: f32,
		world_pool_bytes, worker_pool_bytes: u64,
	}
	joint_break_body_description :: proc "contextless" (index: int) -> physics.Body_Description
	{
		position: physics.Vector3 = {f32(index/2)*4+f32(index%2), 0, 0};
		linear: physics.Vector3 = {1, 0, 0};
		if index%2 != 0
		{
			linear.x = -1;
		}
		return physics.body_shapeless({inverse_mass=1, inverse_inertia_tensor={xx=1, yy=1, zz=1}},
			physics.pose(position), physics.velocity(linear), physics.body_activity(-1, 255));
	}
	joint_break_create_constraints :: proc(owner: ^Joint_Break_Benchmark_Owner, mode: Joint_Break_Case) -> physics.Status
	{
		joint: physics.Ball_Socket = {local_offset_a={0.5, 0, 0}, local_offset_b={-0.5, 0, 0},
			spring_settings=physics.spring_settings(30, 1)};
		for &handle, index in owner.joints
		{
			owner.oracle_impulses[index] = 0;
			status: physics.Status;
			handle, status = physics.constraint_add_2(&owner.world, owner.bodies[index*2], owner.bodies[index*2+1], joint);
			if status != .Ok
			{
				return status;
			}
			if mode == .Dense || mode == .Crossing || (mode == .Sparse && index%16 == 0)
			{
				limits: physics.Joint_Break_Limits = {metrics={.Force, .Torque}, force=1e20, torque=1e20, user_id=u64(index+1)};
				if mode == .Crossing
				{
					limits.force = 0;
				}
				if failure: physics.Status = physics.constraint_set_break_limits(&owner.world, handle, limits); failure != .Ok
				{
					return failure;
				}
			}
		}
		return .Ok;
	}
	joint_break_benchmark_init :: proc(owner: ^Joint_Break_Benchmark_Owner, workers: int, mode: Joint_Break_Case) -> physics.Status
	{
		description: physics.World_Description = physics.world_description_default();
		description.gravity = {};
		description.damping = {};
		description.threading.worker_count = i32(workers);
		description.capacity.bodies = JOINT_BREAK_PAIR_COUNT*2;
		description.capacity.constraints = JOINT_BREAK_PAIR_COUNT;
		description.capacity.initial_constraints_per_type_batch = JOINT_BREAK_PAIR_COUNT;
		description.solve = {velocity_iterations=1, substeps=4, fallback_batch_threshold=64};
		owner.description = description;
		if failure: physics.Status = physics.world_init(&owner.world, description); failure != .Ok
		{
			return failure;
		}
		if mode != .Disabled
		{
			if failure: physics.Status = physics.world_enable_joint_breaks(&owner.world, JOINT_BREAK_PAIR_COUNT); failure != .Ok
			{
				return failure;
			}
			if failure: physics.Status = physics.joint_break_reserve(&owner.world, JOINT_BREAK_PAIR_COUNT); failure != .Ok
			{
				return failure;
			}
		}
		for &body, index in owner.bodies
		{
			status: physics.Status;
			body, status = physics.body_add(&owner.world, joint_break_body_description(index));
			if status != .Ok
			{
				return status;
			}
		}
		return joint_break_create_constraints(owner, mode);
	}
	Joint_Break_Oracle :: struct
	{
		force_a, maximum_force: f32,
		substep: u32,
		velocities: [2]f32,
		positions: [2]f64,
	}

	// each isolated axial pair has one scalar row, including its retained warmstart impulse
	joint_break_oracle :: proc(owner: ^Joint_Break_Benchmark_Owner, index: int) -> Joint_Break_Oracle
	{
		h: f32 = DT/4;
		spring: physics.Spring_Settings = physics.spring_settings(30, 1);
		omega_dt: f32 = spring.angular_frequency*h;
		denominator: f32 = omega_dt+spring.twice_damping_ratio;
		position_scale: f32 = spring.angular_frequency/denominator;
		extra: f32 = 1/(omega_dt*denominator);
		mass_scale: f32 = 1/(1+extra);
		softness: f32 = extra*mass_scale;
		effective_mass: f32 = 0.5*mass_scale;
		impulse: f32 = owner.oracle_impulses[index];
		result: Joint_Break_Oracle = {velocities={1, -1}, positions={f64(index*4), f64(index*4+1)}};
		for substep in 0..<4
		{
			error: f32 = f32(result.positions[1]-result.positions[0])-1;
			bias: f32 = error*position_scale;
			result.velocities[0] += impulse;
			result.velocities[1] -= impulse;
			velocity_error: f32 = result.velocities[0]-result.velocities[1];
			change: f32 = (bias-velocity_error)*effective_mass-impulse*softness;
			impulse += change;
			result.velocities[0] += change;
			result.velocities[1] -= change;
			force: f32 = impulse/h;
			// torque is zero for these collinear offsets. strict improvement retains the earliest tie
			if substep == 0 || abs(force) > result.maximum_force
			{
				result.force_a = force;
				result.substep = u32(substep);
			}
			result.maximum_force = max(result.maximum_force, abs(force));
			for body in 0..<2
			{
				displacement: f32 = result.velocities[body]*h;
				when physics.PRECISION_MODE == .Double_Coordinates
				{
					result.positions[body] += f64(displacement);
				}
				else
				{
					result.positions[body] = f64(f32(result.positions[body])+displacement);
				}
			}
		}
		owner.oracle_impulses[index] = impulse;
		return result;
	}

	joint_break_validate_reaction :: proc(owner: ^Joint_Break_Benchmark_Owner, index: int, reaction: physics.Joint_Reaction) -> physics.Status
	{
		expected: Joint_Break_Oracle = joint_break_oracle(owner, index);
		if reaction.state != .Solved || reaction.sample.body_count != 2 || reaction.sample.substep_duration != DT/4 ||
			reaction.substep != expected.substep || !(abs(reaction.maximum_force-expected.maximum_force) <= 0.002) ||
			abs(reaction.maximum_torque) > 0.002
		{
			fmt.eprintfln("joint_reaction_oracle_failed pair=%d expected=%v reaction=%v", index, expected, reaction);
			return .Invalid_Argument;
		}
		for body_index in 0..<2
		{
			body: physics.Body_Handle = owner.bodies[index*2+body_index];
			state: physics.Body_State;
			status: physics.Status;
			state, status = physics.body_get(&owner.world, body);
			if status != .Ok
			{
				return status;
			}
			force_x: f32 = expected.force_a if body_index == 0 else -expected.force_a;
			if reaction.sample.bodies[body_index] != body ||
				abs(reaction.sample.forces[body_index].linear.x-force_x) > 0.002 ||
				abs(reaction.sample.forces[body_index].linear.y)+abs(reaction.sample.forces[body_index].linear.z) > 0.002 ||
				abs(reaction.sample.forces[body_index].angular.x)+abs(reaction.sample.forces[body_index].angular.y)+abs(reaction.sample.forces[body_index].angular.z) > 0.002 ||
				abs(state.velocity.linear.x-expected.velocities[body_index]) > 0.002 ||
				abs(f64(state.pose.position.x)-expected.positions[body_index]) > 0.002
			{
				return .Invalid_Argument;
			}
		}
		return .Ok;
	}
	joint_break_validate_step :: proc(owner: ^Joint_Break_Benchmark_Owner, mode: Joint_Break_Case, events: []physics.Joint_Break_Event,
		written, required: int, previous_lifetime: ^u64, result: ^Joint_Break_Component) -> physics.Status
	{
		status: physics.Status;
		expected_events: int;
		if mode == .Crossing
		{
			expected_events = JOINT_BREAK_PAIR_COUNT;
		}
		if written != expected_events || required != expected_events
		{
			return .Invalid_Argument;
		}
		for event in events[:written]
		{
			if event.user_id == 0 || event.user_id > JOINT_BREAK_PAIR_COUNT || event.lifetime <= previous_lifetime^ ||
			.Force not_in event.exceeded || event.constraint != owner.joints[event.user_id-1]
			{
				return .Invalid_Argument;
			}
			previous_lifetime^ = event.lifetime;
			status = joint_break_validate_reaction(owner, int(event.user_id-1), event.reaction);
			if status != .Ok
			{
				return status;
			}
			result.maximum_force = max(result.maximum_force, event.reaction.maximum_force);
		}
		if mode == .Sparse || mode == .Dense
		{
			stride: int = 1;
			if mode == .Sparse
			{
				stride = 16;
			}
			for index: int = 0; index < JOINT_BREAK_PAIR_COUNT; index += stride
			{
				reaction: physics.Joint_Reaction;
				reaction, status = physics.constraint_reaction(&owner.world, owner.joints[index]);
				if status != .Ok
				{
					return status;
				}
				status = joint_break_validate_reaction(owner, index, reaction);
				if status != .Ok
				{
					return status;
				}
				result.maximum_force = max(result.maximum_force, reaction.maximum_force);
			}
		}
		stats: physics.World_Stats;
		stats, status = physics.world_stats(&owner.world);
		if status != .Ok
		{
			return status;
		}
		result.remaining_constraints = JOINT_BREAK_PAIR_COUNT-expected_events;
		if stats.active_bodies != JOINT_BREAK_PAIR_COUNT*2 || stats.sleeping_bodies != 0 ||
		stats.active_constraints != result.remaining_constraints || stats.active_pairs != 0
		{
			return .Invalid_Argument;
		}
		result.events += written;
		return .Ok;
	}

	joint_break_measure_scene :: proc(workers: int, mode: Joint_Break_Case, steps: int) -> Joint_Break_Component
	{
		owner: Joint_Break_Benchmark_Owner;
		workload.extension_require(joint_break_benchmark_init(&owner, workers, mode), "joint break create");
		result: Joint_Break_Component;
		if mode == .Sparse
		{
			result.watches = JOINT_BREAK_PAIR_COUNT/16;
		}
		else if mode == .Dense || mode == .Crossing
		{
			result.watches = JOINT_BREAK_PAIR_COUNT;
		}
		events: [JOINT_BREAK_PAIR_COUNT]physics.Joint_Break_Event;
		previous_lifetime: u64;
		for step in 0..<steps
		{
			// restore loading outside timing, retaining the ordinary solver's warmstart history
			for body, index in owner.bodies
			{
				workload.extension_require(physics.body_apply(&owner.world, body, joint_break_body_description(index)), "joint break reset");
			}
			if mode == .Crossing && step != 0
			{
				start: time.Tick = time.tick_now();
				rebuild_status: physics.Status = joint_break_create_constraints(&owner, mode);
				result.rebuild_ms += f64(time.tick_diff(start, time.tick_now()))/1e6;
				workload.extension_require(rebuild_status, "joint break recreate");
			}
			start: time.Tick = time.tick_now();
			status: physics.Status = physics.world_step(&owner.world, DT);
			result.step_ms += f64(time.tick_diff(start, time.tick_now()))/1e6;
			workload.extension_require(status, "joint break measured step");
			written, required: int;
			if mode != .Disabled
			{
				start = time.tick_now();
				written, required, status = physics.constraint_break_events_drain(&owner.world, events[:]);
				result.drain_ms += f64(time.tick_diff(start, time.tick_now()))/1e6;
				workload.extension_require(status, "joint break event drain");
			}
			workload.extension_require(joint_break_validate_step(&owner, mode, events[:], written, required, &previous_lifetime, &result), "joint break validation");
		}
		pool: ^physics.Buffer_Pool;
		status: physics.Status;
		pool, status = physics.world_borrow_pool(&owner.world);
		workload.extension_require(status, "joint break pool");
		result.world_pool_bytes = memory.buffer_pool_total_allocated_byte_count(pool);
		dispatcher: ^physics.Dispatcher;
		dispatcher, status = physics.world_borrow_dispatcher(&owner.world);
		workload.extension_require(status, "joint break dispatcher");
		if dispatcher != nil
		{
			for index in 0..<dispatcher.worker_count
			{
				worker: ^memory.Buffer_Pool;
				pool_status: threading.Threading_Status;
				worker, pool_status = dispatcher.worker_pool(dispatcher, index);
				if pool_status != .Ok
				{
					panic("joint break worker pool");
				}
				result.worker_pool_bytes += memory.buffer_pool_total_allocated_byte_count(worker);
			}
		}
		workload.extension_require(physics.world_destroy(&owner.world), "joint break destroy");
		if !(result.step_ms > 0) || math.is_inf(result.step_ms, 0) || math.is_nan(result.step_ms)
		{
			panic("joint break timing");
		}
		return result;
	}
	measure_joint_break_components :: proc(workers: int) -> [5]Joint_Break_Component
	{
		results: [5]Joint_Break_Component;
		for &result, index in results
		{
			mode: Joint_Break_Case = Joint_Break_Case(index);
			_ = joint_break_measure_scene(workers, mode, WARMUP_STEPS);
			result = joint_break_measure_scene(workers, mode, MEASURED_STEPS);
		}
		return results;
	}
}
