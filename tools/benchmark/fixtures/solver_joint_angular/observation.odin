package solver_joint_angular_fixture

import math "entasis:math"

import "core:fmt"
import core_math "core:math"
import physics "entasis:physics"

Observation :: struct
{
	invalid, late_count, late_bodies, samples: int,
	max_anchor, max_angle, max_speed, late_anchor, late_angle, late_speed: f64,
	hash: u64,
}

observe :: proc(owner: ^Benchmark_Owner, step: int, observation: ^Observation) -> physics.Status
{
	for body in owner.bodies
	{
		state: physics.Body_State;
		status: physics.Status;
		state, status = physics.body_get(&owner.world, body);
		if status != .Ok
		{
			return status;
		}
		values: [13]f32 = {state.pose.position.x, state.pose.position.y, state.pose.position.z,
			state.pose.orientation.x, state.pose.orientation.y, state.pose.orientation.z, state.pose.orientation.w,
			state.velocity.linear.x, state.velocity.linear.y, state.velocity.linear.z,
			state.velocity.angular.x, state.velocity.angular.y, state.velocity.angular.z};
		for value in values
		{
			if core_math.is_nan(value) || core_math.is_inf(value)
			{
				observation.invalid += 1;
			}
			if step%30 == 0 || step == owner.options.steps
			{
				observation.hash = (observation.hash ~ u64(transmute(u32)value))*1099511628211;
			}
		}
		speed2: f64 = f64(math.vector3_length_squared(state.velocity.linear));
		observation.max_speed = max(observation.max_speed, core_math.sqrt(speed2));
		if step > owner.options.steps*3/4
		{
			observation.late_speed += speed2;
			observation.late_bodies += 1;
		}
	}
	if step%30 != 0 && step != owner.options.steps
	{
		return .Ok;
	}
	observation.samples += 1;
	for edge in owner.edges
	{
		a, b: physics.Body_State;
		status: physics.Status;
		a, status = physics.body_get(&owner.world, edge.a);
		if status != .Ok
		{
			return status;
		}
		b, status = physics.body_get(&owner.world, edge.b);
		if status != .Ok
		{
			return status;
		}
		pa: physics.Vector3 = math.vector3_add(a.pose.position, math.quaternion_transform({0, -1 if edge.kind == .Weld else -0.5, 0}, a.pose.orientation));
		pb: physics.Vector3 = b.pose.position;
		angle: f64;
		if edge.kind == .Weld
		{
			qa, qb: physics.Quaternion = a.pose.orientation, b.pose.orientation;
			dot: f64 = core_math.abs(f64(qa.x)*f64(qb.x)+f64(qa.y)*f64(qb.y)+f64(qa.z)*f64(qb.z)+f64(qa.w)*f64(qb.w));
			na: f64 = core_math.sqrt(f64(qa.x)*f64(qa.x)+f64(qa.y)*f64(qa.y)+f64(qa.z)*f64(qa.z)+f64(qa.w)*f64(qa.w));
			nb: f64 = core_math.sqrt(f64(qb.x)*f64(qb.x)+f64(qb.y)*f64(qb.y)+f64(qb.z)*f64(qb.z)+f64(qb.w)*f64(qb.w));
			angle = 2*core_math.acos(clamp(dot/max(1e-30, na*nb), f64(0), f64(1)));
		}
		else
		{
			pb = math.vector3_add(pb, math.quaternion_transform({0, 0.5, 0}, b.pose.orientation));
			axis_a: physics.Vector3 = math.quaternion_transform({0, 0, 1}, a.pose.orientation);
			axis_b: physics.Vector3 = math.quaternion_transform({0, 0, 1}, b.pose.orientation);
			angle = core_math.atan2(f64(math.vector3_length(math.vector3_cross(axis_a, axis_b))), f64(math.vector3_dot(axis_a, axis_b)));
		}
		anchor: f64 = f64(math.vector3_length(math.vector3_subtract(pb, pa)));
		observation.max_anchor = max(observation.max_anchor, anchor);
		observation.max_angle = max(observation.max_angle, angle);
		if step > owner.options.steps*3/4
		{
			observation.late_anchor += anchor*anchor;
			observation.late_angle += angle*angle;
			observation.late_count += 1;
		}
	}
	return .Ok;
}

OBSERVATION_HEADER :: "invalid,max_anchor_error,max_angle_error,late_rms_anchor_error,late_rms_angle_error,late_rms_speed,max_speed,sleeping_bodies,samples,hash";

observation_csv :: proc(o: Observation, stats: physics.World_Stats, buffer: []u8) -> string
{
	return fmt.bprintf(buffer, "%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%016x", o.invalid,
		o.max_anchor, o.max_angle, core_math.sqrt(o.late_anchor/f64(max(1, o.late_count))),
		core_math.sqrt(o.late_angle/f64(max(1, o.late_count))), core_math.sqrt(o.late_speed/f64(max(1, o.late_bodies))),
		o.max_speed, stats.sleeping_bodies, o.samples, o.hash);
}
