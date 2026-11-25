package pyramid_wall

import workload "entasis_tools:benchmark/workload"

import "core:fmt"
import "core:math"
import "core:os"
import physics "entasis:physics"
import observations "entasis_tools:benchmark/quality"

write_header :: proc(file: ^os.File) -> workload.Case_Status
{
	header: string = "step,simulated_seconds,expected_bodies,world_bodies,observed_bodies,invalid,escaped,below_floor,mean_height,height_fraction,lateral_rms,plane_rms,maximum_drop,dropped,displaced,outside_plane,maximum_center_height,apex,maximum_floor_penetration,maximum_speed,physics_elapsed_ms" + observations.PHYSICAL_HEADER + "\n";
	written: int;
	error: os.Error;
	written, error = os.write(file, transmute([]byte)header);
	if error != nil || written != len(header)
	{
		return .Output_Failed;
	}
	return .Ok;
}

write_observation :: proc(file: ^os.File, owner: ^Owner, options: Options, step: int, elapsed_ms: f64, q: ^observations.Qualification) -> workload.Case_Status
{
	observation: observations.Observation;
	for body, index in owner.bodies
	{
		state: physics.Body_State;
		status: physics.Status;
		if q.result.mode == .On
		{
			state = q.current[index];
			status = .Ok;
		}
		else
		{
			state, status = physics.body_get(&owner.world, body);
		}
		if status != .Ok
		{
			observation.count += 1;
			observation.invalid += 1;
			observation.initial_sum_y += f64(wall_position(index).y);
			continue;
		}
		observations.observe_body(&observation, state, wall_position(index), {1, 1, 1}, {}, {500, 500});
	}
	stats: physics.World_Stats;
	status: physics.Status;
	stats, status = physics.world_stats(&owner.world);
	if status != .Ok
	{
		return .Validation_Failed;
	}
	count: f64 = f64(BODY_COUNT);
	physical_buffer: [4096]u8;
	physical_values: string = observations.physical_csv(q.result, physical_buffer[:]);
	buffer: [8192]byte;
	row: string = fmt.bprintf(buffer[:], "%d,%.9f,%d,%d,%d,%d,%d,%d,%.9f,%.9f,%.9f,%.9f,%.9f,%d,%d,%d,%.9f,%.9f,%.9f,%.9f,%.9f%s\n",
		step, f64(step)/f64(options.timestep_hz), BODY_COUNT, stats.active_bodies + stats.sleeping_bodies, observation.count,
		observation.invalid, observation.escaped, observation.below_floor,
		observation.sum_y/count, observation.sum_y/observation.initial_sum_y,
		math.sqrt(observation.lateral_squared/count), math.sqrt(observation.plane_squared/count), observation.maximum_drop,
		observation.dropped, observation.displaced, observation.outside_plane, observation.maximum_center_height,
		observation.apex, observation.maximum_floor_penetration, observation.maximum_speed, elapsed_ms, physical_values,
	);
	written: int;
	error: os.Error;
	written, error = os.write(file, transmute([]byte)row);
	if error != nil || written != len(row)
	{
		return .Output_Failed;
	}
	return .Ok;
}

write_snapshot :: proc(file: ^os.File, owner: ^Owner) -> workload.Case_Status
{
	header: string = "body,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz\n";
	header_written: int;
	header_error: os.Error;
	header_written, header_error = os.write(file, transmute([]byte)header);
	if header_error != nil || header_written != len(header)
	{
		return .Output_Failed;
	}
	for body, index in owner.bodies
	{
		state: physics.Body_State;
		status: physics.Status;
		state, status = physics.body_get(&owner.world, body);
		if status != .Ok
		{
			return .Validation_Failed;
		}
		buffer: [8192]byte;
		row: string = fmt.bprintf(buffer[:], "%d,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n",
			index, state.pose.position.x, state.pose.position.y, state.pose.position.z,
			state.pose.orientation.x, state.pose.orientation.y, state.pose.orientation.z, state.pose.orientation.w,
			state.velocity.linear.x, state.velocity.linear.y, state.velocity.linear.z,
			state.velocity.angular.x, state.velocity.angular.y, state.velocity.angular.z,
		);
		written: int;
		error: os.Error;
		written, error = os.write(file, transmute([]byte)row);
		if error != nil || written != len(row)
		{
			return .Output_Failed;
		}
	}
	return .Ok;
}
