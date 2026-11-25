package large_world_precision

import workload "entasis_tools:benchmark/workload"



import physics "entasis:physics"

QUERY_COUNT :: 1_024;
QUERY_WARMUP_COUNT :: 128;
QUERY_PASS_COUNT :: 8;
QUERY_TARGET_COUNT :: 3;
QUERY_OVERLAP_CAPACITY :: 4;
QUERY_POSITION_TOLERANCE :: 0.001;
QUERY_DIRECTION_TOLERANCE :: 0.0001;
QUERY_PARAMETER_TOLERANCE :: 0.0002;
QUERY_SPHERE_RADIUS :: f32(0.25);

Query_Local_State :: enum u8
{
	Empty,
	Ready,
}

Query_Expectation :: enum u8
{
	Miss,
	Hit,
}

Query_Ray_Input :: struct
{
	origin: physics.Global_Position,
	direction: physics.Vector3,
	maximum_t: f32,
	expectation: Query_Expectation,
	target_index: i32,
	child_index: i32,
	expected_t: f32,
	expected_location: physics.Global_Position,
	expected_normal: physics.Vector3,
}

Query_Ray_Output :: struct
{
	hit: Query_Candidate_Ray_Hit,
	location: physics.Global_Position,
	status: physics.Status,
}

Query_Sweep_Input :: struct
{
	origin: physics.Global_Position,
	velocity: physics.Vector3,
	maximum_t: f32,
	expectation: Query_Expectation,
	target_index: i32,
	child_index: i32,
	expected_t: f32,
	expected_location: physics.Global_Position,
	expected_normal: physics.Vector3,
}

Query_Sweep_Output :: struct
{
	hit: Query_Candidate_Sweep_Hit,
	location: physics.Global_Position,
	status: physics.Status,
}

Query_Overlap_Input :: struct
{
	origin: physics.Global_Position,
	expectation: Query_Expectation,
	target_index: i32,
}

Query_Overlap_Output :: struct
{
	collidable: physics.Collidable_Reference,
	count: int,
	status: physics.Status,
}

Query_Distance_Input :: struct
{
	query_origin: physics.Global_Position,
	target_origin: physics.Global_Position,
	target_index: i32,
	child_index: i32,
	expected_distance: f32,
	expected_point_a: physics.Global_Position,
	expected_point_b: physics.Global_Position,
	expected_normal: physics.Vector3,
}

Query_Distance_Output :: struct
{
	result: Query_Candidate_Distance_Result,
	point_a: physics.Global_Position,
	point_b: physics.Global_Position,
	status: physics.Status,
}

Query_Local_Storage :: struct
{
	rays: [QUERY_COUNT]Query_Ray_Input,
	ray_outputs: [QUERY_COUNT]Query_Ray_Output,
	sweeps: [QUERY_COUNT]Query_Sweep_Input,
	sweep_outputs: [QUERY_COUNT]Query_Sweep_Output,
	overlaps: [QUERY_COUNT]Query_Overlap_Input,
	overlap_outputs: [QUERY_COUNT]Query_Overlap_Output,
	distances: [QUERY_COUNT]Query_Distance_Input,
	distance_outputs: [QUERY_COUNT]Query_Distance_Output,
}

query_local_storage: Query_Local_Storage;

Query_Local_Owner :: struct
{
	ctx: physics.Query_Context,
	state: Query_Local_State,
	query_shape: physics.Shape_Handle,
	target_shapes: [QUERY_TARGET_COUNT]physics.Shape_Handle,
	target_collidables: [QUERY_TARGET_COUNT]physics.Collidable_Reference,
	target_origins: [QUERY_TARGET_COUNT]physics.Global_Position,
	rays: []Query_Ray_Input,
	ray_outputs: []Query_Ray_Output,
	sweeps: []Query_Sweep_Input,
	sweep_outputs: []Query_Sweep_Output,
	overlaps: []Query_Overlap_Input,
	overlap_outputs: []Query_Overlap_Output,
	distances: []Query_Distance_Input,
	distance_outputs: []Query_Distance_Output,
	overlap_hits: [QUERY_OVERLAP_CAPACITY]physics.Overlap_Hit,
	traversal_stack: Query_Candidate_Traversal,
}

query_local_filter :: #force_inline proc "contextless" () -> physics.Query_Filter
{
	return physics.query_filter_mobility(physics.COLLIDABLE_STATIC);
}

query_local_execute :: proc(
	owner: ^Benchmark_Owner,
	query_count: int,
	phase: workload.Step_Phase,
) -> workload.Benchmark_Result
{
	when PRECISION_NATIVE_GLOBAL
	{
		return query_local_execute_global(owner, query_count, phase);
	}
	else
	{
		filter := query_local_filter();
		checksum: f64;
		for input, index in owner.query.rays[:query_count]
		{
			local, local_status := candidate_local_position(owner, input.origin);
			if local_status != .Ok
			{
				return {status=.Validation_Failed, physics_status=local_status, phase=phase};
			}
			output := &owner.query.ray_outputs[index];
			output.hit, output.status = physics.ray_cast_closest_with_context(
				&owner.query.ctx,
				physics.ray(local, input.direction, input.maximum_t),
				filter,
			);
			if output.status == .Ok
			{
				output.location, local_status = candidate_global_position(owner, output.hit.location);
				if local_status != .Ok
				{
					return {status=.Validation_Failed, physics_status=local_status, phase=phase};
				}
				checksum += f64(output.hit.t) + f64(output.hit.collidable.packed)*1e-6 + output.location.x*1e-12;
			}
		}
		for input, index in owner.query.sweeps[:query_count]
		{
			local, local_status := candidate_local_position(owner, input.origin);
			if local_status != .Ok
			{
				return {status=.Validation_Failed, physics_status=local_status, phase=phase};
			}
			output := &owner.query.sweep_outputs[index];
			output.hit, output.status = physics.sweep_closest_with_context(
				&owner.query.ctx,
				owner.query.query_shape,
				physics.pose(local),
				physics.velocity(input.velocity),
				input.maximum_t,
				filter,
			);
			if output.status == .Ok
			{
				output.location, local_status = candidate_global_position(owner, output.hit.sweep.location);
				if local_status != .Ok
				{
					return {status=.Validation_Failed, physics_status=local_status, phase=phase};
				}
				checksum += f64(output.hit.sweep.t1) + f64(output.hit.collidable.packed)*1e-6 + output.location.y*1e-6;
			}
		}
		for input, index in owner.query.overlaps[:query_count]
		{
			local, local_status := candidate_local_position(owner, input.origin);
			if local_status != .Ok
			{
				return {status=.Validation_Failed, physics_status=local_status, phase=phase};
			}
			output := &owner.query.overlap_outputs[index];
			output.count, output.status = physics.overlap_all_with_context(
				&owner.query.ctx,
				owner.query.query_shape,
				physics.pose(local),
				owner.query.overlap_hits[:],
				filter,
			);
			if output.count > 0
			{
				output.collidable = owner.query.overlap_hits[0].collidable;
			}
			checksum += f64(output.count) + f64(output.collidable.packed)*1e-6;
		}
		for input, index in owner.query.distances[:query_count]
		{
			query_local, query_status := candidate_local_position(owner, input.query_origin);
			if query_status != .Ok
			{
				return {status=.Validation_Failed, physics_status=query_status, phase=phase};
			}
			target_local, target_status := candidate_local_position(owner, input.target_origin);
			if target_status != .Ok
			{
				return {status=.Validation_Failed, physics_status=target_status, phase=phase};
			}
			output := &owner.query.distance_outputs[index];
			output.result, output.status = physics.shape_distance_with_context(
				&owner.query.ctx,
				owner.query.query_shape,
				physics.pose(query_local),
				owner.query.target_shapes[input.target_index],
				physics.pose(target_local),
			);
			if output.status == .Ok
			{
				output.point_a, query_status = candidate_global_position(owner, output.result.geometry.point_a);
				if query_status != .Ok
				{
					return {status=.Validation_Failed, physics_status=query_status, phase=phase};
				}
				output.point_b, query_status = candidate_global_position(owner, output.result.geometry.point_b);
				if query_status != .Ok
				{
					return {status=.Validation_Failed, physics_status=query_status, phase=phase};
				}
				checksum += f64(output.result.geometry.distance) + output.point_a.y*1e-6 + output.point_b.y*1e-6;
			}
		}
		owner.export_checksum += checksum;
		return {status=.Ok, physics_status=.Ok, phase=phase};
	}
}

query_local_prepare :: proc(owner: ^Benchmark_Owner) -> workload.Benchmark_Result
{
	query_local_storage = {};
	owner.query.rays = query_local_storage.rays[:];
	owner.query.ray_outputs = query_local_storage.ray_outputs[:];
	owner.query.sweeps = query_local_storage.sweeps[:];
	owner.query.sweep_outputs = query_local_storage.sweep_outputs[:];
	owner.query.overlaps = query_local_storage.overlaps[:];
	owner.query.overlap_outputs = query_local_storage.overlap_outputs[:];
	owner.query.distances = query_local_storage.distances[:];
	owner.query.distance_outputs = query_local_storage.distance_outputs[:];
	query_local_generate_inputs(owner);
	result := query_local_execute(owner, QUERY_WARMUP_COUNT, .Warmup);
	owner.export_checksum = 0;
	return result;
}

query_local_validate :: proc(
	owner: ^Benchmark_Owner,
	_sample: ^workload.Benchmark_Sample,
) -> workload.Benchmark_Result
{
	for input, index in owner.query.rays
	{
		output := owner.query.ray_outputs[index];
		if input.expectation == .Miss
		{
			if output.status != .Not_Found
			{
				return {status=.Validation_Failed, physics_status=output.status};
			}
			continue;
		}
		if output.status != .Ok ||
			output.hit.collidable != owner.query.target_collidables[input.target_index] ||
			output.hit.child_index != input.child_index ||
			precision_close(f64(output.hit.t), f64(input.expected_t), QUERY_PARAMETER_TOLERANCE) != .Accepted ||
			precision_global_close(output.location, input.expected_location, QUERY_POSITION_TOLERANCE) != .Accepted ||
			precision_vector_close(output.hit.normal, input.expected_normal, QUERY_DIRECTION_TOLERANCE) != .Accepted
		{
			return {status=.Validation_Failed, physics_status=output.status};
		}
	}
	for input, index in owner.query.sweeps
	{
		output := owner.query.sweep_outputs[index];
		if input.expectation == .Miss
		{
			if output.status != .Not_Found
			{
				return {status=.Validation_Failed, physics_status=output.status};
			}
			continue;
		}
		if output.status != .Ok || output.hit.sweep.state != .Hit ||
			output.hit.collidable != owner.query.target_collidables[input.target_index] ||
			output.hit.sweep.child_b != input.child_index ||
			precision_close(f64(output.hit.sweep.t1), f64(input.expected_t), QUERY_PARAMETER_TOLERANCE) != .Accepted ||
			precision_global_close(output.location, input.expected_location, QUERY_POSITION_TOLERANCE) != .Accepted ||
			precision_vector_close(output.hit.sweep.normal, input.expected_normal, QUERY_DIRECTION_TOLERANCE) != .Accepted
		{
			return {status=.Validation_Failed, physics_status=output.status};
		}
	}
	for input, index in owner.query.overlaps
	{
		output := owner.query.overlap_outputs[index];
		expected_count := 0;
		if input.expectation == .Hit
		{
			expected_count = 1;
		}
		if output.status != .Ok || output.count != expected_count
		{
			return {status=.Validation_Failed, physics_status=output.status};
		}
		if expected_count == 1 &&
			output.collidable != owner.query.target_collidables[input.target_index]
		{
			return {status=.Validation_Failed};
		}
	}
	for input, index in owner.query.distances
	{
		output := owner.query.distance_outputs[index];
		geometry := output.result.geometry;
		if output.status != .Ok || geometry.state != .Separated ||
			output.result.child_a != -1 || output.result.child_b != input.child_index ||
			precision_close(f64(geometry.distance), f64(input.expected_distance), QUERY_POSITION_TOLERANCE) != .Accepted ||
			precision_global_close(output.point_a, input.expected_point_a, QUERY_POSITION_TOLERANCE) != .Accepted ||
			precision_global_close(output.point_b, input.expected_point_b, QUERY_POSITION_TOLERANCE) != .Accepted ||
			precision_vector_close(geometry.normal, input.expected_normal, QUERY_DIRECTION_TOLERANCE) != .Accepted
		{
			return {status=.Validation_Failed, physics_status=output.status};
		}
	}
	return {status=.Ok};
}

query_local_destroy :: proc(owner: ^Benchmark_Owner) -> physics.Status
{
	status := physics.query_context_destroy(&owner.query.ctx);
	if status == .Ok
	{
		owner.query.state = .Empty;
	}
	return status;
}

when PRECISION_NATIVE_GLOBAL
{
	Query_Candidate_Ray_Hit :: physics.Global_Ray_Hit;
	Query_Candidate_Sweep_Hit :: physics.Global_Sweep_Hit;
	Query_Candidate_Distance_Result :: physics.Global_Shape_Distance_Result;
	Query_Candidate_Traversal :: [QUERY_STATIC_COUNT * 2 + 2]i32;

	// the same immutable inputs, filters, shape registry and output validation
	// serve origin and mixed64. native f64 witnesses never pass through a float
	// cache. conversion of segment fraction to the fixture's ray parameter is
	// charged to the measured operation, just like origin-frame reconstruction
	query_local_execute_global :: proc(
		owner: ^Benchmark_Owner, query_count: int, phase: workload.Step_Phase,
	) -> workload.Benchmark_Result
	{
		filter: physics.Query_Filter = query_local_filter();
		checksum: f64;
		for input, index in owner.query.rays[:query_count]
		{
			segment: physics.World_Precision_Segment = {
				start=input.origin,
				end={input.origin.x + f64(input.direction.x) * f64(input.maximum_t),
					input.origin.y + f64(input.direction.y) * f64(input.maximum_t),
					input.origin.z + f64(input.direction.z) * f64(input.maximum_t)},
			};
			output: ^Query_Ray_Output = &owner.query.ray_outputs[index];
			output.hit, output.status = physics.ray_cast_global_closest_with_context(
				&owner.query.ctx, segment, owner.query.traversal_stack[:], filter);
			if output.status == .Ok
			{
				output.hit.t *= f64(input.maximum_t);
				output.location = output.hit.location;
				checksum += output.hit.t + f64(output.hit.collidable.packed) * 1e-6 + output.location.x * 1e-12;
			}
		}
		for input, index in owner.query.sweeps[:query_count]
		{
			output: ^Query_Sweep_Output = &owner.query.sweep_outputs[index];
			output.hit, output.status = physics.sweep_global_closest_with_context(
				&owner.query.ctx, owner.query.query_shape, {position=input.origin, orientation={w=1}},
				physics.velocity(input.velocity), input.maximum_t, owner.query.traversal_stack[:], filter);
			if output.status == .Ok
			{
				output.location = output.hit.sweep.location;
				checksum += f64(output.hit.sweep.t1) + f64(output.hit.collidable.packed) * 1e-6 + output.location.y * 1e-6;
			}
		}
		for input, index in owner.query.overlaps[:query_count]
		{
			output: ^Query_Overlap_Output = &owner.query.overlap_outputs[index];
			output.count, output.status = physics.overlap_global_all_with_context(
				&owner.query.ctx, owner.query.query_shape, {position=input.origin, orientation={w=1}},
				owner.query.overlap_hits[:], owner.query.traversal_stack[:], filter);
			if output.count > 0
			{
				output.collidable = owner.query.overlap_hits[0].collidable;
			}
			checksum += f64(output.count) + f64(output.collidable.packed) * 1e-6;
		}
		for input, index in owner.query.distances[:query_count]
		{
			output: ^Query_Distance_Output = &owner.query.distance_outputs[index];
			output.result, output.status = physics.shape_distance_global_with_context(
				&owner.query.ctx, owner.query.query_shape, {position=input.query_origin, orientation={w=1}},
				owner.query.target_shapes[input.target_index], {position=input.target_origin, orientation={w=1}});
			if output.status == .Ok
			{
				output.point_a = output.result.geometry.point_a;
				output.point_b = output.result.geometry.point_b;
				checksum += f64(output.result.geometry.distance) + output.point_a.y * 1e-6 + output.point_b.y * 1e-6;
			}
		}
		owner.export_checksum += checksum;
		return {status=.Ok, physics_status=.Ok, phase=phase};
	}
}
else
{
	Query_Candidate_Ray_Hit :: physics.Ray_Hit;
	Query_Candidate_Sweep_Hit :: physics.Sweep_Hit;
	Query_Candidate_Distance_Result :: physics.Shape_Distance_Result;
	Query_Candidate_Traversal :: [0]i32;
}
