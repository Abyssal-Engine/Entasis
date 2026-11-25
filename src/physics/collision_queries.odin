package physics

import core_math "core:math"
import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import simulation "entasis:internal/simulation"

// Collision_Query describes one direct registered-shape pair test
Collision_Query :: struct
{
	shape_a: Shape_Handle,
	shape_b: Shape_Handle,
	pose_a:  Rigid_Pose,
	pose_b:  Rigid_Pose,
	speculative_margin: f32,
}

// Collision_Query_Result is a pointer-free direct manifold result
Collision_Query_Result :: struct
{
	manifold: Manifold_Result,
	status:   Status,
	hit:      bool,
}

// collision_query tests two registered shapes directly without inserting them
// into the world. it supports convex and compound/mesh task routes
// allocation: existing world collision scratch may be reused
collision_query :: proc "contextless" (
	world: ^World,
	shape_a: Shape_Handle,
	pose_a: Rigid_Pose,
	shape_b: Shape_Handle,
	pose_b: Rigid_Pose,
	speculative_margin: f32 = 0,
) -> (Manifold_Result, Status)
{
	data := world_data_get(world);
	if data == nil || data.simulation.state == .Disposed
	{
		return {}, .Disposed;
	}
	if data.simulation.state != .Ready
	{
		return {}, .Invalid_Argument;
	}
	if speculative_margin < 0
	{
		return {}, .Invalid_Argument;
	}
	simulation_value := &data.simulation;
	registry := simulation.simulation_shape_registry(simulation_value);
	raw_a, _, resolve_a := simulation.shape_registry_resolve(registry, shape_a);
	if resolve_a != .Ok
	{
		return {}, resolve_a;
	}
	raw_b, _, resolve_b := simulation.shape_registry_resolve(registry, shape_b);
	if resolve_b != .Ok
	{
		return {}, resolve_b;
	}
	type_a := int(simulation.typed_index_type(shape_a));
	type_b := int(simulation.typed_index_type(shape_b));
	task, _, lookup_status := simulation.collision_task_registry_lookup(
		&simulation_value.collision_tasks, type_a, type_b,
	);
	if lookup_status != .Ok
	{
		return {}, lookup_status;
	}
	if task.kind == .Convex
	{
		manifold, status := simulation.collision_task_registry_test_convex(
			&simulation_value.collision_tasks, type_a, type_b,
			raw_a, raw_b, pose_a, pose_b, speculative_margin, registry,
		);
		if status != .Ok
		{
			return {}, status;
		}
		result := Manifold_Result{kind=.Convex, convex=manifold};
		if manifold.count <= 0
		{
			return result, .Not_Found;
		}
		return result, .Ok;
	}
	if speculative_margin != 0
	{
		return {}, .Invalid_Argument;
	}
	if simulation_value.query_overlap_batcher.state == .Uninitialized
	{
		bind_status := simulation.query_overlap_batcher_bind(
			&simulation_value.query_overlap_batcher, &simulation_value.narrow_phase,
		);
		if bind_status != .Ok
		{
			return {}, bind_status;
		}
	}
	hit: simulation.Overlap_Query_Hit;
	collector := simulation.Overlap_Query_Collector{
		hits={memory=&hit, length=1, id=memory.BUFFER_CALLER_OWNED_ID},
	};
	status := simulation.query_overlap_batcher_test(
		&simulation_value.query_overlap_batcher,
		shape_a, shape_b, pose_a, pose_b, 0, &collector,
	);
	if status != .Ok
	{
		return {}, status;
	}
	if collector.count == 0
	{
		return {}, .Not_Found;
	}
	return hit.manifold, .Ok;
}

@(private="file")
Collision_Bound_Shape :: struct
{
	value: rawptr,
	type_id: int,
	state: ^Body_State,
}

@(private="file")
Collision_Bound_Count :: struct
{
	count, maximum: u64,
}

@(private="file")
collision_child_pair_bound_leaf :: proc "contextless" (
	user_context: rawptr, _leaf_index: int,
) -> Status
{
	result: ^Collision_Bound_Count = (^Collision_Bound_Count)(user_context);
	if result.count == result.maximum
	{
		return .Capacity_Missing;
	}
	result.count += 1;
	return .Ok;
}

@(private="file")
collision_child_pair_bound_direction :: proc "contextless" (
	shapes: ^simulation.Shape_Registry, pool: ^memory.Buffer_Pool,
	a, b: Collision_Bound_Shape, dt: f32, maximum: u64,
) -> (u64, Status)
{
	count_a: int = 1;
	status: Status;
	if a.type_id >= simulation.COMPOUND_TYPE_ID
	{
		count_a, status = simulation.collision_compound_child_count(a.value, a.type_id);
		if status != .Ok
		{
			return 0, status;
		}
	}
	if b.type_id == simulation.COMPOUND_TYPE_ID
	{
		count_b: int;
		count_b, status = simulation.collision_compound_child_count(b.value, b.type_id);
		if status != .Ok
		{
			return 0, status;
		}
		if count_a > 0 && u64(count_b) > maximum / u64(count_a)
		{
			return 0, .Capacity_Missing;
		}
		return u64(count_a) * u64(count_b), .Ok;
	}
	tree: ^simulation.Tree;
	tree, status = simulation.collision_tree_for_shape(b.value, b.type_id);
	if status != .Ok
	{
		return 0, status;
	}
	result: Collision_Bound_Count = {maximum=maximum};
	for index: int = 0; index < count_a; index += 1
	{
		triangle: simulation.Triangle;
		child: simulation.Collision_Child;
		switch a.type_id
		{
		case simulation.MESH_TYPE_ID:
			child_pose: Rigid_Pose;
			triangle, child_pose, status = simulation.collision_mesh_child((^simulation.Mesh)(a.value), index, a.state.pose);
			child = {shape=&triangle, type_id=simulation.TRIANGLE_TYPE_ID, pose=child_pose};
		case simulation.COMPOUND_TYPE_ID, simulation.BIG_COMPOUND_TYPE_ID:
			child, status = simulation.collision_compound_child(a.value, a.type_id, index, a.state.pose, shapes);
		case:
			child = {shape=a.value, type_id=a.type_id, pose=a.state.pose};
		}
		if status != .Ok
		{
			return 0, status;
		}
		bounds: Bounding_Box;
		bounds, status = simulation.collision_child_bounds_in_parent_space(child, a.state.pose, b.state.pose,
			a.state.velocity, b.state.velocity, dt, core_math.F32_MAX, shapes);
		if status != .Ok
		{
			return 0, status;
		}
		status = simulation.tree_volume_traverse(tree, simulation.tree_bounds_from_local(bounds),
			collision_child_pair_bound_leaf, &result, pool);
		if status != .Ok
		{
			return 0, status;
		}
	}
	return result.count, .Ok;
}

// collision_child_pair_bound counts candidate slots before child filtering over
// dt seconds using the supplied local World poses and velocities. registered
// roots must be built-ins with no nested descendants. convex pairs use zero slots.
// tree targets require Float32 and non-Continuous snapshots from both endpoints.
// the idle owner thread may reuse World pool scratch without invalidating views.
// the caller owns capacity growth. a count beyond maximum returns Capacity_Missing
collision_child_pair_bound :: proc "contextless" (
	world: ^World, a, b: ^Body_State, dt: f32, maximum: u64,
) -> (u64, Status)
{
	data: ^world_data = world_data_get(world);
	if data == nil || data.simulation.state == .Disposed
	{
		return 0, .Disposed;
	}
	if data.simulation.state != .Ready || a == nil || b == nil || !(dt >= 0 && dt <= core_math.F32_MAX)
	{
		return 0, .Invalid_Argument;
	}
	shapes: ^simulation.Shape_Registry = simulation.simulation_shape_registry(&data.simulation);
	shape_a: Collision_Bound_Shape = {state=a, type_id=int(simulation.typed_index_type(a.collidable.shape))};
	shape_b: Collision_Bound_Shape = {state=b, type_id=int(simulation.typed_index_type(b.collidable.shape))};
	status: Status;
	shape_a.value, _, status = simulation.shape_registry_resolve(shapes, a.collidable.shape);
	if status != .Ok
	{
		return 0, status;
	}
	shape_b.value, _, status = simulation.shape_registry_resolve(shapes, b.collidable.shape);
	if status != .Ok
	{
		return 0, status;
	}
	if shape_a.type_id >= simulation.BUILT_IN_SHAPE_TYPE_COUNT || shape_b.type_id >= simulation.BUILT_IN_SHAPE_TYPE_COUNT ||
		simulation.shape_hierarchy_depth(shapes, a.collidable.shape) > 0 || simulation.shape_hierarchy_depth(shapes, b.collidable.shape) > 0
	{
		return 0, .Invalid_Argument;
	}
	task: ^simulation.Collision_Task;
	reference: simulation.Collision_Task_Reference;
	task, reference, status = simulation.collision_task_registry_lookup(&data.simulation.collision_tasks,
		shape_a.type_id, shape_b.type_id);
	if status != .Ok
	{
		return 0, status;
	}
	if task.kind == .Convex
	{
		return 0, .Ok;
	}
	if reference.order == .Flipped
	{
		shape_a, shape_b = shape_b, shape_a;
	}
	if shape_b.type_id >= simulation.BIG_COMPOUND_TYPE_ID &&
		(PRECISION_MODE == .Double_Coordinates || a.collidable.continuity.mode == .Continuous ||
			b.collidable.continuity.mode == .Continuous)
	{
		return 0, .Invalid_Argument;
	}
	bound: u64;
	bound, status = collision_child_pair_bound_direction(shapes, data.pool, shape_a, shape_b, dt, maximum);
	if status != .Ok
	{
		return 0, status;
	}
	if shape_a.type_id == shape_b.type_id && shape_b.type_id != simulation.COMPOUND_TYPE_ID
	{
		// the physical pair can reach the batcher in either order for equal types
		reverse: u64;
		reverse, status = collision_child_pair_bound_direction(shapes, data.pool, shape_b, shape_a, dt, maximum);
		if status != .Ok
		{
			return 0, status;
		}
		bound = max(bound, reverse);
	}
	return bound, .Ok;
}

// consumes only a contiguous callback-free prefix, publishing before any barrier
collision_query_box_run :: #force_no_inline proc "contextless" (
	data: ^world_data, queries: []Collision_Query, results: []Collision_Query_Result,
) -> int
{
	if data == nil || data.simulation.state != .Ready
	{
		return 0;
	}
	registry: ^simulation.Shape_Registry = simulation.simulation_shape_registry(&data.simulation);
	canonical: simulation.Shape_Type_Registration = {
		size_of(simulation.Box), align_of(simulation.Box), .Convex,
		simulation.box_bounds_proc, simulation.box_inertia_proc, simulation.box_ray_proc,
		simulation.box_support_proc, simulation.box_support_proc, simulation.shape_no_dispose,
	};
	a, b: simulation.Box_Wide;
	offset_b: wide.Vector3_Wide;
	orientation_a, orientation_b: wide.Quaternion_Wide;
	margins: [8]f32;
	flipped: u8;
	count: int;
	for query in queries[:min(len(queries), 8)]
	{
		if query.speculative_margin < 0
		{
			break;
		}
		raw_a, raw_b: rawptr;
		batch_a, batch_b: ^simulation.Shape_Batch;
		status: Status;
		raw_a, batch_a, status = simulation.shape_registry_resolve(registry, query.shape_a);
		if status != .Ok
		{
			break;
		}
		raw_b, batch_b, status = simulation.shape_registry_resolve(registry, query.shape_b);
		if status != .Ok
		{
			break;
		}
		type_a: int = int(simulation.typed_index_type(query.shape_a));
		type_b: int = int(simulation.typed_index_type(query.shape_b));
		task: ^simulation.Collision_Task;
		reference: simulation.Collision_Task_Reference;
		task, reference, status = simulation.collision_task_registry_lookup(&data.simulation.collision_tasks, type_a, type_b);
		if status != .Ok || type_a != int(SHAPE_TYPE_BOX) || type_b != int(SHAPE_TYPE_BOX) ||
			task.kind != .Convex || task.dispatch != .Native || task.convex_test != simulation.box_pair_test ||
			batch_a.dispatch != .Native || batch_b.dispatch != .Native ||
			batch_a.metadata != canonical || batch_b.metadata != canonical
		{
			break;
		}
		box_a: simulation.Box = (^simulation.Box)(raw_a)^;
		box_b: simulation.Box = (^simulation.Box)(raw_b)^;
		if simulation.box_validate(box_a) != .Ok || simulation.box_validate(box_b) != .Ok
		{
			break;
		}
		pose_a: Rigid_Pose = query.pose_a;
		pose_b: Rigid_Pose = query.pose_b;
		if reference.order == .Flipped
		{
			box_a, box_b = box_b, box_a;
			pose_a, pose_b = pose_b, pose_a;
			flipped |= u8(1)<<u8(count);
		}
		_ = simulation.box_wide_write_slot(&a, count, box_a);
		_ = simulation.box_wide_write_slot(&b, count, box_b);
		wide.vector3_wide_write_slot(&offset_b, count, math.vector3_subtract(pose_b.position, pose_a.position));
		wide.quaternion_wide_write_slot(&orientation_a, count, pose_a.orientation);
		wide.quaternion_wide_write_slot(&orientation_b, count, pose_b.orientation);
		margins[count] = query.speculative_margin;
		count += 1;
	}
	if count == 0
	{
		return 0;
	}
	wide_value: simulation.Convex_4_Contact_Manifold_Wide;
	wide_status: Status;
	wide_value, wide_status = simulation.box_pair_test_wide(a, b, transmute(wide.F32x8)margins, offset_b, orientation_a, orientation_b, count);
	for lane in 0..<count
	{
		manifold: simulation.Convex_Contact_Manifold;
		status: Status = wide_status;
		if status == .Ok
		{
			manifold, status = simulation.convex_4_manifold_wide_read_lane(&wide_value, offset_b, lane);
		}
		result: Collision_Query_Result = {status=status};
		if status == .Ok
		{
			if flipped & (u8(1)<<u8(lane)) != 0
			{
				manifold = simulation.convex_manifold_flip(manifold);
			}
			result.manifold = {kind=.Convex, convex=manifold};
			result.status = .Ok if manifold.count > 0 else .Not_Found;
			result.hit = result.status == .Ok;
		}
		destination: ^Collision_Query_Result = &results[lane];
		destination.manifold = result.manifold;
		destination.status = result.status;
		destination.hit = result.hit;
	}
	return count;
}

// collision_query_batch executes direct shape-pair tests in input order. every
// input is attempted. the return value is the first non-Ok result status
collision_query_batch :: #force_inline proc "contextless" (
	world: ^World,
	queries: []Collision_Query,
	results: []Collision_Query_Result,
) -> Status
{
	if len(results) < len(queries)
	{
		return .Invalid_Argument;
	}
	if len(queries) < wide.PRODUCTION_LANE_COUNT
	{
		return collision_query_batch_scalar_range(world, queries, results);
	}
	return collision_query_batch_wide(world, queries, results);
}

@(private="file")
collision_query_batch_scalar_range :: #force_inline proc "contextless" (
	world: ^World, queries: []Collision_Query, results: []Collision_Query_Result,
) -> Status
{
	overall: Status = .Ok;
	for index in 0..<len(queries)
	{
		query: Collision_Query = queries[index];
		manifold, status := collision_query(
			world, query.shape_a, query.pose_a,
			query.shape_b, query.pose_b, query.speculative_margin,
		);
		result: ^Collision_Query_Result = &results[index];
		result.manifold = manifold;
		result.status = status;
		result.hit = status == .Ok;
		if overall == .Ok && status != .Ok && status != .Not_Found
		{
			overall = status;
		}
	}
	return overall;
}

@(private="file")
collision_query_batch_wide :: #force_no_inline proc "contextless" (
	world: ^World, queries: []Collision_Query, results: []Collision_Query_Result,
) -> Status
{
	overall: Status = .Ok;
	index: int;
	for index < len(queries)
	{
		consumed: int;
		if simulation.typed_index_type(queries[index].shape_a) == i32(SHAPE_TYPE_BOX) &&
			simulation.typed_index_type(queries[index].shape_b) == i32(SHAPE_TYPE_BOX)
		{
			consumed = collision_query_box_run(world_data_get(world), queries[index:], results[index:]);
		}
		if consumed > 0
		{
			index += consumed;
			continue;
		}
		status: Status = collision_query_batch_scalar_range(world, queries[index:index+1], results[index:index+1]);
		if overall == .Ok
		{
			overall = status;
		}
		index += 1;
	}
	return overall;
}
