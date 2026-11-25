package simulation

import threading "entasis:threading"

import "core:math"

broad_phase_default_refinement_scheduler :: proc "contextless" (
	optimization_fraction: f32, root_refinement_period: int,
	root_refinement_size_scale, subtree_refinement_size_scale: f32, nonpriority_period: int,
	frame_index: i32, leaf_count: int,
) -> Tree_Refinement_Schedule
{
	if leaf_count <= 0 || root_refinement_period <= 0 || nonpriority_period <= 0
	{
		return {};
	}
	refine_root := frame_index % i32(root_refinement_period) == 0;
	target_optimized_leaf_count := int(math.ceil(f32(leaf_count) * optimization_fraction));
	sqrt_leaf_count := math.sqrt(f32(leaf_count));
	target_root_refinement_size := int(math.ceil(sqrt_leaf_count * root_refinement_size_scale));
	subtree_refinement_size := int(math.ceil(sqrt_leaf_count * subtree_refinement_size_scale));
	subtree_refinements_per_root_cost := f32(0);
	if target_root_refinement_size > 1 && subtree_refinement_size > 1
	{
		subtree_refinements_per_root_cost =
			f32(target_root_refinement_size) * math.log2(f32(target_root_refinement_size)) /
			(f32(subtree_refinement_size) * math.log2(f32(subtree_refinement_size)));
	}
	root_cost := f32(0);
	if refine_root
	{
		root_cost = subtree_refinements_per_root_cost;
	}
	subtree_count_value := f32(target_optimized_leaf_count) / f32(subtree_refinement_size) - root_cost;
	subtree_refinement_count := 0;
	if subtree_count_value > 0
	{
		whole := int(math.floor(subtree_count_value));
		fraction := subtree_count_value - f32(whole);
		subtree_refinement_count = whole;
		if fraction > 0.5 || fraction == 0.5 && whole & 1 != 0
		{
			subtree_refinement_count += 1;
		}
	}
	if !refine_root
	{
		subtree_refinement_count = max(1, subtree_refinement_count);
	}
	priority := Reference_State.Missing;
	if (frame_index / i32(root_refinement_period)) % i32(nonpriority_period) != 0
	{
		priority = .Present;
	}
	root_refinement_size := 0;
	if refine_root
	{
		root_refinement_size = target_root_refinement_size;
	}
	return {
		root_refinement_size=root_refinement_size,
		subtree_refinement_count=subtree_refinement_count,
		subtree_refinement_size=subtree_refinement_size,
		use_priority_queue=priority,
	};
}
broad_phase_default_active_refinement_scheduler :: proc "contextless" (
	frame_index: i32, leaf_count: int,
) -> Tree_Refinement_Schedule
{
	return broad_phase_default_refinement_scheduler(1.0 / 20.0, 2, 1, 4, 16, frame_index, leaf_count);
}
broad_phase_default_static_refinement_scheduler :: proc "contextless" (
	frame_index: i32, leaf_count: int,
) -> Tree_Refinement_Schedule
{
	return broad_phase_default_refinement_scheduler(1.0 / 100.0, 2, 1, 4, 16, frame_index, leaf_count);
}
broad_phase_refinement_cost :: proc "contextless" (schedule: Tree_Refinement_Schedule) -> f32
{
	root_cost := f32(schedule.root_refinement_size) * math.log2(f32(schedule.root_refinement_size + 1));
	subtree_cost := f32(schedule.subtree_refinement_size * schedule.subtree_refinement_count) *
		math.log2(f32(schedule.subtree_refinement_size + 1));
	return root_cost + subtree_cost;
}
broad_phase_refinement_task_counts :: proc "contextless" (
	active_schedule, static_schedule: Tree_Refinement_Schedule, target_total_task_count: int,
) -> (target_active_task_count, target_static_task_count: int)
{
	if target_total_task_count <= 0
	{
		return;
	}
	active_cost := broad_phase_refinement_cost(active_schedule);
	static_cost := broad_phase_refinement_cost(static_schedule);
	total_cost := active_cost + static_cost;
	active_fraction := f32(0.5);
	if total_cost > 0
	{
		active_fraction = active_cost / total_cost;
	}
	target_active_task_count = clamp(
		int(math.ceil(active_fraction * f32(target_total_task_count))), 0, target_total_task_count,
	);
	target_static_task_count = target_total_task_count - target_active_task_count;
	return;
}
broad_phase_update :: proc "contextless" (
	broad_phase: ^Broad_Phase, dispatcher: ^threading.Thread_Dispatcher_Boundary = nil,
) -> Physics_Status
{
	status := Physics_Status.Ok;
	if broad_phase.bounds_state != .Predicted
	{
		status = broad_phase_update_bounds(broad_phase);
		if status != .Ok
		{
			return status;
		}
	}
	workspace := &broad_phase.maintenance_workspace;
	if dispatcher != nil && (
		dispatcher.dispatch == nil || dispatcher.worker_count <= 0 || dispatcher.worker_count > workspace.worker_count
	)
	{
		return .Invalid_Argument;
	}
	active_schedule := broad_phase_default_active_refinement_scheduler(
		broad_phase.frame_index, broad_phase.active_tree.leaf_count,
	);
	static_schedule := broad_phase_default_static_refinement_scheduler(
		broad_phase.frame_index, broad_phase.static_tree.leaf_count,
	);
	for worker_index in 0 ..< workspace.worker_count
	{
		workspace.statuses.memory[worker_index] = .Ok;
		workspace.worker_hits.memory[worker_index] = 0;
	}
	minimum_leaf_count_for_threading :: 256;
	use_threads := dispatcher != nil && dispatcher.worker_count > 1 && (
		broad_phase.active_tree.leaf_count >= minimum_leaf_count_for_threading ||
		broad_phase.static_tree.leaf_count >= minimum_leaf_count_for_threading
	);
	if use_threads
	{
		target_total_task_count := dispatcher.worker_count;
		target_active_task_count, target_static_task_count := broad_phase_refinement_task_counts(
			active_schedule, static_schedule, target_total_task_count,
		);
		active_target_count, active_task_count, active_total_subtree_leaf_count, prepare_status := tree_prepare_refinement_tasks(
			&broad_phase.active_tree, active_schedule, &broad_phase.active_subtree_refinement_start_index,
			workspace.refinement_targets, .Active, workspace.task_records,
		);
		if prepare_status != .Ok
		{
			return prepare_status;
		}
		static_target_count, static_task_count, static_total_subtree_leaf_count, static_prepare_status := tree_prepare_refinement_tasks(
			&broad_phase.static_tree, static_schedule, &broad_phase.static_subtree_refinement_start_index,
			workspace.static_refinement_targets, .Static, workspace.static_task_records,
		);
		if static_prepare_status != .Ok
		{
			return static_prepare_status;
		}
		ctx := Tree_Update2_Context{
			active_tree=&broad_phase.active_tree,
			static_tree=&broad_phase.static_tree,
			workspace=workspace,
			active_schedule=active_schedule,
			static_schedule=static_schedule,
			active_target_count=active_target_count,
			static_target_count=static_target_count,
			active_task_count=active_task_count,
			static_task_count=static_task_count,
			active_total_subtree_leaf_count=active_total_subtree_leaf_count,
			static_total_subtree_leaf_count=static_total_subtree_leaf_count,
			target_active_task_count=target_active_task_count,
			target_static_task_count=target_static_task_count,
			target_total_task_count=target_total_task_count,
			cache_active_tree=.Present,
		};
		status = tree_dispatch_update2_entries(&ctx, dispatcher);
	}
	else
	{
		status = tree_refine2_single(
			&broad_phase.static_tree, static_schedule, &broad_phase.static_subtree_refinement_start_index,
			workspace, .Static,
		);
		if status == .Ok
		{
			status = tree_refine2_single(
				&broad_phase.active_tree, active_schedule, &broad_phase.active_subtree_refinement_start_index,
				workspace, .Active,
			);
		}
		if status == .Ok
		{
			status = tree_refit2_with_cache_optimization_single(&broad_phase.active_tree, workspace);
		}
	}
	if status == .Ok
	{
		broad_phase.bounds_state = .Current;
		next_frame := i32(0);
		if broad_phase.frame_index != max(i32)
		{
			next_frame = broad_phase.frame_index + 1;
		}
		broad_phase.active_tree.refinement_frame = u32(next_frame);
		broad_phase.static_tree.refinement_frame = u32(next_frame);
		broad_phase.frame_index = next_frame;
	}
	return status;
}
