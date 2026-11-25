package simulation


broad_phase_set_owner_index_trusted :: proc "contextless" (
	broad_phase: ^Broad_Phase, reference: Collidable_Reference, index: i32,
)
{
	mobility := collidable_reference_mobility(reference);
	if mobility == .Static
	{
		static_handle := collidable_reference_raw_handle(reference);
		static_index := broad_phase.statics.handle_to_index.memory[static_handle];
		broad_phase.statics.statics.memory[static_index].broad_phase_index = index;
		return;
	}
	location := broad_phase.bodies.handle_to_location.memory[collidable_reference_raw_handle(reference)];
	broad_phase.bodies.sets.memory[location.set_index].collidables.memory[location.index].broad_phase_index = index;
	return;
}
broad_phase_set_owner_index :: proc "contextless" (
	broad_phase: ^Broad_Phase, reference: Collidable_Reference, index: i32,
) -> Physics_Status
{
	mobility := collidable_reference_mobility(reference);
	if mobility == .Static
	{
		_, status := statics_resolve(broad_phase.statics, {collidable_reference_raw_handle(reference)});
		if status != .Ok
		{
			return status;
		}
	}
	else
	{
		_, status := bodies_resolve(broad_phase.bodies, {collidable_reference_raw_handle(reference)});
		if status != .Ok
		{
			return status;
		}
	}
	broad_phase_set_owner_index_trusted(broad_phase, reference, index);
	return .Ok;
}
broad_phase_add_leaf :: proc (
	broad_phase: ^Broad_Phase, tree_kind: Broad_Phase_Tree,
	reference: Collidable_Reference, bounds: Tree_Bounds,
) -> (int, Physics_Status)
{
	if broad_phase == nil || broad_phase.state != .Ready
	{
		return -1, .Disposed;
	}
	tree := &broad_phase.active_tree;
	leaves := &broad_phase.active_leaves;
	if tree_kind == .Static
	{
		tree = &broad_phase.static_tree;
		leaves = &broad_phase.static_leaves;
	}
	if tree.leaf_count >= int(leaves.length)
	{
		current_capacity := int(leaves.length);
		if current_capacity > max(int) / 2
		{
			return -1, .Capacity_Missing;
		}
		target_capacity := max(current_capacity * 2, tree.leaf_count + 1);
		active_capacity := max(int(broad_phase.active_leaves.length), 1);
		static_capacity := max(int(broad_phase.static_leaves.length), 1);
		if tree_kind == .Active
		{
			active_capacity = target_capacity;
		}
		if tree_kind == .Static
		{
			static_capacity = target_capacity;
		}
		capacity_status := broad_phase_ensure_capacity(
			broad_phase, active_capacity, static_capacity, 1,
		);
		if capacity_status != .Ok
		{
			return -1, capacity_status;
		}
		tree = &broad_phase.active_tree;
		leaves = &broad_phase.active_leaves;
		if tree_kind == .Static
		{
			tree = &broad_phase.static_tree;
			leaves = &broad_phase.static_leaves;
		}
	}
	leaf_index, status := tree_add(tree, bounds);
	if status != .Ok
	{
		return -1, status;
	}
	leaves.memory[leaf_index] = reference;
	owner_status := broad_phase_set_owner_index(broad_phase, reference, i32(leaf_index));
	if owner_status != .Ok
	{
		_, _ = tree_remove_at(tree, leaf_index);
		leaves.memory[leaf_index] = {};
		return -1, owner_status;
	}
	return leaf_index, .Ok;
}
broad_phase_add_body :: proc (broad_phase: ^Broad_Phase, handle: Body_Handle) -> Physics_Status
{
	if broad_phase == nil || broad_phase.state != .Ready || broad_phase.shapes == nil
	{
		return .Disposed;
	}
	location, status := bodies_resolve(broad_phase.bodies, handle);
	if status != .Ok
	{
		return status;
	}
	set := &broad_phase.bodies.sets.memory[location.set_index];
	collidable := &set.collidables.memory[location.index];
	if typed_index_state(collidable.shape) != .Present || collidable.broad_phase_index >= 0
	{
		return .Invalid_Argument;
	}
	bounds, bounds_status := broad_phase_shape_bounds(
		broad_phase.shapes, collidable.shape, broad_phase_body_position(set, int(location.index)),
		set.dynamics_state.memory[location.index].motion.pose.orientation,
	);
	if bounds_status != .Ok
	{
		return bounds_status;
	}
	mobility := body_inertia_mobility(set.dynamics_state.memory[location.index].inertia.local);
	reference, reference_status := collidable_reference_body(mobility, handle);
	if reference_status != .Ok
	{
		return reference_status;
	}
	tree_kind := Broad_Phase_Tree.Static;
	if location.set_index == BODIES_ACTIVE_SET_INDEX
	{
		tree_kind = .Active;
	}
	_, add_status := broad_phase_add_leaf(broad_phase, tree_kind, reference, bounds);
	return add_status;
}
broad_phase_add_static :: proc (broad_phase: ^Broad_Phase, handle: Static_Handle) -> Physics_Status
{
	if broad_phase == nil || broad_phase.state != .Ready || broad_phase.shapes == nil
	{
		return .Disposed;
	}
	index, status := statics_resolve(broad_phase.statics, handle);
	if status != .Ok
	{
		return status;
	}
	static := &broad_phase.statics.statics.memory[index];
	if static.broad_phase_index >= 0
	{
		return .Invalid_Argument;
	}
	local_bounds: Shape_Bounds;
	when PRECISION_MODE == .Double_Coordinates
	{
		broad_phase.statics.local_bounds.memory[index] = {};
	}
	bounds, bounds_status := broad_phase_shape_bounds(
			broad_phase.shapes, static.shape, broad_phase_static_position(broad_phase.statics, index), static.pose.orientation, &local_bounds,
		);
	if bounds_status != .Ok
	{
		return bounds_status;
	}
	reference, reference_status := collidable_reference_static(handle);
	if reference_status != .Ok
	{
		return reference_status;
	}
	_, add_status := broad_phase_add_leaf(broad_phase, .Static, reference, bounds);
	when PRECISION_MODE == .Double_Coordinates
	{
		if add_status == .Ok
		{
			statics_publish_local_bounds(broad_phase.statics, index, local_bounds);
		}
	}
	return add_status;
}
broad_phase_remove_leaf :: proc "contextless" (
	broad_phase: ^Broad_Phase, tree_kind: Broad_Phase_Tree, leaf_index: int,
) -> Physics_Status
{
	tree := &broad_phase.active_tree;
	leaves := &broad_phase.active_leaves;
	if tree_kind == .Static
	{
		tree = &broad_phase.static_tree;
		leaves = &broad_phase.static_leaves;
	}
	if leaf_index < 0 || leaf_index >= tree.leaf_count
	{
		return .Not_Found;
	}
	removed_reference := leaves.memory[leaf_index];
	result, status := tree_remove_at(tree, leaf_index);
	if status != .Ok
	{
		return status;
	}
	if result.moved_leaf_original_index >= 0
	{
		moved_reference := leaves.memory[result.moved_leaf_original_index];
		leaves.memory[result.moved_leaf_new_index] = moved_reference;
		owner_status := broad_phase_set_owner_index(broad_phase, moved_reference, result.moved_leaf_new_index);
		if owner_status != .Ok
		{
			return owner_status;
		}
	}
	leaves.memory[tree.leaf_count] = {};
	return broad_phase_set_owner_index(broad_phase, removed_reference, -1);
}
broad_phase_remove_leaf_trusted :: proc "contextless" (
	broad_phase: ^Broad_Phase, tree_kind: Broad_Phase_Tree, leaf_index: int,
)
{
	tree := &broad_phase.active_tree;
	leaves := &broad_phase.active_leaves;
	if tree_kind == .Static
	{
		tree = &broad_phase.static_tree;
		leaves = &broad_phase.static_leaves;
	}
	removed_reference := leaves.memory[leaf_index];
	result := tree_remove_at_trusted(tree, leaf_index);
	if result.moved_leaf_original_index >= 0
	{
		moved_reference := leaves.memory[result.moved_leaf_original_index];
		leaves.memory[result.moved_leaf_new_index] = moved_reference;
		broad_phase_set_owner_index_trusted(broad_phase, moved_reference, result.moved_leaf_new_index);
	}
	leaves.memory[tree.leaf_count] = {};
	broad_phase_set_owner_index_trusted(broad_phase, removed_reference, -1);
}
broad_phase_find_body_leaf :: proc "contextless" (
	broad_phase: ^Broad_Phase, handle: Body_Handle, broad_phase_index: int,
) -> (Broad_Phase_Tree, Physics_Status)
{
	if broad_phase_index >= 0 && broad_phase_index < broad_phase.active_tree.leaf_count
	{
		reference := broad_phase.active_leaves.memory[broad_phase_index];
		if collidable_reference_mobility(reference) != .Static &&
			collidable_reference_raw_handle(reference) == handle.value
		{
			return .Active, .Ok;
		}
	}
	if broad_phase_index >= 0 && broad_phase_index < broad_phase.static_tree.leaf_count
	{
		reference := broad_phase.static_leaves.memory[broad_phase_index];
		if collidable_reference_mobility(reference) != .Static &&
			collidable_reference_raw_handle(reference) == handle.value
		{
			return .Static, .Ok;
		}
	}
	return .Active, .Not_Found;
}
broad_phase_remove_body :: proc "contextless" (broad_phase: ^Broad_Phase, handle: Body_Handle) -> Physics_Status
{
	location, status := bodies_resolve(broad_phase.bodies, handle);
	if status != .Ok
	{
		return status;
	}
	leaf_index := int(broad_phase.bodies.sets.memory[location.set_index].collidables.memory[location.index].broad_phase_index);
	tree_kind, find_status := broad_phase_find_body_leaf(broad_phase, handle, leaf_index);
	if find_status != .Ok
	{
		return find_status;
	}
	return broad_phase_remove_leaf(broad_phase, tree_kind, leaf_index);
}
broad_phase_remove_static :: proc "contextless" (broad_phase: ^Broad_Phase, handle: Static_Handle) -> Physics_Status
{
	index, status := statics_resolve(broad_phase.statics, handle);
	if status != .Ok
	{
		return status;
	}
	leaf_index := int(broad_phase.statics.statics.memory[index].broad_phase_index);
	if leaf_index < 0 || leaf_index >= broad_phase.static_tree.leaf_count
	{
		return .Not_Found;
	}
	reference := broad_phase.static_leaves.memory[leaf_index];
	if collidable_reference_mobility(reference) != .Static || collidable_reference_raw_handle(reference) != handle.value
	{
		return .Not_Found;
	}
	return broad_phase_remove_leaf(broad_phase, .Static, leaf_index);
}
broad_phase_refresh_body_membership :: proc (
	broad_phase: ^Broad_Phase, handle: Body_Handle,
) -> Physics_Status
{
	location, status := bodies_resolve(broad_phase.bodies, handle);
	if status != .Ok
	{
		return status;
	}
	leaf_index := int(broad_phase.bodies.sets.memory[location.set_index].collidables.memory[location.index].broad_phase_index);
	if leaf_index >= 0
	{
		tree_kind, find_status := broad_phase_find_body_leaf(broad_phase, handle, leaf_index);
		if find_status != .Ok
		{
			return find_status;
		}
		remove_status := broad_phase_remove_leaf(broad_phase, tree_kind, leaf_index);
		if remove_status != .Ok
		{
			return remove_status;
		}
	}
	location, status = bodies_resolve(broad_phase.bodies, handle);
	if status != .Ok
	{
		return status;
	}
	set := &broad_phase.bodies.sets.memory[location.set_index];
	if typed_index_state(set.collidables.memory[location.index].shape) != .Present
	{
		return .Ok;
	}
	return broad_phase_add_body(broad_phase, handle);
}
broad_phase_prepare_body_description_change :: proc (
	broad_phase: ^Broad_Phase, handle: Body_Handle, description: ^Body_Description,
	global_position: ^Global_Position = nil,
) -> (Broad_Phase_Body_Description_Change, Physics_Status)
{
	if broad_phase == nil || broad_phase.state != .Ready ||
		broad_phase.shapes == nil || description == nil
	{
		return {}, .Disposed;
	}
	validation := body_description_validate(description);
	if validation != .Ok
	{
		return {}, validation;
	}
	location, status := bodies_resolve(broad_phase.bodies, handle);
	if status != .Ok
	{
		return {}, status;
	}
	set := &broad_phase.bodies.sets.memory[location.set_index];
	collidable := &set.collidables.memory[location.index];
	old_shape_state := typed_index_state(collidable.shape);
	new_shape_state := typed_index_state(description.collidable.shape);
	source_tree := Broad_Phase_Tree.Active;
	source_leaf_index := int(collidable.broad_phase_index);
	if old_shape_state == .Present
	{
		if source_leaf_index < 0
		{
			return {}, .Invalid_Description;
		}
		source_tree, status = broad_phase_find_body_leaf(
			broad_phase, handle, source_leaf_index,
		);
		if status != .Ok
		{
			return {}, status;
		}
	}
	else if source_leaf_index >= 0
	{
		return {}, .Invalid_Description;
	}
	target_tree := Broad_Phase_Tree.Static;
	if location.set_index == BODIES_ACTIVE_SET_INDEX
	{
		target_tree = .Active;
	}
	change := Broad_Phase_Body_Description_Change{
		handle=handle,
		source_tree=source_tree,
		target_tree=target_tree,
		source_leaf_index=i32(source_leaf_index),
		state=.Unchanged,
	};
	if new_shape_state == .Present
	{
		position: Tree_Position = tree_position_from_local(description.pose.position);
		when PRECISION_MODE == .Double_Coordinates
		{
			if global_position != nil
			{
				position = global_position^;
			}
		}
		change.bounds, status = broad_phase_shape_bounds(
			broad_phase.shapes, description.collidable.shape, position, description.pose.orientation,
		);
		if status != .Ok
		{
			return {}, status;
		}
		if change.bounds.min.x > change.bounds.max.x ||
			change.bounds.min.y > change.bounds.max.y ||
			change.bounds.min.z > change.bounds.max.z
		{
			return {}, .Invalid_Description;
		}
		mobility := body_inertia_mobility(description.local_inertia);
		change.reference, status = collidable_reference_body(mobility, handle);
		if status != .Ok
		{
			return {}, status;
		}
	}
	if old_shape_state == .Present
	{
		if new_shape_state != .Present
		{
			change.state = .Remove;
			return change, .Ok;
		}
		if source_tree == target_tree
		{
			change.state = .Update;
			return change, .Ok;
		}
		change.state = .Move;
	}
	else if new_shape_state == .Present
	{
		change.state = .Add;
	}
	else
	{
		return change, .Ok;
	}
	target_tree_owner := &broad_phase.active_tree;
	target_leaves := &broad_phase.active_leaves;
	if target_tree == .Static
	{
		target_tree_owner = &broad_phase.static_tree;
		target_leaves = &broad_phase.static_leaves;
	}
	required_capacity := target_tree_owner.leaf_count + 1;
	target_capacity := max(int(target_leaves.length), required_capacity);
	if required_capacity > int(target_leaves.length) ||
		required_capacity > int(target_tree_owner.leaves.length)
	{
		if int(target_leaves.length) > max(int) / 2
		{
			return {}, .Capacity_Missing;
		}
		target_capacity = max(int(target_leaves.length) * 2, required_capacity);
	}
	active_capacity := max(int(broad_phase.active_leaves.length), 1);
	static_capacity := max(int(broad_phase.static_leaves.length), 1);
	if target_tree == .Active
	{
		active_capacity = target_capacity;
	}
	if target_tree == .Static
	{
		static_capacity = target_capacity;
	}
	status = broad_phase_ensure_capacity(
		broad_phase, active_capacity, static_capacity, 1,
	);
	if status != .Ok
	{
		return {}, status;
	}
	return change, .Ok;
}
broad_phase_commit_body_description_change :: proc "contextless" (
	broad_phase: ^Broad_Phase, change: ^Broad_Phase_Body_Description_Change,
)
{
	switch change.state
	{
		case .Unchanged:
			return;
		case .Remove:
			broad_phase_remove_leaf_trusted(
				broad_phase, change.source_tree, int(change.source_leaf_index),
			);
		case .Update:
			tree := &broad_phase.active_tree;
			leaves := &broad_phase.active_leaves;
			if change.target_tree == .Static
			{
				tree = &broad_phase.static_tree;
				leaves = &broad_phase.static_leaves;
			}
			_ = tree_update_bounds(tree, int(change.source_leaf_index), change.bounds);
			leaves.memory[change.source_leaf_index] = change.reference;
			broad_phase_set_owner_index_trusted(
				broad_phase, change.reference, change.source_leaf_index,
			);
		case .Add:
			tree := &broad_phase.active_tree;
			leaves := &broad_phase.active_leaves;
			if change.target_tree == .Static
			{
				tree = &broad_phase.static_tree;
				leaves = &broad_phase.static_leaves;
			}
			leaf_index := tree_add_trusted(tree, change.bounds);
			leaves.memory[leaf_index] = change.reference;
			broad_phase_set_owner_index_trusted(
				broad_phase, change.reference, i32(leaf_index),
			);
		case .Move:
			broad_phase_remove_leaf_trusted(
				broad_phase, change.source_tree, int(change.source_leaf_index),
			);
			tree := &broad_phase.active_tree;
			leaves := &broad_phase.active_leaves;
			if change.target_tree == .Static
			{
				tree = &broad_phase.static_tree;
				leaves = &broad_phase.static_leaves;
			}
			leaf_index := tree_add_trusted(tree, change.bounds);
			leaves.memory[leaf_index] = change.reference;
			broad_phase_set_owner_index_trusted(
				broad_phase, change.reference, i32(leaf_index),
			);
	}
}
broad_phase_prepare_body_migration :: proc "contextless" (
	broad_phase: ^Broad_Phase, handle: Body_Handle, target_tree: Broad_Phase_Tree,
) -> (Broad_Phase_Body_Migration, Physics_Status)
{
	location, status := bodies_resolve(broad_phase.bodies, handle);
	if status != .Ok
	{
		return {}, status;
	}
	set := &broad_phase.bodies.sets.memory[location.set_index];
	collidable := &set.collidables.memory[location.index];
	if typed_index_state(collidable.shape) != .Present
	{
		if collidable.broad_phase_index >= 0
		{
			return {}, .Invalid_Argument;
		}
		return {handle=handle, target_tree=target_tree, state=.Missing}, .Ok;
	}
	leaf_index := int(collidable.broad_phase_index);
	source_tree, find_status := broad_phase_find_body_leaf(broad_phase, handle, leaf_index);
	if find_status != .Ok || source_tree == target_tree
	{
		return {}, .Invalid_Argument;
	}
	tree := &broad_phase.active_tree;
	leaves := &broad_phase.active_leaves;
	if source_tree == .Static
	{
		tree = &broad_phase.static_tree;
		leaves = &broad_phase.static_leaves;
	}
	bounds, bounds_status := tree_get_leaf_bounds(tree, leaf_index);
	if bounds_status != .Ok
	{
		return {}, bounds_status;
	}
	return {
		bounds=bounds,
		reference=leaves.memory[leaf_index],
		handle=handle,
		source_tree=source_tree,
		target_tree=target_tree,
		state=.Present,
	}, .Ok;
}
broad_phase_validate_body_migration_capacity :: proc "contextless" (
	broad_phase: ^Broad_Phase, target_tree: Broad_Phase_Tree, migration_count: int,
) -> Physics_Status
{
	if broad_phase == nil || broad_phase.state != .Ready || migration_count < 0
	{
		return .Invalid_Argument;
	}
	tree := &broad_phase.active_tree;
	leaves := &broad_phase.active_leaves;
	if target_tree == .Static
	{
		tree = &broad_phase.static_tree;
		leaves = &broad_phase.static_leaves;
	}
	target_leaf_count := tree.leaf_count + migration_count;
	target_node_count := max(target_leaf_count - 1, 1);
	if target_leaf_count > int(leaves.length) || target_leaf_count > int(tree.leaves.length) ||
		target_node_count > int(tree.nodes.length) || target_node_count > int(tree.metanodes.length)
	{
		return .Capacity_Missing;
	}
	return .Ok;
}
broad_phase_commit_body_migration :: proc "contextless" (
	broad_phase: ^Broad_Phase, migration: ^Broad_Phase_Body_Migration,
)
{
	if migration.state == .Missing
	{
		return;
	}
	location := broad_phase.bodies.handle_to_location.memory[migration.handle.value];
	collidable := &broad_phase.bodies.sets.memory[location.set_index].collidables.memory[location.index];
	broad_phase_remove_leaf_trusted(broad_phase, migration.source_tree, int(collidable.broad_phase_index));
	tree := &broad_phase.active_tree;
	leaves := &broad_phase.active_leaves;
	if migration.target_tree == .Static
	{
		tree = &broad_phase.static_tree;
		leaves = &broad_phase.static_leaves;
	}
	leaf_index := tree_add_trusted(tree, migration.bounds);
	leaves.memory[leaf_index] = migration.reference;
	broad_phase_set_owner_index_trusted(broad_phase, migration.reference, i32(leaf_index));
}
broad_phase_reference_bounds :: proc "contextless" (
	broad_phase: ^Broad_Phase, reference: Collidable_Reference,
	local_bounds: ^Shape_Bounds = nil,
) -> (Tree_Bounds, Physics_Status)
{
	if collidable_reference_mobility(reference) == .Static
	{
		index, status := statics_resolve(broad_phase.statics, {collidable_reference_raw_handle(reference)});
		if status != .Ok
		{
			return {}, status;
		}
		when PRECISION_MODE == .Double_Coordinates
		{
			broad_phase.statics.local_bounds.memory[index] = {};
		}
		static := &broad_phase.statics.statics.memory[index];
		return broad_phase_shape_bounds(
			broad_phase.shapes, static.shape, broad_phase_static_position(broad_phase.statics, index), static.pose.orientation, local_bounds,
		);
	}
	location, status := bodies_resolve(broad_phase.bodies, {collidable_reference_raw_handle(reference)});
	if status != .Ok
	{
		return {}, status;
	}
	set := &broad_phase.bodies.sets.memory[location.set_index];
	return broad_phase_shape_bounds(
		broad_phase.shapes, set.collidables.memory[location.index].shape,
		broad_phase_body_position(set, int(location.index)),
		set.dynamics_state.memory[location.index].motion.pose.orientation,
	);
}
broad_phase_update_bounds :: proc "contextless" (broad_phase: ^Broad_Phase) -> Physics_Status
{
	if broad_phase == nil || broad_phase.state != .Ready || broad_phase.shapes == nil
	{
		return .Disposed;
	}
	for leaf_index in 0 ..< broad_phase.active_tree.leaf_count
	{
		reference: Collidable_Reference = broad_phase.active_leaves.memory[leaf_index];
		local_bounds: Shape_Bounds;
		bounds, status := broad_phase_reference_bounds(broad_phase, reference, &local_bounds);
		if status != .Ok
		{
			return status;
		}
		status = broad_phase_update_leaf_bounds(broad_phase, .Active, leaf_index, bounds);
		if status != .Ok
		{
			return status;
		}
		when PRECISION_MODE == .Double_Coordinates
		{
			if collidable_reference_mobility(reference) == .Static
			{
				index: int;
				index, _ = statics_resolve(broad_phase.statics, {collidable_reference_raw_handle(reference)});
				statics_publish_local_bounds(broad_phase.statics, index, local_bounds);
			}
		}
	}
	for leaf_index in 0 ..< broad_phase.static_tree.leaf_count
	{
		reference: Collidable_Reference = broad_phase.static_leaves.memory[leaf_index];
		local_bounds: Shape_Bounds;
		bounds, status := broad_phase_reference_bounds(broad_phase, reference, &local_bounds);
		if status != .Ok
		{
			return status;
		}
		status = broad_phase_update_leaf_bounds(broad_phase, .Static, leaf_index, bounds);
		if status != .Ok
		{
			return status;
		}
		when PRECISION_MODE == .Double_Coordinates
		{
			if collidable_reference_mobility(reference) == .Static
			{
				index: int;
				index, _ = statics_resolve(broad_phase.statics, {collidable_reference_raw_handle(reference)});
				statics_publish_local_bounds(broad_phase.statics, index, local_bounds);
			}
		}
	}
	return .Ok;
}
