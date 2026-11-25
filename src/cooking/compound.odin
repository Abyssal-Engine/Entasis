// package cooking provides optional cold collision-asset preparation.
// it owns no scheduler and never mutates a live physics world while cooking
package cooking

import memory "entasis:memory"

import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Cooked_Compound_Child :: struct
{
	local_pose: physics.Rigid_Pose,
	shape_slot: i32,
}

Cooked_Compound :: struct
{
	children: memory.Buffer(Cooked_Compound_Child),
	owner:    ^Cooking_Context,
	state:    Cooked_Asset_State,
}

// cook_compound copies portable local poses and child-shape slots. import maps
// each slot through a caller-provided shape-handle table
cook_compound :: proc (
	ctx: ^Cooking_Context,
	children: []Cooked_Compound_Child,
) -> (Cooked_Compound, physics.Status)
{
	if ctx == nil || ctx.state != .Ready || len(children) <= 0
	{
		return {}, .Invalid_Description;
	}
	for child in children
	{
		if child.shape_slot < 0
		{
			return {}, .Invalid_Description;
		}
	}
	buffer, status := memory.buffer_pool_take_at_least(
		&ctx.pool, Cooked_Compound_Child, len(children),
	);
	if status != .Ok
	{
		return {}, cooking_status(status);
	}
	copy_status := memory.buffer_copy(
		memory.Buffer_View(Cooked_Compound_Child){
			memory=raw_data(children), length=len(children), capacity=len(children),
		},
		0, memory.buffer_view(buffer), 0, len(children),
	);
	if copy_status != .Ok
	{
		_ = memory.buffer_pool_return(&ctx.pool, &buffer);
		return {}, cooking_status(copy_status);
	}
	buffer.length = i32(len(children));
	ctx.live_assets += 1;
	return {children=buffer, owner=ctx, state=.Ready}, .Ok;
}

cooked_compound_import :: proc (
	world: ^physics.World,
	cooked: ^Cooked_Compound,
	shape_slots: []physics.Shape_Handle,
) -> (physics.Shape_Handle, physics.Status)
{
	if cooked == nil || cooked.state != .Ready || cooked.owner == nil ||
	cooked.owner.state != .Ready
	{
		return physics.shape_handle_invalid(), .Disposed;
	}
	if len(shape_slots) <= 0
	{
		return physics.shape_handle_invalid(), .Invalid_Argument;
	}
	temporary, take_status := memory.buffer_pool_take_at_least(
		&cooked.owner.pool, physics.Compound_Child, int(cooked.children.length),
	);
	if take_status != .Ok
	{
		return physics.shape_handle_invalid(), cooking_status(take_status);
	}
	temporary.length = cooked.children.length;
	for index in 0 ..< int(cooked.children.length)
	{
		source := cooked.children.memory[index];
		if source.shape_slot < 0 || int(source.shape_slot) >= len(shape_slots)
		{
			_ = memory.buffer_pool_return(&cooked.owner.pool, &temporary);
			return physics.shape_handle_invalid(), .Invalid_Description;
		}
		temporary.memory[index] = physics.compound_child(
			shape_slots[source.shape_slot], source.local_pose,
		);
	}
	handle, status := physics.shape_import_compound(
		world, temporary.memory[:int(temporary.length)],
	);
	_ = memory.buffer_pool_return(&cooked.owner.pool, &temporary);
	return handle, status;
}

cooked_compound_destroy :: proc (cooked: ^Cooked_Compound) -> physics.Status
{
	if cooked == nil || cooked.state != .Ready || cooked.owner == nil ||
	cooked.owner.state != .Ready
	{
		return .Disposed;
	}
	owner := cooked.owner;
	status := cooking_status(memory.buffer_pool_return(&owner.pool, &cooked.children));
	if status != .Ok
	{
		return status;
	}
	owner.live_assets -= 1;
	cooked^ = {state=.Disposed};
	return .Ok;
}

// Cooked_Big_Compound_Child carries a portable child slot and local-space
// bounds. local_bounds must already include local_pose translation and rotation
Cooked_Big_Compound_Child :: struct
{
	local_pose:   physics.Rigid_Pose,
	shape_slot:   i32,
	local_bounds: physics.Bounding_Box,
}

Cooked_Big_Compound :: struct
{
	children: memory.Buffer(Cooked_Compound_Child),
	bounds:   memory.Buffer(physics.Bounding_Box),
	tree:     simulation.Tree,
	owner:    ^Cooking_Context,
	state:    Cooked_Asset_State,
}

// cook_big_compound prepares a portable tree-accelerated compound without a
// live World. child bounds are supplied by the asset pipeline
cook_big_compound :: proc (
	ctx: ^Cooking_Context,
	children: []Cooked_Big_Compound_Child,
) -> (Cooked_Big_Compound, physics.Status)
{
	if ctx == nil || ctx.state != .Ready || len(children) <= 0
	{
		return {}, .Invalid_Description;
	}
	portable, child_status := memory.buffer_pool_take_at_least(
		&ctx.pool, Cooked_Compound_Child, len(children),
	);
	if child_status != .Ok
	{
		return {}, cooking_status(child_status);
	}
	bounds, bounds_status := memory.buffer_pool_take_at_least(
		&ctx.pool, physics.Bounding_Box, len(children),
	);
	if bounds_status != .Ok
	{
		_ = memory.buffer_pool_return(&ctx.pool, &portable);
		return {}, cooking_status(bounds_status);
	}
	portable.length = i32(len(children));
	bounds.length = i32(len(children));
	for index in 0 ..< len(children)
	{
		child := children[index];
		if child.shape_slot < 0
		{
			_ = memory.buffer_pool_return(&ctx.pool, &bounds);
			_ = memory.buffer_pool_return(&ctx.pool, &portable);
			return {}, .Invalid_Description;
		}
		portable.memory[index] = {
			local_pose=child.local_pose,
			shape_slot=child.shape_slot,
		};
		bounds.memory[index] = child.local_bounds;
	}
	tree: simulation.Tree;
	tree_status := simulation.tree_initialize(&tree, len(children), &ctx.pool);
	if tree_status != .Ok
	{
		_ = memory.buffer_pool_return(&ctx.pool, &bounds);
		_ = memory.buffer_pool_return(&ctx.pool, &portable);
		return {}, tree_status;
	}
	build_status := simulation.tree_build(&tree, bounds.memory, len(children));
	if build_status != .Ok
	{
		_ = simulation.tree_dispose(&tree);
		_ = memory.buffer_pool_return(&ctx.pool, &bounds);
		_ = memory.buffer_pool_return(&ctx.pool, &portable);
		return {}, build_status;
	}
	ctx.live_assets += 1;
	return {
		children=portable,
		bounds=bounds,
		tree=tree,
		owner=ctx,
		state=.Ready,
	}, .Ok;
}

cooked_big_compound_import :: proc (
	world: ^physics.World,
	cooked: ^Cooked_Big_Compound,
	shape_slots: []physics.Shape_Handle,
) -> (physics.Shape_Handle, physics.Status)
{
	if cooked == nil || cooked.state != .Ready || cooked.owner == nil ||
	cooked.owner.state != .Ready
	{
		return physics.shape_handle_invalid(), .Disposed;
	}
	mapped, take_status := memory.buffer_pool_take_at_least(
		&cooked.owner.pool, physics.Compound_Child, int(cooked.children.length),
	);
	if take_status != .Ok
	{
		return physics.shape_handle_invalid(), cooking_status(take_status);
	}
	mapped.length = cooked.children.length;
	for index in 0 ..< int(cooked.children.length)
	{
		source := cooked.children.memory[index];
		if source.shape_slot < 0 || int(source.shape_slot) >= len(shape_slots)
		{
			_ = memory.buffer_pool_return(&cooked.owner.pool, &mapped);
			return physics.shape_handle_invalid(), .Invalid_Description;
		}
		mapped.memory[index] = physics.compound_child(
			shape_slots[source.shape_slot], source.local_pose,
		);
	}
	handle, status := physics.shape_import_big_compound_cooked(
		world,
		mapped.memory[:int(mapped.length)],
		cooked.bounds.memory[:int(cooked.bounds.length)],
		&cooked.tree,
	);
	_ = memory.buffer_pool_return(&cooked.owner.pool, &mapped);
	return handle, status;
}

cooked_big_compound_destroy :: proc (
	cooked: ^Cooked_Big_Compound,
) -> physics.Status
{
	if cooked == nil || cooked.state != .Ready || cooked.owner == nil ||
	cooked.owner.state != .Ready
	{
		return .Disposed;
	}
	owner := cooked.owner;
	_ = simulation.tree_dispose(&cooked.tree);
	_ = memory.buffer_pool_return(&owner.pool, &cooked.bounds);
	_ = memory.buffer_pool_return(&owner.pool, &cooked.children);
	owner.live_assets -= 1;
	cooked^ = {state=.Disposed};
	return .Ok;
}
