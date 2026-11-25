package physics

import core_math "core:math"
import math "entasis:math"

import simulation "entasis:internal/simulation"

@(private)
body_dynamics_mut :: #force_inline proc "contextless" (
	world: ^World, handle: Body_Handle,
) -> (^world_data, ^simulation.Simulation, ^simulation.Body_Dynamics, simulation.Body_Memory_Location, Status)
{
	data := world_data_get(world);
	if data == nil || data.simulation.state == .Disposed
	{
		return nil, nil, nil, {}, .Disposed;
	}
	if data.simulation.state != .Ready
	{
		return nil, nil, nil, {}, .Invalid_Argument;
	}
	location, status := simulation.bodies_resolve(&data.simulation.bodies, handle);
	if status != .Ok
	{
		return data, &data.simulation, nil, {}, status;
	}
	set := &data.simulation.bodies.sets.memory[location.set_index];
	return data, &data.simulation, &set.dynamics_state.memory[location.index], location, .Ok;
}

// body_apply_linear_impulse applies an instantaneous linear impulse without
// awakening the body. this matches the low-level body-reference behavior
// ownership: owner thread while the world is idle. allocation: none
body_apply_linear_impulse :: proc "contextless" (
	world: ^World, handle: Body_Handle, impulse: Vector3,
) -> Status
{
	data, _, dynamics, _, status := body_dynamics_mut(world, handle);
	if status != .Ok
	{
		return status;
	}
	world_invalidate_views_data(data);
	dynamics.motion.velocity.linear = math.vector3_add(
		dynamics.motion.velocity.linear,
		math.vector3_scale(impulse, dynamics.inertia.local.inverse_mass),
	);
	return .Ok;
}

// body_apply_angular_impulse applies an instantaneous angular impulse using the
// body's current world inverse inertia tensor without awakening the body
// ownership: owner thread while the world is idle. allocation: none
body_apply_angular_impulse :: proc "contextless" (
	world: ^World, handle: Body_Handle, angular_impulse: Vector3,
) -> Status
{
	data, _, dynamics, _, status := body_dynamics_mut(world, handle);
	if status != .Ok
	{
		return status;
	}
	world_invalidate_views_data(data);
	rotation := math.matrix3x3_from_quaternion(dynamics.motion.pose.orientation);
	world_inverse_inertia := math.symmetric3x3_rotation_sandwich(
		rotation, dynamics.inertia.local.inverse_inertia_tensor,
	);
	delta := math.symmetric3x3_transform(angular_impulse, world_inverse_inertia);
	dynamics.motion.velocity.angular = math.vector3_add(
		dynamics.motion.velocity.angular, delta,
	);
	return .Ok;
}

// body_apply_impulse applies an impulse at a world-space offset from the body
// center of mass. the body is not implicitly awakened
// ownership: owner thread while the world is idle. allocation: none
body_apply_impulse :: proc "contextless" (
	world: ^World, handle: Body_Handle, impulse, offset: Vector3,
) -> Status
{
	data, _, dynamics, _, status := body_dynamics_mut(world, handle);
	if status != .Ok
	{
		return status;
	}
	world_invalidate_views_data(data);
	dynamics.motion.velocity.linear = math.vector3_add(
		dynamics.motion.velocity.linear,
		math.vector3_scale(impulse, dynamics.inertia.local.inverse_mass),
	);
	angular_impulse := math.vector3_cross(offset, impulse);
	rotation := math.matrix3x3_from_quaternion(dynamics.motion.pose.orientation);
	world_inverse_inertia := math.symmetric3x3_rotation_sandwich(
		rotation, dynamics.inertia.local.inverse_inertia_tensor,
	);
	angular_delta := math.symmetric3x3_transform(
		angular_impulse, world_inverse_inertia,
	);
	dynamics.motion.velocity.angular = math.vector3_add(
		dynamics.motion.velocity.angular, angular_delta,
	);
	return .Ok;
}

// body_velocity_at_offset returns the world-space velocity at an offset from
// the body's center of mass. allocation: none
body_velocity_at_offset :: proc "contextless" (
	world: ^World, handle: Body_Handle, offset: Vector3,
) -> (Vector3, Status)
{
	_, _, dynamics, _, status := body_dynamics_mut(world, handle);
	if status != .Ok
	{
		return {}, status;
	}
	return math.vector3_add(
		dynamics.motion.velocity.linear,
		math.vector3_cross(dynamics.motion.velocity.angular, offset),
	), .Ok;
}

// body_bounds returns the current broad-phase bounds of a collidable body.
// sleeping bodies are read from the static broad-phase tree. allocation: none
body_bounds :: proc "contextless" (
	world: ^World, handle: Body_Handle,
) -> (Bounding_Box, Status)
{
	_, simulation_value, _, location, status := body_dynamics_mut(world, handle);
	if status != .Ok
	{
		return {}, status;
	}
	set := &simulation_value.bodies.sets.memory[location.set_index];
	collidable_value := &set.collidables.memory[location.index];
	if simulation.typed_index_state(collidable_value.shape) != .Present ||
		collidable_value.broad_phase_index < 0
	{
		return {}, .Not_Found;
	}
	tree_kind, find_status := simulation.broad_phase_find_body_leaf(
		&simulation_value.broad_phase, handle, int(collidable_value.broad_phase_index),
	);
	if find_status != .Ok
	{
		return {}, find_status;
	}
	tree := &simulation_value.broad_phase.active_tree;
	if tree_kind == .Static
	{
		tree = &simulation_value.broad_phase.static_tree;
	}
	bounds: simulation.Tree_Bounds;
	bounds_status: Status;
	bounds, bounds_status = simulation.tree_get_leaf_bounds(tree, int(collidable_value.broad_phase_index));
	if bounds_status != .Ok
	{
		return {}, bounds_status;
	}
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return simulation.world_precision_bounds_to_float(bounds);
	}
	else
	{
		return bounds, .Ok;
	}
}

// body_motion_bounds predicts the local World box of a registered shape from
// a body snapshot over dt seconds. velocities supplied by the caller must bound
// the motion, including any acceleration. the minimum speculative margin still
// applies at zero dt. read on the idle World owner thread without invalidating views
body_motion_bounds :: proc "contextless" (
	world: ^World, state: ^Body_State, dt: f32,
) -> (Bounding_Box, Status)
{
	data: ^world_data = world_data_get(world);
	if data == nil || data.simulation.state == .Disposed
	{
		return {}, .Disposed;
	}
	if data.simulation.state != .Ready || state == nil || !(dt >= 0 && dt <= core_math.F32_MAX)
	{
		return {}, .Invalid_Argument;
	}
	shapes: ^simulation.Shape_Registry = simulation.simulation_shape_registry(&data.simulation);
	shape: Shape_Bounds;
	status: Status;
	shape, status = simulation.shape_registry_compute_bounds(shapes, state.collidable.shape, state.pose.orientation);
	if status != .Ok
	{
		return {}, status;
	}
	minimum, maximum: Vector3;
	minimum, maximum = simulation.broad_phase_motion_bounds_expansion(state.velocity.linear, state.velocity.angular,
		dt, shape.maximum_radius, shape.maximum_angular_expansion, core_math.F32_MAX);
	angular: f32 = simulation.broad_phase_angular_bounds_expansion(math.vector3_length(state.velocity.angular),
		dt, shape.maximum_radius, shape.maximum_angular_expansion);
	margin: f32 = clamp(math.vector3_length(state.velocity.linear)*dt+angular,
		state.collidable.minimum_speculative_margin, state.collidable.maximum_speculative_margin);
	padding: Vector3 = {margin, margin, margin};
	return {
		min=math.vector3_subtract(math.vector3_add(state.pose.position, math.vector3_add(shape.min, minimum)), padding),
		max=math.vector3_add(math.vector3_add(state.pose.position, math.vector3_add(shape.max, maximum)), padding),
	}, .Ok;
}

// body_update_bounds recomputes one body's broad-phase bounds after an advanced
// direct pose write. it does not refit the complete tree
// ownership: owner thread while the world is idle. allocation: none
body_update_bounds :: proc "contextless" (
	world: ^World, handle: Body_Handle,
) -> Status
{
	data, simulation_value, dynamics, location, status := body_dynamics_mut(world, handle);
	if status != .Ok
	{
		return status;
	}
	set := &simulation_value.bodies.sets.memory[location.set_index];
	collidable_value := &set.collidables.memory[location.index];
	if simulation.typed_index_state(collidable_value.shape) != .Present ||
		collidable_value.broad_phase_index < 0
	{
		return .Not_Found;
	}
	position: simulation.Tree_Position = simulation.broad_phase_body_position(set, int(location.index));
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		if dynamics.motion.pose.position != simulation.world_precision_position_cache(position)
		{
			position = simulation.world_precision_position_from_float(dynamics.motion.pose.position);
		}
	}
	bounds: simulation.Tree_Bounds;
	bounds_status: Status;
	bounds, bounds_status = simulation.broad_phase_shape_bounds(
		&simulation_value.shapes, collidable_value.shape, position, dynamics.motion.pose.orientation,
	);
	if bounds_status != .Ok
	{
		return bounds_status;
	}
	tree_kind, find_status := simulation.broad_phase_find_body_leaf(
		&simulation_value.broad_phase, handle, int(collidable_value.broad_phase_index),
	);
	if find_status != .Ok
	{
		return find_status;
	}
	tree := &simulation_value.broad_phase.active_tree;
	if tree_kind == .Static
	{
		tree = &simulation_value.broad_phase.static_tree;
	}
	update_status := simulation.tree_update_bounds(
		tree, int(collidable_value.broad_phase_index), bounds,
	);
	if update_status == .Ok
	{
		when simulation.PRECISION_MODE == .Double_Coordinates
		{
			set.global_positions.memory[location.index] = position;
		}
		world_invalidate_views_data(data);
	}
	return update_status;
}

// static_bounds returns one static's current broad-phase bounds
// allocation: none
static_bounds :: proc "contextless" (
	world: ^World, handle: Static_Handle,
) -> (Bounding_Box, Status)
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
	index, status := simulation.statics_resolve(&data.simulation.statics, handle);
	if status != .Ok
	{
		return {}, status;
	}
	static_value := &data.simulation.statics.statics.memory[index];
	if static_value.broad_phase_index < 0
	{
		return {}, .Not_Found;
	}
	bounds: simulation.Tree_Bounds;
	bounds_status: Status;
	bounds, bounds_status = simulation.tree_get_leaf_bounds(&data.simulation.broad_phase.static_tree, int(static_value.broad_phase_index));
	if bounds_status != .Ok
	{
		return {}, bounds_status;
	}
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return simulation.world_precision_bounds_to_float(bounds);
	}
	else
	{
		return bounds, .Ok;
	}
}

// static_update_bounds recomputes one static's broad-phase bounds after an
// advanced direct pose write. it does not awaken overlapping bodies
// ownership: owner thread while the world is idle. allocation: none
static_update_bounds :: proc "contextless" (
	world: ^World, handle: Static_Handle,
) -> Status
{
	data := world_data_get(world);
	if data == nil || data.simulation.state == .Disposed
	{
		return .Disposed;
	}
	if data.simulation.state != .Ready
	{
		return .Invalid_Argument;
	}
	index, status := simulation.statics_resolve(&data.simulation.statics, handle);
	if status != .Ok
	{
		return status;
	}
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		data.simulation.statics.local_bounds.memory[index] = {};
	}
	static_value := &data.simulation.statics.statics.memory[index];
	if static_value.broad_phase_index < 0
	{
		return .Not_Found;
	}
	position: simulation.Tree_Position = simulation.broad_phase_static_position(&data.simulation.statics, index);
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		if static_value.pose.position != simulation.world_precision_position_cache(position)
		{
			position = simulation.world_precision_position_from_float(static_value.pose.position);
		}
	}
	local_bounds: simulation.Shape_Bounds;
	bounds: simulation.Tree_Bounds;
	bounds_status: Status;
	bounds, bounds_status = simulation.broad_phase_shape_bounds(
		&data.simulation.shapes, static_value.shape, position, static_value.pose.orientation, &local_bounds,
	);
	if bounds_status != .Ok
	{
		return bounds_status;
	}
	update_status := simulation.tree_update_bounds(
		&data.simulation.broad_phase.static_tree,
		int(static_value.broad_phase_index),
		bounds,
	);
	if update_status == .Ok
	{
		when simulation.PRECISION_MODE == .Double_Coordinates
		{
			data.simulation.statics.global_positions.memory[index] = position;
			simulation.statics_publish_local_bounds(&data.simulation.statics, index, local_bounds);
		}
		world_invalidate_views_data(data);
	}
	return update_status;
}
