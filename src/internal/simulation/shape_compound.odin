// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"

import core_math "core:math"

compound_create :: proc (
	compound: ^Compound, children: [^]Compound_Child, child_count: int, pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	if compound == nil || children == nil || child_count <= 0 || pool == nil
	{
		return .Invalid_Description;
	}
	for index in 0 ..< child_count
	{
		if typed_index_state(children[index].shape_index) != .Present ||
			abs(math.quaternion_length_squared(children[index].local_orientation) - 1) > 1e-3
		{
			return .Invalid_Description;
		}
	}
	buffer, status := shape_copy_buffer(pool, children, child_count);
	if status != .Ok
	{
		return status;
	}
	compound^ = {children=buffer};
	return .Ok;
}

compound_dispose :: proc (compound: ^Compound, pool: ^memory.Buffer_Pool) -> Physics_Status
{
	if compound == nil || pool == nil || compound.children.memory == nil
	{
		return .Disposed;
	}
	physics_return_buffer(pool, &compound.children);
	compound^ = {};
	return .Ok;
}

compound_bounds :: proc "contextless" (
	compound: ^Compound, orientation: math.Quaternion, registry: ^Shape_Registry,
) -> (Shape_Bounds, Physics_Status)
{
	if compound == nil || compound.children.memory == nil || compound.children.length <= 0 || registry == nil
	{
		return {}, .Invalid_Description;
	}
	result := Shape_Bounds{
		min={f32(core_math.F32_MAX), f32(core_math.F32_MAX), f32(core_math.F32_MAX)},
		max={-f32(core_math.F32_MAX), -f32(core_math.F32_MAX), -f32(core_math.F32_MAX)},
	};
	for index in 0 ..< compound.children.length
	{
		child := &compound.children.memory[index];
		child_orientation := math.quaternion_concatenate(child.local_orientation, orientation);
		child_bounds, status := shape_registry_compute_bounds(registry, child.shape_index, child_orientation);
		if status != .Ok
		{
			return {}, status;
		}
		child_offset := math.quaternion_transform(child.local_position, orientation);
		child_bounds.min = math.vector3_add(child_bounds.min, child_offset);
		child_bounds.max = math.vector3_add(child_bounds.max, child_offset);
		result.min = math.vector3_min(result.min, child_bounds.min);
		result.max = math.vector3_max(result.max, child_bounds.max);
		child_radius := math.vector3_length(child.local_position) + child_bounds.maximum_radius;
		result.maximum_radius = max(result.maximum_radius, child_radius);
	}
	// children need not surround the compound origin. a half-turn can move them by 2R
	result.maximum_angular_expansion = 2 * result.maximum_radius;
	return result, .Ok;
}

compound_center_of_mass :: proc "contextless" (
	compound: ^Compound, child_masses: [^]f32, mass_count: int,
) -> (center: math.Vector3, inverse_mass: f32, status: Physics_Status)
{
	if compound == nil || compound.children.memory == nil || child_masses == nil ||
		mass_count != int(compound.children.length) || mass_count <= 0
	{
		return {}, 0, .Invalid_Argument;
	}
	mass_sum: f32;
	for index in 0 ..< mass_count
	{
		mass := child_masses[index];
		if mass <= 0
		{
			return {}, 0, .Invalid_Description;
		}
		center = math.vector3_add(center, math.vector3_scale(compound.children.memory[index].local_position, mass));
		mass_sum += mass;
	}
	if mass_sum <= 0
	{
		return {}, 0, .Invalid_Description;
	}
	inverse_mass = 1 / mass_sum;
	center = math.vector3_scale(center, inverse_mass);
	return center, inverse_mass, .Ok;
}

compound_inertia_weighted_at_center :: proc "contextless" (
	compound: ^Compound, registry: ^Shape_Registry, child_masses: [^]f32, mass_count: int,
	center: math.Vector3,
) -> (Body_Inertia, Physics_Status)
{
	_, inverse_mass, center_status := compound_center_of_mass(compound, child_masses, mass_count);
	if center_status != .Ok || registry == nil
	{
		return {}, .Invalid_Argument;
	}
	summed: math.Symmetric3x3;
	for index in 0 ..< mass_count
	{
		child := &compound.children.memory[index];
		child_mass := child_masses[index];
		child_inertia, status := shape_registry_compute_inertia(registry, child.shape_index, child_mass);
		if status != .Ok
		{
			return {}, status;
		}
		local_tensor := math.symmetric3x3_invert(child_inertia.inverse_inertia_tensor);
		basis := math.matrix3x3_from_quaternion(child.local_orientation);
		rotated := math.symmetric3x3_rotation_sandwich(basis, local_tensor);
		p := math.vector3_subtract(child.local_position, center);
		offset := math.Symmetric3x3{
			child_mass * (p.y*p.y + p.z*p.z),
			-child_mass * p.x*p.y,
			child_mass * (p.x*p.x + p.z*p.z),
			-child_mass * p.x*p.z,
			-child_mass * p.y*p.z,
			child_mass * (p.x*p.x + p.y*p.y),
		};
		summed = math.symmetric3x3_add(summed, math.symmetric3x3_add(rotated, offset));
	}
	tensor_inertia, tensor_status := shape_inertia_from_tensor(summed, 1 / inverse_mass);
	return tensor_inertia, tensor_status;
}

compound_inertia_weighted :: proc "contextless" (
	compound: ^Compound, registry: ^Shape_Registry, child_masses: [^]f32, mass_count: int,
) -> (Body_Inertia, Physics_Status)
{
	return compound_inertia_weighted_at_center(compound, registry, child_masses, mass_count, {});
}

compound_inertia_weighted_recenter :: proc "contextless" (
	compound: ^Compound, registry: ^Shape_Registry, child_masses: [^]f32, mass_count: int,
) -> (Body_Inertia, math.Vector3, Physics_Status)
{
	center, _, center_status := compound_center_of_mass(compound, child_masses, mass_count);
	if center_status != .Ok
	{
		return {}, {}, center_status;
	}
	inertia, inertia_status := compound_inertia_weighted_at_center(
		compound, registry, child_masses, mass_count, center,
	);
	if inertia_status != .Ok
	{
		return {}, {}, inertia_status;
	}
	for index in 0 ..< mass_count
	{
		compound.children.memory[index].local_position = math.vector3_subtract(
			compound.children.memory[index].local_position, center,
		);
	}
	return inertia, center, .Ok;
}

big_compound_inertia_weighted :: proc "contextless" (
	compound: ^Big_Compound, registry: ^Shape_Registry, child_masses: [^]f32, mass_count: int,
) -> (Body_Inertia, Physics_Status)
{
	if compound == nil
	{
		return {}, .Invalid_Argument;
	}
	proxy := Compound{children=compound.children};
	return compound_inertia_weighted(&proxy, registry, child_masses, mass_count);
}

big_compound_create :: proc (
	compound: ^Big_Compound, children: [^]Compound_Child, child_count: int,
	registry: ^Shape_Registry, pool: ^memory.Buffer_Pool,
) -> Physics_Status
{
	if compound == nil || registry == nil || pool == nil || children == nil || child_count <= 0
	{
		return .Invalid_Description;
	}
	child_buffer, child_status := shape_copy_buffer(pool, children, child_count);
	if child_status != .Ok
	{
		return child_status;
	}
	bounds_buffer, bounds_status := memory.buffer_pool_take_at_least(pool, math.Bounding_Box, child_count);
	if bounds_status != .Ok
	{
		physics_return_buffer(pool, &child_buffer);
		return physics_memory_status(bounds_status);
	}
	bounds_buffer.length = i32(child_count);
	for index in 0 ..< child_count
	{
		child := &children[index];
		bounds, status := shape_registry_compute_bounds(registry, child.shape_index, child.local_orientation);
		if status != .Ok
		{
			physics_return_buffer(pool, &bounds_buffer);
			physics_return_buffer(pool, &child_buffer);
			return status;
		}
		bounds_buffer.memory[index] = {
			min=math.vector3_add(bounds.min, child.local_position),
			max=math.vector3_add(bounds.max, child.local_position),
		};
	}
	tree: Tree;
	tree_status := tree_initialize(&tree, child_count, pool);
	if tree_status != .Ok
	{
		physics_return_buffer(pool, &bounds_buffer);
		physics_return_buffer(pool, &child_buffer);
		return tree_status;
	}
	build_status := tree_build(&tree, bounds_buffer.memory, child_count);
	if build_status != .Ok
	{
		_ = tree_dispose(&tree);
		physics_return_buffer(pool, &bounds_buffer);
		physics_return_buffer(pool, &child_buffer);
		return build_status;
	}
	compound^ = {children=child_buffer, child_bounds=bounds_buffer, tree=tree};
	return .Ok;
}

big_compound_dispose :: proc (compound: ^Big_Compound, pool: ^memory.Buffer_Pool) -> Physics_Status
{
	if compound == nil || pool == nil || compound.children.memory == nil
	{
		return .Disposed;
	}
	_ = tree_dispose(&compound.tree);
	physics_return_buffer(pool, &compound.child_bounds);
	physics_return_buffer(pool, &compound.children);
	compound^ = {};
	return .Ok;
}

big_compound_bounds :: proc "contextless" (compound: ^Big_Compound, orientation: math.Quaternion) -> Shape_Bounds
{
	result := Shape_Bounds{
		min={f32(core_math.F32_MAX), f32(core_math.F32_MAX), f32(core_math.F32_MAX)},
		max={-f32(core_math.F32_MAX), -f32(core_math.F32_MAX), -f32(core_math.F32_MAX)},
	};
	for index in 0 ..< compound.child_bounds.length
	{
		bounds := compound.child_bounds.memory[index];
		corners := [8]math.Vector3{
			{bounds.min.x, bounds.min.y, bounds.min.z}, {bounds.max.x, bounds.min.y, bounds.min.z},
			{bounds.min.x, bounds.max.y, bounds.min.z}, {bounds.max.x, bounds.max.y, bounds.min.z},
			{bounds.min.x, bounds.min.y, bounds.max.z}, {bounds.max.x, bounds.min.y, bounds.max.z},
			{bounds.min.x, bounds.max.y, bounds.max.z}, {bounds.max.x, bounds.max.y, bounds.max.z},
		};
		for corner in corners
		{
			rotated := math.quaternion_transform(corner, orientation);
			result.min = math.vector3_min(result.min, rotated);
			result.max = math.vector3_max(result.max, rotated);
			result.maximum_radius = max(result.maximum_radius, math.vector3_length(corner));
		}
	}
	// children need not surround the compound origin. a half-turn can move them by 2R
	result.maximum_angular_expansion = 2 * result.maximum_radius;
	return result;
}
