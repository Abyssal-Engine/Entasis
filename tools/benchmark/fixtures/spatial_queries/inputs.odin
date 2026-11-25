package spatial_queries

import math "entasis:math"

import physics "entasis:physics"

centered_grid_coordinate :: #force_inline proc "contextless" (
	base_center, spacing: f32,
	coordinate, count: int,
) -> f32
{
	return base_center + spacing * (f32(coordinate) - 0.5 * f32(count - 1));
}

uncentered_grid_coordinate :: #force_inline proc "contextless" (
	base_center, spacing: f32,
	coordinate: int,
) -> f32
{
	return base_center + spacing * f32(coordinate);
}

vector_component :: #force_inline proc "contextless" (
	value: math.Vector3,
	component: int,
) -> f32
{
	if component == 0
	{
		return value.x;
	}
	if component == 1
	{
		return value.y;
	}
	return value.z;
}

vector_set_component :: #force_inline proc "contextless" (
	value: math.Vector3,
	component: int,
	component_value: f32,
) -> math.Vector3
{
	result := value;
	if component == 0
	{
		result.x = component_value;
	}
	else if component == 1
	{
		result.y = component_value;
	}
	else
	{
		result.z = component_value;
	}
	return result;
}

query_generate :: proc "contextless" (global_index: int, ray_pattern: Ray_Pattern = .Axial) -> (math.Vector3, math.Vector3)
{
	family_index := global_index;
	if global_index >= RAY_QUERY_COUNT + SPHERE_CAST_QUERY_COUNT
	{
		family_index -= RAY_QUERY_COUNT + SPHERE_CAST_QUERY_COUNT;
	}
	else if global_index >= RAY_QUERY_COUNT
	{
		family_index -= RAY_QUERY_COUNT;
	}
	sample := family_index / 2;
	intended_hit := (family_index & 1) == 0;
	slot := sample % STATIC_BODY_COUNT;
	ix := slot % STATIC_GRID_X;
	iz := (slot / STATIC_GRID_X) % STATIC_GRID_Z;
	iy := slot / (STATIC_GRID_X * STATIC_GRID_Z);
	center := math.Vector3{
		centered_grid_coordinate(STATIC_BASE_CENTER_X, STATIC_SPACING, ix, STATIC_GRID_X),
		uncentered_grid_coordinate(STATIC_BASE_CENTER_Y, STATIC_SPACING, iy),
		centered_grid_coordinate(STATIC_BASE_CENTER_Z, STATIC_SPACING, iz, STATIC_GRID_Z),
	};
	scene_minimum := math.Vector3{
		centered_grid_coordinate(STATIC_BASE_CENTER_X, STATIC_SPACING, 0, STATIC_GRID_X) - STATIC_HALF_EXTENT,
		STATIC_BASE_CENTER_Y - STATIC_HALF_EXTENT,
		centered_grid_coordinate(STATIC_BASE_CENTER_Z, STATIC_SPACING, 0, STATIC_GRID_Z) - STATIC_HALF_EXTENT,
	};
	scene_maximum := math.Vector3{
		centered_grid_coordinate(STATIC_BASE_CENTER_X, STATIC_SPACING, STATIC_GRID_X - 1, STATIC_GRID_X) + STATIC_HALF_EXTENT,
		uncentered_grid_coordinate(STATIC_BASE_CENTER_Y, STATIC_SPACING, STATIC_GRID_Y - 1) + STATIC_HALF_EXTENT,
		centered_grid_coordinate(STATIC_BASE_CENTER_Z, STATIC_SPACING, STATIC_GRID_Z - 1, STATIC_GRID_Z) + STATIC_HALF_EXTENT,
	};
	face := sample % 6;
	axis := face / 2;
	if global_index >= RAY_QUERY_COUNT + SPHERE_CAST_QUERY_COUNT
	{
		overlap_center := center;
		if !intended_hit
		{
			overlap_center = vector_set_component(
				overlap_center,
				axis,
				vector_component(scene_maximum, axis) + MISS_OFFSET,
			);
		}
		return overlap_center, {};
	}
	face_sign := -1;
	if (face & 1) != 0
	{
		face_sign = 1;
	}
	first_transverse := 0;
	if axis == 0
	{
		first_transverse = 1;
	}
	origin, direction: math.Vector3;
	for component in 0 ..< 3
	{
		if component == axis
		{
			coordinate := vector_component(scene_minimum, component) - 5;
			direction_component := f32(1);
			if face_sign > 0
			{
				coordinate = vector_component(scene_maximum, component) + 5;
				direction_component = -1;
			}
			origin = vector_set_component(origin, component, coordinate);
			direction = vector_set_component(direction, component, direction_component);
		}
		else
		{
			coordinate := vector_component(center, component);
			if !intended_hit && component == first_transverse
			{
				coordinate = vector_component(scene_maximum, component) + MISS_OFFSET;
			}
			origin = vector_set_component(origin, component, coordinate);
		}
	}
	if global_index < RAY_QUERY_COUNT && ray_pattern == .Oblique
	{
		t_to_center := (vector_component(center, axis) - vector_component(origin, axis)) /
			vector_component(direction, axis);
		for component in 0 ..< 3
		{
			if component == axis
			{
				continue;
			}
			transverse_direction := f32(1.0 / 64.0);
			if (sample >> uint(component)) & 1 != 0
			{
				transverse_direction = -transverse_direction;
			}
			coordinate := vector_component(center, component) - t_to_center * transverse_direction;
			if !intended_hit && component == first_transverse
			{
				coordinate = vector_component(scene_maximum, component) + MISS_OFFSET;
				transverse_direction = f32(1.0 / 64.0);
			}
			origin = vector_set_component(origin, component, coordinate);
			direction = vector_set_component(direction, component, transverse_direction);
		}
	}
	return origin, direction;
}

query_inputs_create :: proc(owner: ^Benchmark_Owner, ray_pattern: Ray_Pattern) -> Case_Status
{
	if owner == nil
	{
		return .Invalid_Argument;
	}
	owner.ray_inputs = make([]Ray_Input, RAY_QUERY_COUNT);
	owner.sphere_cast_inputs = make([]Sphere_Cast_Input, SPHERE_CAST_QUERY_COUNT);
	owner.overlap_inputs = make([]Overlap_Input, OVERLAP_QUERY_COUNT);
	if owner.ray_inputs == nil || owner.sphere_cast_inputs == nil || owner.overlap_inputs == nil
	{
		return .Allocation_Failed;
	}
	for index in 0 ..< RAY_QUERY_COUNT
	{
		origin, direction := query_generate(index, ray_pattern);
		owner.ray_inputs[index] = {
			ray={origin=origin, direction=direction, maximum_t=QUERY_DISTANCE},
		};
	}
	for index in 0 ..< SPHERE_CAST_QUERY_COUNT
	{
		origin, direction := query_generate(RAY_QUERY_COUNT + index);
		owner.sphere_cast_inputs[index] = {
			pose=physics.pose(origin),
			velocity=physics.velocity(direction),
		};
	}
	half_extent := math.Vector3{OVERLAP_HALF_EXTENT, OVERLAP_HALF_EXTENT, OVERLAP_HALF_EXTENT};
	for index in 0 ..< OVERLAP_QUERY_COUNT
	{
		center, _ := query_generate(RAY_QUERY_COUNT + SPHERE_CAST_QUERY_COUNT + index);
		owner.overlap_inputs[index] = {
			bounds={
				min=math.vector3_subtract(center, half_extent),
				max=math.vector3_add(center, half_extent),
			},
		};
	}
	return .Ok;
}

query_inputs_destroy :: proc(owner: ^Benchmark_Owner)
{
	if owner == nil
	{
		return;
	}
	if owner.ray_inputs != nil
	{
		delete(owner.ray_inputs);
	}
	if owner.sphere_cast_inputs != nil
	{
		delete(owner.sphere_cast_inputs);
	}
	if owner.overlap_inputs != nil
	{
		delete(owner.overlap_inputs);
	}
	owner.ray_inputs = nil;
	owner.sphere_cast_inputs = nil;
	owner.overlap_inputs = nil;
}
