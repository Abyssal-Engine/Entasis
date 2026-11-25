package simulation

import math "entasis:math"
import threading "entasis:threading"
import wide "entasis:internal/wide"

import "base:runtime"
import core_math "core:math"
import "core:simd"
import "core:sync"

broad_phase_angular_bounds_expansion :: proc "contextless" (
	angular_speed, dt, maximum_radius, maximum_angular_expansion: f32,
) -> f32
{
	// outside-origin hulls can move by 2R, so the old pi/3 clamp is insufficient.
	// on [0, pi], the sixth-order cosine truncation bounds the chord from above.
	// factor out angle and radius instead of squaring them: small angles do not
	// underflow before scaling, and a finite radius need not have a finite square
	angle: f32 = min(angular_speed * dt, f32(core_math.PI));
	angle_squared: f32 = angle * angle;
	chord_factor_squared: f32 = 1 + angle_squared * (-1.0 / 12.0 + angle_squared * (1.0 / 360.0));
	chord_factor: f32 = angle * core_math.sqrt(chord_factor_squared);
	expansion: f32 = maximum_radius * (chord_factor * (1 + 8 * core_math.F32_EPSILON));
	return min(maximum_angular_expansion, expansion);
}
broad_phase_motion_bounds_expansion :: proc "contextless" (
	linear_velocity, angular_velocity: math.Vector3, dt, maximum_radius,
	maximum_angular_expansion, maximum_allowed_expansion: f32,
) -> (min_expansion, max_expansion: math.Vector3)
{
	linear_displacement := math.vector3_scale(linear_velocity, dt);
	angular_expansion := broad_phase_angular_bounds_expansion(
		math.vector3_length(angular_velocity), dt, maximum_radius, maximum_angular_expansion,
	);
	angular := math.Vector3{angular_expansion, angular_expansion, angular_expansion};
	min_expansion = math.vector3_subtract(math.vector3_min({}, linear_displacement), angular);
	max_expansion = math.vector3_add(math.vector3_max({}, linear_displacement), angular);
	limit := math.Vector3{maximum_allowed_expansion, maximum_allowed_expansion, maximum_allowed_expansion};
	min_expansion = math.vector3_max(math.vector3_negate(limit), min_expansion);
	max_expansion = math.vector3_min(limit, max_expansion);
	return;
}
broad_phase_angular_bounds_expansion_wide :: #force_inline proc "contextless" (
	angular_speed: wide.F32x8, dt: f32,
	maximum_radius, maximum_angular_expansion: wide.F32x8,
) -> wide.F32x8
{
	// keep the expression tree identical to the scalar chord bound
	angle: wide.F32x8 = simd.min(simd.mul(angular_speed, wide.F32x8(dt)), wide.F32x8(f32(core_math.PI)));
	angle_squared: wide.F32x8 = simd.mul(angle, angle);
	chord_factor_squared: wide.F32x8 = simd.add(wide.F32x8(1), simd.mul(
		angle_squared, simd.add(wide.F32x8(-1.0 / 12.0), simd.mul(angle_squared, wide.F32x8(1.0 / 360.0))),
	));
	chord_factor: wide.F32x8 = simd.mul(angle, simd.sqrt(chord_factor_squared));
	expansion: wide.F32x8 = simd.mul(
		maximum_radius, simd.mul(chord_factor, wide.F32x8(1 + 8 * core_math.F32_EPSILON)),
	);
	return simd.min(maximum_angular_expansion, expansion);
}
broad_phase_motion_bounds_expansion_wide :: #force_inline proc "contextless" (
	linear_velocity: wide.Vector3_Wide, dt: f32, angular_expansion,
	maximum_allowed_expansion: wide.F32x8,
) -> (min_expansion, max_expansion: wide.Vector3_Wide)
{
	linear_displacement := wide.vector3_wide_scale(linear_velocity, wide.F32x8(dt));
	angular := wide.Vector3_Wide{angular_expansion, angular_expansion, angular_expansion};
	min_expansion = wide.vector3_wide_subtract(
		wide.vector3_wide_min({}, linear_displacement), angular,
	);
	max_expansion = wide.vector3_wide_add(
		wide.vector3_wide_max({}, linear_displacement), angular,
	);
	limit := wide.Vector3_Wide{
		maximum_allowed_expansion, maximum_allowed_expansion, maximum_allowed_expansion,
	};
	min_expansion = wide.vector3_wide_max(wide.vector3_wide_negate(limit), min_expansion);
	max_expansion = wide.vector3_wide_min(limit, max_expansion);
	return;
}
broad_phase_predict_bounds_body_state :: #force_inline proc "contextless" (
	broad_phase: ^Broad_Phase, body_index: int, dt: f32,
	position: math.Vector3, orientation: math.Quaternion, predicted_velocity: Body_Velocity,
) -> Physics_Status
{
	active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
	collidable := &active.collidables.memory[body_index];
	if typed_index_state(collidable.shape) != .Present
	{
		return .Ok;
	}
	bounds, bounds_status := shape_registry_compute_bounds(
		broad_phase.shapes, collidable.shape, orientation,
	);
	if bounds_status != .Ok
	{
		return bounds_status;
	}
	linear_speed := math.vector3_length(predicted_velocity.linear);
	angular_expansion := broad_phase_angular_bounds_expansion(
		math.vector3_length(predicted_velocity.angular), dt,
		bounds.maximum_radius, bounds.maximum_angular_expansion,
	);
	margin := clamp(
		linear_speed * dt + angular_expansion,
		collidable.minimum_speculative_margin, collidable.maximum_speculative_margin,
	);
	maximum_allowed_expansion := margin;
	if collidable.continuity.mode != .Discrete
	{
		maximum_allowed_expansion = core_math.F32_MAX;
	}
	min_expansion, max_expansion := broad_phase_motion_bounds_expansion(
		predicted_velocity.linear, predicted_velocity.angular, dt,
		bounds.maximum_radius, bounds.maximum_angular_expansion, maximum_allowed_expansion,
	);
	world_bounds: Tree_Bounds;
	world_bounds, bounds_status = broad_phase_bounds_from_local(
		broad_phase_body_position(active, body_index),
		{
			min=math.vector3_add(bounds.min, min_expansion),
			max=math.vector3_add(bounds.max, max_expansion),
		},
	);
	if bounds_status != .Ok
	{
		return bounds_status;
	}
	leaf_index := int(collidable.broad_phase_index);
	if leaf_index < 0 || leaf_index >= broad_phase.active_tree.leaf_count
	{
		return .Invalid_Argument;
	}
	leaf := broad_phase.active_tree.leaves.memory[leaf_index];
	child := tree_child(
		&broad_phase.active_tree.nodes.memory[tree_leaf_node_index(leaf)], tree_leaf_child_index(leaf),
	);
	collidable.speculative_margin = margin;
	child.min = world_bounds.min;
	child.max = world_bounds.max;
	return .Ok;
}
// inputs are body-local envelopes, including speculative motion. the existing
// worker owns each live body/leaf once, only the final scatter reads its f64
// position. masked/tail slots never read the authoritative position column
broad_phase_scatter_bounds_contiguous_wide :: #force_inline proc "contextless" (
	broad_phase: ^Broad_Phase, first_body_index, body_count: int,
	minimum, maximum: wide.Vector3_Wide, speculative_margin: wide.F32x8,
) -> Physics_Status
{
	when PRECISION_MODE == .Double_Coordinates
	{
		active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
		for lane in 0 ..< body_count
		{
			body_index := first_body_index + lane;
			collidable := &active.collidables.memory[body_index];
			if typed_index_state(collidable.shape) != .Present
			{
				continue;
			}
			bounds: Tree_Bounds;
			status: Physics_Status;
			bounds, status = broad_phase_bounds_from_local(
				broad_phase_body_position(active, body_index),
				{
					min=wide.vector3_wide_read_slot(minimum, lane),
					max=wide.vector3_wide_read_slot(maximum, lane),
				},
			);
			if status != .Ok
			{
				return status;
			}
			leaf_index := int(collidable.broad_phase_index);
			if leaf_index < 0 || leaf_index >= broad_phase.active_tree.leaf_count
			{
				return .Invalid_Argument;
			}
			leaf := broad_phase.active_tree.leaves.memory[leaf_index];
			child := tree_child(
				&broad_phase.active_tree.nodes.memory[tree_leaf_node_index(leaf)],
				tree_leaf_child_index(leaf),
			);
			collidable.speculative_margin = simd.extract(speculative_margin, lane);
			child.min = bounds.min;
			child.max = bounds.max;
		}
		return .Ok;
	}
	else
	{
		active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
		for lane in 0 ..< body_count
		{
			body_index := first_body_index + lane;
			collidable := &active.collidables.memory[body_index];
			if typed_index_state(collidable.shape) != .Present
			{
				continue;
			}
			collidable.speculative_margin = simd.extract(speculative_margin, lane);
			leaf_index := int(collidable.broad_phase_index);
			if leaf_index < 0 || leaf_index >= broad_phase.active_tree.leaf_count
			{
				return .Invalid_Argument;
			}
			leaf := broad_phase.active_tree.leaves.memory[leaf_index];
			child := tree_child(
				&broad_phase.active_tree.nodes.memory[tree_leaf_node_index(leaf)],
				tree_leaf_child_index(leaf),
			);
			child.min = wide.vector3_wide_read_slot(minimum, lane);
			child.max = wide.vector3_wide_read_slot(maximum, lane);
		}
		return .Ok;
	}
}
broad_phase_compute_contiguous_primitive_bounds_wide :: #force_inline proc "contextless" (
	broad_phase: ^Broad_Phase, first_body_index, body_count, type_id: int,
	orientation: wide.Quaternion_Wide,
) -> (
	minimum, maximum: wide.Vector3_Wide,
	maximum_radius, maximum_angular_expansion: wide.F32x8,
	supported: Reference_State,
)
{
	active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
	batch := &broad_phase.shapes.batches[type_id];
	switch type_id
	{
		case SPHERE_TYPE_ID:
			wide_value: Sphere_Wide;
			for lane in 0 ..< body_count
			{
				shape_index := int(typed_index_index(active.collidables.memory[first_body_index + lane].shape));
				shape := (^Sphere)(&batch.data.memory[shape_index * batch.stride])^;
				sphere_wide_write_slot_trusted(&wide_value, lane, shape);
			}
			minimum, maximum = sphere_wide_bounds(wide_value);
			maximum_radius = wide_value.radius;
			maximum_angular_expansion = wide.F32x8(0);
		case CAPSULE_TYPE_ID:
			wide_value: Capsule_Wide;
			for lane in 0 ..< body_count
			{
				shape_index := int(typed_index_index(active.collidables.memory[first_body_index + lane].shape));
				shape := (^Capsule)(&batch.data.memory[shape_index * batch.stride])^;
				capsule_wide_write_slot_trusted(&wide_value, lane, shape);
			}
			minimum, maximum = capsule_wide_bounds(wide_value, orientation);
			maximum_radius = simd.add(wide_value.half_length, wide_value.radius);
			maximum_angular_expansion = wide_value.half_length;
		case BOX_TYPE_ID:
			wide_value: Box_Wide;
			for lane in 0 ..< body_count
			{
				shape_index := int(typed_index_index(active.collidables.memory[first_body_index + lane].shape));
				shape := (^Box)(&batch.data.memory[shape_index * batch.stride])^;
				box_wide_write_slot_trusted(&wide_value, lane, shape);
			}
			minimum, maximum = box_wide_bounds(wide_value, orientation);
			maximum_radius = simd.sqrt(simd.add(
				simd.mul(wide_value.half_width, wide_value.half_width),
				simd.add(
				simd.mul(wide_value.half_height, wide_value.half_height),
				simd.mul(wide_value.half_length, wide_value.half_length),
			),
			));
			minimum_extent := simd.min(wide_value.half_width, simd.min(wide_value.half_height, wide_value.half_length));
			maximum_angular_expansion = simd.sub(maximum_radius, minimum_extent);
		case TRIANGLE_TYPE_ID:
			wide_value: Triangle_Wide;
			for lane in 0 ..< body_count
			{
				shape_index := int(typed_index_index(active.collidables.memory[first_body_index + lane].shape));
				shape := (^Triangle)(&batch.data.memory[shape_index * batch.stride])^;
				triangle_wide_write_slot_trusted(&wide_value, lane, shape);
			}
			minimum, maximum = triangle_wide_bounds(wide_value, orientation);
			maximum_radius = simd.sqrt(simd.max(
				wide.vector3_wide_length_squared(wide_value.a),
				simd.max(
				wide.vector3_wide_length_squared(wide_value.b),
				wide.vector3_wide_length_squared(wide_value.c),
			),
			));
			maximum_angular_expansion = simd.mul(maximum_radius, wide.F32x8(2));
		case CYLINDER_TYPE_ID:
			wide_value: Cylinder_Wide;
			for lane in 0 ..< body_count
			{
				shape_index := int(typed_index_index(active.collidables.memory[first_body_index + lane].shape));
				shape := (^Cylinder)(&batch.data.memory[shape_index * batch.stride])^;
				cylinder_wide_write_slot_trusted(&wide_value, lane, shape);
			}
			minimum, maximum = cylinder_wide_bounds(wide_value, orientation);
			maximum_radius = simd.sqrt(simd.add(
				simd.mul(wide_value.half_length, wide_value.half_length),
				simd.mul(wide_value.radius, wide_value.radius),
			));
			maximum_angular_expansion = simd.sub(
				maximum_radius, simd.min(wide_value.half_length, wide_value.radius),
			);
		case:
			return {}, {}, {}, {}, .Missing;
	}
	return minimum, maximum, maximum_radius, maximum_angular_expansion, .Present;
}
broad_phase_predict_contiguous_primitive_bundle :: #force_no_inline proc "contextless" (
	broad_phase: ^Broad_Phase, first_body_index, body_count, type_id: int, dt: f32,
	position: wide.Vector3_Wide, orientation: wide.Quaternion_Wide,
	velocity: Body_Velocity_Wide,
) -> Physics_Status
{
	local_minimum, local_maximum, maximum_radius, maximum_angular_expansion, supported :=
		broad_phase_compute_contiguous_primitive_bounds_wide(
		broad_phase, first_body_index, body_count, type_id, orientation,
	);
	if supported != .Present
	{
		return .Invalid_Description;
	}

	active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
	minimum_margin_values: [wide.PRODUCTION_LANE_COUNT]f32;
	maximum_margin_values: [wide.PRODUCTION_LANE_COUNT]f32;
	allow_expansion_values: [wide.PRODUCTION_LANE_COUNT]i32;
	for lane in 0 ..< body_count
	{
		collidable := &active.collidables.memory[first_body_index + lane];
		minimum_margin_values[lane] = collidable.minimum_speculative_margin;
		maximum_margin_values[lane] = collidable.maximum_speculative_margin;
		if collidable.continuity.mode != .Discrete
		{
			allow_expansion_values[lane] = -1;
		}
	}
	linear_speed := wide.vector3_wide_length(velocity.linear);
	angular_expansion := broad_phase_angular_bounds_expansion_wide(
		wide.vector3_wide_length(velocity.angular), dt,
		maximum_radius, maximum_angular_expansion,
	);
	margin := simd.max(
		transmute(wide.F32x8)minimum_margin_values,
		simd.min(
		transmute(wide.F32x8)maximum_margin_values,
		simd.add(simd.mul(linear_speed, wide.F32x8(dt)), angular_expansion),
	),
	);
	maximum_allowed_expansion := wide.wide_select_f32(
		transmute(wide.I32x8)allow_expansion_values,
		wide.F32x8(f32(core_math.F32_MAX)), margin,
	);
	min_expansion, max_expansion := broad_phase_motion_bounds_expansion_wide(
		velocity.linear, dt, angular_expansion, maximum_allowed_expansion,
	);
	minimum := wide.vector3_wide_add(local_minimum, min_expansion);
	maximum := wide.vector3_wide_add(local_maximum, max_expansion);
	when PRECISION_MODE == .Float_Coordinates
	{
		minimum = wide.vector3_wide_add(position, minimum);
		maximum = wide.vector3_wide_add(position, maximum);
	}
	return broad_phase_scatter_bounds_contiguous_wide(
		broad_phase, first_body_index, body_count, minimum, maximum, margin,
	);
}
broad_phase_scatter_bounds_indices_wide :: #force_inline proc "contextless" (
	broad_phase: ^Broad_Phase, body_indices: ^[wide.PRODUCTION_LANE_COUNT]i32, body_count: int,
	minimum, maximum: wide.Vector3_Wide, speculative_margin: wide.F32x8,
) -> Physics_Status
{
	when PRECISION_MODE == .Double_Coordinates
	{
		active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
		for lane in 0 ..< body_count
		{
			body_index := int(body_indices[lane]);
			if body_index < 0 || body_index >= active.count
			{
				return .Invalid_Argument;
			}
			collidable := &active.collidables.memory[body_index];
			if typed_index_state(collidable.shape) != .Present
			{
				continue;
			}
			bounds: Tree_Bounds;
			status: Physics_Status;
			bounds, status = broad_phase_bounds_from_local(
				broad_phase_body_position(active, body_index),
				{
					min=wide.vector3_wide_read_slot(minimum, lane),
					max=wide.vector3_wide_read_slot(maximum, lane),
				},
			);
			if status != .Ok
			{
				return status;
			}
			leaf_index := int(collidable.broad_phase_index);
			if leaf_index < 0 || leaf_index >= broad_phase.active_tree.leaf_count
			{
				return .Invalid_Argument;
			}
			leaf := broad_phase.active_tree.leaves.memory[leaf_index];
			child := tree_child(
				&broad_phase.active_tree.nodes.memory[tree_leaf_node_index(leaf)],
				tree_leaf_child_index(leaf),
			);
			collidable.speculative_margin = simd.extract(speculative_margin, lane);
			child.min = bounds.min;
			child.max = bounds.max;
		}
		return .Ok;
	}
	else
	{
		active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
		for lane in 0 ..< body_count
		{
			body_index := int(body_indices[lane]);
			if body_index < 0 || body_index >= active.count
			{
				return .Invalid_Argument;
			}
			collidable := &active.collidables.memory[body_index];
			if typed_index_state(collidable.shape) != .Present
			{
				continue;
			}
			collidable.speculative_margin = simd.extract(speculative_margin, lane);
			leaf_index := int(collidable.broad_phase_index);
			if leaf_index < 0 || leaf_index >= broad_phase.active_tree.leaf_count
			{
				return .Invalid_Argument;
			}
			leaf := broad_phase.active_tree.leaves.memory[leaf_index];
			child := tree_child(
				&broad_phase.active_tree.nodes.memory[tree_leaf_node_index(leaf)],
				tree_leaf_child_index(leaf),
			);
			child.min = wide.vector3_wide_read_slot(minimum, lane);
			child.max = wide.vector3_wide_read_slot(maximum, lane);
		}
		return .Ok;
	}
}
broad_phase_compute_type_bounds_wide :: #force_inline proc "contextless" (
	broad_phase: ^Broad_Phase, body_indices: ^[wide.PRODUCTION_LANE_COUNT]i32,
	body_count, type_id: int, orientation: wide.Quaternion_Wide,
) -> (
	minimum, maximum: wide.Vector3_Wide,
	maximum_radius, maximum_angular_expansion: wide.F32x8,
	status: Physics_Status,
)
{
	active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
	if type_id < 0 || type_id >= broad_phase.shapes.registered_type_count
	{
		return {}, {}, {}, {}, .Invalid_Description;
	}
	batch := &broad_phase.shapes.batches[type_id];
	switch type_id
	{
		case SPHERE_TYPE_ID:
			wide_value: Sphere_Wide;
			for lane in 0 ..< body_count
			{
				body_index := int(body_indices[lane]);
				shape_index := int(typed_index_index(active.collidables.memory[body_index].shape));
				shape := (^Sphere)(&batch.data.memory[shape_index * batch.stride])^;
				sphere_wide_write_slot_trusted(&wide_value, lane, shape);
			}
			minimum, maximum = sphere_wide_bounds(wide_value);
			maximum_radius = wide_value.radius;
			maximum_angular_expansion = wide.F32x8(0);
		case CAPSULE_TYPE_ID:
			wide_value: Capsule_Wide;
			for lane in 0 ..< body_count
			{
				body_index := int(body_indices[lane]);
				shape_index := int(typed_index_index(active.collidables.memory[body_index].shape));
				shape := (^Capsule)(&batch.data.memory[shape_index * batch.stride])^;
				capsule_wide_write_slot_trusted(&wide_value, lane, shape);
			}
			minimum, maximum = capsule_wide_bounds(wide_value, orientation);
			maximum_radius = simd.add(wide_value.half_length, wide_value.radius);
			maximum_angular_expansion = wide_value.half_length;
		case BOX_TYPE_ID:
			wide_value: Box_Wide;
			for lane in 0 ..< body_count
			{
				body_index := int(body_indices[lane]);
				shape_index := int(typed_index_index(active.collidables.memory[body_index].shape));
				shape := (^Box)(&batch.data.memory[shape_index * batch.stride])^;
				box_wide_write_slot_trusted(&wide_value, lane, shape);
			}
			minimum, maximum = box_wide_bounds(wide_value, orientation);
			maximum_radius = simd.sqrt(simd.add(
				simd.mul(wide_value.half_width, wide_value.half_width),
				simd.add(
				simd.mul(wide_value.half_height, wide_value.half_height),
				simd.mul(wide_value.half_length, wide_value.half_length),
			),
			));
			minimum_extent := simd.min(wide_value.half_width, simd.min(wide_value.half_height, wide_value.half_length));
			maximum_angular_expansion = simd.sub(maximum_radius, minimum_extent);
		case TRIANGLE_TYPE_ID:
			wide_value: Triangle_Wide;
			for lane in 0 ..< body_count
			{
				body_index := int(body_indices[lane]);
				shape_index := int(typed_index_index(active.collidables.memory[body_index].shape));
				shape := (^Triangle)(&batch.data.memory[shape_index * batch.stride])^;
				triangle_wide_write_slot_trusted(&wide_value, lane, shape);
			}
			minimum, maximum = triangle_wide_bounds(wide_value, orientation);
			maximum_radius = simd.sqrt(simd.max(
				wide.vector3_wide_length_squared(wide_value.a),
				simd.max(
				wide.vector3_wide_length_squared(wide_value.b),
				wide.vector3_wide_length_squared(wide_value.c),
			),
			));
			maximum_angular_expansion = simd.mul(maximum_radius, wide.F32x8(2));
		case CYLINDER_TYPE_ID:
			wide_value: Cylinder_Wide;
			for lane in 0 ..< body_count
			{
				body_index := int(body_indices[lane]);
				shape_index := int(typed_index_index(active.collidables.memory[body_index].shape));
				shape := (^Cylinder)(&batch.data.memory[shape_index * batch.stride])^;
				cylinder_wide_write_slot_trusted(&wide_value, lane, shape);
			}
			minimum, maximum = cylinder_wide_bounds(wide_value, orientation);
			maximum_radius = simd.sqrt(simd.add(
				simd.mul(wide_value.half_length, wide_value.half_length),
				simd.mul(wide_value.radius, wide_value.radius),
			));
			maximum_angular_expansion = simd.sub(
				maximum_radius, simd.min(wide_value.half_length, wide_value.radius),
			);
		case CONVEX_HULL_TYPE_ID:
			for lane in 0 ..< body_count
			{
				body_index := int(body_indices[lane]);
				shape_index := int(typed_index_index(active.collidables.memory[body_index].shape));
				hull := (^Convex_Hull)(&batch.data.memory[shape_index * batch.stride]);
				if convex_hull_validate(hull) != .Ok
				{
					return {}, {}, {}, {}, .Invalid_Description;
				}
				bounds := convex_hull_bounds(hull, wide.quaternion_wide_read_slot(orientation, lane));
				wide.vector3_wide_write_slot(&minimum, lane, bounds.min);
				wide.vector3_wide_write_slot(&maximum, lane, bounds.max);
				maximum_radius = simd.replace(maximum_radius, lane, bounds.maximum_radius);
				maximum_angular_expansion = simd.replace(
					maximum_angular_expansion, lane, bounds.maximum_angular_expansion,
				);
			}
		case COMPOUND_TYPE_ID:
			for lane in 0 ..< body_count
			{
				body_index := int(body_indices[lane]);
				shape_index := int(typed_index_index(active.collidables.memory[body_index].shape));
				compound := (^Compound)(&batch.data.memory[shape_index * batch.stride]);
				bounds, bounds_status := compound_bounds(
					compound, wide.quaternion_wide_read_slot(orientation, lane), broad_phase.shapes,
				);
				if bounds_status != .Ok
				{
					return {}, {}, {}, {}, bounds_status;
				}
				wide.vector3_wide_write_slot(&minimum, lane, bounds.min);
				wide.vector3_wide_write_slot(&maximum, lane, bounds.max);
				maximum_radius = simd.replace(maximum_radius, lane, bounds.maximum_radius);
				maximum_angular_expansion = simd.replace(
					maximum_angular_expansion, lane, bounds.maximum_angular_expansion,
				);
			}
		case BIG_COMPOUND_TYPE_ID:
			for lane in 0 ..< body_count
			{
				body_index := int(body_indices[lane]);
				shape_index := int(typed_index_index(active.collidables.memory[body_index].shape));
				compound := (^Big_Compound)(&batch.data.memory[shape_index * batch.stride]);
				bounds := big_compound_bounds(
					compound, wide.quaternion_wide_read_slot(orientation, lane),
				);
				wide.vector3_wide_write_slot(&minimum, lane, bounds.min);
				wide.vector3_wide_write_slot(&maximum, lane, bounds.max);
				maximum_radius = simd.replace(maximum_radius, lane, bounds.maximum_radius);
				maximum_angular_expansion = simd.replace(
					maximum_angular_expansion, lane, bounds.maximum_angular_expansion,
				);
			}
		case MESH_TYPE_ID:
			for lane in 0 ..< body_count
			{
				body_index := int(body_indices[lane]);
				shape_index := int(typed_index_index(active.collidables.memory[body_index].shape));
				mesh := (^Mesh)(&batch.data.memory[shape_index * batch.stride]);
				bounds := mesh_bounds(mesh, wide.quaternion_wide_read_slot(orientation, lane));
				wide.vector3_wide_write_slot(&minimum, lane, bounds.min);
				wide.vector3_wide_write_slot(&maximum, lane, bounds.max);
				maximum_radius = simd.replace(maximum_radius, lane, bounds.maximum_radius);
				maximum_angular_expansion = simd.replace(
					maximum_angular_expansion, lane, bounds.maximum_angular_expansion,
				);
			}
		case:
			return {}, {}, {}, {}, .Invalid_Description;
	}
	return minimum, maximum, maximum_radius, maximum_angular_expansion, .Ok;
}
broad_phase_predict_bounds_motion_batch :: #force_inline proc "contextless" (
	broad_phase: ^Broad_Phase, body_indices: ^[wide.PRODUCTION_LANE_COUNT]i32,
	body_count, type_id: int, dt: f32,
	position: wide.Vector3_Wide, orientation: wide.Quaternion_Wide,
	velocity: Body_Velocity_Wide,
) -> Physics_Status
{
	local_minimum, local_maximum, maximum_radius, maximum_angular_expansion, bounds_status :=
		broad_phase_compute_type_bounds_wide(
		broad_phase, body_indices, body_count, type_id, orientation,
	);
	if bounds_status != .Ok
	{
		return bounds_status;
	}

	active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
	minimum_margin_values: [wide.PRODUCTION_LANE_COUNT]f32;
	maximum_margin_values: [wide.PRODUCTION_LANE_COUNT]f32;
	allow_expansion_values: [wide.PRODUCTION_LANE_COUNT]i32;
	for lane in 0 ..< body_count
	{
		body_index := int(body_indices[lane]);
		collidable := &active.collidables.memory[body_index];
		minimum_margin_values[lane] = collidable.minimum_speculative_margin;
		maximum_margin_values[lane] = collidable.maximum_speculative_margin;
		if collidable.continuity.mode != .Discrete
		{
			allow_expansion_values[lane] = -1;
		}
	}
	linear_speed := wide.vector3_wide_length(velocity.linear);
	angular_expansion := broad_phase_angular_bounds_expansion_wide(
		wide.vector3_wide_length(velocity.angular), dt,
		maximum_radius, maximum_angular_expansion,
	);
	margin := simd.max(
		transmute(wide.F32x8)minimum_margin_values,
		simd.min(
		transmute(wide.F32x8)maximum_margin_values,
		simd.add(simd.mul(linear_speed, wide.F32x8(dt)), angular_expansion),
	),
	);
	maximum_allowed_expansion := wide.wide_select_f32(
		transmute(wide.I32x8)allow_expansion_values,
		wide.F32x8(f32(core_math.F32_MAX)), margin,
	);
	min_expansion, max_expansion := broad_phase_motion_bounds_expansion_wide(
		velocity.linear, dt, angular_expansion, maximum_allowed_expansion,
	);
	minimum := wide.vector3_wide_add(local_minimum, min_expansion);
	maximum := wide.vector3_wide_add(local_maximum, max_expansion);
	when PRECISION_MODE == .Float_Coordinates
	{
		minimum = wide.vector3_wide_add(position, minimum);
		maximum = wide.vector3_wide_add(position, maximum);
	}
	return broad_phase_scatter_bounds_indices_wide(
		broad_phase, body_indices, body_count, minimum, maximum, margin,
	);
}
broad_phase_predict_type_batch_flush :: #force_inline proc "contextless" (
	broad_phase: ^Broad_Phase, type_batch: ^Broad_Phase_Predict_Type_Batch,
	type_id: int, dt: f32,
) -> Physics_Status
{
	if type_batch.count <= 0
	{
		return .Ok;
	}
	count := type_batch.count;
	type_batch.count = 0;
	return broad_phase_predict_bounds_motion_batch(
		broad_phase, &type_batch.body_indices, count, type_id, dt,
		type_batch.position, type_batch.orientation, type_batch.velocity,
	);
}
broad_phase_predict_type_batch_append :: #force_inline proc "contextless" (
	broad_phase: ^Broad_Phase, type_batch: ^Broad_Phase_Predict_Type_Batch,
	type_id, body_index: int, dt: f32,
	position: math.Vector3, orientation: math.Quaternion, velocity: Body_Velocity,
) -> Physics_Status
{
	lane := type_batch.count;
	type_batch.body_indices[lane] = i32(body_index);
	wide.vector3_wide_write_slot(&type_batch.position, lane, position);
	wide.quaternion_wide_write_slot(&type_batch.orientation, lane, orientation);
	wide.vector3_wide_write_slot(&type_batch.velocity.linear, lane, velocity.linear);
	wide.vector3_wide_write_slot(&type_batch.velocity.angular, lane, velocity.angular);
	type_batch.count += 1;
	if type_batch.count == wide.PRODUCTION_LANE_COUNT
	{
		return broad_phase_predict_type_batch_flush(broad_phase, type_batch, type_id, dt);
	}
	return .Ok;
}
broad_phase_predict_type_batches_flush :: #force_inline proc "contextless" (
	broad_phase: ^Broad_Phase,
	type_batches: ^[BUILT_IN_SHAPE_TYPE_COUNT]Broad_Phase_Predict_Type_Batch,
	dt: f32,
) -> Physics_Status
{
	for type_id in 0 ..< BUILT_IN_SHAPE_TYPE_COUNT
	{
		status := broad_phase_predict_type_batch_flush(
			broad_phase, &type_batches[type_id], type_id, dt,
		);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}
broad_phase_predict_bounds_bundle_grouped :: proc "contextless" (
	broad_phase: ^Broad_Phase, first_body_index, body_count: int, dt: f32,
	integrator: ^Pose_Integrator, worker_index: int,
	type_batches: ^[BUILT_IN_SHAPE_TYPE_COUNT]Broad_Phase_Predict_Type_Batch,
) -> Physics_Status
{
	active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
	index_values := [wide.PRODUCTION_LANE_COUNT]i32{-1, -1, -1, -1, -1, -1, -1, -1};
	callback_index_values := index_values;
	type_values := index_values;
	mask_values: [wide.PRODUCTION_LANE_COUNT]i32;
	first_type_id := -1;
	homogeneous := Reference_State.Present;
	for lane in 0 ..< body_count
	{
		body_index := first_body_index + lane;
		index_values[lane] = i32(body_index);
		dynamics := &active.dynamics_state.memory[body_index];
		if integrator != nil && (
			integrator.callbacks.integrate_kinematic_velocity == .Enabled ||
			body_inertia_mobility(dynamics.inertia.local) == .Dynamic
		)
		{
			callback_index_values[lane] = i32(body_index);
			mask_values[lane] = -1;
		}
		shape := active.collidables.memory[body_index].shape;
		if typed_index_state(shape) != .Present
		{
			homogeneous = .Missing;
			continue;
		}
		type_id := int(typed_index_type(shape));
		type_values[lane] = i32(type_id);
		if first_type_id < 0
		{
			first_type_id = type_id;
		}
		else if first_type_id != type_id
		{
			homogeneous = .Missing;
		}
	}
	body_indices := transmute(wide.I32x8)index_values;
	position, orientation, velocity, inertia := bodies_gather_active_trusted(
		broad_phase.bodies, body_indices, .Local, BODY_ACCESS_ALL,
	);
	if integrator != nil
	{
		original_velocity := velocity;
		for lane in 0 ..< body_count
		{
			body_index := first_body_index + lane;
			lane_velocity := Body_Velocity{
				linear=wide.vector3_wide_read_slot(original_velocity.linear, lane),
				angular=wide.vector3_wide_read_slot(original_velocity.angular, lane),
			};
			island_sleeper_update_candidacy(
				&active.activity.memory[body_index], lane_velocity,
			);
		}
		integration_mask := transmute(wide.I32x8)mask_values;
		pose_integrator_invoke_velocity(
			integrator,
			transmute(wide.I32x8)callback_index_values,
			position, orientation, inertia, integration_mask,
			worker_index, wide.F32x8(dt), &velocity,
		);
		velocity.linear = wide.vector3_wide_select(
			integration_mask, velocity.linear, original_velocity.linear,
		);
		velocity.angular = wide.vector3_wide_select(
			integration_mask, velocity.angular, original_velocity.angular,
		);
	}

	if homogeneous == .Present && first_type_id >= 0 && first_type_id < BUILT_IN_SHAPE_TYPE_COUNT
	{
		if first_type_id <= CYLINDER_TYPE_ID
		{
			return broad_phase_predict_contiguous_primitive_bundle(
				broad_phase, first_body_index, body_count, first_type_id, dt,
				position, orientation, velocity,
			);
		}
		return broad_phase_predict_bounds_motion_batch(
			broad_phase, &index_values, body_count, first_type_id, dt,
			position, orientation, velocity,
		);
	}

	for lane in 0 ..< body_count
	{
		type_id := int(type_values[lane]);
		if type_id < 0
		{
			continue;
		}
		body_index := first_body_index + lane;
		lane_position := wide.vector3_wide_read_slot(position, lane);
		lane_orientation := wide.quaternion_wide_read_slot(orientation, lane);
		lane_velocity := Body_Velocity{
			linear=wide.vector3_wide_read_slot(velocity.linear, lane),
			angular=wide.vector3_wide_read_slot(velocity.angular, lane),
		};
		if type_id < BUILT_IN_SHAPE_TYPE_COUNT
		{
			status := broad_phase_predict_type_batch_append(
				broad_phase, &type_batches[type_id], type_id, body_index, dt,
				lane_position, lane_orientation, lane_velocity,
			);
			if status != .Ok
			{
				return status;
			}
		}
		else
		{
			status := broad_phase_predict_bounds_body_state(
				broad_phase, body_index, dt,
				lane_position, lane_orientation, lane_velocity,
			);
			if status != .Ok
			{
				return status;
			}
		}
	}
	return .Ok;
}
Broad_Phase_Predict_Job :: struct
{
	broad_phase: ^Broad_Phase,
	integrator:  ^Pose_Integrator,
	dt:          f32,
	body_count:  int,
	bundle_count: int,
	job_size:     int,
	job_count:    int,
	next_job:     i32,
	statuses:     ^[MAXIMUM_SOLVER_WORKER_COUNT]Physics_Status,
}
broad_phase_predict_worker :: proc "contextless" (
	worker_index: int, dispatcher: ^threading.Thread_Dispatcher_Boundary,
)
{
	context = runtime.default_context();
	job := (^Broad_Phase_Predict_Job)(dispatcher.unmanaged_context);
	status := Physics_Status.Ok;
	type_batches: [BUILT_IN_SHAPE_TYPE_COUNT]Broad_Phase_Predict_Type_Batch;
	for
	{
		job_index := int(sync.atomic_add_explicit(&job.next_job, i32(1), .Relaxed));
		if job_index >= job.job_count
		{
			break;
		}
		start_bundle := job_index * job.job_size;
		end_bundle := min(job.bundle_count, start_bundle + job.job_size);
		for bundle_index in start_bundle ..< end_bundle
		{
			first_body_index := bundle_index * wide.PRODUCTION_LANE_COUNT;
			count := min(wide.PRODUCTION_LANE_COUNT, job.body_count - first_body_index);
			status = broad_phase_predict_bounds_bundle_grouped(
				job.broad_phase, first_body_index, count, job.dt,
				job.integrator, worker_index, &type_batches,
			);
			if status != .Ok
			{
				break;
			}
		}
		if status != .Ok
		{
			break;
		}
	}
	if status == .Ok
	{
		status = broad_phase_predict_type_batches_flush(job.broad_phase, &type_batches, job.dt);
	}
	job.statuses[worker_index] = status;
}
broad_phase_predict_bounds :: proc (
	broad_phase: ^Broad_Phase, dt: f32, integrator: ^Pose_Integrator = nil,
	dispatcher: ^threading.Thread_Dispatcher_Boundary = nil,
) -> Physics_Status
{
	if broad_phase == nil || broad_phase.state != .Ready || broad_phase.bodies == nil || dt <= 0
	{
		return .Invalid_Argument;
	}
	active := &broad_phase.bodies.sets.memory[BODIES_ACTIVE_SET_INDEX];
	body_count := active.count;
	bundle_count := (body_count + wide.PRODUCTION_LANE_COUNT - 1) / wide.PRODUCTION_LANE_COUNT;
	worker_count := 1;
	if dispatcher != nil && bundle_count > 0
	{
		worker_count = min(dispatcher.worker_count, bundle_count);
	}
	if worker_count > MAXIMUM_SOLVER_WORKER_COUNT
	{
		return .Capacity_Missing;
	}
	if dispatcher != nil && worker_count > 1
	{
		statuses: [MAXIMUM_SOLVER_WORKER_COUNT]Physics_Status;
		target_job_count := worker_count * 2;
		job_size := max(1, bundle_count / target_job_count);
		job_count := (bundle_count + job_size - 1) / job_size;
		worker_count = min(worker_count, job_count);
		job := Broad_Phase_Predict_Job{
			broad_phase=broad_phase,
			integrator=integrator,
			dt=dt,
			body_count=body_count,
			bundle_count=bundle_count,
			job_size=job_size,
			job_count=job_count,
			next_job=0,
			statuses=&statuses,
		};
		dispatch_status := dispatcher.dispatch(
			dispatcher, broad_phase_predict_worker, worker_count, &job,
		);
		if dispatch_status != .Ok
		{
			return .Invalid_Argument;
		}
		for worker_index in 0 ..< worker_count
		{
			if statuses[worker_index] != .Ok
			{
				return statuses[worker_index];
			}
		}
	}
	else
	{
		type_batches: [BUILT_IN_SHAPE_TYPE_COUNT]Broad_Phase_Predict_Type_Batch;
		for bundle_index in 0 ..< bundle_count
		{
			first_body_index := bundle_index * wide.PRODUCTION_LANE_COUNT;
			count := min(wide.PRODUCTION_LANE_COUNT, body_count - first_body_index);
			status := broad_phase_predict_bounds_bundle_grouped(
				broad_phase, first_body_index, count, dt, integrator, 0, &type_batches,
			);
			if status != .Ok
			{
				return status;
			}
		}
		status := broad_phase_predict_type_batches_flush(broad_phase, &type_batches, dt);
		if status != .Ok
		{
			return status;
		}
	}
	broad_phase.bounds_state = .Predicted;
	return .Ok;
}
