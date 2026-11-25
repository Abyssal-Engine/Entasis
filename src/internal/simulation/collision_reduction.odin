// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"

import core_math "core:math"

Collision_Child :: struct
{
	shape:       rawptr,
	type_id:     int,
	pose:        Rigid_Pose,
	child_index: int,
	mesh_owner:  ^Mesh,
	mesh_pose:   Rigid_Pose,
}

Collision_Child_Contact_Payload :: struct
{
	offset:     math.Vector3,
	depth:      f32,
	feature_id: i32,
}

Collision_Child_Contact_Data :: struct
{
	offset:     math.Vector3,
	feature_id: i32,
}

Collision_Child_Producer :: enum u8
{
	Convex,
	Projected,
	Child_Region,
}

Collision_Child_Manifold_Header :: struct
{
	normal:       math.Vector3,
	child_a:      i32,
	child_b:      i32,
	using source: struct #raw_union
	{
		mesh_child_b: i32,
		region_index: i32,
	},
	contact_start: i32,
	contact_count: i8,
	completed:    Reference_State,
	producer:     Collision_Child_Producer,
}

Collision_Child_Manifold_Record :: struct
{
	offset_a: math.Vector3,
	header:   Collision_Child_Manifold_Header,
	contacts: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Collision_Child_Contact_Payload,
}
#assert(size_of(Collision_Child_Contact_Payload) == 20);
#assert(size_of(Collision_Child_Contact_Data) == 16);
#assert(size_of(Collision_Child_Manifold_Header) == 32);
#assert(size_of(Collision_Child_Manifold_Record) == 124);
collision_reduction_candidate_reference :: proc "contextless" (
	child_index, contact_index: int,
) -> Collision_Reduction_Candidate_Reference
{
	return {packed=(u32(child_index) << 2) | u32(contact_index)};
}

collision_reduction_candidate_child :: proc "contextless" (
	reference: Collision_Reduction_Candidate_Reference,
) -> int
{
	return int(reference.packed >> 2);
}

collision_reduction_candidate_contact :: proc "contextless" (
	reference: Collision_Reduction_Candidate_Reference,
) -> int
{
	return int(reference.packed & 3);
}

collision_child_feature_id :: proc "contextless" (child_a, child_b: int, feature_id: i32) -> i32
{
	return feature_id ~ (i32(child_a) << 8) ~ (i32(child_b) << 16);
}

collision_contact_distinctiveness :: proc "contextless" (
	candidate, reduced: Contact,
	distance_squared_interpolation_min, inverse_distance_squared_interpolation_span, depth_scale: f32,
) -> f32
{
	normal_dot := math.vector3_dot(candidate.normal, reduced.normal);
	normal_distinctiveness := (normal_dot - 0.99999) * (1 / -0.99999);
	offset_distinctiveness := (
		math.vector3_length_squared(math.vector3_subtract(reduced.offset, candidate.offset)) -
		distance_squared_interpolation_min
	) * inverse_distance_squared_interpolation_span;
	combined_distinctiveness := normal_distinctiveness * offset_distinctiveness;
	distinctiveness := max(offset_distinctiveness, max(normal_distinctiveness, combined_distinctiveness));
	if distinctiveness <= 0
	{
		return 0;
	}
	depth_multiplier := max(f32(0.01), 1 + candidate.depth * depth_scale);
	return distinctiveness * depth_multiplier;
}

collision_reduction_record_contact :: proc "contextless" (
	records: Collision_Batcher_Child_Storage,
	reference: Collision_Reduction_Candidate_Reference,
) -> Contact
{
	child_index := collision_reduction_candidate_child(reference);
	contact_index := collision_reduction_candidate_contact(reference);
	record := collision_child_storage_header(records, child_index);
	payload := collision_child_storage_read_contact(records, child_index, contact_index);
	return {
		offset=math.vector3_add(collision_child_storage_offset_a(records, child_index)^, payload.offset),
		depth=payload.depth,
		normal=record.normal,
		feature_id=collision_child_feature_id(
			int(record.child_a), int(record.child_b), payload.feature_id,
		),
	};
}

collision_reduction_fast_remove_dynamic :: proc "contextless" (
	references: Collision_Reduction_Candidate_Storage, count: ^int, index: int,
)
{
	count^ -= 1;
	if index < count^
	{
		collision_candidate_storage_write(
			references, index, collision_candidate_storage_read(references, count^),
		);
	}
}

collision_reduction_contact :: #force_inline proc "contextless" (
	source: $T, reference: Collision_Reduction_Candidate_Reference,
) -> Contact
{
	when T == []Contact
	{
		return source[int(reference.packed)];
	}
	else when T == []Contact_Region_Row
	{
		return source[int(reference.packed)].contact;
	}
	else
	{
		return collision_reduction_record_contact(source, reference);
	}
}

collision_reduction_use_record_contact :: proc "contextless" (
	records: $T,
	references: Collision_Reduction_Candidate_Storage,
	remaining_count: ^int, remaining_index: int,
	result: ^Nonconvex_Contact_Manifold,
) -> Physics_Status
{
	contact := collision_reduction_contact(
		records, collision_candidate_storage_read(references, remaining_index),
	);
	status := nonconvex_manifold_append(result, contact);
	if status != .Ok
	{
		return status;
	}
	collision_reduction_fast_remove_dynamic(references, remaining_count, remaining_index);
	return .Ok;
}

collision_reduction_finish_records :: proc "contextless" (
	records: Collision_Batcher_Child_Storage,
	references: Collision_Reduction_Candidate_Storage,
	parent_position_a: math.Vector3,
	mesh_b: ^Mesh,
	mesh_pose_b: Rigid_Pose,
	workspace: ^Collision_Mesh_Reduction_Workspace,
	result: ^Nonconvex_Contact_Manifold,
) -> Physics_Status
{
	if collision_child_storage_validate(records, int(records.length)) != .Ok ||
	references.memory == nil || result == nil || records.length < 0
	{
		return .Invalid_Argument;
	}
	prepare_status := collision_reduction_prepare_records(
		records, references, parent_position_a, mesh_b, mesh_pose_b, workspace,
	);
	if prepare_status != .Ok
	{
		return prepare_status;
	}
	contact_count := 0;
	for child_index in 0 ..< int(records.length)
	{
		record := collision_child_storage_header(records, child_index);
		child_contact_count := int(record.contact_count);
		if child_contact_count < 0 || child_contact_count > MAXIMUM_MANIFOLD_CONTACT_COUNT
		{
			return .Invalid_Description;
		}
		for contact_index in 0 ..< child_contact_count
		{
			if contact_count >= int(references.length)
			{
				return .Capacity_Missing;
			}
			collision_candidate_storage_write(
				references, contact_count,
				collision_reduction_candidate_reference(child_index, contact_index),
			);
			contact_count += 1;
		}
	}
	return collision_reduction_rank_contacts(records, references, contact_count, result);
}

Collision_Reduction_Motion :: struct
{
	a, b: Body_Velocity,
	dt: f32,
}

collision_reduction_contact_depth :: proc "contextless" (
	row: Contact, offset_b: math.Vector3, motion: ^Collision_Reduction_Motion,
) -> f32
{
	if motion == nil || motion.dt <= 0
	{
		return row.depth;
	}
	// these closure rows carry the actual B anchor and directed separation
	a_offset := math.vector3_subtract(row.offset, math.vector3_scale(row.normal, row.depth));
	b_offset := math.vector3_subtract(row.offset, offset_b);
	a := math.vector3_add(motion.a.linear, math.vector3_cross(motion.a.angular, a_offset));
	b := math.vector3_add(motion.b.linear, math.vector3_cross(motion.b.angular, b_offset));
	depth := row.depth + motion.dt*math.vector3_dot(row.normal, math.vector3_subtract(b, a));
	return depth if abs(depth) <= core_math.F32_MAX else row.depth;
}

collision_reduction_rank_contacts :: proc "contextless" (
	records: $T, references: Collision_Reduction_Candidate_Storage,
	contact_count: int, result: ^Nonconvex_Contact_Manifold,
	motion: ^Collision_Reduction_Motion = nil, limit: int = MAXIMUM_MANIFOLD_CONTACT_COUNT,
	selected: ^[MAXIMUM_MANIFOLD_CONTACT_COUNT]Collision_Reduction_Candidate_Reference = nil,
) -> Physics_Status
{
	result.count = 0;
	if contact_count == 0
	{
		return .Ok;
	}
	if contact_count <= limit
	{
		for index in 0 ..< contact_count
		{
			reference := collision_candidate_storage_read(references, index);
			when T == []Contact_Region_Row
			{
				selected[index] = reference;
			}
			status := nonconvex_manifold_append(
				result, collision_reduction_contact(records, reference),
			);
			if status != .Ok
			{
				return status;
			}
		}
		return .Ok;
	}
	extent_axis := math.Vector3{0.280454652, 0.558735445, 0.7804869574};
	minimum_extent := f32(core_math.F32_MAX);
	minimum_extent_position: math.Vector3;
	for index in 0 ..< contact_count
	{
		contact := collision_reduction_contact(
			records, collision_candidate_storage_read(references, index),
		);
		extent := math.vector3_dot(contact.offset, extent_axis);
		if extent < minimum_extent
		{
			minimum_extent = extent;
			minimum_extent_position = contact.offset;
		}
	}
	maximum_distance_squared: f32;
	for index in 0 ..< contact_count
	{
		contact := collision_reduction_contact(
			records, collision_candidate_storage_read(references, index),
		);
		distance_squared := math.vector3_length_squared(
			math.vector3_subtract(contact.offset, minimum_extent_position),
		);
		maximum_distance_squared = max(maximum_distance_squared, distance_squared);
	}
	maximum_distance := core_math.sqrt(maximum_distance_squared);
	extremity_scale := maximum_distance * 5e-3;
	initial_best_score := -f32(core_math.F32_MAX);
	initial_best_index := 0;
	for index in 0 ..< contact_count
	{
		contact := collision_reduction_contact(
			records, collision_candidate_storage_read(references, index),
		);
		when T == []Contact
		{
			contact.depth = collision_reduction_contact_depth(contact, result.offset_b, motion);
		}
		candidate_score := contact.depth;
		if contact.depth >= 0
		{
			extent := math.vector3_dot(contact.offset, extent_axis) - minimum_extent;
			candidate_score += extent * extremity_scale;
		}
		if candidate_score > initial_best_score
		{
			initial_best_score = candidate_score;
			initial_best_index = index;
		}
	}
	remaining_count := contact_count;
	when T == []Contact_Region_Row
	{
		selected[0] = collision_candidate_storage_read(references, initial_best_index);
	}
	status := collision_reduction_use_record_contact(
		records, references, &remaining_count, initial_best_index, result,
	);
	if status != .Ok
	{
		return status;
	}
	distance_squared_interpolation_min := maximum_distance_squared * 1e-6;
	inverse_distance_squared_interpolation_span := f32(0);
	depth_scale := f32(0);
	if maximum_distance_squared > 0
	{
		inverse_distance_squared_interpolation_span = 1 / maximum_distance_squared;
	}
	if maximum_distance > 0
	{
		depth_scale = 400 / maximum_distance;
	}
	for remaining_count > 0 && int(result.count) < limit
	{
		best_score := f32(-1);
		best_score_index := -1;
		index := 0;
		for index < remaining_count
		{
			candidate := collision_reduction_contact(
				records, collision_candidate_storage_read(references, index),
			);
			when T == []Contact
			{
				candidate.depth = collision_reduction_contact_depth(candidate, result.offset_b, motion);
			}
			candidate_score := f32(core_math.F32_MAX);
			redundant := Reference_State.Missing;
			for reduced_index in 0 ..< int(result.count)
			{
				distinctiveness := collision_contact_distinctiveness(
					candidate, result.contacts[reduced_index],
					distance_squared_interpolation_min, inverse_distance_squared_interpolation_span, depth_scale,
				);
				if distinctiveness <= 0
				{
					redundant = .Present;
					break;
				}
				candidate_score = min(candidate_score, distinctiveness);
			}
			if redundant == .Present
			{
				collision_reduction_fast_remove_dynamic(references, &remaining_count, index);
				continue;
			}
			if candidate_score > best_score
			{
				best_score = candidate_score;
				best_score_index = index;
			}
			index += 1;
		}
		if best_score_index < 0
		{
			break;
		}
		when T == []Contact_Region_Row
		{
			selected[result.count] = collision_candidate_storage_read(references, best_score_index);
		}
		status = collision_reduction_use_record_contact(
			records, references, &remaining_count, best_score_index, result,
		);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

collision_reduction_rank_hull_closure :: proc "contextless" (
	contacts: []Contact, refs: Collision_Reduction_Candidate_Storage, result: ^Nonconvex_Contact_Manifold,
	closure: ^Boundary_Hull_Closure, motion: ^Collision_Reduction_Motion,
) -> Physics_Status
{
	status := collision_reduction_rank_contacts(contacts, refs, len(contacts), result);
	if status != .Ok || closure == nil || len(contacts) <= MAXIMUM_MANIFOLD_CONTACT_COUNT
	{
		return status;
	}
	independent: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact;
	first: Contact;
	keep: Reference_State;
	retained: int;
	for row in result.contacts[:result.count]
	{
		if boundary_hull_closure_member(closure, row) == .Present
		{
			continue;
		}
		if keep == .Missing
		{
			first, keep = row, .Present;
		}
		if motion != nil && motion.dt > 0
		{
			predicted := collision_reduction_contact_depth(row, result.offset_b, motion);
			reach := math.vector3_length(row.offset)+math.vector3_length(result.offset_b)+abs(row.depth);
			uncertainty := 16*core_math.F32_EPSILON*reach;
			alignment := closure.n.x*f64(row.normal.x)+closure.n.y*f64(row.normal.y)+closure.n.z*f64(row.normal.z);
			touching_opposed := row.depth >= -uncertainty && alignment < -32*f64(core_math.F32_EPSILON);
			if row.depth > uncertainty || predicted > max(row.depth, 0) || touching_opposed
			{
				independent[retained] = row;
				retained += 1;
			}
		}
	}
	if keep == .Missing
	{
		return .Ok;
	}
	if retained == 0
	{
		independent[0], retained = first, 1;
	}
	patch_limit := MAXIMUM_MANIFOLD_CONTACT_COUNT-retained;
	if patch_limit < 2
	{
		return .Ok;
	}
	// keep independent incoming, substantive and opposed touching rows. another
	// constraint can reverse a touching row's motion during the solve
	count: int;
	closing: f32 = -core_math.F32_MAX;
	for row, index in contacts
	{
		if boundary_hull_closure_member(closure, row) == .Present
		{
			collision_candidate_storage_write(refs, count, {packed=u32(index)});
			count += 1;
			closing = max(closing, collision_reduction_contact_depth(row, result.offset_b, motion)-row.depth);
		}
	}
	if count < patch_limit || closing < 0
	{
		return .Ok;
	}
	patch := Nonconvex_Contact_Manifold{offset_b=result.offset_b};
	status = collision_reduction_rank_contacts(contacts, refs, count, &patch, motion, patch_limit);
	if status != .Ok || int(patch.count) != patch_limit
	{
		return status;
	}
	a, b := patch.contacts[0].offset, patch.contacts[1].offset;
	u := math.vector3_subtract(b, a);
	span := math.vector3_length(u);
	roundoff := 16*core_math.F32_EPSILON*max(math.vector3_length(a), math.vector3_length(b));
	if !(span > roundoff)
	{
		return .Ok;
	}
	if patch_limit == 3
	{
		c := patch.contacts[2].offset;
		v := math.vector3_subtract(c, a);
		area := math.vector3_length(math.vector3_cross(u, v));
		roundoff = max(roundoff, 16*core_math.F32_EPSILON*math.vector3_length(c));
		if !(area > roundoff*max(span, math.vector3_length(v)))
		{
			return .Ok;
		}
	}
	result.count = MAXIMUM_MANIFOLD_CONTACT_COUNT;
	for row, i in independent[:retained]
	{
		result.contacts[i] = row;
	}
	for row, i in patch.contacts[:patch_limit]
	{
		result.contacts[retained+i] = row;
	}
	return .Ok;
}

collision_compound_child_count :: proc "contextless" (shape: rawptr, type_id: int) -> (int, Physics_Status)
{
	if shape == nil
	{
		return 0, .Invalid_Argument;
	}
	switch type_id
	{
		case COMPOUND_TYPE_ID:
		compound := (^Compound)(shape);
		if compound.children.memory == nil
		{
			return 0, .Invalid_Description;
		}
		return int(compound.children.length), .Ok;
		case BIG_COMPOUND_TYPE_ID:
		compound := (^Big_Compound)(shape);
		if compound.children.memory == nil
		{
			return 0, .Invalid_Description;
		}
		return int(compound.children.length), .Ok;
		case MESH_TYPE_ID:
		mesh := (^Mesh)(shape);
		if mesh.triangles.memory == nil
		{
			return 0, .Invalid_Description;
		}
		return int(mesh.triangles.length), .Ok;
	}
	return 0, .Invalid_Argument;
}

collision_compound_child :: proc "contextless" (
	shape: rawptr, type_id, child_index: int, parent_pose: Rigid_Pose, shapes: ^Shape_Registry,
) -> (Collision_Child, Physics_Status)
{
	if shape == nil || shapes == nil || child_index < 0 || type_id == MESH_TYPE_ID
	{
		return {}, .Invalid_Argument;
	}
	child: Compound_Child;
	switch type_id
	{
		case COMPOUND_TYPE_ID:
		compound := (^Compound)(shape);
		if child_index >= int(compound.children.length)
		{
			return {}, .Invalid_Argument;
		}
		child = compound.children.memory[child_index];
		case BIG_COMPOUND_TYPE_ID:
		compound := (^Big_Compound)(shape);
		if child_index >= int(compound.children.length)
		{
			return {}, .Invalid_Argument;
		}
		child = compound.children.memory[child_index];
		case:
		return {}, .Invalid_Argument;
	}
	child_shape, child_batch, status := shape_registry_resolve(shapes, child.shape_index);
	if status != .Ok
	{
		return {}, status;
	}
	child_type := int(typed_index_type(child.shape_index));
	if child_batch == nil || child_batch.state != .Registered ||
	child_batch.metadata.batch_type != .Convex || shape_batch_bounds_state(child_batch) == .Missing
	{
		return {}, .Invalid_Description;
	}
	local_pose := Rigid_Pose{orientation=child.local_orientation, position=child.local_position};
	return {
		shape=child_shape, type_id=child_type,
		pose=rigid_pose_concatenate(local_pose, parent_pose), child_index=child_index,
	}, .Ok;
}

collision_mesh_child :: proc "contextless" (
	mesh: ^Mesh, child_index: int, parent_pose: Rigid_Pose,
) -> (Triangle, Rigid_Pose, Physics_Status)
{
	if mesh == nil || mesh.triangles.memory == nil || child_index < 0 || child_index >= int(mesh.triangles.length)
	{
		return {}, {}, .Invalid_Argument;
	}
	source := mesh.triangles.memory[child_index];
	triangle := Triangle{
		a=math.vector3_multiply(source.a, mesh.scale),
		b=math.vector3_multiply(source.b, mesh.scale),
		c=math.vector3_multiply(source.c, mesh.scale),
	};
	center := math.vector3_scale(math.vector3_add(triangle.a, math.vector3_add(triangle.b, triangle.c)), 1.0 / 3.0);
	triangle.a = math.vector3_subtract(triangle.a, center);
	triangle.b = math.vector3_subtract(triangle.b, center);
	triangle.c = math.vector3_subtract(triangle.c, center);
	local_pose := Rigid_Pose{orientation=math.quaternion_identity(), position=center};
	return triangle, rigid_pose_concatenate(local_pose, parent_pose), .Ok;
}

collision_tree_for_shape :: proc "contextless" (shape: rawptr, type_id: int) -> (^Tree, Physics_Status)
{ // borrowed shape tree, valid until shape storage changes or is disposed
	if shape == nil
	{
		return nil, .Invalid_Argument;
	}
	switch type_id
	{
		case BIG_COMPOUND_TYPE_ID:
		return &(^Big_Compound)(shape).tree, .Ok;
		case MESH_TYPE_ID:
		return &(^Mesh)(shape).tree, .Ok;
	}
	return nil, .Not_Found;
}

collision_child_bounds_in_parent_space :: proc "contextless" (
	child: Collision_Child, parent_pose_a, parent_pose_b: Rigid_Pose,
	velocity_a, velocity_b: Body_Velocity, dt, maximum_expansion: f32,
	shapes: ^Shape_Registry,
) -> (math.Bounding_Box, Physics_Status)
{
	if child.shape == nil || shapes == nil || child.type_id < 0 ||
	child.type_id >= shapes.registered_type_count || dt < 0 || maximum_expansion < 0
	{
		return {}, .Invalid_Argument;
	}
	child_batch := &shapes.batches[child.type_id];
	if child_batch.state != .Registered || child_batch.metadata.batch_type != .Convex ||
	shape_batch_bounds_state(child_batch) == .Missing
	{
		return {}, .Invalid_Description;
	}
	relative_pose := rigid_pose_concatenate(child.pose, rigid_pose_invert(parent_pose_b));
	bounds: Shape_Bounds;
	status: Physics_Status;
	bounds, status = shape_batch_compute_bounds(child_batch, child.shape, relative_pose.orientation, shapes);
	if status != .Ok
	{
		return {}, status;
	}
	child_pose_in_a := rigid_pose_concatenate(child.pose, rigid_pose_invert(parent_pose_a));
	radius_a := math.vector3_length(child_pose_in_a.position);
	local_relative_linear := math.quaternion_transform(
		math.vector3_subtract(velocity_a.linear, velocity_b.linear),
		math.quaternion_conjugate(parent_pose_b.orientation),
	);
	// rotation of the child offset contributes a full diameter, not one radius
	min_expansion, max_expansion := broad_phase_motion_bounds_expansion(
		local_relative_linear, velocity_a.angular, dt,
		bounds.maximum_radius + radius_a, bounds.maximum_angular_expansion + 2 * radius_a, maximum_expansion,
	);
	// bound B rotating the initial child plus translation. A's rotation is already
	// covered above. applying B preserves that isotropic displacement bound
	worst_case_radius := math.vector3_length(relative_pose.position) + math.vector3_length(local_relative_linear) * dt;
	angular_expansion_b := broad_phase_angular_bounds_expansion(
		math.vector3_length(velocity_b.angular), dt,
		bounds.maximum_radius + worst_case_radius, bounds.maximum_angular_expansion + 2 * worst_case_radius,
	);
	angular_b := math.Vector3{angular_expansion_b, angular_expansion_b, angular_expansion_b};
	min_expansion = math.vector3_max(
		math.Vector3{-maximum_expansion, -maximum_expansion, -maximum_expansion},
		math.vector3_subtract(min_expansion, angular_b),
	);
	max_expansion = math.vector3_min(
		math.Vector3{maximum_expansion, maximum_expansion, maximum_expansion},
		math.vector3_add(max_expansion, angular_b),
	);
	return {
		min=math.vector3_add(relative_pose.position, math.vector3_add(bounds.min, min_expansion)),
		max=math.vector3_add(relative_pose.position, math.vector3_add(bounds.max, max_expansion)),
	}, .Ok;
}

Ordinary_Compound_Child_Bounds :: struct
{
	bounds: Shape_Bounds,
	angular_expansion: f32,
	present: Reference_State,
}

Ordinary_Compound_Row_Bounds :: struct
{
	parent_a, parent_b: math.Vector3,
	relative_linear: math.Vector3,
	angular_a, angular_b, dt, maximum_expansion, margin: f32,
	child_a: Ordinary_Compound_Child_Bounds,
	children_b: []Ordinary_Compound_Child_Bounds,
}

collision_ordinary_bounds_scratch :: proc "contextless" (
	batcher: ^Collision_Batcher, count: int,
) -> []Ordinary_Compound_Child_Bounds
{
	// bounds live only during expansion. reduction borrows the same memory
	// later, once the detailed child tasks have completed
	#assert(size_of(Collision_Mesh_Reduction_Node) >= size_of(Ordinary_Compound_Child_Bounds));
	#assert(align_of(Collision_Mesh_Reduction_Node) >= align_of(Ordinary_Compound_Child_Bounds));
	if count > int(batcher.mesh_reduction_nodes.length)
	{
		return nil;
	}
	children := ([^]Ordinary_Compound_Child_Bounds)(batcher.mesh_reduction_nodes.memory)[:count];
	for &child in children
	{
		child.present = .Missing;
	}
	return children;
}

collision_ordinary_row_bounds :: proc "contextless" (
	batcher: ^Collision_Batcher, continuation_index: int, type_a, type_b: int,
	pose_a, pose_b: Rigid_Pose, velocity_a, velocity_b: Body_Velocity, dt, maximum_expansion: f32,
) -> (Ordinary_Compound_Row_Bounds, Reference_State)
{
	if (type_a != COMPOUND_TYPE_ID && type_b != COMPOUND_TYPE_ID) ||
	type_a > COMPOUND_TYPE_ID || type_b > COMPOUND_TYPE_ID ||
	batcher.procedures.child_pair_completed != narrow_phase_child_completed ||
	batcher.procedures.allow_child_pair != narrow_phase_allow_child ||
	collision_compound_boundary_policy(batcher) != .Present
	{
		return {}, .Missing;
	}
	pair_index := batcher.continuations.memory[continuation_index].parent_pair_index;
	return {
		parent_a=pose_a.position,
		parent_b=pose_b.position,
		relative_linear=math.vector3_scale(math.vector3_subtract(velocity_b.linear, velocity_a.linear), dt),
		angular_a=math.vector3_length(velocity_a.angular),
		angular_b=math.vector3_length(velocity_b.angular),
		dt=dt,
		maximum_expansion=maximum_expansion,
		margin=batcher.pairs.memory[pair_index].input.speculative_margin,
	}, .Present;
}

collision_ordinary_child_bounds :: proc "contextless" (
	shapes: ^Shape_Registry, child: Collision_Child, parent_position: math.Vector3,
	angular_speed, dt: f32, output: ^Ordinary_Compound_Child_Bounds,
) -> Reference_State
{
	if output.present == .Present
	{
		return .Present;
	}
	batch := &shapes.batches[child.type_id];
	if batch.dispatch != .Native || batch.metadata != SHAPE_BUILT_IN_REGISTRATIONS[child.type_id]
	{
		return .Missing;
	}
	orientation := child.pose.orientation;
	x, y, z, w := f64(orientation.x), f64(orientation.y), f64(orientation.z), f64(orientation.w);
	norm_error := abs(x*x+y*y+z*z+w*w-1);
	// some native tasks use the orientation transpose as an inverse. an
	// admitted nonunit pose can give that task a wider solid than forward
	// rotated bounds, so only roundoff-scale orientations qualify
	if !(norm_error <= 2*core_math.F32_EPSILON)
	{
		return .Missing;
	}
	bounds, status := shape_batch_compute_bounds(batch, child.shape, orientation, shapes);
	if status != .Ok
	{
		return .Missing;
	}
	arm := math.vector3_length(math.vector3_subtract(child.pose.position, parent_position));
	output.bounds = bounds;
	output.angular_expansion = broad_phase_angular_bounds_expansion(angular_speed, dt,
		bounds.maximum_radius+arm, bounds.maximum_angular_expansion+2*arm);
	output.present = .Present;
	return .Present;
}

collision_ordinary_children_disjoint :: proc "contextless" (
	shapes: ^Shape_Registry, row: ^Ordinary_Compound_Row_Bounds, child_a, child_b: Collision_Child,
) -> Reference_State
{
	uncached_b: Ordinary_Compound_Child_Bounds;
	cached_b := &row.children_b[child_b.child_index] if len(row.children_b) != 0 else &uncached_b;
	if collision_ordinary_child_bounds(shapes, child_a, row.parent_a, row.angular_a, row.dt, &row.child_a) == .Missing ||
	collision_ordinary_child_bounds(shapes, child_b, row.parent_b, row.angular_b, row.dt, cached_b) == .Missing
	{
		return .Missing;
	}
	bounds_a, bounds_b := row.child_a.bounds, cached_b.bounds;
	angular := row.child_a.angular_expansion + cached_b.angular_expansion;
	relative := math.vector3_subtract(child_b.pose.position, child_a.pose.position);
	if !(angular >= 0 && angular <= max(f32) && row.margin >= 0 && row.margin <= max(f32) &&
	row.maximum_expansion >= 0 && row.maximum_expansion <= max(f32) &&
	bounds_a.maximum_radius >= 0 && bounds_a.maximum_radius <= max(f32) &&
	bounds_b.maximum_radius >= 0 && bounds_b.maximum_radius <= max(f32))
	{
		return .Missing;
	}
	// use the same rounded child delta as wide gathering. the f64 comparisons
	// retain local extents at large deltas and include the rounding error of the
	// Float32 rotated bounds and collision support arithmetic
	valid := Reference_State.Missing;
	#unroll for axis in 0 ..< 3
	{
		delta := f64(sweep_vector3_component(relative, axis));
		displacement := f64(sweep_vector3_component(row.relative_linear, axis));
		a_min := f64(sweep_vector3_component(bounds_a.min, axis));
		a_max := f64(sweep_vector3_component(bounds_a.max, axis));
		b_min := f64(sweep_vector3_component(bounds_b.min, axis));
		b_max := f64(sweep_vector3_component(bounds_b.max, axis));
		if !(abs(delta) <= f64(max(f32)) && abs(displacement) <= f64(max(f32)) &&
		abs(a_min) <= f64(max(f32)) && abs(a_max) <= f64(max(f32)) && a_min <= a_max &&
		abs(b_min) <= f64(max(f32)) && abs(b_max) <= f64(max(f32)) && b_min <= b_max)
		{
			return .Missing;
		}
		lower := min(f64(row.maximum_expansion), max(0.0, -displacement)+f64(angular));
		upper := min(f64(row.maximum_expansion), max(0.0, displacement)+f64(angular));
		magnitude := abs(delta) + f64(bounds_a.maximum_radius) + f64(bounds_b.maximum_radius) +
			abs(displacement) + f64(angular) + f64(row.margin);
		// the detailed Float32 task may square a separation before taking
		// its length. keep distances whose square can vanish on FTZ hosts
		padding := f64(row.margin) + magnitude*(32*core_math.F32_EPSILON) + core_math.sqrt(f64(core_math.F32_MIN));
		if a_max < delta+b_min-lower-padding || delta+b_max+upper+padding < a_min
		{
			valid = .Present;
		}
	}
	return valid;
}

collision_batcher_queue_child_pair :: proc "contextless" (
	batcher: ^Collision_Batcher, continuation_index: int,
	child_a, child_b: Collision_Child,
	parent_pose_a: Rigid_Pose,
	report_child_a, report_child_b: int,
	row_bounds: ^Ordinary_Compound_Row_Bounds = nil,
) -> Physics_Status
{
	if batcher == nil || continuation_index < 0 || continuation_index >= batcher.continuation_count ||
	child_a.shape == nil || child_b.shape == nil
	{
		return .Invalid_Argument;
	}
	if batcher.child_count >= int(batcher.children.length)
	{
		return .Capacity_Missing;
	}
	continuation := &batcher.continuations.memory[continuation_index];
	record_index := batcher.child_count;
	record := collision_child_storage_header(batcher.children, record_index);
	collision_child_storage_offset_a(batcher.children, record_index)^ =
	math.vector3_subtract(child_a.pose.position, parent_pose_a.position);
	record^ = {
		child_a=i32(report_child_a),
		child_b=i32(report_child_b),
		mesh_child_b=i32(child_b.child_index),
	};
	batcher.child_count += 1;
	continuation.child_count += 1;
	if batcher.procedures.allow_child_pair != nil &&
	batcher.procedures.allow_child_pair(
		batcher.user_context, batcher.pairs.memory[continuation.parent_pair_index].pair_id,
		i32(report_child_a), i32(report_child_b),
	) != .Allow
	{
		record.completed = .Present;
		return .Ok;
	}
	task, reference, lookup_status := collision_task_registry_lookup(
		batcher.tasks, child_a.type_id, child_b.type_id,
	);
	if lookup_status == .Not_Found
	{
		return collision_batcher_complete_child_record(
			batcher, continuation_index, record_index, {},
		);
	}
	if lookup_status != .Ok
	{
		return lookup_status;
	}
	if task.kind != .Convex || collision_task_wide_test_state(task) == .Missing
	{
		return .Invalid_Description;
	}
	if row_bounds != nil &&
	collision_boundary_native_task(task, child_a.type_id, child_b.type_id, reference) == .Present &&
	collision_ordinary_children_disjoint(batcher.shapes, row_bounds, child_a, child_b) == .Present
	{
		return collision_batcher_complete_child_record(batcher, continuation_index, record_index, {});
	}
	if batcher.subpair_count >= int(batcher.children.length)
	{
		return .Capacity_Missing;
	}
	source_child_a := i32(child_a.child_index);
	if reference.order == .Flipped
	{
		source_child_a = i32(u32(source_child_a) | (u32(1) << 31));
	}
	subpair_index := i32(batcher.subpair_count);
	subpair := Collision_Batcher_Subpair{
		continuation_index=i32(continuation_index),
		child_record_index=i32(record_index),
		source_child_a=source_child_a,
		source_child_b=i32(child_b.child_index),
	};
	collision_child_storage_subpair(batcher.children, batcher.subpair_count)^ = subpair;
	collision_child_storage_next(batcher.children, batcher.subpair_count)^ = -1;
	if batcher.subtask_tails[reference.task_id] >= 0
	{
		collision_child_storage_next(
			batcher.children, int(batcher.subtask_tails[reference.task_id]),
		)^ = subpair_index;
	}
	else
	{
		batcher.subtask_heads[reference.task_id] = subpair_index;
	}
	batcher.subtask_tails[reference.task_id] = subpair_index;
	batcher.subpair_count += 1;
	return .Ok;
}

Collision_Batcher_Child_Tree_Context :: struct
{
	batcher:              ^Collision_Batcher,
	continuation_index:   int,
	child_a:              Collision_Child,
	shape_b:              rawptr,
	type_b:               int,
	pose_b:               Rigid_Pose,
	parent_pose_a:        Rigid_Pose,
	parent_flipped:       Reference_State,
}

collision_batcher_child_tree_leaf :: proc "contextless" (
	user_context: rawptr, leaf_index: int,
) -> Physics_Status
{
	query_context := (^Collision_Batcher_Child_Tree_Context)(user_context);
	if query_context == nil || leaf_index < 0
	{
		return .Invalid_Argument;
	}
	triangle_b: Triangle;
	child_b: Collision_Child;
	if query_context.type_b == MESH_TYPE_ID
	{
		triangle, child_pose, status := collision_mesh_child(
			(^Mesh)(query_context.shape_b), leaf_index, query_context.pose_b,
		);
		if status != .Ok
		{
			return status;
		}
		triangle_b = triangle;
		child_b = {
			shape=&triangle_b,
			type_id=TRIANGLE_TYPE_ID,
			pose=child_pose,
			child_index=leaf_index,
			mesh_owner=(^Mesh)(query_context.shape_b),
			mesh_pose=query_context.pose_b,
		};
	}
	else
	{
		child, status := collision_compound_child(
			query_context.shape_b, query_context.type_b, leaf_index, query_context.pose_b,
			query_context.batcher.shapes,
		);
		if status != .Ok
		{
			return status;
		}
		child_b = child;
	}
	report_child_a := query_context.child_a.child_index;
	report_child_b := child_b.child_index;
	if query_context.parent_flipped == .Present
	{
		report_child_a, report_child_b = report_child_b, report_child_a;
	}
	return collision_batcher_queue_child_pair(
		query_context.batcher, query_context.continuation_index,
		query_context.child_a, child_b, query_context.parent_pose_a,
		report_child_a, report_child_b,
	);
}

collision_batcher_test_child_against_tree :: proc "contextless" (
	batcher: ^Collision_Batcher, continuation_index: int,
	child_a: Collision_Child,
	shape_b: rawptr, type_b: int, pose_b, parent_pose_a: Rigid_Pose,
	velocity_a, velocity_b: Body_Velocity, dt, maximum_expansion: f32,
	parent_flipped: Reference_State,
) -> Physics_Status
{
	tree, tree_status := collision_tree_for_shape(shape_b, type_b);
	if tree_status != .Ok
	{
		return tree_status;
	}
	query_bounds, bounds_status := collision_child_bounds_in_parent_space(
		child_a, parent_pose_a, pose_b, velocity_a, velocity_b, dt, maximum_expansion, batcher.shapes,
	);
	if bounds_status != .Ok
	{
		return bounds_status;
	}
	if type_b == BIG_COMPOUND_TYPE_ID && collision_compound_boundary_policy(batcher) == .Present
	{
		input := &batcher.pairs.memory[batcher.continuations.memory[continuation_index].parent_pair_index].input;
		pair := Compound_Boundary_Pair{
			a={input.shape_data_a, int(typed_index_type(input.shape_a)), input.pose_a},
			b={input.shape_data_b, int(typed_index_type(input.shape_b)), input.pose_b},
			shapes=batcher.shapes, tasks=batcher.tasks, pool=batcher.traversal_pool,
		};
		if collision_boundary_qualified(&pair, .Missing) == .Present
		{
			// the tree describes unrounded child offsets. pose composition
			// first rotates and rounds in world coordinates, then the detail
			// task subtracts the two resolved positions. enclose that round
			// trip and the original caller's speculative distance
			node := &tree.nodes.memory[0];
			tree_bounds := node.a;
			if tree.leaf_count > 1
			{
				tree_bounds.min = tree_position_min(tree_bounds.min, node.b.min);
				tree_bounds.max = tree_position_max(tree_bounds.max, node.b.max);
			}
			size := max(abs(f64(tree_bounds.min.x)), abs(f64(tree_bounds.min.y)), abs(f64(tree_bounds.min.z)),
				abs(f64(tree_bounds.max.x)), abs(f64(tree_bounds.max.y)), abs(f64(tree_bounds.max.z)));
			world := max(abs(f64(pose_b.position.x)), abs(f64(pose_b.position.y)), abs(f64(pose_b.position.z)),
				abs(f64(child_a.pose.position.x)), abs(f64(child_a.pose.position.y)), abs(f64(child_a.pose.position.z)));
			expansion := f32(32*f64(core_math.F32_EPSILON)*(size+world)) + input.speculative_margin;
			padding := math.Vector3{expansion, expansion, expansion};
			query_bounds.min = math.vector3_subtract(query_bounds.min, padding);
			query_bounds.max = math.vector3_add(query_bounds.max, padding);
		}
	}
	query_context := Collision_Batcher_Child_Tree_Context{
		batcher=batcher,
		continuation_index=continuation_index,
		child_a=child_a,
		shape_b=shape_b,
		type_b=type_b,
		pose_b=pose_b,
		parent_pose_a=parent_pose_a,
		parent_flipped=parent_flipped,
	};
	return tree_volume_traverse(
		tree, tree_bounds_from_local(query_bounds), collision_batcher_child_tree_leaf, &query_context,
		batcher.traversal_pool,
	);
}

collision_batcher_for_each_child_pair :: proc "contextless" (
	batcher: ^Collision_Batcher, continuation_index: int,
	shape_a, shape_b: rawptr, type_a, type_b: int,
	pose_a, pose_b: Rigid_Pose,
	velocity_a, velocity_b: Body_Velocity, dt, maximum_expansion: f32,
	parent_flipped: Reference_State,
) -> Physics_Status
{
	count_a, count_a_status := collision_compound_child_count(shape_a, type_a);
	if count_a_status != .Ok
	{
		return count_a_status;
	}
	count_b, count_b_status := collision_compound_child_count(shape_b, type_b);
	if count_b_status != .Ok
	{
		return count_b_status;
	}
	bounds, pruning := collision_ordinary_row_bounds(batcher, continuation_index, type_a, type_b,
		pose_a, pose_b, velocity_a, velocity_b, dt, maximum_expansion);
	if pruning == .Present && count_a > 1
	{
		bounds.children_b = collision_ordinary_bounds_scratch(batcher, count_b);
	}
	for index_a in 0 ..< count_a
	{
		triangle_a: Triangle;
		child_a: Collision_Child;
		if type_a == MESH_TYPE_ID
		{
			triangle, child_pose, status := collision_mesh_child((^Mesh)(shape_a), index_a, pose_a);
			if status != .Ok
			{
				return status;
			}
			triangle_a = triangle;
			child_a = {
				shape=&triangle_a,
				type_id=TRIANGLE_TYPE_ID,
				pose=child_pose,
				child_index=index_a,
				mesh_owner=(^Mesh)(shape_a),
				mesh_pose=pose_a,
			};
		}
		else
		{
			child, status := collision_compound_child(shape_a, type_a, index_a, pose_a, batcher.shapes);
			if status != .Ok
			{
				return status;
			}
			child_a = child;
		}
		if type_b == BIG_COMPOUND_TYPE_ID || type_b == MESH_TYPE_ID
		{
			status := collision_batcher_test_child_against_tree(
				batcher, continuation_index, child_a, shape_b, type_b, pose_b, pose_a,
				velocity_a, velocity_b, dt, maximum_expansion, parent_flipped,
			);
			if status != .Ok
			{
				return status;
			}
			continue;
		}
		row := bounds;
		for index_b in 0 ..< count_b
		{
			triangle_b: Triangle;
			child_b: Collision_Child;
			if type_b == MESH_TYPE_ID
			{
				triangle, child_pose, status := collision_mesh_child((^Mesh)(shape_b), index_b, pose_b);
				if status != .Ok
				{
					return status;
				}
				triangle_b = triangle;
				child_b = {
					shape=&triangle_b,
					type_id=TRIANGLE_TYPE_ID,
					pose=child_pose,
					child_index=index_b,
					mesh_owner=(^Mesh)(shape_b),
					mesh_pose=pose_b,
				};
			}
			else
			{
				child, status := collision_compound_child(shape_b, type_b, index_b, pose_b, batcher.shapes);
				if status != .Ok
				{
					return status;
				}
				child_b = child;
			}
			report_child_a := child_a.child_index;
			report_child_b := child_b.child_index;
			if parent_flipped == .Present
			{
				report_child_a, report_child_b = report_child_b, report_child_a;
			}
			status := collision_batcher_queue_child_pair(
				batcher, continuation_index, child_a, child_b, pose_a,
				report_child_a, report_child_b, &row if pruning == .Present else nil,
			);
			if status != .Ok
			{
				return status;
			}
		}
	}
	return .Ok;
}

collision_batcher_convex_against_children :: proc "contextless" (
	batcher: ^Collision_Batcher, continuation_index: int,
	shape_a: rawptr, type_a: int, pose_a: Rigid_Pose,
	shape_b: rawptr, type_b: int, pose_b: Rigid_Pose,
	velocity_a, velocity_b: Body_Velocity, dt, maximum_expansion: f32,
	parent_flipped: Reference_State,
) -> Physics_Status
{
	count_b, count_status := collision_compound_child_count(shape_b, type_b);
	if count_status != .Ok
	{
		return count_status;
	}
	child_a := Collision_Child{shape=shape_a, type_id=type_a, pose=pose_a};
	if type_b == BIG_COMPOUND_TYPE_ID || type_b == MESH_TYPE_ID
	{
		return collision_batcher_test_child_against_tree(
			batcher, continuation_index, child_a, shape_b, type_b, pose_b, pose_a,
			velocity_a, velocity_b, dt, maximum_expansion, parent_flipped,
		);
	}
	row, pruning := collision_ordinary_row_bounds(batcher, continuation_index, type_a, type_b,
		pose_a, pose_b, velocity_a, velocity_b, dt, maximum_expansion);
	for index_b in 0 ..< count_b
	{
		child_b, status := collision_compound_child(shape_b, type_b, index_b, pose_b, batcher.shapes);
		if status != .Ok
		{
			return status;
		}
		report_child_a := child_a.child_index;
		report_child_b := child_b.child_index;
		if parent_flipped == .Present
		{
			report_child_a, report_child_b = report_child_b, report_child_a;
		}
		status = collision_batcher_queue_child_pair(
			batcher, continuation_index, child_a, child_b, pose_a,
			report_child_a, report_child_b, &row if pruning == .Present else nil,
		);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

collision_batcher_expand_compound_pair :: proc "contextless" (
	batcher: ^Collision_Batcher, pair_index: int,
) -> Physics_Status
{
	if batcher == nil || pair_index < 0 || pair_index >= batcher.pair_count ||
	batcher.continuation_count >= int(batcher.continuations.length)
	{
		return .Capacity_Missing;
	}
	pair := &batcher.pairs.memory[pair_index];
	original_type_a := int(typed_index_type(pair.input.shape_a));
	original_type_b := int(typed_index_type(pair.input.shape_b));
	task, reference, lookup_status := collision_task_registry_lookup(
		batcher.tasks, original_type_a, original_type_b,
	);
	if lookup_status != .Ok
	{
		return lookup_status;
	}
	if task.kind == .Convex
	{
		return .Invalid_Description;
	}
	shape_a, batch_a, resolve_a_status := shape_registry_resolve(
		batcher.shapes, pair.input.shape_a,
	);
	if resolve_a_status != .Ok
	{
		return resolve_a_status;
	}
	shape_b, batch_b, resolve_b_status := shape_registry_resolve(
		batcher.shapes, pair.input.shape_b,
	);
	if resolve_b_status != .Ok
	{
		return resolve_b_status;
	}
	type_a, type_b := original_type_a, original_type_b;
	pose_a, pose_b := pair.input.pose_a, pair.input.pose_b;
	velocity_a, velocity_b := pair.input.velocity_a, pair.input.velocity_b;
	dt := pair.input.dt;
	maximum_expansion := pair.input.maximum_expansion;
	parent_flipped := Reference_State.Missing;
	if reference.order == .Flipped
	{
		shape_a, shape_b = shape_b, shape_a;
		batch_a, batch_b = batch_b, batch_a;
		type_a, type_b = type_b, type_a;
		pose_a, pose_b = pose_b, pose_a;
		velocity_a, velocity_b = velocity_b, velocity_a;
		parent_flipped = .Present;
	}
	switch task.kind
	{
		case .Convex_Compound:
		if batch_a == nil || batch_b == nil ||
		batch_a.metadata.batch_type != .Convex ||
		(batch_b.metadata.batch_type != .Compound &&
			batch_b.metadata.batch_type != .Homogeneous_Compound) ||
		type_b < COMPOUND_TYPE_ID || type_b > MESH_TYPE_ID
		{
			return .Invalid_Description;
		}
		case .Compound_Pair:
		if batch_a == nil || batch_b == nil ||
		(batch_a.metadata.batch_type != .Compound &&
			batch_a.metadata.batch_type != .Homogeneous_Compound) ||
		(batch_b.metadata.batch_type != .Compound &&
			batch_b.metadata.batch_type != .Homogeneous_Compound) ||
		type_a < COMPOUND_TYPE_ID || type_a > MESH_TYPE_ID ||
		type_b < COMPOUND_TYPE_ID || type_b > MESH_TYPE_ID
		{
			return .Invalid_Description;
		}
		case .Convex:
		return .Invalid_Description;
	}
	continuation_index := batcher.continuation_count;
	batcher.continuations.memory[continuation_index] = {
		parent_pair_index=i32(pair_index),
		child_start=i32(batcher.child_count),
		offset_b=math.vector3_subtract(pose_b.position, pose_a.position),
		parent_position_a=pose_a.position,
		flip=parent_flipped,
	};
	if type_b == MESH_TYPE_ID
	{
		batcher.continuations.memory[continuation_index].mesh_b = (^Mesh)(shape_b);
		batcher.continuations.memory[continuation_index].mesh_pose_b = pose_b;
	}
	batcher.continuation_count += 1;
	switch task.kind
	{
		case .Convex_Compound:
		return #force_inline collision_batcher_convex_against_children(
			batcher, continuation_index,
			shape_a, type_a, pose_a, shape_b, type_b, pose_b,
			velocity_a, velocity_b, dt, maximum_expansion, parent_flipped,
		);
		case .Compound_Pair:
		return #force_inline collision_batcher_for_each_child_pair(
			batcher, continuation_index,
			shape_a, shape_b, type_a, type_b, pose_a, pose_b,
			velocity_a, velocity_b, dt, maximum_expansion, parent_flipped,
		);
		case .Convex:
		return .Invalid_Description;
	}
	return .Invalid_Description;
}

collision_batcher_finish_continuation :: proc "contextless" (
	batcher: ^Collision_Batcher, continuation_index: int, region_children: []Contact_Region_Row = nil,
	region_output: ^Contact_Region_Output = nil,
) -> Physics_Status
{
	if batcher == nil || continuation_index < 0 || continuation_index >= batcher.continuation_count
	{
		return .Invalid_Argument;
	}
	continuation := &batcher.continuations.memory[continuation_index];
	start := int(continuation.child_start);
	count := int(continuation.child_count);
	if start < 0 || count < 0 || start > batcher.child_count - count
	{
		return .Invalid_Description;
	}
	for child_index in start ..< start + count
	{
		if collision_child_storage_header(batcher.children, child_index).completed != .Present
		{
			return .Invalid_Description;
		}
	}
	records := batcher.children;
	records.length = i32(count);
	if count > 0
	{
		slice_status: Physics_Status;
		records, slice_status = collision_child_storage_record_slice(batcher.children, start, count);
		if slice_status != .Ok
		{
			return slice_status;
		}
	}
	workspace := Collision_Mesh_Reduction_Workspace{
		sources=batcher.mesh_reduction_sources.memory[:batcher.mesh_reduction_sources.length],
		results=batcher.mesh_reduction_results.memory[:batcher.mesh_reduction_results.length],
		nodes=batcher.mesh_reduction_nodes.memory[:batcher.mesh_reduction_nodes.length],
	};
	result := Nonconvex_Contact_Manifold{offset_b=continuation.offset_b};
	parent := &batcher.pairs.memory[continuation.parent_pair_index];
	if parent.result_state == .Complete
	{
		return .Ok;
	}
	input := &parent.input;
	pair := Compound_Boundary_Pair{
		a={input.shape_data_a, int(typed_index_type(input.shape_a)), input.pose_a},
		b={input.shape_data_b, int(typed_index_type(input.shape_b)), input.pose_b},
		origin=input.pose_a.position, shapes=batcher.shapes, tasks=batcher.tasks, pool=batcher.traversal_pool,
		margin=input.speculative_margin,
		motion={a=input.velocity_a, b=input.velocity_b, dt=input.dt},
	};
	policy := collision_contact_region_boundary_policy(batcher, parent.pair_id);
	local_regions := Contact_Region_Output{pool=batcher.traversal_pool};
	defer collision_region_output_dispose(&local_regions);
	regions := region_output;
	if batcher.procedures.regions_completed != nil && policy == .Present && continuation.mesh_b == nil
	{
		regions = &local_regions;
	}
	status := collision_boundary_finish(&pair, policy, records, batcher.candidate_refs,
		continuation.mesh_b, continuation.mesh_pose_b, &workspace, continuation.flip, &result,
		regions=regions, region_children=region_children);
	if status != .Ok
	{
		return status;
	}
	if local_regions.count > 0
	{
		status = batcher.procedures.regions_completed(batcher.user_context, parent.pair_id, &result, &local_regions);
		if status != .Ok
		{
			return status;
		}
	}
	parent.result = {kind=.Nonconvex, nonconvex=result};
	parent.result_state = .Complete;
	return .Ok;
}
