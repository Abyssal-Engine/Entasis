// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import collections "entasis:collections"
import math "entasis:math"
import core_math "core:math"

MESH_REDUCTION_FACE_COLLISION_FLAG :: i32(32768);
MESH_REDUCTION_MINIMUM_DOT_FOR_FACE_COLLISION :: f32(0.999999);

// borrowed per-worker storage, rebuilt for each sequential preparation
Collision_Mesh_Reduction_Source :: struct
{
	contact, normal: math.Vector3,
	record_index: i32,
	finite, normal_finite: Reference_State,
}

Collision_Mesh_Reduction_Result :: struct
{
	blocker_index: i32,
	status: Physics_Status,
	normal: math.Vector3,
}

Collision_Mesh_Reduction_Node :: struct
{
	bounds, normal_bounds: math.Bounding_Box,
	left, right, source_index, pending: i32,
	finite, normal_finite: Reference_State,
}

Collision_Mesh_Reduction_Workspace :: struct
{
	sources: []Collision_Mesh_Reduction_Source,
	results: []Collision_Mesh_Reduction_Result,
	nodes: []Collision_Mesh_Reduction_Node,
	node_count: int,
}

Collision_Mesh_Reduction_Query :: struct
{
	triangle: Mesh_Reduction_Test_Triangle,
	minimum_masks: [4]u8,
	finite_planes: u8,
	face_minimum_mask: u8,
	face_normal_finite: Reference_State,
}

mesh_reduction_spatial_scalar_finite :: #force_inline proc "contextless" (value: f32) -> Reference_State
{
	if transmute(u32)value & 0x7f800000 == 0x7f800000
	{
		return .Missing;
	}
	return .Present;
}

mesh_reduction_spatial_finite :: proc "contextless" (value: math.Vector3) -> Reference_State
{
	if mesh_reduction_spatial_scalar_finite(value.x) == .Missing ||
	mesh_reduction_spatial_scalar_finite(value.y) == .Missing ||
	mesh_reduction_spatial_scalar_finite(value.z) == .Missing
	{
		return .Missing;
	}
	return .Present;
}

mesh_reduction_spatial_axis :: proc "contextless" (value: math.Vector3, axis: int) -> f32
{
	if axis == 0
	{
		return value.x;
	}
	if axis == 1
	{
		return value.y;
	}
	return value.z;
}

mesh_reduction_spatial_source_less :: proc "contextless" (
	a, b: Collision_Mesh_Reduction_Source, axis: int,
) -> Reference_State
{
	if a.finite != b.finite
	{
		return a.finite;
	}
	if a.finite == .Present
	{
		x := mesh_reduction_spatial_axis(a.contact, axis);
		y := mesh_reduction_spatial_axis(b.contact, axis);
		if x != y
		{
			if x < y
			{
				return .Present;
			}
			return .Missing;
		}
	}
	if a.record_index < b.record_index
	{
		return .Present;
	}
	return .Missing;
}

mesh_reduction_spatial_partition :: proc "contextless" (
	sources: []Collision_Mesh_Reduction_Source, start, count, axis: int,
)
{
	left, right := start, start + count - 1;
	middle := start + count / 2;
	for left < right
	{
		pivot := sources[(left + right) / 2];
		i, j := left, right;
		for i <= j
		{
			for mesh_reduction_spatial_source_less(sources[i], pivot, axis) == .Present
			{
				i += 1;
			}
			for mesh_reduction_spatial_source_less(pivot, sources[j], axis) == .Present
			{
				j -= 1;
			}
			if i <= j
			{
				sources[i], sources[j] = sources[j], sources[i];
				i += 1;
				j -= 1;
			}
		}
		if middle <= j
		{
			right = j;
		}
		else if middle >= i
		{
			left = i;
		}
		else
		{
			break;
		}
	}
}

mesh_reduction_spatial_build :: proc "contextless" (
	workspace: ^Collision_Mesh_Reduction_Workspace, start, count: int,
) -> int
{
	index := workspace.node_count;
	workspace.node_count += 1;
	node := &workspace.nodes[index];
	node^ = {
		left=-1, right=-1, source_index=-1, pending=i32(count),
		finite=.Present, normal_finite=.Present,
	};
	has_bounds, has_normal_bounds := Reference_State.Missing, Reference_State.Missing;
	for source_index in start ..< start + count
	{
		source := &workspace.sources[source_index];
		if source.finite == .Missing
		{
			node.finite = .Missing;
		}
		else if has_bounds == .Missing
		{
			node.bounds = {min=source.contact, max=source.contact};
			has_bounds = .Present;
		}
		else
		{
			node.bounds.min = math.vector3_min(node.bounds.min, source.contact);
			node.bounds.max = math.vector3_max(node.bounds.max, source.contact);
		}
		if source.normal_finite == .Missing
		{
			node.normal_finite = .Missing;
		}
		else if has_normal_bounds == .Missing
		{
			node.normal_bounds = {min=source.normal, max=source.normal};
			has_normal_bounds = .Present;
		}
		else
		{
			node.normal_bounds.min = math.vector3_min(node.normal_bounds.min, source.normal);
			node.normal_bounds.max = math.vector3_max(node.normal_bounds.max, source.normal);
		}
	}
	if count == 1
	{
		node.source_index = i32(start);
		return index;
	}
	span := math.vector3_subtract(node.bounds.max, node.bounds.min);
	axis := 0;
	if span.y > span.x
	{
		axis = 1;
	}
	if span.z > mesh_reduction_spatial_axis(span, axis)
	{
		axis = 2;
	}
	mesh_reduction_spatial_partition(workspace.sources, start, count, axis);
	left_count := count / 2;
	node.left = i32(mesh_reduction_spatial_build(workspace, start, left_count));
	node.right = i32(mesh_reduction_spatial_build(workspace, start + left_count, count - left_count));
	return index;
}

mesh_reduction_spatial_query_create :: proc "contextless" (
	triangle: Mesh_Reduction_Test_Triangle,
) -> Collision_Mesh_Reduction_Query
{
	result := Collision_Mesh_Reduction_Query{triangle=triangle};
	face_normal := triangle.normals[0];
	result.face_normal_finite = mesh_reduction_spatial_finite(face_normal);
	if face_normal.x >= 0
	{
		result.face_minimum_mask |= 1;
	}
	if face_normal.y >= 0
	{
		result.face_minimum_mask |= 2;
	}
	if face_normal.z >= 0
	{
		result.face_minimum_mask |= 4;
	}
	if mesh_reduction_spatial_scalar_finite(triangle.distance_threshold) == .Missing
	{
		return result;
	}
	for plane in 0 ..< 4
	{
		n := triangle.normals[plane];
		a := triangle.anchors[plane];
		if mesh_reduction_spatial_finite(n) == .Missing || mesh_reduction_spatial_finite(a) == .Missing
		{
			continue;
		}
		result.finite_planes |= u8(1 << uint(plane));
		if n.x >= 0
		{
			result.minimum_masks[plane] |= 1;
		}
		if n.y >= 0
		{
			result.minimum_masks[plane] |= 2;
		}
		if n.z >= 0
		{
			result.minimum_masks[plane] |= 4;
		}
	}
	return result;
}

mesh_reduction_spatial_normal_outside :: proc "contextless" (
	query: ^Collision_Mesh_Reduction_Query, bounds: math.Bounding_Box,
) -> Reference_State
{
	if query.face_normal_finite == .Missing
	{
		return .Missing;
	}
	mask := query.face_minimum_mask;
	minimum := math.Vector3{
		x=bounds.min.x if mask & 1 != 0 else bounds.max.x,
		y=bounds.min.y if mask & 2 != 0 else bounds.max.y,
		z=bounds.min.z if mask & 4 != 0 else bounds.max.z,
	};
	minimum_dot := math.vector3_dot(query.triangle.normals[0], minimum);
	if mesh_reduction_spatial_scalar_finite(minimum_dot) == .Present &&
	minimum_dot > -TRIANGLE_BACKFACE_REJECTION_THRESHOLD
	{
		return .Present;
	}
	return .Missing;
}

// finite extrema use the leaf's f32 subtraction/dot operation order
// uncertain arithmetic descends instead of rejecting a possible blocker
mesh_reduction_spatial_outside_prepared :: proc "contextless" (
	query: ^Collision_Mesh_Reduction_Query, bounds: math.Bounding_Box,
) -> Reference_State
{
	threshold := query.triangle.distance_threshold;
	for plane in 0 ..< 4
	{
		if query.finite_planes & u8(1 << uint(plane)) == 0
		{
			continue;
		}
		n := query.triangle.normals[plane];
		a := query.triangle.anchors[plane];
		mask := query.minimum_masks[plane];
		minimum := math.Vector3{
			x=bounds.min.x if mask & 1 != 0 else bounds.max.x,
			y=bounds.min.y if mask & 2 != 0 else bounds.max.y,
			z=bounds.min.z if mask & 4 != 0 else bounds.max.z,
		};
		maximum := math.Vector3{
			x=bounds.max.x if mask & 1 != 0 else bounds.min.x,
			y=bounds.max.y if mask & 2 != 0 else bounds.min.y,
			z=bounds.max.z if mask & 4 != 0 else bounds.min.z,
		};
		lo := math.vector3_dot(math.vector3_subtract(minimum, a), n);
		hi := math.vector3_dot(math.vector3_subtract(maximum, a), n);
		if mesh_reduction_spatial_scalar_finite(lo) == .Missing ||
		mesh_reduction_spatial_scalar_finite(hi) == .Missing
		{
			continue;
		}
		if lo > threshold || plane == 0 && hi < -threshold
		{
			return .Present;
		}
	}
	return .Missing;
}

mesh_reduction_spatial_query :: proc "contextless" (
	workspace: ^Collision_Mesh_Reduction_Workspace,
	node_index, target_index: int, query: ^Collision_Mesh_Reduction_Query,
)
{
	node := &workspace.nodes[node_index];
	if node.pending == 0
	{
		return;
	}
	if node.normal_finite == .Present &&
	mesh_reduction_spatial_normal_outside(query, node.normal_bounds) == .Present
	{
		return;
	}
	if node.finite == .Present &&
	mesh_reduction_spatial_outside_prepared(query, node.bounds) == .Present
	{
		return;
	}
	if node.source_index >= 0
	{
		source := &workspace.sources[node.source_index];
		if mesh_reduction_should_block(query.triangle, source.contact, source.normal) == .Present
		{
			result := &workspace.results[source.record_index];
			result.blocker_index = i32(target_index);
			result.normal = query.triangle.normals[0];
			node.pending = 0;
		}
		return;
	}
	mesh_reduction_spatial_query(workspace, int(node.left), target_index, query);
	mesh_reduction_spatial_query(workspace, int(node.right), target_index, query);
	node.pending = workspace.nodes[node.left].pending + workspace.nodes[node.right].pending;
}

collision_reduction_group_slot :: proc "contextless" (
	records: Collision_Batcher_Child_Storage,
	references: Collision_Reduction_Candidate_Storage,
	child_a: i32,
) -> int
{
	head_count := int(records.length) * 2;
	table_index := int(u32(collections.hash_rehash(child_a)) % u32(head_count));
	for
	{
		slot := head_count + table_index;
		head := collision_candidate_storage_read(references, slot).packed;
		if head == 0
		{
			return slot;
		}
		if collision_child_storage_header(records, int(head - 1)).child_a == child_a
		{
			return slot;
		}
		table_index += 1;
		if table_index == head_count
		{
			table_index = 0;
		}
	}
}

collision_reduction_prepare_records :: proc "contextless" (
	records: Collision_Batcher_Child_Storage,
	references: Collision_Reduction_Candidate_Storage,
	parent_position_a: math.Vector3,
	mesh_b: ^Mesh,
	mesh_pose_b: Rigid_Pose,
	workspace: ^Collision_Mesh_Reduction_Workspace,
) -> Physics_Status
{
	if collision_child_storage_validate(records, int(records.length)) != .Ok ||
	references.memory == nil || records.length < 0 ||
	int(records.length) > int(references.length) / MAXIMUM_MANIFOLD_CONTACT_COUNT
	{
		return .Invalid_Argument;
	}
	count := int(records.length);
	for record_index in 0 ..< count
	{
		collision_candidate_storage_write(references, record_index, {});
	}
	if mesh_b == nil || count == 0
	{
		return .Ok;
	}
	if workspace == nil || len(workspace.results) < count ||
	len(workspace.sources) < count || len(workspace.nodes) / 2 < count
	{
		return .Capacity_Missing;
	}
	for record_index in 0 ..< count
	{
		workspace.results[record_index] = {blocker_index=-1, status=.Ok};
	}
	// R flags, R ordered links and 2R group heads share the admitted references
	for head_index in 0 ..< count * 2
	{
		collision_candidate_storage_write(references, count * 2 + head_index, {});
	}
	for record_index := count - 1; record_index >= 0; record_index -= 1
	{
		record := collision_child_storage_header(records, record_index);
		slot := collision_reduction_group_slot(records, references, record.child_a);
		head := collision_candidate_storage_read(references, slot);
		collision_candidate_storage_write(references, count + record_index, head);
		collision_candidate_storage_write(references, slot, {packed=u32(record_index + 1)});
	}
	for table_index in 0 ..< count * 2
	{
		head := collision_candidate_storage_read(references, count * 2 + table_index).packed;
		if head == 0
		{
			continue;
		}
		source_count := 0;
		link := head;
		for link != 0
		{
			record_index := int(link - 1);
			link = collision_candidate_storage_read(references, count + record_index).packed;
			source := collision_child_storage_header(records, record_index);
			if source.contact_count <= 0
			{
				continue;
			}
			first := collision_child_storage_read_contact(records, record_index, 0);
			if first.feature_id & MESH_REDUCTION_FACE_COLLISION_FLAG != 0
			{
				continue;
			}
			deepest_index := 0;
			for contact_index in 1 ..< int(source.contact_count)
			{
				contact := collision_child_storage_read_contact(records, record_index, contact_index);
				deepest := collision_child_storage_read_contact(records, record_index, deepest_index);
				if contact.depth > deepest.depth
				{
					deepest_index = contact_index;
				}
			}
			deepest := collision_child_storage_read_contact(records, record_index, deepest_index);
			world_contact := math.vector3_add(
				parent_position_a,
				math.vector3_add(collision_child_storage_offset_a(records, record_index)^, deepest.offset),
			);
			contact := rigid_pose_transform_by_inverse(world_contact, mesh_pose_b);
			normal := math.quaternion_transform(source.normal, math.quaternion_conjugate(mesh_pose_b.orientation));
			workspace.sources[source_count] = {
				contact=contact, normal=normal, record_index=i32(record_index),
				finite=mesh_reduction_spatial_finite(contact),
				normal_finite=mesh_reduction_spatial_finite(normal),
			};
			source_count += 1;
		}
		if source_count == 0
		{
			continue;
		}
		workspace.node_count = 0;
		root := mesh_reduction_spatial_build(workspace, 0, source_count);
		// ascending targets preserve each source's first blocker or first reached error
		link = head;
		for link != 0 && workspace.nodes[root].pending > 0
		{
			target_index := int(link - 1);
			link = collision_candidate_storage_read(references, count + target_index).packed;
			target := collision_child_storage_header(records, target_index);
			triangle, status := mesh_reduction_local_triangle(mesh_b, int(target.mesh_child_b));
			if status != .Ok
			{
				for source_index in 0 ..< source_count
				{
					result := &workspace.results[workspace.sources[source_index].record_index];
					if result.blocker_index < 0
					{
						result.status = status;
					}
				}
				break;
			}
			test_triangle, test_status := mesh_reduction_test_triangle_create(triangle);
			if test_status != .Ok
			{
				continue;
			}
			query := mesh_reduction_spatial_query_create(test_triangle);
			mesh_reduction_spatial_query(workspace, root, target_index, &query);
		}
	}
	// commit in global source order, retaining legacy partial state on failure
	for record_index in 0 ..< count
	{
		source := collision_child_storage_header(records, record_index);
		if source.contact_count <= 0
		{
			continue;
		}
		first := collision_child_storage_read_contact(records, record_index, 0);
		if first.feature_id & MESH_REDUCTION_FACE_COLLISION_FLAG != 0
		{
			for contact_index in 0 ..< int(source.contact_count)
			{
				contact := collision_child_storage_read_contact(records, record_index, contact_index);
				contact.feature_id &= ~MESH_REDUCTION_FACE_COLLISION_FLAG;
				collision_child_storage_write_contact(records, record_index, contact_index, contact);
			}
			continue;
		}
		result := &workspace.results[record_index];
		if result.status != .Ok
		{
			return result.status;
		}
		if result.blocker_index >= 0
		{
			source_state := collision_candidate_storage_read(references, record_index);
			target_state := collision_candidate_storage_read(references, int(result.blocker_index));
			source_state.packed |= 1;
			target_state.packed |= 2;
			collision_candidate_storage_write(references, record_index, source_state);
			collision_candidate_storage_write(references, int(result.blocker_index), target_state);
			source.normal = math.quaternion_transform(math.vector3_negate(result.normal), mesh_pose_b.orientation);
		}
	}
	for record_index in 0 ..< count
	{
		record := collision_child_storage_header(records, record_index);
		state := collision_candidate_storage_read(references, record_index).packed;
		if state & 1 == 0
		{
			continue;
		}
		if state & 2 == 0
		{
			record.contact_count = 0;
			continue;
		}
		positive := Reference_State.Missing;
		for contact_index in 0 ..< int(record.contact_count)
		{
			if collision_child_storage_read_contact(records, record_index, contact_index).depth > 0
			{
				positive = .Present;
				break;
			}
		}
		if positive == .Missing
		{
			record.contact_count = 0;
		}
	}
	return .Ok;
}

Mesh_Reduction_Test_Triangle :: struct
{
	anchors:             [4]math.Vector3,
	normals:             [4]math.Vector3,
	distance_threshold:  f32,
}

mesh_reduction_test_triangle_create :: proc "contextless" (
	triangle: Triangle,
) -> (Mesh_Reduction_Test_Triangle, Physics_Status)
{
	ab := math.vector3_subtract(triangle.b, triangle.a);
	bc := math.vector3_subtract(triangle.c, triangle.b);
	ca := math.vector3_subtract(triangle.a, triangle.c);
	n := math.vector3_cross(ab, ca);
	if math.vector3_length_squared(n) <= 1e-20
	{
		return {}, .Invalid_Description;
	}
	edge_ab := math.vector3_cross(n, ab);
	edge_bc := math.vector3_cross(n, bc);
	edge_ca := math.vector3_cross(n, ca);
	result := Mesh_Reduction_Test_Triangle{
		anchors={triangle.a, triangle.a, triangle.b, triangle.c},
		normals={n, edge_ab, edge_bc, edge_ca},
		distance_threshold=1e-3 * core_math.sqrt(max(
				math.vector3_length_squared(triangle.a) * 1e-4,
				max(math.vector3_length_squared(ab), math.vector3_length_squared(ca)),
		)),
	};
	for index in 0 ..< len(result.normals)
	{
		length_squared := math.vector3_length_squared(result.normals[index]);
		if length_squared <= 1e-20
		{
			return {}, .Invalid_Description;
		}
		result.normals[index] = math.vector3_scale(result.normals[index], 1 / core_math.sqrt(length_squared));
	}
	return result, .Ok;
}

mesh_reduction_should_block :: proc "contextless" (
	triangle: Mesh_Reduction_Test_Triangle, mesh_contact, mesh_normal: math.Vector3,
) -> Reference_State
{
	distances: [4]f32;
	for index in 0 ..< len(distances)
	{
		distances[index] = math.vector3_dot(
			math.vector3_subtract(mesh_contact, triangle.anchors[index]), triangle.normals[index],
		);
	}
	threshold := triangle.distance_threshold;
	if abs(distances[0]) > threshold || distances[1] > threshold ||
	distances[2] > threshold || distances[3] > threshold
	{
		return .Missing;
	}
	normal_dots: [4]f32;
	for index in 0 ..< len(normal_dots)
	{
		normal_dots[index] = math.vector3_dot(triangle.normals[index], mesh_normal);
	}
	if normal_dots[0] > -TRIANGLE_BACKFACE_REJECTION_THRESHOLD
	{
		return .Missing;
	}
	negative_threshold := threshold * -1e-2;
	on_edge: [3]Reference_State;
	if distances[1] >= negative_threshold
	{
		on_edge[0] = .Present;
	}
	if distances[2] >= negative_threshold
	{
		on_edge[1] = .Present;
	}
	if distances[3] >= negative_threshold
	{
		on_edge[2] = .Present;
	}
	if on_edge[0] == .Missing && on_edge[1] == .Missing && on_edge[2] == .Missing
	{
		return .Present;
	}
	primary_epsilon :: f32(1e-6);
	primary := on_edge[0] == .Present && normal_dots[1] > primary_epsilon ||
	on_edge[1] == .Present && normal_dots[2] > primary_epsilon ||
	on_edge[2] == .Present && normal_dots[3] > primary_epsilon;
	if !primary
	{
		return .Missing;
	}
	secondary_epsilon :: f32(-1e-2);
	if (on_edge[0] == .Missing || normal_dots[1] > secondary_epsilon) &&
	(on_edge[1] == .Missing || normal_dots[2] > secondary_epsilon) &&
	(on_edge[2] == .Missing || normal_dots[3] > secondary_epsilon)
	{
		return .Present;
	}
	return .Missing;
}

mesh_reduction_local_triangle :: proc "contextless" (
	mesh: ^Mesh, child_index: int,
) -> (Triangle, Physics_Status)
{
	if mesh == nil || mesh.triangles.memory == nil || child_index < 0 || child_index >= int(mesh.triangles.length)
	{
		return {}, .Invalid_Argument;
	}
	source := mesh.triangles.memory[child_index];
	return {
		a=math.vector3_multiply(source.a, mesh.scale),
		b=math.vector3_multiply(source.b, mesh.scale),
		c=math.vector3_multiply(source.c, mesh.scale),
	}, .Ok;
}
