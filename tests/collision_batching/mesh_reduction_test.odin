package collision_batching_tests

import math "entasis:math"
import memory "entasis:memory"
import collections "entasis:collections"
import "core:testing"
import simulation "entasis:internal/simulation"

// frozen from the slice-spam baseline before grouped target enumeration
mesh_reduction_full_scan_reference :: proc "contextless" (
	records: simulation.Collision_Batcher_Child_Storage,
	references: simulation.Collision_Reduction_Candidate_Storage,
	parent_position_a: math.Vector3,
	mesh_b: ^simulation.Mesh,
	mesh_pose_b: simulation.Rigid_Pose,
) -> simulation.Physics_Status
{
	if simulation.collision_child_storage_validate(records, int(records.length)) != .Ok ||
	references.memory == nil ||
	records.length < 0 || int(records.length) > int(references.length) / simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT
	{
		return .Invalid_Argument;
	}
	for record_index in 0 ..< int(records.length)
	{
		state_index := record_index * simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT;
		simulation.collision_candidate_storage_write(references, state_index, {});
	}
	if mesh_b == nil
	{
		return .Ok;
	}
	for source_index in 0 ..< int(records.length)
	{
		source := simulation.collision_child_storage_header(records, source_index);
		source_count := int(source.contact_count);
		if source_count <= 0
		{
			continue;
		}
		first_contact := simulation.collision_child_storage_read_contact(records, source_index, 0);
		face_collision := first_contact.feature_id &
		simulation.MESH_REDUCTION_FACE_COLLISION_FLAG != 0;
		if face_collision
		{
			for contact_index in 0 ..< source_count
			{
				contact := simulation.collision_child_storage_read_contact(records, source_index, contact_index);
				contact.feature_id &= ~simulation.MESH_REDUCTION_FACE_COLLISION_FLAG;
				simulation.collision_child_storage_write_contact(
					records, source_index, contact_index, contact,
				);
			}
			continue;
		}
		deepest_index := 0;
		for contact_index in 1 ..< source_count
		{
			contact := simulation.collision_child_storage_read_contact(records, source_index, contact_index);
			deepest := simulation.collision_child_storage_read_contact(records, source_index, deepest_index);
			if contact.depth > deepest.depth
			{
				deepest_index = contact_index;
			}
		}
		deepest := simulation.collision_child_storage_read_contact(records, source_index, deepest_index);
		world_contact := math.vector3_add(
			parent_position_a,
			math.vector3_add(
				simulation.collision_child_storage_offset_a(records, source_index)^,
				deepest.offset,
			),
		);
		mesh_contact := simulation.rigid_pose_transform_by_inverse(world_contact, mesh_pose_b);
		mesh_normal := math.quaternion_transform(
			source.normal, math.quaternion_conjugate(mesh_pose_b.orientation),
		);
		for target_index in 0 ..< int(records.length)
		{
			target := simulation.collision_child_storage_header(records, target_index);
			if target.child_a != source.child_a
			{
				continue;
			}
			triangle, triangle_status := simulation.mesh_reduction_local_triangle(mesh_b, int(target.mesh_child_b));
			if triangle_status != .Ok
			{
				return triangle_status;
			}
			test_triangle, test_status := simulation.mesh_reduction_test_triangle_create(triangle);
			if test_status != .Ok
			{
				continue;
			}
			if simulation.mesh_reduction_should_block(test_triangle, mesh_contact, mesh_normal) == .Present
			{
				source_state_index := source_index * simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT;
				target_state_index := target_index * simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT;
				source_state := simulation.collision_candidate_storage_read(references, source_state_index);
				target_state := simulation.collision_candidate_storage_read(references, target_state_index);
				source_state.packed |= 1;
				target_state.packed |= 2;
				simulation.collision_candidate_storage_write(references, source_state_index, source_state);
				simulation.collision_candidate_storage_write(references, target_state_index, target_state);
				source.normal = math.quaternion_transform(
					math.vector3_negate(test_triangle.normals[0]), mesh_pose_b.orientation,
				);
				break;
			}
		}
	}
	for record_index in 0 ..< int(records.length)
	{
		record := simulation.collision_child_storage_header(records, record_index);
		state_index := record_index * simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT;
		state := simulation.collision_candidate_storage_read(references, state_index).packed;
		if state & 1 != 0
		{
			if state & 2 == 0
			{
				record.contact_count = 0;
			}
			else
			{
				has_positive_depth := simulation.Reference_State.Missing;
				for contact_index in 0 ..< int(record.contact_count)
				{
					contact := simulation.collision_child_storage_read_contact(records, record_index, contact_index);
					if contact.depth > 0
					{
						has_positive_depth = .Present;
						break;
					}
				}
				if has_positive_depth != .Present
				{
					record.contact_count = 0;
				}
			}
		}
	}
	return .Ok;
}

Mesh_Reduction_Reference_Case :: enum u8
{
	Interleaved_Collisions,
	Zero_Contact_Blocker,
	First_Blocker,
	Unvisited_Invalid,
	Invalid_First,
	Unrelated_Invalid,
	Deepest_Tie,
	Depth_Signs,
	Face_Flags,
	No_Mesh,
	Empty,
	Single_After_Reuse,
	Short_Capacity,
}

Mesh_Reduction_Reference_Storage :: struct
{
	combined: [12]simulation.Collision_Batcher_Child_Scratch,
	headers: [12]simulation.Collision_Child_Manifold_Header,
	offsets: [12]math.Vector3,
	contacts: [48]simulation.Collision_Child_Contact_Data,
	depths: [48]f32,
	subpairs: [12]simulation.Collision_Batcher_Subpair,
	next: [12]i32,
	u16_references: [50]u16,
	u32_references: [50]u32,
	mesh_sources: [12]simulation.Collision_Mesh_Reduction_Source,
	mesh_results: [12]simulation.Collision_Mesh_Reduction_Result,
	mesh_nodes: [24]simulation.Collision_Mesh_Reduction_Node,
}

mesh_reduction_reference_storage :: proc "contextless" (
	storage: ^Mesh_Reduction_Reference_Storage,
	format: simulation.Collision_Batcher_Child_Storage_Format,
	candidate_format: simulation.Collision_Reduction_Candidate_Format,
	count: int,
) -> (simulation.Collision_Batcher_Child_Storage, simulation.Collision_Reduction_Candidate_Storage)
{
	records := simulation.Collision_Batcher_Child_Storage{
		format=format, length=i32(count),
		combined={memory=&storage.combined[0], length=len(storage.combined), id=-1},
		headers={memory=&storage.headers[0], length=len(storage.headers), id=-1},
		offsets_a={memory=&storage.offsets[0], length=len(storage.offsets), id=-1},
		contact_data={memory=&storage.contacts[0], length=len(storage.contacts), id=-1},
		depths={memory=&storage.depths[0], length=len(storage.depths), id=-1},
		subpairs={memory=&storage.subpairs[0], length=len(storage.subpairs), id=-1},
		next={memory=&storage.next[0], length=len(storage.next), id=-1},
	};
	references := simulation.Collision_Reduction_Candidate_Storage{
		format=candidate_format, length=i32(count * 4), id=-1,
	};
	if candidate_format == .Packed_U16
	{
		references.memory = &storage.u16_references[1];
	}
	else
	{
		references.memory = &storage.u32_references[1];
	}
	return records, references;
}

mesh_reduction_reference_workspace :: proc "contextless" (
	storage: ^Mesh_Reduction_Reference_Storage,
) -> simulation.Collision_Mesh_Reduction_Workspace
{
	return {
		sources=storage.mesh_sources[:], results=storage.mesh_results[:], nodes=storage.mesh_nodes[:],
	};
}

mesh_reduction_reference_seed :: proc "contextless" (
	records: simulation.Collision_Batcher_Child_Storage,
	initial: []simulation.Collision_Child_Manifold_Record,
)
{
	for record_index in 0 ..< int(records.length)
	{
		source := initial[record_index];
		simulation.collision_child_storage_header(records, record_index)^ = source.header;
		simulation.collision_child_storage_offset_a(records, record_index)^ = source.offset_a;
		for contact_index in 0 ..< simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT
		{
			simulation.collision_child_storage_write_contact(
				records, record_index, contact_index, source.contacts[contact_index],
			);
		}
	}
}

mesh_reduction_expect_vector_bits :: proc(t: ^testing.T, actual, expected: math.Vector3)
{
	testing.expect_value(t, transmute(u32)actual.x, transmute(u32)expected.x);
	testing.expect_value(t, transmute(u32)actual.y, transmute(u32)expected.y);
	testing.expect_value(t, transmute(u32)actual.z, transmute(u32)expected.z);
}

mesh_reduction_expect_record_bits :: proc(
	t: ^testing.T, actual, expected: simulation.Collision_Batcher_Child_Storage,
)
{
	testing.expect_value(t, actual.length, expected.length);
	for record_index in 0 ..< int(expected.length)
	{
		a := simulation.collision_child_storage_header(actual, record_index);
		b := simulation.collision_child_storage_header(expected, record_index);
		mesh_reduction_expect_vector_bits(t, a.normal, b.normal);
		mesh_reduction_expect_vector_bits(t,
			simulation.collision_child_storage_offset_a(actual, record_index)^,
			simulation.collision_child_storage_offset_a(expected, record_index)^,
		);
		testing.expect_value(t, a.child_a, b.child_a);
		testing.expect_value(t, a.child_b, b.child_b);
		testing.expect_value(t, a.mesh_child_b, b.mesh_child_b);
		testing.expect_value(t, a.contact_start, b.contact_start);
		testing.expect_value(t, a.contact_count, b.contact_count);
		testing.expect_value(t, a.completed, b.completed);
		for contact_index in 0 ..< simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT
		{
			ac := simulation.collision_child_storage_read_contact(actual, record_index, contact_index);
			bc := simulation.collision_child_storage_read_contact(expected, record_index, contact_index);
			mesh_reduction_expect_vector_bits(t, ac.offset, bc.offset);
			testing.expect_value(t, transmute(u32)ac.depth, transmute(u32)bc.depth);
			testing.expect_value(t, ac.feature_id, bc.feature_id);
		}
	}
}

mesh_reduction_expect_manifold_bits :: proc(
	t: ^testing.T, actual, expected: simulation.Nonconvex_Contact_Manifold,
)
{
	mesh_reduction_expect_vector_bits(t, actual.offset_b, expected.offset_b);
	if !testing.expect_value(t, actual.count, expected.count)
	{
		return;
	}
	for contact_index in 0 ..< int(expected.count)
	{
		a := actual.contacts[contact_index];
		b := expected.contacts[contact_index];
		mesh_reduction_expect_vector_bits(t, a.offset, b.offset);
		mesh_reduction_expect_vector_bits(t, a.normal, b.normal);
		testing.expect_value(t, transmute(u32)a.depth, transmute(u32)b.depth);
		testing.expect_value(t, a.feature_id, b.feature_id);
	}
}

@(test)
mesh_reduction_grouped_scan_matches_full_scan :: proc(t: ^testing.T)
{
	triangles := [4]simulation.Triangle{
		{{-4, -4, 0}, {0, 4, 0}, {4, -4, 0}},
		{{-4, -4, -1}, {0, 4, 0}, {4, -4, 1}},
		{},
		{{-4, -4, 10}, {0, 4, 10}, {4, -4, 10}},
	};
	mesh := simulation.Mesh{
		triangles={memory=&triangles[0], length=len(triangles), id=-1}, scale={1, 1, 1},
	};
	keys := [3]i32{min(i32) + 17, -1, 0x60000001};
	bucket := u32(collections.hash_rehash(keys[0])) % 24;
	for key_index in 1 ..< len(keys)
	{
		found := simulation.Reference_State.Missing;
		for attempt in 0 ..< 4096
		{
			candidate := keys[key_index] + i32(attempt);
			if key_index == 1
			{
				candidate = keys[key_index] - i32(attempt);
			}
			if u32(collections.hash_rehash(candidate)) % 24 == bucket
			{
				keys[key_index] = candidate;
				found = .Present;
				break;
			}
		}
		if !testing.expect_value(t, found, simulation.Reference_State.Present)
		{
			return;
		}
	}
	parent_position := math.Vector3{0.25, -0.5, 0.125};
	mesh_pose := simulation.Rigid_Pose{position=parent_position, orientation={0, 0, 0.6, 0.8}};
	reference_memory: Mesh_Reduction_Reference_Storage;
	actual_memory: Mesh_Reduction_Reference_Storage;
	workspace := mesh_reduction_reference_workspace(&actual_memory);
	storage_owners := [2]^Mesh_Reduction_Reference_Storage{&reference_memory, &actual_memory};
	for memory_owner in storage_owners
	{
		for index in 0 ..< len(memory_owner.u16_references)
		{
			memory_owner.u16_references[index] = 0xa55a;
			memory_owner.u32_references[index] = 0xa55aa55a;
		}
	}
	for format in simulation.Collision_Batcher_Child_Storage_Format
	{
		for candidate_format in simulation.Collision_Reduction_Candidate_Format
		{
			// retain the same buffers through every changing-count and failure case
			for fixture_case in Mesh_Reduction_Reference_Case
			{
				initial: [12]simulation.Collision_Child_Manifold_Record;
				count := len(initial);
				for record_index in 0 ..< count
				{
					record := &initial[record_index];
					record.offset_a = {transmute(f32)u32(0x80000000), f32(record_index % 3) * 0.0625, 0};
					record.header = {
						normal={0, 0, -1}, child_a=keys[record_index % len(keys)],
						child_b=i32(0x12340000 + record_index), mesh_child_b=0,
						contact_start=i32(record_index * 4), contact_count=i8(record_index % 4 + 1),
						completed=.Present,
					};
					for contact_index in 0 ..< len(record.contacts)
					{
						record.contacts[contact_index] = {
							offset={f32(contact_index) * 0.125, 0, 0},
							depth=f32(record_index % 3 - 1) * 0.125,
							feature_id=i32(0x12000000 + record_index * 17 + contact_index),
						};
						if record_index % 5 == 0
						{
							record.contacts[contact_index].feature_id |= simulation.MESH_REDUCTION_FACE_COLLISION_FLAG;
						}
					}
					if record_index % 4 == 0
					{
						record.header.contact_count = 0;
					}
				}
				mesh_b: ^simulation.Mesh = &mesh;
				expected_status := simulation.Physics_Status.Ok;
				if fixture_case != .Interleaved_Collisions && fixture_case != .No_Mesh && fixture_case != .Short_Capacity
				{
					count = 3;
					if fixture_case == .Depth_Signs
					{
						count = 6;
					}
					for record_index in 0 ..< count
					{
						initial[record_index].offset_a = {};
						initial[record_index].header.child_a = keys[0];
						initial[record_index].header.contact_count = 0;
						for contact_index in 0 ..< 4
						{
							initial[record_index].contacts[contact_index] = {
								offset={}, depth=0.25, feature_id=i32(record_index * 4 + contact_index + 1),
							};
						}
					}
					initial[0].header.contact_count = 1;
				}
				switch fixture_case
				{
					case .Interleaved_Collisions:
					case .Zero_Contact_Blocker:
						initial[0].header.mesh_child_b = 2;
					case .First_Blocker:
						initial[0].header.mesh_child_b = 3;
						initial[1].header.mesh_child_b = 1;
					case .Unvisited_Invalid:
						initial[1].header.mesh_child_b = -1;
					case .Invalid_First:
						initial[0].contacts[0].feature_id |= simulation.MESH_REDUCTION_FACE_COLLISION_FLAG;
						initial[0].header.child_a = keys[1];
						initial[1].header.contact_count = 1;
						initial[1].header.mesh_child_b = 4;
						expected_status = .Invalid_Argument;
					case .Unrelated_Invalid:
						initial[1].header.child_a = keys[1];
						initial[1].header.mesh_child_b = -1;
					case .Deepest_Tie:
						initial[0].header.contact_count = 2;
						initial[0].contacts[1].offset = {50, 50, 0};
						initial[1].header.mesh_child_b = -1;
					case .Depth_Signs:
						for record_index in 0 ..< 3
						{
							initial[record_index].header.child_a = keys[record_index];
							initial[record_index].header.contact_count = 1;
							initial[record_index].contacts[0].offset = math.quaternion_transform({1, 0, 0.25}, mesh_pose.orientation);
							initial[record_index].contacts[0].depth = f32(1 - record_index) * 0.25;
							initial[record_index + 3].header.child_a = keys[record_index];
							initial[record_index + 3].header.contact_count = 1;
							initial[record_index + 3].header.mesh_child_b = 1;
						}
					case .Face_Flags:
						for record_index in 0 ..< count
						{
							initial[record_index].header.contact_count = i8(record_index + 1);
							initial[record_index].header.mesh_child_b = -1;
							for contact_index in 0 ..< 4
							{
								initial[record_index].contacts[contact_index].feature_id |= simulation.MESH_REDUCTION_FACE_COLLISION_FLAG;
							}
						}
					case .No_Mesh:
						mesh_b = nil;
					case .Empty:
						count = 0;
					case .Single_After_Reuse:
						count = 1;
					case .Short_Capacity:
						expected_status = .Invalid_Argument;
				}
				reference_records, reference_refs := mesh_reduction_reference_storage(&reference_memory, format, candidate_format, count);
				actual_records, actual_refs := mesh_reduction_reference_storage(&actual_memory, format, candidate_format, count);
				if fixture_case == .Short_Capacity
				{
					reference_refs.length -= 1;
					actual_refs.length -= 1;
				}
				guard_index := int(actual_refs.length) + 1;
				for memory_owner in storage_owners
				{
					memory_owner.u16_references[guard_index] = 0xa55a;
					memory_owner.u32_references[guard_index] = 0xa55aa55a;
				}
				mesh_reduction_reference_seed(reference_records, initial[:]);
				mesh_reduction_reference_seed(actual_records, initial[:]);
				reference_status := mesh_reduction_full_scan_reference(reference_records, reference_refs, parent_position, mesh_b, mesh_pose);
				actual_status := simulation.collision_reduction_prepare_records(actual_records, actual_refs, parent_position, mesh_b, mesh_pose, &workspace);
				testing.expect_value(t, reference_status, expected_status);
				testing.expect_value(t, actual_status, reference_status);
				mesh_reduction_expect_record_bits(t, actual_records, reference_records);
				if fixture_case != .Short_Capacity
				{
					for record_index in 0 ..< count
					{
						testing.expect_value(t, simulation.collision_candidate_storage_read(actual_refs, record_index),
							simulation.collision_candidate_storage_read(reference_refs, record_index * simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT));
					}
				}
				#partial switch fixture_case
				{
					case .Zero_Contact_Blocker:
						testing.expect_value(t, simulation.collision_child_storage_header(reference_records, 0).contact_count, i8(0));
					case .First_Blocker:
						testing.expect(t, abs(simulation.collision_child_storage_header(reference_records, 0).normal.x) > 0.01);
					case .Deepest_Tie:
						testing.expect_value(t, simulation.collision_child_storage_header(reference_records, 0).contact_count, i8(2));
					case .Depth_Signs:
						for record_index in 0 ..< 6
						{
							expected_count := i8(1);
							if record_index == 1 || record_index == 2
							{
								expected_count = 0;
							}
							testing.expect_value(t, simulation.collision_child_storage_header(reference_records, record_index).contact_count, expected_count);
						}
					case:
						break;
				}
				expected := simulation.Nonconvex_Contact_Manifold{offset_b={1, -2, 3}};
				if reference_status == .Ok
				{
					// the unchanged final reducer consumes the already prepared reference
					testing.expect_value(t, simulation.collision_reduction_finish_records(
						reference_records, reference_refs, parent_position, nil, {}, nil, &expected,
					), simulation.Physics_Status.Ok);
					actual := simulation.Nonconvex_Contact_Manifold{offset_b=expected.offset_b};
					testing.expect_value(t, simulation.collision_reduction_finish_records(
						actual_records, actual_refs, parent_position, nil, {}, nil, &actual,
					), simulation.Physics_Status.Ok);
					mesh_reduction_expect_manifold_bits(t, actual, expected);
				}
				for flip in simulation.Reference_State
				{
					mesh_reduction_reference_seed(actual_records, initial[:]);
					pairs := [1]simulation.Collision_Batcher_Pair{{pair_id=701, result_state=.Pending}};
					continuations := [1]simulation.Collision_Batcher_Continuation{{
						parent_pair_index=0, child_count=i32(count), offset_b=expected.offset_b,
						parent_position_a=parent_position, mesh_b=mesh_b, mesh_pose_b=mesh_pose, flip=flip,
					}};
					tasks: simulation.Collision_Task_Registry;
					callback := Callback_Context{allowed_child=-1};
					batcher := simulation.Collision_Batcher{
						pairs={memory=&pairs[0], length=1, id=-1}, pair_count=1,
						children=actual_records, child_count=count,
						continuations={memory=&continuations[0], length=1, id=-1}, continuation_count=1,
						candidate_refs=actual_refs, tasks=&tasks, procedures={pair_completed=pair_completed},
						mesh_reduction_sources={memory=&actual_memory.mesh_sources[0], length=12, id=-1},
						mesh_reduction_results={memory=&actual_memory.mesh_results[0], length=12, id=-1},
						mesh_reduction_nodes={memory=&actual_memory.mesh_nodes[0], length=24, id=-1},
						user_context=&callback, state=.Ready,
					};
					flush_status := simulation.collision_batcher_flush(&batcher);
					testing.expect_value(t, flush_status, reference_status);
					mesh_reduction_expect_record_bits(t, actual_records, reference_records);
					if reference_status == .Ok
					{
						testing.expect_value(t, batcher.state, simulation.Collision_Batcher_State.Ready);
						testing.expect_value(t, batcher.pair_count, 0);
						testing.expect_value(t, callback.result_count, 1);
						testing.expect_value(t, callback.pair_ids[0], i32(701));
						testing.expect_value(t, callback.results[0].kind, simulation.Manifold_Kind.Nonconvex);
						delivered := expected;
						if flip == .Present
						{
							delivered = simulation.nonconvex_manifold_flip(delivered);
						}
						mesh_reduction_expect_manifold_bits(t, callback.results[0].nonconvex, delivered);
					}
					else
					{
						testing.expect_value(t, batcher.state, simulation.Collision_Batcher_State.Faulted);
						testing.expect_value(t, pairs[0].result_state, simulation.Collision_Batcher_Result_State.Pending);
						testing.expect_value(t, callback.result_count, 0);
					}
				}
				for memory_owner in storage_owners
				{
					testing.expect_value(t, memory_owner.u16_references[0], u16(0xa55a));
					testing.expect_value(t, memory_owner.u16_references[guard_index], u16(0xa55a));
					testing.expect_value(t, memory_owner.u32_references[0], u32(0xa55aa55a));
					testing.expect_value(t, memory_owner.u32_references[guard_index], u32(0xa55aa55a));
				}
			}
		}
	}
}

@(test)
mesh_reduction_consumes_temporary_face_flags_before_child_feature_composition :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 6, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	tasks: simulation.Collision_Task_Registry;
	testing.expect_value(t, simulation.collision_task_registry_initialize(&tasks), simulation.Physics_Status.Ok);
	sphere := simulation.Sphere{1};
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	triangles := [2]simulation.Triangle{
		{{-2, 0, -2}, {0, 0, 2}, {2, 0, -2}},
		{{2, 0, -2}, {0, 0, 2}, {4, 0, 2}},
	};
	mesh: simulation.Mesh;
	testing.expect_value(t, simulation.mesh_create(
		&mesh, &triangles[0], len(triangles), {1, 1, 1}, &pool,
	), simulation.Physics_Status.Ok);
	mesh_index, mesh_status := simulation.shape_registry_add(&shapes, simulation.MESH_TYPE_ID, &mesh);
	testing.expect_value(t, mesh_status, simulation.Physics_Status.Ok);
	storage_data: [1]simulation.Collision_Batcher_Pair;
	callback := Callback_Context{allowed_child=-1};
	batcher: simulation.Collision_Batcher;
	testing.expect_value(t, simulation.collision_batcher_initialize(
		&batcher, {memory=&storage_data[0], length=1, id=-1}, &shapes, &tasks, {
			pair_completed=pair_completed, child_pair_completed=child_completed, allow_child_pair=allow_child,
		}, &callback, &pool,
	), simulation.Physics_Status.Ok);
	pose_sphere := simulation.rigid_pose_identity();
	pose_sphere.position = {0, -0.5, 0};
	testing.expect_value(t, simulation.collision_batcher_add(
		&batcher, sphere_index, mesh_index, pose_sphere, simulation.rigid_pose_identity(), 0, 88,
	), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.collision_batcher_flush(&batcher), simulation.Physics_Status.Ok);
	testing.expect_value(t, callback.result_count, 1);
	testing.expect_value(t, callback.results[0].kind, simulation.Manifold_Kind.Nonconvex);
	testing.expect(t, callback.results[0].nonconvex.count > 0);
	for contact_index in 0 ..< int(callback.results[0].nonconvex.count)
	{
		testing.expect_value(t,
			callback.results[0].nonconvex.contacts[contact_index].feature_id & simulation.MESH_REDUCTION_FACE_COLLISION_FLAG,
			i32(0),
		);
	}
}

@(test)
mesh_reduction_spatial_prism_preserves_skinny_boundaries_and_failure_order :: proc(t: ^testing.T)
{
	triangles := [4]simulation.Triangle{
		{{0, 0, 0}, {0, 0.001, 0}, {10, 0, 0}},
		{{-4, -4, 0}, {0, 4, 0}, {4, -4, 0}},
		{},
		{{-4, -4, 10}, {0, 4, 10}, {4, -4, 10}},
	};
	mesh := simulation.Mesh{triangles={memory=&triangles[0], length=len(triangles), id=-1}, scale={1, 1, 1}};
	test_triangle, status := simulation.mesh_reduction_test_triangle_create(triangles[0]);
	if !testing.expect_value(t, status, simulation.Physics_Status.Ok)
	{
		return;
	}
	skinny_point := math.Vector3{15, -0.005, 0};
	skinny_normal := math.Vector3{0, -0.70710677, -0.70710677};
	testing.expect_value(t, simulation.mesh_reduction_should_block(test_triangle, skinny_point, skinny_normal), simulation.Reference_State.Present);
	query := simulation.mesh_reduction_spatial_query_create(test_triangle);
	testing.expect_value(t, simulation.mesh_reduction_spatial_outside_prepared(&query, {min=skinny_point, max=skinny_point}), simulation.Reference_State.Missing);
	threshold := test_triangle.distance_threshold;
	points := [12]math.Vector3{
		skinny_point, {0.25, 0, threshold}, {0.25, 0, -threshold},
		{0.25, 0, threshold * 1.0000001}, {0.25, 0, -threshold * 1.0000001},
		{0.25, 0, threshold * 0.9999999}, {0.25, 0, -threshold * 0.9999999},
		{-100, -100, 0}, {100, 100, 100},
		{transmute(f32)u32(0x7fc00000), 0, 0},
		{transmute(f32)u32(0x7f800000), 0, 0}, {-0.0, 0.0, 0.0},
	};
	for format in simulation.Collision_Batcher_Child_Storage_Format
	{
		for candidate_format in simulation.Collision_Reduction_Candidate_Format
		{
			reference_memory, actual_memory: Mesh_Reduction_Reference_Storage;
			workspace := mesh_reduction_reference_workspace(&actual_memory);
			for fixture in 0 ..< 7
			{
				initial: [12]simulation.Collision_Child_Manifold_Record;
				for i in 0 ..< len(initial)
				{
					initial[i].header = {normal=skinny_normal, child_a=i32(i % 2), child_b=i32(100 + i),
						mesh_child_b=0, contact_start=i32(i * 4), contact_count=1, completed=.Present};
					initial[i].contacts[0] = {offset=points[i], depth=0.25, feature_id=i32(i + 1)};
				}
				if fixture == 5
				{
					for i in 0 ..< len(initial)
					{
						initial[i].header.normal = {0, 0, 1};
					}
				}
				if fixture == 6
				{
					for i in 0 ..< len(initial)
					{
						initial[i].header.normal = {0, 0, 0.01};
						if i % 3 == 1
						{
							initial[i].header.normal.z = 0.010000001;
						}
						if i % 3 == 2
						{
							initial[i].header.normal.z = 0.009999999;
						}
					}
					initial[8].header.normal.x = transmute(f32)u32(0x7fc00000);
					initial[9].header.normal.z = transmute(f32)u32(0x7f800000);
					initial[10].header.normal.z = transmute(f32)u32(0xff800000);
				}
				if fixture == 1
				{
					// a late bad ID is hidden from earlier blocked sources, but still
					// reached by the first spatially unrelated source in its group
					initial[10].header.mesh_child_b = -1;
				}
				if fixture == 2
				{
					initial[0].header.mesh_child_b = -1;
					initial[1].contacts[0].feature_id |= simulation.MESH_REDUCTION_FACE_COLLISION_FLAG;
				}
				if fixture == 3
				{
					initial[0].header.mesh_child_b = 2;
					initial[1].header.mesh_child_b = 3;
					initial[8].header.mesh_child_b = 99;
				}
				if fixture == 4
				{
					// tree state is rebuilt from changed geometry and scale
					mesh.scale = {-1, 2, 0.5};
					triangles[1].a.z = 0.125;
				}
				else
				{
					mesh.scale = {1, 1, 1};
					triangles[1].a.z = 0;
				}
				reference_records, reference_refs := mesh_reduction_reference_storage(&reference_memory, format, candidate_format, len(initial));
				actual_records, actual_refs := mesh_reduction_reference_storage(&actual_memory, format, candidate_format, len(initial));
				mesh_reduction_reference_seed(reference_records, initial[:]);
				mesh_reduction_reference_seed(actual_records, initial[:]);
				expected := mesh_reduction_full_scan_reference(reference_records, reference_refs, {}, &mesh, simulation.rigid_pose_identity());
				actual := simulation.collision_reduction_prepare_records(actual_records, actual_refs, {}, &mesh, simulation.rigid_pose_identity(), &workspace);
				testing.expect_value(t, actual, expected);
				mesh_reduction_expect_record_bits(t, actual_records, reference_records);
				for i in 0 ..< len(initial)
				{
					// the frozen full scan stores one flag every four slots
					// grouped and spatial preparation use dense flags[0,R)
					testing.expect_value(t, simulation.collision_candidate_storage_read(actual_refs, i),
						simulation.collision_candidate_storage_read(reference_refs, i * simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT));
				}
			}
		}
	}
}
