package cooking_tests

import wide "entasis:internal/wide"

import "base:intrinsics"
import "core:slice"
import "core:simd"
import "core:testing"
import cooking "entasis:cooking"
import simulation "entasis:internal/simulation"

// the former comparison-sort policy is an independent ordering oracle, not a
// second runtime implementation. equal-key records may appear in either order
clip_topology_reference_order :: proc (
	a, b: cooking.Convex_Clip_Edge,
) -> slice.Ordering
{
	if a.a < b.a
	{
		return .Less;
	}
	if a.a > b.a
	{
		return .Greater;
	}
	if a.b < b.b
	{
		return .Less;
	}
	if a.b > b.b
	{
		return .Greater;
	}
	return .Equal;
}

@(test)
convex_clip_edge_sort_matches_reference_and_preserves_records :: proc (t: ^testing.T)
{
	counts: [28]int = {0, 1, 2, 3, 4, 5, 7, 8, 9, 11, 12, 23, 24, 25, 47, 48, 49, 63, 64, 65, 127, 128, 129, 257, 1023, 4096, 4097, 65537};
	cases: int = 0;
	for count in counts
	{
		original: []cooking.Convex_Clip_Edge = make([]cooking.Convex_Clip_Edge, count);
		guarded: []cooking.Convex_Clip_Edge = make([]cooking.Convex_Clip_Edge, count + 2);
		reference: []cooking.Convex_Clip_Edge = make([]cooking.Convex_Clip_Edge, count);
		seen: []u8 = make([]u8, count);
		for pattern: int = 0; pattern < 8; pattern += 1
		{
			state: u32 = 0x92A39D7B;
			for index: int = 0; index < count; index += 1
			{
				state = state * 1664525 + 1013904223;
				a: i32;
				b: i32;
				switch pattern
				{
					case 0:
						a = i32(index);
						b = a + 1;
					case 1:
						a = i32(count - index);
						b = a + 1;
					case 2:
						a = 0;
						b = i32(count - index);
					case 3:
						a = i32(state & 0x3fffffff);
						b = a + 1;
					case 4:
						a = max(i32) - i32(state & 255);
						b = max(i32);
					case 5:
						a = 65536;
						b = 65543;
					case 6:
						a = i32(min(index, count - index));
						b = a + 1;
					case 7:
						a = i32(index / 2);
						if (index & 1) != 0
						{
							a = i32(count - index / 2);
						}
						b = a + 1;
				}
				original[index] = {a=a, b=b, forward=i32(index), reverse=~i32(index)};
				seen[index] = 0;
			}
			guard: cooking.Convex_Clip_Edge = {a=-173, b=-271, forward=-419, reverse=-613};
			guarded[0] = guard;
			guarded[count + 1] = guard;
			records: []cooking.Convex_Clip_Edge = guarded[1:count + 1];
			intrinsics.mem_copy_non_overlapping(raw_data(records), raw_data(original), len(original) * size_of((original)[0]));
			intrinsics.mem_copy_non_overlapping(raw_data(reference), raw_data(original), len(original) * size_of((original)[0]));
			slice.sort_by_cmp(reference, clip_topology_reference_order);
			cooking.convex_clip_edges_sort(records);
			for index: int = 0; index < count; index += 1
			{
				actual: cooking.Convex_Clip_Edge = records[index];
				if !testing.expect_value(t, actual.a, reference[index].a) ||
					!testing.expect_value(t, actual.b, reference[index].b) ||
					!testing.expect(t, actual.forward >= 0 && int(actual.forward) < count)
				{
					break;
				}
				identity: int = int(actual.forward);
				if !testing.expect_value(t, actual, original[identity]) ||
					!testing.expect_value(t, seen[identity], u8(0))
				{
					break;
				}
				seen[identity] = 1;
			}
			for value in seen
			{
				if !testing.expect_value(t, value, u8(1))
				{
					break;
				}
			}
			testing.expect_value(t, guarded[0], guard);
			testing.expect_value(t, guarded[count + 1], guard);
			cases += 1;
		}
		delete(seen);
		delete(reference);
		delete(guarded);
		delete(original);
	}
	testing.expect_value(t, cases, 224);
}

// reordering faces, rotating their rings and permuting source IDs changes every
// incidence address without changing the closed box. compare the published edge
// table and face-to-edge map against the previous sort-and-pair algorithm
@(test)
convex_clip_topology_permutations_match_canonical_reference :: proc (t: ^testing.T)
{
	cases: int = 0;
	for permutation: int = 0; permutation < 384; permutation += 1
	{
		box: Clip_Test_Box;
		clip_test_box_init(&box);
		original_indices: [24]i32 = box.indices;
		state: u32 = 0x7534A97D + u32(permutation);
		face_order: [6]int = {0, 1, 2, 3, 4, 5};
		vertex_order: [8]i32 = {0, 1, 2, 3, 4, 5, 6, 7};
		for index: int = 5; index > 0; index -= 1
		{
			state = state * 1664525 + 1013904223;
			other: int = int(state % u32(index + 1));
			face_order[index], face_order[other] = face_order[other], face_order[index];
		}
		for index: int = 7; index > 0; index -= 1
		{
			state = state * 1664525 + 1013904223;
			other: int = int(state % u32(index + 1));
			vertex_order[index], vertex_order[other] = vertex_order[other], vertex_order[index];
		}
		reference: [24]cooking.Convex_Clip_Edge;
		for face: int = 0; face < 6; face += 1
		{
			for vertex: int = 0; vertex < 4; vertex += 1
			{
				box.indices[face * 4 + vertex] = vertex_order[int(original_indices[face_order[face] * 4 + ((vertex + permutation + face) & 3)])];
			}
			for vertex: int = 0; vertex < 4; vertex += 1
			{
				slot: int = face * 4 + vertex;
				a: i32 = box.indices[slot];
				b: i32 = box.indices[face * 4 + ((vertex + 1) & 3)];
				reference[slot] = {a=min(a, b), b=max(a, b), forward=i32(slot), reverse=-1};
				if a > b
				{
					reference[slot].forward = -1;
					reference[slot].reverse = i32(slot);
				}
			}
		}
		// the topology boundary validates connectivity and finite distinct
		// endpoints, not hull convexity. move positions with their vertex IDs
		original_points: wide.Vector3_Wide = box.points[0];
		original_planes: simulation.Hull_Bounding_Plane_Bundle = box.planes[0];
		for index: int = 0; index < 8; index += 1
		{
			wide.vector3_wide_write_slot(&box.points[0], int(vertex_order[index]), wide.vector3_wide_read_slot(original_points, index));
		}
		for face: int = 0; face < 6; face += 1
		{
			wide.vector3_wide_write_slot(&box.planes[0].normal, face, wide.vector3_wide_read_slot(original_planes.normal, face_order[face]));
			box.planes[0].offset = simd.replace(box.planes[0].offset, face, simd.extract(original_planes.offset, face_order[face]));
		}
		slice.sort_by_cmp(reference[:], clip_topology_reference_order);
		backing: [62]u64;
		backing[0] = 0x789ABCDE;
		backing[61] = 0x12345678;
		topology: cooking.Convex_Clip_Topology;
		status: cooking.Convex_Clip_Status;
		topology, status = cooking.convex_clip_topology_prepare(&box.hull, backing[1:61]);
		if !testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok)
		{
			continue;
		}
		for index: int = 0; index < 12; index += 1
		{
			a: cooking.Convex_Clip_Edge = reference[index * 2];
			b: cooking.Convex_Clip_Edge = reference[index * 2 + 1];
			expected: cooking.Convex_Clip_Edge = {a=a.a, b=a.b, forward=max(a.forward, b.forward), reverse=max(a.reverse, b.reverse)};
			testing.expect_value(t, topology.edges[index], expected);
			testing.expect_value(t, topology.face_edges[int(expected.forward)], i32(index));
			testing.expect_value(t, topology.face_edges[int(expected.reverse)], i32(index));
		}
		testing.expect_value(t, backing[0], u64(0x789ABCDE));
		testing.expect_value(t, backing[61], u64(0x12345678));
		cases += 1;
	}
	testing.expect_value(t, cases, 384);
}

@(test)
convex_clip_sorted_nonmanifold_incidence_groups_reject_and_retry :: proc (t: ^testing.T)
{
	box: Clip_Test_Box;
	clip_test_box_init(&box);
	original_indices: [24]i32 = box.indices;
	backing: [60]u64;
	for pattern: int = 0; pattern < 4; pattern += 1
	{
		box.indices = original_indices;
		switch pattern
		{
			case 0:
				// reverse one face: its shared edges have equal winding
				for index: int = 0; index < 4; index += 1
				{
					box.indices[index] = original_indices[3 - index];
				}
			case 1:
				// two identical face rings duplicate directed incidences
				intrinsics.mem_copy_non_overlapping(raw_data(box.indices[4:8]), raw_data(original_indices[:4]), len(original_indices[:4]) * size_of((original_indices[:4])[0]));
			case 2:
				// four incidences per edge in one ring, with both directions
				for face: int = 0; face < 4; face += 1
				{
					for index: int = 0; index < 4; index += 1
					{
						source: int = index;
						if (face & 1) != 0
						{
							source = 3 - index;
						}
						box.indices[face * 4 + index] = original_indices[source];
					}
				}
			case 3:
				// six incidences per edge, all faces sharing that ring
				for face: int = 0; face < 6; face += 1
				{
					for index: int = 0; index < 4; index += 1
					{
						source: int = index;
						if (face & 1) != 0
						{
							source = 3 - index;
						}
						box.indices[face * 4 + index] = original_indices[source];
					}
				}
		}
		topology: cooking.Convex_Clip_Topology;
		status: cooking.Convex_Clip_Status;
		topology, status = cooking.convex_clip_topology_prepare(&box.hull, backing[:]);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Invalid_Hull);
		testing.expect_value(t, topology.source, (^simulation.Convex_Hull)(nil));
		testing.expect_value(t, len(topology.edges), 0);
		testing.expect_value(t, len(topology.face_edges), 0);
		box.indices = original_indices;
		topology, status = cooking.convex_clip_topology_prepare(&box.hull, backing[:]);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Ok);
		testing.expect_value(t, len(topology.edges), 12);
	}
}
