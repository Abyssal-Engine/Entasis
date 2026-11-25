package collision_batching_tests

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"
import "core:simd"
import "core:testing"
import simulation "entasis:internal/simulation"

@(test)
subpair_gather_preserves_compound_mesh_payloads_for_all_tail_counts :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	shapes: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&shapes, 16, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&shapes);
	sphere := simulation.Sphere{0.75};
	sphere_index, sphere_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, sphere_status, simulation.Physics_Status.Ok);
	children: [8]simulation.Compound_Child;
	triangles: [8]simulation.Triangle;
	for index in 0 ..< len(children)
	{
		child_sphere := simulation.Sphere{0.25 + f32(index)*0.125};
		child_index, child_status := simulation.shape_registry_add(&shapes, simulation.SPHERE_TYPE_ID, &child_sphere);
		testing.expect_value(t, child_status, simulation.Physics_Status.Ok);
		children[index] = {local_position={f32(index), 0.5, -0.25},
			local_orientation=math.quaternion_identity(), shape_index=child_index};
		x := f32(index);
		triangles[index] = {{x, 0, -1}, {x + 0.5, 1, 0}, {x + 1, 0, 1}};
	}
	compound: simulation.Compound;
	testing.expect_value(t, simulation.compound_create(&compound, &children[0], len(children), &pool), simulation.Physics_Status.Ok);
	defer simulation.compound_dispose(&compound, &pool);
	compound_index, compound_status := simulation.shape_registry_add(&shapes, simulation.COMPOUND_TYPE_ID, &compound);
	testing.expect_value(t, compound_status, simulation.Physics_Status.Ok);
	mesh: simulation.Mesh;
	testing.expect_value(t, simulation.mesh_create(&mesh, &triangles[0], len(triangles), {2, 0.5, 1.5}, &pool), simulation.Physics_Status.Ok);
	defer simulation.mesh_dispose(&mesh, &pool);
	mesh_index, mesh_status := simulation.shape_registry_add(&shapes, simulation.MESH_TYPE_ID, &mesh);
	testing.expect_value(t, mesh_status, simulation.Physics_Status.Ok);

	pairs: [2]simulation.Collision_Batcher_Pair;
	continuations: [2]simulation.Collision_Batcher_Continuation;
	subpairs: [8]simulation.Collision_Batcher_Subpair;
	batcher := simulation.Collision_Batcher{
		pairs={memory=&pairs[0], length=i32(len(pairs)), id=-1}, pair_count=len(pairs),
		continuations={memory=&continuations[0], length=i32(len(continuations)), id=-1},
		continuation_count=len(continuations), shapes=&shapes, subpair_count=len(subpairs),
		children={format=.Split, length=i32(len(subpairs)),
			subpairs={memory=&subpairs[0], length=i32(len(subpairs)), id=-1}},
	};
	batch := simulation.Collision_Task_Batch{count=9};
	batch.pair_indices[0] = -1;
	for index in 0 ..< len(subpairs)
	{
		batch.pair_indices[index + 1] = i32((index*3)%len(subpairs));
	}
	bundle: simulation.Collision_Convex_Wide_Bundle;
	for route in 0 ..< 2
	{
		parent_index := compound_index;
		leaf_type := simulation.SPHERE_TYPE_ID;
		if route == 1
		{
			parent_index = mesh_index;
			leaf_type = simulation.TRIANGLE_TYPE_ID;
		}
		for parent_order in 0 ..< 2
		{
			for pair_index in 0 ..< len(pairs)
			{
				query_pose := simulation.Rigid_Pose{position={-1, f32(pair_index), 0.25}, orientation=math.quaternion_identity()};
				parent_pose := simulation.Rigid_Pose{position={2, -0.5, f32(pair_index)}, orientation={0, 0, 0.6, 0.8}};
				pairs[pair_index].input = {shape_a=sphere_index, shape_b=parent_index,
					pose_a=query_pose, pose_b=parent_pose, speculative_margin=f32(pair_index) + 0.125};
				continuations[pair_index] = {parent_pair_index=i32(pair_index), flip=.Missing};
				if parent_order == 1
				{
					pairs[pair_index].input.shape_a = parent_index;
					pairs[pair_index].input.shape_b = sphere_index;
					pairs[pair_index].input.pose_a = parent_pose;
					pairs[pair_index].input.pose_b = query_pose;
					continuations[pair_index].flip = .Present;
				}
			}
			for task_order in 0 ..< 2
			{
				task := simulation.Collision_Task{shape_type_a=i16(simulation.SPHERE_TYPE_ID), shape_type_b=i16(leaf_type)};
				for index in 0 ..< len(subpairs)
				{
					subpairs[index] = {continuation_index=i32(index%2), source_child_a=0, source_child_b=i32(index)};
					if task_order == 1
					{
						subpairs[index].source_child_a = -2147483648;
					}
				}
				if task_order == 1
				{
					task.shape_type_a, task.shape_type_b = task.shape_type_b, task.shape_type_a;
				}
				for remaining in 0 ..< wide.PRODUCTION_LANE_COUNT
				{
					count := wide.PRODUCTION_LANE_COUNT - remaining;
					testing.expect_value(t, simulation.collision_batcher_gather_subpair_bundle(
						&batcher, &task, &batch, 1, count, &bundle), simulation.Physics_Status.Ok);
					testing.expect_value(t, bundle.count, count);
					for lane in 0 ..< wide.PRODUCTION_LANE_COUNT
					{
						subpair_index := batch.pair_indices[1 + min(lane, count - 1)];
						pair_index := int(subpair_index%2);
						query_pose := pairs[pair_index].input.pose_a;
						parent_pose := pairs[pair_index].input.pose_b;
						if parent_order == 1
						{
							query_pose, parent_pose = parent_pose, query_pose;
						}
						child_pose := simulation.rigid_pose_concatenate(
							{position=children[subpair_index].local_position, orientation=children[subpair_index].local_orientation}, parent_pose);
						expected_triangle: simulation.Triangle;
						if route == 1
						{
							triangle, pose, status := simulation.collision_mesh_child(&mesh, int(subpair_index), parent_pose);
							testing.expect_value(t, status, simulation.Physics_Status.Ok);
							expected_triangle, child_pose = triangle, pose;
						}
						pose_a, pose_b := query_pose, child_pose;
						flip := i32(0);
						if task_order == 1
						{
							pose_a, pose_b = pose_b, pose_a;
							flip = -1;
						}
						testing.expect_value(t, bundle.pair_indices[lane], subpair_index);
						testing.expect_value(t, simd.extract(bundle.flip_mask, lane), flip);
						testing.expect_value(t, simd.extract(bundle.speculative_margin, lane), f32(pair_index) + 0.125);
						testing.expect_value(t, wide.vector3_wide_read_slot(bundle.offset_b, lane), math.vector3_subtract(pose_b.position, pose_a.position));
						testing.expect_value(t, wide.quaternion_wide_read_slot(bundle.orientation_a, lane), pose_a.orientation);
						testing.expect_value(t, wide.quaternion_wide_read_slot(bundle.orientation_b, lane), pose_b.orientation);
						query_payload, child_payload := &bundle.a, &bundle.b;
						if task_order == 1
						{
							query_payload, child_payload = child_payload, query_payload;
						}
						testing.expect_value(t, simd.extract(query_payload.sphere.radius, lane), sphere.radius);
						if route == 0
						{
							testing.expect_value(t, simd.extract(child_payload.sphere.radius, lane), 0.25 + f32(subpair_index)*0.125);
						}
						else
						{
							testing.expect_value(t, wide.vector3_wide_read_slot(child_payload.triangle.a, lane), expected_triangle.a);
							testing.expect_value(t, wide.vector3_wide_read_slot(child_payload.triangle.b, lane), expected_triangle.b);
							testing.expect_value(t, wide.vector3_wide_read_slot(child_payload.triangle.c, lane), expected_triangle.c);
						}
					}
				}
				testing.expect_value(t, simulation.collision_batcher_gather_subpair_bundle(&batcher, &task, &batch, 1, 0, &bundle), simulation.Physics_Status.Invalid_Argument);
				testing.expect_value(t, simulation.collision_batcher_gather_subpair_bundle(&batcher, &task, &batch, 1, 9, &bundle), simulation.Physics_Status.Invalid_Argument);
				testing.expect_value(t, simulation.collision_batcher_gather_subpair_bundle(&batcher, &task, &batch, 0, 1, &bundle), simulation.Physics_Status.Invalid_Description);
				subpairs[0].continuation_index = 2;
				testing.expect_value(t, simulation.collision_batcher_gather_subpair_bundle(&batcher, &task, &batch, 1, 1, &bundle), simulation.Physics_Status.Invalid_Description);
			}
		}
	}
}

@(test)
convex_gather_preserves_payloads_for_all_tail_counts :: proc(t: ^testing.T)
{
	pairs: [16]simulation.Collision_Batcher_Pair;
	capsules: [16]simulation.Capsule;
	boxes: [16]simulation.Box;
	batch: simulation.Collision_Task_Batch = {count=len(pairs)};
	batcher: simulation.Collision_Batcher = {
		pairs={memory=&pairs[0], length=len(pairs), id=-1}, pair_count=len(pairs),
	};
	task: simulation.Collision_Task = {shape_type_a=simulation.CAPSULE_TYPE_ID, shape_type_b=simulation.BOX_TYPE_ID};
	orders: [2]simulation.Collision_Task_Route_Order = {.Expected, .Flipped};
	for order in orders
	{
		for index in 0 ..< len(pairs)
		{
			capsules[index] = {radius=0.125 + f32(index) * 0.0625, half_length=0.5 + f32(index) * 0.125};
			boxes[index] = {half_width=0.25, half_height=0.5 + f32(index) * 0.0625, half_length=0.75};
			input: ^simulation.Collision_Batcher_Input = &pairs[index].input;
			input^ = {
				shape_data_a=&capsules[index], shape_data_b=&boxes[index], order=order,
				pose_a={position={0, f32(index) * 0.125, -f32(index)}, orientation={0, 0, 0.6, 0.8}},
				pose_b={position={f32(index) + 0.5, 0, f32(index) * 0.25}, orientation={0, 0, -0.8, 0.6}},
				speculative_margin=0 if index % 2 == 0 else f32(index) * 0.0625,
			};
			if order == .Flipped
			{
				input.shape_data_a, input.shape_data_b = input.shape_data_b, input.shape_data_a;
			}
			batch.pair_indices[index] = i32((index * 5 + 3) % len(pairs));
		}
		starts: [2]int = {0, 3};
		for start in starts
		{
			for count in 1 ..= wide.PRODUCTION_LANE_COUNT
			{
				bundle: simulation.Collision_Convex_Wide_Bundle;
				testing.expect_value(t, simulation.collision_batcher_gather_convex_bundle(
					&batcher, &task, &batch, start, count, &bundle,
				), simulation.Physics_Status.Ok);
				testing.expect_value(t, bundle.count, count);
				for lane in 0 ..< count
				{
					pair_index: i32 = batch.pair_indices[start + lane];
					input: ^simulation.Collision_Batcher_Input = &pairs[pair_index].input;
					pose_a, pose_b: simulation.Rigid_Pose = input.pose_a, input.pose_b;
					flip: i32;
					if order == .Flipped
					{
						pose_a, pose_b = pose_b, pose_a;
						flip = -1;
					}
					testing.expect_value(t, simd.extract(bundle.flip_mask, lane), flip);
					testing.expect_value(t, bundle.pair_indices[lane], pair_index);
					testing.expect_value(t, bundle.shape_a[lane], rawptr(&capsules[pair_index]));
					testing.expect_value(t, bundle.shape_b[lane], rawptr(&boxes[pair_index]));
					testing.expect_value(t, simd.extract(bundle.a.capsule.radius, lane), capsules[pair_index].radius);
					testing.expect_value(t, simd.extract(bundle.a.capsule.half_length, lane), capsules[pair_index].half_length);
					testing.expect_value(t, simd.extract(bundle.b.box.half_width, lane), boxes[pair_index].half_width);
					testing.expect_value(t, simd.extract(bundle.b.box.half_height, lane), boxes[pair_index].half_height);
					testing.expect_value(t, simd.extract(bundle.b.box.half_length, lane), boxes[pair_index].half_length);
					expected: [12]f32 = {
						pose_b.position.x - pose_a.position.x, pose_b.position.y - pose_a.position.y, pose_b.position.z - pose_a.position.z,
						pose_a.orientation.x, pose_a.orientation.y, pose_a.orientation.z, pose_a.orientation.w,
						pose_b.orientation.x, pose_b.orientation.y, pose_b.orientation.z, pose_b.orientation.w,
						input.speculative_margin,
					};
					actual: [12]f32 = {
						simd.extract(bundle.offset_b.x, lane), simd.extract(bundle.offset_b.y, lane), simd.extract(bundle.offset_b.z, lane),
						simd.extract(bundle.orientation_a.x, lane), simd.extract(bundle.orientation_a.y, lane), simd.extract(bundle.orientation_a.z, lane), simd.extract(bundle.orientation_a.w, lane),
						simd.extract(bundle.orientation_b.x, lane), simd.extract(bundle.orientation_b.y, lane), simd.extract(bundle.orientation_b.z, lane), simd.extract(bundle.orientation_b.w, lane),
						simd.extract(bundle.speculative_margin, lane),
					};
					for field in 0 ..< len(expected)
					{
						testing.expect_value(t, actual[field], expected[field]);
					}
				}
			}
		}
	}
}
