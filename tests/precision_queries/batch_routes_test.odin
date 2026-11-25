package precision_queries_tests

import math "entasis:math"

import "core:testing"
import physics "entasis:physics"

// one query for each spatial route, with nonzero output offsets and guard slots
batch_spatial_inputs :: proc "contextless" (shape: physics.Shape_Handle, origin: physics.Global_Position) -> [9]physics.Global_Query
{
	ray: physics.Global_Ray_Query = {
		segment={start={origin.x, origin.y + 3, origin.z}, end={origin.x, origin.y - 3, origin.z}},
		output={1, 14},
	};
	sweep: physics.Global_Sweep_Query = {
		shape=shape, pose={position=ray.segment.start, orientation=math.quaternion_identity()},
		velocity={linear={0, -6, 0}}, maximum_t=1, output={1, 14},
	};
	overlap: physics.Global_Overlap_Query = {
		shape=shape, pose={position=origin, orientation=math.quaternion_identity()}, output={1, 14},
	};
	volume: physics.Global_Volume_Query = {
		bounds={min={origin.x - 2, origin.y - 2, origin.z - 2}, max={origin.x + 2, origin.y + 2, origin.z + 2}},
		output={1, 14},
	};
	return {
		{kind=.Ray_Any, ray_data=ray}, {kind=.Ray_Closest, ray_data=ray}, {kind=.Ray_All, ray_data=ray},
		{kind=.Sweep_Any, sweep_data=sweep}, {kind=.Sweep_Closest, sweep_data=sweep}, {kind=.Sweep_All, sweep_data=sweep},
		{kind=.Overlap_Any, overlap_data=overlap}, {kind=.Overlap_All, overlap_data=overlap}, {kind=.Volume_All, volume_data=volume},
	};
}

@(test)
global_spatial_batch_all_modes_match_single_queries_across_shapes :: proc(t: ^testing.T)
{
	for kind in Shape_Kind
	{
		scene: Scene;
		scene_initialize(t, &scene);
		target: physics.Shape_Handle = add_shape(t, &scene, kind);
		probe: physics.Shape_Handle = add_shape(t, &scene, .Sphere);
		origin: physics.Global_Position = {1e9 + 0.125, -1e9 + 0.25, 1e9 - 0.375};
		_ = add_static(t, &scene, target, origin);
		queries: [9]physics.Global_Query = batch_spatial_inputs(probe, origin);
		results: [10]physics.Global_Query_Result;
		results[9].count = 99;
		stack: [128]i32;
		rays, expected_rays: [16]physics.Global_Ray_Hit;
		sweeps, expected_sweeps: [16]physics.Global_Sweep_Hit;
		overlaps, expected_overlaps: [16]physics.Overlap_Hit;
		volumes, expected_volumes: [16]physics.Volume_Hit;
		rays[0].child_index = 91;
		rays[15].child_index = 92;
		scratch: physics.Global_Query_Scratch = {rays[:], sweeps[:], overlaps[:], volumes[:], stack[:]};
		batch_status: physics.Status = physics.query_batch_global_with_context(&scene.query, queries[:], results[:], scratch);
		first: physics.Status = .Ok;
		for &query, index in queries
		{
			result: ^physics.Global_Query_Result = &results[index];
			status: physics.Status;
			count: int;
			switch query.kind
			{
			case .Ray_Any:
				state: physics.Query_Hit_State;
				state, status = physics.ray_cast_global_any_with_context(&scene.query, query.ray_data.segment, stack[:]);
				count = 1 if state == .Hit else 0;
			case .Ray_Closest:
				hit: physics.Global_Ray_Hit;
				hit, status = physics.ray_cast_global_closest_with_context(&scene.query, query.ray_data.segment, stack[:]);
				count = 1 if status == .Ok else 0;
				testing.expect_value(t, result.ray_hit, hit);
			case .Ray_All:
				count, status = physics.ray_cast_global_all_with_context(&scene.query, query.ray_data.segment, expected_rays[:], stack[:]);
				for i in 0 ..< count
				{
					testing.expect_value(t, rays[i + 1], expected_rays[i]);
				}
			case .Sweep_Any:
				state: physics.Query_Hit_State;
				state, status = physics.sweep_global_any_with_context(&scene.query, probe, query.sweep_data.pose, query.sweep_data.velocity, 1, stack[:]);
				count = 1 if state == .Hit else 0;
			case .Sweep_Closest:
				hit: physics.Global_Sweep_Hit;
				hit, status = physics.sweep_global_closest_with_context(&scene.query, probe, query.sweep_data.pose, query.sweep_data.velocity, 1, stack[:]);
				count = 1 if status == .Ok else 0;
				testing.expect_value(t, result.sweep_hit, hit);
			case .Sweep_All:
				count, status = physics.sweep_global_all_with_context(&scene.query, probe, query.sweep_data.pose, query.sweep_data.velocity, 1, expected_sweeps[:], stack[:]);
				for i in 0 ..< count
				{
					testing.expect_value(t, sweeps[i + 1], expected_sweeps[i]);
				}
			case .Overlap_Any:
				state: physics.Overlap_State;
				state, status = physics.overlap_global_any_with_context(&scene.query, probe, query.overlap_data.pose, stack[:]);
				count = 1 if state == .Intersecting else 0;
			case .Overlap_All:
				count, status = physics.overlap_global_all_with_context(&scene.query, probe, query.overlap_data.pose, expected_overlaps[:], stack[:]);
				for i in 0 ..< count
				{
					testing.expect_value(t, overlaps[i + 1], expected_overlaps[i]);
				}
			case .Volume_All:
				count, status = physics.volume_global_all_with_context(&scene.query, query.volume_data.bounds, expected_volumes[:], stack[:]);
				for i in 0 ..< count
				{
					testing.expect_value(t, volumes[i + 1], expected_volumes[i]);
				}
			}
			testing.expect_value(t, result.status, status);
			testing.expect_value(t, result.count, i32(count));
			testing.expect_value(t, result.hit, physics.Query_Hit_State.Hit if count > 0 else physics.Query_Hit_State.Miss);
			if first == .Ok && status != .Ok
			{
				first = status;
			}
		}
		testing.expect_value(t, batch_status, first);
		testing.expect_value(t, results[9].count, i32(99));
		testing.expect_value(t, rays[0].child_index, i32(91));
		testing.expect_value(t, rays[15].child_index, i32(92));
		scene_dispose(t, &scene);
	}
}

@(test)
global_spatial_batch_preserves_millimeter_distinctions_and_indices :: proc(t: ^testing.T)
{
	for origin in ([4]f64{0, 1e3, 1e6, 1e9})
	{
		scene: Scene;
		scene_initialize(t, &scene);
		shape: physics.Shape_Handle = add_shape(t, &scene, .Box);
		center: physics.Global_Position = {origin + 0.125, -origin + 0.25, origin - 0.375};
		_ = add_body(t, &scene, shape, center);
		for axis in 0 ..< 3
		{
			for sign in ([2]f64{-1, 1})
			{
				queries: [257]physics.Global_Query;
				results: [258]physics.Global_Query_Result;
				results[257].count = 456;
				stack: [128]i32;
				for &query, index in queries
				{
					start: [3]f64 = {center.x, center.y, center.z};
					end: [3]f64 = start;
					start[axis] -= 2 * sign;
					end[axis] += 2 * sign;
					start[(axis + 1) % 3] += 0.498 if index % 2 == 0 else 0.502;
					end[(axis + 1) % 3] = start[(axis + 1) % 3];
					query = {kind=.Ray_Closest, ray_data={segment={start={start[0], start[1], start[2]}, end={end[0], end[1], end[2]}}}};
				}
				testing.expect_value(t, physics.query_batch_global_with_context(&scene.query, queries[:], results[:], {traversal_stack=stack[:]}), physics.Status.Not_Found);
				for &result, index in results[:257]
				{
					if index % 2 == 0
					{
						testing.expect_value(t, result.status, physics.Status.Ok);
						testing.expect_value(t, result.count, i32(1));
						testing.expect_value(t, result.hit, physics.Query_Hit_State.Hit);
						testing.expect(t, abs(result.ray_hit.t - 0.375) < 1e-6);
					}
					else
					{
						testing.expect_value(t, result.status, physics.Status.Not_Found);
						testing.expect_value(t, result.count, i32(0));
						testing.expect_value(t, result.hit, physics.Query_Hit_State.Miss);
						testing.expect_value(t, result.ray_hit.child_index, i32(-1));
					}
				}
				testing.expect_value(t, results[257].count, i32(456));
			}
		}
		scene_dispose(t, &scene);
	}
}
