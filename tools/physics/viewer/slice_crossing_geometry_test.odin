#+test
package physics_viewer

import "core:testing"
import rl "vendor:raylib"
import physics "entasis:physics"
import entasis_math "entasis:math"
import slice_lab "entasis_examples:showcases/destruction_slice"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"

slice_crossing_test_mesh :: proc(triangles: [][3][2]f32, vertices: []mesh_cut.Vertex,
	indices: []u32) -> slice_lab.Fracture_Node
{
	for triangle, triangle_index in triangles
	{
		for point, corner in triangle
		{
			index: int = triangle_index*3+corner;
			vertices[index].position = {point.x, -point.y, 1};
			indices[index] = u32(index);
		}
	}
	return {geometry=.Mesh, visual={vertices=vertices, exterior=indices}};
}

@(test)
slice_crossing_accepts_mesh_seams_and_rejects_tangencies :: proc(t: ^testing.T)
{
	work: slice_lab.Slice_Crossing_Workspace;
	defer slice_lab.slice_crossing_workspace_destroy(&work);
	triangles: [2][3][2]f32 = {{{0, 0}, {1, 0}, {1, 1}}, {{0, 0}, {1, 1}, {0, 1}}};
	vertices: [6]mesh_cut.Vertex;
	indices: [6]u32;
	node: slice_lab.Fracture_Node = slice_crossing_test_mesh(triangles[:], vertices[:], indices[:]);
	pose: physics.Rigid_Pose = {orientation={w=1}};
	projection: slice_lab.Slice_Crossing_Projection = {
		right={1, 0, 0}, up={0, 1, 0}, forward={0, 0, 1}, focal=1, near=0.1};
	strokes: [4][2][2]f32 = {
		{{-1, -1}, {2, 2}},
		{{2, 2}, {-1, -1}},
		{{-1, 0}, {2, 0}},
		{{-1, 1}, {1, -1}},
	};
	for stroke, index in strokes
	{
		status: slice_lab.Stroke_Status = slice_lab.slice_crossing_intervals(&node, pose, &projection, stroke[0], stroke[1], &work);
		if !testing.expect_value(t, status, slice_lab.Stroke_Status.Ok)
		{
			return;
		}
		if index < 2
		{
			if testing.expect_value(t, len(work.intervals), 1)
			{
				testing.expect(t, abs(work.intervals[0].enter-1.0/3) < 1e-14);
				testing.expect(t, abs(work.intervals[0].exit-2.0/3) < 1e-14);
			}
		}
		else
		{
			testing.expect_value(t, len(work.intervals), 0);
		}
	}
	for point, index in ([3][2]f32{{0.5, 0.5}, {0, 0}, {1.5, 0.5}})
	{
		status: slice_lab.Stroke_Status = slice_lab.slice_crossing_intervals(&node, pose, &projection, point, point, &work);
		testing.expect_value(t, status, slice_lab.Stroke_Status.Ok);
		testing.expect_value(t, len(work.intervals), 1 if index < 2 else 0);
		if len(work.intervals) != 0
		{
			testing.expect_value(t, work.intervals[0], slice_lab.Slice_Crossing_Interval{0, 1});
		}
	}
}

@(test)
slice_crossing_retains_silhouette_gaps_and_off_center_intersections :: proc(t: ^testing.T)
{
	work: slice_lab.Slice_Crossing_Workspace;
	defer slice_lab.slice_crossing_workspace_destroy(&work);
	// a U-shaped silhouette has two separate crossings above its connecting base
	triangles: [6][3][2]f32 = {
		{{-3, -2}, {-1, -2}, {-1, 2}}, {{-3, -2}, {-1, 2}, {-3, 2}},
		{{1, -2}, {3, -2}, {3, 2}}, {{1, -2}, {3, 2}, {1, 2}},
		{{-1, -2}, {1, -2}, {1, -1}}, {{-1, -2}, {1, -1}, {-1, -1}},
	};
	vertices: [18]mesh_cut.Vertex;
	indices: [18]u32;
	node: slice_lab.Fracture_Node = slice_crossing_test_mesh(triangles[:], vertices[:], indices[:]);
	pose: physics.Rigid_Pose = {orientation={w=1}};
	projection: slice_lab.Slice_Crossing_Projection = {
		right={1, 0, 0}, up={0, 1, 0}, forward={0, 0, 1}, focal=1, near=0.1};
	for height in ([3]f32{0, 1.75, -1.5})
	{
		status: slice_lab.Stroke_Status = slice_lab.slice_crossing_intervals(&node, pose, &projection, {-4, height}, {4, height}, &work);
		if !testing.expect_value(t, status, slice_lab.Stroke_Status.Ok)
		{
			return;
		}
		if height > -1
		{
			if testing.expect_value(t, len(work.intervals), 2)
			{
				testing.expect_value(t, work.intervals[0], slice_lab.Slice_Crossing_Interval{0.125, 0.375});
				testing.expect_value(t, work.intervals[1], slice_lab.Slice_Crossing_Interval{0.625, 0.875});
			}
		}
		else if testing.expect_value(t, len(work.intervals), 1)
		{
			testing.expect_value(t, work.intervals[0], slice_lab.Slice_Crossing_Interval{0.125, 0.875});
		}
	}
	// these samples start or end inside the left arm
	for stroke, index in ([2][2][2]f32{{{-4, 0}, {-2, 0}}, {{-2, 0}, {0, 0}}})
	{
		status: slice_lab.Stroke_Status = slice_lab.slice_crossing_intervals(&node, pose, &projection, stroke[0], stroke[1], &work);
		if testing.expect_value(t, status, slice_lab.Stroke_Status.Ok) && testing.expect_value(t, len(work.intervals), 1)
		{
			expected: slice_lab.Slice_Crossing_Interval = {0.5, 1} if index == 0 else {0, 0.5};
			testing.expect_value(t, work.intervals[0], expected);
		}
	}
	// a complete earlier component cannot replace a traversal witnessed on a later segment
	rays: [5]physics.Vector3;
	for x, index in ([5]f32{-4, -2, 0, 2, 4})
	{
		rays[index] = entasis_math.vector3_normalize({x, 0, 1});
	}
	for minimum: int = 0; minimum+1 < len(rays); minimum += 1
	{
		interval: slice_lab.Slice_Crossing_Path_Interval;
		status: slice_lab.Stroke_Status;
		interval, status = slice_lab.slice_crossing_clip_path(&node, pose, &projection, rays[:], minimum, &work);
		if !testing.expect_value(t, status, slice_lab.Stroke_Status.Ok)
		{
			return;
		}
		first: int = 0 if minimum < 2 else 2;
		testing.expect_value(t, interval.first, first);
		testing.expect_value(t, interval.last, first+2);
		testing.expect(t, abs(interval.start.x-(-3+2*f64(first))) < 1e-6);
		testing.expect(t, abs(interval.end.x-(-1+2*f64(first))) < 1e-6);
		testing.expect(t, abs(interval.start.y)+abs(interval.end.y) < 1e-6);
		testing.expect(t, abs(interval.completion-0.5) < 1e-6);
	}
	earlier_only: [4]physics.Vector3 = {rays[0], rays[1], rays[2], entasis_math.vector3_normalize({0.5, 0, 1})};
	status: slice_lab.Stroke_Status;
	_, status = slice_lab.slice_crossing_clip_path(&node, pose, &projection, earlier_only[:], 2, &work);
	testing.expect_value(t, status, slice_lab.Stroke_Status.No_Crossing);
}

@(test)
slice_crossing_projects_rotated_original_mesh_and_recuts :: proc(t: ^testing.T)
{
	work: slice_lab.Slice_Crossing_Workspace;
	defer slice_lab.slice_crossing_workspace_destroy(&work);
	center: [3]f32 = {3, 4, 5};
	vertices: [4]mesh_cut.Vertex;
	for point, index in ([4][3]f32{{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}})
	{
		vertices[index].position = center+point;
	}
	exterior: [3]u32 = {0, 1, 2};
	interior: [3]u32 = {0, 2, 3};
	node: slice_lab.Fracture_Node = {root=1, geometry=.Mesh, root_offset={center.x, center.y, center.z},
		visual={vertices=vertices[:], exterior=exterior[:], interior=interior[:]}};
	pose: physics.Rigid_Pose = {position={3, 2, 1}, orientation=entasis_math.quaternion_from_axis_angle({0, 0, 1}, 0.35)};
	camera: rl.Camera3D = {position={8, 7, -12}, target={3, 2, 1}, up={0, 1, 0}, fovy=45};
	bounds: rl.Rectangle = {37, 21, 800, 600};
	projection: slice_lab.Slice_Crossing_Projection = slice_crossing_projection(camera, bounds);
	points: [2]rl.Vector2;
	for corner, index in ([2]int{0, 2})
	{
		original: [3]f32 = vertices[corner].position;
		local: physics.Vector3 = entasis_math.vector3_subtract({original.x, original.y, original.z}, node.root_offset);
		world: physics.Vector3 = entasis_math.vector3_add(entasis_math.quaternion_transform(local, pose.orientation), pose.position);
		points[index] = rl.GetWorldToScreenEx({world.x, world.y, world.z}, camera, 800, 600)+rl.Vector2{bounds.x, bounds.y};
	}
	delta: rl.Vector2 = points[1]-points[0];
	status: slice_lab.Stroke_Status = slice_lab.slice_crossing_intervals(&node, pose, &projection,
		points[0]-delta/2, points[1]+delta/2, &work);
	if testing.expect_value(t, status, slice_lab.Stroke_Status.Ok) && testing.expect_value(t, len(work.intervals), 1)
	{
		testing.expect(t, abs(work.intervals[0].enter-0.25) < 1e-5);
		testing.expect(t, abs(work.intervals[0].exit-0.75) < 1e-5);
	}
	// the second half is an existing cap, so it must remain part of the silhouette
	status = slice_lab.slice_crossing_intervals(&node, pose, &projection, (points[0]+points[1])/2, (points[0]+points[1])/2, &work);
	testing.expect_value(t, status, slice_lab.Stroke_Status.Ok);
	testing.expect_value(t, len(work.intervals), 1);
}

@(test)
slice_crossing_near_clip_and_workspace_admission :: proc(t: ^testing.T)
{
	work: slice_lab.Slice_Crossing_Workspace;
	defer slice_lab.slice_crossing_workspace_destroy(&work);
	vertices: [6]mesh_cut.Vertex = {
		{position={-1, -1, -1}}, {position={1, -1, -1}}, {position={0, 1, -1}},
		{position={-2, -1, 2}}, {position={2, -1, 2}}, {position={0, 2, 0}},
	};
	indices: [6]u32 = {0, 1, 2, 3, 4, 5};
	node: slice_lab.Fracture_Node = {geometry=.Mesh, visual={vertices=vertices[:], exterior=indices[:3]}};
	pose: physics.Rigid_Pose = {orientation={w=1}};
	projection: slice_lab.Slice_Crossing_Projection = {
		right={1, 0, 0}, up={0, 1, 0}, forward={0, 0, 1}, focal=1, near=1};
	required: u64;
	testing.expect_value(t, slice_lab.slice_crossing_intervals(&node, pose, &projection,
		{-2, 0}, {2, 0}, &work, 0, &required), slice_lab.Stroke_Status.Byte_Limit);
	testing.expect(t, required > 0);
	testing.expect_value(t, slice_lab.slice_crossing_workspace_bytes(&work), u64(0));
	if !testing.expect_value(t, slice_lab.slice_crossing_intervals(&node, pose, &projection,
		{-2, 0}, {2, 0}, &work, required), slice_lab.Stroke_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, len(work.intervals), 0);
	bytes: u64 = slice_lab.slice_crossing_workspace_bytes(&work);
	testing.expect_value(t, bytes, required);
	node.visual.exterior = indices[:];
	testing.expect_value(t, slice_lab.slice_crossing_intervals(&node, pose, &projection,
		{-2, 0}, {2, 0}, &work, bytes), slice_lab.Stroke_Status.Ok);
	testing.expect_value(t, slice_lab.slice_crossing_workspace_bytes(&work), bytes);
	if testing.expect_value(t, len(work.intervals), 1)
	{
		testing.expect(t, work.intervals[0].enter > 0 && work.intervals[0].exit < 1);
	}
	expanded: [384]u32;
	for &index, slot in expanded
	{
		index = indices[3+slot%3];
	}
	node.visual.exterior = expanded[:];
	testing.expect_value(t, slice_lab.slice_crossing_intervals(&node, pose, &projection,
		{-2, 0}, {2, 0}, &work, bytes, &required), slice_lab.Stroke_Status.Byte_Limit);
	testing.expect(t, required > bytes);
	testing.expect_value(t, slice_lab.slice_crossing_workspace_bytes(&work), bytes);

	// visual vertices remain relative to the original root after the body moves
	center: [3]f32 = {3, 4, 5};
	square: [4]mesh_cut.Vertex;
	for point, index in ([4][3]f32{{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}})
	{
		square[index].position = center+point;
	}
	faces: [6]u32 = {0, 1, 2, 0, 2, 3};
	node = {root=1, geometry=.Mesh, root_offset={center.x, center.y, center.z},
		visual={vertices=square[:], exterior=faces[:]}};
	pose = {position={0, 0, 10}, orientation=entasis_math.quaternion_from_axis_angle({0, 0, 1}, 0.4)};
	camera: rl.Camera3D = {position={0, 0, 0}, target={0, 0, 1}, up={0, 1, 0}, fovy=45};
	projection = slice_crossing_projection(camera, {0, 0, 640, 480});
	testing.expect_value(t, slice_lab.slice_crossing_intervals(&node, pose, &projection,
		{0, 0}, {10, 10}, &work), slice_lab.Stroke_Status.Ok);
	testing.expect_value(t, len(work.intervals), 0);
	testing.expect_value(t, slice_lab.slice_crossing_intervals(&node, pose, &projection,
		{0, 240}, {640, 240}, &work), slice_lab.Stroke_Status.Ok);
	testing.expect_value(t, len(work.intervals), 1);
	pose.position.z = 1.5;
	pose.orientation = entasis_math.quaternion_from_axis_angle({0, 1, 0}, 0.8);
	projection.near = 1;
	testing.expect_value(t, slice_lab.slice_crossing_intervals(&node, pose, &projection,
		{-1000, 240}, {1640, 240}, &work), slice_lab.Stroke_Status.Ok);
	if testing.expect_value(t, len(work.intervals), 1)
	{
		testing.expect(t, work.intervals[0].enter > 0 && work.intervals[0].exit < 1);
	}
}
