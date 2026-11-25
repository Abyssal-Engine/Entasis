package query_extensions

import math "entasis:math"

import workload "entasis_tools:benchmark/workload"

import "base:runtime"
import "core:fmt"
import "core:strings"
import physics "entasis:physics"

COMPOUND_RAY_WORKER_LPS :: [32]u32{
	18, 16, 20, 22, 24, 26, 28, 30, 0, 2, 4, 6, 8, 10, 12, 14,
	19, 17, 21, 23, 25, 27, 29, 31, 1, 3, 5, 7, 9, 11, 13, 15,
};

compound_ray_dimensions :: proc "contextless" (cell: string) -> (int, int)
{
	switch cell
	{
	case "compound-8", "nested-compound-8":
		return 8, 4;
	case "big-128":
		return 128, 16;
	case "big-8192", "nested-big-8192":
		return 8192, 128;
	}
	return 0, 0;
}

compound_ray_prepare :: proc(fixture: ^Hierarchy_Case, cell: string)
{
	child_count, columns: int;
	child_count, columns = compound_ray_dimensions(cell);
	children: []physics.Compound_Child;
	allocation_error: runtime.Allocator_Error;
	children, allocation_error = make([]physics.Compound_Child, child_count);
	if allocation_error != nil
	{
		panic("compound ray child storage");
	}
	defer delete(children);
	box: physics.Shape_Handle;
	status: physics.Status;
	box, status = physics.shape_add(&fixture.world, physics.box(1, 1, 1));
	workload.extension_require(status, "compound ray box");
	rotation: physics.Quaternion = {0, 0.6, 0, 0.8};
	fixture.target_pose = physics.pose({1, 0, -2}, rotation);
	for &child, index in children
	{
		orientation: physics.Quaternion = math.quaternion_identity() if index%2 == 0 else rotation;
		child = physics.compound_child(box, physics.pose({f32(2*(index%columns)), 0, f32(2*(index/columns))}, orientation));
	}
	if cell == "compound-8" || cell == "nested-compound-8"
	{
		fixture.target, status = physics.shape_import_compound(&fixture.world, children);
	}
	else
	{
		fixture.target, status = physics.shape_import_big_compound(&fixture.world, children);
	}
	workload.extension_require(status, "compound ray import");
	if strings.has_prefix(cell, "nested-")
	{
		outer: [2]physics.Compound_Child = {
			physics.compound_child(fixture.target, physics.pose()),
			physics.compound_child(fixture.target, physics.pose({0, -2, 0})),
		};
		fixture.target, status = physics.shape_import_compound(&fixture.world, outer[:]);
		workload.extension_require(status, "compound ray nested import");
	}
	for &ray, index in fixture.rays
	{
		child: int = ((index/2)*73)%child_count;
		local: physics.Vector3 = {f32(2*(child%columns)), 0, f32(2*(child/columns))};
		if index%2 != 0
		{
			local.x += f32(4*columns);
		}
		origin: physics.Vector3 = math.vector3_add(math.quaternion_transform(local, rotation), fixture.target_pose.position);
		origin.y = 4.5;
		ray = physics.ray(origin, {0, -1, 0}, 8);
	}
}

compound_ray_validate :: proc(fixture: ^Hierarchy_Case, cell: string) -> (u64, f64, physics.Status)
{
	child_count: int;
	child_count, _ = compound_ray_dimensions(cell);
	hits: u64;
	for observation, index in fixture.observations
	{
		expected_count: int = 0;
		expected_status: physics.Status = .Ok;
		if index%2 == 0
		{
			expected_count = 2 if fixture.operation == "ray-all" else 1;
		}
		else if fixture.operation == "ray-closest"
		{
			expected_status = .Not_Found;
		}
		if observation.status != expected_status || observation.count != expected_count
		{
			fmt.eprintln("compound ray independent status/count oracle");
			return 0, 0, .Invalid_Description;
		}
		if expected_count > 0 && fixture.operation != "ray-any"
		{
			expected_child: i32 = i32(((index/2)*73)%child_count);
			if strings.has_prefix(cell, "nested-")
			{
				expected_child = 0;
			}
			if observation.child != expected_child || observation.t != 4 || observation.normal != (physics.Vector3{0, 1, 0})
			{
				fmt.eprintln("compound ray independent top face/child oracle");
			return 0, 0, .Invalid_Description;
			}
			if expected_count == 2 && (observation.second_t != 6 || observation.second_child != 1 || observation.second_normal != (physics.Vector3{0, 1, 0}))
			{
				fmt.eprintln("compound ray independent second top face/child oracle");
			return 0, 0, .Invalid_Description;
			}
		}
		hits += u64(observation.count)*HIERARCHY_PASSES;
	}
	return hits, f64(hits), .Ok;
}

