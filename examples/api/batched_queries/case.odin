package batched_queries

import "core:math"
import physics "entasis:physics"

STEPS :: 2;
Case :: struct
{
	world: physics.World,
	description: physics.World_Description,
	ray: physics.Ray,
	bounds: physics.Bounding_Box,
	queries: [4]physics.Query,
	results: [4]physics.Query_Result,
	ray_hits: [8]physics.Ray_Hit,
	volume_hits: [8]physics.Volume_Hit,
	rays: [19]physics.Query,
	ray_results: [19]physics.Query_Result,
	tick: int,
}

case_create :: proc(c: ^Case) -> physics.Status
{
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	c.description = description;
	status: physics.Status = physics.world_init(&c.world, c.description);
	if status != .Ok
	{
		return status;
	}
	shape: physics.Shape_Handle;
	shape, status = physics.shape_add(&c.world, physics.sphere(0.5));
	if status != .Ok
	{
		return status;
	}
	positions: [3]f32 = {0, 3, 6};
	for x in positions
	{
		_, status = physics.static_add(&c.world, physics.static_body(shape, physics.pose({x, 0, 0})), .None);
		if status != .Ok
		{
			return status;
		}
	}
	c.ray = physics.ray({-3, 0, 0}, {1, 0, 0}, 12);
	c.bounds = {min={-1, -1, -1}, max={7, 1, 1}};
	c.queries = {
		physics.query_ray_any(c.ray),
		physics.query_ray_closest(c.ray),
		physics.query_ray_all(c.ray, physics.query_output(0, 8)),
		physics.query_volume_all(c.bounds, physics.query_output(0, 8)),
	};
	for &query, index in c.rays
	{
		query = physics.query_ray_closest(physics.ray({-3, f32(index%3)*0.1, 0}, {1, 0, 0}, 12));
	}
	return .Ok;
}

case_step :: proc(c: ^Case) -> physics.Status
{
	switch c.tick
	{
	case 0:
		scratch: physics.Query_Scratch = physics.query_scratch(c.ray_hits[:], nil, c.volume_hits[:]);
		status: physics.Status = physics.query_batch(&c.world, c.queries[:], c.results[:], &scratch);
		if status != .Ok
		{
			return status;
		}
		scalar: physics.Ray_Hit;
		scalar, status = physics.ray_cast_closest(&c.world, c.ray);
		if status != .Ok || !c.results[0].hit || !c.results[1].hit ||
			c.results[2].count != 3 || c.results[3].count != 3 ||
			math.abs(c.results[1].ray_hit.t-scalar.t) > 1e-5
		{
			return .Invalid_Argument;
		}
	case 1:
		status: physics.Status = physics.query_batch(&c.world, c.rays[:], c.ray_results[:], nil);
		if status != .Ok
		{
			return status;
		}
		for query, index in c.rays
		{
			expected: physics.Ray_Hit;
			expected, status = physics.ray_cast_closest(&c.world, query.ray_data.ray);
			if status != c.ray_results[index].status || expected.collidable != c.ray_results[index].ray_hit.collidable ||
				math.abs(expected.t-c.ray_results[index].ray_hit.t) > 1e-5
			{
				return .Invalid_Argument;
			}
		}
	case: return .Invalid_Argument;
	}
	c.tick += 1;
	return .Ok;
}

case_destroy :: proc(c: ^Case)
{
	physics.world_destroy(&c.world);
	c^ = {};
}
