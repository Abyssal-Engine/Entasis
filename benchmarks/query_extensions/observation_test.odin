#+test
package query_extensions

import workload "entasis_tools:benchmark/workload"

import "core:testing"
import physics "entasis:physics"

@(test)
visual_query_extension_observations :: proc(t: ^testing.T)
{
	for route in 0 ..< len(ROUTES)
	{
		fixture: Scene;
		testing.expect_value(t, scene_init(&fixture, 1, route), physics.Status.Ok);
		defer physics.world_destroy(&fixture.world);
		for operation in 0 ..< len(OPERATIONS)
		{
			samples: [1]Sample;
			run_operation(&fixture, operation, samples[:]);
			_, _, status := validate(samples[:], operation, route);
			testing.expect_value(t, status, physics.Status.Ok);
		}
		when workload.BENCHMARK_COMPONENTS == "all"
		{
			testing.expect_value(t, physics.distance_query_reserve(&fixture.world, {512, 1024, 1536}), physics.Status.Ok);
			for operation in 0 ..< len(DISTANCE_OPERATIONS)
			{
				samples: [1]Sample;
				run_distance_operation(&fixture, operation, samples[:]);
				_, _, status := validate_distance(samples[:], operation, route);
				testing.expect_value(t, status, physics.Status.Ok);
			}
		}
	}
}
