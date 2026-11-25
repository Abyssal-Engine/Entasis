#+test
package spatial_query_batch

import threading "entasis:threading"

import "base:runtime"
import "core:strings"
import "core:testing"
import physics "entasis:physics"
import trace "entasis_tools:benchmark/fixtures/spatial_queries"

Busy_Check :: struct
{
	job: ^Job,
	status: trace.Case_Status,
}

busy_mailbox_worker :: proc "contextless" (index: int, boundary: ^threading.Thread_Dispatcher_Boundary)
{
	context = runtime.default_context();
	state: ^Busy_Check = cast(^Busy_Check)boundary.unmanaged_context;
	_, _, state.status = execute(state.job, .Mailbox);
}

@(test)
spatial_query_dispatch_modes_preserve_results_and_frame_checksums :: proc(t: ^testing.T)
{
	for workers in ([2]int{1, 3})
	{
		pool: physics.Buffer_Pool;
		testing.expect_value(t, physics.buffer_pool_init(&pool, trace.POOL_MINIMUM_BLOCK_SIZE), physics.Status.Ok);
		defer physics.buffer_pool_destroy(&pool);
		owner: trace.Benchmark_Owner;
		testing.expect_value(t, trace.benchmark_owner_create(&owner, &pool, workers, .Oblique), trace.Case_Status.Ok);
		defer trace.benchmark_owner_destroy(&owner);
		queries: []physics.Query = make([]physics.Query, trace.RAY_QUERY_COUNT);
		defer delete(queries);
		results: []physics.Query_Result = make([]physics.Query_Result, len(queries));
		defer delete(results);
		for &query, index in queries
		{
			query = physics.query_ray_closest(owner.ray_inputs[index].ray);
		}
		job: Job = {owner=&owner, queries=queries, results=results, mode=.Validate};
		hits, checksum: u64;
		status: trace.Case_Status;
		hits, checksum, status = execute(&job, .Caller);
		testing.expect_value(t, status, trace.Case_Status.Ok);
		testing.expect_value(t, hits, trace.EXPECTED_RAY_HITS);
		for &result in results
		{
			result.status = .Disposed;
		}
		job.mode = .Timed;
		if workers > 1
		{
			state: Busy_Check = {job=&job};
			testing.expect_value(t, owner.dispatcher.dispatch(owner.dispatcher, busy_mailbox_worker, 1, &state), threading.Threading_Status.Ok);
			testing.expect_value(t, state.status, trace.Case_Status.Query_Failed);
			testing.expect_value(t, results[0].status, physics.Status.Disposed);
		}
		actual_hits, actual_checksum: u64;
		actual_status: trace.Case_Status;
		actual_hits, actual_checksum, actual_status = execute(&job, .Mailbox);
		testing.expect_value(t, frame_result_status(actual_hits, actual_checksum, actual_status, hits, checksum), trace.Case_Status.Ok);
		if workers == 1
		{
			testing.expect_value(t, frame_result_status(actual_hits, actual_checksum ~ 1, actual_status, hits, checksum), trace.Case_Status.Validation_Failed);
		}
		else
		{
			job.mode = .Validate;
			_, _, status = consume_query_results(&job);
			testing.expect_value(t, status, trace.Case_Status.Ok);
			job.mode = .Timed;
			queries[0] = physics.query_ray_closest(physics.ray({}, {}, 6));
			_, _, status = execute(&job, .Mailbox);
			testing.expect_value(t, status, trace.Case_Status.Query_Failed);
		}
	}
}

@(test)
visual_query_validation_observations :: proc(t: ^testing.T)
{
	owner: trace.Benchmark_Owner;
	testing.expect_value(t, physics.world_init(&owner.world, physics.world_description_default()), physics.Status.Ok);
	owner.state, owner.worker_count = .Ready, 1;
	defer trace.benchmark_owner_destroy(&owner);
	shape, status := physics.shape_add(&owner.world, physics.box(1, 1, 1));
	testing.expect_value(t, status, physics.Status.Ok);
	_, add_status := physics.static_add(&owner.world, physics.static_body(shape, physics.pose({})), .None);
	testing.expect_value(t, add_status, physics.Status.Ok);
	owner.sphere_shape, status = physics.shape_add(&owner.world, physics.sphere(trace.SPHERE_CAST_RADIUS));
	testing.expect_value(t, status, physics.Status.Ok);
	owner.simulation, status = physics.world_borrow_simulation(&owner.world);
	testing.expect_value(t, status, physics.Status.Ok);
	owner.owner_pool, status = physics.world_borrow_pool(&owner.world);
	testing.expect_value(t, status, physics.Status.Ok);
	owner.ray_inputs = make([]trace.Ray_Input, 2);
	owner.sphere_cast_inputs = make([]trace.Sphere_Cast_Input, 2);
	owner.overlap_inputs = make([]trace.Overlap_Input, 2);
	for index in 0 ..< 2
	{
		x: f32 = f32(index)*4;
		owner.ray_inputs[index] = {ray={origin={x, 3, 0}, direction={0, -1, 0}, maximum_t=6}};
		owner.sphere_cast_inputs[index] = {pose=physics.pose({x, 3, 0}), velocity=physics.velocity({0, -1, 0})};
		owner.overlap_inputs[index] = {bounds={min={x-0.25, -0.25, -0.25}, max={x+0.25, 0.25, 0.25}}};
	}
	for family in trace.Query_Family
	{
		result: trace.Family_Result = trace.family_execute(&owner, family, .Validate);
		testing.expect_value(t, result.status, physics.Status.Ok);
		testing.expect_value(t, result.hit_count, u64(1));
	}
	batch_queries: [2]physics.Query;
	batch_results: [2]physics.Query_Result;
	for &query, index in batch_queries
	{
		query = physics.query_ray_closest(owner.ray_inputs[index].ray);
	}
	job: Job = {owner=&owner, queries=batch_queries[:], results=batch_results[:], mode=.Validate};
	execute_lane(&job, 0);
	testing.expect_value(t, batch_results[0].status, physics.Status.Ok);
	testing.expect(t, batch_results[0].hit);
	hit: bool;
	reference: physics.Ray_Query_Hit;
	reference_status: physics.Status;
	hit, reference, reference_status = trace.ray_execute(owner.simulation, owner.owner_pool, owner.ray_inputs[0]);
	testing.expect_value(t, reference_status, physics.Status.Ok);
	testing.expect(t, hit);
	testing.expect_value(t, batch_results[0].ray_hit, transmute(physics.Ray_Hit)reference);
	testing.expect_value(t, batch_results[0].ray_hit.t, f32(2.5));
	testing.expect_value(t, batch_results[1].status, physics.Status.Not_Found);
	testing.expect(t, !batch_results[1].hit);
	for selected in trace.Query_Family
	{
		result: trace.Batch_Result = trace.batch_execute(&owner, .Validate, {selected});
		testing.expect_value(t, result.status, trace.Case_Status.Ok);
		testing.expect_value(t, result.ray_hits, u64(selected == .Ray));
		testing.expect_value(t, result.sphere_cast_hits, u64(selected == .Sphere_Cast));
		testing.expect_value(t, result.overlap_hits, u64(selected == .Overlap));
	}
	owner.ray_inputs[0].ray.origin.x = 10;
	owner.sphere_cast_inputs[0].pose.position.x = 10;
	owner.overlap_inputs[0].bounds = {min={9, -1, -1}, max={11, 1, 1}};
	for mode in trace.Execution_Mode
	{
		misses: trace.Batch_Result = trace.batch_execute(&owner, mode);
		testing.expect_value(t, misses.status, trace.Case_Status.Ok);
		testing.expect_value(t, misses.ray_hits, u64(0));
		testing.expect_value(t, misses.sphere_cast_hits, u64(0));
		testing.expect_value(t, misses.overlap_hits, u64(0));
	}
}

@(test)
spatial_query_ray_pattern_arguments_preserve_default_and_reject_invalid_values :: proc(t: ^testing.T)
{
	baseline, baseline_status := trace.parse_arguments({"query", "--worker-count=1", "--output=unused.csv"});
	explicit, explicit_status := trace.parse_arguments({"query", "--output=unused.csv", "--ray-pattern=axial", "--worker-count=1"});
	oblique, oblique_status := trace.parse_arguments({"query", "--worker-count=64", "--output=unused.csv", "--ray-pattern=oblique"});
	testing.expect_value(t, baseline_status, trace.Argument_Status.Ok);
	testing.expect_value(t, explicit_status, trace.Argument_Status.Ok);
	testing.expect_value(t, oblique_status, trace.Argument_Status.Ok);
	testing.expect_value(t, oblique.worker_count, 64);
	testing.expect_value(t, baseline.worker_count, explicit.worker_count);
	testing.expect_value(t, baseline.output_path, explicit.output_path);
	testing.expect_value(t, baseline.ray_pattern, trace.Ray_Pattern.Axial);
	testing.expect_value(t, explicit.ray_pattern, trace.Ray_Pattern.Axial);
	testing.expect_value(t, oblique.ray_pattern, trace.Ray_Pattern.Oblique);
	for arguments in ([][]string{
		{"query", "--worker-count=1", "--output=unused.csv", "--ray-pattern="},
		{"query", "--worker-count=1", "--output=unused.csv", "--ray-pattern=unknown"},
		{"query", "--worker-count=1", "--output=unused.csv", "--ray-pattern=axial", "--ray-pattern=oblique"},
		{"query", "--worker-count=1", "--ray-pattern=oblique"},
		{"query", "--output=unused.csv", "--ray-pattern=oblique"},
		{"query", "--worker-count=0", "--output=unused.csv"},
		{"query", "--worker-count=65", "--output=unused.csv"},
		{"query", "--worker-count=1", "--output="},
		{"query", "--worker-count=1", "--worker-count=2"},
		{"query", "--output=a.csv", "--output=b.csv"},
		{"query", "--worker-count=1", "--output=unused.csv", "--unknown=axial"},
	})
	{
		_, status := trace.parse_arguments(arguments);
		testing.expect_value(t, status, trace.Argument_Status.Invalid);
	}
	testing.expect_value(t, baseline.warmup_batches, 10);
	testing.expect_value(t, baseline.measured_batches, 100);
	for family in ([]string{"all", "ray", "sphere-cast", "aabb-presence"})
	{
		family_option: string = strings.concatenate({"--query-family=", family}, context.temp_allocator);
		args, status := trace.parse_arguments({"query", "--worker-count=1", "--output=unused.csv", family_option, "--warmup-batches=2", "--measured-batches=1000000"});
		testing.expect_value(t, status, trace.Argument_Status.Ok);
		testing.expect_value(t, args.query_family, family);
		testing.expect_value(t, args.warmup_batches, 2);
		testing.expect_value(t, args.measured_batches, 1_000_000);
		_, status = trace.parse_arguments({"query", "--worker-count=1", "--output=unused.csv", family_option}, .Reject);
		testing.expect_value(t, status, trace.Argument_Status.Invalid);
	}
	for option in ([]string{"--warmup-batches=", "--measured-batches=0", "--warmup-batches=-1", "--measured-batches=+1", "--measured-batches=1000001", "--measured-batches=999999999999999999999999", "--warmup-batches=1.0", "--query-family=Ray"})
	{
		_, status := trace.parse_arguments({"query", "--worker-count=1", "--output=unused.csv", option});
		testing.expect_value(t, status, trace.Argument_Status.Invalid);
	}
	for options in ([][]string{{"--query-family=ray", "--query-family=all"}, {"--warmup-batches=1", "--warmup-batches=2"}, {"--measured-batches=1", "--measured-batches=2"}, {"--query-family=sphere-cast", "--ray-pattern=oblique"}, {"--query-family=aabb-presence", "--ray-pattern=oblique"}})
	{
		_, status := trace.parse_arguments({"query", "--worker-count=1", "--output=unused.csv", options[0], options[1]});
		testing.expect_value(t, status, trace.Argument_Status.Invalid);
	}

}

@(test)
spatial_query_oblique_generation_preserves_constructed_hits_and_misses :: proc(t: ^testing.T)
{
	arguments, argument_status := trace.parse_arguments({"query", "--worker-count=1", "--output=unused.csv", "--ray-pattern=oblique"});
	testing.expect_value(t, argument_status, trace.Argument_Status.Ok);
	faces, octants: u32;
	invalid_geometry: int;
	for index in 0 ..< trace.RAY_QUERY_COUNT
	{
		origin, direction := trace.query_generate(index, arguments.ray_pattern);
		origins: [3]f32 = {origin.x, origin.y, origin.z};
		directions: [3]f32 = {direction.x, direction.y, direction.z};
		sample: int = index / 2;
		slot: int = sample % 10_000;
		center: [3]f32 = {2*f32(slot%25)-24, 2*f32(slot/625), 2*f32((slot/25)%25)-24};
		scene_minimum: [3]f32 = {-24.5, -0.5, -24.5};
		scene_maximum: [3]f32 = {24.5, 30.5, 24.5};
		entry: f32 = 0;
		exit: f32 = 64;
		octant: u32;
		for component in 0 ..< 3
		{
			if directions[component] < 0
			{
				octant |= 1 << u32(component);
			}
			expected_magnitude: f32 = 1 if component == (sample%6)/2 else 1.0/64.0;
			if abs(directions[component]) != expected_magnitude
			{
				invalid_geometry += 1;
			}
			minimum: f32 = center[component]-0.5 if index%2 == 0 else scene_minimum[component];
			maximum: f32 = center[component]+0.5 if index%2 == 0 else scene_maximum[component];
			a: f32 = (minimum-origins[component])/directions[component];
			b: f32 = (maximum-origins[component])/directions[component];
			entry = max(entry, min(a, b));
			exit = min(exit, max(a, b));
		}
		if (index%2 == 0 && entry > exit) || (index%2 != 0 && entry <= exit)
		{
			invalid_geometry += 1;
		}
		faces |= 1 << u32(sample%6);
		octants |= 1 << octant;
	}
	testing.expect_value(t, invalid_geometry, 0);
	testing.expect_value(t, faces, u32(63));
	testing.expect_value(t, octants, u32(255));
	for index in trace.RAY_QUERY_COUNT ..< trace.QUERY_COUNT_PER_BATCH
	{
		origin, direction := trace.query_generate(index, .Axial);
		oblique_origin, oblique_direction := trace.query_generate(index, arguments.ray_pattern);
		testing.expect_value(t, origin, oblique_origin);
		testing.expect_value(t, direction, oblique_direction);
	}
}
