package spatial_query_trace

import fixture "entasis_tools:benchmark/fixtures/spatial_queries"

import "core:fmt"
import "core:math"
import "core:os"
import physics "entasis:physics"

CSV_HEADER :: "worker_count,static_body_count,shape_count,query_count,warmup_batches,measured_batches,ray_query_count,sphere_cast_query_count,overlap_query_count,ray_hit_count,sphere_cast_hit_count,overlap_hit_count,ray_checksum,sphere_cast_checksum,overlap_checksum,ray_elapsed_ms,sphere_cast_elapsed_ms,overlap_elapsed_ms,queries_per_second,ray_queries_per_second,sphere_cast_queries_per_second,overlap_queries_per_second,case_status,metric_status,physics_elapsed_ms,precision,ray_pattern";

Benchmark_Result :: struct
{
	status:               fixture.Case_Status,
	physics_status:       physics.Status,
	ray_hits:             u64,
	sphere_cast_hits:     u64,
	overlap_hits:         u64,
	ray_checksum:         u64,
	sphere_cast_checksum: u64,
	overlap_checksum:     u64,
	ray_nanoseconds:      u64,
	sphere_nanoseconds:   u64,
	overlap_nanoseconds:  u64,
}

finite_positive :: #force_inline proc "contextless" (value: f64) -> fixture.Argument_Status
{
	return .Ok if value > 0 && !math.is_nan(value) && !math.is_inf(value) else .Invalid;
}

write_result :: proc(path: string, worker_count: int, result: Benchmark_Result, arguments: fixture.Arguments) -> fixture.Case_Status
{
	_, stat_error := os.stat(path, context.temp_allocator);
	file, open_error := os.open(path, {.Write, .Append, .Create}, os.Permissions_Default_File);
	if open_error != nil || file == nil
	{
		return .Validation_Failed;
	}
	if stat_error != nil
	{
		if fmt.fprint(file, CSV_HEADER) <= 0 ||
			(arguments.query_family != "all" && fmt.fprint(file, ",query_family") <= 0) || fmt.fprintln(file, ",benchmark_parameters") <= 0
		{
			_ = os.close(file);
			return .Validation_Failed;
		}
	}
	counts: [3]int = {fixture.RAY_QUERY_COUNT, fixture.SPHERE_CAST_QUERY_COUNT, fixture.OVERLAP_QUERY_COUNT};
	hits: [3]u64 = {result.ray_hits, result.sphere_cast_hits, result.overlap_hits};
	checksums: [3]u64 = {result.ray_checksum, result.sphere_cast_checksum, result.overlap_checksum};
	nanoseconds: [3]u64 = {result.ray_nanoseconds, result.sphere_nanoseconds, result.overlap_nanoseconds};
	query_count: int;
	physics_ms: f64;
	for family in fixture.Query_Family
	{
		if family in arguments.families
		{
			query_count += counts[int(family)];
			physics_ms += f64(nanoseconds[int(family)])/1e6;
		}
	}
	if finite_positive(physics_ms) != .Ok
	{
		_ = os.close(file);
		return .Validation_Failed;
	}
	written: int = fmt.fprintf(file, "%d,%d,2,%d,%d,%d", worker_count, fixture.STATIC_BODY_COUNT, query_count, arguments.warmup_batches, arguments.measured_batches);
	for values in ([3][3]u64{{u64(counts[0]), u64(counts[1]), u64(counts[2])}, hits, checksums})
	{
		for family in fixture.Query_Family
		{
			if family in arguments.families
			{
				written += fmt.fprintf(file, ",%d", values[int(family)]);
			}
			else
			{
				written += fmt.fprint(file, ",excluded");
			}
		}
	}
	for family in fixture.Query_Family
	{
		if family in arguments.families
		{
			written += fmt.fprintf(file, ",%.9f", f64(nanoseconds[int(family)])/1e6);
		}
		else
		{
			written += fmt.fprint(file, ",excluded");
		}
	}
	written += fmt.fprintf(file, ",%.9f", f64(query_count)*f64(arguments.measured_batches)*1000/physics_ms);
	for family in fixture.Query_Family
	{
		if family in arguments.families
		{
			written += fmt.fprintf(file, ",%.9f", f64(counts[int(family)])*f64(arguments.measured_batches)*1e9/f64(nanoseconds[int(family)]));
		}
		else
		{
			written += fmt.fprint(file, ",excluded");
		}
	}
	written += fmt.fprintf(file, ",ok,ok,%.9f,%s,%s", physics_ms, physics.PRECISION_NAME, fixture.ray_pattern_name(arguments.ray_pattern));
	if arguments.query_family != "all"
	{
		written += fmt.fprintf(file, ",%s", arguments.query_family);
	}
	written += fmt.fprintfln(file, ",workload=spatial_query_trace;region=serial-query-families;family=%s;ray-pattern=%s;warmup=%d;measured=%d", arguments.query_family, fixture.ray_pattern_name(arguments.ray_pattern), arguments.warmup_batches, arguments.measured_batches);
	if os.close(file) != nil || written <= 0
	{
		return .Validation_Failed;
	}
	return .Ok;
}

benchmark_execute :: proc(owner: ^fixture.Benchmark_Owner, families: bit_set[fixture.Query_Family] = {.Ray, .Sphere_Cast, .Overlap}, warmup_batches: int = fixture.WARMUP_BATCH_COUNT, measured_batches: int = fixture.MEASURED_BATCH_COUNT) -> Benchmark_Result
{
	validation := fixture.batch_execute(owner, .Validate, families);
	if validation.status != .Ok
	{
		return {status=validation.status, physics_status=validation.physics_status};
	}
	if batch_hits_valid(validation, families) != .Ok || (.Ray in families && validation.ray_checksum == 0) ||
		(.Sphere_Cast in families && validation.sphere_cast_checksum == 0) || (.Overlap in families && validation.overlap_checksum == 0)
	{
		return {status=.Validation_Failed};
	}
	for _ in 0 ..< warmup_batches
	{
		warmup := fixture.batch_execute(owner, .Timed, families);
		if warmup.status != .Ok
		{
			return {status=warmup.status, physics_status=warmup.physics_status};
		}
		if batch_hits_valid(warmup, families) != .Ok
		{
			return {status=.Validation_Failed};
		}
	}
	result := Benchmark_Result{
		status=.Ok,
		physics_status=.Ok,
		ray_checksum=validation.ray_checksum,
		sphere_cast_checksum=validation.sphere_cast_checksum,
		overlap_checksum=validation.overlap_checksum,
	};
	for _ in 0 ..< measured_batches
	{
		batch := fixture.batch_execute(owner, .Timed, families);
		if batch.status != .Ok
		{
			return {status=batch.status, physics_status=batch.physics_status};
		}
		if batch_hits_valid(batch, families) != .Ok
		{
			return {status=.Validation_Failed};
		}
		result.ray_hits = batch.ray_hits;
		result.sphere_cast_hits = batch.sphere_cast_hits;
		result.overlap_hits = batch.overlap_hits;
		result.ray_nanoseconds += batch.ray_nanoseconds;
		result.sphere_nanoseconds += batch.sphere_nanoseconds;
		result.overlap_nanoseconds += batch.overlap_nanoseconds;
	}
	if (.Ray in families && result.ray_nanoseconds == 0) || (.Sphere_Cast in families && result.sphere_nanoseconds == 0) ||
		(.Overlap in families && result.overlap_nanoseconds == 0)
	{
		return {status=.Validation_Failed};
	}
	return result;
}

batch_hits_valid :: #force_inline proc "contextless" (result: fixture.Batch_Result, families: bit_set[fixture.Query_Family] = {.Ray, .Sphere_Cast, .Overlap}) -> fixture.Case_Status
{
	if (.Ray not_in families || result.ray_hits == fixture.EXPECTED_RAY_HITS) &&
		(.Sphere_Cast not_in families || result.sphere_cast_hits == fixture.EXPECTED_SPHERE_CAST_HITS) &&
		(.Overlap not_in families || result.overlap_hits == fixture.EXPECTED_OVERLAP_HITS)
	{
		return .Ok;
	}
	return .Validation_Failed;
}

run_benchmark :: proc(arguments: fixture.Arguments) -> Benchmark_Result
{
	pool: physics.Buffer_Pool;
	if physics.buffer_pool_init(&pool, fixture.POOL_MINIMUM_BLOCK_SIZE) != .Ok
	{
		return {status=.Allocation_Failed};
	}
	defer
	{
		_ = physics.buffer_pool_destroy(&pool);
	}
	owner: fixture.Benchmark_Owner;
	owner_status := fixture.benchmark_owner_create(&owner, &pool, arguments.worker_count, arguments.ray_pattern);
	if owner_status != .Ok
	{
		return {status=owner_status};
	}
	result := benchmark_execute(&owner, arguments.families, arguments.warmup_batches, arguments.measured_batches);
	if fixture.benchmark_owner_destroy(&owner) != .Ok
	{
		return {status=.Release_Failed};
	}
	if result.status != .Ok
	{
		return result;
	}
	result.status = write_result(arguments.output_path, arguments.worker_count, result, arguments);
	return result;
}

main :: proc()
{
	arguments, status := fixture.parse_arguments(os.args);
	if status != .Ok
	{
		fmt.eprintln("usage: entasis_spatial_query_trace --worker-count=<positive count up to engine maximum> --output=<path> [--ray-pattern=axial|oblique]");
		os.exit(2);
	}
	result := run_benchmark(arguments);
	if result.status != .Ok
	{
		fmt.eprintfln(
			"benchmark_failed status=%v physics_status=%v",
			result.status,
			result.physics_status,
		);
		os.exit(2);
	}
	os.exit(0);
}
