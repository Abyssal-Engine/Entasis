#+test
package benchmark_report

import results "entasis_tools:benchmark/results"

import "core:fmt"
import "core:mem"
import "core:os"
import "core:strings"
import "core:testing"

@(test)
visual_result_components_preserve_units_and_absence :: proc(t: ^testing.T)
{
	owned_allocator := context.allocator;
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	path: string;
	status: results.Status;
	path, status = test_directory("entasis-visual-result-components");
	testing.expect_value(t, status, results.Status.Ok);
	defer delete(path);
	defer test_directory_remove(path);
	dataset: results.Dataset;
	defer results.dataset_close(&dataset);
	for group, index in ([2]string{"convex.collision_batch", "mesh.shape_distance"})
	{
		components: string = "common" if index == 0 else "all";
		fixture: string = focused_query_fixture(group, components, 2, 3, 4);
		testing.expect_value(t, write_lane(path, 1, fixture), results.Status.Ok);
		loaded: results.Outcome = results.dataset_open(&dataset, path, "query_extensions");
		testing.expect_value(t, loaded.status, results.Status.Ok);
		request: results.Request = test_request(path, {1}, 1);
		request.package_name = "query_extensions";
		request.query = {group=group, components=components, repetitions=2, warmup_repetitions=3};
		collected: results.Outcome = results.collect_summaries(request);
		testing.expect_value(t, collected.status, results.Status.Ok);
		if loaded.status == .Ok && collected.status == .Ok
		{
			lane: results.Lane = dataset.lanes[0];
			testing.expect_value(t, lane.summary.median, f64(4));
			testing.expect_value(t, lane.summary.query.repetitions, 2);
			testing.expect_value(t, lane.columns[4].unit, results.Unit.Milliseconds);
			unavailable: int;
			for column, column_index in lane.columns
			{
				if column.unit == .Milliseconds && lane.values[column_index].availability == .Unavailable
				{
					unavailable += 1;
				}
			}
			testing.expect_value(t, unavailable, 31 if index == 0 else 48);
			markdown: string = render_markdown(request, collected.summaries[:]);
			testing.expect(t, strings.contains(markdown, group));
			testing.expect_value(t, strings.count(markdown, "| Workers | Samples | Average ns/API call |"), 1);
			testing.expect(t, !strings.contains(markdown, "| World resources | Mean ns/API call"));
			request.baseline_source = path;
			paired: results.Outcome = generate_report(request);
			testing.expect(t, paired.status == .Ok, paired.diagnostic);
			if paired.status == .Ok
			{
				testing.expect_value(t, strings.count(paired.markdown, fmt.tprintf("Selected query: %s | 2 measured chunks of 8,192 API calls | 3 warmup chunks of 128 calls", group)), 1);
				testing.expect_value(t, strings.count(paired.markdown, "| Threads | Baseline ns/API call | Candidate ns/API call | Gain % |"), 1);
				testing.expect(t, !strings.contains(paired.markdown, "| World resources | Mean ns/API call"));
				testing.expect_value(t, os.remove(fmt.tprintf("%s/README.md", path)), os.Error(nil));
			}
			if index == 0
			{
				testing.expect(t, strings.contains(markdown, "16384 calls and 32768 pair tests"));
			}
		}
	}

	component_modes: [2]string = {"common", "all"};
	for components in component_modes
	{
		row: string = fmt.aprintf("worker_count,case_status,metric_status,physics_elapsed_ms,benchmark_components,extra_elapsed_ms\n1,ok,ok,12,%s,%s\n1,ok,ok,18,%s,%s\n",
			components, "excluded" if components == "common" else "2.5", components, "excluded" if components == "common" else "3.5");
		testing.expect_value(t, write_lane(path, 1, row), results.Status.Ok);
		delete(row);
		result: results.Outcome = results.dataset_open(&dataset, path, "custom_extensions");
		testing.expect_value(t, result.status, results.Status.Ok);
		if result.status != .Ok
		{
			return;
		}
		lane: results.Lane = dataset.lanes[0];
		testing.expect_value(t, lane.summary.median, f64(15));
		testing.expect_value(t, lane.columns[3].unit, results.Unit.Milliseconds);
		testing.expect_value(t, lane.values[5].availability,
			results.Availability.Unavailable if components == "common" else results.Availability.Available);
		if components == "all"
		{
			testing.expect_value(t, lane.values[5].value, f64(2.5));
			testing.expect_value(t, lane.columns[5].summary, results.Summary{2, 3, 2.5, 3.5});
		}
		else
		{
			testing.expect_value(t, lane.columns[5].summary.sample_count, 0);
		}
		testing.expect_value(t, lane.columns[3].summary, results.Summary{2, 15, 12, 18});
	}
	mixed: string = "worker_count,case_status,metric_status,physics_elapsed_ms,extra_elapsed_ms,throughput_per_second\n1,ok,ok,12,excluded,0\n1,ok,ok,18,4,9\n1,ok,ok,15,2,unavailable\n";
	testing.expect_value(t, write_lane(path, 1, mixed), results.Status.Ok);
	mixed_result: results.Outcome = results.dataset_open(&dataset, path, "custom_extensions");
	testing.expect_value(t, mixed_result.status, results.Status.Ok);
	if mixed_result.status == .Ok
	{
		lane: ^results.Lane = &dataset.lanes[0];
		testing.expect_value(t, lane.columns[4].summary, results.Summary{2, 3, 2, 4});
		testing.expect_value(t, lane.columns[5].summary, results.Summary{2, 4.5, 0, 9});
		testing.expect_value(t, lane.columns[5].unit, results.Unit.Per_Second);
		testing.expect_value(t, lane.values[4].availability, results.Availability.Unavailable);
		before: results.Summary = lane.columns[4].summary;
		required: u64 = results.lane_bytes(lane)+3*size_of(f64);
		bounded: results.Outcome = results.lane_summaries(lane, required-1);
		testing.expect_value(t, bounded.status, results.Status.Budget_Exceeded);
		testing.expect_value(t, bounded.required_bytes, required);
		testing.expect_value(t, lane.columns[4].summary, before);
		bounded = results.lane_summaries(lane, required);
		testing.expect_value(t, bounded.status, results.Status.Ok);
		testing.expect_value(t, lane.columns[4].summary, before);
	}
	ray: string = "worker_count,batch_size,ray_query_count,warmup_batches,measured_batches,ray_hit_count,ray_checksum,ray_elapsed_ms,case_status\n1,256,50000,10,100,25000,42,250,ok\n";
	testing.expect_value(t, write_lane(path, 1, ray), results.Status.Ok);
	result: results.Outcome = results.dataset_open(&dataset, path, "spatial_query_batch");
	testing.expect_value(t, result.status, results.Status.Ok);
	if result.status == .Ok
	{
		testing.expect_value(t, dataset.lanes[0].columns[7].unit, results.Unit.Milliseconds);
		testing.expect_value(t, dataset.lanes[0].summary.median, f64(250));
		testing.expect_value(t, dataset.lanes[0].records[1][6], "42");
	}
	common: string = "worker_count,case_status,metric_status,physics_elapsed_ms,benchmark_components,cq01_state\n1,ok,ok,12,common,Unavailable\n";
	testing.expect_value(t, write_lane(path, 1, common), results.Status.Ok);
	result = results.dataset_open(&dataset, path, "query_extensions");
	testing.expect_value(t, result.status, results.Status.Ok);
	if result.status == .Ok
	{
		_, absent_status := results.header_index(dataset.lanes[0].records[0], "cq01_elapsed_ms");
		testing.expect_value(t, absent_status, results.Status.Invalid_Header);
		testing.expect_value(t, dataset.lanes[0].records[1][5], "Unavailable");
	}

	associated: string = "worker_count,case_status,metric_status,physics_elapsed_ms,extra_elapsed_ms,benchmark_parameters,step_index,recording_path,recording_component,recording_mode,timing_method\n1,ok,ok,12,2.5,workload=contact_islands,1,sample-1.epr,physics_elapsed_ms,on,native_step_sum\n1,ok,ok,18,3.5,workload=contact_islands,1,sample-2.epr,physics_elapsed_ms,on,native_step_sum\n";
	testing.expect_value(t, write_lane(path, 1, associated), results.Status.Ok);
	result = results.dataset_open(&dataset, path, "contact_islands");
	testing.expect_value(t, result.status, results.Status.Ok);
	if result.status == .Ok
	{
		lane: ^results.Lane = &dataset.lanes[0];
		testing.expect_value(t, results.sample_recording(lane, 0, "physics_elapsed_ms"), "sample-1.epr");
		testing.expect_value(t, results.sample_recording(lane, 1, "physics_elapsed_ms"), "sample-2.epr");
		testing.expect_value(t, results.sample_recording(lane, 0, "extra_elapsed_ms"), "");
		testing.expect_value(t, lane.summary.recording_mode, results.Recording.On);
	}
	overhead: string = "step_10k,1000000,10000,42.000000000\nstep_10k,3000000,10000,42.000000000\nquery_batch,5000,256,8.000000000\n";
	testing.expect_value(t, write_lane(path, 1, overhead), results.Status.Ok);
	lane_path: string = fmt.aprintf("%s/workers-1.csv", path);
	defer delete(lane_path);
	identities: [3]string = {"c_abi_overhead/native", "c_abi_overhead/c", "c_abi_overhead"};
	for identity in identities
	{
		result = results.dataset_open(&dataset, lane_path, identity);
		testing.expect_value(t, result.status, results.Status.Ok);
		if result.status == .Ok
		{
			testing.expect_value(t, len(dataset.lanes), 2);
			testing.expect_value(t, dataset.lanes[0].unit, results.Unit.Nanoseconds);
			testing.expect_value(t, dataset.lanes[0].summary.median, f64(2_000_000));
			testing.expect_value(t, dataset.lanes[0].columns[1].summary, results.Summary{2, 2_000_000, 1_000_000, 3_000_000});
			testing.expect(t, strings.contains(dataset.lanes[0].label, "step_10k"));
			testing.expect(t, strings.has_prefix(dataset.lanes[0].label,
				"Native | " if identity == "c_abi_overhead/native" else "C | " if identity == "c_abi_overhead/c" else "Lane unavailable | "));
			testing.expect_value(t, dataset.lanes[0].records[1][2], "10000");
			testing.expect_value(t, dataset.lanes[1].summary.sample_count, 1);
		}
	}
	{
		context.allocator = owned_allocator;
		bounded: results.Dataset;
		defer results.dataset_close(&bounded);
		result = results.dataset_open(&bounded, lane_path, "c_abi_overhead/native", 1);
		testing.expect_value(t, result.status, results.Status.Budget_Exceeded);
		testing.expect(t, result.required_bytes > result.available_bytes);
		testing.expect_value(t, results.dataset_bytes(&bounded), u64(0));
		result = results.dataset_open(&bounded, lane_path, "c_abi_overhead/native", 65536);
		testing.expect_value(t, result.status, results.Status.Ok);
		testing.expect(t, results.dataset_bytes(&bounded) < 65536);
		results.dataset_close(&bounded);
		testing.expect_value(t, results.dataset_bytes(&bounded), u64(0));
		long_field: string = strings.repeat("quoted, field\n", 700);
		defer delete(long_field);
		rows: string = fmt.aprintf("worker_count,case_status,metric_status,physics_elapsed_ms,notes\n1,ok,ok,12,\"%s\"\n", long_field);
		defer delete(rows);
		testing.expect_value(t, os.write_entire_file(lane_path, rows), os.Error(nil));
		result = results.dataset_open(&bounded, path, "custom_extensions", 1024*1024);
		testing.expect_value(t, result.status, results.Status.Ok);
		if result.status == .Ok
		{
			testing.expect_value(t, bounded.lanes[0].records[1][4], long_field);
			testing.expect_value(t, bounded.lanes[0].summary.median, f64(12));
			required: u64 = results.dataset_bytes(&bounded);
			result = results.dataset_open(&bounded, path, "custom_extensions", required-1);
			testing.expect_value(t, result.status, results.Status.Budget_Exceeded);
			testing.expect(t, result.required_bytes > result.available_bytes);
		}
	}
}

@(test)
visual_result_inputs_reject_mixed_or_invalid_rows :: proc(t: ^testing.T)
{
	owned_allocator := context.allocator;
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	path: string;
	status: results.Status;
	path, status = test_directory("entasis-visual-result-invalid");
	testing.expect_value(t, status, results.Status.Ok);
	defer delete(path);
	defer test_directory_remove(path);
	dataset: results.Dataset;
	defer results.dataset_close(&dataset);
	focused: string = focused_query_fixture("convex.ray_all", "common", 2, 3, 4);
	for pair in ([][2]string{
		{"query_repetitions", "unknown_count"},
		{"convex.ray_all,2,3", "convex.ray_all,0,3"},
		{"convex.ray_all,2,3", "convex.ray_all,1000001,3"},
		{"convex.ray_all,2,3", "convex.ray_all,2,0"},
		{"convex.ray_all,2,3", "convex.shape_distance,2,3"},
		{"16384,ok", "8192,ok"},
		{"excluded,excluded,excluded", "0,0,0"},
		{"4.000000000,16384,24", "0,16384,24"},
		{"4.000000000,16384,24", "NaN,16384,24"},
		{"4.000000000,16384,24", "3.000000000,16384,24"},
		{"Excluded", "Unavailable"},
	})
	{
		invalid: string;
		invalid, _ = strings.replace_all(focused, pair[0], pair[1]);
		testing.expect_value(t, write_lane(path, 1, invalid), results.Status.Ok);
		testing.expect(t, results.dataset_open(&dataset, path, "query_extensions").status != .Ok);
		request: results.Request = test_request(path, {1}, 1);
		request.package_name = "query_extensions";
		testing.expect(t, results.collect_summaries(request).status != .Ok);
	}
	for other in ([]results.Query_Measurement{
		{group="convex.ray_closest", components="common", repetitions=2, warmup_repetitions=3},
		{group="convex.ray_all", components="all", repetitions=2, warmup_repetitions=3},
		{group="convex.ray_all", components="common", repetitions=3, warmup_repetitions=3},
		{group="convex.ray_all", components="common", repetitions=2, warmup_repetitions=4},
	})
	{
		_ = write_lane(path, 1, focused);
		second: string = focused_query_fixture(other.group, other.components, other.repetitions, other.warmup_repetitions, 4, 2);
		_ = write_lane(path, 2, second);
		request: results.Request = test_request(path, {1, 2}, 1);
		request.package_name = "query_extensions";
		testing.expect(t, results.collect_summaries(request).status != .Ok);
		testing.expect(t, results.dataset_open(&dataset, path, "query_extensions").status != .Ok);
		testing.expect_value(t, os.remove(fmt.tprintf("%s/workers-2.csv", path)), nil);
	}
	stripped_header, _ := strings.replace_all(focused, ",query_group,query_repetitions,query_warmup_repetitions", "");
	stripped, _ := strings.replace_all(stripped_header, ",convex.ray_all,2,3", "");
	_ = write_lane(path, 1, stripped);
	testing.expect(t, results.dataset_open(&dataset, path, "query_extensions").status != .Ok);
	stripped_request: results.Request = test_request(path, {1}, 1);
	stripped_request.package_name = "query_extensions";
	testing.expect(t, results.collect_summaries(stripped_request).status != .Ok);
	// equal selection must also hold across observations in one worker lane
	second: string = focused_query_fixture("convex.ray_all", "common", 2, 4, 4);
	separator: int = strings.index_byte(second, '\n');
	_ = write_lane(path, 1, strings.concatenate({focused, second[separator+1:]}));
	testing.expect(t, results.dataset_open(&dataset, path, "query_extensions").status != .Ok);
	request: results.Request = test_request(path, {1}, 2);
	request.package_name = "query_extensions";
	testing.expect(t, results.collect_summaries(request).status != .Ok);

	invalid_rows: [5]string = {
		"worker_count,case_status,metric_status,physics_elapsed_ms\n2,ok,ok,10\n",
		"worker_count,case_status,metric_status,physics_elapsed_ms\n1,ok,ok,NaN\n",
		"worker_count,case_status,metric_status,physics_elapsed_ms,extra_elapsed_ms\n1,ok,ok,10,-1\n",
		"worker_count,case_status,metric_status,physics_elapsed_ms,physics_elapsed_ms\n1,ok,ok,10,12\n",
		"worker_count,case_status,metric_status,physics_elapsed_ms,benchmark_components\n1,ok,ok,10,common\n1,ok,ok,12,all\n",
	};
	for rows in invalid_rows
	{
		testing.expect_value(t, write_lane(path, 1, rows), results.Status.Ok);
		result: results.Outcome = results.dataset_open(&dataset, path, "custom_extensions");
		testing.expect(t, result.status != .Ok);
	}

	for association in ([]string{"../sample.epr,physics_elapsed_ms,on,native_step_sum", "sample.epr.partial,physics_elapsed_ms,on,native_step_sum", "sample.epr,extra_elapsed_ms,on,native_step_sum", "sample.epr,physics_elapsed_ms,off,whole_loop", "sample.epr,physics_elapsed_ms,on,whole_loop"})
	{
		rows: string = fmt.tprintf("worker_count,case_status,metric_status,physics_elapsed_ms,recording_path,recording_component,recording_mode,timing_method\n1,ok,ok,10,%s\n", association);
		testing.expect_value(t, write_lane(path, 1, rows), results.Status.Ok);
		result: results.Outcome = results.dataset_open(&dataset, path, "contact_islands");
		testing.expect_value(t, result.status, results.Status.Invalid_Measurement);
		cli: results.Outcome = results.collect_summaries({source_directory=path, package_name="contact_islands", variant="fixture", run_count=1, workers={1}});
		testing.expect_value(t, cli.status, results.Status.Invalid_Measurement);
	}
	for worker in 1 ..= 2
	{
		rows: string = fmt.aprintf("worker_count,step_index,case_status,metric_status,physics_elapsed_ms,benchmark_parameters\n%d,60,ok,ok,10,workload=container;substeps=%d\n", worker, worker);
		testing.expect_value(t, write_lane(path, worker, rows), results.Status.Ok);
		delete(rows);
	}
	result: results.Outcome = results.dataset_open(&dataset, path, "container");
	testing.expect_value(t, result.status, results.Status.Invalid_Measurement);
	testing.expect_value(t, write_lane(path, 1, "query_batch,5000,256,8\nquery_batch,6000,512,8\n"), results.Status.Ok);
	lane_path: string = fmt.aprintf("%s/workers-1.csv", path);
	defer delete(lane_path);
	result = results.dataset_open(&dataset, lane_path, "c_abi_overhead/native");
	testing.expect_value(t, result.status, results.Status.Invalid_Measurement);
	{
		context.allocator = owned_allocator;
		bounded: results.Dataset;
		defer results.dataset_close(&bounded);
		result = results.dataset_open(&bounded, lane_path, "c_abi_overhead/native");
		testing.expect_value(t, result.status, results.Status.Invalid_Measurement);
		result = results.dataset_open(&bounded, path, "container");
		testing.expect(t, result.status != .Ok);
		results.dataset_close(&bounded);
		testing.expect_value(t, results.dataset_bytes(&bounded), u64(0));
	}
}

@(test)
saved_physical_evidence_never_infers_a_pass :: proc(t: ^testing.T)
{
	owned_allocator: mem.Allocator = context.allocator;
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	defer context.allocator = owned_allocator;
	path: string;
	status: results.Status;
	path, status = test_directory("entasis-saved-physical");
	testing.expect_value(t, status, results.Status.Ok);
	defer test_directory_remove(path);
	dataset: results.Dataset;
	defer results.dataset_close(&dataset);
	cases: [4]string = {
		"worker_count,step_index,case_status,metric_status,physics_elapsed_ms,benchmark_parameters\n1,61,ok,ok,100,workload=contact_islands;steps=61;timestep-hz=60;warmup-steps=0\n",
		PHYSICAL_TEST_HEADER+PHYSICAL_TEST_PASS,
		PHYSICAL_TEST_HEADER+PHYSICAL_TEST_FAIL,
		PHYSICAL_TEST_HEADER+PHYSICAL_TEST_OFF,
	};
	expected: [4]results.Physical = {.Unassessed, .Pass, .Fail, .Unassessed};
	for csv, index in cases
	{
		_ = write_lane(path, 1, csv);
		result: results.Outcome = results.dataset_open(&dataset, path, "contact_islands");
		testing.expect_value(t, result.status, results.Status.Ok);
		if result.status == .Ok
		{
			testing.expect_value(t, dataset.lanes[0].summary.physical.status, expected[index]);
			testing.expect_value(t, dataset.lanes[0].summary.median, f64(100 if index < 2 else 200));
		}
		results.dataset_close(&dataset);
	}
	invalid, _ := strings.replace_all(PHYSICAL_TEST_HEADER+PHYSICAL_TEST_PASS, ",62,0.1,", ",0,0.1,");
	_ = write_lane(path, 1, invalid);
	testing.expect_value(t, results.dataset_open(&dataset, path, "contact_islands").status, results.Status.Invalid_Measurement);
}

focused_query_fixture :: proc(group, components: string, repetitions, warmup: int, elapsed: f64, worker: int = 1) -> string
{
	header: strings.Builder;
	row: strings.Builder;
	fmt.sbprintf(&header, "worker_count,query_count_per_operation,case_status,metric_status,physics_elapsed_ms,benchmark_components");
	fmt.sbprintf(&row, "%d,%d,ok,ok,%.9f,%s", worker, u64(repetitions)*8192, elapsed, components);
	routes: [4]string = {"convex", "compound", "mesh", "native_custom"};
	operations: [12]string = {"ray_closest", "ray_filtered", "ray_all", "sweep_closest", "sweep_all", "geometric_overlap", "direct_collision", "collision_batch", "closest_point", "shape_distance", "depenetration", "overlap_any"};
	for route in routes
	{
		for operation in operations[:8]
		{
			fmt.sbprintf(&header, ",%s_%s_ms,%s_%s_hits,%s_%s_checksum", route, operation, route, operation, route, operation);
			if group == fmt.tprintf("%s.%s", route, operation)
			{
				fmt.sbprintf(&row, ",%.9f,%d,24", elapsed, u64(repetitions)*8192);
			}
			else
			{
				strings.write_string(&row, ",excluded,excluded,excluded");
			}
		}
	}
	strings.write_string(&header, ",cq01_state");
	strings.write_string(&row, ",Excluded");
	if components == "all"
	{
		strings.write_string(&header, ",cq01_elapsed_ms");
		strings.write_string(&row, ",excluded");
		for route in routes
		{
			for operation in operations[8:]
			{
				fmt.sbprintf(&header, ",%s_%s_ms,%s_%s_hits,%s_%s_checksum", route, operation, route, operation, route, operation);
				if group == fmt.tprintf("%s.%s", route, operation)
				{
					fmt.sbprintf(&row, ",%.9f,%d,24", elapsed, u64(repetitions)*8192);
				}
				else
				{
					strings.write_string(&row, ",excluded,excluded,excluded");
				}
			}
		}
	}
	strings.write_string(&header, ",precision,query_group,query_repetitions,query_warmup_repetitions");
	fmt.sbprintf(&row, ",float32,%s,%d,%d", group, repetitions, warmup);
	return fmt.aprintf("%s\n%s\n", strings.to_string(header), strings.to_string(row));
}
