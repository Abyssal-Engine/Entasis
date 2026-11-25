#+test
package benchmark_report

import results "entasis_tools:benchmark/results"
import "core:fmt"
import "core:mem"
import "core:path/filepath"
import "core:strings"
import "core:testing"

@(test)
valid_multi_lane_aggregation_and_deterministic_markdown :: proc(t: ^testing.T)
{
	test_allocator := context.allocator;
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	path, directory_status := test_directory("entasis-benchmark-report-valid");
	header := "case_status,metric_status,physics_elapsed_ms,package_value\n";
	first_write_status := write_lane(path, 1, fmt.aprintf("%sok,ok,10,a\nok,ok,30,b\n", header));
	second_write_status := write_lane(path, 2, fmt.aprintf("%sok,ok,8,c\nok,ok,22,d\n", header));
	workers := []int{1, 2};
	request := test_request(path, workers, 2);
	result := results.collect_summaries(request);
	summary_count := len(result.summaries);
	first_median, second_median := f64(0), f64(0);
	deterministic, expected_row := Test_Flag.Disabled, Test_Flag.Disabled;
	if result.status == .Ok && summary_count == 2
	{
		first_median = result.summaries[0].median;
		second_median = result.summaries[1].median;
		first := render_markdown(request, result.summaries[:]);
		second := render_markdown(request, result.summaries[:]);
		if first == second
		{
			deterministic = .Enabled;
		}
		if strings.contains(first, "| 2 | 2 | 15.000000 | 8.000000 | 22.000000 | 1.333333x |")
		{
			expected_row = .Enabled;
		}
	}
	context.allocator = test_allocator;
	test_directory_remove(path);
	mem.dynamic_arena_destroy(&arena);
	testing.expect_value(t, directory_status, results.Status.Ok);
	testing.expect_value(t, first_write_status, results.Status.Ok);
	testing.expect_value(t, second_write_status, results.Status.Ok);
	testing.expect_value(t, result.status, results.Status.Ok);
	testing.expect_value(t, summary_count, 2);
	testing.expect_value(t, first_median, f64(20));
	testing.expect_value(t, second_median, f64(15));
	testing.expect_value(t, deterministic, Test_Flag.Enabled);
	testing.expect_value(t, expected_row, Test_Flag.Enabled);
}

@(test)
compiler_metadata_omits_executable_paths :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	versions: [3]string = {
		`C:\Build Tools\Odin\odin.exe version dev-test:123abc`,
		"/opt/compiler/odin version dev-test:123abc",
		"dev-test:123abc",
	};
	for version in versions
	{
		request: results.Request = test_request("", nil, 1);
		request.compiler_version = version;
		markdown: string = render_markdown(request, {{worker_count=1, sample_count=1, median=1, minimum=1, maximum=1,
			primary_unit="ms/process total", primary_divisor=1}});
		testing.expect(t, strings.contains(markdown, "- Odin compiler: `dev-test:123abc`\n"));
		testing.expect(t, !strings.contains(markdown, `C:\Build Tools`));
		testing.expect(t, !strings.contains(markdown, "/opt/compiler"));
	}
}

@(test)
even_and_odd_sample_median_and_range :: proc(t: ^testing.T)
{
	test_allocator := context.allocator;
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	path, directory_status := test_directory("entasis-benchmark-report-median");
	header := "case_status,metric_status,physics_elapsed_ms\n";
	even_write_status := write_lane(path, 1, fmt.aprintf("%sok,ok,4\nok,ok,1\nok,ok,3\nok,ok,2\n", header));
	lane_path, _ := filepath.join([]string{path, "workers-1.csv"});
	even_summary, even_result := results.summarize_csv(lane_path, 4, 1);
	odd_write_status := write_lane(path, 1, fmt.aprintf("%sok,ok,9\nok,ok,2\nok,ok,5\n", header));
	odd_summary, odd_result := results.summarize_csv(lane_path, 3, 1);
	context.allocator = test_allocator;
	test_directory_remove(path);
	mem.dynamic_arena_destroy(&arena);
	testing.expect_value(t, directory_status, results.Status.Ok);
	testing.expect_value(t, even_write_status, results.Status.Ok);
	testing.expect_value(t, even_result.status, results.Status.Ok);
	testing.expect_value(t, even_summary.median, f64(2.5));
	testing.expect_value(t, even_summary.minimum, f64(1));
	testing.expect_value(t, even_summary.maximum, f64(4));
	testing.expect_value(t, odd_write_status, results.Status.Ok);
	testing.expect_value(t, odd_result.status, results.Status.Ok);
	testing.expect_value(t, odd_summary.median, f64(5));
	testing.expect_value(t, odd_summary.minimum, f64(2));
	testing.expect_value(t, odd_summary.maximum, f64(9));
}

@(test)
missing_duplicate_unexpected_lanes_and_wrong_rows_are_rejected :: proc(t: ^testing.T)
{
	test_allocator := context.allocator;
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	missing_path, missing_directory_status := test_directory("entasis-benchmark-report-missing");
	unexpected_path, unexpected_directory_status := test_directory("entasis-benchmark-report-unexpected");
	rows_path, rows_directory_status := test_directory("entasis-benchmark-report-rows");
	header := "case_status,metric_status,physics_elapsed_ms\n";
	workers := []int{1, 2};
	missing_write_status := write_lane(missing_path, 1, fmt.aprintf("%sok,ok,1\n", header));
	missing_request := test_request(missing_path, workers, 1);
	missing_status := results.collect_summaries(missing_request).status;
	_ = write_lane(unexpected_path, 1, fmt.aprintf("%sok,ok,1\n", header));
	unexpected_write_status := write_lane(unexpected_path, 3, fmt.aprintf("%sok,ok,1\n", header));
	unexpected_request := test_request(unexpected_path, workers, 1);
	unexpected_status := results.collect_summaries(unexpected_request).status;
	_ = write_lane(rows_path, 1, fmt.aprintf("%sok,ok,1\n", header));
	row_write_status := write_lane(rows_path, 2, fmt.aprintf("%sok,ok,1\nok,ok,2\n", header));
	rows_request := test_request(rows_path, workers, 1);
	row_count_status := results.collect_summaries(rows_request).status;
	duplicate_workers := []int{1, 1};
	duplicate_request := test_request(rows_path, duplicate_workers, 1);
	duplicate_status := results.collect_summaries(duplicate_request).status;
	context.allocator = test_allocator;
	test_directory_remove(missing_path);
	test_directory_remove(unexpected_path);
	test_directory_remove(rows_path);
	mem.dynamic_arena_destroy(&arena);
	testing.expect_value(t, missing_directory_status, results.Status.Ok);
	testing.expect_value(t, unexpected_directory_status, results.Status.Ok);
	testing.expect_value(t, rows_directory_status, results.Status.Ok);
	testing.expect_value(t, missing_write_status, results.Status.Ok);
	testing.expect_value(t, missing_status, results.Status.Missing_Lane);
	testing.expect_value(t, unexpected_write_status, results.Status.Ok);
	testing.expect_value(t, unexpected_status, results.Status.Unexpected_Lane);
	testing.expect_value(t, row_write_status, results.Status.Ok);
	testing.expect_value(t, row_count_status, results.Status.Invalid_Row_Count);
	testing.expect_value(t, duplicate_status, results.Status.Invalid_Arguments);
}

@(test)
required_columns_statuses_and_measurements_are_rejected :: proc(t: ^testing.T)
{
	test_allocator := context.allocator;
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	path, directory_status := test_directory("entasis-benchmark-report-values");
	workers := []int{1};
	request := test_request(path, workers, 1);
	missing_write_status := write_lane(path, 1, "case_status,metric_status\nok,ok\n");
	missing_header_status := results.collect_summaries(request).status;
	duplicate_write_status := write_lane(path, 1, "case_status,case_status,metric_status,physics_elapsed_ms\nok,ok,ok,1\n");
	duplicate_header_status := results.collect_summaries(request).status;
	status_write_status := write_lane(path, 1, "case_status,metric_status,physics_elapsed_ms\nfailed,ok,1\n");
	invalid_status := results.collect_summaries(request).status;
	invalid_values := []string{"nan", "inf", "0", "-1", "invalid"};
	measurement_statuses: [5]results.Status;
	for invalid_value, index in invalid_values
	{
		rows := fmt.aprintf("case_status,metric_status,physics_elapsed_ms\nok,ok,%s\n", invalid_value);
		_ = write_lane(path, 1, rows);
		measurement_statuses[index] = results.collect_summaries(request).status;
	}
	context.allocator = test_allocator;
	test_directory_remove(path);
	mem.dynamic_arena_destroy(&arena);
	testing.expect_value(t, directory_status, results.Status.Ok);
	testing.expect_value(t, missing_write_status, results.Status.Ok);
	testing.expect_value(t, missing_header_status, results.Status.Invalid_Header);
	testing.expect_value(t, duplicate_write_status, results.Status.Ok);
	testing.expect_value(t, duplicate_header_status, results.Status.Invalid_Header);
	testing.expect_value(t, status_write_status, results.Status.Ok);
	testing.expect_value(t, invalid_status, results.Status.Invalid_Status);
	for measurement_status in measurement_statuses
	{
		testing.expect_value(t, measurement_status, results.Status.Invalid_Measurement);
	}
}

@(test)
required_cli_values_and_command_count_are_rejected :: proc(t: ^testing.T)
{
	blank_provenance_args := []string{
		"benchmark_report",
		"--source", "missing-source",
		"--package", "box_container_pile_10k",
		"--configuration", "release",
		"--runs", "1",
		"--workers", "1",
		"--compiler-version", "dev-test",
		"--operating-system", "",
		"--processor", "Test CPU",
		"--logical-processors", "8",
		"--command", "./scripts/run_benchmark.sh",
	};
	_, blank_status := parse_cli(blank_provenance_args);
	empty_first_command_args := []string{
		"benchmark_report",
		"--source", "missing-source",
		"--package", "box_container_pile_10k",
		"--configuration", "release",
		"--runs", "1",
		"--workers", "1",
		"--compiler-version", "dev-test",
		"--operating-system", "Test OS",
		"--processor", "Test CPU",
		"--logical-processors", "8",
		"--command", "",
		"--command", "./scripts/run_benchmark.sh",
	};
	_, duplicate_status := parse_cli(empty_first_command_args);
	testing.expect_value(t, blank_status, results.Status.Invalid_Arguments);
	testing.expect_value(t, duplicate_status, results.Status.Invalid_Arguments);
	valid: []string = {"benchmark_report", "--source", "unused", "--package", "query_extensions", "--configuration", "release", "--runs", "1", "--workers", "1", "--compiler-version", "test", "--operating-system", "test", "--processor", "test", "--logical-processors", "8", "--command", "test"};
	for options in ([][]string{
		{"--query-group", "convex.ray_all", "--query-repetitions", "2", "--query-warmup-repetitions", "3"},
		{"--query-group", "mesh.shape_distance", "--components", "all"},
	})
	{
		args: [dynamic]string;
		append(&args, ..valid);
		append(&args, ..options);
		_, status := parse_cli(args[:]);
		testing.expect_value(t, status, results.Status.Ok);
		delete(args);
	}
	for options in ([][]string{
		{"--query-group"}, {"--query-group", ""},
		{"--query-group", "convex.ray_all", "--query-group", "convex.ray_all"},
		{"--query-group", "convex.ray_all", "--query-repetitions", "0"},
		{"--query-group", "convex.ray_all", "--query-repetitions", "99999999999999999999999"},
		{"--query-group", "convex.ray_all", "--query-warmup-repetitions", "+2"},
		{"--query-group", "convex.unknown"}, {"--query-group", "mesh.shape_distance", "--components", "common"},
		{"--query-repetitions", "2"}, {"--query-family", "ray"}, {"--measured-batches", "2"},
	})
	{
		args: [dynamic]string;
		append(&args, ..valid);
		append(&args, ..options);
		_, status := parse_cli(args[:]);
		testing.expect(t, status != .Ok);
		delete(args);
	}

}

@(test)
parameterized_rows_require_matching_configuration :: proc(t: ^testing.T)
{
 arena: mem.Dynamic_Arena;
 mem.dynamic_arena_init(&arena);
 defer mem.dynamic_arena_destroy(&arena);
 context.allocator = mem.dynamic_arena_allocator(&arena);
 path, _ := test_directory("entasis-parameter-rows");
 defer test_directory_remove(path);
 header := "case_status,metric_status,physics_elapsed_ms,worker_count,step_index,benchmark_parameters\n";
 for rows in ([]string{
  "ok,ok,10,1,10,a\nok,ok,20,1,10,b\n",
  "ok,ok,10,1,10,a\nok,ok,20,1,11,a\n",
  "ok,ok,10,1,10,a\nok,ok,20,2,10,a\n",
  "ok,ok,10,1,10,\nok,ok,20,1,10,\n",
 })
 {
  testing.expect_value(t, write_lane(path, 1, fmt.aprintf("%s%s", header, rows)), results.Status.Ok);
  request := test_request(path, {1}, 2);
  request.package_name = "container";
  request.variant = "box-default";
  result := results.collect_summaries(request);
  testing.expect_value(t, result.status, results.Status.Invalid_Measurement);
 }
 testing.expect_value(t, write_lane(path, 1, "case_status,metric_status,physics_elapsed_ms\nok,ok,10\n"), results.Status.Ok);
 request := test_request(path, {1}, 1);
 request.package_name = "container";
 request.variant = "box-default";
 result := results.collect_summaries(request);
 testing.expect_value(t, result.status, results.Status.Invalid_Header);
}

@(test)
parameterized_lanes_require_matching_configuration :: proc(t: ^testing.T)
{
 arena: mem.Dynamic_Arena;
 mem.dynamic_arena_init(&arena);
 defer mem.dynamic_arena_destroy(&arena);
 context.allocator = mem.dynamic_arena_allocator(&arena);
 path, _ := test_directory("entasis-parameter-lanes");
 defer test_directory_remove(path);
 header := "case_status,metric_status,physics_elapsed_ms,worker_count,step_index,benchmark_parameters\n";
 testing.expect_value(t, write_lane(path, 1, fmt.aprintf("%sok,ok,10,1,10,a\n", header)), results.Status.Ok);
 for row in ([]string{"ok,ok,5,2,10,b\n", "ok,ok,5,2,11,a\n"})
 {
  testing.expect_value(t, write_lane(path, 2, fmt.aprintf("%s%s", header, row)), results.Status.Ok);
  request := test_request(path, {1, 2}, 1);
  request.package_name = "pyramid";
  request.variant = "spheres";
  result := results.collect_summaries(request);
  testing.expect_value(t, result.status, results.Status.Invalid_Measurement);
 }
}

@(test)
parameterized_report_records_variant_settings_and_step_mean :: proc(t: ^testing.T)
{
 arena: mem.Dynamic_Arena;
 mem.dynamic_arena_init(&arena);
 defer mem.dynamic_arena_destroy(&arena);
 context.allocator = mem.dynamic_arena_allocator(&arena);
 path, _ := test_directory("entasis-parameter-report");
 defer test_directory_remove(path);
 header := "case_status,metric_status,physics_elapsed_ms,worker_count,step_index,benchmark_parameters\n";
 testing.expect_value(t, write_lane(path, 1, fmt.aprintf("%sok,ok,10,1,10,shape=sphere;steps=10\nok,ok,30,1,10,shape=sphere;steps=10\n", header)), results.Status.Ok);
 request := test_request(path, {1}, 2);
 request.package_name = "contact_islands";
 request.variant = "sphere-small";
 request.command = "run_benchmark.sh --package contact_islands --shape sphere --variant sphere-small";
 result := generate_report(request);
 testing.expect_value(t, result.status, results.Status.Ok);
 testing.expect(t, strings.contains(result.markdown, "Variant: `sphere-small`"));
 testing.expect(t, strings.contains(result.markdown, "shape=sphere;steps=10"));
 testing.expect(t, strings.contains(result.markdown, "| 1 | 2 | 2.000000 | 1.000000 | 3.000000 | 1.000000x |"));
 testing.expect(t, strings.contains(result.markdown, request.command));
 testing.expect(t, strings.contains(result.markdown, "Average is the arithmetic mean across process samples"));
 testing.expect_value(t, strings.count(result.markdown, "| Workers | Samples | Average ms/step |"), 1);
 testing.expect(t, !strings.contains(result.markdown, "| Workers | Average ms/step |"));
}
