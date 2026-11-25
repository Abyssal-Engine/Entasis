#+test
package benchmark_report

import results "entasis_tools:benchmark/results"
import "base:runtime"
import "core:fmt"
import "core:mem"
import "core:os"
import "core:path/filepath"
import "core:strings"
import "core:testing"

@(test)
paired_gain_interval_is_reproducible :: proc(t: ^testing.T)
{
	baseline: [5]f64 = {100, 200, 300, 400, 500};
	candidate: [5]f64 = {90, 220, 240, 380, 500};
	a, b: results.Paired_Summary;
	status: results.Status;
	a, status = results.paired_gain_interval(baseline[:], candidate[:]);
	testing.expect_value(t, status, results.Status.Ok);
	b, status = results.paired_gain_interval(baseline[:], candidate[:]);
	testing.expect_value(t, status, results.Status.Ok);
	testing.expect_value(t, a, b);
	testing.expect_value(t, a.gain, f64(0.05));
	testing.expect_value(t, a.lower, f64(-0.1));
	testing.expect_value(t, a.upper, f64(0.2));
	_, status = results.paired_gain_interval({1}, {});
	testing.expect_value(t, status, results.Status.Invalid_Row_Count);
	_, status = results.paired_gain_interval({0}, {1});
	testing.expect_value(t, status, results.Status.Invalid_Measurement);
}

@(test)
paired_comparison_rejects_mismatched_or_incomplete_arms :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	baseline_path: string;
	candidate_path: string;
	directory_status: results.Status;
	baseline_path, directory_status = test_directory("entasis-paired-baseline");
	testing.expect_value(t, directory_status, results.Status.Ok);
	defer test_directory_remove(baseline_path);
	candidate_path, directory_status = test_directory("entasis-paired-candidate");
	testing.expect_value(t, directory_status, results.Status.Ok);
	defer test_directory_remove(candidate_path);
	header: string = "case_status,metric_status,physics_elapsed_ms,worker_count,step_index,benchmark_parameters,benchmark_components\n";
	baseline_rows: string = strings.concatenate({header, "ok,ok,100,1,300,shape=box,common\nok,ok,200,1,300,shape=box,common\n"});
	candidate_rows: string = strings.concatenate({header, "ok,ok,90,1,300,shape=box,common\nok,ok,220,1,300,shape=box,common\n"});
	testing.expect_value(t, write_lane(baseline_path, 1, baseline_rows), results.Status.Ok);
	testing.expect_value(t, write_lane(candidate_path, 1, candidate_rows), results.Status.Ok);
	request: results.Request = test_request(candidate_path, {1}, 2);
	request.package_name = "container";
	request.variant = "fixture";
	request.baseline_source = baseline_path;
	result: results.Outcome = results.collect_summaries(request);
	testing.expect_value(t, result.status, results.Status.Ok);
	testing.expect_value(t, len(result.paired_summaries), 1);
	if result.status == .Ok && len(result.paired_summaries) == 1
	{
		testing.expect_value(t, result.paired_summaries[0].gain, f64(0));
	}
	mismatched_rows: [3]string = {
		strings.concatenate({header, "ok,ok,90,1,300,shape=sphere,common\nok,ok,220,1,300,shape=sphere,common\n"}),
		strings.concatenate({header, "ok,ok,90,1,301,shape=box,common\nok,ok,220,1,301,shape=box,common\n"}),
		strings.concatenate({header, "ok,ok,90,1,300,shape=box,all\nok,ok,220,1,300,shape=box,all\n"}),
	};
	for rows in mismatched_rows
	{
		testing.expect_value(t, write_lane(candidate_path, 1, rows), results.Status.Ok);
		single: results.Request = request;
		single.baseline_source = "";
		testing.expect_value(t, results.collect_summaries(single).status, results.Status.Ok);
		single.source_directory = baseline_path;
		testing.expect_value(t, results.collect_summaries(single).status, results.Status.Ok);
		testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Measurement);
	}
	testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({header, "ok,ok,90,1,300,shape=box,common\n"})), results.Status.Ok);
	testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Row_Count);
	testing.expect_value(t, write_lane(candidate_path, 1, candidate_rows), results.Status.Ok);
	baseline_file: string;
	join_error: runtime.Allocator_Error;
	baseline_file, join_error = filepath.join({baseline_path, "workers-1.csv"});
	testing.expect_value(t, join_error, runtime.Allocator_Error(nil));
	testing.expect_value(t, os.remove(baseline_file), os.Error(nil));
	testing.expect_value(t, results.collect_summaries(request).status, results.Status.Missing_Lane);
}

@(test)
paired_report_preserves_append_order_and_baseline_worker_contract :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	baseline_path: string;
	candidate_path: string;
	directory_status: results.Status;
	baseline_path, directory_status = test_directory("entasis-paired-workers-baseline");
	testing.expect_value(t, directory_status, results.Status.Ok);
	defer test_directory_remove(baseline_path);
	candidate_path, directory_status = test_directory("entasis-paired-workers-candidate");
	testing.expect_value(t, directory_status, results.Status.Ok);
	defer test_directory_remove(candidate_path);
	header: string = "case_status,metric_status,physics_elapsed_ms,worker_count,step_index,benchmark_parameters\n";
	for worker in ([2]int{1, 2})
	{
		testing.expect_value(t, write_lane(baseline_path, worker, fmt.aprintf("%sok,ok,100,%d,300,shape=box\nok,ok,200,%d,300,shape=box\n", header, worker, worker)), results.Status.Ok);
		testing.expect_value(t, write_lane(candidate_path, worker, fmt.aprintf("%sok,ok,190,%d,300,shape=box\nok,ok,110,%d,300,shape=box\n", header, worker, worker)), results.Status.Ok);
	}
	request: results.Request = test_request(candidate_path, {1, 2}, 2);
	request.package_name = "container";
	request.variant = "fixture";
	request.baseline_source = baseline_path;
	result: results.Outcome = generate_report(request);
	testing.expect_value(t, result.status, results.Status.Ok);
	if result.status == .Ok
	{
		testing.expect(t, strings.contains(result.markdown, "| 1 | 2 | -22.500000 |"));
		testing.expect(t, strings.contains(result.markdown, "| 2 | 2 | -22.500000 |"));
	}
	testing.expect_value(t, write_lane(baseline_path, 2, strings.concatenate({header, "ok,ok,100,2,300,shape=sphere\nok,ok,200,2,300,shape=sphere\n"})), results.Status.Ok);
	testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Measurement);
	testing.expect_value(t, write_lane(baseline_path, 2, strings.concatenate({header, "ok,ok,100,2,300,shape=box\nok,ok,200,2,300,shape=box\n"})), results.Status.Ok);
	testing.expect_value(t, write_lane(baseline_path, 3, strings.concatenate({header, "ok,ok,100,3,300,shape=box\nok,ok,200,3,300,shape=box\n"})), results.Status.Ok);
	testing.expect_value(t, results.collect_summaries(request).status, results.Status.Unexpected_Lane);
}

@(test)
paired_reports_support_explicit_solver_workloads :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	baseline_path: string;
	candidate_path: string;
	directory_status: results.Status;
	baseline_path, directory_status = test_directory("entasis-paired-solver-baseline");
	testing.expect_value(t, directory_status, results.Status.Ok);
	defer test_directory_remove(baseline_path);
	candidate_path, directory_status = test_directory("entasis-paired-solver-candidate");
	testing.expect_value(t, directory_status, results.Status.Ok);
	defer test_directory_remove(candidate_path);
	request: results.Request = test_request(candidate_path, {1}, 2);
	request.baseline_source = baseline_path;
	for package_name in ([2]string{"solver_joint_angular", "solver_fixed_work"})
	{
		request.package_name = package_name;
		header: string = "case_status,metric_status,physics_elapsed_ms,worker_count,step_index,benchmark_parameters\n" if package_name == "solver_joint_angular" else "case_status,metric_status,fixed_elapsed_ms,worker_count,measured_passes,benchmark_parameters\n";
		testing.expect_value(t, write_lane(baseline_path, 1, strings.concatenate({header, "ok,ok,100,1,300,fixture\nok,ok,200,1,300,fixture\n"})), results.Status.Ok);
		testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({header, "ok,ok,90,1,300,fixture\nok,ok,220,1,300,fixture\n"})), results.Status.Ok);
		result: results.Outcome = results.collect_summaries(request);
		testing.expect_value(t, result.status, results.Status.Ok);
		if result.status == .Ok && package_name == "solver_fixed_work"
		{
			testing.expect_value(t, result.summaries[0].measured_steps, 0);
			testing.expect_value(t, result.summaries[0].measured_passes, 300);
			testing.expect_value(t, result.summaries[0].median/f64(result.summaries[0].measured_passes), f64(155)/300);
		}
	}
}

@(test)
paired_headlines_use_average_cost_gain :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	baseline, candidate: string;
	bs, cs: results.Status;
	baseline, bs = test_directory("entasis-average-gain-baseline");
	candidate, cs = test_directory("entasis-average-gain-candidate");
	testing.expect_value(t, bs, results.Status.Ok);
	testing.expect_value(t, cs, results.Status.Ok);
	defer test_directory_remove(baseline);
	defer test_directory_remove(candidate);
	totals: [2][5]f64 = {{100, 100, 100, 100, 1000}, {110, 110, 110, 110, 110}};
	latencies: [5][3]f64 = {{0.5, 12, 20}, {0.5, 12, 20}, {0.5, 12, 20}, {0.5, 12, 20}, {0.5, 12, 20}};
	for package_name in ([2]string{"solver_contact_work", "solver_fixed_work"})
	{
		for arm: int = 0; arm < len(totals); arm += 1
		{
			elapsed: [5]f64 = totals[arm];
			rows: string;
			if package_name == "solver_contact_work"
			{
				rows = contact_report_fixture("C:/common/accepted.step300.bin", elapsed[:], latencies=latencies[:]);
			}
			else
			{
				builder: strings.Builder;
				strings.builder_init(&builder);
				strings.write_string(&builder, "case_status,metric_status,worker_count,case,bodies,admitted_units,work_units,measured_passes,warmup_passes,fixed_elapsed_ms,pass_ms,physics_status,quality_coverage,quality_failures,residual_max_mps,residual_rms_mps,residual_p95_mps,precision,benchmark_parameters\n");
				for value in elapsed
				{
					fmt.sbprintf(&builder, "ok,ok,1,convex,10000,20000,8000000,100,10,%.9f,%.9f,pass,100,0,0.1,0.05,0.08,float32,workload=solver_fixed_work;region=prepare-and-native-solver;substeps=4\n", value, value/100);
				}
				rows = strings.to_string(builder);
			}
			testing.expect_value(t, write_lane(baseline if arm == 0 else candidate, 1, rows), results.Status.Ok);
		}
		request: results.Request = test_request(candidate, {1}, 5);
		request.package_name, request.baseline_source = package_name, baseline;
		result: results.Outcome = generate_report(request);
		testing.expect(t, result.status == .Ok, result.diagnostic);
		if result.status != .Ok
		{
			continue;
		}
		paired: results.Paired_Summary = result.paired_summaries[0];
		testing.expect(t, abs(result.summaries[0].mean/f64(100)-1.1) < 1e-12);
		testing.expect_value(t, paired.gain, f64(-0.1));
		if package_name == "solver_contact_work"
		{
			testing.expect(t, abs(paired.baseline_ms_per_call-2.8) < 1e-12);
			testing.expect(t, abs(paired.candidate_ms_per_call-1.1) < 1e-12);
		}
		else
		{
			testing.expect_value(t, paired.metric_count, 1);
			testing.expect_value(t, paired.metrics[0].unit, "ms/solve");
			testing.expect(t, abs(paired.metrics[0].baseline-2.8) < 1e-12);
			testing.expect(t, abs(paired.metrics[0].candidate-1.1) < 1e-12);
			testing.expect(t, abs(paired.metrics[0].gain+0.1) < 1e-12);
		}
		comparison: string = result.markdown;
		testing.expect_value(t, strings.count(comparison, "## Paired comparison"), 1);
		testing.expect_value(t, strings.count(comparison, "| Threads | Baseline ms/solve | Candidate ms/solve | Gain % |"), 1);
		testing.expect(t, !strings.contains(comparison, "| Workers | Samples | Average"));
		testing.expect(t, !strings.contains(comparison, "| Threads | Metric |"));
		testing.expect_value(t, strings.count(comparison, "Measured passes per process: 100"), 1);
		boundary: int = strings.index(comparison, "<details><summary>Paired variation and intervals</summary>");
		if !testing.expect(t, boundary >= 0)
		{
			continue;
		}
		testing.expect(t, strings.contains(comparison[:boundary], "| Threads | Baseline ms/solve | Candidate ms/solve | Gain % |"));
		testing.expect(t, strings.contains(comparison[:boundary], "| 1 | 2.800000000 | 1.100000000 | 60.714286 |"));
		testing.expect(t, !strings.contains(comparison[:boundary], "-10.000000"));
		testing.expect(t, strings.contains(comparison[boundary:], "Median paired gain %"));
		testing.expect(t, strings.contains(comparison[boundary:], "different statistic from the average-cost headline gain"));
		testing.expect(t, strings.contains(comparison[boundary:], "| 1 | 5 | -10.000000 |"));
		if package_name == "solver_contact_work"
		{
			testing.expect(t, strings.contains(comparison, "| 1 | 0.700000000 | 0.275000000 | 60.714286 |"));
		}
		report_path: string;
		join_error: runtime.Allocator_Error;
		report_path, join_error = filepath.join({candidate, "README.md"});
		testing.expect_value(t, join_error, runtime.Allocator_Error(nil));
		testing.expect_value(t, os.remove(report_path), os.Error(nil));
	}
}
