#+test
package benchmark_report

import results "entasis_tools:benchmark/results"
import "core:fmt"
import "core:mem"
import "core:strings"
import "core:testing"

contact_report_fixture :: proc(
	input: string, elapsed: []f64, status: string = "pass", failures: int = 0,
	latencies: [][3]f64 = {{0.5, 1.5, 2}, {0.75, 1.75, 2.5}},
) -> string
{
	builder: strings.Builder;
	strings.builder_init(&builder);
	strings.write_string(&builder, "case_status,metric_status,worker_count,measured_passes,warmup_passes,fixed_elapsed_ms,pass_ms,contact_input,contact_points,point_updates,physics_status,quality_coverage,quality_failures,residual_max_mps,residual_rms_mps,residual_p95_mps,negative_impulse_max,friction_violation_max,twist_violation_max,ms_per_1000_point_updates,processor_affinity,call_p50_ms,call_p95_ms,call_max_ms,precision,benchmark_parameters\n");
	for value, index in elapsed
	{
		fmt.sbprintf(&builder, "ok,ok,1,100,10,%.9f,%.9f,\"%s\",1000,400000,%s,100,%d,0.2,0.1,0.15,0,0,0,%.9f,16777216,%.9f,%.9f,%.9f,float32,workload=solver_contact_work;region=solver-stage;substeps=4;velocity-iterations=1;timestep-hz=60\n",
			value, value/100, input, status, failures, value/400, latencies[index][0], latencies[index][1], latencies[index][2]);
	}
	return strings.to_string(builder);
}

@(test)
contact_work_report_uses_fixed_timing_and_quality :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	baseline, candidate: string;
	bs, cs: results.Status;
	baseline, bs = test_directory("entasis-contact-report-baseline");
	candidate, cs = test_directory("entasis-contact-report-candidate");
	testing.expect_value(t, bs, results.Status.Ok);
	testing.expect_value(t, cs, results.Status.Ok);
	defer test_directory_remove(baseline);
	defer test_directory_remove(candidate);
	input: string = "C:/common/contact; trial/accepted.step300.bin";
	testing.expect_value(t, write_lane(baseline, 1, contact_report_fixture(input, {100, 120}, latencies={{0.5, 1.5, 2.5}, {0.75, 2, 3}})), results.Status.Ok);
	testing.expect_value(t, write_lane(candidate, 1, contact_report_fixture(input, {80, 96}, latencies={{0.25, 1, 1.5}, {0.5, 1.5, 2}})), results.Status.Ok);
	request: results.Request = test_request(candidate, {1}, 2);
	request.package_name, request.baseline_source = "solver_contact_work", baseline;
	result: results.Outcome = results.collect_summaries(request);
	testing.expect_value(t, result.status, results.Status.Ok);
	if result.status != .Ok
	{
		return;
	}
	summary: results.Lane_Summary = result.summaries[0];
	testing.expect_value(t, summary.measured_passes, 100);
	testing.expect_value(t, summary.median/f64(summary.measured_passes), f64(0.88));
	testing.expect_value(t, summary.contact.updates, i64(400000));
	testing.expect_value(t, summary.contact.covered, 200);
	testing.expect_value(t, summary.contact.residual_max, f64(0.2));
	testing.expect_value(t, summary.contact.input, input);
	testing.expect_value(t, summary.contact.call_p50_median_ms, f64(0.375));
	testing.expect_value(t, summary.contact.call_p95_median_ms, f64(1.25));
	testing.expect_value(t, summary.contact.call_max_ms, f64(2));
	testing.expect_value(t, result.paired_summaries[0].gain, f64(0.2));
	markdown: string = render_markdown(request, result.summaries[:]);
	testing.expect(t, strings.contains(markdown, "ms/1000 point updates"));
	testing.expect(t, strings.contains(markdown, "0.220000000"));
	testing.expect(t, strings.contains(markdown, "Worst call RMS m/s"));
	testing.expect(t, strings.contains(markdown, "own final-substep equations"));
	testing.expect(t, strings.contains(markdown, "Median process call p95 ms"));
	testing.expect(t, strings.contains(markdown, "| 1 | 0.375000000 | 1.250000000 | 2.000000000 |"));
	testing.expect(t, strings.contains(markdown, "not pooled-call quantiles"));
	comparison: string = render_paired_comparison(request, result.paired_summaries[:]);
	testing.expect(t, strings.contains(comparison, "| Threads | Baseline ms/solve | Candidate ms/solve | Gain % |"));
	testing.expect(t, strings.contains(comparison, "| 1 | 1.100000000 | 0.880000000 | 20.000000 |"));
	testing.expect(t, strings.contains(comparison, "| 1 | 0.275000000 | 0.220000000 | 20.000000 |"));
	testing.expect(t, strings.contains(comparison, "| 1 | baseline | 200 | 0 |"));
	testing.expect(t, strings.contains(comparison, "| 1 | candidate | 200 | 0 |"));
	testing.expect(t, strings.contains(comparison, "| Negative impulse N s |"));
	testing.expect(t, strings.contains(comparison, "| 1 | baseline | 0.625000000 | 1.750000000 | 3.000000000 |"));
	testing.expect(t, strings.contains(comparison, "| 1 | candidate | 0.375000000 | 1.250000000 | 2.000000000 |"));
}

@(test)
contact_work_report_rejects_mismatched_or_incomplete_inputs :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	context.allocator = mem.dynamic_arena_allocator(&arena);
	baseline, candidate: string;
	bs, cs: results.Status;
	baseline, bs = test_directory("entasis-contact-reject-baseline");
	candidate, cs = test_directory("entasis-contact-reject-candidate");
	testing.expect_value(t, bs, results.Status.Ok);
	testing.expect_value(t, cs, results.Status.Ok);
	defer test_directory_remove(baseline);
	defer test_directory_remove(candidate);
	input: string = "C:/common/contact; trial/accepted.step300.bin";
	base: string = contact_report_fixture(input, {100, 120});
	testing.expect_value(t, write_lane(baseline, 1, base), results.Status.Ok);
	request: results.Request = test_request(candidate, {1}, 2);
	request.package_name, request.baseline_source = "solver_contact_work", baseline;
	for change in ([5][2]string{{"accepted.step300", "r02-pairs.step300"}, {"400000", "400001"}, {"substeps=4", "substeps=3"}, {"16777216", "4294967295"}, {",100,0,", ",99,0,"}})
	{
		changed: string;
		changed, _ = strings.replace_all(base, change[0], change[1]);
		testing.expect_value(t, write_lane(candidate, 1, changed), results.Status.Ok);
		testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Measurement);
	}
	missing: string;
	missing, _ = strings.replace_all(base, "call_p95_ms", "missing_call_p95");
	testing.expect_value(t, write_lane(candidate, 1, missing), results.Status.Ok);
	testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Header);
	for change in ([5][2]string{{"0.500000000", "nan"}, {"1.500000000", "inf"}, {"0.500000000", "-0.500000000"}, {"0.500000000", "1.600000000"}, {"2.000000000", "1.000000000"}})
	{
		changed: string;
		changed, _ = strings.replace_all(base, change[0], change[1]);
		testing.expect_value(t, write_lane(candidate, 1, changed), results.Status.Ok);
		testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Measurement);
	}
	testing.expect_value(t, write_lane(candidate, 1, contact_report_fixture(input, {100, 120}, latencies={{0.2, 0.4, 0.8}, {0.3, 0.5, 0.9}})), results.Status.Ok);
	testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Measurement);
	separator: int = strings.index_byte(base, '\n');
	testing.expect_value(t, write_lane(candidate, 1, base[:separator+1]), results.Status.Ok);
	testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Row_Count);
	testing.expect_value(t, write_lane(candidate, 1, contact_report_fixture(input, {80, 96}, "fail", 1)), results.Status.Ok);
	failed: results.Outcome = results.collect_summaries(request);
	testing.expect_value(t, failed.status, results.Status.Ok);
	if failed.status == .Ok
	{
		testing.expect_value(t, failed.summaries[0].contact.failed, 2);
		testing.expect(t, strings.contains(render_markdown(request, failed.summaries[:]), "Hard-failed calls"));
	}
}
