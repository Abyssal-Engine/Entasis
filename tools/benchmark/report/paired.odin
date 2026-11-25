package benchmark_report

import results "entasis_tools:benchmark/results"

import "core:fmt"
import "core:strings"

render_destruction_quality :: proc(summaries: []results.Paired_Summary, workers: []int) -> string
{
	builder: strings.Builder;
	strings.builder_init(&builder);
	report_line(&builder, "## Once-only evolving-scene observations");
	report_line(&builder);
	report_line(&builder, "One process per arm observes physical outcomes and work. Raw scene timings are diagnostics. This sample count does not establish repeatability. Penetration magnitude and contact coverage criteria remain unassessed where the fixture does not measure them");
	report_line(&builder, "Physics phase totals cover all measured steps. The physics_p50_ns, physics_p95_ns, physics_p99_ns and physics_max_ns columns describe aftermath steps only. The frame_max_ns column is the maximum physics-plus-transaction cost across all measured step kinds, not GUI or application frame wall time");
	for summary, index in summaries
	{
		for arm, arm_index in ([2]string{"baseline", "candidate"})
		{
			domain: results.Domain_Work_Summary = summary.baseline_domain if arm_index == 0 else summary.candidate_domain;
			report_line(&builder);
			report_format_line(&builder, "### %s, workers %d, scene %s", arm, workers[index], domain.case_name);
			report_line(&builder);
			report_line(&builder, "| Observation | Value |");
			report_line(&builder, "| --- | ---: |");
			report_line(&builder, domain.observations);
		}
	}
	return strings.to_string(builder);
}

render_paired_comparison :: proc(request: results.Request, summaries: []results.Paired_Summary) -> string
{
	if len(summaries) > 0 && summaries[0].baseline_domain.control_mode == .Quality
	{
		return render_destruction_quality(summaries, request.workers);
	}
	builder: strings.Builder;
	strings.builder_init(&builder);
	report_line(&builder);
	report_line(&builder, "## Paired comparison");
	for summary, index in summaries
	{
		if summary.baseline_domain.api == ""
		{
			continue;
		}
		report_line(&builder);
		report_format_line(&builder, "Comparison arms: baseline %s/%s, candidate %s/%s", summary.baseline_domain.api, summary.baseline_domain.execution, summary.candidate_domain.api, summary.candidate_domain.execution);
		report_line(&builder, "Allocation observations use the same mutex-protected tracking allocator in both arms. Setup/reset and validation stay outside the domain timer. Lifecycle totals sum admission, execution, commit and retirement. This does not measure complete Slice/Citadel migration");
		if summary.baseline_domain.api == "lowlevel"
		{
			report_line(&builder, "Stage boundaries differ by API, so compare the total Session workflow cost against the minimal low-level consumer");
		}
		else if summary.baseline_domain.case_name == "lifecycle_fixed"
		{
			report_line(&builder, "Both arms measure the Session lifecycle workflow, preserving the same API services and stage boundaries");
		}
		report_line(&builder, "Session diagnostics sum each measured phase: owner_join_wait_ns is lane 0 finish to dispatch return, including callback epilogue and boundary return work, not pure OS wait. tail_worker_imbalance_ns sums max lane time minus mean active-lane time within each phase. Active lanes performed a job or damage/connectivity operation. Both are zero for W1 and unavailable for lowlevel. Timestamp, counting and reduction costs remain inside the Session execution timer");
		for domain, arm in ([2]results.Domain_Work_Summary{summary.baseline_domain, summary.candidate_domain})
		{
			report_format_line(&builder, "### Workers %d, %s", request.workers[index], "baseline" if arm == 0 else "candidate");
			report_line(&builder);
			report_line(&builder, "| Observation | Value |\n| --- | ---: |");
			report_line(&builder, domain.observations);
		}
	}
	report_line(&builder);
	report_line(&builder, "Costs are arithmetic means of process averages in the declared unit. Gain = 100*(baseline average-candidate average)/baseline average, calculated before rounding. Positive=better and negative=worse. Threads includes the caller. These results make no keep/reject decision");
	if len(summaries) > 0 && summaries[0].metric_count > 0
	{
		metrics: [64]results.Paired_Domain_Metric;
		metric_count: int;
		for &p in summaries
		{
			for m in p.metrics[:p.metric_count]
			{
				present: int;
				for existing in metrics[:metric_count]
				{
					if existing.name == m.name
					{
						present = 1;
						break;
					}
				}
				if present == 0
				{
					metrics[metric_count] = m;
					metric_count += 1;
				}
			}
		}
		for metric in metrics[:metric_count]
		{
			report_line(&builder);
			report_format_line(&builder, "### %s", metric.name);
			report_line(&builder);
			report_format_line(&builder, "| Threads | Baseline %s | Candidate %s | Gain %% |", metric.unit, metric.unit);
			report_line(&builder, "| ---: | ---: | ---: | ---: |");
			for worker, index in request.workers
			{
				p: results.Paired_Summary = summaries[index];
				for m in p.metrics[:p.metric_count]
				{
					if m.name == metric.name
					{
						report_format_line(&builder, "| %d | %.9f | %.9f | %.6f |", worker, m.baseline, m.candidate, 100*(m.baseline-m.candidate)/m.baseline);
						break;
					}
				}
			}
		}
	}
	if request.package_name == "solver_contact_work"
	{
		report_line(&builder);
		report_line(&builder, "| Threads | Baseline ms/solve | Candidate ms/solve | Gain % |");
		report_line(&builder, "| ---: | ---: | ---: | ---: |");
		for worker, index in request.workers
		{
			p: results.Paired_Summary = summaries[index];
			report_format_line(&builder, "| %d | %.9f | %.9f | %.6f |", worker,
				p.baseline_ms_per_call, p.candidate_ms_per_call, 100*(p.baseline_ms_per_call-p.candidate_ms_per_call)/p.baseline_ms_per_call);
		}
	}
	report_line(&builder);
	report_line(&builder, "<details><summary>Paired variation and intervals</summary>");
	report_line(&builder);
	report_line(&builder, "Supporting statistics use the median of CSV append-order paired percentage gains. The 95% percentile intervals describe that median paired gain, a different statistic from the average-cost headline gain. They use 10,000 paired bootstrap resamples with seed 230023");
	report_line(&builder);
	report_line(&builder, "| Threads | Pairs | Median paired gain % | 95% interval % | Median absolute paired gain % |");
	report_line(&builder, "| ---: | ---: | ---: | --- | ---: |");
	for worker, index in request.workers
	{
		p: results.Paired_Summary = summaries[index];
		report_format_line(&builder, "| %d | %d | %.6f | [%.6f, %.6f] | %.6f |", worker, request.run_count,
			p.gain*100, p.lower*100, p.upper*100, p.median_absolute_gain*100);
	}
	secondary_metric_count: int;
	for summary in summaries
	{
		secondary_metric_count += max(0, summary.metric_count-1);
	}
	if secondary_metric_count > 0
	{
		report_line(&builder);
		report_line(&builder, "| Threads | Metric | Median paired gain % | 95% interval % |");
		report_line(&builder, "| ---: | --- | ---: | --- |");
		for worker, index in request.workers
		{
			p: results.Paired_Summary = summaries[index];
			for m, metric_index in p.metrics[:p.metric_count]
			{
				if metric_index == p.primary_metric_index
				{
					continue;
				}
				report_format_line(&builder, "| %d | %s | %.6f | [%.6f, %.6f] |", worker, m.name, 100*m.gain, 100*m.lower, 100*m.upper);
			}
		}
	}
	report_line(&builder);
	report_line(&builder, "</details>");
	if results.workload_kind(request.package_name) == .Parameterized
	{
		report_line(&builder);
		report_line(&builder, "| Workers | Arm | Measured | Physical outcome | Passed | Failed | Unassessed |");
		report_line(&builder, "| ---: | --- | ---: | --- | ---: | ---: | ---: |");
		for worker, index in request.workers
		{
			p: results.Paired_Summary = summaries[index];
			for physical, arm in ([2]results.Physical_Summary{p.baseline_physical, p.candidate_physical})
			{
				names: [results.Physical]string = {.Unassessed="Unassessed", .Pass="Pass", .Fail="Fail"};
				report_format_line(&builder, "| %d | %s | %d | %s | %d | %d | %d |", worker,
					"baseline" if arm == 0 else "candidate", request.run_count,
					names[physical.status], physical.passed, physical.failed, physical.unassessed);
			}
		}
	}
	if len(summaries) > 0 && summaries[0].baseline_domain.case_name != ""
	{
		report_line(&builder);
		report_line(&builder, "Admitted/work-unit zero means that normalization is not supplied by this producer. Stage work is described by population and its produced pair/contact counts");
		if request.package_name == "simulation_stage_work"
		{
			report_line(&builder, "Stage pool columns report capacity growth across the measured-frame observation window, including untimed prerequisites and observation. They cannot be attributed solely to the timed stage");
		}
		report_line(&builder, "| Workers | Arm | Bodies | Admitted units | Work units | Observed calls | Failed calls | Pool growth bytes | Worker-pool growth bytes |");
		report_line(&builder, "| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");
		for worker, index in request.workers
		{
			p: results.Paired_Summary = summaries[index];
			for d, arm in ([2]results.Domain_Work_Summary{p.baseline_domain, p.candidate_domain})
			{
				report_format_line(&builder, "| %d | %s | %d | %d | %d | %d | %d | %d | %d |", worker,
					"baseline" if arm == 0 else "candidate", d.bodies, d.admitted_units, d.work_units, d.covered, d.failed, d.pool_growth, d.worker_pool_growth);
			}
		}
	}
	if len(summaries) > 0 && summaries[0].baseline_domain.case_name != ""
	{
		report_line(&builder);
		report_line(&builder, "Produced counts and quality below are maxima of the producer CSV fields across processes. Stage contact counts accumulate measured frames, while fixed-solver contact counts describe one restored input. Different quality magnitudes remain visible beside timings");
		report_line(&builder, "| Workers | Arm | Pair count | Manifold count | Contact points | Max residual m/s | RMS residual m/s | p95 residual m/s | Position error m | Orientation norm error | Joint angle error rad |");
		report_line(&builder, "| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");
		for worker, index in request.workers
		{
			p: results.Paired_Summary = summaries[index];
			for d, arm in ([2]results.Domain_Work_Summary{p.baseline_domain, p.candidate_domain})
			{
				quality: [6]string;
				for value, metric in d.residuals
				{
					quality[metric] = fmt.aprintf("%.9g", value) if d.observed_metrics & (u8(1)<<uint(metric)) != 0 else "not assessed";
				}
				report_format_line(&builder, "| %d | %s | %d | %d | %d | %s | %s | %s | %s | %s | %s |", worker,
					"baseline" if arm == 0 else "candidate", d.contact_counts[0], d.contact_counts[1], d.contact_counts[2],
					quality[0], quality[1], quality[2], quality[3], quality[4], quality[5]);
			}
		}
	}
	if request.package_name == "solver_contact_work"
	{
		report_line(&builder);
		report_line(&builder, "| Threads | Baseline ms/1000 point updates | Candidate ms/1000 point updates | Gain % |");
		report_line(&builder, "| ---: | ---: | ---: | ---: |");
		for worker, index in request.workers
		{
			p: results.Paired_Summary = summaries[index];
			baseline_cost: f64 = 1000*p.baseline_ms_per_call*100/f64(p.baseline_contact.updates);
			candidate_cost: f64 = 1000*p.candidate_ms_per_call*100/f64(p.candidate_contact.updates);
			report_format_line(&builder, "| %d | %.9f | %.9f | %.6f |", worker,
				baseline_cost, candidate_cost, 100*(baseline_cost-candidate_cost)/baseline_cost);
		}
		report_line(&builder);
		report_line(&builder, "Call p50 and p95 are medians of the per-process percentiles for each arm. Maximum call is the largest per-process call maximum. These are not pooled-call quantiles");
		report_line(&builder);
		report_line(&builder, "| Workers | Arm | Median process call p50 ms | Median process call p95 ms | Maximum call ms |");
		report_line(&builder, "| ---: | --- | ---: | ---: | ---: |");
		for worker, index in request.workers
		{
			p: results.Paired_Summary = summaries[index];
			for contact, arm in ([2]results.Contact_Work_Summary{p.baseline_contact, p.candidate_contact})
			{
				name: string = "baseline" if arm == 0 else "candidate";
				report_format_line(&builder, "| %d | %s | %.9f | %.9f | %.9f |", worker, name,
					contact.call_p50_median_ms, contact.call_p95_median_ms, contact.call_max_ms);
			}
		}
		report_line(&builder);
		report_line(&builder, "| Workers | Arm | Observed calls | Hard-failed calls | Max residual m/s | Worst call RMS m/s | Worst call p95 m/s | Negative impulse N s | Tangent excess N s | Twist excess N m s |");
		report_line(&builder, "| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");
		for worker, index in request.workers
		{
			p: results.Paired_Summary = summaries[index];
			for contact, arm in ([2]results.Contact_Work_Summary{p.baseline_contact, p.candidate_contact})
			{
				name: string = "baseline" if arm == 0 else "candidate";
				report_format_line(&builder, "| %d | %s | %d | %d | %.9f | %.9f | %.9f | %.9f | %.9f | %.9f |", worker, name,
					contact.covered, contact.failed, contact.residual_max, contact.residual_rms, contact.residual_p95, contact.negative_impulse, contact.tangent_violation, contact.twist_violation);
			}
		}
	}
	return strings.to_string(builder);
}
