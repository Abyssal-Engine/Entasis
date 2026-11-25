package benchmark_report

import results "entasis_tools:benchmark/results"

import "core:fmt"
import "core:os"
import "core:path/filepath"
import "core:strings"

report_line :: proc(builder: ^strings.Builder, line := "")
{
	strings.write_string(builder, line);
	strings.write_byte(builder, '\n');
}

report_format_line :: proc(builder: ^strings.Builder, format: string, args: ..any)
{
	fmt.sbprintf(builder, format, ..args);
	strings.write_byte(builder, '\n');
}

render_report_metadata :: proc(request: results.Request, summaries: []results.Lane_Summary) -> string
{
	builder: strings.Builder = strings.builder_make_len_cap(0, 4096);
	compiler_version: string = request.compiler_version;
	version_start: int = strings.last_index(compiler_version, " version ");
	if version_start >= 0
	{
		compiler_version = compiler_version[version_start + len(" version "):];
	}
	if summaries[0].query.group != ""
	{
		report_format_line(&builder, "# Benchmark result: %s (%s)", request.package_name, summaries[0].query.group);
	}
	else
	{
		report_format_line(&builder, "# Benchmark result: %s", request.package_name);
	}
	report_line(&builder);
	report_format_line(&builder, "- Configuration: `%s`", request.configuration);
	report_format_line(&builder, "- Recording: %v | Timing: %v", summaries[0].recording_mode, summaries[0].timing_method);
	report_format_line(&builder, "- Report generated (UTC): `%s`", request.run_date);
	report_format_line(&builder, "- Odin compiler: `%s`", compiler_version);
	report_format_line(&builder, "- Operating system: `%s`", request.operating_system);
	report_format_line(&builder, "- Processor: `%s`", request.processor);
	report_format_line(&builder, "- Logical processors: `%d`", request.logical_processors);
	report_line(&builder);
	kind: results.Workload_Kind = results.workload_kind(request.package_name);
	if kind == .Parameterized || kind == .Domain || kind == .Fixed
	{
		if kind == .Parameterized
		{
			report_format_line(&builder, "Variant: `%s`", request.variant);
			report_line(&builder);
		}
		report_line(&builder, "Effective benchmark parameters:");
		report_line(&builder);
		report_line(&builder, "```text");
		report_line(&builder, summaries[0].benchmark_parameters);
		report_line(&builder, "```");
		report_line(&builder);
	}
	report_line(&builder, "## Reproduction");
	report_line(&builder);
	report_line(&builder, "```text");
	report_line(&builder, request.command);
	report_line(&builder, "```");
	report_line(&builder);
	if results.workload_kind(request.package_name) == .Fixed
	{
		report_format_line(&builder, "Measured passes per process: %d", summaries[0].measured_passes);
	}
	if summaries[0].domain.case_name != ""
	{
		report_format_line(&builder, "Domain: %s | Unit: %s | Measured region: %s", summaries[0].domain.case_name, summaries[0].domain.unit, summaries[0].domain.region);
	}
	query: results.Query_Measurement = summaries[0].query;
	if request.package_name == "spatial_query_batch" || request.package_name == "spatial_query_trace"
	{
		report_format_line(&builder, "Ray pattern: %s", summaries[0].ray_pattern);
		report_format_line(&builder, "Query family: %s | Queries/batch: %d | Warmup batches: %d | Measured batches: %d", query.family, summaries[0].query_count, query.warmup_batches, query.measured_batches);
		report_line(&builder, "Per-process aggregate timings do not supply p95/p99 query latency");
		if request.package_name == "spatial_query_batch"
		{
			report_format_line(&builder, "Execution: %s | Timer: %s", query.execution, query.timer);
			if query.timer == "prepared-post-join"
			{
				report_line(&builder, "Prepared inputs and reservations are outside timing. Dispatch/session, query result writes and common caller validation/checksum are timed. Scalar reference validation runs before and after timing");
			}
			else
			{
				report_line(&builder, "Public query_batch, batch size 256. Times are native totals divided by measured frames, in ms/frame (50,000 rays). Lower is better. Scalar output validation runs before and after timing. Worker counts include the caller");
			}
		}
		report_line(&builder);
	}
	if request.package_name == "query_extensions"
	{
		if query.case_name == "hierarchy" || query.case_name == "global" || query.case_name == "collision-batch"
		{
			report_format_line(&builder, "Selected query: %s/%s/%s | Inputs: %d | Passes: %d | %s: %d", query.case_name, query.operation, query.cell,
				query.inputs, query.passes, "Pairs" if query.case_name == "collision-batch" else "Queries", query.queries);
			report_line(&builder, "The timer includes dispatch, completion, the production query and required output writes. Setup, warmup, oracle checking and checksum reduction are outside timing. Each worker owns a context and result range. WN includes the caller. Scaling requires a measured W1 lane in this same dataset");
		}
		else if query.group != ""
		{
			report_format_line(&builder, "Selected query: %s | %d measured chunks of 8,192 API calls | %d warmup chunks of 128 calls", query.group, query.repetitions, query.warmup_repetitions);
			report_line(&builder, "Times sum validated measured chunks. Other groups and complete Common/All totals are excluded. Calls execute serially, and workers configure world resources. Timing ratios compare resource counts and do not measure parallel speedup or a per-call latency distribution");
			if strings.has_suffix(query.group, ".collision_batch")
			{
				report_format_line(&builder, "Each API call performs two pair tests: %d calls and %d pair tests", u64(query.repetitions)*8192, u64(query.repetitions)*16384);
			}
		}
		else
		{
			report_line(&builder, "Common totals sum 8,192 calls for each of eight operations across four shape routes, after 128 warmup calls per operation. Calls execute serially, including the two-pair direct collision batch. Worker counts configure world resources and do not measure parallel query scaling. Enabled CQ01 timings are separate CSV columns");
		}
		report_line(&builder);
	}
	return strings.to_string(builder);
}

render_markdown :: proc(request: results.Request, summaries: []results.Lane_Summary) -> string
{
	if summaries[0].domain.control_mode == .Box_Hull || summaries[0].domain.control_mode == .Quality
	{
		builder: strings.Builder;
		strings.builder_init(&builder);
		report_line(&builder, render_report_metadata(request, summaries));
		for summary in summaries
		{
			report_format_line(&builder, "## Workers %d", summary.worker_count);
			report_line(&builder);
			if summary.domain.control_mode == .Box_Hull
			{
				report_line(&builder, "Each cell is an independent production add/flush cost. The diagnostic sum is not an optimization metric");
				report_line(&builder);
				report_line(&builder, "| Cell | Average ms/group |");
			}
			else
			{
				report_line(&builder, "One process supplies observations and raw timing diagnostics. Unmeasured criteria remain unassessed and repeatability is not established");
				report_line(&builder);
				report_line(&builder, "| Observation | Value |");
			}
			report_line(&builder, "| --- | ---: |");
			report_line(&builder, summary.domain.observations);
		}
		return strings.to_string(builder);
	}

	builder: strings.Builder = strings.builder_make_len_cap(0, 4096);
	strings.write_string(&builder, render_report_metadata(request, summaries));
	if request.package_name == "large_world_precision"
	{
		report_format_line(&builder, "Precision: %s | Candidate: %s | Case: %s | Mode: %s", request.precision, request.precision_candidate, request.precision_case, request.sampling_mode);
		if request.sampling_mode == "memory"
		{
			report_line(&builder, "Memory observations from separate allocator-instrumented processes");
			report_line(&builder, "| Workers | Field | Maximum observed value |");
			report_line(&builder, "| --- | --- | --- |");
			for summary in summaries
			{
				for name, index in results.PRECISION_MEMORY_NAMES
				{
					report_format_line(&builder, "| %d | %s | %d |", summary.worker_count, name, summary.precision.memory[index]);
				}
			}
			return strings.to_string(builder);
		}
		report_line(&builder, "| Workers | Observations | Frame median ms, maximum across processes | Frame maximum ms | Maintenance events | Maintenance maximum ms |");
		report_line(&builder, "| --- | --- | --- | --- | --- | --- |");
		for summary in summaries
		{
			if request.sampling_mode == "batch"
			{
				report_format_line(&builder, "| %d | %d | unavailable | unavailable | %d | unavailable |", summary.worker_count, summary.precision.count, summary.precision.maintenance_count);
			}
			else
			{
				report_format_line(&builder, "| %d | %d | %.9f | %.9f | %d | %.9f |", summary.worker_count, summary.precision.count, summary.precision.frame_median_ms, summary.precision.frame_max_ms, summary.precision.maintenance_count, summary.precision.maintenance_max_ms);
			}
		}
	}
	if request.package_name == "spatial_query_batch"
	{
		report_line(&builder, "## Closest-ray time summary");
		report_line(&builder);
	}
	else if request.package_name == "spatial_query_trace"
	{
		report_line(&builder, "## Mixed-query time summary");
		report_line(&builder);
	}
	else
	{
		report_line(&builder, "## Domain cost summary" if summaries[0].primary_unit != "ms/process total" else "## physics_elapsed_ms summary");
	}
	report_line(&builder);
	if request.package_name == "query_extensions" && (summaries[0].query.case_name == "hierarchy" || summaries[0].query.case_name == "global" || summaries[0].query.case_name == "collision-batch")
	{
		report_line(&builder, "| Workers | Median M queries/s |");
		report_line(&builder, "| ------: | -----------------: |");
		for summary in summaries
		{
			report_format_line(&builder, "| %d | %.6f |", summary.worker_count, summary.median_throughput);
		}
		report_line(&builder);
	}
	if request.package_name == "world_lifecycle"
	{
		report_line(&builder, "Costs divide the sum of five lifecycle phases by the recorded measured cycles after one disposable warmup cycle. No simulation step or query dispatch is measured. Worker counts change dispatcher setup, storage and destruction costs. The speedup column is a timing ratio across those configurations");
		report_line(&builder);
	}
	report_line(&builder, "Average is the arithmetic mean across process samples in the declared unit. Speedup uses the same averages relative to the smallest requested worker count");
	report_line(&builder);
	if request.package_name == "spatial_query_batch" || request.package_name == "spatial_query_trace"
	{
		unit: string = "ms/frame" if request.package_name == "spatial_query_batch" else "ms/batch";
		report_format_line(&builder, "| Workers | Samples | Average %s | Minimum %s | Maximum %s | Speedup |", unit, unit, unit);
	}
	else
	{
		report_format_line(&builder, "| Workers | Samples | Average %s | Minimum %s | Maximum %s | Speedup |",
			summaries[0].primary_unit, summaries[0].primary_unit, summaries[0].primary_unit);
	}
	report_line(&builder, "| ------: | ------: | -----: | ------: | ------: | ------: |");
	for summary in summaries
	{
		divisor: f64 = summary.primary_divisor;
		if (summary.query.case_name == "hierarchy" || summary.query.case_name == "global" || summary.query.case_name == "collision-batch") && summary.speedup == 0
		{
			report_format_line(&builder, "| %d | %d | %.6f | %.6f | %.6f | unmeasured |", summary.worker_count, summary.sample_count,
				summary.mean/divisor, summary.minimum/divisor, summary.maximum/divisor);
			continue;
		}
		report_format_line(
			&builder,
			"| %d | %d | %.6f | %.6f | %.6f | %.6fx |",
			summary.worker_count,
			summary.sample_count,
			summary.mean/divisor,
			summary.minimum/divisor,
			summary.maximum/divisor,
			summary.speedup,
		);
	}
	report_line(&builder);
	if request.package_name == "solver_contact_work"
	{
		report_line(&builder, "## Contact work and endpoint quality");
		report_line(&builder);
		report_line(&builder, "Production solver-stage replay restores identical entry state and a fixed contact graph. Preparation and the native 1x4 solve are timed. Reset, observation and final pose/unconstrained integration are excluded. Logical point updates count live normal rows, including zero impulses, across all measured sweeps");
		report_line(&builder);
		report_line(&builder, "Residuals describe each version's own final-substep equations because substep geometry can diverge. They are reported convergence measures, with no universal residual Pass threshold. Hard checks cover finite state and impulse feasibility. A positive gain makes no keep/reject decision");
		report_line(&builder);
		report_line(&builder, "| Workers | ms/1000 point updates | Observed calls | Hard-failed calls | Max residual m/s | Worst call RMS m/s | Worst call p95 m/s | Negative impulse N s | Tangent excess N s | Twist excess N m s |");
		report_line(&builder, "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");
		for summary in summaries
		{
			c: results.Contact_Work_Summary = summary.contact;
			report_format_line(&builder, "| %d | %.9f | %d | %d | %.9f | %.9f | %.9f | %.9f | %.9f | %.9f |", summary.worker_count,
				1000*summary.mean/f64(c.updates), c.covered, c.failed,
				c.residual_max, c.residual_rms, c.residual_p95, c.negative_impulse, c.tangent_violation, c.twist_violation);
		}
		report_line(&builder);
		report_line(&builder, "Call latency aggregates process-level percentiles: median of each process's call p50, median of each process's call p95, and maximum of each process's call maximum. These are not pooled-call quantiles. Process mean ms/call remains the primary timing statistic");
		report_line(&builder);
		report_line(&builder, "| Workers | Median process call p50 ms | Median process call p95 ms | Maximum call ms |");
		report_line(&builder, "| ---: | ---: | ---: | ---: |");
		for summary in summaries
		{
			c: results.Contact_Work_Summary = summary.contact;
			report_format_line(&builder, "| %d | %.9f | %.9f | %.9f |", summary.worker_count,
				c.call_p50_median_ms, c.call_p95_median_ms, c.call_max_ms);
		}
		report_line(&builder);
	}
	if request.package_name == "spatial_query_batch" || request.package_name == "spatial_query_trace"
	{
		report_line(&builder, "Secondary throughput, in millions of queries per second. The time table uses per-process mean time, not individual query latency");
		report_line(&builder);
		report_line(&builder, "| Workers | Median M queries/s |");
		report_line(&builder, "| ------: | -----------------: |");
		for summary in summaries
		{
			report_format_line(&builder, "| %d | %.6f |", summary.worker_count, summary.median_throughput);
		}
		report_line(&builder);
	}
	if results.workload_kind(request.package_name) == .Parameterized
	{
		report_line(&builder, "Physical qualification uses authored box slots and assigned-neighbor compression. These fixed-axis measures do not describe contact-manifold penetration. Verification can affect cache and wall time outside the native timer");
		report_line(&builder);
		report_line(&builder, "| Workers | Measured | Physical outcome | Passed | Failed | Unassessed |");
		report_line(&builder, "| ------: | -------: | :--------------- | -----: | -----: | ---------: |");
		for summary in summaries
		{
			names: [results.Physical]string = {.Unassessed="Unassessed", .Pass="Pass", .Fail="Fail"};
			report_format_line(&builder, "| %d | %d | %s | %d | %d | %d |", summary.worker_count, summary.sample_count,
				names[summary.physical.status], summary.physical.passed, summary.physical.failed, summary.physical.unassessed);
		}
		report_line(&builder);
	}
	if summaries[0].domain.case_name != ""
	{
		report_line(&builder);
		report_line(&builder, "Domain observations remain outside the timer. Hard checks and complete coverage do not establish equal convergence or evolving-scene accuracy");
		if request.package_name == "simulation_stage_work"
		{
			report_line(&builder, "Stage pool columns report capacity growth across the measured-frame observation window, including untimed prerequisites and observation. They cannot be attributed solely to the timed stage");
		}
		report_line(&builder, "| Workers | Bodies | Admitted units | Work units | Observed calls | Failed calls | Maximum pool growth bytes | Maximum worker-pool growth bytes |");
		report_line(&builder, "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");
		for summary in summaries
		{
			d: results.Domain_Work_Summary = summary.domain;
			report_format_line(&builder, "| %d | %d | %d | %d | %d | %d | %d | %d |", summary.worker_count, d.bodies,
				d.admitted_units, d.work_units, d.covered, d.failed, d.pool_growth, d.worker_pool_growth);
		}
	}
	for summary in summaries
	{
		if summary.domain.api != ""
		{
			report_line(&builder);
			report_format_line(&builder, "### Workers %d, destruction control observations", summary.worker_count);
			report_line(&builder);
			report_line(&builder, "| Observation | Value |\n| --- | ---: |");
			report_line(&builder, summary.domain.observations);
			report_line(&builder);
			report_line(&builder, "Session diagnostic ns values sum measured phases. owner_join_wait_ns includes lane 0 callback epilogue and dispatch return work, not only OS waiting. tail_worker_imbalance_ns sums each phase maximum minus mean among lanes that performed operations. W1 is zero; lowlevel is unavailable. Their timestamp, counting and reduction costs are included in execution");
		}
	}
	report_line(&builder, "Compare results only when the machine, compiler, configuration, workload, and timed region are unchanged");
	return strings.to_string(builder);
}

generate_report :: proc(request: results.Request) -> results.Outcome
{
	result := results.collect_summaries(request);
	if result.status != .Ok
	{
		return result;
	}
	if request.baseline_source == ""
	{
		result.markdown = render_markdown(request, result.summaries[:]);
	}
	else
	{
		metadata: string = render_report_metadata(request, result.summaries[:]);
		comparison: string = render_paired_comparison(request, result.paired_summaries[:]);
		result.markdown = strings.concatenate({metadata, comparison});
	}
	temporary_path, temporary_error := filepath.join([]string{request.source_directory, "README.md.tmp"});
	output_path, output_error := filepath.join([]string{request.source_directory, "README.md"});
	if temporary_error != nil || output_error != nil || os.exists(output_path)
	{
		return results.report_error(.Report_Write_Failed, "report destination is not fresh: %s", request.source_directory);
	}
	if os.write_entire_file(temporary_path, result.markdown) != nil
	{
		return results.report_error(.Report_Write_Failed, "failed to write temporary report: %s", temporary_path);
	}
	if os.rename(temporary_path, output_path) != nil
	{
		_ = os.remove(temporary_path);
		return results.report_error(.Report_Write_Failed, "failed to publish report: %s", output_path);
	}
	return result;
}
