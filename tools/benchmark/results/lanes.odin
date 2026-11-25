package results

import "base:runtime"
import "core:os"
import "core:path/filepath"
import "core:strings"

validate_lane_files :: proc(source_directory: string, workers: []int) -> Outcome
{
	entries, directory_error := os.read_all_directory_by_path(source_directory, context.allocator);
	if directory_error != nil
	{
		return report_error(.Directory_Read_Failed, "failed to read source directory: %s", source_directory);
	}
	found := make([]u8, len(workers));
	for entry in entries
	{
		if entry.type != .Regular || !strings.has_suffix(entry.name, ".csv")
		{
			continue;
		}
		matched_index := -1;
		for worker, worker_position in workers
		{
			if entry.name == worker_file_name(worker)
			{
				matched_index = worker_position;
				break;
			}
		}
		if matched_index < 0
		{
			return report_error(.Unexpected_Lane, "unexpected CSV lane: %s", entry.name);
		}
		if found[matched_index] != 0
		{
			return report_error(.Unexpected_Lane, "duplicate CSV lane: %s", entry.name);
		}
		found[matched_index] = 1;
	}
	for marker, index in found
	{
		if marker == 0
		{
			return report_error(.Missing_Lane, "missing CSV lane: %s", worker_file_name(workers[index]));
		}
	}
	return {status=.Ok};
}

validate_lane_summary :: proc(request: Request, summary: Lane_Summary, previous: []Lane_Summary, path: string) -> Outcome
{
	if len(request.precision) > 0 && summary.profile != request.precision
	{
		return report_error(.Invalid_Measurement, "compiled precision differs from prepared artifact");
	}
	if request.package_name == "large_world_precision" &&
		(summary.precision.candidate != request.precision_candidate || summary.precision.precision_case != request.precision_case || summary.precision.mode != request.sampling_mode)
	{
			return report_error(.Invalid_Measurement, "precision output differs from requested cell");
	}
	if (request.query.case_name != "" && request.query.case_name != summary.query.case_name) ||
		(request.query.operation != "" && request.query.operation != summary.query.operation) ||
		(request.query.cell != "" && request.query.cell != summary.query.cell) ||
		((request.query.group != "" || request.query.components != "") && request.query.group != summary.query.group) ||
		(request.query.family != "" && request.query.family != summary.query.family) ||
		(request.query.components != "" && request.query.components != summary.query.components) ||
		(request.query.repetitions > 0 && request.query.repetitions != summary.query.repetitions) ||
		(request.query.warmup_repetitions > 0 && request.query.warmup_repetitions != summary.query.warmup_repetitions) ||
		(request.query.warmup_batches > 0 && request.query.warmup_batches != summary.query.warmup_batches) ||
		(request.query.measured_batches > 0 && request.query.measured_batches != summary.query.measured_batches) ||
		(request.ray_pattern != "" && request.ray_pattern != summary.ray_pattern) ||
		(request.query.execution != "" && request.query.execution != summary.query.execution)
	{
		return report_error(.Invalid_Measurement, "emitted query settings differ from requested Run");
	}
	if len(previous) > 0 && (summary.query != previous[0].query || summary.profile != previous[0].profile)
	{
		return report_error(.Invalid_Measurement, "query selection, counts, components or precision differ across workers");
	}
	if len(previous) > 0 && summary.ray_pattern != previous[0].ray_pattern
	{
		return report_error(.Invalid_Measurement, "ray pattern differs across worker counts in %s", path);
	}
	if request.package_name == "spatial_query_batch" && len(previous) > 0 &&
		summary.ray_checksum != previous[0].ray_checksum
	{
			return report_error(.Invalid_Measurement, "ray checksum differs across worker counts in %s", path);
	}
	if workload_kind(request.package_name) != .Legacy && len(previous) > 0 &&
	(summary.benchmark_parameters != previous[0].benchmark_parameters || summary.measured_steps != previous[0].measured_steps || summary.measured_passes != previous[0].measured_passes)
	{
		return report_error(.Invalid_Measurement, "configuration differs across worker counts in %s", path);
	}
	if len(previous) > 0 && (summary.recording_mode != previous[0].recording_mode || summary.timing_method != previous[0].timing_method)
	{
		return report_error(.Invalid_Measurement, "mixed recording or timing conditions");
	}
	if len(previous) > 0 && (summary.physical.mode != previous[0].physical.mode || summary.physical.criterion != previous[0].physical.criterion ||
		summary.physical.shape_limit != previous[0].physical.shape_limit || summary.measured_units != previous[0].measured_units || summary.query_count != previous[0].query_count)
	{
			return report_error(.Invalid_Measurement, "incompatible physical verification or query counts across workers");
	}
	return {status=.Ok};
}

collect_summaries :: proc(request: Request) -> Outcome
{
	if (workload_kind(request.package_name) == .Parameterized && request.package_name != "large_world_precision" && variant_status(request.variant) != .Ok) ||
	(workload_kind(request.package_name) == .Legacy && len(request.variant) != 0)
	{
		return report_error(.Invalid_Arguments, "variant must identify a configurable workload");
	}
	contract_result: Outcome = validate_worker_contract(request.workers, request.run_count);
	if contract_result.status != .Ok
	{
		return contract_result;
	}
	for source_directory, source_position in ([2]string{request.source_directory, request.baseline_source})
	{
		if source_position == 1 && source_directory == ""
		{
			continue;
		}
		directory_result: Outcome = validate_lane_files(source_directory, request.workers);
		if directory_result.status != .Ok
		{
			return directory_result;
		}
	}
	summaries: [dynamic]Lane_Summary = make([dynamic]Lane_Summary, 0, len(request.workers));
	paired_summaries: [dynamic]Paired_Summary;
	baseline_first: [1]Lane_Summary;
	if request.baseline_source != ""
	{
		paired_summaries = make([dynamic]Paired_Summary, 0, len(request.workers));
	}
	for worker, worker_position in request.workers
	{
		path: string;
		join_error: runtime.Allocator_Error;
		path, join_error = filepath.join([]string{request.source_directory, worker_file_name(worker)});
		if join_error != nil
		{
			return report_error(.Invalid_Arguments, "invalid lane path for worker %d", worker);
		}
		records: [][]string;
		summary: Lane_Summary;
		summary_result: Outcome;
		if request.baseline_source == ""
		{
			summary, summary_result = summarize_csv(path, request.run_count, worker, request.package_name);
		}
		else
		{
			summary, summary_result = summarize_csv(path, request.run_count, worker, request.package_name, &records, .Paired);
		}
		if summary_result.status != .Ok
		{
			return summary_result;
		}
		summary_result = validate_lane_summary(request, summary, summaries[:], path);
		if summary_result.status != .Ok
		{
			return summary_result;
		}
		if request.baseline_source != ""
		{
			baseline_path: string;
			baseline_path, join_error = filepath.join([]string{request.baseline_source, worker_file_name(worker)});
			if join_error != nil
			{
				return report_error(.Invalid_Arguments, "invalid baseline lane path for worker %d", worker);
			}
			baseline_records: [][]string;
			baseline_summary: Lane_Summary;
			baseline_summary, summary_result = summarize_csv(baseline_path, request.run_count, worker, request.package_name, &baseline_records, .Paired);
			if summary_result.status != .Ok
			{
				return summary_result;
			}
			summary_result = validate_lane_summary(request, baseline_summary, baseline_first[:min(worker_position, 1)], baseline_path);
			if summary_result.status != .Ok
			{
				return summary_result;
			}
			if worker_position == 0
			{
				baseline_first[0] = baseline_summary;
			}
			paired: Paired_Summary;
			paired, summary_result = paired_compare_records(baseline_records, records, baseline_summary, summary, request.package_name);
			if summary_result.status != .Ok
			{
				return summary_result;
			}
			append(&paired_summaries, paired);
		}
		append(&summaries, summary);
	}
	smallest_worker_index := 0;
	for summary, index in summaries
	{
		if summary.worker_count < summaries[smallest_worker_index].worker_count
		{
			smallest_worker_index = index;
		}
	}
	baseline := summaries[smallest_worker_index].mean;
	for &summary in summaries
	{
		if summary.precision.mode != "memory"
		{
			summary.speedup = baseline / summary.mean;
			if (summary.query.case_name == "hierarchy" || summary.query.case_name == "global" || summary.query.case_name == "collision-batch") && summaries[smallest_worker_index].worker_count != 1
			{
				summary.speedup = 0;
			}
		}
	}
	return {status=.Ok, summaries=summaries, paired_summaries=paired_summaries};
}

Workload_Kind :: enum u8
{
	Legacy,
	Parameterized,
	Domain,
	Fixed,
}

workload_kind :: proc(package_name: string) -> Workload_Kind
{
	switch package_name
	{
		case "container", "contact_islands", "pyramid", "large_world_precision": return .Parameterized;
		case "solver_joint_angular": return .Domain;
		case "solver_fixed_work", "solver_contact_work", "simulation_stage_work": return .Fixed;
	}
	return .Legacy;
}

variant_status :: proc(value: string) -> Status
{
	if len(value) == 0
	{
		return .Invalid_Arguments;
	}
	for c, index in value
	{
		if (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')
		{
			continue;
		}
		if index == 0 || (c != '.' && c != '_' && c != '-')
		{
			return .Invalid_Arguments;
		}
	}
	return .Ok;
}
