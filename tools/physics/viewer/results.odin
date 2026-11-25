package physics_viewer

import support "entasis_tools:benchmark/workload"

import "core:strings"
import "core:fmt"
import results "entasis_tools:benchmark/results"
import scene "entasis_tools:physics/scene"

Result_Sample :: struct
{
	run, lane, package_name, component: string,
	index: int,
}

open_results :: proc(v: ^Viewer, path, package_name: string) -> scene.Status
{
	v.cursor.playback, v.cursor.accumulator = .Paused, 0;
	held: u64 = viewer_content_bytes(v);
	if held > v.budget
	{
		return viewer_budget_failure(v, held, v.budget);
	}
	candidate: results.Dataset;
	result: results.Outcome = results.dataset_open(&candidate, path, package_name, v.budget-held);
	v.ui.results = .Available;
	v.ui.result_status = result.status;
	v.ui.result_diagnostic = {};
	if result.status != .Ok
	{
		if result.status == .Budget_Exceeded
		{
			fmt.bprintf(v.ui.result_diagnostic[:511], "Required %d bytes | available %d", result.required_bytes, result.available_bytes);
		}
		else
		{
			copy(v.ui.result_diagnostic[:511], result.diagnostic);
		}
		results.dataset_close(&candidate);
		if result.status == .Budget_Exceeded
		{
			return viewer_budget_failure(v, result.required_bytes, result.available_bytes);
		}
		return .Invalid_Data;
	}
	labels: Result_Labels;
	status: scene.Status = result_labels_open(&labels, &candidate, v.budget-min(v.budget, held+results.dataset_bytes(&candidate)));
	if status != .Ok
	{
		results.dataset_close(&candidate);
		v.ui.result_status = .Budget_Exceeded if status == .Budget_Exceeded else .Allocation_Failed;
		fmt.bprintf(v.ui.result_diagnostic[:511], "Cannot prepare result labels: %v", status);
		return status;
	}
	v.ui.dropdown, v.ui.choice = 0, {};
	result_labels_close(&v.ui.result_labels);
	v.ui.result_labels = labels;
	results.dataset_close(&v.results);
	v.results = candidate;
	viewer_replay_budget(v);
	v.ui.result_lane, v.ui.result_sample = 0, 0;
	for column, index in v.results.lanes[0].columns
	{
		if column.name == v.results.lanes[0].measurement
		{
			v.ui.result_column = i32(index);
			break;
		}
	}
	v.ui.recording_message = {};
	recording_refresh_current(v);
	return v.ui.status;
}

result_package :: proc(v: ^Viewer) -> string
{
	if len(v.results.package_name) > 0
	{
		return v.results.package_name;
	}
	if len(v.results.lanes) > 0
	{
		parameters: string = v.results.lanes[0].summary.benchmark_parameters;
		for name in support.WORKLOAD_PACKAGES
		{
			if strings.has_prefix(parameters, "workload=") && strings.has_prefix(parameters[len("workload="):], name) &&
				len(parameters) > len("workload=")+len(name) && parameters[len("workload=")+len(name)] == ';'
			{
				return name;
			}
		}
		for name, column in v.results.lanes[0].records[0]
		{
			if name == "benchmark"
			{
				return v.results.lanes[0].records[1][column];
			}
		}
	}
	return "";
}
