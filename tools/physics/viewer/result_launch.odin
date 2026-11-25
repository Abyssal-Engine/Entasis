package physics_viewer

import command_line "entasis_tools:command_line"

import "core:strings"
import "core:fmt"
import support "entasis_tools:benchmark/workload"
import results "entasis_tools:benchmark/results"
import scene "entasis_tools:physics/scene"

result_run_again :: proc(v: ^Viewer, lane: ^results.Lane)
{
	if (lane.summary.query.case_name != "" && lane.summary.query.case_name != "control") ||
		lane.summary.query.group != "" ||
		(lane.summary.query.family != "" && lane.summary.query.family != "all") ||
		(lane.summary.query.measured_batches > 0 && (lane.summary.query.measured_batches != 100 || lane.summary.query.warmup_batches != 10))
	{
		v.ui.status, v.ui.viewport_status_owner = .Unsupported, nil;
		v.ui.recording_message = {};
		copy(v.ui.recording_message[:], "These query settings require the CLI command in the report");
		return;
	}

	package_name: string = result_package(v);
	found: scene.Availability;
	for definition, index in BENCHMARKS
	{
		if definition.package_name == package_name && BENCHMARK_HOST in definition.hosts
		{
			v.launch.package_index = i32(index);
			found = .Available;
			break;
		}
	}
	if found != .Available
	{
		v.ui.status, v.ui.viewport_status_owner = .Unsupported, nil;
		return;
	}
	v.launch.workers, v.launch.repeats, v.launch.fields, v.launch.variant, v.launch.diagnostic = {}, {}, {}, {}, {};
	if lane.summary.worker_count >= 1 && lane.summary.worker_count <= min(64, launch_available_workers())
	{
		v.launch.workers = {lane.summary.worker_count};
	}
	fmt.bprintf(v.launch.repeats[:15], "%d", lane.summary.sample_count);
	launch_open(v);
	v.launch.fields = {};
	v.launch.record = .On if lane.summary.recording_mode == .On else .Off;
	workload: support.Workload;
	workload_status: support.Admission;
	workload, workload_status = support.workload_from_package(package_name);
	if workload_status == .Ok
	{
		options: support.Options;
		status: support.Admission;
		options, status = support.options_from_saved_parameters(workload, lane.summary.benchmark_parameters, lane.summary.worker_count);
		if status != .Ok
		{
			v.launch.missing_settings = .Available;
			copy(v.launch.diagnostic[:255], "Incomplete saved settings: explicitly fill missing values from current defaults");
		}
		else
		{
			v.launch.shape = i32(options.shape);
		}
		fields: string = lane.summary.benchmark_parameters;
		for field in strings.split_by_byte_iterator(&fields, ';')
		{
			key, value: string;
			key, value, _ = command_line.split_once(field, '=');
			if key == "shape"
			{
				shape: support.Shape;
				admitted: support.Admission;
				shape, admitted = support.parse_shape(value);
				if admitted == .Ok
				{
					v.launch.shape = i32(shape);
				}
			}
			option_names: [len(support.OPTION_NAMES)]string = support.OPTION_NAMES;
			for name, index in option_names[:26]
			{
				if key == name && index != 0
				{
					launch_set_field(&v.launch, index, value);
				}
			}
		}
		if status == .Ok
		{
			copy(v.launch.diagnostic[:255], "Saved workload restored");
		}
	}
	for name, index in lane.records[0]
	{
		if name == "benchmark_components"
		{
			v.launch.components = 1 if lane.records[1][index] == "common" else 0;
		}
	}
	if worker_count(v.launch.workers) == 0
	{
		v.launch.diagnostic = {};
		fmt.bprintf(v.launch.diagnostic[:255], "Saved thread count %d is unavailable on this host. Select a valid count", lane.summary.worker_count);
	}
}
