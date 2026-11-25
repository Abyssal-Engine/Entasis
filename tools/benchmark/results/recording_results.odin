package results

import "core:strings"

Recording :: enum
{
	Legacy, Off, On,
}

Timing :: enum
{
	Unavailable, Whole_Loop, Native_Step_Sum, Allocator_Instrumented,
}

recording_conditions :: proc(records: [][]string) -> (Recording, Timing, Outcome)
{
	columns: [4]int = {-1, -1, -1, -1};
	names: [4]string = {"recording_path", "recording_component", "recording_mode", "timing_method"};
	found: int;
	for name, index in names
	{
		for column, field in records[0]
		{
			if column == name
			{
				if columns[index] != -1
				{
					return {}, {}, report_error(.Invalid_Header, "duplicate recording column");
				}
				columns[index] = field;
				found += 1;
			}
		}
	}
	if found == 0
	{
		return .Legacy, .Unavailable, {status=.Ok};
	}
	if found != 4
	{
		return {}, {}, report_error(.Invalid_Header, "incomplete recording association");
	}
	mode: Recording;
	timing: Timing;
	for row, index in records[1:]
	{
		if len(row) != len(records[0])
		{
			return {}, {}, report_error(.Csv_Invalid, "invalid recording row width");
		}
		path, component, row_mode, method := row[columns[0]], row[columns[1]], row[columns[2]], row[columns[3]];
		if (row_mode != "off" && row_mode != "on") || (method != "whole_loop" && method != "native_step_sum") ||
			(row_mode == "off" && (len(path) != 0 || len(component) != 0)) ||
			(row_mode == "on" && (len(path) == 0 || component != "physics_elapsed_ms" || method != "native_step_sum"))
		{
				return {}, {}, report_error(.Invalid_Measurement, "invalid recording or timing conditions");
		}
		if row_mode == "on"
		{
			if path == "." || path == ".." || strings.has_suffix(path, ".partial")
			{
				return {}, {}, report_error(.Invalid_Measurement, "invalid recording path");
			}
			for c in path
			{
				if !(c >= 'a' && c <= 'z') && !(c >= 'A' && c <= 'Z') && !(c >= '0' && c <= '9') && c != '_' && c != '-' && c != '.'
				{
					return {}, {}, report_error(.Invalid_Measurement, "recording path must name a file within the run");
				}
			}
			for previous in records[1:index+1]
			{
				if previous[columns[0]] == path
				{
					return {}, {}, report_error(.Invalid_Measurement, "recording reused by different samples");
				}
			}
		}
		current_mode: Recording = .On if row_mode == "on" else .Off;
		current_timing: Timing = .Native_Step_Sum if method == "native_step_sum" else .Whole_Loop;
		if index > 0 && (current_mode != mode || current_timing != timing)
		{
			return {}, {}, report_error(.Invalid_Measurement, "mixed recording or timing conditions");
		}
		mode, timing = current_mode, current_timing;
	}
	return mode, timing, {status=.Ok};
}

sample_recording :: proc(lane: ^Lane, sample: int, component: string) -> string
{
	if lane.summary.recording_mode != .On
	{
		return "";
	}
	path_column, _ := header_index(lane.records[0], "recording_path");
	component_column, _ := header_index(lane.records[0], "recording_component");
	if lane.records[sample+1][component_column] != component
	{
		return "";
	}
	return lane.records[sample+1][path_column];
}
