package physics_viewer

import "base:runtime"
import "core:strings"
import "core:fmt"
import "core:os"
import "core:time"
import scene "entasis_tools:physics/scene"

Run_Entry :: struct
{
	path, date, title, configuration: string,
	modified: i64,
	recording: Recording_State,
}
Run_List :: struct
{
	entries: [dynamic]Run_Entry,
	owned_bytes: u64,
}

results_paths_close :: proc(runs: ^Run_List)
{
	for entry in runs.entries
	{
		delete(entry.path);
		delete(entry.date);
		delete(entry.title);
		delete(entry.configuration);
	}
	delete(runs.entries);
	runs^ = {};
}

Result_Discovery_Kind :: enum
{
	Runs, Cases,
}
Result_Discovery :: struct
{
	run: Run_Entry,
	files: [dynamic]os.File_Info,
	data: []u8,
	owned_bytes: u64,
	error: os.Error,
	status: scene.Status,
	diagnostic: string,
}

results_discover :: proc(root: string, depth: int, budget: u64, kind: Result_Discovery_Kind = .Runs) -> Result_Discovery
{
	if strings.has_suffix(root, ".pending") || strings.has_suffix(root, ".failed")
	{
		return {};
	}
	directory: Recording_File = recording_directory_inspect(root);
	if directory.state == .Missing
	{
		return {};
	}
	if directory.state != .Present
	{
		return {status=.File_Error, error=directory.error, diagnostic="Linked or invalid directory"};
	}
	folder: ^os.File;
	error: os.Error;
	folder, error = os.open(root);
	if error != nil
	{
		return {status=.File_Error, error=error, diagnostic="Cannot read saved report"};
	}
	defer os.close(folder);
	iterator: os.Read_Directory_Iterator = os.read_directory_iterator_create(folder);
	defer os.read_directory_iterator_destroy(&iterator);
	result: Result_Discovery;
	for file in os.read_directory_iterator(&iterator)
	{
		_, error = os.read_directory_iterator_error(&iterator);
		if error != nil
		{
			break;
		}
		capacity: int = cap(result.files);
		growth: u64;
		if len(result.files) == capacity
		{
			if capacity > max(int)/size_of(os.File_Info)/2
			{
				result.status, result.diagnostic = .Budget_Exceeded, "Saved directory exceeds remaining memory budget";
				return result;
			}
			capacity = max(8, capacity*2);
			// admit the full replacement while the old array can still be live
			growth = u64(capacity)*size_of(os.File_Info);
		}
		path_bytes: u64 = u64(len(file.fullpath));
		if growth+path_bytes > budget-result.owned_bytes
		{
			result.status, result.diagnostic = .Budget_Exceeded, "Saved directory exceeds remaining memory budget";
			return result;
		}
		old_capacity: int = cap(result.files);
		allocation_error: runtime.Allocator_Error = reserve(&result.files, capacity);
		if allocation_error != nil
		{
			result.status, result.error, result.diagnostic = .File_Error, allocation_error, "Cannot read saved report";
			return result;
		}
		result.owned_bytes += u64(cap(result.files)-old_capacity)*size_of(os.File_Info);
		owned: os.File_Info;
		owned, allocation_error = os.file_info_clone(file, context.allocator);
		if allocation_error != nil
		{
			result.status, result.error, result.diagnostic = .File_Error, allocation_error, "Cannot read saved report";
			return result;
		}
		append(&result.files, owned);
		result.owned_bytes += path_bytes;
	}
	_, error = os.read_directory_iterator_error(&iterator);
	if error != nil
	{
		result.status, result.error, result.diagnostic = .File_Error, error, "Cannot read saved report";
		return result;
	}
	if kind == .Runs
	{
		for file in result.files
		{
			if file.type != .Regular || file.name != "README.md"
			{
				continue;
			}
			if file.size < 0 || u64(file.size) > budget-result.owned_bytes
			{
				result.status, result.diagnostic = .Budget_Exceeded, "Saved report exceeds remaining memory budget";
				return result;
			}
			data: []u8;
			data, error = os.read_entire_file(file.fullpath, context.allocator);
			result.data = data;
			result.owned_bytes += u64(len(data));
			if error != nil
			{
				result.status, result.error, result.diagnostic = .File_Error, error, "Cannot read saved report";
				return result;
			}
			metadata: string = string(data);
			date: string = run_report_field(metadata, "- Run date (UTC): `");
			leaf: string = os.base(root);
			if len(leaf) >= 16 && leaf[8] == 'T' && strings.contains(leaf, "Z.")
			{
				date = leaf;
			}
			variant: string = run_report_field(metadata, "Variant: `");
			configuration: string = run_report_field(metadata, "- Configuration: `");
			result.run = {path=root, modified=time.to_unix_seconds(file.modification_time),
				date=date if len(date) > 0 else "Date unavailable",
				title="Interactive run" if variant == "viewer" else (variant if len(variant) > 0 else "Saved run"),
				configuration=configuration if len(configuration) > 0 else "Unknown"};
			return result;
		}
	}
	return result;
}

results_discovery_close :: proc(discovery: ^Result_Discovery)
{
	for file in discovery.files
	{
		os.file_info_delete(file, context.allocator);
	}
	delete(discovery.files);
	delete(discovery.data);
	discovery^ = {};
}

results_scan :: proc(runs: ^Run_List, root: string, depth: int, budget: u64) -> (status: scene.Status)
{
	defer if status != .Ok
	{
		results_paths_close(runs);
	}
	discovery: Result_Discovery = results_discover(root, depth, budget-min(budget, runs.owned_bytes));
	defer results_discovery_close(&discovery);
	if discovery.status != .Ok
	{
		return discovery.status;
	}
	if len(discovery.run.path) > 0
	{
		date: string = discovery.run.date;
		leaf: string = os.base(discovery.run.path);
		date_buffer: [19]u8;
		if len(leaf) >= 16 && leaf[8] == 'T' && strings.contains(leaf, "Z.")
		{
			date = fmt.bprintf(date_buffer[:], "%s-%s-%s %s:%s:%s", leaf[:4], leaf[4:6], leaf[6:8], leaf[9:11], leaf[11:13], leaf[13:15]);
		}
		capacity: int = cap(runs.entries);
		growth: u64;
		if len(runs.entries) == capacity
		{
			if capacity > max(int)/2
			{
				return .Budget_Exceeded;
			}
			capacity = max(8, capacity*2);
			// the replacement and old array may coexist during resize
			growth = u64(capacity)*size_of(Run_Entry);
		}
		text_bytes: u64 = u64(len(discovery.run.path)+len(date)+len(discovery.run.title)+len(discovery.run.configuration));
		if growth+text_bytes > budget-min(budget, runs.owned_bytes+discovery.owned_bytes)
		{
			return .Budget_Exceeded;
		}
		old_capacity: int = cap(runs.entries);
		if reserve(&runs.entries, capacity) != nil
		{
			return .Out_Of_Memory;
		}
		runs.owned_bytes += u64(cap(runs.entries)-old_capacity)*size_of(Run_Entry);
		entry: Run_Entry = {modified=discovery.run.modified};
		defer
		{
			delete(entry.path);
			delete(entry.date);
			delete(entry.title);
			delete(entry.configuration);
		}
		error: runtime.Allocator_Error;
		entry.path, error = strings.clone(discovery.run.path);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		entry.date, error = strings.clone(date);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		entry.title, error = strings.clone(discovery.run.title);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		entry.configuration, error = strings.clone(discovery.run.configuration);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		ui_name(entry.title, transmute([]u8)entry.title);
		ui_name(entry.configuration, transmute([]u8)entry.configuration);
		append(&runs.entries, entry);
		runs.owned_bytes += text_bytes;
		entry = {};
	}
	for file in discovery.files
	{
		if len(discovery.run.path) == 0 && depth > 0 && (file.type == .Directory || file.type == .Symlink)
		{
			status = results_scan(runs, file.fullpath, depth-1, budget-discovery.owned_bytes);
			if status != .Ok
			{
				return status;
			}
		}
	}
	return .Ok;
}

run_report_field :: proc(text, prefix: string) -> string
{
	start: int = strings.index(text, prefix);
	if start < 0
	{
		return "";
	}
	value: string = text[start+len(prefix):];
	end: int = strings.index(value, "`");
	return value[:end] if end >= 0 else "";
}

results_scan_case :: proc(runs: ^Run_List, package_name: string, budget: u64) -> (status: scene.Status)
{
	results_paths_close(runs);
	defer if status != .Ok
	{
		results_paths_close(runs);
	}
	host: string = "windows_amd64" when ODIN_OS == .Windows else "linux_amd64";
	// package names come from the fixed benchmark catalog
	buffer: [128]u8;
	status = results_scan(runs, fmt.bprintf(buffer[:], "build/benchmark-results/%s/%s", host, package_name), 3, budget);
	if status == .Ok
	{
		status = results_scan(runs, fmt.bprintf(buffer[:], "results/%s", package_name), 2, budget);
	}
	if status != .Ok
	{
		return status;
	}
	for index in 1 ..< len(runs.entries)
	{
		for cursor: int = index; cursor > 0 && runs.entries[cursor].modified > runs.entries[cursor-1].modified; cursor -= 1
		{
			runs.entries[cursor], runs.entries[cursor-1] = runs.entries[cursor-1], runs.entries[cursor];
		}
	}
	for &entry in runs.entries
	{
		entry.recording, status = recording_presence(entry.path, package_name, budget-runs.owned_bytes);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

results_filter :: proc(v: ^Viewer)
{
	ui: ^UI = &v.ui;
	ui.run_pressed = 0;
	delete(ui.visible_runs);
	ui.visible_runs = nil;
	ui.run_focus, ui.run_scroll = -1, 0;
	count: int;
	for entry in ui.runs.entries
	{
		if ui.recording_filter == .All || (ui.recording_filter == .With && entry.recording == .Present) ||
			(ui.recording_filter == .Without && entry.recording == .Missing)
		{
			count += 1;
		}
	}
	if u64(count)*size_of(int) > v.budget-min(v.budget, viewer_content_bytes(v))
	{
		ui.status, ui.viewport_status_owner = .Budget_Exceeded, nil;
		ui.run_selected = -1;
		return;
	}
	allocation_error: runtime.Allocator_Error;
	ui.visible_runs, allocation_error = make([]int, count);
	if allocation_error != nil
	{
		ui.status, ui.run_selected = .Out_Of_Memory, -1;
		return;
	}
	cursor: int;
	selected: i32 = -1;
	for entry, index in ui.runs.entries
	{
		if ui.recording_filter == .All || (ui.recording_filter == .With && entry.recording == .Present) ||
			(ui.recording_filter == .Without && entry.recording == .Missing)
		{
			ui.visible_runs[cursor] = index;
			if i32(index) == ui.run_selected
			{
				selected = i32(cursor);
			}
			cursor += 1;
		}
	}
	ui.run_focus = selected;
	if selected < 0
	{
		ui.run_selected = -1;
	}
	ui.run_scroll = 0;
}

results_refresh :: proc(v: ^Viewer)
{
	selected: string;
	selected_buffer: File_Path_Buffer;
	if v.ui.run_selected >= 0 && int(v.ui.run_selected) < len(v.ui.runs.entries)
	{
		path: string = v.ui.runs.entries[v.ui.run_selected].path;
		copy(selected_buffer[:], path);
		selected = string(selected_buffer[:len(path)]);
	}
	results_paths_close(&v.ui.runs);
	delete(v.ui.visible_runs);
	v.ui.visible_runs = nil;
	v.ui.run_selected, v.ui.run_focus, v.ui.run_scroll, v.ui.run_pressed = -1, -1, 0, 0;
	v.ui.status, v.ui.viewport_status_owner = results_scan_case(&v.ui.runs, benchmark_package(v.launch.package_index), v.budget-min(v.budget, viewer_content_bytes(v))), nil;
	if v.ui.status != .Ok
	{
		return;
	}
	for entry, index in v.ui.runs.entries
	{
		if entry.path == selected
		{
			v.ui.run_selected = i32(index);
		}
	}
	results_filter(v);
}
