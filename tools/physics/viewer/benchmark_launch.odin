package physics_viewer

import command_line "entasis_tools:command_line"

import "core:fmt"
import "core:strings"
import "core:strconv"
import rl "vendor:raylib"
import support "entasis_tools:benchmark/workload"
import scene "entasis_tools:physics/scene"

POWERSHELL :: #config(ENTASIS_VIEWER_POWERSHELL, "pwsh");
Launch_State :: enum
{
	Closed, Editing, Requested, Preparing, Running, Finished,
}
Benchmark_Launch :: struct
{
	state: Launch_State,
	package_index: i32,
	workers: Worker_Counts,
	available_workers: int,
	repeats: [16]u8,
	variant: [128]u8,
	shape: i32,
	record: support.Recording_Mode,
	components: i32,
	options: support.Options,
	scroll: rl.Vector2,
	fields: [26][128]u8,
	diagnostic: [256]u8,
	missing_settings: scene.Availability,
}
Launch_Operation :: enum
{
	Benchmark, Build_And_Benchmark,
}
Launch_Phase :: enum
{
	Run, Build,
}
Launch_Request :: struct
{
	arguments, run_arguments: [dynamic]string,
	operation: Launch_Operation,
	phase: Launch_Phase,
	package_index: i32,
}

launch_open :: proc(v: ^Viewer)
{
	form: ^Benchmark_Launch = &v.launch;
	definitions: [len(BENCHMARKS)]Benchmark_Definition = BENCHMARKS;
	form.state = .Editing;
	if form.variant[0] == 0
	{
		copy(form.variant[:], "viewer");
	}
	form.missing_settings = .Unavailable;
	form.record = .Off;
	form.available_workers = min(64, launch_available_workers());
	if form.repeats[0] == 0
	{
		form.workers = {1};
		copy(form.repeats[:], "1");

	}
	if form.fields[5][0] == 0 && .Workload_Settings in definitions[form.package_index].capabilities
	{
		v.ui.status, v.ui.viewport_status_owner = launch_fill_missing(form), nil;
		form.diagnostic = {};
	}
	form.scroll = {};
	v.ui.text_field, v.ui.edit.active, v.ui.dropdown = 0, 0, 0;
	v.cursor.playback, v.cursor.accumulator = .Paused, 0;
}

launch_admit :: proc(form: ^Benchmark_Launch, operation: Launch_Operation) -> (Launch_Request, scene.Status)
{
	definitions: [len(BENCHMARKS)]Benchmark_Definition = BENCHMARKS;
	if BENCHMARK_HOST not_in definitions[form.package_index].hosts
	{
		return {}, .Unsupported;
	}
	if form.missing_settings == .Available
	{
		return {}, .Invalid_Data;
	}
	worker_buffer: [192]u8;
	workers: string = worker_arguments(form.workers, worker_buffer[:]);
	repeats_text: string = strings.string_from_null_terminated_ptr(raw_data(form.repeats[:]), 16);
	repeats: int;
	repeats_status: command_line.Admission;
	repeats, repeats_status = command_line.parse_integer(repeats_text);
	if repeats_status != .Ok || repeats < 1 || repeats > 2147483647
	{
		return {}, .Invalid_Data;
	}
	available_workers: int = launch_available_workers();
	if available_workers < 1
	{
		copy(form.diagnostic[:255], "Cannot determine available CPUs");
		return {}, .Invalid_Data;
	}
	available_workers = min(available_workers, 64);
	if worker_count(form.workers) == 0
	{
		copy(form.diagnostic[:255], "Select at least one thread count");
		return {}, .Invalid_Data;
	}
	first_worker: int;
	for worker in 1 ..= 64
	{
		if worker not_in form.workers
		{
			continue;
		}
		if worker > available_workers
		{
			fmt.bprintf(form.diagnostic[:255], "Thread counts must be between 1 and %d available CPUs", available_workers);
			return {}, .Invalid_Data;
		}
		if first_worker == 0
		{
			first_worker = worker;
		}
	}
	package_name: string = benchmark_package(form.package_index);
	request: Launch_Request = {package_index=form.package_index, operation=operation};
	status: scene.Status = .Invalid_Data;
	defer if status != .Ok
	{
		launch_request_close(&request);
	}
	when ODIN_OS == .Windows
	{
		append(&request.arguments, strings.clone(POWERSHELL), strings.clone("-NoProfile"), strings.clone("-ExecutionPolicy"), strings.clone("Bypass"),
			strings.clone("-File"), strings.clone("tools/benchmark/scripts/windows/run_benchmark.ps1"));
	}
	else
	{
		append(&request.arguments, strings.clone("bash"), strings.clone("tools/benchmark/scripts/linux/run_benchmark.sh"));
	}
	launch_argument(&request, "Package", "package", package_name);
	launch_argument(&request, "Configuration", "configuration", "release");
	launch_argument(&request, "Record", "record", "on" if form.record == .On && support.recording_supported(package_name) == .Ok else "off");
	when ODIN_OS == .Windows
	{
		if .Windows_Components in definitions[form.package_index].capabilities
		{
			launch_argument(&request, "Components", "components", "all" if form.components == 0 else "common");
		}
	}
	if operation == .Build_And_Benchmark
	{
		for argument, index in request.arguments
		{
			value: string = argument;
			when ODIN_OS == .Windows
			{
				if index == 5
				{
					value = "tools/benchmark/scripts/windows/build_benchmarks.ps1";
				}
			}
			else
			{
				if index == 1
				{
					value = "tools/benchmark/scripts/linux/build_benchmarks.sh";
				}
			}
			append(&request.run_arguments, strings.clone(value));
		}
	}
	launch_argument(&request, "Workers", "workers", workers);
	launch_argument(&request, "Runs", "runs", repeats_text);
	if .Workload_Settings in definitions[form.package_index].capabilities
	{
		variant: string = strings.string_from_null_terminated_ptr(raw_data(form.variant[:]), 128);
		if len(variant) == 0 || variant == "." || variant == ".."
		{
			return {}, status;
		}
		for c in variant
		{
			if !(c >= 'a' && c <= 'z') && !(c >= 'A' && c <= 'Z') && !(c >= '0' && c <= '9') && c != '_' && c != '-' && c != '.'
			{
				return {}, status;
			}
		}
		shapes: [5]string = {"box", "sphere", "capsule", "cylinder", "hull"};
		launch_argument(&request, "Shape", "shape", shapes[form.shape]);
		launch_argument(&request, "Variant", "variant", variant);
		argument_storage: [29][160]u8;
		arguments: [29]string;
		arguments[0] = fmt.bprintf(argument_storage[0][:], "--shape=%s", shapes[form.shape]);
		arguments[1] = fmt.bprintf(argument_storage[1][:], "--worker-count=%d", first_worker);
		arguments[2] = "--output=preview.csv";
		argument_count: int = 3;
		option_names: [len(support.OPTION_NAMES)]string = support.OPTION_NAMES;
		for &field, index in form.fields
		{
			value: string = strings.string_from_null_terminated_ptr(raw_data(field[:]), 128);
			if len(value) == 0 || index == 0
			{
				continue;
			}
			name: string = option_names[index];
			arguments[argument_count] = fmt.bprintf(argument_storage[argument_count][:], "--%s=%s", name, value);
			argument_count += 1;
			windows_name: [32]u8;
			name_count: int;
			for byte in transmute([]u8)name
			{
				if byte != '-'
				{
					windows_name[name_count] = byte;
					name_count += 1;
				}
			}
			launch_argument(&request, string(windows_name[:name_count]), name, value);
		}
		workload: support.Workload;
		workload_status: support.Admission;
		workload, workload_status = support.workload_from_package(package_name);
		if workload_status != .Ok
		{
			return {}, .Unsupported;
		}
		diagnostic: string;
		form.options, diagnostic = support.parse_workload_options(workload, arguments[:argument_count]);
		if len(diagnostic) > 0
		{
			copy(form.diagnostic[:255], diagnostic);
			return {}, status;
		}
	}
	if operation == .Build_And_Benchmark
	{
		request.arguments, request.run_arguments = request.run_arguments, request.arguments;
		request.phase = .Build;
	}
	status = .Ok;
	return request, status;
}

launch_argument :: proc(request: ^Launch_Request, windows_name, linux_name, value: string)
{
	when ODIN_OS == .Windows
	{
		append(&request.arguments, fmt.aprintf("-%s", windows_name));
	}
	else
	{
		append(&request.arguments, fmt.aprintf("--%s", linux_name));
	}
	append(&request.arguments, strings.clone(value));
}

launch_request_close :: proc(request: ^Launch_Request)
{
	for argument in request.arguments
	{
		delete(argument);
	}
	delete(request.arguments);
	for argument in request.run_arguments
	{
		delete(argument);
	}
	delete(request.run_arguments);
	request^ = {};
}

launch_defaults :: proc(v: ^Viewer)
{
	index: i32 = v.launch.package_index;
	v.ui.status, v.ui.viewport_status_owner = .Ok, nil;
	v.launch = {package_index=index};
	launch_open(v);
}

launch_select_case :: proc(v: ^Viewer, index: i32)
{
	previous: Benchmark_Launch = v.launch;
	v.ui.status = close_content(v);
	if v.ui.status != .Ok
	{
		return;
	}
	v.launch = {package_index=index};
	v.ui.results = .Unavailable;
	v.ui.status, v.ui.viewport_status_owner = .Ok, nil;
	if previous.state == .Editing
	{
		launch_open(v);
		v.launch.workers, v.launch.repeats = previous.workers, previous.repeats;
		v.launch.record, v.launch.variant = previous.record, previous.variant;
	}
	results_refresh(v);
}

launch_fill_missing :: proc(form: ^Benchmark_Launch) -> scene.Status
{
	package_name: string = benchmark_package(form.package_index);
	workload: support.Workload;
	workload_status: support.Admission;
	workload, workload_status = support.workload_from_package(package_name);
	if workload_status != .Ok
	{
		return .Unsupported;
	}
	shapes: [5]string = {"box", "sphere", "capsule", "cylinder", "hull"};
	argument_storage: [28][160]u8;
	arguments: [28]string;
	arguments[0] = fmt.bprintf(argument_storage[0][:], "--shape=%s", shapes[form.shape]);
	arguments[1], arguments[2] = "--worker-count=1", "--output=preview.csv";
	argument_count: int = 3;
	names: [len(support.OPTION_NAMES)]string = support.OPTION_NAMES;
	for &field, index in form.fields
	{
		value: string = strings.string_from_null_terminated_ptr(raw_data(field[:]), 128);
		if index > 0 && len(value) > 0
		{
			arguments[argument_count] = fmt.bprintf(argument_storage[argument_count][:], "--%s=%s", names[index], value);
			argument_count += 1;
		}
	}
	options: support.Options;
	diagnostic: string;
	options, diagnostic = support.parse_workload_options(workload, arguments[:argument_count]);
	if len(diagnostic) > 0
	{
		copy(form.diagnostic[:255], diagnostic);
		return .Invalid_Data;
	}
	buffer: [support.PARAMETER_CAPACITY]u8;
	parameters: string;
	status: support.Admission;
	parameters, status = support.canonical_parameters(options, buffer[:]);
	if status != .Ok
	{
		return .Invalid_Data;
	}
	for field in strings.split_by_byte_iterator(&parameters, ';')
	{
		key, value: string;
		key, value, _ = command_line.split_once(field, '=');
		for name, index in names[:26]
		{
			if key == name && index > 0 && form.fields[index][0] == 0
			{
				launch_set_field(form, index, value);
			}
		}
	}
	form.missing_settings = .Unavailable;
	form.diagnostic = {};
	copy(form.diagnostic[:255], "Missing values filled from current defaults; review workload fields before running");
	return .Ok;
}

launch_set_field :: proc(form: ^Benchmark_Launch, index: int, value: string)
{
	form.fields[index] = {};
	written: int;
	remaining: string = value;
	for part in strings.split_by_byte_iterator(&remaining, ',')
	{
		if written > 0
		{
			written += copy(form.fields[index][written:127], ",");
		}
		formatted: string = part;
		buffer: [64]u8;
		if strings.contains_any(part, ".eE")
		{
			number: f32;
			admission: support.Admission;
			number, admission = support.parse_number(part);
			if admission == .Ok
			{
				formatted = strconv.write_float(buffer[:], f64(number), 'g', -1, 32);
				if len(formatted) > 0 && formatted[0] == '+'
				{
					formatted = formatted[1:];
				}
			}
		}
		written += copy(form.fields[index][written:127], formatted);
	}
}
