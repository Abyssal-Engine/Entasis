package workload

import "core:fmt"
import "core:os"
import "core:strconv"
import "core:strings"
import physics "entasis:physics"

BENCHMARK_COMPONENTS :: #config(ENTASIS_BENCHMARK_COMPONENTS, "all");
#assert(BENCHMARK_COMPONENTS == "common" || BENCHMARK_COMPONENTS == "all");
Extension_CSV_State :: enum u8
{
	Existing,
	Empty,
}

// frozen public-Odin parity fixtures. helpers do not instrument normal engine paths
Extension_Arguments :: struct
{
	workers: int,
	output: string,
}

extension_arguments :: proc(args: []string) -> (Extension_Arguments, Admission)
{
	result: Extension_Arguments;
	if len(args) != 3
	{
		return {}, .Invalid;
	}
	for arg in args[1:]
	{
		if strings.has_prefix(arg, "--worker-count=")
		{
			if result.workers != 0
			{
				return {}, .Invalid;
			}
			n: int;
			ok: bool;
			n, ok = strconv.parse_int(arg[len("--worker-count="):]);
			if !ok || n <= 0 || n > physics.MAXIMUM_WORKER_COUNT
			{
				return {}, .Invalid;
			}
			result.workers = n;
		}
		else if strings.has_prefix(arg, "--output=")
		{
			if len(result.output) != 0
			{
				return {}, .Invalid;
			}
			result.output = arg[len("--output="):];
		}
		else
		{
			return {}, .Invalid;
		}
	}
	if result.workers == 0 || len(result.output) == 0
	{
		return {}, .Invalid;
	}
	return result, .Ok;
}

extension_require :: proc(status: physics.Status, operation: string)
{
	if status != .Ok
	{
		fmt.eprintfln("extension_fixture_failed operation=%s status=%v", operation, status);
		os.exit(1);
	}
}

extension_csv_open :: proc(path: string) -> (^os.File, Extension_CSV_State)
{
	info: os.File_Info;
	stat_error: os.Error;
	info, stat_error = os.stat(path, context.temp_allocator);
	if stat_error != nil && stat_error != os.Error(os.General_Error.Not_Exist)
	{
		panic("cannot stat CSV output");
	}
	state: Extension_CSV_State = .Existing;
	if stat_error != nil || info.size == 0
	{
		state = .Empty;
	}
	file: ^os.File;
	err: os.Error;
	file, err = os.open(path, {.Write, .Append, .Create}, os.Permissions_Default_File);
	if err != nil
	{
		panic("cannot open CSV output");
	}
	return file, state;
}

extension_csv_close :: proc(file: ^os.File)
{
	if os.close(file) != nil
	{
		panic("cannot close CSV output");
	}
}
