package destruction_benchmark

import "core:strings"
import workload "entasis_tools:benchmark/workload"

batch_arguments :: proc (arguments: []string) -> (workload.Extension_Arguments, bit_set[Scene], Batch_Execution, workload.Admission)
{
	if len(arguments) < 3 || len(arguments) > 5
	{
		return {}, {}, .Caller, .Invalid;
	}
	common: [4]string;
	common[0] = arguments[0];
	count: int = 1;
	execution: Batch_Execution;
	execution_count: int;
	for argument in arguments[1:]
	{
		if strings.has_prefix(argument, "--destruction-execution=")
		{
			execution_count += 1;
			if execution_count > 1
			{
				return {}, {}, .Caller, .Invalid;
			}
			switch argument[len("--destruction-execution="):]
			{
			case "caller": execution = .Caller;
			case "mailbox": execution = .Mailbox;
			case: return {}, {}, .Caller, .Invalid;
			}
		}
		else
		{
			if count == len(common)
			{
				return {}, {}, .Caller, .Invalid;
			}
			common[count] = argument;
			count += 1;
		}
	}
	args: workload.Extension_Arguments;
	scenes: bit_set[Scene];
	admission: workload.Admission;
	args, scenes, admission = destruction_arguments(common[:count]);
	if admission != .Ok || execution_count > 0 && scenes != {.Batch_Fixed} ||
		(.Batch_Fixed in scenes || .Lifecycle_Fixed in scenes) && args.workers > 32
	{
		return {}, {}, .Caller, .Invalid;
	}
	when DESTRUCTION_API == "lowlevel"
	{
		if .Batch_Fixed in scenes
		{
			return {}, {}, .Caller, .Invalid;
		}
	}
	return args, scenes, execution, .Ok;
}
