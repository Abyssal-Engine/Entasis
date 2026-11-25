package spatial_queries

import command_line "entasis_tools:command_line"

Argument_Status :: enum u8
{
	Ok,
	Invalid,
}

Argument_Option :: enum u8
{
	Worker_Count,
	Output,
	Ray_Pattern,
	Family, Warmup, Measured,
}

Arguments :: struct
{
	worker_count: int,
	output_path:  string,
	ray_pattern:  Ray_Pattern,
	query_family: string,
	families: bit_set[Query_Family],
	warmup_batches, measured_batches: int,
}

argument_value :: proc "contextless" (argument, prefix: string) -> (string, Argument_Status)
{
	if len(argument) <= len(prefix) || argument[:len(prefix)] != prefix
	{
		return "", .Invalid;
	}
	return argument[len(prefix):], .Ok;
}

Query_Family_Policy :: enum
{
	Allow, Reject,
}

parse_arguments :: proc "contextless" (arguments: []string, allow_query_family: Query_Family_Policy = .Allow) -> (Arguments, Argument_Status)
{
	if len(arguments) < 3 || len(arguments) > 7
	{
		return {}, .Invalid;
	}
	result: Arguments = {query_family="all", families={.Ray, .Sphere_Cast, .Overlap}, warmup_batches=WARMUP_BATCH_COUNT, measured_batches=MEASURED_BATCH_COUNT};
	seen: bit_set[Argument_Option; u8];
	for argument in arguments[1:]
	{
		value, status := argument_value(argument, "--worker-count=");
		if status == .Ok
		{
			if .Worker_Count in seen
			{
				return {}, .Invalid;
			}
			parsed: int;
			parsed_status: command_line.Admission;
			parsed, parsed_status = command_line.parse_positive_integer(value);
			result.worker_count = parsed;
			status = Argument_Status(parsed_status);
			if status != .Ok || result.worker_count > MAXIMUM_WORKER_COUNT
			{
				return {}, .Invalid;
			}
			seen += {.Worker_Count};
			continue;
		}
		value, status = argument_value(argument, "--output=");
		if status == .Ok
		{
			if .Output in seen || len(value) == 0
			{
				return {}, .Invalid;
			}
			result.output_path = value;
			seen += {.Output};
			continue;
		}
		value, status = argument_value(argument, "--ray-pattern=");
		if status == .Ok
		{
			if .Ray_Pattern in seen
			{
				return {}, .Invalid;
			}
			switch value
			{
			case "axial": result.ray_pattern = .Axial;
			case "oblique": result.ray_pattern = .Oblique;
			case: return {}, .Invalid;
			}
			seen += {.Ray_Pattern};
			continue;
		}
		value, status = argument_value(argument, "--query-family=");
		if status == .Ok
		{
			if .Family in seen || allow_query_family == .Reject
			{
				return {}, .Invalid;
			}
			switch value
			{
			case "all": result.families = {.Ray, .Sphere_Cast, .Overlap};
			case "ray": result.families = {.Ray};
			case "sphere-cast": result.families = {.Sphere_Cast};
			case "aabb-presence": result.families = {.Overlap};
			case: return {}, .Invalid;
			}
			result.query_family = value;
			seen += {.Family};
			continue;
		}
		for option in ([]Argument_Option{.Warmup, .Measured})
		{
			prefix: string = "--warmup-batches=" if option == .Warmup else "--measured-batches=";
			value, status = argument_value(argument, prefix);
			if status == .Ok
			{
				count: int;
				parsed: int;
				parsed_status: command_line.Admission;
				parsed, parsed_status = command_line.parse_positive_integer(value);
				count = parsed;
				status = Argument_Status(parsed_status);
				if status != .Ok || count > 1_000_000 || option in seen
				{
					return {}, .Invalid;
				}
				if option == .Warmup
				{
					result.warmup_batches = count;
				}
				else
				{
					result.measured_batches = count;
				}
				seen += {option};
				break;
			}
		}
		if status == .Ok
		{
			continue;
		}
		return {}, .Invalid;
	}
	if .Worker_Count not_in seen || .Output not_in seen || (result.ray_pattern == .Oblique && .Ray not_in result.families)
	{
		return {}, .Invalid;
	}
	return result, .Ok;
}
