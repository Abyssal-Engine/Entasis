package results

import "core:fmt"
import "core:math"
import "core:strconv"
import "core:strings"

query_positive_count :: proc "contextless" (value: string, limit: u64 = 1_000_000) -> (int, Status)
{
	if len(value) == 0
	{
		return 0, .Invalid_Measurement;
	}
	count: u64;
	for character in value
	{
		if character < '0' || character > '9' || count > (limit-u64(character-'0'))/10
		{
			return 0, .Invalid_Measurement;
		}
		count = count*10+u64(character-'0');
	}
	return int(count), .Ok if count > 0 && count <= limit else .Invalid_Measurement;
}

query_group_column :: proc(group, components: string) -> (string, Status)
{
	routes: [4]string = {"convex", "compound", "mesh", "native_custom"};
	operations: [12]string = {"ray_closest", "ray_filtered", "ray_all", "sweep_closest", "sweep_all", "geometric_overlap", "direct_collision", "collision_batch", "closest_point", "shape_distance", "depenetration", "overlap_any"};
	for route in routes
	{
		for operation, index in operations
		{
			if index >= 8 && components != "all"
			{
				continue;
			}
			if group == fmt.tprintf("%s.%s", route, operation)
			{
				return fmt.aprintf("%s_%s", route, operation), .Ok;
			}
		}
	}
	return "", .Invalid_Measurement;
}

query_measurement_read :: proc(records: [][]string, package_name: string, worker: int) -> (Query_Measurement, Outcome)
{
	settings: Query_Measurement;
	if package_name != "query_extensions" && package_name != "spatial_query_trace" && package_name != "spatial_query_batch"
	{
		return settings, {status=.Ok};
	}
	header: []string = records[0];
	for name, index in header
	{
		for prior in header[:index]
		{
			if name == prior
			{
				return {}, report_error(.Invalid_Header, "duplicate query header: %s", name);
			}
		}
	}
	if _, status := header_index(header, "query_case"); status == .Ok
	{
		if package_name != "query_extensions"
		{
			return {}, report_error(.Invalid_Header, "query case requires query_extensions");
		}
		return query_case_read(records, worker);
	}
	for name in ([2]string{"query_operation", "query_cell"})
	{
		if _, status := header_index(header, name); status == .Ok
		{
			return {}, report_error(.Invalid_Header, "partial query case metadata");
		}
	}
	group_column, group_status := header_index(header, "query_group");
	repetitions_column, repetitions_status := header_index(header, "query_repetitions");
	warmup_column, warmup_status := header_index(header, "query_warmup_repetitions");
	family_column, family_status := header_index(header, "query_family");
	metadata_count: int = (1 if group_status == .Ok else 0)+(1 if repetitions_status == .Ok else 0)+(1 if warmup_status == .Ok else 0);
	if (metadata_count != 0 && metadata_count != 3) || (metadata_count > 0 && package_name != "query_extensions") ||
		(family_status == .Ok && package_name != "spatial_query_trace")
	{
		return {}, report_error(.Invalid_Header, "partial or inapplicable query selection metadata");
	}
	for row, row_index in records[1:]
	{
		if len(row) != len(header)
		{
			return {}, report_error(.Csv_Invalid, "query column count mismatch");
		}
		current: Query_Measurement;
		if package_name == "spatial_query_batch"
		{
			current.execution = "caller";
			current.timer = "legacy-worker-construction";
			if column, status := header_index(header, "query_execution"); status == .Ok
			{
				current.execution = row[column];
				current.timer = "prepared-post-join";
				if current.execution != "caller" && current.execution != "mailbox"
				{
					return {}, report_error(.Invalid_Measurement, "invalid query execution");
				}
			}
		}
		if package_name == "query_extensions"
		{
			current.case_name = "control";
		}
		if column, status := header_index(header, "benchmark_components"); status == .Ok
		{
			current.components = row[column];
			if current.components != "common" && current.components != "all"
			{
				return {}, report_error(.Invalid_Measurement, "invalid query components");
			}
		}
		if metadata_count == 3
		{
			current.group = row[group_column];
			selected, selection_status := query_group_column(current.group, current.components);
			defer delete(selected);
			var_status: Status;
			current.repetitions, var_status = query_positive_count(row[repetitions_column]);
			current.warmup_repetitions, warmup_status = query_positive_count(row[warmup_column]);
			count_column, count_status := header_index(header, "query_count_per_operation");
			if selection_status != .Ok || var_status != .Ok || warmup_status != .Ok || count_status != .Ok
			{
				return {}, report_error(.Invalid_Measurement, "invalid focused query selection or counts");
			}
			calls, calls_status := query_positive_count(row[count_column], 8192*1_000_000);
			if calls_status != .Ok || u64(calls) != 8192*u64(current.repetitions)
			{
				return {}, report_error(.Invalid_Measurement, "focused query call accounting mismatch");
			}
			state_column, state_status := header_index(header, "cq01_state");
			if state_status != .Ok || row[state_column] != "Excluded"
			{
				return {}, report_error(.Invalid_Measurement, "focused query total must be excluded");
			}
			if column, status := header_index(header, "cq01_elapsed_ms"); status == .Ok && row[column] != "excluded"
			{
				return {}, report_error(.Invalid_Measurement, "focused additional total must be excluded");
			}
			selected_columns, group_columns: int;
			for name, column in header
			{
				if name == "physics_elapsed_ms" || name == "cq01_elapsed_ms"
				{
					continue;
				}
				if !strings.has_suffix(name, "_ms") && !strings.has_suffix(name, "_hits") && !strings.has_suffix(name, "_checksum")
				{
					continue;
				}
				group_columns += 1;
				if name == fmt.tprintf("%s_ms", selected) || name == fmt.tprintf("%s_hits", selected) || name == fmt.tprintf("%s_checksum", selected)
				{
					value, parsed := strconv.parse_f64(row[column]);
					if !parsed || math.is_nan(value) || math.is_inf(value) || value < 0 || (strings.has_suffix(name, "_ms") && value <= 0)
					{
						return {}, report_error(.Invalid_Measurement, "invalid executed focused group");
					}
					if strings.has_suffix(name, "_ms")
					{
						total_column, total_status := header_index(header, "physics_elapsed_ms");
						if total_status != .Ok || row[column] != row[total_column]
						{
							return {}, report_error(.Invalid_Measurement, "focused elapsed total differs from selected group");
						}
					}
					selected_columns += 1;
				}
				else if row[column] != "excluded"
				{
					return {}, report_error(.Invalid_Measurement, "unselected query group must be excluded");
				}
			}
			if selected_columns != 3 || group_columns != (144 if current.components == "all" else 96)
			{
				return {}, report_error(.Invalid_Header, "missing focused group columns");
			}
		}
		if package_name == "query_extensions" && metadata_count == 0
		{
			if column, status := header_index(header, "query_count_per_operation"); status == .Ok
			{
				count, count_status := query_positive_count(row[column], 8192);
				if count_status != .Ok || count != 8192
				{
					return {}, report_error(.Invalid_Measurement, "complete extension workload requires 8192 calls per operation");
				}
			}
			for name, column in header
			{
				if name != "cq01_elapsed_ms" && (strings.has_suffix(name, "_ms") || strings.has_suffix(name, "_hits") || strings.has_suffix(name, "_checksum")) && row[column] == "excluded"
				{
					return {}, report_error(.Invalid_Measurement, "excluded query group requires focused metadata");
				}
			}
		}
		if package_name == "spatial_query_trace" || package_name == "spatial_query_batch"
		{
			current.family = "all";
			current.warmup_batches = 10;
			if family_status == .Ok
			{
				current.family = row[family_column];
			}
			if current.family != "all" && current.family != "ray" && current.family != "sphere-cast" && current.family != "aabb-presence"
			{
				return {}, report_error(.Invalid_Measurement, "invalid query family");
			}
			for name, index in ([2]string{"warmup_batches", "measured_batches"})
			{
				column, status := header_index(header, name);
				if status != .Ok
				{
					return {}, report_error(.Invalid_Header, "missing spatial work count");
				}
				count, count_status := query_positive_count(row[column]);
				if count_status != .Ok
				{
					return {}, report_error(.Invalid_Measurement, "invalid spatial work count");
				}
				if index == 0
				{
					current.warmup_batches = count;
				}
				else
				{
					current.measured_batches = count;
				}
			}
			if current.family != "all"
			{
				if column, status := header_index(header, "ray_pattern"); status == .Ok && row[column] == "oblique" && current.family != "ray"
				{
					return {}, report_error(.Invalid_Measurement, "oblique requires rays");
				}
			}
			if package_name == "spatial_query_trace"
			{
				total: f64;
				for family, index in ([3]string{"ray", "sphere_cast", "overlap"})
				{
					family_names: [3]string = {"ray", "sphere-cast", "aabb-presence"};
					family_name: string = family_names[index];
					for suffix in ([5]string{"_query_count", "_hit_count", "_checksum", "_elapsed_ms", "_queries_per_second"})
					{
						name: string = fmt.tprintf("%s%s", family, suffix);
						column, status := header_index(header, name);
						if status != .Ok && family_status != .Ok
						{
							continue;
						}
						if status != .Ok
						{
							return {}, report_error(.Invalid_Header, "missing selected spatial family column: %s", name);
						}
						if current.family != "all" && current.family != family_name
						{
							if row[column] != "excluded"
							{
								return {}, report_error(.Invalid_Measurement, "skipped spatial family must be excluded");
							}
							continue;
						}
						value, parsed := strconv.parse_f64(row[column]);
						if !parsed || math.is_nan(value) || math.is_inf(value) || value <= 0 ||
							(suffix == "_query_count" && value != f64(50_000 if index == 0 else 25_000)) ||
							(suffix == "_hit_count" && value != f64(25_000 if index == 0 else 12_500))
						{
							return {}, report_error(.Invalid_Measurement, "invalid executed spatial family");
						}
						if suffix == "_elapsed_ms"
						{
							total += value;
						}
					}
				}
				if total > 0
				{
					column, status := header_index(header, "physics_elapsed_ms");
					if status != .Ok
					{
						return {}, report_error(.Invalid_Header, "missing spatial total");
					}
					value, parsed := strconv.parse_f64(row[column]);
					if !parsed || abs(value-total) > 0.00000001
					{
						return {}, report_error(.Invalid_Measurement, "spatial total differs from executed families");
					}
				}
			}
		}
		if row_index > 0 && current != settings
		{
			return {}, report_error(.Invalid_Measurement, "query selection, counts or components differ within lane");
		}
		settings = current;
	}
	return settings, {status=.Ok};
}
