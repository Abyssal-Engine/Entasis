package results

import "core:math"
import "core:strconv"

summarize_records :: proc(records: [][]string, path: string, expected_rows, worker_count: int, package_name: string, cohort: Cohort = .Unpaired) -> (Lane_Summary, Outcome)
{
	if len(records) != expected_rows + 1
	{
		return {}, report_error(
			.Invalid_Row_Count,
			"wrong row count in %s: expected %d, got %d",
			path,
			expected_rows,
			len(records) - 1,
		);
	}
	worker_column: int = -1;
	for name, column in records[0]
	{
		if name == "worker_count"
		{
			if worker_column >= 0
			{
				return {}, report_error(.Invalid_Header, "duplicated worker_count in %s", path);
			}
			worker_column = column;
		}
	}
	if worker_column < 0 && workload_kind(package_name) != .Legacy
	{
		return {}, report_error(.Invalid_Header, "required worker_count missing in %s", path);
	}
	for record, row_index in records[1:]
	{
		if len(record) != len(records[0])
		{
			return {}, report_error(.Csv_Invalid, "column count mismatch in %s row %d", path, row_index+2);
		}
		if worker_column >= 0
		{
			worker: i64;
			parsed: bool;
			if worker, parsed = strconv.parse_i64(record[worker_column]); !parsed || worker != i64(worker_count)
			{
				return {}, report_error(.Invalid_Measurement, "worker mismatch in %s row %d: expected %d", path, row_index+2, worker_count);
			}
		}
	}
	query, query_status := query_measurement_read(records, package_name, worker_count);
	if query_status.status != .Ok
	{
		return {}, query_status;
	}
	profile: string;
	profile_status: Outcome;
	profile, profile_status = precision_profile(records);
	if profile_status.status != .Ok
	{
		return {}, profile_status;
	}
	if package_name == "solver_contact_work" && profile != "float32"
	{
		return {}, report_error(.Invalid_Measurement, "contact-work requires explicit Float32 precision");
	}
	precision: Precision_Result;
	if package_name == "large_world_precision"
	{
		precision_status: Outcome;
		precision, precision_status = precision_result_summary(records, worker_count);
		if precision_status.status != .Ok
		{
			return {}, precision_status;
		}
		if precision.mode == "memory"
		{
			return {profile=profile, precision=precision, worker_count=worker_count, sample_count=expected_rows, recording_mode=.Off, timing_method=.Allocator_Instrumented}, {status=.Ok};
		}
	}
	recording_mode, timing_method, recording_status := recording_conditions(records);
	if recording_status.status != .Ok
	{
		return {}, recording_status;
	}
	physical: Physical_Summary;
	physical_result: Outcome;
	physical, physical_result = physical_result_summary(records, package_name);
	if physical_result.status != .Ok
	{
		return {}, physical_result;
	}
	contact: Contact_Work_Summary;
	if package_name == "solver_contact_work"
	{
		contact_result: Outcome;
		contact, contact_result = contact_work_summary(records);
		if contact_result.status != .Ok
		{
			return {}, contact_result;
		}
	}
	domain: Domain_Work_Summary;
	domain_result: Outcome;
	domain, domain_result = domain_work_summary(records, package_name, cohort);
	if domain_result.status != .Ok
	{
		return {}, domain_result;
	}
	case_status_index, case_header_status := header_index(records[0], "case_status");
	measurement_name: string = "fixed_elapsed_ms" if workload_kind(package_name) == .Fixed else "physics_elapsed_ms";
	metric_status_name: string = "metric_status";
	if package_name == "spatial_query_batch"
	{
		measurement_name = "ray_elapsed_ms";
		metric_status_name = "case_status";
	}
	metric_status_index, metric_header_status := header_index(records[0], metric_status_name);
	if domain.control_mode == .Fixed || domain.control_mode == .Box_Hull
	{
		measurement_name = "domain_elapsed_ms";
	}
	measurement_index, measurement_header_status := header_index(records[0], measurement_name);
	if case_header_status != .Ok || metric_header_status != .Ok || measurement_header_status != .Ok
	{
		return {}, report_error(.Invalid_Header, "required header missing or duplicated in %s", path);
	}
	measurements := make([]f64, expected_rows);
	defer delete(measurements);
	throughputs: []f64;
	if package_name == "spatial_query_batch" || package_name == "spatial_query_trace"
	{
		throughputs = make([]f64, expected_rows);
	}
	defer delete(throughputs);
	ray_checksum: u64;
	parameters: string;
	measured_steps := 0;
	parameter_columns: [2]int;
	if workload_kind(package_name) != .Legacy
	{
		names: [2]string = {"benchmark_parameters", "measured_passes" if workload_kind(package_name) == .Fixed else "step_index"};
		for name, index in names
		{
			column, status := header_index(records[0], name);
			if status != .Ok
			{
				return {}, report_error(.Invalid_Header, "required configuration header missing or duplicated: %s", name);
			}
			parameter_columns[index] = column;
		}
	}
	ray_pattern: string;
	ray_pattern_column: int = -1;
	if package_name == "spatial_query_batch" || package_name == "spatial_query_trace"
	{
		ray_pattern = "axial";
		for name, index in records[0]
		{
			if name == "ray_pattern"
			{
				if ray_pattern_column >= 0
				{
					return {}, report_error(.Invalid_Header, "duplicated ray_pattern in %s", path);
				}
				ray_pattern_column = index;
			}
		}
	}
	ray_columns: [7]int;
	if package_name == "spatial_query_batch"
	{
		names: [7]string = {"worker_count", "batch_size", "ray_query_count", "warmup_batches", "measured_batches", "ray_hit_count", "ray_checksum"};
		parameter_column: int;
		parameter_status: Status;
		parameter_column, parameter_status = header_index(records[0], "benchmark_parameters");
		_ = parameter_column;
		if len(records[0]) != len(names) + 2 + (1 if len(profile) > 0 else 0) + (1 if ray_pattern_column >= 0 else 0) + (1 if query.timer == "prepared-post-join" else 0) + (1 if parameter_status == .Ok else 0)
		{
			return {}, report_error(.Invalid_Header, "unexpected ray CSV columns in %s", path);
		}
		for name, index in names
		{
			column, status := header_index(records[0], name);
			if status != .Ok
			{
				return {}, report_error(.Invalid_Header, "required ray header missing or duplicated: %s in %s", name, path);
			}
			ray_columns[index] = column;
		}
	}
	unit_column, query_column: int;
	measured_units, query_count: int;
	if package_name == "spatial_query_batch" || package_name == "spatial_query_trace"
	{
		unit_status, query_status: Status;
		unit_column, unit_status = header_index(records[0], "measured_batches");
		query_column, query_status = header_index(records[0], "ray_query_count" if package_name == "spatial_query_batch" else "query_count");
		if unit_status != .Ok || query_status != .Ok
		{
			return {}, report_error(.Invalid_Header, "query normalization requires measured batch and query counts");
		}
	}
	for row_index in 0..<expected_rows
	{
		record := records[row_index + 1];
		if ray_pattern_column >= 0
		{
			pattern: string = record[ray_pattern_column];
			if (pattern != "axial" && pattern != "oblique") || (row_index > 0 && pattern != ray_pattern)
			{
				return {}, report_error(.Invalid_Measurement, "invalid or mixed ray pattern in %s row %d", path, row_index+2);
			}
			ray_pattern = pattern;
		}
		if record[case_status_index] != "ok" || record[metric_status_index] != "ok"
		{
			return {}, report_error(.Invalid_Status, "non-ok status in %s row %d", path, row_index + 2);
		}
		if package_name == "spatial_query_batch"
		{
			expected: [6]u64 = {u64(worker_count), 256, 50_000, u64(query.warmup_batches), u64(query.measured_batches), 25_000};
			for column, index in ray_columns
			{
				value, parsed := strconv.parse_u64(record[column]);
				if !parsed || (index < len(expected) && value != expected[index])
				{
					return {}, report_error(.Invalid_Measurement, "ray workload mismatch in %s row %d", path, row_index + 2);
				}
				if index == len(expected)
				{
					if row_index > 0 && value != ray_checksum
					{
						return {}, report_error(.Invalid_Measurement, "ray checksum mismatch in %s row %d", path, row_index + 2);
					}
					ray_checksum = value;
				}
			}
		}
		if workload_kind(package_name) != .Legacy
		{
			row_parameters := record[parameter_columns[0]];
			steps, steps_parsed := strconv.parse_i64(record[parameter_columns[1]]);
			if len(row_parameters) == 0 || !steps_parsed || steps <= 0 || steps > 1_000_000 ||
			(row_index > 0 && (parameters != row_parameters || measured_steps != int(steps)))
			{
				return {}, report_error(.Invalid_Measurement, "configuration, measured steps or worker mismatch in %s row %d", path, row_index+2);
			}
			parameters = row_parameters;
			measured_steps = int(steps);
		}
		if package_name == "spatial_query_batch" || package_name == "spatial_query_trace"
		{
			units, units_parsed := strconv.parse_i64(record[unit_column]);
			queries, queries_parsed := strconv.parse_i64(record[query_column]);
			if !units_parsed || units <= 0 || units > 1_000_000 || !queries_parsed || queries <= 0 || queries > i64(max(i32)) ||
				(package_name == "spatial_query_trace" && queries != i64(100_000 if query.family == "all" else 50_000 if query.family == "ray" else 25_000)) ||
				(row_index > 0 && (units != i64(measured_units) || queries != i64(query_count)))
			{
					return {}, report_error(.Invalid_Measurement, "query measured counts differ or are nonpositive");
			}
			measured_units, query_count = int(units), int(queries);
		}
		measurement, parsed := strconv.parse_f64(record[measurement_index]);
		if !parsed || math.is_nan(measurement) || math.is_inf(measurement) || measurement <= 0
		{
			return {}, report_error(.Invalid_Measurement, "invalid %s in %s row %d", measurement_name, path, row_index + 2);
		}
		measurements[row_index] = measurement;
		if len(throughputs) > 0
		{
			throughputs[row_index] = f64(query_count)*f64(measured_units)/(measurement*1000);
		}
	}
	mean: f64 = arithmetic_mean(measurements);
	sort_measurements(measurements);
	middle := expected_rows / 2;
	median := measurements[middle];
	if expected_rows % 2 == 0
	{
		median = (measurements[middle - 1] + measurements[middle]) / 2;
	}
	median_throughput: f64;
	if len(throughputs) > 0
	{
		sort_measurements(throughputs);
		median_throughput = throughputs[middle];
		if expected_rows%2 == 0
		{
			median_throughput = (throughputs[middle-1]+throughputs[middle])/2;
		}
	}
	if query.case_name == "hierarchy" || query.case_name == "global" || query.case_name == "collision-batch"
	{
		query_count, measured_units = query.queries, 1;
		median_throughput = f64(query.queries)*0.001/median;
	}
	summary: Lane_Summary = {
		domain=domain,
		contact=contact,
		query=query,
		profile=profile, precision=precision,
		recording_mode=recording_mode, timing_method=timing_method,
		worker_count = worker_count,
		sample_count = expected_rows,
		mean = mean,
		median = median,
		minimum = measurements[0],
		maximum = measurements[len(measurements) - 1],
		ray_checksum = ray_checksum,
		ray_pattern = ray_pattern,
		measured_units=measured_units, query_count=query_count, median_throughput=median_throughput, physical=physical,
		benchmark_parameters = parameters,
		measured_steps = measured_steps if workload_kind(package_name) != .Fixed else 0,
		measured_passes = measured_steps if workload_kind(package_name) == .Fixed else 0,
	};
	normalization: Outcome;
	summary.primary_unit, summary.primary_divisor, normalization = metric_normalization(package_name, measurement_name, summary, records);
	if normalization.status != .Ok
	{
		return {}, normalization;
	}
	return summary, {status=.Ok};
}
