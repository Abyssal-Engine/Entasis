package results

import "base:runtime"
import "core:math"
import "core:os"
import "core:strconv"
import "core:strings"

State :: enum
{
	Empty, Loading, Ready,
}

Unit :: enum
{
	Text, Milliseconds, Nanoseconds, Per_Second,
}

Availability :: enum
{
	Unavailable, Available,
}

Value :: struct
{
	value: f64,
	availability: Availability,
}

Column :: struct
{
	name: string,
	unit: Unit,
	summary: Summary,
}

Summary :: struct
{
	sample_count: int,
	median, minimum, maximum: f64,
}

Lane :: struct
{
	path: string,
	label: string,
	measurement: string,
	unit: Unit,
	records: [][]string,
	columns: []Column,
	values: []Value,
	summary: Lane_Summary,
	csv: CSV,
}

Dataset :: struct
{
	budget: u64,
	csv: CSV,
	diagnostic: string,
	state: State,
	path, package_name: string,
	lanes: [dynamic]Lane,
}

lane_close :: proc(lane: ^Lane)
{
	if lane.csv.storage == nil && len(lane.records) > 0
	{
		delete(lane.records[0]);
		delete(lane.records);
	}
	delete(lane.csv.storage);
	delete(lane.columns);
	delete(lane.values);
	delete(lane.path);
	delete(lane.label);
	lane^ = {};
}

lane_bytes :: proc(lane: ^Lane) -> u64
{
	bytes: u64 = u64(len(lane.csv.storage)+len(lane.path)+len(lane.label))+
		u64(len(lane.columns))*size_of(Column)+u64(len(lane.values))*size_of(Value);
	if lane.csv.storage == nil && len(lane.records) > 0
	{
		bytes += u64(len(lane.records))*size_of([]string)+u64(len(lane.records[0]))*size_of(string);
	}
	return bytes;
}

dataset_bytes :: proc(dataset: ^Dataset) -> u64
{
	bytes: u64 = u64(len(dataset.path)+len(dataset.package_name)+len(dataset.diagnostic)+len(dataset.csv.storage))+
		u64(cap(dataset.lanes))*size_of(Lane);
	for &lane in dataset.lanes
	{
		bytes += lane_bytes(&lane);
	}
	return bytes;
}

dataset_close :: proc(dataset: ^Dataset)
{
	for &lane in dataset.lanes
	{
		lane_close(&lane);
	}
	delete(dataset.lanes);
	delete(dataset.csv.storage);
	delete(dataset.path);
	delete(dataset.package_name);
	delete(dataset.diagnostic);
	dataset^ = {};
}

reserve_lanes :: proc(dataset: ^Dataset, count: int) -> Outcome
{
	if count <= cap(dataset.lanes)
	{
		return {status=.Ok};
	}
	capacity: int = max(count, max(4, cap(dataset.lanes)*2));
	required: u64 = dataset_bytes(dataset)+u64(capacity)*size_of(Lane);
	if required > dataset.budget
	{
		return budget_error(required, dataset.budget);
	}
	if reserve(&dataset.lanes, capacity) != nil
	{
		return {status=.Allocation_Failed};
	}
	return {status=.Ok};
}

column_unit :: proc(name: string) -> Unit
{
	if strings.has_suffix(name, "_ms")
	{
		return .Milliseconds;
	}
	if strings.has_suffix(name, "_ns") || name == "nanoseconds"
	{
		return .Nanoseconds;
	}
	if strings.has_suffix(name, "_per_second")
	{
		return .Per_Second;
	}
	return .Text;
}

lane_summaries :: proc(lane: ^Lane, budget: u64) -> Outcome
{
	samples: int = len(lane.records)-1;
	required: u64 = lane_bytes(lane)+u64(samples)*size_of(f64);
	if required > budget
	{
		return budget_error(required, budget);
	}
	measurements: []f64;
	allocation_error: runtime.Allocator_Error;
	measurements, allocation_error = make([]f64, samples);
	if allocation_error != nil
	{
		return {status=.Allocation_Failed};
	}
	defer delete(measurements);
	for &column, column_index in lane.columns
	{
		if column.unit == .Text
		{
			continue;
		}
		count: int;
		for row in 0 ..< samples
		{
			value: Value = lane.values[row*len(lane.columns)+column_index];
			if value.availability == .Available
			{
				measurements[count] = value.value;
				count += 1;
			}
		}
		if count == 0
		{
			column.summary = {};
			continue;
		}
		sort_measurements(measurements[:count]);
		middle: int = count/2;
		median: f64 = measurements[middle];
		if count%2 == 0
		{
			median = (measurements[middle-1]+median)/2;
		}
		column.summary = {count, median, measurements[0], measurements[count-1]};
	}
	return {status=.Ok};
}

lane_read :: proc(path: string, worker: int, package_name: string, budget: u64) -> (output: Lane, result: Outcome)
{
	lane: Lane;
	defer if result.status != .Ok
	{
		lane_close(&lane);
	}
	if u64(len(path)) > budget
	{
		return {}, budget_error(u64(len(path)), budget);
	}
	lane.csv, result = csv_read(path, budget-u64(len(path)));
	if result.status != .Ok
	{
		return {}, result;
	}
	records: [][]string = lane.csv.records;
	if len(records) < 2 || len(records[0]) == 0
	{
		return {}, report_error(.Csv_Invalid, "empty or invalid CSV: %s", path);
	}
	base_bytes: u64 = u64(len(lane.csv.storage)+len(path))+u64(len(records[0]))*size_of(Column);
	row_bytes: u64 = u64(len(records[0]))*size_of(Value)+size_of(f64);
	if u64(len(records)-1) > (max(u64)-base_bytes)/row_bytes
	{
		return {}, budget_error(max(u64), budget);
	}
	required: u64 = base_bytes+u64(len(records)-1)*row_bytes;
	if required > budget || required > u64(max(int))
	{
		return {}, budget_error(required, budget);
	}
	lane.path, lane.records = strings.clone(path), records;
	for name, index in records[0]
	{
		if len(name) == 0
		{
			return {}, report_error(.Invalid_Header, "empty header in %s", path);
		}
		for prior in records[0][:index]
		{
			if name == prior
			{
				return {}, report_error(.Invalid_Header, "duplicate %s in %s", name, path);
			}
		}
	}
	effective_package: string = package_name;
	if len(effective_package) == 0
	{
		column, status := header_index(records[0], "benchmark_parameters");
		if status == .Ok && len(records[1]) == len(records[0])
		{
			names: [6]string = {"container", "contact_islands", "pyramid", "large_world_precision", "solver_joint_angular", "solver_fixed_work"};
			for name in names
			{
				prefix: string = strings.concatenate({"workload=", name, ";"});
				defer delete(prefix);
				if strings.has_prefix(records[1][column], prefix)
				{
					effective_package = name;
					break;
				}
			}
			if len(effective_package) == 0
			{
				return {}, report_error(.Invalid_Measurement, "unknown parameterized workload in %s", path);
			}
		}
		else if _, status = header_index(records[0], "query_case"); status == .Ok
		{
			effective_package = "query_extensions";
		}
		else if _, status = header_index(records[0], "query_count_per_operation"); status == .Ok
		{
			effective_package = "query_extensions";
		}
		else if _, status = header_index(records[0], "query_count"); status == .Ok
		{
			effective_package = "spatial_query_trace";
		}
		else if _, status = header_index(records[0], "batch_size"); status == .Ok
		{
			effective_package = "spatial_query_batch";
		}
	}
	lane.summary, result = summarize_records(records, path, len(records)-1, worker, effective_package);
	if result.status != .Ok
	{
		return {}, result;
	}
	lane.measurement = "ray_elapsed_ms" if effective_package == "spatial_query_batch" else "fixed_elapsed_ms" if workload_kind(effective_package) == .Fixed else "physics_elapsed_ms";
	lane.unit = .Milliseconds;
	if lane.summary.precision.mode == "memory"
	{
		lane.measurement = "";
		lane.unit = .Text;
	}
	lane.columns = make([]Column, len(records[0]));
	lane.values = make([]Value, (len(records)-1)*len(lane.columns));
	for name, column in records[0]
	{
		lane.columns[column] = {name=name, unit=column_unit(name)};
		for record, row in records[1:]
		{
			if name == "worker_count"
			{
				count, parsed := strconv.parse_i64(record[column]);
				if !parsed || count != i64(worker)
				{
					return {}, report_error(.Invalid_Measurement, "worker count mismatch in %s", path);
				}
			}
			if lane.columns[column].unit == .Text
			{
				if name == "benchmark_components" && record[column] != records[1][column]
				{
					return {}, report_error(.Invalid_Measurement, "mixed component selections in %s", path);
				}
				continue;
			}
			text: string = record[column];
			if text == "" || text == "unavailable" || text == "excluded" || text == "n/a"
			{
				continue;
			}
			value, parsed := strconv.parse_f64(text);
			if !parsed || math.is_nan(value) || math.is_inf(value) || value < 0
			{
				return {}, report_error(.Invalid_Measurement, "invalid %s in %s row %d", name, path, row+2);
			}
			lane.values[row*len(lane.columns)+column] = {value, .Available};
		}
	}
	result = lane_summaries(&lane, budget);
	if result.status != .Ok
	{
		return {}, result;
	}
	return lane, result;
}

dataset_open :: proc(dataset: ^Dataset, path, package_name: string, budget: u64 = 512*1024*1024) -> (result: Outcome)
{
	dataset_close(dataset);
	dataset.budget, dataset.state = budget, .Loading;
	defer dataset.diagnostic = result.diagnostic;
	if u64(len(path))+u64(len(package_name)) > budget
	{
		return budget_error(u64(len(path))+u64(len(package_name)), budget);
	}
	dataset.path, dataset.package_name = strings.clone(path), strings.clone(package_name);
	if !os.is_dir(path)
	{
		return overhead_read(dataset, path, package_name);
	}
	directory, directory_error := os.open(path);
	if directory_error != nil
	{
		return report_error(.Directory_Read_Failed, "failed to read result directory: %s", path);
	}
	defer os.close(directory);
	iterator: os.Read_Directory_Iterator = os.read_directory_iterator_create(directory);
	defer os.read_directory_iterator_destroy(&iterator);
	for entry in os.read_directory_iterator(&iterator)
	{
		if entry.type != .Regular || !strings.has_suffix(entry.name, ".csv")
		{
			continue;
		}
		if !strings.has_prefix(entry.name, "workers-")
		{
			return report_error(.Unexpected_Lane, "unexpected CSV lane: %s", entry.name);
		}
		worker, parsed := strconv.parse_i64(entry.name[8:len(entry.name)-4]);
		if !parsed || worker < 1 || worker > 2147483647
		{
			return report_error(.Unexpected_Lane, "invalid worker lane: %s", entry.name);
		}
		lane: Lane;
		result = reserve_lanes(dataset, len(dataset.lanes)+1);
		if result.status != .Ok
		{
			return result;
		}
		lane, result = lane_read(entry.fullpath, int(worker), package_name, budget-dataset_bytes(dataset));
		if result.status != .Ok
		{
			return result;
		}
		defer if result.status != .Ok
		{
			lane_close(&lane);
		}
		if len(dataset.lanes) > 0
		{
			first: Lane = dataset.lanes[0];
			if lane.summary.query != first.summary.query || lane.summary.profile != first.summary.profile ||
				lane.summary.measured_units != first.summary.measured_units || lane.summary.query_count != first.summary.query_count ||
				lane.summary.sample_count != first.summary.sample_count ||
				lane.summary.benchmark_parameters != first.summary.benchmark_parameters ||
				lane.summary.measured_steps != first.summary.measured_steps ||
				lane.summary.recording_mode != first.summary.recording_mode || lane.summary.timing_method != first.summary.timing_method ||
				lane.summary.ray_pattern != first.summary.ray_pattern ||
				lane.summary.ray_checksum != first.summary.ray_checksum || len(lane.columns) != len(first.columns)
			{
					return report_error(.Invalid_Measurement, "inconsistent workload or samples in %s", entry.fullpath);
			}
			for column, index in lane.columns
			{
				if column.name != first.columns[index].name || column.unit != first.columns[index].unit ||
					(column.name == "benchmark_components" && lane.records[1][index] != first.records[1][index])
				{
						return report_error(.Invalid_Header, "inconsistent component columns in %s", entry.fullpath);
				}
			}
		}
		for previous in dataset.lanes
		{
			if previous.summary.worker_count == int(worker)
			{
				return report_error(.Unexpected_Lane, "duplicate worker lane: %s", entry.name);
			}
		}
		append(&dataset.lanes, lane);
		lane = {};
	}
	if _, error := os.read_directory_iterator_error(&iterator); error != nil
	{
		return report_error(.Directory_Read_Failed, "failed to enumerate %s", path);
	}
	if len(dataset.lanes) == 0
	{
		return report_error(.Missing_Lane, "no worker CSV files in %s", path);
	}
	for index in 1 ..< len(dataset.lanes)
	{
		lane: Lane = dataset.lanes[index];
		cursor: int = index;
		for cursor > 0 && dataset.lanes[cursor-1].summary.worker_count > lane.summary.worker_count
		{
			dataset.lanes[cursor] = dataset.lanes[cursor-1];
			cursor -= 1;
		}
		dataset.lanes[cursor] = lane;
	}
	baseline: f64 = dataset.lanes[0].summary.median;
	for &lane in dataset.lanes
	{
		if lane.summary.precision.mode != "memory"
		{
			lane.summary.speedup = baseline/lane.summary.median;
			if (lane.summary.query.case_name == "hierarchy" || lane.summary.query.case_name == "global" || lane.summary.query.case_name == "collision-batch") && dataset.lanes[0].summary.worker_count != 1
			{
				lane.summary.speedup = 0;
			}
		}
	}
	dataset.state = .Ready;
	return {status=.Ok};
}
