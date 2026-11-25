package results

import "core:encoding/csv"
import "core:fmt"
import "core:os"

report_error :: proc(status: Status, format: string, args: ..any) -> Outcome
{
	return Outcome{status = status, diagnostic = fmt.aprintf(format, ..args)};
}

worker_file_name :: proc(worker_count: int) -> string
{
	return fmt.aprintf("workers-%d.csv", worker_count);
}

worker_index :: proc(workers: []int, worker_count: int) -> int
{
	for candidate, index in workers
	{
		if candidate == worker_count
		{
			return index;
		}
	}
	return -1;
}

validate_worker_contract :: proc(workers: []int, run_count: int) -> Outcome
{
	if run_count < 1 || len(workers) == 0
	{
		return report_error(.Invalid_Arguments, "runs and workers must be positive");
	}
	for worker, index in workers
	{
		if worker < 1
		{
			return report_error(.Invalid_Arguments, "invalid worker count: %d", worker);
		}
		for prior_index in 0..<index
		{
			if workers[prior_index] == worker
			{
				return report_error(.Invalid_Arguments, "duplicate worker count: %d", worker);
			}
		}
	}
	return Outcome{status = .Ok};
}

header_index :: proc(header: []string, required_name: string) -> (int, Status)
{
	found_index := -1;
	found_count := 0;
	for name, index in header
	{
		if name == required_name
		{
			found_index = index;
			found_count += 1;
		}
	}
	if found_count != 1
	{
		return -1, .Invalid_Header;
	}
	return found_index, .Ok;
}

sort_measurements :: proc(values: []f64)
{
	for index in 1..<len(values)
	{
		value := values[index];
		cursor := index;
		for cursor > 0 && values[cursor - 1] > value
		{
			values[cursor] = values[cursor - 1];
			cursor -= 1;
		}
		values[cursor] = value;
	}
}

summarize_csv :: proc(path: string, expected_rows, worker_count: int, package_name: string = "", records_out: ^[][]string = nil, cohort: Cohort = .Unpaired) -> (Lane_Summary, Outcome)
{
	if records_out != nil
	{
		parsed: CSV;
		parsed_result: Outcome;
		parsed, parsed_result = csv_read(path, 512*1024*1024);
		if parsed_result.status != .Ok
		{
			return {}, parsed_result;
		}
		records_out^ = parsed.records;
		return summarize_records(parsed.records, path, expected_rows, worker_count, package_name, cohort);
	}
	data, read_error := os.read_entire_file(path, context.allocator);
	if read_error != nil
	{
		return {}, report_error(.File_Read_Failed, "failed to read lane file: %s", path);
	}
	records, csv_error := csv.read_all_from_string(string(data), context.allocator, context.allocator);
	if csv_error != nil || len(records) == 0
	{
		return {}, report_error(.Csv_Invalid, "invalid CSV: %s", path);
	}
	return summarize_records(records, path, expected_rows, worker_count, package_name, cohort);
}

arithmetic_mean :: proc(values: []f64) -> f64
{
	total: f64;
	for value in values
	{
		total += value;
	}
	return total/f64(len(values));
}
