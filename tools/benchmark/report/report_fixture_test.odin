#+test
package benchmark_report

import results "entasis_tools:benchmark/results"
import "core:os"
import "core:path/filepath"

Test_Flag :: enum
{
	Disabled,
	Enabled,
}

test_directory_remove :: proc(path: string)
{
	known_files := []string{"workers-1.csv", "workers-2.csv", "workers-3.csv", "README.md", "README.md.tmp"};
	for name in known_files
	{
		file_path, join_error := filepath.join([]string{path, name});
		if join_error == nil
		{
			_ = os.remove(file_path);
			delete(file_path);
		}
	}
	_ = os.remove(path);
}

test_directory :: proc(name: string) -> (string, results.Status)
{
	temporary_root, temp_error := os.temp_directory(context.allocator);
	if temp_error != nil
	{
		return "", .Report_Write_Failed;
	}
	path, join_error := filepath.join([]string{temporary_root, name});
	if join_error != nil
	{
		return "", .Report_Write_Failed;
	}
	test_directory_remove(path);
	if os.make_directory_all(path) != nil
	{
		return "", .Report_Write_Failed;
	}
	return path, .Ok;
}

test_request :: proc(path: string, workers: []int, run_count: int) -> results.Request
{
	return results.Request{
		source_directory = path,
		package_name = "box_container_pile_10k",
		configuration = "release",
		run_count = run_count,
		workers = workers,
		compiler_version = "dev-test",
		operating_system = "Test OS",
		processor = "Test CPU",
		logical_processors = 8,
		command = "./scripts/run_benchmark.sh --package box_container_pile_10k --runs 2 --workers 1,2 --configuration release",
		run_date = "2026-09-06",
	};
}

write_lane :: proc(path: string, worker_count: int, rows: string) -> results.Status
{
	lane_path, join_error := filepath.join([]string{path, results.worker_file_name(worker_count)});
	if join_error != nil || os.write_entire_file(lane_path, rows) != nil
	{
		return .Report_Write_Failed;
	}
	return .Ok;
}
