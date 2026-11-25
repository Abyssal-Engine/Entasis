package physics_viewer

import command_line "entasis_tools:command_line"

import "core:strings"
import results "entasis_tools:benchmark/results"
import replay "entasis_tools:physics/replay"
import scene "entasis_tools:physics/scene"

result_open_recording :: proc(v: ^Viewer, sample: Result_Sample, action: Selection_Action = .None) -> scene.Status
{
	available: u64 = v.budget-min(v.budget, viewer_content_bytes(v));
	dataset: results.Dataset;
	defer results.dataset_close(&dataset);
	result: results.Outcome = results.dataset_open(&dataset, sample.run, sample.package_name, available);
	if result.status != .Ok
	{
		return viewer_budget_failure(v, result.required_bytes, available) if result.status == .Budget_Exceeded else .Invalid_Data;
	}
	lane: ^results.Lane;
	for &candidate in dataset.lanes
	{
		if candidate.path == sample.lane
		{
			lane = &candidate;
			break;
		}
	}
	if lane == nil || sample.index < 0 || sample.index >= len(lane.records)-1
	{
		return .Invalid_Data;
	}
	filename: string = results.sample_recording(lane, sample.index, sample.component);
	if len(filename) == 0
	{
		return .Unsupported;
	}
	path_buffer: File_Path_Buffer;
	path: string;
	path_status: scene.Status;
	path, path_status = recording_join_path(path_buffer[:], sample.run, filename);
	if path_status != .Ok
	{
		return path_status;
	}
	if recording_inspect(sample.run, filename).state != .Present
	{
		return .File_Error;
	}
	reader: replay.Reader;
	defer replay.reader_close(&reader);
	status: scene.Status = replay.reader_open(&reader, path, available-results.dataset_bytes(&dataset));
	if status != .Ok
	{
		return status;
	}
	metadata: scene.Metadata = reader.metadata;
	worker: int;
	settings: string = metadata.settings;
	for field in strings.split_by_byte_iterator(&settings, ';')
	{
		key, value: string;
		key, value, _ = command_line.split_once(field, '=');
		if key == "workers"
		{
			worker, _ = command_line.parse_integer(value);
		}
	}
	if !strings.has_prefix(metadata.scenario, "benchmark/") || metadata.scenario[len("benchmark/"):] != sample.package_name ||
		metadata.completion != .Completed || worker != lane.summary.worker_count
	{
		return .Invalid_Data;
	}
	steps: int = lane.summary.measured_steps;
	if steps == 0
	{
		settings = metadata.settings;
		for field in strings.split_by_byte_iterator(&settings, ';')
		{
			key, value: string;
			key, value, _ = command_line.split_once(field, '=');
			if key == "steps"
			{
				steps, _ = command_line.parse_integer(value);
			}
		}
	}
	if steps <= 0 || len(reader.index) != steps+1 || reader.index[0].tick != 0 || reader.index[len(reader.index)-1].tick != u64(steps)
	{
		return .Invalid_Data;
	}
	parameters: string = lane.summary.benchmark_parameters;
	if len(parameters) > 0 && (!strings.has_prefix(metadata.settings, parameters) || len(metadata.settings) <= len(parameters) || metadata.settings[len(parameters)] != ';')
	{
		return .Invalid_Data;
	}
	replay.reader_close(&reader);
	results.dataset_close(&dataset);
	return open_comparison(v, path) if action == .Compare else open_replays(v, path, "");
}
