package results

Status :: enum
{
	Ok,
	Invalid_Arguments,
	Directory_Read_Failed,
	Unexpected_Lane,
	Missing_Lane,
	File_Read_Failed,
	Csv_Invalid,
	Invalid_Header,
	Invalid_Row_Count,
	Invalid_Status,
	Invalid_Measurement,
	Report_Write_Failed,
	Budget_Exceeded,
	Allocation_Failed,
}

Query_Measurement :: struct
{
	execution, timer: string,
	group, family, components: string,
	case_name, operation, cell: string,
	inputs, passes, queries: int,
	repetitions, warmup_repetitions, warmup_batches, measured_batches: int,
}

Contact_Work_Summary :: struct
{
	input, affinity: string,
	points, updates: i64,
	covered, failed: int,
	residual_max, residual_rms, residual_p95: f64,
	negative_impulse, tangent_violation, twist_violation: f64,
	call_p50_median_ms, call_p95_median_ms, call_max_ms: f64,
}

Domain_Work_Summary :: struct
{
	control_mode: Destruction_Report_Mode,
	recipe, observations: string,
	execution, api: string,
	case_name, region, unit: string,
	bodies, admitted_units, work_units: i64,
	contact_counts: [3]u64,
	residuals: [6]f64,
	observed_metrics: u8,
	covered, failed: int,
	pool_growth, worker_pool_growth: u64,
}

Cohort :: enum u8
{
	Unpaired,
	Paired,
}

Request :: struct
{
	query: Query_Measurement,
	ray_pattern: string,
	precision, precision_candidate, precision_case, sampling_mode: string,
	variant: string,
	source_directory:  string,
	baseline_source: string,
	package_name:      string,
	configuration:     string,
	run_count:         int,
	workers:           []int,
	compiler_version:  string,
	operating_system:  string,
	processor:         string,
	logical_processors: int,
	command:           string,
	run_date:          string,
}

Lane_Summary :: struct
{
	domain: Domain_Work_Summary,
	contact: Contact_Work_Summary,
	query: Query_Measurement,
	profile: string,
	precision: Precision_Result,
	recording_mode: Recording,
	timing_method: Timing,
	benchmark_parameters: string,
	measured_steps: int,
	measured_passes: int,
	worker_count: int,
	sample_count: int,
	mean:         f64,
	median:       f64,
	minimum:      f64,
	maximum:      f64,
	speedup:      f64,
	ray_checksum: u64,
	ray_pattern: string,
	measured_units: int,
	query_count: int,
	primary_unit: string,
	primary_divisor: f64,
	median_throughput: f64,
	physical: Physical_Summary,
}

Outcome :: struct
{
	status:    Status,
	diagnostic: string,
	summaries: [dynamic]Lane_Summary,
	paired_summaries: [dynamic]Paired_Summary,
	markdown:  string,
	required_bytes, available_bytes: u64,
}
