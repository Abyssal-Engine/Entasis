package results

import "core:math"
import "core:strconv"
import "core:strings"

Paired_Domain_Metric :: struct
{
	name, unit: string,
	baseline, candidate, gain, lower, upper: f64,
}

Paired_Summary :: struct
{
	metrics: [64]Paired_Domain_Metric,
	metric_count, primary_metric_index: int,
	baseline_domain, candidate_domain: Domain_Work_Summary,
	gain, lower, upper, median_absolute_gain: f64,
	baseline_ms_per_call, candidate_ms_per_call: f64,
	baseline_contact, candidate_contact: Contact_Work_Summary,
	baseline_physical, candidate_physical: Physical_Summary,
}

paired_median :: proc(values: []f64) -> f64
{
	sort_measurements(values);
	middle: int = len(values)/2;
	if len(values)%2 == 0
	{
		return (values[middle-1]+values[middle])*0.5;
	}
	return values[middle];
}

paired_gain_interval :: proc(baseline, candidate: []f64) -> (Paired_Summary, Status)
{
	if len(baseline) == 0 || len(baseline) != len(candidate)
	{
		return {}, .Invalid_Row_Count;
	}
	gains: []f64 = make([]f64, len(baseline));
	defer delete(gains);
	sample: []f64 = make([]f64, len(baseline));
	defer delete(sample);
	for a, index in baseline
	{
		b: f64 = candidate[index];
		if a <= 0 || b <= 0 || math.is_nan(a) || math.is_inf(a) || math.is_nan(b) || math.is_inf(b)
		{
			return {}, .Invalid_Measurement;
		}
		gains[index] = (a-b)/a;
		sample[index] = math.abs(gains[index]);
	}
	result: Paired_Summary;
	result.median_absolute_gain = paired_median(sample);
	for value, index in gains
	{
		sample[index] = value;
	}
	result.gain = paired_median(sample);
	resamples: []f64 = make([]f64, 10000);
	defer delete(resamples);
	state: u64 = 230023;
	for &median in resamples
	{
		for &value in sample
		{
			state = state*6364136223846793005+1442695040888963407;
			value = gains[int((state >> 32)%u64(len(gains)))];
		}
		median = paired_median(sample);
	}
	sort_measurements(resamples);
	result.lower, result.upper = resamples[249], resamples[9749];
	return result, .Ok;
}

paired_compare_records :: proc(
	baseline, candidate: [][]string, a, b: Lane_Summary, package_name: string,
) -> (Paired_Summary, Outcome)
{
	switch package_name
	{
	case "container", "contact_islands", "pyramid", "solver_joint_angular", "solver_fixed_work", "solver_contact_work", "simulation_stage_work",
		"shape_mixed_bounds", "query_extensions", "spatial_query_batch", "spatial_query_trace", "world_lifecycle", "awakening_duplicate_sets",
		"contact_churn_grid_4k", "noncontact_constraint_mix", "noncontact_fallback_smoke", "destruction", "convex_shards":
	case:
		return {}, report_error(.Invalid_Arguments, "unsupported paired workload: %s", package_name);
	}
	if len(baseline[0]) != len(candidate[0])
	{
		return {}, report_error(.Invalid_Header, "paired domain headers differ");
	}
	if a.profile != b.profile || a.benchmark_parameters != b.benchmark_parameters ||
		a.measured_steps != b.measured_steps || a.measured_passes != b.measured_passes || a.measured_units != b.measured_units ||
		a.recording_mode != b.recording_mode || a.timing_method != b.timing_method || a.query != b.query
	{
		return {}, report_error(.Invalid_Measurement, "paired fixture, profile or timing conditions differ");
	}
	if package_name == "destruction" || package_name == "convex_shards"
	{
		if a.domain.control_mode == .Historical || a.domain.control_mode != b.domain.control_mode ||
			a.domain.case_name != b.domain.case_name || a.domain.region != b.domain.region || a.domain.recipe != b.domain.recipe
		{
			return {}, report_error(.Invalid_Measurement, "paired destruction scene/phase/recipe differs or is unsupported");
		}
		if a.domain.case_name == "batch_fixed" && (a.domain.execution != "caller" || a.domain.api != "session" || b.domain.api != "session") ||
			a.domain.case_name == "lifecycle_fixed" && ((a.domain.api != "lowlevel" && a.domain.api != "session") || b.domain.api != "session" || a.domain.execution != "caller" || b.domain.execution != "caller")
		{
			return {}, report_error(.Invalid_Measurement, "paired destruction execution/API arms differ from the declared comparison");
		}
		if a.domain.control_mode == .Quality
		{
			return {baseline_domain=a.domain, candidate_domain=b.domain}, {status=.Ok};
		}
		for name, column in baseline[0]
		{
			if name == "scene" || name == "recipe" || name == "group_count" || name == "measured_production_calls" ||
				name == "work_digest" || name == "quality_status" || strings.has_suffix(name, "_parents") ||
				strings.has_suffix(name, "_contacts") || strings.has_suffix(name, "_digest")
			{
				other: int;
				status: Status;
				other, status = header_index(candidate[0], name);
				if status != .Ok
				{
					return {}, report_error(.Invalid_Header, "paired destruction observation missing: %s", name);
				}
				for row in 1 ..< len(baseline)
				{
					if baseline[row][column] != candidate[row][other]
					{
						return {}, report_error(.Invalid_Measurement, "paired destruction work differs: %s", name);
					}
				}
			}
		}
	}
	repaired_fixture: string;
	if package_name == "simulation_stage_work" && a.domain.case_name == "narrow-phase" &&
		a.domain.failed > 0 && b.domain.failed == 0
	{
		if fixture_column, status := header_index(baseline[0], "fixture"); status == .Ok
		{
			repaired_fixture = baseline[1][fixture_column];
		}
	}
	metadata: [63]string = {"step_index", "precision", "benchmark_components", "case", "phase", "layout", "scenario", "angular_mode", "callback", "bodies", "constraints", "bundles", "measured_passes", "warmup_passes", "seed", "chains", "links", "contact_input", "processor_affinity", "contact_points", "point_updates", "worker_count", "stage", "fixture", "motion", "body_count", "shape_type_count", "shape_count", "static_body_count", "statics", "dynamic_bodies", "kinematic_bodies", "admitted_units", "work_units", "points", "region", "unconstrained_substeps", "mass_ratio", "cycles", "sleeping_body_count", "active_body_count", "awakened_body_count", "inactive_set_count", "expected_pair_count", "query_count_per_operation", "query_count", "query_case", "query_operation", "query_cell", "query_group", "query_family", "query_repetitions", "query_warmup_repetitions", "batch_size", "warmup_batches", "measured_batches", "ray_query_count", "sphere_cast_query_count", "overlap_query_count", "ray_pattern", "query_execution", "warmup_steps", "benchmark_parameters"};
	for name in metadata
	{
		ac, bc: int;
		ac_status, bc_status: Status;
		ac, ac_status = header_index(baseline[0], name);
		bc, bc_status = header_index(candidate[0], name);
		if ac_status != bc_status
		{
			return {}, report_error(.Invalid_Header, "paired metadata missing: %s", name);
		}
		if ac_status == .Ok
		{
			// a boundary repair can change the number of produced contacts.
			// each arm still has to reproduce its work across repetitions
			changing_contacts := name == "contact_points" && (repaired_fixture == "breach-seam" || repaired_fixture == "breach-rubble");
			for row in 1 ..< len(baseline)
			{
				if baseline[row][ac] != baseline[1][ac] || candidate[row][bc] != candidate[1][bc] ||
					(!changing_contacts && baseline[row][ac] != candidate[row][bc])
				{
					return {}, report_error(.Invalid_Measurement, "paired %s differs at repetition %d", name, row);
				}
			}
		}
	}
	paired: Paired_Summary;
	if package_name == "solver_contact_work"
	{
		ac, bc: int;
		ac, _ = header_index(baseline[0], "fixed_elapsed_ms");
		bc, _ = header_index(candidate[0], "fixed_elapsed_ms");
		av: []f64 = make([]f64, a.sample_count);
		defer delete(av);
		bv: []f64 = make([]f64, a.sample_count);
		defer delete(bv);
		for index in 0 ..< a.sample_count
		{
			av[index], _ = strconv.parse_f64(baseline[index+1][ac]);
			bv[index], _ = strconv.parse_f64(candidate[index+1][bc]);
		}
		status: Status;
		paired, status = paired_gain_interval(av, bv);
		if status != .Ok
		{
			return {}, {status=status};
		}
		paired.baseline_ms_per_call = a.mean/f64(a.measured_passes);
		paired.candidate_ms_per_call = b.mean/f64(b.measured_passes);
		paired.baseline_contact, paired.candidate_contact = a.contact, b.contact;
	}
	else
	{
		measurement: string = "ray_elapsed_ms" if package_name == "spatial_query_batch" else "fixed_elapsed_ms" if workload_kind(package_name) == .Fixed else "physics_elapsed_ms";
		if a.domain.control_mode == .Fixed
		{
			measurement = "domain_elapsed_ms";
		}
		if a.domain.control_mode == .Box_Hull
		{
			measurement = "box_hull_overlap_sides16_shared_pairs1_ms";
		}
		metrics_status: Outcome = paired_domain_metrics(&paired, baseline, candidate, a, package_name, measurement);
		if metrics_status.status != .Ok
		{
			return {}, metrics_status;
		}
	}
	paired.baseline_domain, paired.candidate_domain = a.domain, b.domain;
	paired.baseline_physical, paired.candidate_physical = a.physical, b.physical;
	return paired, {status=.Ok};
}

metric_normalization :: proc(package_name, column: string, summary: Lane_Summary, records: [][]string) -> (string, f64, Outcome)
{
	if summary.domain.control_mode == .Fixed || summary.domain.control_mode == .Box_Hull
	{
		return summary.domain.unit, f64(summary.domain.work_units), {status=.Ok};
	}
	unit: string = "ms/process total";
	divisor: f64 = 1;
	count_name: string;
	if package_name == "solver_contact_work"
	{
		return "ms/solve", f64(summary.measured_passes), {status=.Ok};
	}
	if workload_kind(package_name) == .Fixed
	{
		return summary.domain.unit if summary.domain.unit != "" else "ms/pass", f64(summary.measured_passes), {status=.Ok};
	}
	if workload_kind(package_name) == .Parameterized || workload_kind(package_name) == .Domain
	{
		return "ms/step", f64(summary.measured_steps), {status=.Ok};
	}
	switch package_name
	{
	case "shape_mixed_bounds":
		count_name, unit = "measured_passes", "ms/bounds call";
	case "world_lifecycle":
		count_name, unit = "cycles", "ms/cycle";
	case "spatial_query_batch", "spatial_query_trace":
		count_name, unit = "measured_batches", "ms/batch";
	case "query_extensions":
		if summary.query.case_name == "hierarchy" || summary.query.case_name == "global" || summary.query.case_name == "collision-batch"
		{
			return "ns/pair" if summary.query.case_name == "collision-batch" else "ns/query", f64(summary.query.queries)/1e6, {status=.Ok};
		}
		if summary.query.group != ""
		{
			return "ns/API call", f64(summary.query.repetitions)*8192/1e6, {status=.Ok};
		}
		if column != "physics_elapsed_ms" && column != "cq01_elapsed_ms"
		{
			count_name, unit = "query_count_per_operation", "ns/API call";
		}
	case "contact_churn_grid_4k", "noncontact_constraint_mix", "noncontact_fallback_smoke", "awakening_duplicate_sets":
		count_name, unit = "step_index", "ms/world step";
	}
	if count_name != ""
	{
		index: int;
		status: Status;
		index, status = header_index(records[0], count_name);
		if status != .Ok
		{
			return "ms/process total", 1, {status=.Ok};
		}
		value, parsed := strconv.parse_i64(records[1][index]);
		if !parsed || value <= 0
		{
			return "", 0, report_error(.Invalid_Measurement, "invalid paired normalization: %s", count_name);
		}
		for row in records[2:]
		{
			if row[index] != records[1][index]
			{
				return "", 0, report_error(.Invalid_Measurement, "measurement count changes across processes: %s", count_name);
			}
		}
		divisor = f64(value);
		if unit == "ns/API call"
		{
			divisor /= 1e6;
		}
	}
	return unit, divisor, {status=.Ok};
}

paired_domain_metrics :: proc(
	paired: ^Paired_Summary, baseline, candidate: [][]string, summary: Lane_Summary, package_name, primary: string,
) -> Outcome
{
	for column, index in baseline[0]
	{
		selected: int = 1 if column == primary else 0;
		if summary.domain.control_mode == .Box_Hull && strings.has_prefix(column, "box_hull_") && strings.has_suffix(column, "_ms")
		{
			selected = 1;
		}
		if package_name == "destruction" && summary.domain.api != "" &&
			(column == "admission_ms" || column == "execution_ms" || column == "commit_ms" || column == "retirement_ms")
		{
			selected = 1;
		}
		if package_name == "shape_mixed_bounds" && column == "bounds_clustered_ms"
		{
			selected = 1;
		}
		if package_name == "world_lifecycle"
		{
			for component in ([5]string{"initialization_ms", "growth_ms", "cooking_import_ms", "clear_reuse_ms", "destruction_ms"})
			{
				if column == component
				{
					selected = 1;
				}
			}
		}
		if package_name == "query_extensions" && summary.query.group == "" && strings.has_suffix(column, "_ms") && !strings.has_prefix(column, "cycle")
		{
			selected = 1;
		}
		if package_name == "spatial_query_trace" && (column == "ray_elapsed_ms" || column == "sphere_cast_elapsed_ms" || column == "overlap_elapsed_ms")
		{
			selected = 1;
		}
		if selected == 0
		{
			continue;
		}
		other: int;
		status: Status;
		other, status = header_index(candidate[0], column);
		if status != .Ok || paired.metric_count == len(paired.metrics)
		{
			return report_error(.Invalid_Header, "paired domain metric missing or duplicated: %s", column);
		}
		if baseline[1][index] == "excluded" && candidate[1][other] == "excluded"
		{
			for row in 1 ..< len(baseline)
			{
				if baseline[row][index] != "excluded" || candidate[row][other] != "excluded"
				{
					return report_error(.Invalid_Measurement, "paired excluded metric changes across repetitions");
				}
			}
			continue;
		}
		unit: string;
		divisor: f64;
		result: Outcome;
		unit, divisor, result = metric_normalization(package_name, column, summary, baseline);
		if result.status != .Ok || divisor <= 0
		{
			return result;
		}
		av: []f64 = make([]f64, len(baseline)-1);
		bv: []f64 = make([]f64, len(candidate)-1);
		for row in 1 ..< len(baseline)
		{
			a: f64;
			b: f64;
			value: f64;
			parsed: bool;
			if value, parsed = strconv.parse_f64(baseline[row][index]); !parsed
			{
				return report_error(.Invalid_Measurement, "invalid paired domain metric: %s", column);
			}
			else
			{
				a = value;
			}
			if value, parsed = strconv.parse_f64(candidate[row][other]); !parsed
			{
				return report_error(.Invalid_Measurement, "invalid paired domain metric: %s", column);
			}
			else
			{
				b = value;
			}
			if a < 0 || b < 0 || math.is_nan(a) || math.is_nan(b) || math.is_inf(a) || math.is_inf(b)
			{
				return report_error(.Invalid_Measurement, "invalid paired domain metric: %s", column);
			}
			av[row-1], bv[row-1] = a, b;
		}
		// disabled query families retain zero columns, with no fabricated gain
		nonzero: int;
		for value, row in av
		{
			if value != 0 || bv[row] != 0
			{
				nonzero = 1;
			}
		}
		if nonzero == 0
		{
			continue;
		}
		interval: Paired_Summary;
		interval, status = paired_gain_interval(av, bv);
		if status != .Ok
		{
			return report_error(status, "paired domain metric cannot be compared: %s", column);
		}
		for sample_index in 0 ..< len(av)
		{
			av[sample_index] /= divisor;
			bv[sample_index] /= divisor;
		}
		metric: Paired_Domain_Metric = {name=column, unit=unit, baseline=arithmetic_mean(av), candidate=arithmetic_mean(bv), gain=interval.gain, lower=interval.lower, upper=interval.upper};
		if column == primary
		{
			paired.primary_metric_index = paired.metric_count;
			paired.gain, paired.lower, paired.upper = interval.gain, interval.lower, interval.upper;
			paired.median_absolute_gain = interval.median_absolute_gain;
		}
		paired.metrics[paired.metric_count] = metric;
		paired.metric_count += 1;
	}
	return {status=.Ok};
}
