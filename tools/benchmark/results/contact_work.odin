package results

import "core:math"
import "core:strconv"

contact_work_summary :: proc(records: [][]string) -> (Contact_Work_Summary, Outcome)
{
	names: [20]string = {"contact_input", "contact_points", "point_updates", "measured_passes", "warmup_passes",
		"physics_status", "quality_coverage", "quality_failures", "residual_max_mps", "residual_rms_mps", "residual_p95_mps",
		"negative_impulse_max", "friction_violation_max", "twist_violation_max", "fixed_elapsed_ms", "ms_per_1000_point_updates", "processor_affinity",
		"call_p50_ms", "call_p95_ms", "call_max_ms"};
	columns: [len(names)]int;
	for name, index in names
	{
		status: Status;
		columns[index], status = header_index(records[0], name);
		if status != .Ok
		{
			return {}, report_error(.Invalid_Header, "required contact-work column missing or duplicated: %s", name);
		}
	}
	summary: Contact_Work_Summary;
	call_p50: []f64 = make([]f64, len(records)-1);
	defer delete(call_p50);
	call_p95: []f64 = make([]f64, len(records)-1);
	defer delete(call_p95);
	for record, row in records[1:]
	{
		if len(record) != len(records[0])
		{
			return {}, report_error(.Csv_Invalid, "contact-work column count mismatch");
		}
		input: string = record[columns[0]];
		affinity: string = record[columns[16]];
		mask: u64;
		mask_parsed: bool;
		if mask, mask_parsed = strconv.parse_u64(affinity); !mask_parsed || mask == 0 || (row > 0 && affinity != summary.affinity)
		{
			return {}, report_error(.Invalid_Measurement, "invalid or differing contact-work processor affinity");
		}
		counts: [6]i64;
		for field, index in ([6]int{1, 2, 3, 4, 6, 7})
		{
			value: i64;
			parsed: bool;
			if value, parsed = strconv.parse_i64(record[columns[field]]); !parsed
			{
				return {}, report_error(.Invalid_Measurement, "invalid contact-work count: %s", names[field]);
			}
			else
			{
				counts[index] = value;
			}
		}
		if len(input) == 0 || counts[0] <= 0 || counts[0] > 1_000_000 || counts[1] != counts[0]*400 ||
			counts[2] != 100 || counts[3] != 10 || counts[4] != counts[2] || counts[5] < 0 || counts[5] > counts[4] ||
			(row > 0 && (input != summary.input || counts[0] != summary.points || counts[1] != summary.updates))
		{
			return {}, report_error(.Invalid_Measurement, "contact input, work or observation coverage differs");
		}
		status: string = record[columns[5]];
		if (status != "pass" && status != "fail") || (status == "pass" && counts[5] != 0) || (status == "fail" && counts[5] == 0)
		{
			return {}, report_error(.Invalid_Status, "contact hard-check status disagrees with failed calls");
		}
		metrics: [8]f64;
		for &value, index in metrics
		{
			metric: f64;
			parsed: bool;
			if metric, parsed = strconv.parse_f64(record[columns[index+8]]); !parsed || math.is_nan(metric) || math.is_inf(metric) || metric < 0
			{
				return {}, report_error(.Invalid_Measurement, "nonfinite or negative contact-work metric: %s", names[index+8]);
			}
			else
			{
				value = metric;
			}
		}
		normalized: f64 = 1000*metrics[6]/f64(counts[1]);
		if metrics[6] <= 0 || math.abs(metrics[7]-normalized) > 1e-6*max(1, normalized)
		{
			return {}, report_error(.Invalid_Measurement, "contact point-work normalization differs from native total");
		}
		latency: [3]f64;
		for &value, index in latency
		{
			elapsed: f64;
			parsed: bool;
			if elapsed, parsed = strconv.parse_f64(record[columns[17+index]]); !parsed || math.is_nan(elapsed) || math.is_inf(elapsed) || elapsed <= 0
			{
				return {}, report_error(.Invalid_Measurement, "invalid contact call latency: %s", names[17+index]);
			}
			else
			{
				value = elapsed;
			}
		}
		// native millisecond columns round to nine decimals
		if latency[0] > latency[1] || latency[1] > latency[2] || metrics[6]/f64(counts[2]) > latency[2]+1e-9
		{
			return {}, report_error(.Invalid_Measurement, "contact call latency disagrees with percentile order or process mean");
		}
		call_p50[row], call_p95[row] = latency[0], latency[1];
		summary.call_max_ms = max(summary.call_max_ms, latency[2]);
		summary.input, summary.affinity, summary.points, summary.updates = input, affinity, counts[0], counts[1];
		summary.covered += int(counts[4]);
		summary.failed += int(counts[5]);
		summary.residual_max = max(summary.residual_max, metrics[0]);
		summary.residual_rms = max(summary.residual_rms, metrics[1]);
		summary.residual_p95 = max(summary.residual_p95, metrics[2]);
		summary.negative_impulse = max(summary.negative_impulse, metrics[3]);
		summary.tangent_violation = max(summary.tangent_violation, metrics[4]);
		summary.twist_violation = max(summary.twist_violation, metrics[5]);
	}
	summary.call_p50_median_ms = paired_median(call_p50);
	summary.call_p95_median_ms = paired_median(call_p95);
	return summary, {status=.Ok};
}
