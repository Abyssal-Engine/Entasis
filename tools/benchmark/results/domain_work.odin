package results

import "core:math"
import "core:strconv"
import "core:strings"

domain_work_summary :: proc(records: [][]string, package_name: string, cohort: Cohort) -> (Domain_Work_Summary, Outcome)
{
	if package_name == "destruction" || package_name == "convex_shards"
	{
		return destruction_domain_summary(records, package_name, cohort);
	}
	if package_name != "simulation_stage_work" && package_name != "solver_fixed_work"
	{
		return {}, {status=.Ok};
	}
	case_column: int;
	case_status: Status;
	case_column, case_status = header_index(records[0], "stage" if package_name == "simulation_stage_work" else "case");
	if case_status != .Ok
	{
		// historical fixed-work rows do not contain the new observation fields
		if package_name == "solver_fixed_work"
		{
			return {}, {status=.Ok};
		}
		return {}, report_error(.Invalid_Header, "stage identity is missing");
	}
	coverage_column: int;
	coverage_status: Status;
	coverage_column, coverage_status = header_index(records[0], "quality_coverage");
	if coverage_status != .Ok && package_name == "solver_fixed_work" && records[1][case_column] == "conserving"
	{
		return {}, {status=.Ok};
	}
	names: [6]string = {"bodies", "measured_passes", "quality_coverage", "quality_failures", "physics_status", "benchmark_parameters"};
	columns: [len(names)]int;
	for name, index in names
	{
		column: int;
		status: Status;
		column, status = header_index(records[0], name);
		if status != .Ok
		{
			return {}, report_error(.Invalid_Header, "domain work requires %s", name);
		}
		columns[index] = column;
	}
	summary: Domain_Work_Summary;
	for row, index in records[1:]
	{
		if len(row) != len(records[0])
		{
			return {}, report_error(.Csv_Invalid, "domain work column count mismatch");
		}
		bodies: i64;
		passes: i64;
		coverage: i64;
		failures: i64;
		row_value: i64;
		row_parsed: bool;
		if row_value, row_parsed = strconv.parse_i64(row[columns[0]]); !row_parsed
		{
			return {}, report_error(.Invalid_Measurement, "domain work has incomplete or inconsistent observation");
		}
		else
		{
			bodies = row_value;
		}
		if row_value, row_parsed = strconv.parse_i64(row[columns[1]]); !row_parsed
		{
			return {}, report_error(.Invalid_Measurement, "domain work has incomplete or inconsistent observation");
		}
		else
		{
			passes = row_value;
		}
		if row_value, row_parsed = strconv.parse_i64(row[columns[2]]); !row_parsed
		{
			return {}, report_error(.Invalid_Measurement, "domain work has incomplete or inconsistent observation");
		}
		else
		{
			coverage = row_value;
		}
		if row_value, row_parsed = strconv.parse_i64(row[columns[3]]); !row_parsed
		{
			return {}, report_error(.Invalid_Measurement, "domain work has incomplete or inconsistent observation");
		}
		else
		{
			failures = row_value;
		}
		if bodies <= 0 || passes <= 0 || coverage != passes || failures < 0 || failures > coverage ||
			(row[columns[4]] != "pass" && row[columns[4]] != "fail") ||
			(row[columns[4]] == "pass") != (failures == 0)
		{
			return {}, report_error(.Invalid_Measurement, "domain work has incomplete or inconsistent observation");
		}
		case_name: string = row[case_column];
		if case_name == "" || (index > 0 && (case_name != summary.case_name || bodies != summary.bodies))
		{
			return {}, report_error(.Invalid_Measurement, "domain work case or population differs");
		}
		summary.case_name, summary.bodies = case_name, bodies;
		summary.unit = "ms/stage call" if package_name == "simulation_stage_work" else "ms/pass";
		if package_name == "solver_fixed_work" && (case_name == "convex" || case_name == "cached-convex" || case_name == "nonconvex" || case_name == "joints")
		{
			summary.unit = "ms/solve";
		}
		if column, status := header_index(records[0], "region"); status == .Ok
		{
			if row[column] == "" || (index > 0 && row[column] != summary.region)
			{
				return {}, report_error(.Invalid_Measurement, "domain measured region differs");
			}
			summary.region = row[column];
		}
		else
		{
			summary.region = row[columns[5]];
			for parameter in strings.split(row[columns[5]], ";")
			{
				if strings.has_prefix(parameter, "region=")
				{
					summary.region = parameter[len("region="):];
				}
			}
		}
		for name, metric in ([3]string{"pair_count", "manifold_count", "contact_points"})
		{
			if column, status := header_index(records[0], name); status == .Ok
			{
				value, parsed := strconv.parse_u64(row[column]);
				if !parsed
				{
					return {}, report_error(.Invalid_Measurement, "invalid produced domain count: %s", name);
				}
				summary.contact_counts[metric] = max(summary.contact_counts[metric], value);
			}
		}
		applicable_metrics: u8;
		if package_name == "solver_fixed_work"
		{
			// every new fixed case checks quaternion norms. only contact fixtures
			// evaluate normal residuals, and only joints construct observed edges
			applicable_metrics = u8(1)<<4;
			switch case_name
			{
			case "convex", "cached-convex", "nonconvex", "constrained-final":
				applicable_metrics |= 7;
			case "joints":
				applicable_metrics |= (u8(1)<<3) | (u8(1)<<5);
			}
		}
		for name, metric in ([6]string{"residual_max_mps", "residual_rms_mps", "residual_p95_mps", "position_error_m", "orientation_norm_error", "joint_angle_error_rad"})
		{
			if applicable_metrics & (u8(1)<<uint(metric)) == 0
			{
				continue;
			}
			if column, status := header_index(records[0], name); status == .Ok
			{
				value, parsed := strconv.parse_f64(row[column]);
				if !parsed || value < 0 || math.is_nan(value) || math.is_inf(value)
				{
					return {}, report_error(.Invalid_Measurement, "invalid domain quality metric: %s", name);
				}
				summary.residuals[metric] = max(summary.residuals[metric], value);
				summary.observed_metrics |= u8(1)<<uint(metric);
			}
		}
		for name, target in ([2]string{"admitted_units", "work_units"})
		{
			if column, status := header_index(records[0], name); status == .Ok
			{
				value, parsed := strconv.parse_i64(row[column]);
				if !parsed || value <= 0 || (index > 0 && value != (summary.admitted_units if target == 0 else summary.work_units))
				{
					return {}, report_error(.Invalid_Measurement, "domain %s is nonpositive or inconsistent", name);
				}
				if target == 0
				{
					summary.admitted_units = value;
				}
				else
				{
					summary.work_units = value;
				}
			}
		}
		for prefix, target in ([2]string{"pool_capacity_", "worker_pool_capacity_"})
		{
			before_column: int;
			before_status: Status;
			after_column: int;
			after_status: Status;
			before_column, before_status = header_index(records[0], strings.concatenate({prefix, "before"}));
			after_column, after_status = header_index(records[0], strings.concatenate({prefix, "after"}));
			if before_status != after_status
			{
				return {}, report_error(.Invalid_Header, "partial domain capacity observation");
			}
			if before_status == .Ok
			{
				before: u64;
				after: u64;
				value: u64;
				parsed: bool;
				if value, parsed = strconv.parse_u64(row[before_column]); !parsed
				{
					return {}, report_error(.Invalid_Measurement, "invalid domain capacity observation");
				}
				else
				{
					before = value;
				}
				if value, parsed = strconv.parse_u64(row[after_column]); !parsed
				{
					return {}, report_error(.Invalid_Measurement, "invalid domain capacity observation");
				}
				else
				{
					after = value;
				}
				growth: u64 = after-min(after, before);
				if target == 0
				{
					summary.pool_growth = max(summary.pool_growth, growth);
				}
				else
				{
					summary.worker_pool_growth = max(summary.worker_pool_growth, growth);
				}
			}
		}
		summary.covered += int(coverage);
		summary.failed += int(failures);
	}
	return summary, {status=.Ok};
}
