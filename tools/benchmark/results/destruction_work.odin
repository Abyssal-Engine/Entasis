package results

import "core:fmt"
import "core:math"
import "core:strconv"
import "core:strings"

Destruction_Report_Mode :: enum u8
{
	Historical,
	Fixed,
	Box_Hull,
	Quality,
}

destruction_report_mode :: proc(package_name, scene: string) -> Destruction_Report_Mode
{
	if package_name == "destruction"
	{
		switch scene
		{
		case "geometry_fixed", "job_cook_fixed", "prepare_fixed", "packing_geometry_fixed",
			"packing_job_cook_fixed", "inertia_job_cook_fixed", "inertia_prepare_fixed", "batch_fixed", "lifecycle_fixed": return .Fixed;
		case "runtime64", "mixed64": return .Quality;
		}
	}
	if package_name == "convex_shards" &&
		(scene == "box_hull_pairs" || scene == "box_hull_manifold" || scene == "box_hull_support")
	{
		return .Box_Hull;
	}
	return .Historical;
}

// finite scene admission retains the original World/hull report interpretation
// required work, allocation and complete-cell observations are checked before publication
destruction_domain_summary :: proc(records: [][]string, package_name: string, cohort: Cohort) -> (Domain_Work_Summary, Outcome)
{
	scene_column: int;
	status: Status;
	scene_column, status = header_index(records[0], "scene");
	if status != .Ok
	{
		present: Status;
		if _, present = header_index(records[0], "domain_elapsed_ms"); present == .Ok
		{
			return {}, report_error(.Invalid_Header, "destruction domain scene is missing or duplicated");
		}
		return {}, {status=.Ok};
	}
	scene: string = records[1][scene_column];
	mode: Destruction_Report_Mode = destruction_report_mode(package_name, scene);
	if mode == .Historical
	{
		if strings.has_suffix(scene, "_fixed") || strings.has_prefix(scene, "box_hull_")
		{
			return {}, report_error(.Invalid_Measurement, "unknown destruction control scene: %s", scene);
		}
		return {}, {status=.Ok};
	}
	if mode == .Quality
	{
		if cohort == .Unpaired
		{
			return {}, {status=.Ok};
		}
		if len(records) != 2
		{
			return {}, report_error(.Invalid_Row_Count, "destruction scene quality requires one process per arm");
		}
		summary: Domain_Work_Summary = {control_mode=mode, case_name=scene, unit="raw scene diagnostics", region="World evolution"};
		for name in ([3]string{"precision", "frames_per_scene", "pre_steps"})
		{
			column: int;
			column, status = header_index(records[0], name);
			if status != .Ok || records[1][column] != ("float32" if name == "precision" else "1024" if name == "frames_per_scene" else "32")
			{
				return {}, report_error(.Invalid_Measurement, "destruction quality requires %s", name);
			}
		}
		for suffix in ([11]string{"initial_bodies", "final_bodies", "material_mass", "source_hulls", "created_bodies",
			"conservation_error", "reserved_child_pairs", "transaction_capacity", "physics_p50_ns", "physics_p99_ns", "physics_max_ns"})
		{
			column: int;
			column, status = header_index(records[0], strings.concatenate({scene, "_", suffix}));
			if status != .Ok
			{
				return {}, report_error(.Invalid_Header, "destruction quality observation missing: %s", suffix);
			}
			value: f64;
			parsed: bool;
			if value, parsed = strconv.parse_f64(records[1][column]); !parsed || math.is_nan(value) || math.is_inf(value) || value < 0 || (suffix != "conservation_error" && value == 0) ||
				(suffix == "conservation_error" && value > (3e-4 if scene == "runtime64" else 5e-4))
			{
				return {}, report_error(.Invalid_Measurement, "invalid destruction quality observation: %s", suffix);
			}
		}
		builder: strings.Builder;
		strings.builder_init(&builder);
		for name, column in records[0]
		{
			if strings.has_prefix(name, strings.concatenate({scene, "_"}))
			{
				fmt.sbprintf(&builder, "| %s | %s |\n", name, records[1][column]);
			}
		}
		summary.observations = strings.to_string(builder);
		return summary, {status=.Ok};
	}
	if len(records) != 6
	{
		return {}, report_error(.Invalid_Row_Count, "fixed destruction domains require five process samples per arm");
	}
	names: [13]string = {"scene", "precision", "phase", "recipe", "warmup_passes", "measured_passes", "group_count",
		"measured_production_calls", "work_digest", "quality_status", "allocation_requests", "backing_growth_bytes", "domain_elapsed_ms"};
	columns: [len(names)]int;
	for name, index in names
	{
		columns[index], status = header_index(records[0], name);
		if status != .Ok
		{
			return {}, report_error(.Invalid_Header, "destruction domain requires unique %s", name);
		}
	}
	phase: string = "box_hull";
	unit: string = "ms/group";
	recipe: string = "box_hull24";
	if mode == .Fixed
	{
		phase = "geometry" if scene == "geometry_fixed" || scene == "packing_geometry_fixed" else
			"prepare" if scene == "prepare_fixed" || scene == "inertia_prepare_fixed" else "job_cook";
		unit = "ms/hull" if phase == "geometry" else "ms/preparation" if phase == "prepare" else "ms/cut";
		recipe = "mixed_thin64" if phase == "geometry" else "runtime_prisms64_x0137";
		if scene == "batch_fixed" || scene == "lifecycle_fixed"
		{
			phase = "execution" if scene == "batch_fixed" else "lifecycle";
			unit = "ms/cut" if scene == "batch_fixed" else "ms/cycle";
			recipe = "mixed_thin64_x0137";
		}
	}
	summary: Domain_Work_Summary = {control_mode=mode, case_name=scene, region=phase, recipe=recipe, unit=unit,
		admitted_units=64, work_units=2048};
	for row in records[1:]
	{
		if row[columns[0]] != scene || row[columns[1]] != "float32" || row[columns[2]] != phase || row[columns[3]] != recipe ||
			row[columns[4]] != "4" || row[columns[5]] != "32" || row[columns[6]] != "64" || row[columns[7]] != "2048" ||
			row[columns[9]] != "pass" ||
			(scene != "lifecycle_fixed" && (row[columns[10]] != "0" || row[columns[11]] != "0"))
		{
			return {}, report_error(.Invalid_Measurement, "destruction domain input, work or allocation admission differs");
		}
		digest: u64;
		elapsed: f64;
		parsed: bool;
		if digest, parsed = strconv.parse_u64(row[columns[8]]); !parsed || digest == 0 || row[columns[8]] != records[1][columns[8]]
		{
			return {}, report_error(.Invalid_Measurement, "destruction domain work digest is invalid or inconsistent");
		}
		if elapsed, parsed = strconv.parse_f64(row[columns[12]]); !parsed || math.is_nan(elapsed) || math.is_inf(elapsed) || elapsed <= 0
		{
			return {}, report_error(.Invalid_Measurement, "destruction domain elapsed time is invalid");
		}
		summary.covered += 2048;
	}
	if scene == "batch_fixed" || scene == "lifecycle_fixed"
	{
		observation_status: Outcome = destruction_batch_observations(records, scene, &summary);
		if observation_status.status != .Ok
		{
			return {}, observation_status;
		}
	}
	if mode == .Fixed
	{
		for name in ([3]string{"maximum_mass_error", "maximum_center_error", "maximum_tensor_error"})
		{
			column: int;
			column, status = header_index(records[0], name);
			if status != .Ok
			{
				return {}, report_error(.Invalid_Header, "destruction domain requires %s", name);
			}
			for row in records[1:]
			{
				value: f64;
				parsed: bool;
				if value, parsed = strconv.parse_f64(row[column]); !parsed || math.is_nan(value) || math.is_inf(value) || value < 0 || value > 2e-4
				{
					return {}, report_error(.Invalid_Measurement, "destruction domain physical observation failed: %s", name);
				}
			}
		}
	}
	else
	{
		for name, index in ([2]string{"measured_groups", "validated_groups"})
		{
			column: int;
			column, status = header_index(records[0], name);
			if status != .Ok
			{
				return {}, report_error(.Invalid_Header, "Box-Hull control requires unique %s", name);
			}
			for row in records[1:]
			{
				if row[column] != ("2048" if index == 0 else "64")
				{
					return {}, report_error(.Invalid_Measurement, "Box-Hull group count differs: %s", name);
				}
			}
		}
		active_metrics: int;
		for name in records[0]
		{
			if strings.has_prefix(name, "box_hull_") && strings.has_suffix(name, "_ms")
			{
				active_metrics += 1;
			}
		}
		if active_metrics != 24
		{
			return {}, report_error(.Invalid_Header, "Box-Hull control requires exactly 24 active timers");
		}
		observations: strings.Builder;
		strings.builder_init(&observations);
		for state in ([2]string{"overlap", "separated"})
		{
			for sides in ([2]int{16, 128})
			{
				for ownership in ([2]string{"shared", "separate"})
				{
					for pairs in ([3]int{1, 3, 8})
					{
						cell: string = fmt.aprintf("box_hull_%s_sides%d_%s_pairs%d", state, sides, ownership, pairs);
						fields: [14]string = {"ms", "parents", "contacts", "digest", "validated_parents", "validated_contacts",
							"requests_before", "requests_after", "backing_before", "backing_after", "capacity_before", "capacity_after", "dispatcher_before", "dispatcher_after"};
						cell_columns: [len(fields)]int;
						for field, index in fields
						{
							cell_columns[index], status = header_index(records[0], strings.concatenate({cell, "_", field}));
							if status != .Ok
							{
								return {}, report_error(.Invalid_Header, "incomplete Box-Hull cell %s: %s", cell, field);
							}
						}
						cell_elapsed: f64;
						for row in records[1:]
						{
							elapsed: f64;
							parsed: bool;
							if elapsed, parsed = strconv.parse_f64(row[cell_columns[0]]); !parsed || math.is_nan(elapsed) || math.is_inf(elapsed) || elapsed <= 0
							{
								return {}, report_error(.Invalid_Measurement, "invalid Box-Hull cell timer");
							}
							else
							{
								cell_elapsed += elapsed;
							}
							values: [13]u64;
							for &value, index in values
							{
								observation: u64;
								observation_parsed: bool;
								if observation, observation_parsed = strconv.parse_u64(row[cell_columns[index + 1]]); !observation_parsed
								{
									return {}, report_error(.Invalid_Measurement, "invalid Box-Hull observation");
								}
								else
								{
									value = observation;
								}
							}
							if values[0] != u64(2048 * pairs) || values[3] != u64(64 * pairs) || values[2] == 0 ||
								(state == "overlap" && (values[1] == 0 || values[4] == 0)) ||
								(state == "separated" && (values[1] != 0 || values[4] != 0))
							{
								return {}, report_error(.Invalid_Measurement, "Box-Hull work/coverage mismatch");
							}
							for before in ([4]int{5, 7, 9, 11})
							{
								if values[before] != values[before + 1]
								{
									return {}, report_error(.Invalid_Measurement, "Box-Hull warmed storage/request growth");
								}
							}
							for index in ([5]int{1, 2, 3, 4, 5})
							{
								if row[cell_columns[index]] != records[1][cell_columns[index]]
								{
									return {}, report_error(.Invalid_Measurement, "Box-Hull work differs within samples");
								}
							}
						}
						fmt.sbprintf(&observations, "| %s | %.9f |\n", cell, cell_elapsed / (5 * 2048));
					}
				}
			}
		}
		summary.observations = strings.to_string(observations);
	}
	return summary, {status=.Ok};
}

// each process preserves its selected production path and all observations
// allocation differences are reported for API migration, not hidden as zero
destruction_batch_observations :: proc (records: [][]string, scene: string, summary: ^Domain_Work_Summary) -> Outcome
{
	for name in ([2]string{"destruction_execution", "destruction_api"})
	{
		column: int;
		status: Status;
		column, status = header_index(records[0], name);
		if status != .Ok
		{
			return report_error(.Invalid_Header, "destruction control requires unique %s", name);
		}
		value: string = records[1][column];
		if name == "destruction_execution" && value != "caller" && (value != "mailbox" || scene != "batch_fixed") ||
			name == "destruction_api" && value != "session" && (value != "lowlevel" || scene != "lifecycle_fixed")
		{
			return report_error(.Invalid_Measurement, "unsupported destruction control %s", name);
		}
		for row in records[1:]
		{
			if row[column] != value
			{
				return report_error(.Invalid_Measurement, "destruction control %s changed between processes", name);
			}
		}
		if name == "destruction_execution"
		{
			summary.execution = value;
		}
		else
		{
			summary.api = value;
		}
	}
	observations: strings.Builder;
	strings.builder_init(&observations);
	fmt.sbprintf(&observations, "| API | %s |\n| Execution | %s |\n", summary.api, summary.execution);
	for name in ([18]string{"replacement_count", "created_bodies", "peak_bytes", "retained_bytes", "final_bytes",
		"allocation_requests", "backing_growth_bytes", "maximum_motion_error", "admission_ms", "execution_ms", "commit_ms", "retirement_ms",
		"setup_ms", "validation_ms", "maximum_mass_error", "maximum_tensor_error", "owner_join_wait_ns", "tail_worker_imbalance_ns"})
	{
		column: int;
		status: Status;
		column, status = header_index(records[0], name);
		if status != .Ok
		{
			strings.builder_destroy(&observations);
			return report_error(.Invalid_Header, "destruction control observation missing: %s", name);
		}
		if summary.api == "lowlevel" && (name == "owner_join_wait_ns" || name == "tail_worker_imbalance_ns")
		{
			for row in records[1:]
			{
				if row[column] != "unavailable"
				{
					strings.builder_destroy(&observations);
					return report_error(.Invalid_Measurement, "lowlevel does not measure %s", name);
				}
			}
			fmt.sbprintf(&observations, "| %s | unavailable (lowlevel) |\n", name);
			continue;
		}
		minimum, maximum, sum: f64;
		for row, index in records[1:]
		{
			value: f64;
			parsed: bool;
			value, parsed = strconv.parse_f64(row[column]);
			if !parsed || math.is_nan(value) || math.is_inf(value) || value < 0 ||
				name == "replacement_count" && value != 2048 || name == "created_bodies" && value != 4096 ||
				name == "final_bytes" && value != 0 || name == "maximum_motion_error" && value > 3e-5 ||
				(name == "allocation_requests" || name == "backing_growth_bytes" || name == "owner_join_wait_ns" || strings.has_suffix(name, "_bytes")) && value != math.floor(value)
			{
				strings.builder_destroy(&observations);
				return report_error(.Invalid_Measurement, "destruction control observation failed: %s", name);
			}
			minimum = value if index == 0 else min(minimum, value);
			maximum = max(maximum, value);
			sum += value;
		}
		fmt.sbprintf(&observations, "| %s min / mean / max | %.9g / %.9g / %.9g |\n", name, minimum, sum / 5, maximum);
	}
	summary.observations = strings.to_string(observations);
	return {status=.Ok};
}
