#+test
package benchmark_report

import results "entasis_tools:benchmark/results"
import "core:fmt"
import "core:mem"
import "core:strings"
import "core:testing"

@(test)
paired_breach_repair_preserves_changed_contact_counts :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	previous: mem.Allocator = context.allocator;
	context.allocator = mem.dynamic_arena_allocator(&arena);
	defer context.allocator = previous;
	baseline_path, baseline_status := test_directory("entasis-breach-repair-baseline");
	if !testing.expect_value(t, baseline_status, results.Status.Ok)
	{
		return;
	}
	defer test_directory_remove(baseline_path);
	candidate_path, candidate_status := test_directory("entasis-breach-repair-candidate");
	if !testing.expect_value(t, candidate_status, results.Status.Ok)
	{
		return;
	}
	defer test_directory_remove(candidate_path);
	header :: "case_status,metric_status,worker_count,stage,fixture,motion,bodies,statics,measured_passes,warmup_passes,fixed_elapsed_ms,pass_ms,physics_status,quality_coverage,quality_failures,pair_count,manifold_count,contact_points,precision,benchmark_parameters\n";
	baseline :: "ok,ok,1,narrow-phase,breach-rubble,steady,78,3,300,30,600,2,fail,300,300,100500,45900,143400,float32,workload=simulation_stage_work;region=native-narrow-phase-call\n";
	candidate :: "ok,ok,1,narrow-phase,breach-rubble,steady,78,3,300,30,28000,93.333333333,pass,300,0,100500,45900,139800,float32,workload=simulation_stage_work;region=native-narrow-phase-call\n";
	testing.expect_value(t, write_lane(baseline_path, 1, strings.concatenate({header, baseline, baseline})), results.Status.Ok);
	testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({header, candidate, candidate})), results.Status.Ok);
	request := test_request(candidate_path, {1}, 2);
	request.package_name, request.baseline_source = "simulation_stage_work", baseline_path;
	result := generate_report(request);
	if testing.expect(t, result.status == .Ok, result.diagnostic)
	{
		paired := result.paired_summaries[0];
		testing.expect_value(t, paired.baseline_domain.failed, 600);
		testing.expect_value(t, paired.candidate_domain.failed, 0);
		testing.expect_value(t, paired.baseline_domain.contact_counts[2], u64(143400));
		testing.expect_value(t, paired.candidate_domain.contact_counts[2], u64(139800));
	}
	passing_baseline, _ := strings.replace_all(baseline, ",fail,300,300,", ",pass,300,0,");
	testing.expect_value(t, write_lane(baseline_path, 1, strings.concatenate({header, passing_baseline, passing_baseline})), results.Status.Ok);
	testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Measurement);
	testing.expect_value(t, write_lane(baseline_path, 1, strings.concatenate({header, baseline, baseline})), results.Status.Ok);
	changed_candidate, _ := strings.replace_all(candidate, ",139800,", ",139801,");
	testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({header, candidate, changed_candidate})), results.Status.Ok);
	testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Measurement);
}

@(test)
domain_reports_preserve_region_units_and_quality :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	previous: mem.Allocator = context.allocator;
	context.allocator = mem.dynamic_arena_allocator(&arena);
	defer context.allocator = previous;
	Fixture :: struct
	{
		package_name, header, baseline, candidate, unit: string,
		metrics: int,
		baseline_cost, candidate_cost: f64,
	}
	fixtures: [6]Fixture = {
		{
			"simulation_stage_work",
			"case_status,metric_status,worker_count,stage,fixture,motion,bodies,statics,measured_passes,warmup_passes,fixed_elapsed_ms,pass_ms,physics_status,quality_coverage,quality_failures,pair_count,manifold_count,contact_points,precision,benchmark_parameters\n",
			"ok,ok,1,tree-update,container,steady,10000,5,300,30,600,2,pass,300,0,9000,0,0,float32,workload=simulation_stage_work;region=tree-update\n",
			"ok,ok,1,tree-update,container,steady,10000,5,300,30,480,1.6,pass,300,0,9000,0,0,float32,workload=simulation_stage_work;region=tree-update\n",
			"ms/stage call", 1, 2, 1.6,
		},
		{
			"solver_fixed_work",
			"case_status,metric_status,worker_count,case,bodies,admitted_units,work_units,measured_passes,warmup_passes,fixed_elapsed_ms,pass_ms,physics_status,quality_coverage,quality_failures,residual_max_mps,residual_rms_mps,residual_p95_mps,precision,benchmark_parameters\n",
			"ok,ok,1,convex,10000,20000,8000000,100,10,400,4,pass,100,0,0.1,0.05,0.08,float32,workload=solver_fixed_work;region=prepare-and-native-solver;substeps=4\n",
			"ok,ok,1,convex,10000,20000,8000000,100,10,360,3.6,fail,100,1,0.2,0.1,0.16,float32,workload=solver_fixed_work;region=prepare-and-native-solver;substeps=4\n",
			"ms/solve", 1, 4, 3.6,
		},
		{
			"shape_mixed_bounds",
			"worker_count,body_count,shape_type_count,case_status,metric_status,physics_elapsed_ms,bounds_clustered_ms,measured_passes,warmup_passes,precision,benchmark_parameters\n",
			"1,10000,9,ok,ok,3000,6000,3000,30,float32,workload=shape_mixed_bounds;region=predict-bounds\n",
			"1,10000,9,ok,ok,2700,6600,3000,30,float32,workload=shape_mixed_bounds;region=predict-bounds\n",
			"ms/bounds call", 2, 1, 0.9,
		},
		{
			"world_lifecycle",
			"worker_count,cycles,body_count,case_status,metric_status,physics_elapsed_ms,initialization_ms,growth_ms,cooking_import_ms,clear_reuse_ms,destruction_ms,precision,benchmark_parameters\n",
			"1,20,2048,ok,ok,100,10,20,30,30,10,float32,workload=world_lifecycle;region=five-lifecycle-phases\n",
			"1,20,2048,ok,ok,90,9,18,27,27,9,float32,workload=world_lifecycle;region=five-lifecycle-phases\n",
			"ms/cycle", 6, 5, 4.5,
		},
		{
			"query_extensions",
			"worker_count,case_status,metric_status,physics_elapsed_ms,benchmark_components,precision,query_case,query_operation,query_cell,input_count,passes,query_count,warmup_queries,hit_count,checksum,oracle_queries,benchmark_parameters\n",
			"1,ok,ok,2,all,float32,collision-batch,collision,box-native-256,24576,1,24576,256,12288,12288,24576,workload=query_extensions;region=dispatch-query-results\n",
			"1,ok,ok,1.8,all,float32,collision-batch,collision,box-native-256,24576,1,24576,256,12288,12288,24576,workload=query_extensions;region=dispatch-query-results\n",
			"ns/pair", 1, 81.38020833333333, 73.2421875,
		},
		{
			"spatial_query_batch",
			"worker_count,batch_size,ray_query_count,warmup_batches,measured_batches,ray_hit_count,ray_checksum,ray_elapsed_ms,case_status,precision,ray_pattern,query_execution,benchmark_parameters\n",
			"1,256,50000,10,100,25000,1234,200,ok,float32,oblique,caller,workload=spatial_query_batch;region=prepared-post-join\n",
			"1,256,50000,10,100,25000,1234,180,ok,float32,oblique,caller,workload=spatial_query_batch;region=prepared-post-join\n",
			"ms/batch", 1, 2, 1.8,
		},
	};
	for fixture in fixtures
	{
		baseline_path, candidate_path: string;
		status: results.Status;
		baseline_path, status = test_directory(fmt.aprintf("entasis-domain-baseline-%s", fixture.package_name));
		testing.expect_value(t, status, results.Status.Ok);
		defer test_directory_remove(baseline_path);
		candidate_path, status = test_directory(fmt.aprintf("entasis-domain-candidate-%s", fixture.package_name));
		testing.expect_value(t, status, results.Status.Ok);
		defer test_directory_remove(candidate_path);
		testing.expect_value(t, write_lane(baseline_path, 1, strings.concatenate({fixture.header, fixture.baseline, fixture.baseline})), results.Status.Ok);
		testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({fixture.header, fixture.candidate, fixture.candidate})), results.Status.Ok);
		request: results.Request = test_request(candidate_path, {1}, 2);
		request.package_name, request.baseline_source = fixture.package_name, baseline_path;
		result: results.Outcome = generate_report(request);
		testing.expect(t, result.status == .Ok, result.diagnostic);
		if result.status != .Ok
		{
			continue;
		}
		paired: results.Paired_Summary = result.paired_summaries[0];
		testing.expect_value(t, paired.metric_count, fixture.metrics);
		testing.expect_value(t, paired.metrics[0].unit, fixture.unit);
		testing.expect(t, abs(paired.metrics[0].baseline-fixture.baseline_cost) < 1e-10);
		testing.expect(t, abs(paired.metrics[0].candidate-fixture.candidate_cost) < 1e-10);
		testing.expect_value(t, result.summaries[0].primary_unit, fixture.unit);
		testing.expect(t, abs(result.summaries[0].median/result.summaries[0].primary_divisor-fixture.candidate_cost) < 1e-10);
		testing.expect(t, paired.metrics[0].gain > 0);
		markdown: string = result.markdown;
		testing.expect(t, !strings.contains(markdown, "| Workers | Samples | Average"));
		testing.expect(t, !strings.contains(markdown, "| 1 | fixed_elapsed_ms |"));
		testing.expect(t, !strings.contains(markdown, "| 1 | physics_elapsed_ms |"));
		testing.expect(t, !strings.contains(markdown, "| 1 | ray_elapsed_ms |"));
		unpaired: string = render_markdown(request, result.summaries[:]);
		testing.expect_value(t, strings.count(unpaired, "| Workers | Samples | Average"), 1);
		testing.expect(t, !strings.contains(unpaired, "| Workers | Passes | Average ms/pass |"));
		testing.expect(t, !strings.contains(unpaired, "| Workers | Average ms/step |"));
		testing.expect(t, strings.contains(markdown, fixture.unit));
		testing.expect(t, strings.contains(markdown, fmt.tprintf("| Threads | Baseline %s | Candidate %s | Gain %% |", fixture.unit, fixture.unit)));
		testing.expect(t, !strings.contains(markdown, "Time change"));
		testing.expect(t, strings.contains(markdown, "<details><summary>Paired variation and intervals</summary>"));
		testing.expect(t, strings.contains(markdown, "Report generated (UTC)"));
		testing.expect(t, !strings.contains(markdown, "Run date (UTC)"));
		if fixture.package_name == "simulation_stage_work"
		{
			testing.expect(t, strings.contains(markdown, "capacity growth across the measured-frame observation window, including untimed prerequisites and observation"));
			testing.expect(t, strings.contains(markdown, "cannot be attributed solely to the timed stage"));
			testing.expect(t, strings.contains(unpaired, "capacity growth across the measured-frame observation window, including untimed prerequisites and observation"));
		}
		if fixture.package_name == "shape_mixed_bounds"
		{
			testing.expect_value(t, paired.metrics[1].name, "bounds_clustered_ms");
			testing.expect(t, paired.metrics[1].gain < 0);
			changed_count: string;
			changed_count, _ = strings.replace_all(fixture.candidate, ",3000,30,", ",1500,30,");
			testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({fixture.header, fixture.candidate, changed_count})), results.Status.Ok);
			request.baseline_source = "";
			testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Measurement);
		}
		if fixture.package_name == "world_lifecycle"
		{
			testing.expect_value(t, paired.metrics[5].name, "destruction_ms");
		}
		if fixture.package_name == "query_extensions"
		{
			testing.expect_value(t, strings.count(markdown, "Selected query: collision-batch/collision/box-native-256 | Inputs: 24576 | Passes: 1 | Pairs: 24576"), 1);
		}
		if fixture.package_name == "spatial_query_batch"
		{
			testing.expect_value(t, strings.count(markdown, "Ray pattern: oblique"), 1);
			testing.expect_value(t, strings.count(markdown, "Query family: all | Queries/batch: 50000 | Warmup batches: 10 | Measured batches: 100"), 1);
			testing.expect_value(t, strings.count(markdown, "Execution: caller | Timer: prepared-post-join"), 1);
		}
		if fixture.package_name == "solver_fixed_work"
		{
			testing.expect_value(t, paired.candidate_domain.covered, 200);
			testing.expect_value(t, paired.candidate_domain.failed, 2);
			testing.expect_value(t, paired.candidate_domain.residuals[0], f64(0.2));
			testing.expect(t, strings.contains(markdown, "prepare-and-native-solver"));
		}
	}
	applicability_header: string = "case_status,metric_status,worker_count,case,bodies,admitted_units,work_units,measured_passes,warmup_passes,fixed_elapsed_ms,pass_ms,physics_status,quality_coverage,quality_failures,contact_points,residual_max_mps,residual_rms_mps,residual_p95_mps,position_error_m,orientation_norm_error,precision,benchmark_parameters\n";
	baseline_path, candidate_path: string;
	status: results.Status;
	baseline_path, status = test_directory("entasis-domain-applicability-baseline");
	testing.expect_value(t, status, results.Status.Ok);
	defer test_directory_remove(baseline_path);
	candidate_path, status = test_directory("entasis-domain-applicability-candidate");
	testing.expect_value(t, status, results.Status.Ok);
	defer test_directory_remove(candidate_path);
	for case_name in ([9]string{"convex", "cached-convex", "nonconvex", "joints", "nonconserving", "pose", "constrained-final", "free-final", "kinematic"})
	{
		expected_mask: u8 = u8(1)<<4;
		points: int;
		position_text: string = "not assessed";
		residual_text: string = "not assessed | not assessed | not assessed";
		switch case_name
		{
		case "convex", "cached-convex", "nonconvex", "constrained-final":
			expected_mask |= 7;
			points = 1;
			residual_text = "0 | 0 | 0";
		case "joints":
			expected_mask |= u8(1)<<3;
			position_text = "0";
		}
		row: string = fmt.aprintf("ok,ok,1,%s,10000,10000,1000000,100,10,400,4,pass,100,0,%d,0,0,0,0,0,float32,workload=solver_fixed_work;case=%s;region=applicability-fixture\n", case_name, points, case_name);
		rows: string = strings.concatenate({applicability_header, row, row});
		testing.expect_value(t, write_lane(baseline_path, 1, rows), results.Status.Ok);
		testing.expect_value(t, write_lane(candidate_path, 1, rows), results.Status.Ok);
		request: results.Request = test_request(candidate_path, {1}, 2);
		request.package_name, request.baseline_source = "solver_fixed_work", baseline_path;
		result: results.Outcome = results.collect_summaries(request);
		testing.expect(t, result.status == .Ok, result.diagnostic);
		if result.status == .Ok
		{
			testing.expect_value(t, result.summaries[0].domain.observed_metrics, expected_mask);
			markdown: string = render_paired_comparison(request, result.paired_summaries[:]);
			expected_row: string = fmt.aprintf("| 1 | candidate | 0 | 0 | %d | %s | %s | 0 | not assessed |", points, residual_text, position_text);
			testing.expect(t, strings.contains(markdown, expected_row), case_name);
		}
		current_header, current_row: string;
		current_header, _ = strings.replace_all(applicability_header, ",precision,", ",joint_angle_error_rad,precision,");
		current_row, _ = strings.replace_all(row, ",float32,", ",0.25,float32,");
		current_rows: string = strings.concatenate({current_header, current_row, current_row});
		testing.expect_value(t, write_lane(baseline_path, 1, current_rows), results.Status.Ok);
		testing.expect_value(t, write_lane(candidate_path, 1, current_rows), results.Status.Ok);
		current: results.Outcome = results.collect_summaries(request);
		testing.expect(t, current.status == .Ok, current.diagnostic);
		if current.status == .Ok
		{
			if case_name == "joints"
			{
				expected_mask |= u8(1)<<5;
				testing.expect_value(t, current.summaries[0].domain.residuals[5], f64(0.25));
			}
			testing.expect_value(t, current.summaries[0].domain.observed_metrics, expected_mask);
			markdown: string = render_paired_comparison(request, current.paired_summaries[:]);
			angle_text: string = "0.25" if case_name == "joints" else "not assessed";
			expected_row: string = fmt.aprintf("| 1 | candidate | 0 | 0 | %d | %s | %s | 0 | %s |", points, residual_text, position_text, angle_text);
			testing.expect(t, strings.contains(markdown, "Joint angle error rad"));
			testing.expect(t, strings.contains(markdown, expected_row), case_name);
		}
	}
	// fixed destruction phases retain their native denominator for every finite alias
	fixed_scenes: [7]string = {"geometry_fixed", "job_cook_fixed", "prepare_fixed", "packing_geometry_fixed", "packing_job_cook_fixed", "inertia_job_cook_fixed", "inertia_prepare_fixed"};
	fixed_header: string = "worker_count,case_status,metric_status,physics_elapsed_ms,domain_elapsed_ms,scene,precision,phase,recipe,warmup_passes,measured_passes,group_count,measured_production_calls,work_digest,quality_status,allocation_requests,backing_growth_bytes,maximum_mass_error,maximum_center_error,maximum_tensor_error,benchmark_parameters\n";
	for scene in fixed_scenes
	{
		phase: string = "geometry" if scene == "geometry_fixed" || scene == "packing_geometry_fixed" else "prepare" if scene == "prepare_fixed" || scene == "inertia_prepare_fixed" else "job_cook";
		recipe: string = "mixed_thin64" if phase == "geometry" else "runtime_prisms64_x0137";
		unit: string = "ms/hull" if phase == "geometry" else "ms/preparation" if phase == "prepare" else "ms/cut";
		for arm: int = 0; arm < 2; arm += 1
		{
			builder: strings.Builder;
			strings.builder_init(&builder);
			strings.write_string(&builder, fixed_header);
			for sample: int = 0; sample < 5; sample += 1
			{
				elapsed: int = 110 if arm == 1 else 1000 if sample == 4 else 100;
				fmt.sbprintf(&builder, "1,ok,ok,%d,%d,%s,float32,%s,%s,4,32,64,2048,123456,pass,0,0,0,0,0,scene=%s;region=%s\n", elapsed, elapsed, scene, phase, recipe, scene, phase);
			}
			testing.expect_value(t, write_lane(baseline_path if arm == 0 else candidate_path, 1, strings.to_string(builder)), results.Status.Ok);
		}
		request: results.Request = test_request(candidate_path, {1}, 5);
		request.package_name, request.baseline_source = "destruction", baseline_path;
		result: results.Outcome = results.collect_summaries(request);
		testing.expect(t, result.status == .Ok, result.diagnostic);
		if result.status == .Ok
		{
			result.markdown = render_paired_comparison(request, result.paired_summaries[:]);
			paired: results.Paired_Summary = result.paired_summaries[0];
			testing.expect_value(t, paired.metric_count, 1);
			testing.expect_value(t, paired.metrics[0].unit, unit);
			testing.expect(t, abs(paired.metrics[0].baseline-280.0/2048) < 1e-12);
			testing.expect(t, abs(paired.metrics[0].candidate-110.0/2048) < 1e-12);
			testing.expect(t, abs(paired.metrics[0].gain+0.1) < 1e-12);
			headline: string = fmt.aprintf("| 1 | %.9f | %.9f | %.6f |", 280.0/2048, 110.0/2048, 100.0*(280-110)/280);
			testing.expect(t, strings.contains(result.markdown, headline));
			testing.expect(t, strings.contains(result.markdown, unit));
			testing.expect(t, !strings.contains(result.markdown, "| 1 | physics_elapsed_ms |"));
			testing.expect(t, !strings.contains(result.markdown, "ms/step"));
		}
	}
	// every Box-Hull cell is normalized independently, keeping totals diagnostic
	for scene in ([3]string{"box_hull_pairs", "box_hull_manifold", "box_hull_support"})
	{
		for arm: int = 0; arm < 2; arm += 1
		{
			header_builder, row_builder, rows_builder: strings.Builder;
			strings.builder_init(&header_builder);
			strings.builder_init(&row_builder);
			strings.builder_init(&rows_builder);
			strings.write_string(&header_builder, "worker_count,case_status,metric_status,physics_elapsed_ms,domain_elapsed_ms,scene,precision,phase,recipe,warmup_passes,measured_passes,group_count,measured_groups,validated_groups,measured_production_calls,work_digest,quality_status,allocation_requests,backing_growth_bytes,benchmark_parameters");
			elapsed: int = 2048 if arm == 0 else 1024;
			fmt.sbprintf(&row_builder, "1,ok,ok,%d,%d,%s,float32,box_hull,box_hull24,4,32,64,2048,64,2048,123456,pass,0,0,scene=%s;region=box_hull", elapsed*24, elapsed*24, scene, scene);
			for state in ([2]string{"overlap", "separated"})
			{
				for sides in ([2]int{16, 128})
				{
					for ownership in ([2]string{"shared", "separate"})
					{
						for pairs in ([3]int{1, 3, 8})
						{
							cell: string = fmt.aprintf("box_hull_%s_sides%d_%s_pairs%d", state, sides, ownership, pairs);
							for suffix in ([14]string{"ms", "parents", "contacts", "digest", "validated_parents", "validated_contacts", "requests_before", "requests_after", "backing_before", "backing_after", "capacity_before", "capacity_after", "dispatcher_before", "dispatcher_after"})
							{
								fmt.sbprintf(&header_builder, ",%s_%s", cell, suffix);
							}
							contacts: int = 4096*pairs if state == "overlap" else 0;
							validated_contacts: int = 128*pairs if state == "overlap" else 0;
							fmt.sbprintf(&row_builder, ",%d,%d,%d,1234,%d,%d,10,10,65536,65536,64,64,2,2", elapsed, 2048*pairs, contacts, 64*pairs, validated_contacts);
						}
					}
				}
			}
			fmt.sbprintf(&rows_builder, "%s\n", strings.to_string(header_builder));
			for sample: int = 0; sample < 5; sample += 1
			{
				fmt.sbprintf(&rows_builder, "%s\n", strings.to_string(row_builder));
			}
			testing.expect_value(t, write_lane(baseline_path if arm == 0 else candidate_path, 1, strings.to_string(rows_builder)), results.Status.Ok);
		}
		request: results.Request = test_request(candidate_path, {1}, 5);
		request.package_name, request.baseline_source = "convex_shards", baseline_path;
		result: results.Outcome = results.collect_summaries(request);
		testing.expect(t, result.status == .Ok, result.diagnostic);
		if result.status == .Ok
		{
			result.markdown = render_paired_comparison(request, result.paired_summaries[:]);
			paired: results.Paired_Summary = result.paired_summaries[0];
			testing.expect_value(t, paired.metric_count, 24);
			for metric in paired.metrics[:paired.metric_count]
			{
				testing.expect_value(t, metric.unit, "ms/group");
				testing.expect_value(t, metric.baseline, f64(1));
				testing.expect_value(t, metric.candidate, f64(0.5));
				testing.expect_value(t, metric.gain, f64(0.5));
				testing.expect(t, strings.has_prefix(metric.name, "box_hull_"));
			}
			testing.expect(t, !strings.contains(result.markdown, "| 1 | domain_elapsed_ms |"));
		}
	}
	// once-only evolving scenes keep arm observations and avoid gain statistics
	for scene in ([2]string{"runtime64", "mixed64"})
	{
		for arm: int = 0; arm < 2; arm += 1
		{
			header_builder, row_builder: strings.Builder;
			strings.builder_init(&header_builder);
			strings.builder_init(&row_builder);
			strings.write_string(&header_builder, "worker_count,case_status,metric_status,physics_elapsed_ms,scene,precision,frames_per_scene,pre_steps");
			fmt.sbprintf(&row_builder, "1,ok,ok,%d,%s,float32,1024,32", 100+25*arm, scene);
			for suffix, index in ([11]string{"initial_bodies", "final_bodies", "material_mass", "source_hulls", "created_bodies", "conservation_error", "reserved_child_pairs", "transaction_capacity", "physics_p50_ns", "physics_p99_ns", "physics_max_ns"})
			{
				fmt.sbprintf(&header_builder, ",%s_%s", scene, suffix);
				fmt.sbprintf(&row_builder, ",%d", 0 if index == 5 else 64+arm);
			}
			rows: string = fmt.aprintf("%s\n%s\n", strings.to_string(header_builder), strings.to_string(row_builder));
			testing.expect_value(t, write_lane(baseline_path if arm == 0 else candidate_path, 1, rows), results.Status.Ok);
		}
		request: results.Request = test_request(candidate_path, {1}, 1);
		request.package_name, request.baseline_source = "destruction", baseline_path;
		result: results.Outcome = results.collect_summaries(request);
		testing.expect(t, result.status == .Ok, result.diagnostic);
		if result.status == .Ok
		{
			result.markdown = render_paired_comparison(request, result.paired_summaries[:]);
			testing.expect_value(t, result.paired_summaries[0].metric_count, 0);
			testing.expect(t, strings.contains(result.markdown, "Once-only evolving-scene observations"));
			testing.expect(t, strings.contains(result.markdown, "aftermath steps only"));
			testing.expect(t, strings.contains(result.markdown, "physics-plus-transaction cost across all measured step kinds"));
			testing.expect(t, strings.contains(result.markdown, "baseline, workers 1"));
			testing.expect(t, strings.contains(result.markdown, "candidate, workers 1"));
			testing.expect(t, strings.contains(result.markdown, strings.concatenate({scene, "_material_mass"})));
			testing.expect(t, !strings.contains(result.markdown, "Gain %"));
			testing.expect(t, !strings.contains(result.markdown, "bootstrap"));
			testing.expect(t, !strings.contains(result.markdown, "Paired variation and intervals"));
			testing.expect(t, !strings.contains(result.markdown, "ranking"));
		}
		// unpaired legacy scenes retain arbitrary process counts and older CSV fields
		for sample_count in ([3]int{1, 2, 5})
		{
			legacy_rows: strings.Builder;
			strings.builder_init(&legacy_rows);
			strings.write_string(&legacy_rows, "worker_count,case_status,metric_status,physics_elapsed_ms,scene,precision,frames_per_scene,pre_steps\n");
			for sample: int = 0; sample < sample_count; sample += 1
			{
				fmt.sbprintf(&legacy_rows, "1,ok,ok,%d,%s,float32,1024,32\n", 100+sample, scene);
			}
			testing.expect_value(t, write_lane(candidate_path, 1, strings.to_string(legacy_rows)), results.Status.Ok);
			legacy_request: results.Request = test_request(candidate_path, {1}, sample_count);
			legacy_request.package_name = "destruction";
			legacy: results.Outcome = results.collect_summaries(legacy_request);
			testing.expect(t, legacy.status == .Ok, legacy.diagnostic);
			if legacy.status == .Ok
			{
				testing.expect_value(t, len(legacy.paired_summaries), 0);
				testing.expect_value(t, legacy.summaries[0].sample_count, sample_count);
				testing.expect_value(t, legacy.summaries[0].domain.control_mode, results.Destruction_Report_Mode.Historical);
				testing.expect_value(t, legacy.summaries[0].primary_unit, "ms/process total");
				testing.expect_value(t, legacy.summaries[0].primary_divisor, f64(1));
				testing.expect_value(t, legacy.summaries[0].mean, 100.0+f64(sample_count-1)/2);
				legacy_markdown: string = render_markdown(legacy_request, legacy.summaries[:]);
				testing.expect(t, strings.contains(legacy_markdown, "| Workers | Samples | Average ms/process total"));
				testing.expect(t, !strings.contains(legacy_markdown, "Once-only evolving-scene observations"));
			}
		}

	}
}

@(test)
domain_reports_reject_mismatched_or_incomplete_work :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	previous: mem.Allocator = context.allocator;
	context.allocator = mem.dynamic_arena_allocator(&arena);
	defer context.allocator = previous;
	baseline_path, candidate_path: string;
	status: results.Status;
	baseline_path, status = test_directory("entasis-domain-mismatch-baseline");
	testing.expect_value(t, status, results.Status.Ok);
	defer test_directory_remove(baseline_path);
	candidate_path, status = test_directory("entasis-domain-mismatch-candidate");
	testing.expect_value(t, status, results.Status.Ok);
	defer test_directory_remove(candidate_path);
	header: string = "case_status,metric_status,worker_count,stage,fixture,motion,bodies,statics,measured_passes,warmup_passes,fixed_elapsed_ms,pass_ms,physics_status,quality_coverage,quality_failures,precision,benchmark_parameters\n";
	row: string = "ok,ok,1,tree-update,container,steady,10000,5,300,30,600,2,pass,300,0,float32,workload=simulation_stage_work;region=tree-update\n";
	valid: string = strings.concatenate({header, row, row});
	testing.expect_value(t, write_lane(baseline_path, 1, valid), results.Status.Ok);
	request: results.Request = test_request(candidate_path, {1}, 2);
	request.package_name, request.baseline_source = "simulation_stage_work", baseline_path;
	for mutation in ([7][2]string{
		{",tree-update,", ",pair-traversal,"},
		{",container,", ",islands,"},
		{"region=tree-update", "region=collision"},
		{",10000,5,", ",9999,5,"},
		{",300,30,", ",299,30,"},
		{",pass,300,0,", ",pass,299,0,"},
		{",float32,", ",mixed64,"},
	})
	{
		invalid: string;
		invalid, _ = strings.replace_all(row, mutation[0], mutation[1]);
		testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({header, invalid, invalid})), results.Status.Ok);
		testing.expect(t, results.collect_summaries(request).status != .Ok);
	}
	testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({header, row})), results.Status.Ok);
	testing.expect_value(t, results.collect_summaries(request).status, results.Status.Invalid_Row_Count);
	duplicate_header: string;
	duplicate_header, _ = strings.replace_all(header, "quality_failures", "quality_coverage");
	testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({duplicate_header, row, row})), results.Status.Ok);
	testing.expect(t, results.collect_summaries(request).status != .Ok);
	failed: string;
	failed, _ = strings.replace_all(row, ",pass,300,0,", ",fail,300,1,");
	testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({header, failed, failed})), results.Status.Ok);
	result: results.Outcome = results.collect_summaries(request);
	testing.expect(t, result.status == .Ok, result.diagnostic);
	if result.status == .Ok
	{
		testing.expect_value(t, result.paired_summaries[0].candidate_domain.failed, 2);
	}
	request.package_name = "shape_mixed_bounds";
	bounds_header: string = "worker_count,body_count,shape_type_count,case_status,metric_status,physics_elapsed_ms,bounds_clustered_ms,measured_passes,warmup_passes,precision,benchmark_parameters\n";
	for worker in ([2]int{8, 1})
	{
		bounds_row: string = fmt.aprintf("%d,10000,9,ok,ok,3000,6000,3000,30,float32,workload=shape_mixed_bounds;region=predict-bounds\n", worker);
		rows: string = strings.concatenate({bounds_header, bounds_row, bounds_row});
		testing.expect_value(t, write_lane(baseline_path, 1, rows), results.Status.Ok);
		testing.expect_value(t, write_lane(candidate_path, 1, rows), results.Status.Ok);
		testing.expect_value(t, results.collect_summaries(request).status, results.Status.Ok if worker == 1 else results.Status.Invalid_Measurement);
		if worker == 1
		{
			historical: string;
			historical, _ = strings.replace_all(rows, "worker_count,", "");
			historical, _ = strings.replace_all(historical, "1,10000,", "10000,");
			testing.expect_value(t, write_lane(baseline_path, 1, historical), results.Status.Ok);
			testing.expect_value(t, write_lane(candidate_path, 1, historical), results.Status.Ok);
			testing.expect_value(t, results.collect_summaries(request).status, results.Status.Ok);
		}
	}
	fixed_scenes: [7]string = {"geometry_fixed", "job_cook_fixed", "prepare_fixed", "packing_geometry_fixed", "packing_job_cook_fixed", "inertia_job_cook_fixed", "inertia_prepare_fixed"};
	fixed_header: string = "worker_count,case_status,metric_status,physics_elapsed_ms,domain_elapsed_ms,scene,precision,phase,recipe,warmup_passes,measured_passes,group_count,measured_production_calls,work_digest,quality_status,allocation_requests,backing_growth_bytes,maximum_mass_error,maximum_center_error,maximum_tensor_error,benchmark_parameters\n";
	for scene in fixed_scenes
	{
		phase: string = "geometry" if scene == "geometry_fixed" || scene == "packing_geometry_fixed" else "prepare" if scene == "prepare_fixed" || scene == "inertia_prepare_fixed" else "job_cook";
		recipe: string = "mixed_thin64" if phase == "geometry" else "runtime_prisms64_x0137";
		fixed_row: string = fmt.aprintf("1,ok,ok,100,100,%s,float32,%s,%s,4,32,64,2048,123456,pass,0,0,0,0,0,scene=%s;region=%s\n", scene, phase, recipe, scene, phase);
		fixed_rows: string = strings.concatenate({fixed_header, fixed_row, fixed_row, fixed_row, fixed_row, fixed_row});
		testing.expect_value(t, write_lane(baseline_path, 1, fixed_rows), results.Status.Ok);
		fixed_request: results.Request = test_request(candidate_path, {1}, 5);
		fixed_request.package_name, fixed_request.baseline_source = "destruction", baseline_path;
		for mutation in ([19][2]string{
			{",float32,", ",mixed64,"},
			{strings.concatenate({",", phase, ","}), ",unknown_phase,"},
			{strings.concatenate({",", recipe, ","}), ",unknown_recipe,"},
			{",4,32,64,2048,", ",3,32,64,2048,"},
			{",4,32,64,2048,", ",4,31,64,2048,"},
			{",4,32,64,2048,", ",4,32,63,2048,"},
			{",4,32,64,2048,", ",4,32,64,2047,"},
			{",4,32,64,2048,", ",4,32,64,0,"},
			{",123456,pass,", ",0,pass,"},
			{",123456,pass,", ",123457,pass,"},
			{",pass,0,0,", ",fail,0,0,"},
			{",pass,0,0,", ",pass,1,0,"},
			{",pass,0,0,", ",pass,0,1,"},
			{"1,ok,ok,100,100,", "1,ok,ok,100,0,"},
			{"1,ok,ok,100,100,", "1,ok,ok,100,NaN,"},
			{"1,ok,ok,100,100,", "1,ok,ok,100,Inf,"},
			{",pass,0,0,0,0,0,", ",pass,0,0,0.01,0,0,"},
			{",pass,0,0,0,0,0,", ",pass,0,0,0,0.01,0,"},
			{",pass,0,0,0,0,0,", ",pass,0,0,0,0,0.01,"},
		})
		{
			invalid: string;
			invalid, _ = strings.replace_all(fixed_row, mutation[0], mutation[1]);
			testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({fixed_header, invalid, invalid, invalid, invalid, invalid})), results.Status.Ok);
			testing.expect(t, results.collect_summaries(fixed_request).status != .Ok, fmt.tprintf("scene=%s mutation=%s", scene, mutation[1]));
		}
		for changed_name in ([2]string{"missing_calls", "work_digest"})
		{
			bad_header: string;
			bad_header, _ = strings.replace_all(fixed_header, "measured_production_calls", changed_name);
			testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({bad_header, fixed_row, fixed_row, fixed_row, fixed_row, fixed_row})), results.Status.Ok);
			testing.expect(t, results.collect_summaries(fixed_request).status != .Ok);
		}
		short_rows: string = strings.concatenate({fixed_header, fixed_row, fixed_row, fixed_row, fixed_row});
		testing.expect_value(t, write_lane(candidate_path, 1, short_rows), results.Status.Ok);
		testing.expect_value(t, results.collect_summaries(fixed_request).status, results.Status.Invalid_Row_Count);
		testing.expect_value(t, write_lane(baseline_path, 1, short_rows), results.Status.Ok);
		fixed_request.run_count = 4;
		testing.expect(t, results.collect_summaries(fixed_request).status != .Ok);
	}
	for scene in ([3]string{"box_hull_pairs", "box_hull_manifold", "box_hull_support"})
	{
		header_builder, row_builder: strings.Builder;
		strings.builder_init(&header_builder);
		strings.builder_init(&row_builder);
		strings.write_string(&header_builder, "worker_count,case_status,metric_status,physics_elapsed_ms,domain_elapsed_ms,scene,precision,phase,recipe,warmup_passes,measured_passes,group_count,measured_groups,validated_groups,measured_production_calls,work_digest,quality_status,allocation_requests,backing_growth_bytes,benchmark_parameters");
		fmt.sbprintf(&row_builder, "1,ok,ok,49152,49152,%s,float32,box_hull,box_hull24,4,32,64,2048,64,2048,123456,pass,0,0,scene=%s;region=box_hull", scene, scene);
		for state in ([2]string{"overlap", "separated"})
		{
			for sides in ([2]int{16, 128})
			{
				for ownership in ([2]string{"shared", "separate"})
				{
					for pairs in ([3]int{1, 3, 8})
					{
						cell: string = fmt.aprintf("box_hull_%s_sides%d_%s_pairs%d", state, sides, ownership, pairs);
						for suffix in ([14]string{"ms", "parents", "contacts", "digest", "validated_parents", "validated_contacts", "requests_before", "requests_after", "backing_before", "backing_after", "capacity_before", "capacity_after", "dispatcher_before", "dispatcher_after"})
						{
							fmt.sbprintf(&header_builder, ",%s_%s", cell, suffix);
						}
						contacts: int = 4096*pairs if state == "overlap" else 0;
						validated_contacts: int = 128*pairs if state == "overlap" else 0;
						fmt.sbprintf(&row_builder, ",2048,%d,%d,1234,%d,%d,10,10,65536,65536,64,64,2,2", 2048*pairs, contacts, 64*pairs, validated_contacts);
					}
				}
			}
		}
		box_header: string = strings.concatenate({strings.to_string(header_builder), "\n"});
		box_row: string = strings.concatenate({strings.to_string(row_builder), "\n"});
		box_rows: string = strings.concatenate({box_header, box_row, box_row, box_row, box_row, box_row});
		testing.expect_value(t, write_lane(baseline_path, 1, box_rows), results.Status.Ok);
		box_request: results.Request = test_request(candidate_path, {1}, 5);
		box_request.package_name, box_request.baseline_source = "convex_shards", baseline_path;
		for mutation in ([13][2]string{
			{",2048,2048,4096,1234,64,128,", ",0,2048,4096,1234,64,128,"},
			{",2048,2048,4096,1234,64,128,", ",NaN,2048,4096,1234,64,128,"},
			{",2048,2048,4096,1234,64,128,", ",2048,2047,4096,1234,64,128,"},
			{",2048,2048,4096,1234,64,128,", ",2048,2048,0,1234,64,128,"},
			{",2048,2048,4096,1234,64,128,", ",2048,2048,4096,0,64,128,"},
			{",2048,2048,4096,1234,64,128,", ",2048,2048,4096,1234,63,128,"},
			{",2048,2048,0,1234,64,0,", ",2048,2048,1,1234,64,0,"},
			{",10,10,65536,65536,64,64,2,2", ",10,11,65536,65536,64,64,2,2"},
			{",10,10,65536,65536,64,64,2,2", ",10,10,65536,65537,64,64,2,2"},
			{",10,10,65536,65536,64,64,2,2", ",10,10,65536,65536,64,65,2,2"},
			{",10,10,65536,65536,64,64,2,2", ",10,10,65536,65536,64,64,2,3"},
			{",4096,1234,", ",4097,1234,"},
			{",1234,", ",1235,"},
		})
		{
			invalid: string;
			invalid, _ = strings.replace_all(box_row, mutation[0], mutation[1]);
			testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({box_header, invalid, invalid, invalid, invalid, invalid})), results.Status.Ok);
			testing.expect(t, results.collect_summaries(box_request).status != .Ok, fmt.tprintf("scene=%s mutation=%s", scene, mutation[1]));
		}
		for changed_name in ([2]string{"missing_cell_ms", "box_hull_overlap_sides16_shared_pairs3_ms"})
		{
			bad_header: string;
			bad_header, _ = strings.replace_all(box_header, "box_hull_overlap_sides16_shared_pairs1_ms", changed_name);
			testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({bad_header, box_row, box_row, box_row, box_row, box_row})), results.Status.Ok);
			testing.expect(t, results.collect_summaries(box_request).status != .Ok);
		}
		for name, index in ([2]string{"measured_groups", "validated_groups"})
		{
			for header_kind: int = 0; header_kind < 2; header_kind += 1
			{
				bad_header: string;
				bad_header, _ = strings.replace_all(box_header, name if header_kind == 0 else "benchmark_parameters", "missing_groups" if header_kind == 0 else name);
				invalid: string = strings.concatenate({bad_header, box_row, box_row, box_row, box_row, box_row});
				for arm: int = 0; arm < 2; arm += 1
				{
					testing.expect_value(t, write_lane(baseline_path, 1, invalid if arm == 0 else box_rows), results.Status.Ok);
					testing.expect_value(t, write_lane(candidate_path, 1, invalid if arm == 1 else box_rows), results.Status.Ok);
					testing.expect_value(t, results.collect_summaries(box_request).status, results.Status.Invalid_Header);
				}
			}
			for value in ([7]string{"NaN", "Inf", "-Inf", "0", "-1", "2047" if index == 0 else "63", "2049" if index == 0 else "65"})
			{
				invalid_row: string;
				invalid_row, _ = strings.replace_all(box_row, ",4,32,64,2048,64,2048,", fmt.aprintf(",4,32,64,%s,%s,2048,", value if index == 0 else "2048", value if index == 1 else "64"));
				invalid_rows: string = strings.concatenate({box_header, invalid_row, invalid_row, invalid_row, invalid_row, invalid_row});
				mixed_rows: string = strings.concatenate({box_header, box_row, box_row, box_row, box_row, invalid_row});
				for cohort: int = 0; cohort < 4; cohort += 1
				{
					baseline_rows: string = mixed_rows if cohort == 3 else invalid_rows if cohort == 2 else box_rows;
					candidate_rows: string = mixed_rows if cohort == 0 else box_rows if cohort == 3 else invalid_rows;
					testing.expect_value(t, write_lane(baseline_path, 1, baseline_rows), results.Status.Ok);
					testing.expect_value(t, write_lane(candidate_path, 1, candidate_rows), results.Status.Ok);
					testing.expect(t, results.collect_summaries(box_request).status == .Invalid_Measurement, fmt.tprintf("scene=%s field=%s value=%s cohort=%d", scene, name, value, cohort));
				}
			}
		}
		testing.expect_value(t, write_lane(baseline_path, 1, box_rows), results.Status.Ok);
		testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({box_header, box_row, box_row, box_row, box_row})), results.Status.Ok);
		testing.expect_value(t, results.collect_summaries(box_request).status, results.Status.Invalid_Row_Count);
	}
	for scene in ([2]string{"runtime64", "mixed64"})
	{
		header_builder, row_builder: strings.Builder;
		strings.builder_init(&header_builder);
		strings.builder_init(&row_builder);
		strings.write_string(&header_builder, "worker_count,case_status,metric_status,physics_elapsed_ms,scene,precision,frames_per_scene,pre_steps");
		fmt.sbprintf(&row_builder, "1,ok,ok,100,%s,float32,1024,32", scene);
		for suffix, index in ([11]string{"initial_bodies", "final_bodies", "material_mass", "source_hulls", "created_bodies", "conservation_error", "reserved_child_pairs", "transaction_capacity", "physics_p50_ns", "physics_p99_ns", "physics_max_ns"})
		{
			fmt.sbprintf(&header_builder, ",%s_%s", scene, suffix);
			fmt.sbprintf(&row_builder, ",%d", 0 if index == 5 else 64);
		}
		quality_header: string = strings.concatenate({strings.to_string(header_builder), "\n"});
		quality_row: string = strings.concatenate({strings.to_string(row_builder), "\n"});
		testing.expect_value(t, write_lane(baseline_path, 1, strings.concatenate({quality_header, quality_row})), results.Status.Ok);
		quality_request: results.Request = test_request(candidate_path, {1}, 1);
		quality_request.package_name, quality_request.baseline_source = "destruction", baseline_path;
		for mutation in ([5][2]string{
			{",float32,", ",mixed64,"},
			{",1024,32,", ",1023,32,"},
			{",1024,32,", ",1024,31,"},
			{",64,64,64,", ",64,-1,64,"},
			{",64,64,64,", ",64,NaN,64,"},
		})
		{
			invalid: string;
			invalid, _ = strings.replace_all(quality_row, mutation[0], mutation[1]);
			testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({quality_header, invalid})), results.Status.Ok);
			testing.expect(t, results.collect_summaries(quality_request).status != .Ok);
		}
		missing_header: string;
		missing_header, _ = strings.replace_all(quality_header, strings.concatenate({scene, "_material_mass"}), "missing_mass");
		testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({missing_header, quality_row})), results.Status.Ok);
		testing.expect(t, results.collect_summaries(quality_request).status != .Ok);
		testing.expect_value(t, write_lane(baseline_path, 1, strings.concatenate({quality_header, quality_row, quality_row})), results.Status.Ok);
		testing.expect_value(t, write_lane(candidate_path, 1, strings.concatenate({quality_header, quality_row, quality_row})), results.Status.Ok);
		quality_request.run_count = 2;
		testing.expect(t, results.collect_summaries(quality_request).status != .Ok);
	}

}

@(test)
paired_lifecycle_api_identity_preserves_cost_and_labels :: proc(t: ^testing.T)
{
	arena: mem.Dynamic_Arena;
	mem.dynamic_arena_init(&arena);
	defer mem.dynamic_arena_destroy(&arena);
	previous: mem.Allocator = context.allocator;
	context.allocator = mem.dynamic_arena_allocator(&arena);
	defer context.allocator = previous;
	header: []string = strings.split("worker_count,case_status,metric_status,physics_elapsed_ms,domain_elapsed_ms,scene,precision,phase,recipe,warmup_passes,measured_passes,group_count,measured_production_calls,work_digest,quality_status,allocation_requests,backing_growth_bytes,maximum_mass_error,maximum_center_error,maximum_tensor_error,maximum_motion_error,destruction_execution,destruction_api,replacement_count,created_bodies,peak_bytes,retained_bytes,final_bytes,admission_ms,execution_ms,commit_ms,retirement_ms,setup_ms,validation_ms,owner_join_wait_ns,tail_worker_imbalance_ns", ",");
	baseline_row: []string = strings.split("8,ok,ok,20.48,20.48,lifecycle_fixed,float32,lifecycle,mixed_thin64_x0137,4,32,64,2048,123456,pass,0,0,0,0,0,0,caller,session,2048,4096,2000,1000,0,1,10,6,3.48,40,50,1000,2000", ",");
	candidate_row: []string = strings.split("8,ok,ok,18.432,18.432,lifecycle_fixed,float32,lifecycle,mixed_thin64_x0137,4,32,64,2048,123456,pass,0,0,0,0,0,0,caller,session,2048,4096,2000,1000,0,1,10,4,3.432,40,50,1000,2000", ",");
	baseline: [6][]string = {header, baseline_row, baseline_row, baseline_row, baseline_row, baseline_row};
	candidate: [6][]string = {header, candidate_row, candidate_row, candidate_row, candidate_row, candidate_row};
	for api in ([2]string{"lowlevel", "session"})
	{
		baseline_row[22] = api;
		baseline_row[34], baseline_row[35] = "unavailable", "unavailable";
		if api == "session"
		{
			baseline_row[34], baseline_row[35] = "1000", "2000";
		}
		a, b: results.Lane_Summary;
		status: results.Outcome;
		a, status = results.summarize_records(baseline[:], "baseline", 5, 8, "destruction", .Paired);
		testing.expect(t, status.status == .Ok, status.diagnostic);
		b, status = results.summarize_records(candidate[:], "candidate", 5, 8, "destruction", .Paired);
		testing.expect(t, status.status == .Ok, status.diagnostic);
		paired: results.Paired_Summary;
		paired, status = results.paired_compare_records(baseline[:], candidate[:], a, b, "destruction");
		testing.expect(t, status.status == .Ok, status.diagnostic);
		if status.status != .Ok
		{
			continue;
		}
		testing.expect_value(t, paired.metrics[0].unit, "ms/cycle");
		testing.expect(t, abs(paired.metrics[0].baseline-0.01) < 1e-10);
		testing.expect(t, abs(paired.metrics[0].candidate-0.009) < 1e-10);
		request: results.Request = test_request("unused", {8}, 5);
		request.package_name = "destruction";
		markdown: string = render_paired_comparison(request, {paired});
		testing.expect(t, strings.contains(markdown, fmt.tprintf("Comparison arms: baseline %s/caller, candidate session/caller", api)));
		testing.expect(t, strings.contains(markdown, "| 8 | 0.010000000 | 0.009000000 | 10.000000 |"));
		if api == "session"
		{
			testing.expect(t, strings.contains(markdown, "Both arms measure the Session lifecycle workflow"));
			testing.expect(t, !strings.contains(markdown, "against the minimal low-level consumer"));
		}
		else
		{
			testing.expect(t, strings.contains(markdown, "against the minimal low-level consumer"));
		}
	}
}
