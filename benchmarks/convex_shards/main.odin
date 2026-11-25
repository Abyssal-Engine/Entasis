package convex_shards

import memory "entasis:memory"
import threading "entasis:threading"

import workload "entasis_tools:benchmark/workload"

import "core:fmt"
import "core:os"
import "core:time"
import simulation "entasis:internal/simulation"

Sample :: struct
{
	elapsed_ms: f64,
	contacts: u64,
	checksum: f64,
}
require :: proc(status: simulation.Physics_Status, operation: string)
{
	if status != .Ok
	{
		fmt.eprintfln("convex_shards failed operation=%s status=%v", operation, status);
		os.exit(1);
	}
}

main :: proc()
{
	parsed: Arguments;
	args: workload.Extension_Arguments;
	admission: workload.Admission;
	parsed, admission = convex_shards_arguments(os.args);
	args = parsed.common;
	if admission != .Ok
	{
		fmt.eprintln("usage: convex_shards --worker-count=<1..64> --output=<path> [--scene=hull_pairs|box_hull_pairs|box_hull_manifold|box_hull_support]");
		os.exit(2);
	}
	if parsed.workload == .Box_Hull_Pairs
	{
		primitive_main(parsed);
		return;
	}
	bank: Hull_Bank;
	require(bank_create(&bank), "prepare prototypes");
	defer bank_dispose(&bank);
	dispatcher: threading.Thread_Dispatcher;
	if threading.thread_dispatcher_initialize(&dispatcher, args.workers) != .Ok
	{
		panic("dispatcher initialization");
	}
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	samples: [Geometry][Contact_State][2][Ownership]Sample;
	payload_bytes: [Geometry]u64;
	pool_bytes: [Geometry]u64;
	shared_bytes: [Geometry]u64;
	minimum_points, maximum_points, maximum_face: [Geometry]int;
	validation: Validation;
	total_ms: f64;
	geometry_names: [Geometry]string = GEOMETRY_NAMES;
	ownership_names: [Ownership]string = OWNERSHIP_NAMES;
	state_names: [Contact_State]string = STATE_NAMES;
	for geometry in Geometry
	{
		scene: Scene;
		require(scene_create(&scene, &bank, geometry), "prepare separately owned hulls");
		payload_bytes[geometry] = scene.separate_payload_bytes;
		pool_bytes[geometry] = memory.buffer_pool_total_allocated_byte_count(&scene.pool);
		first_kind, last_kind: int = int(geometry), int(geometry)+1;
		if geometry == .Mixed
		{
			first_kind, last_kind = 0, BANK_COUNT;
		}
		minimum_points[geometry] = 1<<30;
		for kind: int = first_kind; kind < last_kind; kind += 1
		{
			info: Hull_Info = bank.info[kind];
			shared_bytes[geometry] += info.payload_bytes;
			minimum_points[geometry] = min(minimum_points[geometry], info.points);
			maximum_points[geometry] = max(maximum_points[geometry], info.points);
			maximum_face[geometry] = max(maximum_face[geometry], info.maximum_face);
		}
		for state in Contact_State
		{
			// validate all active lane counts, including below/at/above the shared-path
			// threshold. this is untimed, independent of the two performance lane counts
			for ownership in Ownership
			{
				scene_prepare(&scene, &bank, ownership, state);
				for lanes: int = 1; lanes <= 8; lanes += 1
				{
					status: simulation.Physics_Status = validate_scene(&scene, lanes, state, &validation);
					if status != .Ok
					{
						fmt.eprintfln("fixture geometry=%v state=%v ownership=%v lanes=%d", geometry, state, ownership, lanes);
						require(status, "manifold validation");
					}
				}
			}
			for lanes, lane_index in LANE_COUNTS
			{
				// alternate ownership order across cells to avoid a uniform second-case bias
				for slot: int = 0; slot < 2; slot += 1
				{
					ownership: Ownership = Ownership((slot+int(state)+lane_index)&1);
					scene_prepare(&scene, &bank, ownership, state);
					work: Work = {records=&scene.records[0], lanes=lanes, passes=WARMUP_PASSES, workers=args.workers};
					require(work_dispatch(&work, &dispatcher), "warmup collision dispatch");
					warm_contacts: u64;
					warm_checksum: f64;
					for index: int = 0; index < args.workers; index += 1
					{
						warm_contacts += work.results[index].contacts;
						warm_checksum += work.results[index].checksum;
					}
					allocator_calls: u64 = dispatcher.general_allocator_call_count;
					work.passes = MEASURED_PASSES;
					start: time.Tick = time.tick_now();
					status: simulation.Physics_Status = work_dispatch(&work, &dispatcher);
					elapsed: f64 = f64(time.tick_diff(start, time.tick_now()))/1e6;
					require(status, "measured collision dispatch");
					if elapsed <= 0 || dispatcher.general_allocator_call_count != allocator_calls ||
						memory.buffer_pool_total_allocated_byte_count(&scene.pool) != pool_bytes[geometry]
					{
						panic("timing or allocation invariant");
					}
					sample: ^Sample = &samples[geometry][state][lane_index][ownership];
					sample.elapsed_ms = elapsed;
					for index: int = 0; index < args.workers; index += 1
					{
						sample.contacts += work.results[index].contacts;
						sample.checksum += work.results[index].checksum;
					}
					if sample.contacts != warm_contacts*(MEASURED_PASSES/WARMUP_PASSES) ||
						abs(sample.checksum-warm_checksum*f64(MEASURED_PASSES/WARMUP_PASSES)) > 1e-7
					{
						panic("warmup/measured output mismatch");
					}
					total_ms += elapsed;
				}
			}
		}
		scene_dispose(&scene);
	}
	file: ^os.File;
	csv_state: workload.Extension_CSV_State;
	file, csv_state = workload.extension_csv_open(args.output);
	if csv_state == .Empty
	{
		if fmt.fprint(file, "worker_count,case_status,metric_status,physics_elapsed_ms,seed,group_count,measured_passes,warmup_passes,validated_pairs,validated_inactive_lanes,contact_count_differences,maximum_depth_difference,maximum_halfspace_excess") <= 0
		{
			panic("CSV header");
		}
		for geometry in Geometry
		{
			name: string = geometry_names[geometry];
			if fmt.fprintf(file, ",%s_separate_payload_bytes,%s_separate_pool_backing_bytes,%s_shared_payload_bytes,%s_minimum_points,%s_maximum_points,%s_maximum_face", name, name, name, name, name, name) <= 0
			{
				panic("CSV header");
			}
			for state in Contact_State
			{
				for lanes in LANE_COUNTS
				{
					for ownership in Ownership
					{
						if fmt.fprintf(file, ",%s_%s_%s_lanes%d_ms,%s_%s_%s_lanes%d_contacts,%s_%s_%s_lanes%d_checksum",
							name, ownership_names[ownership], state_names[state], lanes,
							name, ownership_names[ownership], state_names[state], lanes,
							name, ownership_names[ownership], state_names[state], lanes) <= 0
						{
							panic("CSV header");
						}
					}
				}
			}
		}
		if fmt.fprintln(file) <= 0
		{
			panic("CSV header");
		}
	}
	if fmt.fprintf(file, "%d,ok,ok,%.9f,%d,%d,%d,%d,%d,%d,%d,%.9f,%.9f", args.workers, total_ms,
		SEED, GROUP_COUNT, MEASURED_PASSES, WARMUP_PASSES, validation.active_pairs, validation.inactive_lanes,
		validation.contact_count_differences, validation.maximum_depth_difference, validation.maximum_halfspace_excess) <= 0
	{
		panic("CSV row");
	}
	for geometry in Geometry
	{
		if fmt.fprintf(file, ",%d,%d,%d,%d,%d,%d", payload_bytes[geometry], pool_bytes[geometry], shared_bytes[geometry], minimum_points[geometry], maximum_points[geometry], maximum_face[geometry]) <= 0
		{
			panic("CSV row");
		}
		for state in Contact_State
		{
			for _, lane_index in LANE_COUNTS
			{
				for ownership in Ownership
				{
					sample: Sample = samples[geometry][state][lane_index][ownership];
					if fmt.fprintf(file, ",%.9f,%d,%.9f", sample.elapsed_ms, sample.contacts, sample.checksum) <= 0
					{
						panic("CSV row");
					}
				}
			}
		}
	}
	if fmt.fprintln(file) <= 0
	{
		panic("CSV row");
	}
	workload.extension_csv_close(file);
	fmt.printfln("convex_shards status=ok cells=112 validated_pairs=%d inactive_lanes=%d collision_ms=%.6f", validation.active_pairs, validation.inactive_lanes, total_ms);
}
