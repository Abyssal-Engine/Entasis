package convex_shards

import threading "entasis:threading"
import wide "entasis:internal/wide"

import "core:simd"
import "core:testing"

@(test)
separate_hulls_own_payload_and_outlive_prototypes :: proc(t: ^testing.T)
{
	bank: Hull_Bank;
	if bank_create(&bank) != .Ok
	{
		testing.fail_now(t, "prototype preparation");
	}
	defer bank_dispose(&bank);
	scene: Scene;
	if scene_create(&scene, &bank, .Cube8) != .Ok
	{
		testing.fail_now(t, "clone preparation");
	}
	defer scene_dispose(&scene);
	original: f32 = simd.extract(bank.hulls[0].points.memory[0].x, 0);
	neighbor: f32 = simd.extract(scene.clones[1].points.memory[0].x, 0);
	changed: ^wide.F32x8 = &scene.clones[0].points.memory[0].x;
	changed^ = simd.replace(changed^, 0, original+10);
	if simd.extract(bank.hulls[0].points.memory[0].x, 0) != original ||
		simd.extract(scene.clones[1].points.memory[0].x, 0) != neighbor
	{
		testing.fail_now(t, "clone payload alias");
	}
	changed^ = simd.replace(changed^, 0, original);
	scene_prepare(&scene, &bank, .Separate, .Resting);
	bank_dispose(&bank);
	validation: Validation;
	if validate_scene(&scene, 8, .Resting, &validation) != .Ok || validation.active_pairs != PAIR_CAPACITY
	{
		testing.fail_now(t, "clones depend on prototype lifetime");
	}
}

@(test)
worker_partition_preserves_full_and_partial_bundle_outputs :: proc(t: ^testing.T)
{
	bank: Hull_Bank;
	if bank_create(&bank) != .Ok
	{
		testing.fail_now(t, "prototype preparation");
	}
	defer bank_dispose(&bank);
	scene: Scene;
	if scene_create(&scene, &bank, .Mixed) != .Ok
	{
		testing.fail_now(t, "mixed clone preparation");
	}
	defer scene_dispose(&scene);
	scene_prepare(&scene, &bank, .Separate, .Overlap);
	baseline: [2]Sample;
	worker_counts: [3]int = {1, 2, 4};
	for workers in worker_counts
	{
		dispatcher: threading.Thread_Dispatcher;
		if threading.thread_dispatcher_initialize(&dispatcher, workers) != .Ok
		{
			testing.fail_now(t, "dispatcher initialization");
		}
		for lanes, index in LANE_COUNTS
		{
			work: Work = {records=&scene.records[0], lanes=lanes, passes=3, workers=workers};
			if work_dispatch(&work, &dispatcher) != .Ok
			{
				testing.fail_now(t, "dispatch failed");
			}
			total: Sample;
			for worker: int = 0; worker < workers; worker += 1
			{
				total.contacts += work.results[worker].contacts;
				total.checksum += work.results[worker].checksum;
			}
			if workers == 1
			{
				baseline[index] = total;
			}
			if total.contacts == 0 || total.contacts != baseline[index].contacts || total.checksum != baseline[index].checksum
			{
				testing.fail_now(t, "worker partition lost or duplicated pair results");
			}
		}
		if threading.thread_dispatcher_shutdown(&dispatcher) != .Ok
		{
			testing.fail_now(t, "dispatcher shutdown");
		}
	}
}
