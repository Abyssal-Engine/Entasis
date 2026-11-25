package public_api_tests

import extension_fixtures "entasis_tools:physics/extension_fixtures"

import collections "entasis:collections"
import math "entasis:math"
import threading "entasis:threading"
import wide "entasis:internal/wide"

import "base:runtime"
import core_math "core:math"
import "core:mem"
import "core:testing"
import physics "entasis:physics"
import sim "entasis:internal/simulation"

Restitution_Test_Scene :: struct
{
	world: physics.World,
	simulation: ^sim.Simulation,
	shape: physics.Shape_Handle,
	body: physics.Body_Handle,
	ground: physics.Static_Handle,
	body_reference, static_reference: physics.Collidable_Reference,
}

restitution_test_scene :: proc (
	scene: ^Restitution_Test_Scene, workers: i32 = 1, callbacks: physics.Narrow_Callbacks = {},
) -> physics.Status
{
	description: physics.World_Description = small_world_description();
	description.gravity = {};
	description.damping = {};
	description.threading.worker_count = workers;
	description.narrow_callbacks = callbacks;
	status: physics.Status = physics.world_init(&scene.world, description);
	if status != .Ok
	{
		return status;
	}
	scene.simulation, status = physics.world_borrow_simulation(&scene.world);
	scene.shape, status = physics.shape_add(&scene.world, physics.box(2, 2, 2));
	if status != .Ok
	{
		return status;
	}
	scene.ground, status = physics.static_add(&scene.world, physics.static_body(scene.shape, physics.pose()), .None);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia_status: physics.Status;
	inertia, inertia_status = physics.shape_inertia(physics.box(2, 2, 2), 1);
	if inertia_status != .Ok
	{
		return inertia_status;
	}
	scene.body, status = physics.body_add(&scene.world, physics.body_dynamic(
			scene.shape, inertia, physics.pose({0, 1.9, 0}), {}, physics.body_activity(-1, 255),
	));
	if status != .Ok
	{
		return status;
	}
	scene.body_reference, status = sim.collidable_reference_body(.Dynamic, scene.body);
	scene.static_reference, status = sim.collidable_reference_static(scene.ground);
	return status;
}

@(test)
restitution_settings_boundary_and_default_combination :: proc (t: ^testing.T)
{
	configuration: sim.Restitution_Configuration = sim.restitution_configuration_default();
	testing.expect_value(t, configuration.fallback, sim.Restitution_Settings{threshold=1});
	for value in ([5]sim.Restitution_Settings{{-0.1, 1}, {1.1, 1}, {0, -1}, {core_math.nan_f32(), 0}, {0, core_math.inf_f32(1)}})
	{
		testing.expect_value(t, sim.restitution_settings_validate(value), sim.Physics_Status.Invalid_Argument);
	}
	for value in ([4]sim.Restitution_Settings{{0, 0}, {0.5, 1}, {1, 0}, {1, 100}})
	{
		testing.expect_value(t, sim.restitution_settings_validate(value), sim.Physics_Status.Ok);
	}
	a: sim.Restitution_Settings = {0.25, 2};
	b: sim.Restitution_Settings = {0.75, 1};
	testing.expect_value(t, sim.restitution_combine_default(a, b), sim.Restitution_Settings{0.75, 2});
	testing.expect_value(t, sim.restitution_combine_default(a, b), sim.restitution_combine_default(b, a));
}

@(test)
restitution_storage_sparse_settings_reuse_and_lifetimes :: proc (t: ^testing.T)
{
	scene: Restitution_Test_Scene;
	if !testing.expect_value(t, restitution_test_scene(&scene), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&scene.world);
	testing.expect_value(t, scene.simulation.restitution, (^sim.Restitution_Storage)(nil));
	configuration: sim.Restitution_Configuration = sim.restitution_configuration_default();
	testing.expect_value(t, sim.restitution_storage_initialize(scene.simulation, configuration, {}, .Legacy), physics.Status.Ok);
	storage: ^sim.Restitution_Storage = scene.simulation.restitution;
	configuration.fallback = {1, 10};
	testing.expect_value(t, storage.configuration.fallback, sim.Restitution_Settings{threshold=1});
	testing.expect_value(t, sim.restitution_storage_set(storage, scene.body_reference, {0.5, 2}), physics.Status.Ok);
	testing.expect_value(t, sim.restitution_storage_set(storage, scene.static_reference, {0.75, 3}), physics.Status.Ok);
	testing.expect_value(t, storage.settings.count, 2);
	testing.expect_value(t, sim.restitution_storage_lookup(storage, scene.body_reference), sim.Restitution_Settings{0.5, 2});
	testing.expect_value(t, sim.restitution_storage_lookup(storage, scene.static_reference), sim.Restitution_Settings{0.75, 3});
	kinematic_reference: sim.Collidable_Reference;
	kinematic_reference, _ = sim.collidable_reference_body(.Kinematic, scene.body);
	testing.expect_value(t, sim.restitution_key(kinematic_reference), sim.restitution_key(scene.body_reference));
	keys: [^]u64 = storage.settings.keys.memory;
	pairs: [^]sim.Restitution_Pair_State = storage.pairs[0].values.memory;
	testing.expect_value(t, sim.restitution_storage_reserve(storage, 1, 1), physics.Status.Ok);
	testing.expect_value(t, storage.settings.keys.memory, keys);
	testing.expect_value(t, storage.pairs[0].values.memory, pairs);
	testing.expect_value(t, sim.restitution_storage_set(storage, scene.body_reference, {1.5, 0}), physics.Status.Invalid_Argument);
	testing.expect_value(t, sim.restitution_storage_lookup(storage, scene.body_reference), sim.Restitution_Settings{0.5, 2});
	testing.expect_value(t, physics.body_remove(&scene.world, scene.body), physics.Status.Ok);
	testing.expect_value(t, storage.settings.count, 1);
	inertia: physics.Body_Inertia;
	inertia, _ = physics.shape_inertia(physics.box(2, 2, 2), 1);
	replacement: physics.Body_Handle;
	status: physics.Status;
	replacement, status = physics.body_add(&scene.world, physics.body_dynamic(scene.shape, inertia, physics.pose({0, 1.9, 0})));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, replacement, scene.body);
	testing.expect_value(t, sim.restitution_storage_lookup(storage, scene.body_reference), storage.configuration.fallback);
	testing.expect_value(t, physics.static_remove(&scene.world, scene.ground, .None), physics.Status.Ok);
	testing.expect_value(t, storage.settings.count, 0);
	testing.expect_value(t, sim.restitution_storage_destroy(scene.simulation), physics.Status.Ok);
	testing.expect_value(t, scene.simulation.restitution, (^sim.Restitution_Storage)(nil));
	testing.expect_value(t, scene.simulation.bodies.restitution, (^sim.Restitution_Storage)(nil));
	testing.expect_value(t, scene.simulation.statics.restitution, (^sim.Restitution_Storage)(nil));
}

Restitution_Test_Combine_Mode :: enum u8
{
	Valid,
	Invalid,
}

Restitution_Test_Combine_Context :: struct
{
	storage: ^sim.Restitution_Storage,
	mode: Restitution_Test_Combine_Mode,
	calls: int,
	reentry: physics.Status,
}

restitution_test_combine :: proc "contextless" (
	user_context: rawptr, pair: sim.Collidable_Pair, a, b: sim.Restitution_Settings,
) -> sim.Restitution_Settings
{
	context = runtime.default_context();
	state: ^Restitution_Test_Combine_Context = (^Restitution_Test_Combine_Context)(user_context);
	state.calls += 1;
	state.reentry = sim.restitution_storage_set(state.storage, pair.a, {1, 0});
	if state.mode == .Invalid
	{
		return {coefficient=-1};
	}
	return sim.restitution_combine_default(a, b);
}

restitution_test_sleep_contacts :: proc(t: ^testing.T, scene: ^Restitution_Test_Scene, expected: int) -> physics.Status
{
	sleeper: ^sim.Island_Sleeper = &scene.simulation.sleeper;
	location, status := sim.bodies_resolve(&scene.simulation.bodies, scene.body);
	if status != .Ok
	{
		return status;
	}
	scene.simulation.bodies.sets.memory[0].activity.memory[location.index].sleep_candidate = .Candidate;
	status = sim.island_scaffold_clear(&sleeper.scaffold);
	if status != .Ok
	{
		return status;
	}
	bodies, constraints, can_sleep, built := sim.island_sleeper_build_island(sleeper, &sleeper.scaffold, scene.body);
	if built != .Ok
	{
		return built;
	}
	if !testing.expect_value(t, can_sleep, sim.Reference_State.Present) || !testing.expect_value(t, constraints, expected)
	{
		return .Invalid_Description;
	}
	return sim.island_sleeper_sleep_island(sleeper, &sleeper.scaffold, bodies, constraints);
}

restitution_test_regional_history :: proc(t: ^testing.T, workers: i32)
{
	scene: Restitution_Test_Scene;
	if !testing.expect_value(t, restitution_test_scene(&scene, workers), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&scene.world);
	stone, stone_status := physics.shape_add(&scene.world, physics.box(0.26, 2, 1.5));
	if !testing.expect_value(t, stone_status, physics.Status.Ok)
	{
		return;
	}
	children: [6]physics.Compound_Child;
	for &child, index in children
	{
		child = physics.compound_child(stone, physics.pose({-0.85+0.34*f32(index), 0, 0}));
	}
	ground, ground_status := physics.shape_import_compound(&scene.world, children[:]);
	if !testing.expect_value(t, ground_status, physics.Status.Ok) ||
		!testing.expect_value(t, physics.static_set_shape(&scene.world, scene.ground, ground), physics.Status.Ok) ||
		!testing.expect_value(t, physics.world_step(&scene.world, 1.0/60), physics.Status.Ok)
	{
		return;
	}
	state: Restitution_Test_Combine_Context;
	configuration: sim.Restitution_Configuration = sim.restitution_configuration_default();
	configuration.fallback = {0.5, 1};
	configuration.pair_capacity = 1;
	configuration.combine, configuration.user_context = restitution_test_combine, &state;
	if !testing.expect_value(t, sim.restitution_storage_initialize(scene.simulation, configuration, {}, .Legacy), physics.Status.Ok)
	{
		return;
	}
	storage: ^sim.Restitution_Storage = scene.simulation.restitution;
	state.storage = storage;
	if !testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok)
	{
		return;
	}
	output := &storage.pairs[1-storage.committed];
	if !testing.expect_value(t, output.count, 1)
	{
		return;
	}
	first := &output.values.memory[0];
	if !testing.expect(t, first.region_count > 4)
	{
		return;
	}
	count := first.region_count;
	regions := storage.regions[1-storage.committed].memory[first.region_start:first.region_start+count];
	survivor := regions[count-1].constraint;
	regions[count-1].phases[0] = .Spent;
	regions[count-1].approach[0] = -3;
	if !testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok)
	{
		return;
	}
	cache := &scene.simulation.narrow_phase.pair_cache;
	provenance := sim.pair_cache_constraint_region_provenance(cache, cache.mapping.keys.memory[0],
		cache.mapping.values.memory[0], survivor);
	if !testing.expect(t, provenance != nil && regions[count-1].contact_count >= 2) ||
		!testing.expect_value(t, provenance.points[0].ambiguous, sim.Reference_State.Missing)
	{
		return;
	}
	original := provenance.points[1];
	provenance.points[1] = provenance.points[0];
	duplicate_status := sim.restitution_storage_prepare(storage);
	provenance.points[1] = original;
	if !testing.expect_value(t, duplicate_status, physics.Status.Ok)
	{
		return;
	}
	duplicate_root := storage.pairs[1-storage.committed].values.memory[0];
	duplicate := &storage.regions[1-storage.committed].memory[duplicate_root.region_start+count-1];
	testing.expect_value(t, duplicate.constraint, survivor);
	for index in 0 ..< 2
	{
		testing.expect_value(t, duplicate.phases[index], sim.Restitution_Impact_Phase.Armed);
		testing.expect_value(t, duplicate.approach[index], f32(0));
	}
	if !testing.expect_value(t, sim.restitution_storage_complete(storage, .Capacity_Missing), physics.Status.Ok)
	{
		return;
	}
	for _ in 0 ..< count-3
	{
		representative: physics.Constraint_Handle = storage.pairs[storage.committed].values.memory[0].constraint;
		if !testing.expect_value(t, physics.constraint_remove(&scene.world, representative), physics.Status.Ok)
		{
			return;
		}
	}
	if !testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok)
	{
		return;
	}
	output = &storage.pairs[1-storage.committed];
	if !testing.expect_value(t, output.count, 1) || !testing.expect_value(t, output.values.memory[0].region_count, 3)
	{
		return;
	}
	next := &output.values.memory[0];
	current := storage.regions[1-storage.committed].memory[next.region_start:next.region_start+next.region_count];
	kept: int;
	for &region in current
	{
		if region.constraint == survivor
		{
			testing.expect_value(t, region.phases[0], sim.Restitution_Impact_Phase.Spent);
			testing.expect_value(t, region.approach[0], f32(-3));
			kept += 1;
		}
		else
		{
			testing.expect_value(t, region.phases[0], sim.Restitution_Impact_Phase.Armed);
		}
	}
	testing.expect_value(t, kept, 1);
	if !testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok) ||
		!testing.expect_value(t, restitution_test_sleep_contacts(t, &scene, 3), physics.Status.Ok)
	{
		return;
	}
	calls: int = state.calls;
	if !testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, state.calls, calls);
	output = &storage.pairs[1-storage.committed];
	if !testing.expect_value(t, output.count, 1) || !testing.expect_value(t, output.values.memory[0].region_count, 3)
	{
		return;
	}
	sleeping := &output.values.memory[0];
	for prior, ordinal in current
	{
		testing.expect_value(t, storage.regions[1-storage.committed].memory[sleeping.region_start+ordinal], prior);
	}
	if !testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_awaken(&scene.world, scene.body), physics.Status.Ok) ||
		!testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, state.calls, calls+1);
	output = &storage.pairs[1-storage.committed];
	if !testing.expect_value(t, output.count, 1) || !testing.expect_value(t, output.values.memory[0].region_count, 3)
	{
		return;
	}
	woken := &output.values.memory[0];
	kept = 0;
	for &region in storage.regions[1-storage.committed].memory[woken.region_start:woken.region_start+woken.region_count]
	{
		if region.constraint == survivor
		{
			testing.expect_value(t, region.phases[0], sim.Restitution_Impact_Phase.Spent);
			kept += 1;
		}
	}
	testing.expect_value(t, kept, 1);
	testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok);
}

@(test)
restitution_pair_preparation_commit_failure_and_feature_identity :: proc (t: ^testing.T)
{
	scene: Restitution_Test_Scene;
	if !testing.expect_value(t, restitution_test_scene(&scene), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&scene.world);
	// obtain actual accepted solid contacts. storage does not yet activate solve response
	if !testing.expect_value(t, physics.world_step(&scene.world, 1.0/60), physics.Status.Ok)
	{
		return;
	}
	state: Restitution_Test_Combine_Context;
	configuration: sim.Restitution_Configuration = sim.restitution_configuration_default();
	configuration.fallback = {0.5, 1};
	configuration.combine = restitution_test_combine;
	configuration.user_context = &state;
	if !testing.expect_value(t, sim.restitution_storage_initialize(scene.simulation, configuration, {}, .Legacy), physics.Status.Ok)
	{
		return;
	}
	storage: ^sim.Restitution_Storage = scene.simulation.restitution;
	state.storage = storage;
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok);
	testing.expect_value(t, state.reentry, physics.Status.Invalid_Argument);
	testing.expect_value(t, scene.simulation.state, sim.Simulation_State.Ready);
	pending: ^collections.Quick_Dictionary(sim.Collidable_Pair, sim.Restitution_Pair_State) = &storage.pairs[1-storage.committed];
	if !testing.expect_value(t, pending.count, 1)
	{
		return;
	}
	testing.expect_value(t, pending.values.memory[0].contact_count, u8(4));
	pending.values.memory[0].phases[0] = .Spent;
	testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok);
	committed: u8 = storage.committed;
	value: sim.Restitution_Pair_State = storage.pairs[committed].values.memory[0];
	state.mode = .Invalid;
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Invalid_Argument);
	testing.expect_value(t, storage.committed, committed);
	testing.expect_value(t, storage.pairs[committed].values.memory[0], value);
	state.mode = .Valid;
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok);
	testing.expect_value(t, storage.pairs[1-committed].values.memory[0].phases[0], sim.Restitution_Impact_Phase.Spent);
	storage.pairs[1-committed].values.memory[0].phases[0] = .Armed;
	testing.expect_value(t, sim.restitution_storage_complete(storage, .Capacity_Missing), physics.Status.Ok);
	testing.expect_value(t, storage.committed, committed);
	testing.expect_value(t, storage.pairs[committed].values.memory[0], value);
	// feature ordering is not a contact identity. rebuild from a reordered cache
	cache: ^sim.Constraint_Cache = &scene.simulation.narrow_phase.pair_cache.mapping.values.memory[0];
	cache.feature_ids[0], cache.feature_ids[3] = cache.feature_ids[3], cache.feature_ids[0];
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok);
	testing.expect_value(t, storage.pairs[1-committed].values.memory[0].phases[3], sim.Restitution_Impact_Phase.Spent);
	testing.expect_value(t, storage.pairs[1-committed].values.memory[0].phases[0], sim.Restitution_Impact_Phase.Armed);
	testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok);
	committed = storage.committed;
	// a settings edit invalidates incident impact state, not unrelated world data
	testing.expect_value(t, sim.restitution_storage_set(storage, scene.body_reference, {0.8, 1}), physics.Status.Ok);
	testing.expect_value(t, storage.pairs[committed].count, 0);
	for workers in ([2]i32{1, 8})
	{
		restitution_test_regional_history(t, workers);
	}
}

@(test)
restitution_storage_all_owned_failure_and_allocation_free_prepare :: proc (t: ^testing.T)
{
	// refuse each construction allocation persistently, including cleanup
	failures: int = 0;
	completed: sim.Reference_State = .Missing;
	for offset in 1 ..= 48
	{
		tracker: allocation_test_tracker;
		world: physics.World;
		description: physics.World_Description = small_world_description();
		description.allocator = allocation_test_allocator(&tracker);
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		simulation_value: ^sim.Simulation;
		simulation_value, _ = physics.world_borrow_simulation(&world);
		tracker.fail_from = tracker.requests + offset;
		status: physics.Status = sim.restitution_storage_initialize(simulation_value, sim.restitution_configuration_default(), description.allocator, .All_Owned);
		if status == .Ok
		{
			storage: ^sim.Restitution_Storage = simulation_value.restitution;
			tracker.fail_from = tracker.requests + 1;
			requests: int = tracker.requests;
			for _ in 0 ..< 8
			{
				testing.expect_value(t, sim.restitution_storage_reserve(storage, 1, 1), physics.Status.Ok);
				testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok);
				testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok);
			}
			testing.expect_value(t, tracker.requests, requests);
			testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
			allocation_test_empty(t, &tracker);
			completed = .Present;
			break;
		}
		failures += 1;
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, simulation_value.restitution, (^sim.Restitution_Storage)(nil));
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		allocation_test_empty(t, &tracker);
	}
	testing.expect(t, failures > 0);
	testing.expect_value(t, completed, sim.Reference_State.Present);
}

@(test)
restitution_history_survives_sleep_and_resets_on_clear :: proc (t: ^testing.T)
{
	scene: Restitution_Test_Scene;
	if !testing.expect_value(t, restitution_test_scene(&scene), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&scene.world);
	testing.expect_value(t, physics.world_step(&scene.world, 1.0/60), physics.Status.Ok);
	state: Restitution_Test_Combine_Context;
	configuration: sim.Restitution_Configuration = sim.restitution_configuration_default();
	configuration.fallback = {0.5, 1};
	configuration.combine = restitution_test_combine;
	configuration.user_context = &state;
	if !testing.expect_value(t, sim.restitution_storage_initialize(scene.simulation, configuration, {}, .Legacy), physics.Status.Ok)
	{
		return;
	}
	storage: ^sim.Restitution_Storage = scene.simulation.restitution;
	state.storage = storage;
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok);
	storage.pairs[1-storage.committed].values.memory[0].phases[0] = .Spent;
	testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok);
	expected: sim.Restitution_Pair_State = storage.pairs[storage.committed].values.memory[0];
	// the explicit sleep operation preserves a connected contact island
	testing.expect_value(t, restitution_test_sleep_contacts(t, &scene, 1), physics.Status.Ok);
	calls: int = state.calls;
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok);
	testing.expect_value(t, state.calls, calls);
	testing.expect_value(t, storage.pairs[1-storage.committed].count, 1);
	testing.expect_value(t, storage.pairs[1-storage.committed].values.memory[0], expected);
	testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok);
	testing.expect_value(t, physics.body_awaken(&scene.world, scene.body), physics.Status.Ok);
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok);
	testing.expect_value(t, storage.pairs[1-storage.committed].values.memory[0].phases[0], sim.Restitution_Impact_Phase.Spent);
	testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok);
	testing.expect_value(t, sim.restitution_storage_set(storage, scene.static_reference, {0.8, 1}), physics.Status.Ok);
	testing.expect_value(t, physics.world_clear(&scene.world), physics.Status.Ok);
	testing.expect_value(t, storage.settings.count, 0);
	testing.expect_value(t, storage.pairs[0].count, 0);
	testing.expect_value(t, storage.pairs[1].count, 0);
	testing.expect_value(t, storage.state, sim.Restitution_Preparation_State.Idle);
	testing.expect_value(t, scene.simulation.restitution, storage);
}

@(test)
restitution_capacity_failure_keeps_committed_history :: proc (t: ^testing.T)
{
	scene: Restitution_Test_Scene;
	if !testing.expect_value(t, restitution_test_scene(&scene), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&scene.world);
	testing.expect_value(t, physics.world_step(&scene.world, 1.0/60), physics.Status.Ok);
	configuration: sim.Restitution_Configuration = sim.restitution_configuration_default();
	configuration.pair_capacity = 1;
	configuration.fallback = {0.5, 1};
	if !testing.expect_value(t, sim.restitution_storage_initialize(scene.simulation, configuration, {}, .Legacy), physics.Status.Ok)
	{
		return;
	}
	storage: ^sim.Restitution_Storage = scene.simulation.restitution;
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok);
	testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok);
	committed: u8 = storage.committed;
	expected: sim.Restitution_Pair_State = storage.pairs[committed].values.memory[0];
	// add one more independent accepted pair than the actual rounded table holds
	inertia: physics.Body_Inertia;
	inertia, _ = physics.shape_inertia(physics.box(2, 2, 2), 1);
	count: int = int(storage.pairs[1-committed].keys.length);
	for index in 1 ..= count
	{
		status: physics.Status;
		_, status = physics.static_add(&scene.world, physics.static_body(scene.shape, physics.pose({f32(index)*6, 0, 0})), .None);
		testing.expect_value(t, status, physics.Status.Ok);
		_, status = physics.body_add(&scene.world, physics.body_dynamic(scene.shape, inertia,
				physics.pose({f32(index)*6, 1.9, 0}), {}, physics.body_activity(-1, 255)));
		testing.expect_value(t, status, physics.Status.Ok);
	}
	// preparation now belongs to world solving. failure publishes no new history
	testing.expect_value(t, physics.world_step(&scene.world, 1.0/60), physics.Status.Capacity_Missing);
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Capacity_Missing);
	testing.expect_value(t, storage.committed, committed);
	testing.expect_value(t, storage.pairs[committed].values.memory[0], expected);
	testing.expect_value(t, storage.pairs[1-committed].count, 0);
	testing.expect_value(t, storage.state, sim.Restitution_Preparation_State.Idle);
	testing.expect_value(t, sim.restitution_storage_reserve(storage, 16, i32(count+1)), physics.Status.Ok);
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok);
	testing.expect_value(t, storage.pairs[1-committed].count, count+1);
	testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok);
}

@(test)
restitution_failed_reserve_preserves_owned_settings :: proc (t: ^testing.T)
{
	tracker: allocation_test_tracker;
	world: physics.World;
	description: physics.World_Description = small_world_description();
	description.allocator = allocation_test_allocator(&tracker);
	if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
	{
		return;
	}
	simulation_value: ^sim.Simulation;
	simulation_value, _ = physics.world_borrow_simulation(&world);
	inertia: physics.Body_Inertia = {inverse_mass=1, inverse_inertia_tensor={xx=1, yy=1, zz=1}};
	body: physics.Body_Handle;
	status: physics.Status;
	body, status = physics.body_add(&world, physics.body_shapeless(inertia, physics.pose()));
	testing.expect_value(t, status, physics.Status.Ok);
	reference: sim.Collidable_Reference;
	reference, _ = sim.collidable_reference_body(.Dynamic, body);
	testing.expect_value(t, sim.restitution_storage_initialize(simulation_value, sim.restitution_configuration_default(), description.allocator, .All_Owned), physics.Status.Ok);
	storage: ^sim.Restitution_Storage = simulation_value.restitution;
	testing.expect_value(t, sim.restitution_storage_set(storage, reference, {0.6, 2}), physics.Status.Ok);
	tracker.fail_from = tracker.requests + 1;
	testing.expect_value(t, sim.restitution_storage_reserve(storage, 32768, 32768), physics.Status.Capacity_Missing);
	testing.expect_value(t, storage.settings.count, 1);
	testing.expect_value(t, sim.restitution_storage_lookup(storage, reference), sim.Restitution_Settings{0.6, 2});
	testing.expect_value(t, sim.restitution_storage_set(storage, reference, {0.7, 2}), physics.Status.Ok);
	testing.expect_value(t, sim.restitution_storage_prepare(storage), physics.Status.Ok);
	testing.expect_value(t, sim.restitution_storage_complete(storage, .Ok), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	allocation_test_empty(t, &tracker);
}

@(test)
restitution_world_impacts_use_integrated_velocity_before_warmstart :: proc (t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		for iterations in ([2]i32{1, 4})
		{
			for coefficient in ([3]f32{0.25, 0.5, 1})
			{
				world: physics.World;
				description: physics.World_Description = small_world_description();
				description.gravity = {0, -6, 0};
				description.damping = {};
				description.solve.velocity_iterations = iterations;
				description.threading.worker_count = workers;
				if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
				{
					return;
				}
				simulation_value, _ := physics.world_borrow_simulation(&world);
				shape, _ := physics.shape_add(&world, physics.sphere(1));
				inertia, _ := physics.shape_inertia(physics.sphere(1), 1);
				bodies: [17]physics.Body_Handle;
				for &body, index in bodies
				{
					_, status := physics.static_add(&world, physics.static_body(shape, physics.pose({f32(index)*5, 0, 0})), .None);
					testing.expect_value(t, status, physics.Status.Ok);
					body, status = physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({f32(index)*5, 2, 0}),
							physics.velocity({0, -10, 0}), physics.body_activity(-1, 255)));
					testing.expect_value(t, status, physics.Status.Ok);
				}
				configuration: sim.Restitution_Configuration = sim.restitution_configuration_default();
				configuration.fallback = {coefficient, 1};
				if !testing.expect_value(t, sim.restitution_storage_initialize(simulation_value, configuration, {}, .Legacy), physics.Status.Ok)
				{
					_ = physics.world_destroy(&world);
					return;
				}
				if testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok)
				{
					for body in bodies
					{
						state, status := physics.body_get(&world, body);
						testing.expect_value(t, status, physics.Status.Ok);
						testing.expect(t, abs(state.velocity.linear.y-coefficient*10.1) < 0.0002);
					}
					history := &simulation_value.restitution.pairs[simulation_value.restitution.committed];
					testing.expect_value(t, history.count, len(bodies));
					for value in history.values.memory[:history.count]
					{
						testing.expect_value(t, value.phases[0], sim.Restitution_Impact_Phase.Spent);
					}
				}
				testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
			}
		}
	}
}

Restitution_Test_Integration :: extension_fixtures.Counted_Gravity;
restitution_test_integrator_initialize :: extension_fixtures.counted_gravity_initialize;
restitution_test_integrator_prepare :: extension_fixtures.counted_gravity_prepare;
restitution_test_integrator_dispose :: extension_fixtures.counted_gravity_dispose;
restitution_test_integrator_velocity :: extension_fixtures.counted_gravity_velocity;

@(test)
restitution_fallback_integrates_joint_owned_bodies_once_per_substep :: proc (t: ^testing.T)
{
	for workers in ([3]i32{1, 2, 4})
	{
		for iterations in ([2]i32{1, 4})
		{
			for substeps in ([2]i32{1, 3})
			{
				state: Restitution_Test_Integration = {gravity=-6};
				description := small_world_description();
				description.threading.worker_count = workers;
				description.solve = {velocity_iterations=iterations, substeps=substeps, fallback_batch_threshold=1};
				description.pose_callbacks = {
					initialize=restitution_test_integrator_initialize,
					prepare_for_integration=restitution_test_integrator_prepare,
					integrate_velocity=restitution_test_integrator_velocity,
					dispose=restitution_test_integrator_dispose, user_context=&state,
				};
				world: physics.World;
				if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
				{
					return;
				}
				simulation_value, _ := physics.world_borrow_simulation(&world);
				shape, _ := physics.shape_add(&world, physics.sphere(1));
				inertia, _ := physics.shape_inertia(physics.sphere(1), 1);
				type_id, registration_status := register_velocity_target_constraint(t, &world);
				if registration_status != .Ok
				{
					_ = physics.world_destroy(&world);
					return;
				}
				bodies: [17]physics.Body_Handle;
				for &body, index in bodies
				{
					_, status := physics.static_add(&world, physics.static_body(shape, physics.pose({f32(index)*5, 0, 0})), .None);
					testing.expect_value(t, status, physics.Status.Ok);
					body, status = physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({f32(index)*5, 2, 0}),
							physics.velocity({0, -10, 0}), physics.body_activity(-1, 255)));
					testing.expect_value(t, status, physics.Status.Ok);
					for _ in 0 ..< 3
					{
						target: Velocity_Target_Constraint;
						_, status = physics.custom_constraint_add_typed(&world, bodies[index:index+1], type_id, &target);
						testing.expect_value(t, status, physics.Status.Ok);
					}
				}
				configuration := sim.restitution_configuration_default();
				configuration.fallback = {0.5, 1};
				testing.expect_value(t, sim.restitution_storage_initialize(simulation_value, configuration, {}, .Legacy), physics.Status.Ok);
				testing.expect_value(t, physics.world_stage_predict_bounds(&world, 1.0/60), physics.Status.Ok);
				testing.expect_value(t, physics.world_stage_collision_detection(&world, 1.0/60), physics.Status.Ok);
				state.counts = {};
				if testing.expect_value(t, physics.world_stage_solve(&world, 1.0/60), physics.Status.Ok)
				{
					for body, index in bodies
					{
						actual, status := physics.body_get(&world, body);
						testing.expect_value(t, status, physics.Status.Ok);
						expected: f32 = 0.5*(10+0.1/f32(substeps))-0.1*f32(substeps-1)/f32(substeps);
						testing.expect(t, abs(actual.velocity.linear.y-expected) < 0.0003);
						testing.expect_value(t, state.counts[index], substeps);
					}
					testing.expect_value(t, simulation_value.restitution.state, sim.Restitution_Preparation_State.Idle);
					testing.expect(t, simulation_value.solver.active_set.batch_count > simulation_value.solver.fallback_batch_index);
				}
				testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
			}
		}
	}
}

Restitution_Test_Manifold :: struct
{
	policy: physics.Default_Narrow_Policy,
	count: i32,
	kind: sim.Manifold_Kind,
}

restitution_test_manifold :: proc "contextless" (
	user_context: rawptr, worker_index: int, a, b: sim.Collidable_Reference,
	manifold: ^sim.Manifold_Result, material: ^sim.Contact_Material_Properties,
) -> sim.Collision_Testing_State
{
	settings: ^Restitution_Test_Manifold = (^Restitution_Test_Manifold)(user_context);
	contact: sim.Convex_Contact = manifold.convex.contacts[0];
	normal: math.Vector3 = manifold.convex.normal;
	offset_b: math.Vector3 = manifold.convex.offset_b;
	material^ = settings.policy.material;
	manifold.kind = settings.kind;
	if settings.kind == .Convex
	{
		manifold.convex.count = settings.count;
		for i in 0 ..< int(settings.count)
		{
			manifold.convex.contacts[i] = contact;
			manifold.convex.contacts[i].feature_id = i32(10+i);
		}
	}
	else
	{
		manifold.nonconvex = {offset_b=offset_b, count=settings.count};
		for i in 0 ..< int(settings.count)
		{
			manifold.nonconvex.contacts[i] = {offset=contact.offset, normal=normal, depth=contact.depth, feature_id=i32(10+i)};
		}
	}
	return .Allow;
}

restitution_test_native_region_bounce :: proc (t: ^testing.T, workers: i32)
{
	scene: Restitution_Test_Scene;
	policy := physics.default_narrow_policy();
	policy.material.friction_coefficient = 0;
	if !testing.expect_value(t, restitution_test_scene(&scene, workers, physics.narrow_policy_default(&policy)), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&scene.world);
	block, block_status := physics.shape_add(&scene.world, physics.box(1, 1, 1));
	if !testing.expect_value(t, block_status, physics.Status.Ok)
	{
		return;
	}
	// two separated supports touch perpendicular faces of the dynamic box
	children := [2]physics.Compound_Child{
		physics.compound_child(block, physics.pose({0.25, -1.49, 0})),
		physics.compound_child(block, physics.pose({-1.49, 0.25, 0})),
	};
	compound, compound_status := physics.shape_import_compound(&scene.world, children[:]);
	if !testing.expect_value(t, compound_status, physics.Status.Ok) ||
		!testing.expect_value(t, physics.static_set_shape(&scene.world, scene.ground, compound), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_pose(&scene.world, scene.body, physics.pose()), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_inertia(&scene.world, scene.body, {inverse_mass=1}), physics.Status.Ok) ||
		!testing.expect_value(t, physics.world_stage_predict_bounds(&scene.world, 1.0 / 60), physics.Status.Ok) ||
		!testing.expect_value(t, physics.world_stage_collision_detection(&scene.world, 1.0 / 60), physics.Status.Ok)
	{
		return;
	}
	cache := &scene.simulation.narrow_phase.pair_cache;
	if !testing.expect_value(t, cache.mapping.count, 1)
	{
		return;
	}
	primary := cache.mapping.values.memory[0].constraint_handle;
	regions: [2]physics.Solver_Contact_Data = contact_region_fixture_read(t, &scene.world, scene.body);
	if testing.failed(t)
	{
		return;
	}
	resting, impact := regions[0], regions[1];
	if resting.constraint != primary
	{
		resting, impact = impact, resting;
	}
	normal := impact.contacts[0].normal;
	if !testing.expect_value(t, resting.constraint, primary) ||
		!testing.expect_value(t, math.vector3_dot(resting.contacts[0].normal, normal), f32(0))
	{
		return;
	}
	configuration := physics.restitution_configuration_default();
	configuration.fallback = {coefficient=0.5, threshold=1};
	if !testing.expect_value(t, physics.world_enable_restitution(&scene.world, configuration), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&scene.world, scene.body, physics.velocity(math.vector3_scale(normal, -10))), physics.Status.Ok) ||
		!testing.expect_value(t, physics.world_step(&scene.world, 1.0 / 60), physics.Status.Ok)
	{
		return;
	}
	state, state_status := physics.body_get(&scene.world, scene.body);
	testing.expect_value(t, state_status, physics.Status.Ok);
	testing.expect(t, abs(math.vector3_dot(state.velocity.linear, normal) - 5) < 0.0003);
	solved, solved_status := physics.solver_contact_data(&scene.world, impact.constraint);
	testing.expect_value(t, solved_status, physics.Status.Ok);
	normal_impulse: f32;
	for point in solved.contacts[:solved.contact_count]
	{
		normal_impulse += point.normal_impulse;
	}
	testing.expect(t, abs(normal_impulse - 15) < 0.0003);
	storage := scene.simulation.restitution;
	table := &storage.pairs[storage.committed];
	if !testing.expect_value(t, table.count, 1)
	{
		return;
	}
	root := &table.values.memory[0];
	if !testing.expect_value(t, root.constraint, primary) || !testing.expect_value(t, root.region_count, 2)
	{
		return;
	}
	for &region, ordinal in storage.regions[storage.committed].memory[root.region_start:root.region_start+root.region_count]
	{
		testing.expect_value(t, region.constraint, primary if ordinal == 0 else impact.constraint);
		for index in 0 ..< int(region.contact_count)
		{
			expected := sim.Restitution_Impact_Phase.Armed if ordinal == 0 else sim.Restitution_Impact_Phase.Spent;
			testing.expect_value(t, region.phases[index], expected);
			testing.expect_value(t, region.approach[index], f32(0));
		}
	}
}

@(test)
restitution_world_covers_all_contact_families_and_moving_kinematics :: proc (t: ^testing.T)
{
	for kind in ([2]sim.Manifold_Kind{.Convex, .Nonconvex})
	{
		for count in 1 ..= 4
		{
			if kind == .Nonconvex && count == 1
			{
				continue;
			}
			for body_count in 1 ..= 2
			{
				for iterations in ([2]i32{1, 4})
				{
					policy: Restitution_Test_Manifold = {policy=physics.default_narrow_policy(), count=i32(count), kind=kind};
					policy.policy.material.friction_coefficient = 0;
					description := small_world_description();
					description.gravity = {};
					description.damping = {};
					description.solve.velocity_iterations = iterations;
					description.narrow_callbacks = physics.narrow_policy_default(&policy.policy);
					description.narrow_callbacks.configure = restitution_test_manifold;
					world: physics.World;
					if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
					{
						return;
					}
					simulation_value, _ := physics.world_borrow_simulation(&world);
					shape, _ := physics.shape_add(&world, physics.sphere(1));
					inertia, _ := physics.shape_inertia(physics.sphere(1), 1);
					if body_count == 1
					{
						_, status := physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
						testing.expect_value(t, status, physics.Status.Ok);
					}
					else
					{
						_, status := physics.body_add(&world, physics.body_kinematic(shape, physics.pose(), physics.velocity({0, 2, 0}), physics.body_activity(-1, 255)));
						testing.expect_value(t, status, physics.Status.Ok);
					}
					body, status := physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({0, 2, 0}), physics.velocity({0, -10, 0}), physics.body_activity(-1, 255)));
					testing.expect_value(t, status, physics.Status.Ok);
					configuration := sim.restitution_configuration_default();
					configuration.fallback = {0.5, 0};
					testing.expect_value(t, sim.restitution_storage_initialize(simulation_value, configuration, {}, .Legacy), physics.Status.Ok);
					if testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok)
					{
						actual, result := physics.body_get(&world, body);
						testing.expect_value(t, result, physics.Status.Ok);
						expected: f32 = 5;
						if body_count == 2
						{
							expected = 8;
						}
						testing.expect(t, abs(actual.velocity.linear.y-expected) < 0.0003);
						history := &simulation_value.restitution.pairs[simulation_value.restitution.committed];
						if testing.expect_value(t, history.count, 1)
						{
							location := simulation_value.solver.handle_to_constraint.memory[history.values.memory[0].constraint.value];
							expected_type := sim.contact_constraint_type_id(body_count, count, sim.Contact_Constraint_Kind(kind));
							testing.expect_value(t, location.type_id, expected_type);
						}
					}
					testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
				}
			}
		}
	}
	for workers in ([2]i32{1, 8})
	{
		restitution_test_native_region_bounce(t, workers);
	}
}

Restitution_Test_Step_Mode :: enum u8
{
	Success, Fail_After_Solve, Twice
}

Restitution_Test_Step :: struct
{
	mode: Restitution_Test_Step_Mode,
	committed_before: u8,
	premature_commits: int,
}

restitution_test_custom_step :: proc "contextless" (
	raw: rawptr, simulation_value: ^sim.Simulation, dt: f32, dispatcher: ^threading.Thread_Dispatcher_Boundary,
) -> sim.Physics_Status
{
	context = runtime.default_context();
	state: ^Restitution_Test_Step = (^Restitution_Test_Step)(raw);
	status := sim.simulation_predict_bounding_boxes(simulation_value, dt, dispatcher);
	if status == .Ok
	{
		status = sim.simulation_collision_detection(simulation_value, dt, dispatcher);
	}
	if status == .Ok
	{
		status = sim.simulation_solve(simulation_value, dt, dispatcher);
	}
	if status != .Ok
	{
		return status;
	}
	if simulation_value.restitution.committed != state.committed_before
	{
		state.premature_commits += 1;
	}
	if state.mode == .Fail_After_Solve
	{
		return .Invalid_Argument;
	}
	if state.mode == .Twice
	{
		status = sim.simulation_solve(simulation_value, dt, dispatcher);
		if status != .Ok
		{
			return status;
		}
		if simulation_value.restitution.committed != state.committed_before
		{
			state.premature_commits += 1;
		}
	}
	simulation_value.step_index += 1;
	return .Ok;
}

@(test)
restitution_public_controls_custom_steps_and_success_only_history :: proc (t: ^testing.T)
{
	state: Restitution_Test_Step = {mode=.Fail_After_Solve};
	description := small_world_description();
	description.gravity = {};
	description.damping = {};
	description.timestepper = {step=restitution_test_custom_step, user_context=&state};
	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);
	simulation_value, _ := physics.world_borrow_simulation(&world);
	shape, _ := physics.shape_add(&world, physics.sphere(1));
	inertia, _ := physics.shape_inertia(physics.sphere(1), 1);
	_, status := physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	body, body_status := physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({0, 2, 0}), physics.velocity({0, -10, 0}), physics.body_activity(-1, 255)));
	testing.expect_value(t, body_status, physics.Status.Ok);
	reference, _ := sim.collidable_reference_body(.Dynamic, body);
	configuration := physics.restitution_configuration_default();
	configuration.fallback = {0.5, 1};
	testing.expect_value(t, physics.world_enable_restitution(&world, configuration), physics.Status.Ok);
	configuration.fallback = {1, 0};
	value, read_status := physics.restitution_get(&world, reference);
	testing.expect_value(t, read_status, physics.Status.Ok);
	testing.expect_value(t, value, physics.Restitution_Settings{0.5, 1});
	testing.expect_value(t, physics.restitution_set(&world, reference, {1, 2}), physics.Status.Ok);
	testing.expect_value(t, physics.restitution_remove(&world, reference), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Invalid_Argument);
	testing.expect_value(t, simulation_value.step_index, u64(0));
	testing.expect_value(t, simulation_value.restitution.committed, state.committed_before);
	testing.expect_value(t, simulation_value.restitution.pairs[state.committed_before].count, 0);
	testing.expect_value(t, simulation_value.restitution.state, sim.Restitution_Preparation_State.Idle);
	// physics already ran. failed publication does not promise a velocity rollback
	actual, _ := physics.body_get(&world, body);
	testing.expect(t, abs(actual.velocity.linear.y-5) < 0.0001);
	testing.expect_value(t, physics.body_set_pose(&world, body, physics.pose({0, 2, 0})), physics.Status.Ok);
	testing.expect_value(t, physics.body_set_velocity(&world, body, physics.velocity({0, -10, 0})), physics.Status.Ok);
	state.mode = .Twice;
	testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok);
	testing.expect_value(t, state.premature_commits, 0);
	testing.expect_value(t, simulation_value.step_index, u64(1));
	testing.expect_value(t, simulation_value.restitution.pairs[simulation_value.restitution.committed].count, 1);
	actual, _ = physics.body_get(&world, body);
	testing.expect(t, abs(actual.velocity.linear.y-5) < 0.0002);
	testing.expect_value(t, physics.world_disable_restitution(&world), physics.Status.Ok);
}

@(test)
restitution_zero_selection_and_triggers_keep_ordinary_response :: proc (t: ^testing.T)
{
	for trigger_mode in 0 ..< 2
	{
		world: physics.World;
		description := small_world_description();
		description.gravity = {};
		description.damping = {};
		if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
		{
			return;
		}
		simulation_value, _ := physics.world_borrow_simulation(&world);
		shape, _ := physics.shape_add(&world, physics.sphere(1));
		inertia, _ := physics.shape_inertia(physics.sphere(1), 1);
		ground, _ := physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
		body, _ := physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({0, 1.9, 0}), physics.velocity({0, -10, 0}), physics.body_activity(-1, 255)));
		configuration := physics.restitution_configuration_default();
		if trigger_mode == 1
		{
			configuration.fallback = {1, 0};
			testing.expect_value(t, physics.world_enable_triggers(&world), physics.Status.Ok);
			reference, _ := sim.collidable_reference_static(ground);
			testing.expect_value(t, physics.trigger_set(&world, reference), physics.Status.Ok);
		}
		testing.expect_value(t, physics.world_enable_restitution(&world, configuration), physics.Status.Ok);
		testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok);
		testing.expect_value(t, simulation_value.restitution.targets.length, 0);
		testing.expect_value(t, simulation_value.restitution.blocks.length, 0);
		if trigger_mode == 1
		{
			actual, _ := physics.body_get(&world, body);
			testing.expect_value(t, actual.velocity.linear.y, f32(-10));
			events: [1]physics.Trigger_Event;
			count, _, status := physics.trigger_events_drain(&world, events[:]);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, count, 1);
		}
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	}
}

@(test)
restitution_owned_warm_steps_and_failure_cleanup :: proc (t: ^testing.T)
{
	tracker: allocation_test_tracker;
	world: physics.World;
	description := small_world_description();
	description.gravity = {};
	description.damping = {};
	description.threading.worker_count = 2;
	description.allocator = allocation_test_allocator(&tracker);
	if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
	{
		return;
	}
	simulation_value, _ := physics.world_borrow_simulation(&world);
	shape, _ := physics.shape_add(&world, physics.sphere(1));
	inertia, _ := physics.shape_inertia(physics.sphere(1), 1);
	_, status := physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
	testing.expect_value(t, status, physics.Status.Ok);
	_, status = physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({0, 2, 0}), physics.velocity({0, -10, 0}), physics.body_activity(-1, 255)));
	testing.expect_value(t, status, physics.Status.Ok);
	configuration := physics.restitution_configuration_default();
	configuration.fallback = {0.5, 1};
	testing.expect_value(t, physics.world_enable_restitution(&world, configuration), physics.Status.Ok);
	testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok);
	testing.expect(t, simulation_value.restitution.targets.length > 0);
	requests := tracker.requests;
	tracker.fail_from = requests+1;
	for _ in 0 ..< 32
	{
		testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok);
	}
	testing.expect_value(t, tracker.requests, requests);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	allocation_test_empty(t, &tracker);
}

@(test)
restitution_parallel_responsibility_rebuild_preserves_target_ranges :: proc (t: ^testing.T)
{
	N :: 4097;
	for workers in ([2]i32{2, 4})
	{
		description := small_world_description();
		description.gravity = {0, -6, 0};
		description.damping = {};
		description.threading.worker_count = workers;
		description.capacity.bodies = N;
		description.capacity.statics = N;
		description.capacity.constraints = N*3;
		description.capacity.pairs = N;
		description.capacity.broad_phase_candidates = N*2;
		world: physics.World;
		if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
		{
			return;
		}
		simulation_value, _ := physics.world_borrow_simulation(&world);
		type_id, registration_status := register_velocity_target_constraint(t, &world);
		if registration_status != .Ok
		{
			_ = physics.world_destroy(&world);
			return;
		}
		shape, _ := physics.shape_add(&world, physics.sphere(1));
		inertia, _ := physics.shape_inertia(physics.sphere(1), 1);
		bodies: [N]physics.Body_Handle;
		for &body, index in bodies
		{
			_, status := physics.static_add(&world, physics.static_body(shape, physics.pose({f32(index)*5, 0, 0})), .None);
			testing.expect_value(t, status, physics.Status.Ok);
			body, status = physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({f32(index)*5, 2, 0}), physics.velocity({0, -10, 0}), physics.body_activity(-1, 255)));
			testing.expect_value(t, status, physics.Status.Ok);
			for _ in 0 ..< 2
			{
				target: Velocity_Target_Constraint;
				_, status = physics.custom_constraint_add_typed(&world, bodies[index:index+1], type_id, &target);
				testing.expect_value(t, status, physics.Status.Ok);
			}
		}
		configuration := physics.restitution_configuration_default();
		configuration.pair_capacity = N;
		configuration.fallback = {0.5, 1};
		testing.expect_value(t, physics.world_enable_restitution(&world, configuration), physics.Status.Ok);
		if testing.expect_value(t, physics.world_step(&world, 1.0/60), physics.Status.Ok)
		{
			threshold := sim.SOLVER_INTEGRATION_PARALLEL_BASE_THRESHOLD+int(workers)*sim.SOLVER_INTEGRATION_PARALLEL_PER_WORKER_THRESHOLD;
			testing.expect(t, sim.solver_integration_parallel_constraint_count(&simulation_value.solver) > threshold);
			for body in bodies
			{
				actual, status := physics.body_get(&world, body);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect(t, abs(actual.velocity.linear.y-5.05) < 0.0003);
			}
		}
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	}
}

@(test)
restitution_two_dynamic_masses_preserve_momentum_in_both_pair_orders :: proc (t: ^testing.T)
{
	for reverse in 0 ..< 2
	{
		for coefficient in ([2]f32{0.5, 1})
		{
			world: physics.World;
			description := small_world_description();
			description.gravity={};
			description.damping={};
			description.threading.worker_count=2;
			testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok);
			shape, _ := physics.shape_add(&world, physics.sphere(1));
			first_inertia, _ := physics.shape_inertia(physics.sphere(1), 1);
			second_inertia, _ := physics.shape_inertia(physics.sphere(1), 2);
			a, b:physics.Body_Handle;
			for index in 0 ..< 2
			{
				if index == reverse
				{
					a, _=physics.body_add(&world, physics.body_dynamic(shape, first_inertia, physics.pose({0, 2, 0}), physics.velocity({0, -10, 0}), physics.body_activity(-1, 255)));
				}
				else
				{
					b, _=physics.body_add(&world, physics.body_dynamic(shape, second_inertia, physics.pose(), {}, physics.body_activity(-1, 255)));
				}
			}
			config:=physics.restitution_configuration_default();
			config.fallback={coefficient, 1};
			testing.expect_value(t, physics.world_enable_restitution(&world, config), physics.Status.Ok);
			if testing.expect_value(t, physics.world_step(&world, 1.0/64), physics.Status.Ok)
			{
				first, _:=physics.body_get(&world, a);
				second, _:=physics.body_get(&world, b);
				testing.expect(t, abs(first.velocity.linear.y-(-10*(1-2*coefficient)/3))<0.0003);
				testing.expect(t, abs(second.velocity.linear.y-(-10*(1+coefficient)/3))<0.0003);
				testing.expect(t, abs(first.velocity.linear.y+2*second.velocity.linear.y+10)<0.0003);
			}
			testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		}
	}
}

@(test)
restitution_zero_coefficient_is_identical_to_unselected_response :: proc (t: ^testing.T)
{
	worlds:[2]physics.World;
	bodies:[2]physics.Body_Handle;
	for &world, index in worlds
	{
		description:=small_world_description();
		description.gravity={0, -6, 0};
		description.damping={};
		testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok);
		shape, _:=physics.shape_add(&world, physics.sphere(1));
		inertia, _:=physics.shape_inertia(physics.sphere(1), 1);
		_, _=physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
		bodies[index], _=physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({0, 2, 0}), physics.velocity({0, -10, 0}), physics.body_activity(-1, 255)));
		if index==1
		{
			testing.expect_value(t, physics.world_enable_restitution(&world), physics.Status.Ok);
		}
	}
	for _ in 0 ..< 24
	{
		for &world in worlds
		{
			testing.expect_value(t, physics.world_step(&world, 1.0/64), physics.Status.Ok);
		}
		a, _:=physics.body_get(&worlds[0], bodies[0]);
		b, _:=physics.body_get(&worlds[1], bodies[1]);
		testing.expect_value(t, a.pose, b.pose);
		testing.expect_value(t, a.velocity, b.velocity);
	}
	simulation_value, _:=physics.world_borrow_simulation(&worlds[1]);
	testing.expect(t, simulation_value.restitution.targets.memory==nil && simulation_value.restitution.bundles.memory==nil);
	for &world in worlds
	{
		testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	}
}

@(test)
restitution_genuine_reimpacts_decay_and_settle_below_threshold :: proc (t: ^testing.T)
{
	world:physics.World;
	description:=small_world_description();
	description.gravity={0, -9.81, 0};
	description.damping={};
	description.threading.worker_count=2;
	testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok);
	shape, _:=physics.shape_add(&world, physics.sphere(1));
	inertia, _:=physics.shape_inertia(physics.sphere(1), 1);
	_, _=physics.static_add(&world, physics.static_body(shape, physics.pose()), .None);
	body, _:=physics.body_add(&world, physics.body_dynamic(shape, inertia, physics.pose({0, 4, 0}), {}, physics.body_activity(-1, 255)));
	config:=physics.restitution_configuration_default();
	config.fallback={0.65, 1};
	testing.expect_value(t, physics.world_enable_restitution(&world, config), physics.Status.Ok);
	previous:f32;
	previous_bounce:f32=100;
	bounce_count:=0;
	for step in 0 ..< 400
	{
		if !testing.expect_value(t, physics.world_step(&world, 1.0/120), physics.Status.Ok)
		{
			break;
		}
		state, _:=physics.body_get(&world, body);
		current:=state.velocity.linear.y;
		if previous < -1 && current > 0.7
		{
			testing.expect(t, current < previous_bounce);
			previous_bounce=current;
			bounce_count+=1;
		}
		if step>=340
		{
			testing.expect(t, abs(current)<0.25);
		}
		previous=current;
	}
	testing.expect(t, bounce_count>=2);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
}

// exercise type boundaries, uneven ranges, nonzero work-array offsets and all
// lanes independently of the selected solver's currently preferred partition
@(test)
restitution_work_partition_lookup_matches_linear_reference :: proc (t: ^testing.T)
{
	blocks: [8]sim.Solver_Work_Block = {
		{type_batch_index=0, start_bundle=0, end_bundle=99},
		{type_batch_index=0, start_bundle=0, end_bundle=1},
		{type_batch_index=0, start_bundle=1, end_bundle=3},
		{type_batch_index=2, start_bundle=0, end_bundle=4},
		{type_batch_index=2, start_bundle=4, end_bundle=5},
		{type_batch_index=2, start_bundle=5, end_bundle=9},
		{type_batch_index=5, start_bundle=0, end_bundle=1},
		{type_batch_index=7, start_bundle=0, end_bundle=99},
	};
	batches: [1]sim.Constraint_Batch;
	batches[0].type_id_to_batch_index[0] = 0;
	batches[0].type_id_to_batch_index[1] = 1;
	batches[0].type_id_to_batch_index[2] = 2;
	batches[0].type_id_to_batch_index[3] = 4;
	batches[0].type_id_to_batch_index[4] = 5;
	batches[0].type_id_to_batch_index[5] = 7;
	batches[0].work_block_start = 1;
	batches[0].work_block_count = 6;
	simulation_value: ^sim.Simulation = new(sim.Simulation);
	defer mem.free(simulation_value);
	simulation_value.solver.active_set.batches = {memory=&batches[0], length=len(batches)};
	simulation_value.solver.work_blocks = {memory=&blocks[0], length=len(blocks)};
	simulation_value.solver.fallback_batch_index = 1;
	storage: sim.Restitution_Storage = {simulation=simulation_value, normal_work_count=7};
	for type_id in i32(0) ..< 6
	{
		for constraint_index in i32(0) ..< 80
		{
			expected: int = -1;
			for index in int(1) ..< 7
			{
				block: ^sim.Solver_Work_Block = &blocks[index];
				bundle: i32 = constraint_index/wide.PRODUCTION_LANE_COUNT;
				if block.type_batch_index == batches[0].type_id_to_batch_index[type_id] &&
				bundle >= block.start_bundle && bundle < block.end_bundle
				{
					expected = index;
					break;
				}
			}
			location: sim.Constraint_Location = {batch_index=0, type_id=type_id, index_in_type_batch=constraint_index};
			testing.expect_value(t, sim.restitution_pair_block(&storage, location), expected);
		}
	}
	batches[0].work_block_count = 0;
	testing.expect_value(t, sim.restitution_pair_block(&storage, {}), -1);
	for type_id in sim.CONTACT_1_ONE_BODY_TYPE_ID ..= sim.CONTACT_4_NONCONVEX_TYPE_ID
	{
		testing.expect_value(t, sim.restitution_pair_block(&storage, {batch_index=1, type_id=i32(type_id)}), 7+int(type_id));
	}
}
