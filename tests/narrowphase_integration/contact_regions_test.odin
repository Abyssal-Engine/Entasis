package narrowphase_integration_tests

import math "entasis:math"
import memory "entasis:memory"
import sim "entasis:internal/simulation"
import threading "entasis:threading"

import "core:mem"
import "core:testing"

native_region_fixture_sleep :: proc (
	t: ^testing.T, world: ^sim.Simulation, body: sim.Body_Handle, dispatcher: ^threading.Thread_Dispatcher_Boundary,
) -> bool
{
	sleeper := &world.sleeper;
	location, location_status := sim.bodies_resolve(&world.bodies, body);
	if !testing.expect_value(t, location_status, sim.Physics_Status.Ok)
	{
		return false;
	}
	world.bodies.sets.memory[0].activity.memory[location.index].sleep_candidate = .Candidate;
	testing.expect_value(t, sim.island_scaffold_clear(&sleeper.scaffold), sim.Physics_Status.Ok);
	body_count, constraint_count, can_sleep, island_status := sim.island_sleeper_build_island(sleeper, &sleeper.scaffold, body);
	testing.expect_value(t, island_status, sim.Physics_Status.Ok);
	testing.expect_value(t, can_sleep, sim.Reference_State.Present);
	testing.expect_value(t, constraint_count, 2);
	return testing.expect_value(t, sim.island_sleeper_sleep_island(sleeper, &sleeper.scaffold, body_count, constraint_count, dispatcher), sim.Physics_Status.Ok);
}

@(test)
native_regions_preserve_all_handles_through_update_sleep_and_detach :: proc (t: ^testing.T)
{
	for workers in ([2]int{1, 8})
	{
		native_region_fixture_lifecycle(t, workers);
	}
}

native_region_fixture_lifecycle :: proc (t: ^testing.T, workers: int)
{
	pool: memory.Buffer_Pool;
	test_pool_prepare(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	world_memory, allocation_status := mem.alloc(size_of(sim.Simulation), align_of(sim.Simulation));
	if !testing.expect(t, allocation_status == nil && world_memory != nil)
	{
		return;
	}
	defer mem.free(world_memory);
	world := (^sim.Simulation)(world_memory);
	world^ = {};
	dispatcher: threading.Thread_Dispatcher;
	if !testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, workers, 65536), threading.Threading_Status.Ok)
	{
		return;
	}
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	boundary := threading.thread_dispatcher_boundary(&dispatcher);
	description := test_simulation_description(&pool, sim.narrow_phase_default_callbacks());
	description.allocation_sizes.workers = i32(workers);
	if !testing.expect_value(t, sim.simulation_create(world, &description).status, sim.Physics_Status.Ok)
	{
		return;
	}
	defer sim.simulation_destroy(world);
	support := sim.Box{half_width=1, half_height=0.5, half_length=1};
	support_shape, support_status := sim.shape_registry_add(&world.shapes, sim.BOX_TYPE_ID, &support);
	if !testing.expect_value(t, support_status, sim.Physics_Status.Ok)
	{
		return;
	}
	children := [2]sim.Compound_Child{
		{local_position={-1.5, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=support_shape},
		{local_position={1.5, 0, 0}, local_orientation=math.quaternion_identity(), shape_index=support_shape},
	};
	compound: sim.Big_Compound;
	if !testing.expect_value(t, sim.big_compound_create(&compound, &children[0], 2, &world.shapes, &pool), sim.Physics_Status.Ok)
	{
		return;
	}
	compound_shape, compound_status := sim.shape_registry_add(&world.shapes, sim.BIG_COMPOUND_TYPE_ID, &compound);
	if !testing.expect_value(t, compound_status, sim.Physics_Status.Ok)
	{
		return;
	}
	base := sim.Static_Description{shape=compound_shape, pose={orientation=math.quaternion_identity()}};
	floor, static_status := sim.simulation_add_static(world, &base);
	testing.expect_value(t, static_status, sim.Physics_Status.Ok);
	plank := sim.Box{half_width=2.6, half_height=0.5, half_length=0.9};
	plank_shape, plank_status := sim.shape_registry_add(&world.shapes, sim.BOX_TYPE_ID, &plank);
	testing.expect_value(t, plank_status, sim.Physics_Status.Ok);
	body_description := test_body_description(plank_shape, {0, 0.97, 0});
	body, body_status := sim.simulation_add_body(world, &body_description);
	testing.expect_value(t, body_status, sim.Physics_Status.Ok);
	cache := &world.narrow_phase.pair_cache;
	// the direct query borrows the live narrow batcher with a different callback context
	batcher := &world.query_overlap_batcher;
	testing.expect_value(t, sim.query_overlap_batcher_bind(batcher, &world.narrow_phase), sim.Physics_Status.Ok);
	hits: [1]sim.Overlap_Query_Hit;
	collector := sim.Overlap_Query_Collector{hits={memory=raw_data(hits[:]), length=1, id=-1}};
	testing.expect_value(t, sim.query_overlap_batcher_test(batcher, plank_shape, compound_shape,
		body_description.pose, base.pose, 42, &collector), sim.Physics_Status.Ok);
	testing.expect_value(t, collector.count, 1);
	testing.expect_value(t, hits[0].target_id, i32(42));
	testing.expect_value(t, hits[0].manifold.kind, sim.Manifold_Kind.Nonconvex);
	testing.expect_value(t, hits[0].manifold.nonconvex.count, i32(4));
	testing.expect_value(t, cache.regions.count, 0);
	if !testing.expect_value(t, sim.narrow_phase_execute(&world.narrow_phase, boundary), sim.Physics_Status.Ok) ||
	   !testing.expect_value(t, cache.mapping.count, 1)
	{
		return;
	}
	pair := cache.mapping.keys.memory[0];
	primary := cache.mapping.values.memory[0];
	if !testing.expect_value(t, sim.pair_cache_constraint_count(cache, pair), 2)
	{
		return;
	}
	secondary, found := sim.pair_cache_constraint_at(cache, pair, primary, 1);
	testing.expect_value(t, found, sim.Reference_State.Present);
	testing.expect(t, primary.constraint_handle.value < secondary.constraint_handle.value);
	projection := world.narrow_phase.results.memory[0].manifold.nonconvex.contacts[0];
	handles := [2]sim.Constraint_Handle{primary.constraint_handle, secondary.constraint_handle};
	for handle in handles
	{
		capture: Contact_View_Capture;
		testing.expect_value(t, sim.narrow_phase_try_extract_solver_contact_data(
			&world.narrow_phase, handle, capture_contact_view, &capture), sim.Physics_Status.Ok);
		testing.expect_value(t, capture.view.contact_count, i32(4));
		if handle == primary.constraint_handle
		{
			points := ([^]sim.Nonconvex_Constraint_Contact_Data)(
				&capture.view.prestep[size_of(sim.Nonconvex_One_Body_Properties)],
			);
			matches_projection := sim.Reference_State.Missing;
			for point in points[:capture.view.contact_count]
			{
				if point.offset_a == projection.offset && point.normal == projection.normal &&
					point.penetration_depth == projection.depth
				{
					matches_projection = .Present;
				}
			}
			testing.expect_value(t, matches_projection, sim.Reference_State.Present);
		}
	}
	testing.expect_value(t, sim.narrow_phase_execute(&world.narrow_phase, boundary), sim.Physics_Status.Ok);
	writers := 0;
	for assigned in world.narrow_phase.transaction_ranges[:workers]
	{
		if assigned.count > 0
		{
			writers += 1;
		}
	}
	testing.expectf(t, writers == min(workers, len(handles)), "workers=%d region update writers=%d", workers, writers);
	for handle in handles
	{
		_, found = sim.pair_cache_constraint_for_handle(cache, pair, cache.mapping.values.memory[0], handle);
		testing.expect_value(t, found, sim.Reference_State.Present);
	}
	if !native_region_fixture_sleep(t, world, body, boundary)
	{
		return;
	}
	testing.expect_value(t, cache.mapping.count, 0);
	if !testing.expect_value(t, cache.inactive_count, 1)
	{
		return;
	}
	entry := cache.inactive_entries.memory[0];
	for handle in handles
	{
		testing.expect_value(t, cache.constraint_handle_to_pair.memory[handle.value].inactive_pair_index, i32(0));
		_, found = sim.pair_cache_constraint_for_handle(cache, entry.pair, entry.cache, handle);
		testing.expect_value(t, found, sim.Reference_State.Present);
		capture: Contact_View_Capture;
		testing.expect_value(t, sim.narrow_phase_try_extract_solver_contact_data(
			&world.narrow_phase, handle, capture_contact_view, &capture), sim.Physics_Status.Ok);
		testing.expect_value(t, capture.view.contact_count, i32(4));
	}
	testing.expect_value(t, sim.island_awakener_awaken_body(&world.awakener, body, boundary), sim.Physics_Status.Ok);
	testing.expect_value(t, cache.inactive_count, 0);
	testing.expect_value(t, cache.mapping.count, 1);
	testing.expect_value(t, sim.simulation_remove_constraint(world, primary.constraint_handle), sim.Physics_Status.Ok);
	testing.expect_value(t, cache.mapping.count, 1);
	testing.expect_value(t, cache.mapping.values.memory[0], secondary);
	provenance := sim.pair_cache_constraint_region_provenance(cache, pair, secondary, secondary.constraint_handle);
	if !testing.expect(t, provenance != nil)
	{
		return;
	}
	direction: f32 = 1 if provenance.key.leaf_b == 1 else -1;
	body_description.pose.position.x = 3 * direction;
	testing.expect_value(t, sim.simulation_apply_body_description(world, body, &body_description), sim.Physics_Status.Ok);
	testing.expect_value(t, sim.narrow_phase_execute(&world.narrow_phase, boundary), sim.Physics_Status.Ok);
	testing.expect_value(t, sim.pair_cache_constraint_count(cache, pair), 1);
	testing.expect_value(t, cache.regions.count, 1);
	testing.expect_value(t, cache.mapping.values.memory[0].constraint_handle, secondary.constraint_handle);
	// a rotated plank corner meets the same supporting face in a triangle
	body_description.pose.position = {4.6 * direction, 0.97, -1.2 * direction};
	body_description.pose.orientation = math.quaternion_from_axis_angle({0, 1, 0}, 0.7853981634);
	testing.expect_value(t, sim.simulation_apply_body_description(world, body, &body_description), sim.Physics_Status.Ok);
	testing.expect_value(t, sim.narrow_phase_execute(&world.narrow_phase, boundary), sim.Physics_Status.Ok);
	testing.expect_value(t, cache.mapping.values.memory[0].constraint_handle, secondary.constraint_handle);
	triangle_capture: Contact_View_Capture;
	testing.expect_value(t, sim.narrow_phase_try_extract_solver_contact_data(
		&world.narrow_phase, secondary.constraint_handle, capture_contact_view, &triangle_capture), sim.Physics_Status.Ok);
	testing.expect_value(t, triangle_capture.view.contact_count, i32(3));
	testing.expect_value(t, sim.simulation_remove_constraint(world, secondary.constraint_handle), sim.Physics_Status.Ok);
	testing.expect_value(t, cache.mapping.count, 0);
	testing.expect_value(t, cache.regions.count, 0);

	body_description.pose.position = {0, 0.97, 0};
	body_description.pose.orientation = math.quaternion_identity();
	testing.expect_value(t, sim.simulation_apply_body_description(world, body, &body_description), sim.Physics_Status.Ok);
	testing.expect_value(t, sim.narrow_phase_execute(&world.narrow_phase, boundary), sim.Physics_Status.Ok);
	if !testing.expect_value(t, sim.pair_cache_constraint_count(cache, pair), 2)
	{
		return;
	}
	primary = cache.mapping.values.memory[0];
	secondary, _ = sim.pair_cache_constraint_at(cache, pair, primary, 1);
	body_description.pose.position.y = 4;
	testing.expect_value(t, sim.simulation_apply_body_description(world, body, &body_description), sim.Physics_Status.Ok);
	available_ids := &world.solver.handle_pool.available_ids;
	capacity := available_ids.length;
	available_ids.length = i32(world.solver.handle_pool.available_id_count);
	failure_status := sim.narrow_phase_execute(&world.narrow_phase, boundary);
	available_ids.length = capacity;
	testing.expect_value(t, failure_status, sim.Physics_Status.Capacity_Missing);
	testing.expect_value(t, cache.mapping.count, 1);
	testing.expect_value(t, cache.mapping.values.memory[0], primary);
	stored, secondary_found := sim.pair_cache_constraint_at(cache, pair, primary, 1);
	testing.expect_value(t, secondary_found, sim.Reference_State.Present);
	testing.expect_value(t, stored, secondary);
	testing.expect_value(t, world.solver.active_set.constraint_count, i32(2));
	testing.expect_value(t, sim.narrow_phase_execute(&world.narrow_phase, boundary), sim.Physics_Status.Ok);
	testing.expect_value(t, cache.mapping.count, 0);
	testing.expect_value(t, cache.regions.count, 0);
	testing.expect_value(t, world.solver.active_set.constraint_count, i32(0));

	body_description.pose.position.y = 0.97;
	testing.expect_value(t, sim.simulation_apply_body_description(world, body, &body_description), sim.Physics_Status.Ok);
	testing.expect_value(t, sim.narrow_phase_execute(&world.narrow_phase, boundary), sim.Physics_Status.Ok);
	if !testing.expect_value(t, sim.pair_cache_constraint_count(cache, pair), 2)
	{
		return;
	}
	primary = cache.mapping.values.memory[0];
	secondary, _ = sim.pair_cache_constraint_at(cache, pair, primary, 1);
	if !native_region_fixture_sleep(t, world, body, boundary)
	{
		return;
	}
	base.shape = support_shape;
	testing.expect_value(t, sim.simulation_apply_static_description_without_awakening_bodies(world, floor, &base), sim.Physics_Status.Ok);
	testing.expect_value(t, cache.mapping.count, 0);
	testing.expect_value(t, cache.inactive_count, 0);
	testing.expect_value(t, cache.regions.count, 0);
	for value in ([2]sim.Constraint_Cache{primary, secondary})
	{
		capture: Contact_View_Capture;
		testing.expect_value(t, sim.narrow_phase_try_extract_solver_contact_data(&world.narrow_phase,
			value.constraint_handle, capture_contact_view, &capture), sim.Physics_Status.Not_Found);
	}
}
