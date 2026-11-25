package broadphase_tests

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"
import wide "entasis:internal/wide"

import "core:testing"
import core_math "core:math"
import "core:math/linalg"
import "core:simd"
import simulation "entasis:internal/simulation"

MAX_COLLIDABLES :: 96;
MAX_CANDIDATES :: 4096;

Broad_Phase_Fixture :: struct
{
	pool:        memory.Buffer_Pool,
	registry:    simulation.Shape_Registry,
	bodies:      simulation.Bodies,
	statics:     simulation.Statics,
	broad_phase: simulation.Broad_Phase,
	shape:       simulation.Typed_Index,
	body_handles:   [32]simulation.Body_Handle,
	static_handles: [32]simulation.Static_Handle,
	body_count:     int,
	static_count:   int,
}

prepare_pool :: proc(t: ^testing.T, pool: ^memory.Buffer_Pool)
{
	testing.expect_value(t, memory.buffer_pool_initialize(pool, 256), memory.Memory_Status.Ok);
	for power in 0 ..= 22
	{
		testing.expect_value(t, memory.buffer_pool_ensure_capacity_for_power(pool, 524288, power), memory.Memory_Status.Ok);
	}
}

body_description :: proc(position: math.Vector3, shape: simulation.Typed_Index) -> simulation.Body_Description
{
	return {
		pose={orientation=math.quaternion_identity(), position=position},
		local_inertia={inverse_inertia_tensor={1, 0, 1, 0, 0, 1}, inverse_mass=1},
		collidable={shape=shape, maximum_speculative_margin=2},
		activity={sleep_threshold=0.01, minimum_timestep_count_under_threshold=32},
	};
}

fixture_initialize :: proc(t: ^testing.T, fixture: ^Broad_Phase_Fixture)
{
	prepare_pool(t, &fixture.pool);
	testing.expect_value(
		t,
		simulation.shape_registry_initialize(&fixture.registry, 8, &fixture.pool),
		simulation.Physics_Status.Ok
	);
	sphere := simulation.Sphere{radius=1};
	shape, shape_status := simulation.shape_registry_add(&fixture.registry, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	fixture.shape = shape;
	testing.expect_value(
		t,
		simulation.bodies_initialize(&fixture.bodies, 32, 4, 1, &fixture.pool),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(t, simulation.statics_initialize(&fixture.statics, 32, &fixture.pool), simulation.Physics_Status.Ok);
	testing.expect_value(
		t,
		simulation.bodies_bind_shape_registry(&fixture.bodies, &fixture.registry),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(
		t,
		simulation.statics_bind_shape_registry(&fixture.statics, &fixture.registry),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(
		t, simulation.broad_phase_initialize(&fixture.broad_phase, 32, 64, MAX_CANDIDATES, 4, &fixture.pool),
		simulation.Physics_Status.Ok,
	);
	testing.expect_value(
		t, simulation.broad_phase_bind_owners(&fixture.broad_phase, &fixture.registry, &fixture.bodies, &fixture.statics),
		simulation.Physics_Status.Ok,
	);
	fixture.body_count = 18;
	for index in 0 ..< fixture.body_count
	{
		description := body_description({f32(index) * 1.35 - 9, f32(index % 3) * 0.2, 0}, fixture.shape);
		handle, status := simulation.bodies_add(&fixture.bodies, &description);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		fixture.body_handles[index] = handle;
		testing.expect_value(t, simulation.broad_phase_add_body(&fixture.broad_phase, handle), simulation.Physics_Status.Ok);
	}
	fixture.static_count = 12;
	for index in 0 ..< fixture.static_count
	{
		description := simulation.Static_Description{
			pose={orientation=math.quaternion_identity(), position={f32(index) * 2.1 - 8.5, 0.4, 0}},
			shape=fixture.shape,
		};
		handle, status := simulation.statics_add(&fixture.statics, &description);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		fixture.static_handles[index] = handle;
		testing.expect_value(
			t,
			simulation.broad_phase_add_static(&fixture.broad_phase, handle),
			simulation.Physics_Status.Ok
		);
	}
}

fixture_dispose :: proc(fixture: ^Broad_Phase_Fixture)
{
	_ = simulation.broad_phase_dispose(&fixture.broad_phase);
	_ = simulation.statics_dispose(&fixture.statics);
	_ = simulation.bodies_dispose(&fixture.bodies);
	_ = simulation.shape_registry_dispose(&fixture.registry);
	_ = memory.buffer_pool_dispose(&fixture.pool);
}

pair_exists :: proc "contextless" (
	pairs: [^]simulation.Broad_Phase_Pair, count: int,
	a, b: simulation.Collidable_Reference,
) -> simulation.Reference_State
{
	for index in 0 ..< count
	{
		if pairs[index].a.packed == a.packed && pairs[index].b.packed == b.packed
		{
			return .Present;
		}
	}
	return .Missing;
}

validate_pair_set_equal :: proc(
	t: ^testing.T,
	expected: [^]simulation.Broad_Phase_Pair, expected_count: int,
	actual: [^]simulation.Broad_Phase_Pair, actual_count: int,
)
{
	testing.expect_value(t, actual_count, expected_count);
	for actual_index in 0 ..< actual_count
	{
		pair := actual[actual_index];
		testing.expect_value(
			t, pair_exists(expected, expected_count, pair.a, pair.b),
			simulation.Reference_State.Present,
		);
		for prior_index in 0 ..< actual_index
		{
			prior := actual[prior_index];
			testing.expect(
				t, prior.a.packed != pair.a.packed || prior.b.packed != pair.b.packed,
			);
		}
	}
}

reference_occurrence_count :: proc "contextless" (
	references: [^]simulation.Collidable_Reference, count: int,
	reference: simulation.Collidable_Reference,
) -> int
{
	occurrence_count := 0;
	for index in 0 ..< count
	{
		if references[index].packed == reference.packed
		{
			occurrence_count += 1;
		}
	}
	return occurrence_count;
}

validate_volume_any_equivalence :: proc(
	t: ^testing.T,
	fixture: ^Broad_Phase_Fixture,
	references: memory.Buffer(simulation.Collidable_Reference),
)
{
	for query_index in 0 ..< 144
	{
		center := math.Vector3{
			x=-16 + f32(query_index % 48) * 0.8,
			y=f32(query_index / 48) * 1.8 - 0.7,
			z=0,
		};
		half_extent := f32(0.1 + 0.35 * f32(query_index % 7));
		extent := math.Vector3{half_extent, half_extent, half_extent};
		bounds := math.Bounding_Box{
			min=math.vector3_subtract(center, extent),
			max=math.vector3_add(center, extent),
		};
		complete_count, complete_status := simulation.broad_phase_volume_query(
			&fixture.broad_phase, bounds, references,
		);
		testing.expect_value(t, complete_status, simulation.Physics_Status.Ok);
		any_reference, any_state, any_status := simulation.broad_phase_volume_any_query(
			&fixture.broad_phase, bounds,
		);
		testing.expect_value(t, any_status, simulation.Physics_Status.Ok);
		if complete_count == 0
		{
			testing.expect_value(t, any_state, simulation.Reference_State.Missing);
		}
		else
		{
			testing.expect_value(t, any_state, simulation.Reference_State.Present);
			testing.expect_value(
				t,
				reference_occurrence_count(references.memory, complete_count, any_reference),
				1,
			);
		}
	}
}

validate_candidates_against_brute_force :: proc(
	t: ^testing.T, fixture: ^Broad_Phase_Fixture,
	pairs: [^]simulation.Broad_Phase_Pair, count: int,
)
{
	expected_count := 0;
	for a in 0 ..< fixture.broad_phase.active_tree.leaf_count
	{
		bounds_a, status := simulation.tree_get_leaf_bounds(&fixture.broad_phase.active_tree, a);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		for b in a + 1 ..< fixture.broad_phase.active_tree.leaf_count
		{
			bounds_b, bounds_status := simulation.tree_get_leaf_bounds(&fixture.broad_phase.active_tree, b);
			testing.expect_value(t, bounds_status, simulation.Physics_Status.Ok);
			if simulation.tree_bounds_intersect(bounds_a, bounds_b) == .Present
			{
				expected_count += 1;
				reference_a := fixture.broad_phase.active_leaves.memory[a];
				reference_b := fixture.broad_phase.active_leaves.memory[b];
				if reference_b.packed < reference_a.packed
				{
					reference_a, reference_b = reference_b, reference_a;
				}
				testing.expect_value(
					t,
					pair_exists(pairs, count, reference_a, reference_b),
					simulation.Reference_State.Present
				);
			}
		}
		for b in 0 ..< fixture.broad_phase.static_tree.leaf_count
		{
			bounds_b, bounds_status := simulation.tree_get_leaf_bounds(&fixture.broad_phase.static_tree, b);
			testing.expect_value(t, bounds_status, simulation.Physics_Status.Ok);
			if simulation.tree_bounds_intersect(bounds_a, bounds_b) == .Present
			{
				expected_count += 1;
				testing.expect_value(
					t, pair_exists(
					pairs, count, fixture.broad_phase.active_leaves.memory[a], fixture.broad_phase.static_leaves.memory[b],
				),
					simulation.Reference_State.Present,
				);
			}
		}
	}
	testing.expect_value(t, count, expected_count);
}

validate_depth_first_cache_order :: proc(t: ^testing.T, tree: ^simulation.Tree)
{
	for node_index in 0 ..< tree.node_count
	{
		node := tree.nodes.memory[node_index];
		if node.a.index >= 0
		{
			testing.expect_value(t, node.a.index, i32(node_index + 1));
		}
		if node.b.index >= 0
		{
			testing.expect_value(t, node.b.index, i32(node_index + int(node.a.leaf_count)));
		}
	}
}

@(test)
validate_pinned_scheduler_and_parallel_update2 :: proc(t: ^testing.T)
{
	frame0_active := simulation.broad_phase_default_active_refinement_scheduler(0, 400);
	testing.expect_value(t, frame0_active.root_refinement_size, 20);
	testing.expect_value(t, frame0_active.subtree_refinement_count, 0);
	testing.expect_value(t, frame0_active.subtree_refinement_size, 80);
	testing.expect_value(t, frame0_active.use_priority_queue, simulation.Reference_State.Missing);
	frame1_active := simulation.broad_phase_default_active_refinement_scheduler(1, 400);
	testing.expect_value(t, frame1_active.root_refinement_size, 0);
	testing.expect_value(t, frame1_active.subtree_refinement_count, 1);
	testing.expect_value(t, frame1_active.subtree_refinement_size, 80);
	testing.expect_value(t, frame1_active.use_priority_queue, simulation.Reference_State.Missing);
	frame1_active_midpoint := simulation.broad_phase_default_active_refinement_scheduler(1, 40000);
	testing.expect_value(t, frame1_active_midpoint.root_refinement_size, 0);
	testing.expect_value(t, frame1_active_midpoint.subtree_refinement_count, 2);
	testing.expect_value(t, frame1_active_midpoint.subtree_refinement_size, 800);
	frame2_active := simulation.broad_phase_default_active_refinement_scheduler(2, 400);
	testing.expect_value(t, frame2_active.root_refinement_size, 20);
	testing.expect_value(t, frame2_active.subtree_refinement_count, 0);
	testing.expect_value(t, frame2_active.use_priority_queue, simulation.Reference_State.Present);
	frame1_static := simulation.broad_phase_default_static_refinement_scheduler(1, 400);
	testing.expect_value(t, frame1_static.root_refinement_size, 0);
	testing.expect_value(t, frame1_static.subtree_refinement_count, 1);
	testing.expect_value(t, frame1_static.subtree_refinement_size, 80);
	task_active, task_static := simulation.broad_phase_refinement_task_counts(
		simulation.broad_phase_default_active_refinement_scheduler(0, 300),
		simulation.broad_phase_default_static_refinement_scheduler(0, 100), 4,
	);
	testing.expect_value(t, task_active, 3);
	testing.expect_value(t, task_static, 1);

	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	registry: simulation.Shape_Registry;
	testing.expect_value(t, simulation.shape_registry_initialize(&registry, 8, &pool), simulation.Physics_Status.Ok);
	defer simulation.shape_registry_dispose(&registry);
	sphere := simulation.Sphere{radius=0.25};
	shape, shape_status := simulation.shape_registry_add(&registry, simulation.SPHERE_TYPE_ID, &sphere);
	testing.expect_value(t, shape_status, simulation.Physics_Status.Ok);
	bodies: simulation.Bodies;
	statics: simulation.Statics;
	testing.expect_value(t, simulation.bodies_initialize(&bodies, 320, 4, 1, &pool), simulation.Physics_Status.Ok);
	defer simulation.bodies_dispose(&bodies);
	testing.expect_value(t, simulation.statics_initialize(&statics, 128, &pool), simulation.Physics_Status.Ok);
	defer simulation.statics_dispose(&statics);
	testing.expect_value(t, simulation.bodies_bind_shape_registry(&bodies, &registry), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.statics_bind_shape_registry(&statics, &registry), simulation.Physics_Status.Ok);
	broad_phase: simulation.Broad_Phase;
	testing.expect_value(
		t, simulation.broad_phase_initialize(&broad_phase, 320, 128, MAX_CANDIDATES, 4, &pool),
		simulation.Physics_Status.Ok,
	);
	defer simulation.broad_phase_dispose(&broad_phase);
	testing.expect_value(
		t, simulation.broad_phase_bind_owners(&broad_phase, &registry, &bodies, &statics),
		simulation.Physics_Status.Ok,
	);
	for index in 0 ..< 300
	{
		description := body_description({f32(index) * 0.75, f32(index % 7) * 0.1, 0}, shape);
		handle, add_status := simulation.bodies_add(&bodies, &description);
		testing.expect_value(t, add_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, simulation.broad_phase_add_body(&broad_phase, handle), simulation.Physics_Status.Ok);
	}
	for index in 0 ..< 100
	{
		description := simulation.Static_Description{
			pose={orientation=math.quaternion_identity(), position={f32(index) * 1.5, 4, 0}}, shape=shape,
		};
		handle, add_status := simulation.statics_add(&statics, &description);
		testing.expect_value(t, add_status, simulation.Physics_Status.Ok);
		testing.expect_value(t, simulation.broad_phase_add_static(&broad_phase, handle), simulation.Physics_Status.Ok);
	}
	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, 4), threading.Threading_Status.Ok);
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	boundary := threading.thread_dispatcher_boundary(&dispatcher);
	active_nodes_before := broad_phase.active_tree.nodes.memory;
	static_nodes_before := broad_phase.static_tree.nodes.memory;
	pool_bytes_after_startup := memory.buffer_pool_total_allocated_byte_count(&pool);
	allocations_after_startup := dispatcher.general_allocator_call_count;
	testing.expect_value(t, simulation.broad_phase_update(&broad_phase, boundary), simulation.Physics_Status.Ok);
	testing.expect(t, broad_phase.active_tree.nodes.memory != active_nodes_before);
	testing.expect(t, broad_phase.static_tree.nodes.memory == static_nodes_before);
	validate_depth_first_cache_order(t, &broad_phase.active_tree);
	refinement_work_count: i32;
	for worker_index in 0 ..< broad_phase.maintenance_workspace.worker_count
	{
		worker_work_count := broad_phase.maintenance_workspace.worker_hits.memory[worker_index];
		refinement_work_count += worker_work_count;
	}
	testing.expect(t, refinement_work_count >= 5);
	testing.expect_value(t, dispatcher.general_allocator_call_count, allocations_after_startup);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), pool_bytes_after_startup);
	testing.expect_value(t, simulation.broad_phase_update(&broad_phase, boundary), simulation.Physics_Status.Ok);
	testing.expect(t, broad_phase.active_subtree_refinement_start_index > 0);
	testing.expect(t, broad_phase.static_subtree_refinement_start_index > 0);
	validate_depth_first_cache_order(t, &broad_phase.active_tree);
	testing.expect_value(t, dispatcher.general_allocator_call_count, allocations_after_startup);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), pool_bytes_after_startup);
	broad_phase.frame_index = max(i32);
	testing.expect_value(t, simulation.broad_phase_update(&broad_phase, boundary), simulation.Physics_Status.Ok);
	testing.expect_value(t, broad_phase.frame_index, i32(0));
	testing.expect_value(t, broad_phase.active_tree.refinement_frame, u32(0));
	testing.expect_value(t, broad_phase.static_tree.refinement_frame, u32(0));
	testing.expect_value(t, dispatcher.general_allocator_call_count, allocations_after_startup);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&pool), pool_bytes_after_startup);
}

@(test)
single_and_multi_worker_candidates_match_brute_force_as_sets :: proc(t: ^testing.T)
{
	fixture: Broad_Phase_Fixture;
	fixture_initialize(t, &fixture);
	defer fixture_dispose(&fixture);
	single_storage: [MAX_CANDIDATES]simulation.Broad_Phase_Pair;
	single_buffer := memory.Buffer(simulation.Broad_Phase_Pair){
		memory=&single_storage[0], length=i32(len(single_storage)), id=-1,
	};
	pair_storage: [MAX_CANDIDATES]simulation.Broad_Phase_Pair;
	pair_buffer := memory.Buffer(simulation.Broad_Phase_Pair){
		memory=&pair_storage[0], length=i32(len(pair_storage)), id=-1,
	};

	single_count, single_status := simulation.broad_phase_find_pairs(
		&fixture.broad_phase, single_buffer,
	);
	testing.expect_value(t, single_status, simulation.Physics_Status.Ok);
	validate_candidates_against_brute_force(t, &fixture, &single_storage[0], single_count);

	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, 4), threading.Threading_Status.Ok);
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	boundary := threading.thread_dispatcher_boundary(&dispatcher);
	multi_count, multi_status := simulation.broad_phase_find_pairs(
		&fixture.broad_phase, pair_buffer, boundary,
	);
	testing.expect_value(t, multi_status, simulation.Physics_Status.Ok);
	validate_candidates_against_brute_force(t, &fixture, &pair_storage[0], multi_count);
	validate_pair_set_equal(
		t, &single_storage[0], single_count, &pair_storage[0], multi_count,
	);
	for _ in 0 ..< 32
	{
		count, status := simulation.broad_phase_find_pairs(
			&fixture.broad_phase, pair_buffer, boundary,
		);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		validate_pair_set_equal(
			t, &single_storage[0], single_count, &pair_storage[0], count,
		);
	}
}

@(test)
bounds_updates_membership_moves_and_dense_removals_keep_owner_indices_valid :: proc(t: ^testing.T)
{
	fixture: Broad_Phase_Fixture;
	fixture_initialize(t, &fixture);
	defer fixture_dispose(&fixture);
	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, 4), threading.Threading_Status.Ok);
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	boundary := threading.thread_dispatcher_boundary(&dispatcher);
	allocations_after_startup := dispatcher.general_allocator_call_count;
	pool_bytes_after_startup := memory.buffer_pool_total_allocated_byte_count(&fixture.pool);
	pair_storage: [MAX_CANDIDATES]simulation.Broad_Phase_Pair;
	pair_buffer := memory.Buffer(simulation.Broad_Phase_Pair){memory=&pair_storage[0], length=i32(len(pair_storage)), id=-1};
	testing.expect_value(t, simulation.broad_phase_update(&fixture.broad_phase), simulation.Physics_Status.Ok);
	validate_depth_first_cache_order(t, &fixture.broad_phase.active_tree);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&fixture.pool), pool_bytes_after_startup);

	for iteration in 0 ..< 64
	{
		handle := fixture.body_handles[iteration % fixture.body_count];
		location, resolve_status := simulation.bodies_resolve(&fixture.bodies, handle);
		testing.expect_value(t, resolve_status, simulation.Physics_Status.Ok);
		fixture.bodies.sets.memory[location.set_index].dynamics_state.memory[location.index].motion.pose.position.y =
			f32((iteration % 7) - 3) * 0.15;
		testing.expect_value(t, simulation.broad_phase_update(&fixture.broad_phase, boundary), simulation.Physics_Status.Ok);
		count, status := simulation.broad_phase_find_pairs(&fixture.broad_phase, pair_buffer, boundary);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		validate_candidates_against_brute_force(t, &fixture, &pair_storage[0], count);
		testing.expect_value(t, dispatcher.general_allocator_call_count, allocations_after_startup);
		testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&fixture.pool), pool_bytes_after_startup);
	}
	testing.expect(t, fixture.broad_phase.active_subtree_refinement_start_index > 0);
	testing.expect(t, fixture.broad_phase.static_subtree_refinement_start_index > 0);
	for worker_index in 0 ..< fixture.broad_phase.maintenance_workspace.worker_count
	{
		testing.expect_value(t, fixture.broad_phase.maintenance_workspace.worker_hits.memory[worker_index], i32(0));
	}

	moved_body := fixture.body_handles[4];
	location, _ := simulation.bodies_resolve(&fixture.bodies, moved_body);
	old_active_count := fixture.broad_phase.active_tree.leaf_count;
	testing.expect_value(t, simulation.bodies_move(&fixture.bodies, moved_body, 1), simulation.Physics_Status.Ok);
	testing.expect_value(
		t,
		simulation.broad_phase_refresh_body_membership(&fixture.broad_phase, moved_body),
		simulation.Physics_Status.Ok
	);
	location, _ = simulation.bodies_resolve(&fixture.bodies, moved_body);
	new_index := int(fixture.bodies.sets.memory[location.set_index].collidables.memory[location.index].broad_phase_index);
	testing.expect_value(t, fixture.broad_phase.active_tree.leaf_count, old_active_count - 1);
	testing.expect_value(
		t,
		fixture.broad_phase.static_leaves.memory[new_index].packed & 0x3fff_ffff,
		u32(moved_body.value)
	);

	removed_body := fixture.body_handles[7];
	testing.expect_value(
		t,
		simulation.broad_phase_remove_body(&fixture.broad_phase, removed_body),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(t, simulation.bodies_remove(&fixture.bodies, removed_body), simulation.Physics_Status.Ok);
	removed_static := fixture.static_handles[3];
	testing.expect_value(
		t,
		simulation.broad_phase_remove_static(&fixture.broad_phase, removed_static),
		simulation.Physics_Status.Ok
	);
	testing.expect_value(t, simulation.statics_remove(&fixture.statics, removed_static), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.tree_validate(&fixture.broad_phase.active_tree), simulation.Physics_Status.Ok);
	testing.expect_value(t, simulation.tree_validate(&fixture.broad_phase.static_tree), simulation.Physics_Status.Ok);
	for leaf_index in 0 ..< fixture.broad_phase.active_tree.leaf_count
	{
		reference := fixture.broad_phase.active_leaves.memory[leaf_index];
		body_handle, status := simulation.collidable_reference_body_handle(reference);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
		body_location, _ := simulation.bodies_resolve(&fixture.bodies, body_handle);
		testing.expect_value(
			t, fixture.bodies.sets.memory[body_location.set_index].collidables.memory[body_location.index].broad_phase_index,
			i32(leaf_index),
		);
	}
}

@(test)
volume_ray_and_sweep_queries_return_complete_unique_results :: proc(t: ^testing.T)
{
	fixture: Broad_Phase_Fixture;
	fixture_initialize(t, &fixture);
	defer fixture_dispose(&fixture);
	reference_storage: [MAX_COLLIDABLES]simulation.Collidable_Reference;
	references := memory.Buffer(simulation.Collidable_Reference){
		memory=&reference_storage[0], length=i32(len(reference_storage)), id=-1,
	};
	query_bounds := math.Bounding_Box{min={-4, -2, -2}, max={4, 2, 2}};
	volume_count, volume_status := simulation.broad_phase_volume_query(
		&fixture.broad_phase, query_bounds, references,
	);
	testing.expect_value(t, volume_status, simulation.Physics_Status.Ok);
	expected_volume_count := 0;
	for leaf_index in 0 ..< fixture.broad_phase.active_tree.leaf_count
	{
		bounds, _ := simulation.tree_get_leaf_bounds(&fixture.broad_phase.active_tree, leaf_index);
		if simulation.tree_bounds_intersect(bounds, simulation.tree_bounds_from_local(query_bounds)) == .Present
		{
			expected_volume_count += 1;
			testing.expect_value(
				t, reference_occurrence_count(
				&reference_storage[0], volume_count,
				fixture.broad_phase.active_leaves.memory[leaf_index],
			),
				1,
			);
		}
	}
	for leaf_index in 0 ..< fixture.broad_phase.static_tree.leaf_count
	{
		bounds, _ := simulation.tree_get_leaf_bounds(&fixture.broad_phase.static_tree, leaf_index);
		if simulation.tree_bounds_intersect(bounds, simulation.tree_bounds_from_local(query_bounds)) == .Present
		{
			expected_volume_count += 1;
			testing.expect_value(
				t, reference_occurrence_count(
				&reference_storage[0], volume_count,
				fixture.broad_phase.static_leaves.memory[leaf_index],
			),
				1,
			);
		}
	}
	testing.expect_value(t, volume_count, expected_volume_count);
	any_reference, any_state, any_status := simulation.broad_phase_volume_any_query(
		&fixture.broad_phase, query_bounds,
	);
	testing.expect_value(t, any_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, any_state, simulation.Reference_State.Present);
	testing.expect_value(
		t, reference_occurrence_count(&reference_storage[0], volume_count, any_reference), 1,
	);
	_, missing_state, missing_status := simulation.broad_phase_volume_any_query(
		&fixture.broad_phase, {min={100, 100, 100}, max={101, 101, 101}},
	);
	testing.expect_value(t, missing_status, simulation.Physics_Status.Ok);
	testing.expect_value(t, missing_state, simulation.Reference_State.Missing);
	validate_volume_any_equivalence(t, &fixture, references);

	ray := simulation.Tree_Ray{origin={-20, 0, 0}, direction={1, 0, 0}, maximum_t=40};
	ray_count, ray_status := simulation.broad_phase_ray_query(
		&fixture.broad_phase, ray, references,
	);
	testing.expect_value(t, ray_status, simulation.Physics_Status.Ok);
	expected_ray_count := 0;
	for leaf_index in 0 ..< fixture.broad_phase.active_tree.leaf_count
	{
		bounds, _ := simulation.tree_get_leaf_bounds(&fixture.broad_phase.active_tree, leaf_index);
		_, hit := simulation.tree_ray_intersection(bounds, simulation.tree_ray_from_local(ray));
		if hit == .Present
		{
			expected_ray_count += 1;
			testing.expect_value(
				t, reference_occurrence_count(
				&reference_storage[0], ray_count,
				fixture.broad_phase.active_leaves.memory[leaf_index],
			),
				1,
			);
		}
	}
	for leaf_index in 0 ..< fixture.broad_phase.static_tree.leaf_count
	{
		bounds, _ := simulation.tree_get_leaf_bounds(&fixture.broad_phase.static_tree, leaf_index);
		_, hit := simulation.tree_ray_intersection(bounds, simulation.tree_ray_from_local(ray));
		if hit == .Present
		{
			expected_ray_count += 1;
			testing.expect_value(
				t, reference_occurrence_count(
				&reference_storage[0], ray_count,
				fixture.broad_phase.static_leaves.memory[leaf_index],
			),
				1,
			);
		}
	}
	testing.expect_value(t, ray_count, expected_ray_count);

	sweep_bounds := math.Bounding_Box{
		min={-0.25, -0.25, -0.25}, max={0.25, 0.25, 0.25},
	};
	sweep_direction := math.Vector3{1, 0, 0};
	sweep_count, sweep_status := simulation.broad_phase_sweep_query(
		&fixture.broad_phase, sweep_bounds, sweep_direction, 40, references,
	);
	testing.expect_value(t, sweep_status, simulation.Physics_Status.Ok);
	expected_sweep_count := 0;
	sweep_ray := simulation.Tree_Ray{direction=sweep_direction, maximum_t=40};
	for leaf_index in 0 ..< fixture.broad_phase.active_tree.leaf_count
	{
		bounds, _ := simulation.tree_get_leaf_bounds(&fixture.broad_phase.active_tree, leaf_index);
		expanded: simulation.Tree_Bounds = {
			min=simulation.tree_position_subtract(bounds.min, simulation.tree_position_from_local(sweep_bounds.max)),
			max=simulation.tree_position_subtract(bounds.max, simulation.tree_position_from_local(sweep_bounds.min)),
		};
		_, hit := simulation.tree_ray_intersection(expanded, simulation.tree_ray_from_local(sweep_ray));
		if hit == .Present
		{
			expected_sweep_count += 1;
			testing.expect_value(
				t, reference_occurrence_count(
				&reference_storage[0], sweep_count,
				fixture.broad_phase.active_leaves.memory[leaf_index],
			),
				1,
			);
		}
	}
	for leaf_index in 0 ..< fixture.broad_phase.static_tree.leaf_count
	{
		bounds, _ := simulation.tree_get_leaf_bounds(&fixture.broad_phase.static_tree, leaf_index);
		expanded: simulation.Tree_Bounds = {
			min=simulation.tree_position_subtract(bounds.min, simulation.tree_position_from_local(sweep_bounds.max)),
			max=simulation.tree_position_subtract(bounds.max, simulation.tree_position_from_local(sweep_bounds.min)),
		};
		_, hit := simulation.tree_ray_intersection(expanded, simulation.tree_ray_from_local(sweep_ray));
		if hit == .Present
		{
			expected_sweep_count += 1;
			testing.expect_value(
				t, reference_occurrence_count(
				&reference_storage[0], sweep_count,
				fixture.broad_phase.static_leaves.memory[leaf_index],
			),
				1,
			);
		}
	}
	testing.expect_value(t, sweep_count, expected_sweep_count);
}

Pair_Visit_Finalize_Context :: struct
{
	counts: [4]i32,
}

pair_visit_noop_visitor :: proc "contextless" (
	user_context: rawptr, worker_index: int, pair: simulation.Broad_Phase_Pair,
) -> simulation.Physics_Status
{
	_ = user_context;
	_ = worker_index;
	_ = pair;
	return .Ok;
}

pair_visit_count_finalize :: proc "contextless" (
	user_context: rawptr, worker_index: int,
) -> simulation.Physics_Status
{
	ctx := (^Pair_Visit_Finalize_Context)(user_context);
	if ctx == nil || worker_index < 0 || worker_index >= len(ctx.counts)
	{
		return .Invalid_Argument;
	}
	ctx.counts[worker_index] += 1;
	return .Ok;
}

@(test)
pair_visit_finalizes_each_active_worker_once :: proc(t: ^testing.T)
{
	fixture: Broad_Phase_Fixture;
	fixture_initialize(t, &fixture);
	defer fixture_dispose(&fixture);

	single: Pair_Visit_Finalize_Context;
	status := simulation.broad_phase_visit_pairs(
		&fixture.broad_phase, pair_visit_noop_visitor, nil, nil,
		pair_visit_count_finalize, &single,
	);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	testing.expect_value(t, single.counts[0], i32(1));
	for worker_index in 1 ..< len(single.counts)
	{
		testing.expect_value(t, single.counts[worker_index], i32(0));
	}

	dispatcher: threading.Thread_Dispatcher;
	testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, 4), threading.Threading_Status.Ok);
	defer threading.thread_dispatcher_shutdown(&dispatcher);
	multi: Pair_Visit_Finalize_Context;
	status = simulation.broad_phase_visit_pairs(
		&fixture.broad_phase, pair_visit_noop_visitor, nil,
		threading.thread_dispatcher_boundary(&dispatcher),
		pair_visit_count_finalize, &multi,
	);
	testing.expect_value(t, status, simulation.Physics_Status.Ok);
	for worker_index in 0 ..< len(multi.counts)
	{
		testing.expect_value(t, multi.counts[worker_index], i32(1));
	}
}

// independent f64 cardinal-axis rotations check the whole sampled interval,
// including intermediate extrema when the endpoint returns to its starting pose
hull_angular_swept_vertex_violation :: proc "contextless" (
	point: math.Vector3, bounds: simulation.Shape_Bounds, angle, expansion: f64,
) -> f64
{
	position: [3]f64 = {f64(point.x), f64(point.y), f64(point.z)};
	minimum: [3]f64 = {f64(bounds.min.x), f64(bounds.min.y), f64(bounds.min.z)};
	maximum: [3]f64 = {f64(bounds.max.x), f64(bounds.max.y), f64(bounds.max.z)};
	worst_violation: f64 = 0;
	for axis: int = 0; axis < 3; axis += 1
	{
		i: int = (axis + 1) % 3;
		j: int = (axis + 2) % 3;
		for sample: int = 0; sample <= 64; sample += 1
		{
			phase: f64 = angle * f64(sample) / 64;
			cosine: f64 = core_math.cos(phase);
			sine: f64 = core_math.sin(phase);
			rotated: [3]f64 = position;
			rotated[i] = cosine * position[i] - sine * position[j];
			rotated[j] = sine * position[i] + cosine * position[j];
			for component: int = 0; component < 3; component += 1
			{
				worst_violation = max(worst_violation,
					minimum[component] - expansion - rotated[component],
					rotated[component] - maximum[component] - expansion,
				);
			}
		}
	}
	return worst_violation;
}

@(test)
hull_angular_bounds_scalar_wide_cover_offset_origin :: proc(t: ^testing.T)
{
	pool: memory.Buffer_Pool;
	prepare_pool(t, &pool);
	defer _ = memory.buffer_pool_dispose(&pool);
	corners: [8]math.Vector3 = {
		{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
		{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1},
	};
	face_starts: [6]i32 = {0, 4, 8, 12, 16, 20};
	face_indices: [24]i32 = {
		0, 3, 2, 1, 4, 5, 6, 7, 0, 4, 7, 3,
		1, 2, 6, 5, 0, 1, 5, 4, 3, 7, 6, 2,
	};
	offsets: [8]math.Vector3 = {{}, {8, 0, 0}, {}, {0, -4, 2}, {1, 0, 0}, {0.25, 0, 0}, {0, 0, 32}, {}};
	extents: [8]math.Vector3 = {{1, 1, 1}, {0.2, 0.4, 0.1}, {2, 0.001, 0.3}, {0.02, 0.05, 0.01}, {1, 0.1, 0.3}, {1, 1, 1}, {0.3, 0.002, 1}, {0.0001, 0.0002, 0.0003}};
	hulls: [8]simulation.Convex_Hull;
	defer
	{
		for lane: int = 0; lane < len(hulls); lane += 1
		{
			_ = simulation.convex_hull_dispose(&hulls[lane], &pool);
		}
	}
	bounds: [8]simulation.Shape_Bounds;
	oriented_points: [8][8]math.Vector3;
	radii: wide.F32x8;
	caps: wide.F32x8;
	for lane: int = 0; lane < len(hulls); lane += 1
	{
		points: [8]math.Vector3;
		for index: int = 0; index < len(points); index += 1
		{
			points[index] = {
				corners[index].x * extents[lane].x + offsets[lane].x,
				corners[index].y * extents[lane].y + offsets[lane].y,
				corners[index].z * extents[lane].z + offsets[lane].z,
			};
		}
		testing.expect_value(t, simulation.convex_hull_create(
			&hulls[lane], raw_data(points[:]), len(points), raw_data(face_starts[:]), len(face_starts),
			raw_data(face_indices[:]), len(face_indices), &pool,
		), simulation.Physics_Status.Ok);
		orientation: math.Quaternion = math.quaternion_from_axis_angle({0.6, 0.8, 0}, f32(lane) * 0.17);
		bounds[lane] = simulation.convex_hull_bounds(&hulls[lane], orientation);
		radii = simd.replace(radii, lane, bounds[lane].maximum_radius);
		caps = simd.replace(caps, lane, bounds[lane].maximum_angular_expansion);
		for index: int = 0; index < len(points); index += 1
		{
			oriented_points[lane][index] = math.quaternion_transform(points[index], orientation);
		}
	}
	angles: [16]f32 = {0, 1e-6, 0.01, 0.25, core_math.PI / 4, core_math.PI / 3 - 1e-4, core_math.PI / 3, core_math.PI / 3 + 1e-4,
		1.2, core_math.PI / 2, 2, core_math.PI - 1e-4, core_math.PI, 4, 2 * core_math.PI, 8 * core_math.PI};
	timesteps: [3]f32 = {1, 1.0 / 60.0, 2};
	for timestep_index: int = 0; timestep_index < len(timesteps); timestep_index += 1
	{
		dt: f32 = timesteps[timestep_index];
		for angle_index: int = 0; angle_index < len(angles); angle_index += 1
		{
			speeds: wide.F32x8;
			for lane: int = 0; lane < len(hulls); lane += 1
			{
				speeds = simd.replace(speeds, lane, angles[(angle_index + lane) % len(angles)] / dt);
			}
			expansions: wide.F32x8 = simulation.broad_phase_angular_bounds_expansion_wide(speeds, dt, radii, caps);
			universal_expansions: wide.F32x8 = simulation.broad_phase_angular_bounds_expansion_wide(
				speeds, dt, radii, simd.mul(radii, wide.F32x8(2)),
			);
			for lane: int = 0; lane < len(hulls); lane += 1
			{
				speed: f32 = simd.extract(speeds, lane);
				angle: f64 = f64(speed) * f64(dt);
				expansion: f32 = simulation.broad_phase_angular_bounds_expansion(
					speed, dt, bounds[lane].maximum_radius, bounds[lane].maximum_angular_expansion,
				);
				sweep_expansion: f32 = simulation.sweep_angular_bounds_expansion(
					speed, dt, bounds[lane].maximum_radius, bounds[lane].maximum_angular_expansion,
				);
				tolerance: f64 = 32 * f64(core_math.F32_EPSILON) * f64(bounds[lane].maximum_radius);
				testing.expectf(t, abs(f64(expansion) - f64(sweep_expansion)) <= tolerance,
					"broadphase/sweep mismatch lane=%d angle=%g", lane, angle);
				testing.expectf(t, abs(f64(expansion) - f64(simd.extract(expansions, lane))) <= tolerance,
					"scalar/wide mismatch lane=%d angle=%g", lane, angle);
				// this deliberately supplies 2R independently of the hull cap, so a
				// broken hull cap cannot conceal the old pi/3 clamp's failure
				exact_chord: f64 = 2 * f64(bounds[lane].maximum_radius) * core_math.sin(min(angle, core_math.PI) / 2);
				testing.expectf(t, f64(simd.extract(universal_expansions, lane)) + tolerance >= exact_chord,
					"universal chord underbound lane=%d angle=%g", lane, angle);
				worst_violation: f64 = 0;
				for point_index: int = 0; point_index < len(oriented_points[lane]); point_index += 1
				{
					point: math.Vector3 = oriented_points[lane][point_index];
					worst_violation = max(worst_violation, hull_angular_swept_vertex_violation(
						point, bounds[lane], angle, f64(expansion),
					));
				}
				testing.expectf(t, worst_violation <= tolerance,
					"swept vertex underbound lane=%d angle=%g expansion=%g violation=%g tolerance=%g",
					lane, angle, expansion, worst_violation, tolerance);
			}
		}
	}
}

@(test)
angular_chord_bounds_preserve_small_angles_and_large_radii :: proc(t: ^testing.T)
{
	radii: wide.F32x8 = {1e-20, 1e-10, 1, 1e10, 1e20, 1e30, 3, 1000};
	caps: wide.F32x8 = simd.mul(radii, wide.F32x8(2));
	// the first two angles have squares below the f32 representable range
	angles: [12]f32 = {0, 1e-30, 1e-23, 1e-10, 0.001, 0.1, core_math.PI / 3, core_math.PI / 2, 2, core_math.PI, 2 * core_math.PI, 1000};
	for angle_index: int = 0; angle_index < len(angles); angle_index += 1
	{
		angle: f32 = angles[angle_index];
		wide_value: wide.F32x8 = simulation.broad_phase_angular_bounds_expansion_wide(wide.F32x8(angle), 1, radii, caps);
		for lane: int = 0; lane < wide.PRODUCTION_LANE_COUNT; lane += 1
		{
			radius: f32 = simd.extract(radii, lane);
			cap: f32 = simd.extract(caps, lane);
			scalar: f32 = simulation.broad_phase_angular_bounds_expansion(angle, 1, radius, cap);
			sweep_expansion: f32 = simulation.sweep_angular_bounds_expansion(angle, 1, radius, cap);
			exact: f64 = 2 * f64(radius) * core_math.sin(min(f64(angle), core_math.PI) / 2);
			// permit a few subnormal ulps, not an absolute tolerance scaled by R
			// that would hide a lost small-angle displacement on a large hull
			tolerance: f64 = max(16 * f64(core_math.F32_EPSILON) * exact, 4e-45);
			testing.expectf(t, abs(f64(scalar) - f64(sweep_expansion)) <= tolerance,
				"broadphase/sweep chord mismatch radius=%g angle=%g", radius, angle);
			testing.expectf(t, f64(scalar) + tolerance >= exact && f64(scalar) <= f64(cap),
				"chord range failure radius=%g angle=%g actual=%g exact=%g", radius, angle, scalar, exact);
			testing.expectf(t, abs(f64(scalar) - f64(simd.extract(wide_value, lane))) <= tolerance,
				"scalar/wide mismatch radius=%g angle=%g", radius, angle);
		}
	}
}

// independent f64 geometry for both producer-only and stored broadphase bounds
triangle_motion_bounds_violation :: proc "contextless" (
	triangle: simulation.Triangle, start_angle: f32, axis: linalg.Vector3f64,
	speed, dt: f32, position, linear: math.Vector3, bounds: math.Bounding_Box,
) -> f64
{
	vertices: [3]math.Vector3 = {triangle.a, triangle.b, triangle.c};
	minimum: linalg.Vector3f64 = {f64(bounds.min.x), f64(bounds.min.y), f64(bounds.min.z)};
	maximum: linalg.Vector3f64 = {f64(bounds.max.x), f64(bounds.max.y), f64(bounds.max.z)};
	initial: linalg.Matrix3f64 = linalg.matrix3_rotate_f64(f64(start_angle), {0, 0, 1});
	worst: f64 = 0;
	for sample: int = 0; sample <= 64; sample += 1
	{
		time: f64 = f64(dt) * f64(sample) / 64;
		rotation: linalg.Matrix3f64 = linalg.matrix3_rotate_f64(f64(speed) * time, axis) * initial;
		translation: linalg.Vector3f64 = {f64(position.x) + f64(linear.x) * time, f64(position.y) + f64(linear.y) * time, f64(position.z) + f64(linear.z) * time};
		for index: int = 0; index < len(vertices); index += 1
		{
			vertex: math.Vector3 = vertices[index];
			rotated: linalg.Vector3f64 = rotation * linalg.Vector3f64{f64(vertex.x), f64(vertex.y), f64(vertex.z)} + translation;
			for component: int = 0; component < 3; component += 1
			{
				worst = max(worst, minimum[component] - rotated[component], rotated[component] - maximum[component]);
			}
		}
	}
	return worst;
}

@(test)
triangle_angular_caps_match_scalar_across_wide_paths :: proc(t: ^testing.T)
{
	fixture: Broad_Phase_Fixture;
	fixture_initialize(t, &fixture);
	defer fixture_dispose(&fixture);
	triangles: [wide.PRODUCTION_LANE_COUNT]simulation.Triangle;
	shapes: [wide.PRODUCTION_LANE_COUNT]simulation.Typed_Index;
	for lane: int = 0; lane < len(triangles); lane += 1
	{
		offset: math.Vector3 = {8 + f32(lane), f32(lane) * 0.25, 0};
		if lane % 3 == 2
		{
			offset = {};
		}
		triangles[lane] = {
			a=math.vector3_add(offset, {0, -0.25, 0}),
			b=math.vector3_add(offset, {0.25 + f32(lane) * 0.125, 0.25, f32(lane) * 0.125}),
			c=math.vector3_add(offset, {-0.25, 0.25, 0}),
		};
		status: simulation.Physics_Status;
		shapes[lane], status = simulation.shape_registry_add(&fixture.registry, simulation.TRIANGLE_TYPE_ID, &triangles[lane]);
		testing.expect_value(t, status, simulation.Physics_Status.Ok);
	}
	counts: [4]int = {1, 3, 7, 8};
	angles: [6]f32 = {0, 0.015, core_math.PI / 2, core_math.PI, 2 * core_math.PI, 7 * core_math.PI};
	timesteps: [3]f32 = {0, 1.0 / 60.0, 1};
	axes: [2]linalg.Vector3f64 = {{0, 0, 1}, {0.6, 0.8, 0}};
	linear: math.Vector3 = {0.3, -0.2, 0.1};
	for route: int = 0; route < 2; route += 1
	{
		// the scattered route really traverses noncontiguous bodies among sphere controls
		for index: int = 0; index < fixture.body_count; index += 1
		{
			testing.expect_value(t, simulation.bodies_set_shape(&fixture.bodies, fixture.body_handles[index], fixture.shape), simulation.Physics_Status.Ok);
		}
		body_indices: [wide.PRODUCTION_LANE_COUNT]i32 = {0, 1, 2, 3, 4, 5, 6, 7};
		if route == 1
		{
			body_indices = {14, 2, 10, 0, 12, 4, 8, 6};
		}
		orientation: wide.Quaternion_Wide;
		position: wide.Vector3_Wide;
		velocity: simulation.Body_Velocity_Wide;
		for lane: int = 0; lane < len(body_indices); lane += 1
		{
			description: simulation.Body_Description = body_description({f32(lane) * 32, 5, -3}, shapes[lane]);
			description.pose.orientation = math.quaternion_from_axis_angle({0, 0, 1}, f32(lane) * 0.17);
			description.collidable.maximum_speculative_margin = 64;
			description.velocity.linear = linear;
			testing.expect_value(t, simulation.bodies_apply_description(&fixture.bodies, fixture.body_handles[body_indices[lane]], &description), simulation.Physics_Status.Ok);
			wide.quaternion_wide_write_slot(&orientation, lane, description.pose.orientation);
			wide.vector3_wide_write_slot(&position, lane, description.pose.position);
			wide.vector3_wide_write_slot(&velocity.linear, lane, linear);
		}
		active: ^simulation.Body_Set = &fixture.bodies.sets.memory[simulation.BODIES_ACTIVE_SET_INDEX];
		for count_index: int = 0; count_index < len(counts); count_index += 1
		{
			count: int = counts[count_index];
			minimum, maximum: wide.Vector3_Wide;
			radii, caps: wide.F32x8;
			if route == 0
			{
				supported: simulation.Reference_State;
				minimum, maximum, radii, caps, supported = simulation.broad_phase_compute_contiguous_primitive_bounds_wide(&fixture.broad_phase, 0, count, simulation.TRIANGLE_TYPE_ID, orientation);
				testing.expect_value(t, supported, simulation.Reference_State.Present);
			}
			else
			{
				status: simulation.Physics_Status;
				minimum, maximum, radii, caps, status = simulation.broad_phase_compute_type_bounds_wide(&fixture.broad_phase, &body_indices, count, simulation.TRIANGLE_TYPE_ID, orientation);
				testing.expect_value(t, status, simulation.Physics_Status.Ok);
			}
			for timestep: int = 0; timestep < len(timesteps); timestep += 1
			{
				dt: f32 = timesteps[timestep];
				for angle_index: int = 0; angle_index < len(angles); angle_index += 1
				{
					speed: f32 = angles[angle_index];
					if dt > 0
					{
						speed /= dt;
					}
					for lane: int = 0; lane < len(body_indices); lane += 1
					{
						axis: linalg.Vector3f64 = axes[lane & 1];
						wide.vector3_wide_write_slot(&velocity.angular, lane, {f32(axis[0]) * speed, f32(axis[1]) * speed, f32(axis[2]) * speed});
					}
					expansions: wide.F32x8 = simulation.broad_phase_angular_bounds_expansion_wide(wide.vector3_wide_length(velocity.angular), dt, radii, caps);
					previous: [32]math.Bounding_Box;
					previous_margins: [32]f32;
					for index: int = 0; index < fixture.body_count; index += 1
					{
						status: simulation.Physics_Status;
						previous[index], status = simulation.tree_get_leaf_bounds(&fixture.broad_phase.active_tree, int(active.collidables.memory[index].broad_phase_index));
						testing.expect_value(t, status, simulation.Physics_Status.Ok);
						previous_margins[index] = active.collidables.memory[index].speculative_margin;
					}
					if route == 0
					{
						testing.expect_value(t, simulation.broad_phase_predict_contiguous_primitive_bundle(&fixture.broad_phase, 0, count, simulation.TRIANGLE_TYPE_ID, dt, position, orientation, velocity), simulation.Physics_Status.Ok);
					}
					else
					{
						testing.expect_value(t, simulation.broad_phase_predict_bounds_motion_batch(&fixture.broad_phase, &body_indices, count, simulation.TRIANGLE_TYPE_ID, dt, position, orientation, velocity), simulation.Physics_Status.Ok);
					}
					for index: int = 0; index < fixture.body_count; index += 1
					{
						selected: simulation.Reference_State = .Missing;
						for lane: int = 0; lane < count; lane += 1
						{
							if int(body_indices[lane]) == index
							{
								selected = .Present;
							}
						}
						if selected == .Missing
						{
							bounds: math.Bounding_Box;
							status: simulation.Physics_Status;
							bounds, status = simulation.tree_get_leaf_bounds(&fixture.broad_phase.active_tree, int(active.collidables.memory[index].broad_phase_index));
							testing.expect_value(t, status, simulation.Physics_Status.Ok);
							testing.expect_value(t, bounds, previous[index]);
							testing.expect_value(t, active.collidables.memory[index].speculative_margin, previous_margins[index]);
						}
					}
					for lane: int = 0; lane < count; lane += 1
					{
						start_angle: f32 = f32(lane) * 0.17;
						scalar: simulation.Shape_Bounds = simulation.triangle_bounds(triangles[lane], math.quaternion_from_axis_angle({0, 0, 1}, start_angle));
						tolerance: f64 = 64 * f64(core_math.F32_EPSILON) * max(1, f64(scalar.maximum_radius) + f64(lane * 32));
						scalar_expansion: f32 = simulation.broad_phase_angular_bounds_expansion(speed, dt, scalar.maximum_radius, scalar.maximum_angular_expansion);
						wide_expansion: f32 = simd.extract(expansions, lane);
						testing.expect(t, abs(f64(simd.extract(radii, lane)) - f64(scalar.maximum_radius)) <= tolerance);
						testing.expect(t, abs(f64(simd.extract(caps, lane)) - f64(scalar.maximum_angular_expansion)) <= tolerance);
						testing.expect(t, abs(f64(wide_expansion) - f64(scalar_expansion)) <= tolerance);
						wide_min: math.Vector3 = wide.vector3_wide_read_slot(minimum, lane);
						wide_max: math.Vector3 = wide.vector3_wide_read_slot(maximum, lane);
						testing.expect(t, f64(math.vector3_length(math.vector3_subtract(wide_min, scalar.min))) <= tolerance);
						testing.expect(t, f64(math.vector3_length(math.vector3_subtract(wide_max, scalar.max))) <= tolerance);
						extent: math.Vector3 = {wide_expansion, wide_expansion, wide_expansion};
						wide_bounds: math.Bounding_Box = {min=math.vector3_subtract(wide_min, extent), max=math.vector3_add(wide_max, extent)};
						violation: f64 = triangle_motion_bounds_violation(triangles[lane], start_angle, axes[lane & 1], speed, dt, {}, {}, wide_bounds);
						testing.expectf(t, violation <= tolerance, "wide route=%d count=%d lane=%d dt=%g angle=%g violation=%g", route, count, lane, dt, angles[angle_index], violation);
						stored: math.Bounding_Box;
						status: simulation.Physics_Status;
						stored, status = simulation.tree_get_leaf_bounds(&fixture.broad_phase.active_tree, int(active.collidables.memory[body_indices[lane]].broad_phase_index));
						testing.expect_value(t, status, simulation.Physics_Status.Ok);
						violation = triangle_motion_bounds_violation(triangles[lane], start_angle, axes[lane & 1], speed, dt, wide.vector3_wide_read_slot(position, lane), linear, stored);
						testing.expectf(t, violation <= tolerance, "stored route=%d count=%d lane=%d dt=%g angle=%g violation=%g", route, count, lane, dt, angles[angle_index], violation);
					}
				}
			}
		}
		// non-triangle switch cases remain unchanged on both actual producer paths
		control_indices: [wide.PRODUCTION_LANE_COUNT]i32 = {16, 17, 0, 0, 0, 0, 0, 0};
		control_min, control_max: wide.Vector3_Wide;
		control_radii, control_caps: wide.F32x8;
		if route == 0
		{
			supported: simulation.Reference_State;
			control_min, control_max, control_radii, control_caps, supported = simulation.broad_phase_compute_contiguous_primitive_bounds_wide(&fixture.broad_phase, 16, 2, simulation.SPHERE_TYPE_ID, orientation);
			testing.expect_value(t, supported, simulation.Reference_State.Present);
		}
		else
		{
			status: simulation.Physics_Status;
			control_min, control_max, control_radii, control_caps, status = simulation.broad_phase_compute_type_bounds_wide(&fixture.broad_phase, &control_indices, 2, simulation.SPHERE_TYPE_ID, orientation);
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
		}
		for lane: int = 0; lane < 2; lane += 1
		{
			testing.expect_value(t, simd.extract(control_radii, lane), f32(1));
			testing.expect_value(t, simd.extract(control_caps, lane), f32(0));
			testing.expect_value(t, wide.vector3_wide_read_slot(control_min, lane), math.Vector3{-1, -1, -1});
			testing.expect_value(t, wide.vector3_wide_read_slot(control_max, lane), math.Vector3{1, 1, 1});
		}
		// a zero discrete speculative-margin limit must still suppress motion expansion
		for lane: int = 0; lane < len(body_indices); lane += 1
		{
			active.collidables.memory[body_indices[lane]].maximum_speculative_margin = 0;
			active.collidables.memory[body_indices[lane]].continuity = simulation.continuous_detection_discrete();
		}
		if route == 0
		{
			testing.expect_value(t, simulation.broad_phase_predict_contiguous_primitive_bundle(&fixture.broad_phase, 0, len(body_indices), simulation.TRIANGLE_TYPE_ID, 1, position, orientation, velocity), simulation.Physics_Status.Ok);
		}
		else
		{
			testing.expect_value(t, simulation.broad_phase_predict_bounds_motion_batch(&fixture.broad_phase, &body_indices, len(body_indices), simulation.TRIANGLE_TYPE_ID, 1, position, orientation, velocity), simulation.Physics_Status.Ok);
		}
		for lane: int = 0; lane < len(body_indices); lane += 1
		{
			scalar: simulation.Shape_Bounds = simulation.triangle_bounds(triangles[lane], math.quaternion_from_axis_angle({0, 0, 1}, f32(lane) * 0.17));
			stored: math.Bounding_Box;
			status: simulation.Physics_Status;
			stored, status = simulation.tree_get_leaf_bounds(&fixture.broad_phase.active_tree, int(active.collidables.memory[body_indices[lane]].broad_phase_index));
			testing.expect_value(t, status, simulation.Physics_Status.Ok);
			translation: math.Vector3 = wide.vector3_wide_read_slot(position, lane);
			testing.expect(t, math.vector3_length(math.vector3_subtract(stored.min, math.vector3_add(translation, scalar.min))) <= 1e-4);
			testing.expect(t, math.vector3_length(math.vector3_subtract(stored.max, math.vector3_add(translation, scalar.max))) <= 1e-4);
			testing.expect_value(t, active.collidables.memory[body_indices[lane]].speculative_margin, f32(0));
		}
	}
}
