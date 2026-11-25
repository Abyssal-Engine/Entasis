package precision_snapshots_tests

import "base:runtime"
import "core:mem"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Fallible_Mutation_Allocation :: struct
{
	tracker: ^mem.Tracking_Allocator,
	requests, reject_at: int,
}

@(private)
fallible_mutation_allocate :: proc(
	data: rawptr, mode: mem.Allocator_Mode, size, alignment: int,
	old_memory: rawptr, old_size: int, location: runtime.Source_Code_Location = #caller_location,
) -> ([]byte, mem.Allocator_Error)
{
	state: ^Fallible_Mutation_Allocation = (^Fallible_Mutation_Allocation)(data);
	if mode == .Alloc || mode == .Alloc_Non_Zeroed || mode == .Resize || mode == .Resize_Non_Zeroed
	{
		state.requests += 1;
		if state.reject_at > 0 && state.requests >= state.reject_at
		{
			return nil, .Out_Of_Memory;
		}
	}
	backing: mem.Allocator = mem.tracking_allocator(state.tracker);
	return backing.procedure(backing.data, mode, size, alignment, old_memory, old_size, location);
}

@(test)
global_state_batch_wake_allocation_failure_preserves_reported_prefix :: proc(t: ^testing.T)
{
	failures, successes: int;
	for fail_after in 1 ..= 32
	{
		scene: Scene;
		allocator: Fallible_Mutation_Allocation = {tracker=&scene.tracker};
		scene_initialize(t, &scene, 16, 1, 1, {procedure=fallible_mutation_allocate, data=&allocator}, 128);
		position: physics.Global_Position = {1e9 + 0.001953125, -1e9 + 0.125, 1e9};
		first: physics.Body_Handle = add_body(t, &scene, position, {});
		second: physics.Body_Handle = add_body(t, &scene, position, scene.sphere);
		sleep_body(t, &scene, second);
		set_index: i32 = scene.simulation.bodies.handle_to_location.memory[second.value].set_index;
		capacity: int = int(scene.simulation.bodies.sets.memory[0].dynamics_state.length);
		for index in 1 ..< capacity
		{
			add_body(t, &scene, {f64(index) * 4, 0, 0}, scene.sphere);
		}
		handles: [2]physics.Body_Handle = {first, second};
		states: [2]physics.Global_Body_State;
		counts, status := physics.world_export_global_states(&scene.world, {bodies=handles[:]}, {bodies=states[:]});
		testing.expect_value(t, status, physics.Status.Ok);
		states[0].pose.position.x += 0.001953125;
		states[1].pose.position.x += 0.00390625;
		allocator.reject_at = allocator.requests + fail_after;
		counts, status = physics.world_apply_global_states(&scene.world, {bodies=handles[:]}, {bodies=states[:]});
		allocator.reject_at = 0;
		testing.expect(t, status == .Ok || status == .Capacity_Missing);
		testing.expect_value(t, scene.simulation.state, simulation.Simulation_State.Ready);
		expect_body_position(t, &scene, first, states[0].pose.position);
		if status == .Ok
		{
			successes += 1;
			testing.expect_value(t, counts.bodies, 2);
			expect_body_position(t, &scene, second, states[1].pose.position);
		}
		else
		{
			failures += 1;
			testing.expect_value(t, counts.bodies, 1);
			expect_body_position(t, &scene, second, position);
			testing.expect_value(t, scene.simulation.bodies.handle_to_location.memory[second.value].set_index, set_index);
			counts, status = physics.world_apply_global_states(&scene.world, {bodies=handles[1:]}, {bodies=states[1:]});
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, counts.bodies, 1);
			expect_body_position(t, &scene, second, states[1].pose.position);
		}
		scene_dispose(t, &scene);
	}
	testing.expect(t, failures > 0 && successes > 0);
}
