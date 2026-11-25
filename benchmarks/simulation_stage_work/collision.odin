package simulation_stage_work

import memory "entasis:memory"
import threading "entasis:threading"

import "base:runtime"
import "core:time"
import physics "entasis:physics"
import sim "entasis:internal/simulation"

stage_timestep :: proc "contextless" (
	user_context: rawptr, simulation: ^sim.Simulation, dt: f32,
	dispatcher: ^threading.Thread_Dispatcher_Boundary,
) -> sim.Physics_Status
{
	context = runtime.default_context();
	run: ^Run = (^Run)(user_context);
	run.simulation = simulation;
	if run.frame_index == WARMUP_FRAMES
	{
		run.pool_before = memory.buffer_pool_total_allocated_byte_count(simulation.pool);
		run.worker_before = worker_capacity(dispatcher);
	}
	if run.options.fixture in BREACH_FIXTURES
	{
		if status := breach_prescribe(run, simulation); status != .Ok
		{
			return status;
		}
	}
	else
	{
		prescribe(run, simulation, run.frame_index);
	}
	status: sim.Physics_Status = sim.simulation_predict_bounding_boxes(simulation, dt, dispatcher);
	if status != .Ok
	{
		return status;
	}
	if run.options.stage == .Pair_Traversal || run.options.stage == .Narrow_Phase
	{
		status = sim.broad_phase_update(&simulation.broad_phase, dispatcher);
		if status != .Ok
		{
			return status;
		}
	}
	pairs_reset(&run.pairs);
	start: time.Tick = time.tick_now();
	switch run.options.stage
	{
	case .Tree_Update:
		status = sim.broad_phase_update(&simulation.broad_phase, dispatcher);
	case .Pair_Traversal:
		status = sim.broad_phase_visit_pairs(&simulation.broad_phase, pair_collect, &run.pairs, dispatcher);
	case .Narrow_Phase:
		status = sim.narrow_phase_execute(&simulation.narrow_phase, dispatcher, dt);
	case .Collision:
		status = sim.simulation_collision_detection(simulation, dt, dispatcher);
	}
	elapsed: time.Duration = time.tick_diff(start, time.tick_now());
	if status != .Ok
	{
		return status;
	}
	if run.options.stage != .Pair_Traversal
	{
		status = sim.broad_phase_visit_pairs(&simulation.broad_phase, pair_collect, &run.pairs, dispatcher);
		if status != .Ok
		{
			return status;
		}
	}
	if run.options.fixture in BREACH_FIXTURES
	{
		run.last_ms = f64(elapsed)/1e6;
		// the public solver contact reader requires an idle world
		simulation.step_index += 1;
		return .Ok;
	}
	status = observe(run, simulation, run.frame_index);
	if run.frame_index >= WARMUP_FRAMES
	{
		run.elapsed_ms += f64(elapsed)/1e6;
		run.completed += 1;
		run.pair_count += i64(run.last_pairs);
		run.manifold_count += i64(run.last_manifolds);
		if status != .Ok
		{
			run.failures += 1;
			if run.first_failure == 0
			{
				run.first_failure = run.frame_index+1;
			}
		}
	}
	else if status != .Ok
	{
		return status;
	}
	run.pool_after = memory.buffer_pool_total_allocated_byte_count(simulation.pool);
	run.worker_after = worker_capacity(dispatcher);
	run.frame_index += 1;
	simulation.step_index += 1;
	return .Ok;
}

run_step :: proc(run: ^Run) -> physics.Status
{
	status := physics.world_step(run_world(run), TIMESTEP);
	if status != .Ok || run.options.fixture not_in BREACH_FIXTURES
	{
		return status;
	}
	boundary: Breach_Point_Quality;
	boundary, status = breach_observe(run);
	if status != .Ok
	{
		return status;
	}
	violated := boundary == .Buried || boundary == .Outside_Geometry;
	if violated && run.first_failure == 0
	{
		run.first_failure = run.frame_index+1;
	}
	if run.frame_index < WARMUP_FRAMES
	{
		if violated
		{
			run.warmup_failures += 1;
		}
	}
	else
	{
		run.durations_ms[run.completed] = run.last_ms;
		run.elapsed_ms += run.last_ms;
		run.completed += 1;
		run.pair_count += i64(run.last_pairs);
		run.manifold_count += i64(run.last_manifolds);
		run.contact_points += i64(run.breach.last_points);
		if violated
		{
			run.failures += 1;
		}
	}
	run.pool_after = memory.buffer_pool_total_allocated_byte_count(run.simulation.pool);
	dispatcher, read := physics.world_borrow_dispatcher(run_world(run));
	if read != .Ok
	{
		return read;
	}
	run.worker_after = worker_capacity(dispatcher);
	run.frame_index += 1;
	return .Ok;
}
