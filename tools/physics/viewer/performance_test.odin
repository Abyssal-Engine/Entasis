#+test
package physics_viewer

import "core:mem"
import "core:testing"
import "core:time"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
performance_live_samples_preserve_step_peaks_and_frame_units :: proc(t: ^testing.T)
{
	// the preceding presentation supplies each elapsed interval. skip startup,
	// keep a backlog through a slow step and observe it drain on the next one
	{
		dt :: 1.0/64.0;
		step_time :: time.Second/64;
		live: scenarios.Session = {axis=.Physics, timestep=dt, recipe={input=.Live}};
		v: Viewer = {mode=.Live, live=&live, cursor={playback=.Running, speed=3}, performance={collecting=.Available}};
		performance_record_live_progress(&v, 10);
		testing.expect_value(t, v.performance.live_progress.samples, 0);
		v.performance.frames = 1;
		v.performance.frame_started = time.tick_now();
		live.tick, v.cursor.accumulator = 5, dt/2;
		performance_record_live_progress(&v, 5*dt);
		v.performance.frames += 1;
		v.performance.frame_started = time.tick_add(v.performance.frame_started, 3*step_time);
		live.tick, v.cursor.accumulator = 6, 2.5*dt;
		performance_record_live_progress(&v, 3*dt);
		v.performance.frames += 1;
		v.performance.frame_started = time.tick_add(v.performance.frame_started, step_time/2);
		live.tick, v.cursor.accumulator = 9, 0;
		performance_record_live_progress(&v, dt/2);
		clock: Performance_Live_Progress = v.performance.live_progress;
		testing.expect_value(t, clock.samples, 3);
		testing.expect_value(t, clock.initial_tick, 5);
		testing.expect_value(t, clock.final_tick, 9);
		testing.expect_value(t, clock.timestep, f64(dt));
		testing.expect_value(t, clock.initial_debt, f64(dt/2));
		testing.expect_value(t, clock.final_debt, f64(0));
		testing.expect_value(t, clock.credited, f64(3.5*dt));
		testing.expect_value(t, clock.wall, 3*step_time+step_time/2);
		v.cursor.playback = .Paused;
		performance_record_live_progress(&v, 1);
		testing.expect_value(t, v.performance.live_progress, Performance_Live_Progress{});
	}
	p: Performance;
	timing: scenarios.Step_Timing = {availability=.Available, workers=1, iterations=1, substeps=4};
	performance_reset_values(&p, timing);
	testing.expect_value(t, p.snapshot.availability, scene.Availability.Available);
	testing.expect_value(t, p.snapshot.physics.calls, u64(0));
	testing.expect_value(t, p.snapshot.workers, i32(1));
	testing.expect_value(t, p.snapshot.iterations, i32(1));
	testing.expect_value(t, p.snapshot.substeps, i32(4));
	// quarter-speed playback can render four frames for one native step. frame
	// samples remain wall durations. native averages count only actual steps
	{
		context.allocator = mem.panic_allocator();
		for frame in 0 ..< 4
		{
			performance_begin_sample(&p, u64(timing.tick), .Running, .Active);
			performance_add_stage(&p.input, time.Duration(frame+1)*500*time.Microsecond, u64(timing.tick), p.collecting);
			if frame == 3
			{
				timing.tick, timing.physics_ns = 1, 2_000_000;
				performance_record_step(&p, timing, 1, 3*time.Millisecond);
			}
			performance_record_frame(&p, 100*time.Millisecond, u64(timing.tick), 0, .Active, .Running);
		}
	}
	testing.expect_value(t, p.snapshot.frame.calls, u64(4));
	testing.expect_value(t, p.snapshot.frame.total_ns, i64(400*time.Millisecond));
	testing.expect_value(t, p.snapshot.input.calls, u64(4));
	testing.expect_value(t, p.snapshot.input.total_ns, i64(5*time.Millisecond));
	testing.expect_value(t, p.snapshot.input.worst_ns, i64(2*time.Millisecond));
	testing.expect_value(t, p.worst_frame.input, Performance_Frame_Stage{calls=1, total=500*time.Microsecond});
	testing.expect_value(t, p.snapshot.physics.calls, u64(1));
	testing.expect_value(t, p.snapshot.physics.total_ns, i64(2*time.Millisecond));
	testing.expect_value(t, p.snapshot.simulation.total_ns, i64(3*time.Millisecond));
	testing.expect_value(t, p.snapshot.cut.calls, u64(0));
	previous: Performance_Snapshot = p.snapshot;
	// the impact frame includes an earlier update, the hit and two later
	// updates. individual native peaks remain separate from the frame totals
	{
		context.allocator = mem.panic_allocator();
		performance_begin_sample(&p, 1, .Running, .Active);
		performance_add_stage(&p.input, 3*time.Millisecond, 1, p.collecting);
		for step in 2 ..= 5
		{
			timing.tick = step;
			timing.physics_ns = i64(step)*1_000_000;
			timing.cut_ns = 0;
			if step == 3
			{
				timing.impact_tick, timing.cut_count, timing.cut_ns = 3, 1, 7_000_000;
			}
			if step == 5
			{
				timing.cut_count = 2;
			}
			elapsed: [4]time.Duration = {4*time.Millisecond, 10*time.Millisecond, 12*time.Millisecond, 7*time.Millisecond};
			performance_record_step(&p, timing, u64(step), elapsed[step-2]);
		}
	}
	testing.expect_value(t, p.snapshot, previous);
	testing.expect_value(t, p.impact_available, scene.Availability.Unavailable);
	testing.expect_value(t, p.snapshot.impact_available, scene.Availability.Unavailable);
	testing.expect_value(t, p.step.frame_calls, u64(4));
	testing.expect_value(t, p.step.frame_total, 33*time.Millisecond);
	testing.expect_value(t, p.physics.frame_calls, u64(4));
	testing.expect_value(t, p.physics.frame_total, 14*time.Millisecond);
	// a zero-resolution timer still names a genuine second cut event
	testing.expect_value(t, p.cut.calls, u64(2));
	testing.expect_value(t, p.cut.frame_calls, u64(2));
	testing.expect_value(t, p.cut.frame_total, 7*time.Millisecond);
	{
		context.allocator = mem.panic_allocator();
		for call in 1 ..= 4
		{
			performance_add_stage(&p.reconcile, time.Duration(call)*time.Millisecond, u64(call+1), p.collecting);
		}
		performance_add_stage(&p.render, 3*time.Millisecond, 5, p.collecting);
		performance_add_stage(&p.present, 4*time.Millisecond, 5, p.collecting);
	}
	testing.expect_value(t, p.snapshot, previous);
	testing.expect_value(t, p.impact_available, scene.Availability.Unavailable);
	{
		context.allocator = mem.panic_allocator();
		// running and below the refresh interval: the completed impact frame
		// itself must publish these late render/present observations
		performance_record_frame(&p, 50*time.Millisecond, 5, 2, .Active, .Running);
	}
	testing.expect_value(t, p.snapshot.physics.calls, u64(5));
	testing.expect_value(t, p.snapshot.simulation.calls, u64(5));
	testing.expect_value(t, p.snapshot.input.calls, u64(5));
	testing.expect_value(t, p.snapshot.input.total_ns, i64(8*time.Millisecond));
	testing.expect_value(t, p.snapshot.input.worst_ns, i64(3*time.Millisecond));
	testing.expect_value(t, p.snapshot.input.worst_tick, u64(1));
	testing.expect_value(t, p.snapshot.physics.worst_ns, i64(5*time.Millisecond));
	testing.expect_value(t, p.snapshot.physics.worst_tick, u64(5));
	testing.expect_value(t, p.snapshot.simulation.worst_ns, i64(12*time.Millisecond));
	testing.expect_value(t, p.snapshot.simulation.worst_tick, u64(4));
	testing.expect_value(t, p.snapshot.cut.worst_tick, u64(3));
	testing.expect_value(t, p.snapshot.reconcile.calls, u64(4));
	testing.expect_value(t, p.snapshot.reconcile.total_ns, i64(10*time.Millisecond));
	testing.expect_value(t, p.snapshot.reconcile.worst_ns, i64(4*time.Millisecond));
	testing.expect_value(t, p.snapshot.reconcile.worst_tick, u64(5));
	testing.expect_value(t, p.snapshot.impact_available, scene.Availability.Available);
	testing.expect_value(t, p.snapshot.impact_tick, u64(3));
	testing.expect_value(t, p.snapshot.impact_physics_ns, i64(3*time.Millisecond));
	testing.expect_value(t, p.snapshot.impact_simulation_ns, i64(10*time.Millisecond));
	testing.expect_value(t, p.snapshot.frame.last_ns, i64(50*time.Millisecond));
	impact: Performance_Frame = p.snapshot.impact_frame;
	testing.expect_value(t, impact.number, u64(5));
	testing.expect_value(t, impact.start_tick, u64(1));
	testing.expect_value(t, impact.tick, u64(5));
	testing.expect_value(t, impact.cuts, 2);
	testing.expect_value(t, impact.wall, 50*time.Millisecond);
	testing.expect_value(t, impact.input, Performance_Frame_Stage{calls=1, total=3*time.Millisecond});
	testing.expect_value(t, impact.physics, Performance_Frame_Stage{calls=4, total=14*time.Millisecond});
	testing.expect_value(t, impact.cut, Performance_Frame_Stage{calls=2, total=7*time.Millisecond});
	testing.expect_value(t, impact.step, Performance_Frame_Stage{calls=4, total=33*time.Millisecond});
	testing.expect_value(t, impact.reconcile, Performance_Frame_Stage{calls=4, total=10*time.Millisecond});
	testing.expect_value(t, impact.render, Performance_Frame_Stage{calls=1, total=3*time.Millisecond});
	testing.expect_value(t, impact.present, Performance_Frame_Stage{calls=1, total=4*time.Millisecond});
	testing.expect_value(t, p.impact_frame, impact);
	{
		context.allocator = mem.panic_allocator();
		performance_begin_sample(&p, 5, .Running, .Active);
	}
	testing.expect_value(t, p.physics.frame_calls, u64(0));
	testing.expect_value(t, p.input.frame_calls, u64(0));
	testing.expect_value(t, p.input.frame_total, time.Duration(0));
	testing.expect_value(t, p.physics.frame_total, time.Duration(0));
	testing.expect_value(t, p.cut.frame_calls, u64(0));
	testing.expect_value(t, p.cut.frame_total, time.Duration(0));
	{
		context.allocator = mem.panic_allocator();
		timing.tick, timing.physics_ns, timing.cut_ns = 6, 1_000_000, 0;
		performance_record_step(&p, timing, 6, 2*time.Millisecond);
		performance_add_stage(&p.reconcile, time.Millisecond, 6, p.collecting);
		performance_add_stage(&p.render, time.Millisecond, 6, p.collecting);
		performance_add_stage(&p.present, time.Millisecond, 6, p.collecting);
		performance_record_frame(&p, 20*time.Millisecond, 6, 2, .Completed, .Paused);
	}
	testing.expect_value(t, p.snapshot.impact_frame, impact);
	testing.expect_value(t, p.impact_frame, impact);
	testing.expect_value(t, p.snapshot.impact_tick, u64(3));
	testing.expect_value(t, p.snapshot.frame.last_ns, i64(20*time.Millisecond));
	testing.expect_value(t, p.snapshot.frame.worst_ns, i64(100*time.Millisecond));
	held: Performance_Metric = p.snapshot.input;
	{
		context.allocator = mem.panic_allocator();
		performance_begin_sample(&p, 6, .Paused, .Completed);
		performance_end_stage(&p, &p.input, {});
		performance_publish(&p);
	}
	testing.expect_value(t, p.snapshot.input, held);
	{
		context.allocator = mem.panic_allocator();
		performance_reset_values(&p, timing);
	}
	testing.expect_value(t, p.snapshot.input, Performance_Metric{});
}

@(test)
performance_pause_reset_and_replay_preserve_availability :: proc(t: ^testing.T)
{
	p: Performance;
	timing: scenarios.Step_Timing = {availability=.Available, workers=1, iterations=1, substeps=4};
	{
		context.allocator = mem.panic_allocator();
		performance_reset_values(&p, timing);
		performance_begin_sample(&p, 0, .Running, .Initial);
		timing.tick, timing.physics_ns = 1, 1_000_000;
		timing.destruction_sample, timing.destruction_ns = .Available, 4_000_000;
		performance_record_step(&p, timing, 1, 2*time.Millisecond);
		performance_record_frame(&p, 20*time.Millisecond, 1, 0, .Active, .Paused);
	}
	held: Performance_Snapshot = p.snapshot;
	{
		context.allocator = mem.panic_allocator();
		performance_begin_sample(&p, 1, .Paused, .Active);
		performance_record_frame(&p, time.Second, 1, 0, .Active, .Paused);
	}
	testing.expect_value(t, p.snapshot, held);
	testing.expect_value(t, p.frames, u64(1));
	// stdout reporting is an output latch. resuming still collects the impact
	p.reported = .Available;
	{
		context.allocator = mem.panic_allocator();
		performance_begin_sample(&p, 1, .Running, .Active);
		timing.tick, timing.impact_tick = 2, 2;
		timing.destruction_sample = .Unavailable;
		performance_record_step(&p, timing, 2, 3*time.Millisecond);
		performance_record_frame(&p, 20*time.Millisecond, 2, 0, .Completed, .Paused);
	}
	testing.expect_value(t, p.snapshot.simulation.calls, u64(2));
	testing.expect_value(t, p.destruction.calls, u64(1));
	testing.expect_value(t, p.destruction.last, 4*time.Millisecond);
	testing.expect_value(t, p.snapshot.impact_available, scene.Availability.Available);
	testing.expect_value(t, p.snapshot.impact_frame.number, u64(2));
	testing.expect_value(t, p.snapshot.impact_frame.wall, 20*time.Millisecond);
	held = p.snapshot;
	{
		context.allocator = mem.panic_allocator();
		performance_begin_sample(&p, 2, .Paused, .Completed);
		performance_record_frame(&p, time.Second, 2, 0, .Completed, .Paused);
		performance_publish(&p);
	}
	testing.expect_value(t, p.snapshot, held);
	{
		context.allocator = mem.panic_allocator();
		performance_begin_sample(&p, 2, .Running, .Completed);
		performance_record_frame(&p, time.Second, 2, 0, .Completed, .Running);
	}
	testing.expect_value(t, p.snapshot, held);
	// a committed cut can advance the Session while its native World step is skipped
	timing.tick, timing.physics_ns, timing.cut_count, timing.cut_ns = 3, -1, 1, 4_000_000;
	timing.destruction_sample, timing.destruction_ns = .Available, 0;
	performance_record_step(&p, timing, 3, 5*time.Millisecond);
	performance_publish(&p);
	testing.expect_value(t, p.snapshot.simulation.calls, u64(3));
	testing.expect_value(t, p.snapshot.cut.calls, u64(1));
	testing.expect_value(t, p.snapshot.physics, held.physics);
	testing.expect_value(t, p.destruction.calls, u64(2));
	testing.expect_value(t, p.destruction.last, time.Duration(0));
	testing.expect_value(t, performance_stage_average(p.destruction), f64(2));
	testing.expect_value(t, p.destruction.worst, 4*time.Millisecond);
	// reset/new content clears the complete frame as well as individual samples
	{
		context.allocator = mem.panic_allocator();
		performance_reset_values(&p, scenarios.Step_Timing{availability=.Available, workers=1, iterations=1, substeps=4});
	}
	testing.expect_value(t, p.snapshot.physics.calls, u64(0));
	testing.expect_value(t, p.destruction.calls, u64(0));
	testing.expect_value(t, p.snapshot.simulation.calls, u64(0));
	testing.expect_value(t, p.snapshot.reconcile.calls, u64(0));
	testing.expect_value(t, p.snapshot.frame.calls, u64(0));
	testing.expect_value(t, p.snapshot.impact_available, scene.Availability.Unavailable);
	testing.expect_value(t, p.snapshot.impact_frame, Performance_Frame{});
	testing.expect_value(t, p.impact_frame, Performance_Frame{});
	testing.expect_value(t, p.reported, scene.Availability.Unavailable);
	testing.expect_value(t, p.snapshot.substeps, i32(4));
	{
		context.allocator = mem.panic_allocator();
		performance_reset_values(&p);
		performance_begin_sample(&p, 20, .Running, .Active);
		performance_record_frame(&p, 16*time.Millisecond, 21, 0, .Active, .Paused);
	}
	testing.expect_value(t, p.snapshot.availability, scene.Availability.Unavailable);
	testing.expect_value(t, p.snapshot.frame.calls, u64(1));
	testing.expect_value(t, p.snapshot.physics.calls, u64(0));
	testing.expect_value(t, p.snapshot.simulation.calls, u64(0));
	testing.expect_value(t, p.snapshot.impact_available, scene.Availability.Unavailable);
	testing.expect_value(t, p.snapshot.impact_frame, Performance_Frame{});
	// a manual paused step has no collected display frame. its historical hit
	// must not be attached to the next running frame, which starts after it
	{
		context.allocator = mem.panic_allocator();
		timing = {availability=.Available, workers=1, iterations=1, substeps=4, tick=10};
		performance_reset_values(&p, timing);
		performance_begin_sample(&p, 10, .Paused, .Active);
		timing.tick, timing.impact_tick, timing.physics_ns = 11, 11, 2_000_000;
		timing.cut_count, timing.cut_ns = 1, 3_000_000;
		performance_record_step(&p, timing, 11, 6*time.Millisecond);
		performance_record_frame(&p, time.Second, 11, 1, .Active, .Paused);
		performance_publish(&p);
	}
	testing.expect_value(t, p.snapshot.impact_available, scene.Availability.Unavailable);
	testing.expect_value(t, p.snapshot.frame.calls, u64(0));
	{
		context.allocator = mem.panic_allocator();
		performance_begin_sample(&p, 11, .Running, .Active);
		timing.tick, timing.cut_ns = 12, 0;
		performance_record_step(&p, timing, 12, 4*time.Millisecond);
		performance_record_frame(&p, 20*time.Millisecond, 12, 1, .Active, .Paused);
	}
	testing.expect_value(t, p.snapshot.frame.calls, u64(1));
	testing.expect_value(t, p.snapshot.impact_available, scene.Availability.Unavailable);
	testing.expect_value(t, p.snapshot.impact_frame, Performance_Frame{});
}

@(test)
performance_recent_fps_tracks_completed_windows_and_holds_paused :: proc(t: ^testing.T)
{
	p: Performance;
	performance_reset_values(&p);
	testing.expect_value(t, p.snapshot.recent_fps, f64(0));
	{
		context.allocator = mem.panic_allocator();
		for frame in 0 ..< 16
		{
			performance_begin_sample(&p, u64(frame), .Running, .Active);
			performance_record_frame(&p, 16_666_667, u64(frame+1), 0, .Active, .Running);
		}
	}
	testing.expect_value(t, p.snapshot.frame.calls, u64(16));
	testing.expect(t, p.snapshot.recent_fps > 59.999 && p.snapshot.recent_fps < 60.001);
	{
		context.allocator = mem.panic_allocator();
		for frame in 16 ..< 24
		{
			performance_begin_sample(&p, u64(frame), .Running, .Active);
			performance_record_frame(&p, 33_333_333, u64(frame+1), 0, .Active, .Running);
		}
	}
	testing.expect_value(t, p.snapshot.frame.calls, u64(24));
	testing.expect(t, p.snapshot.recent_fps > 29.999 && p.snapshot.recent_fps < 30.001);
	testing.expect_value(t, p.snapshot.frame.total_ns, i64(533_333_336));
	testing.expect_value(t, p.snapshot.frame.worst_ns, i64(33_333_333));
	testing.expect_value(t, p.snapshot.impact_available, scene.Availability.Unavailable);
	testing.expect_value(t, p.snapshot.impact_frame, Performance_Frame{});
	testing.expect_value(t, p.snapshot.reconcile.calls, u64(0));
	held: Performance_Snapshot = p.snapshot;
	{
		context.allocator = mem.panic_allocator();
		performance_begin_sample(&p, 24, .Paused, .Active);
		performance_record_frame(&p, time.Second, 24, 0, .Active, .Paused);
		performance_publish(&p);
	}
	testing.expect_value(t, p.snapshot, held);
	{
		context.allocator = mem.panic_allocator();
		performance_reset_values(&p);
	}
	testing.expect_value(t, p.snapshot.recent_fps, f64(0));
	testing.expect_value(t, p.snapshot.frame.calls, u64(0));
	testing.expect_value(t, p.snapshot.impact_frame, Performance_Frame{});
	testing.expect_value(t, p.snapshot.reconcile.calls, u64(0));
}
