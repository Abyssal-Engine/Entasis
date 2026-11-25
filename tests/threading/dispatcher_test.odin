package simulation_threading_tests

import threading "entasis:threading"
import "base:runtime"
import "core:sync"
import "core:testing"
import "core:thread"
import "core:time"

Fast_Dispatch_Session_State :: struct
{
	phase_calls:             [7][24]i32,
	phase_payloads:          [7][24]i32,
	phase_statuses:          [7]threading.Threading_Status,
	recursive_owner_status:  threading.Threading_Status,
	recursive_worker_status: threading.Threading_Status,
	recursive_session_status: threading.Threading_Status,
	live_shutdown_status:    threading.Threading_Status,
	generation_limit_status: threading.Threading_Status,
	context_clear_failures:  i32,
	unexpected_calls:        i32,
}

Fast_Dispatch_Session_Phase :: struct
{
	state:       ^Fast_Dispatch_Session_State,
	phase_index: int,
	payload:     i32,
}

Fast_Dispatch_Race_State :: struct
{
	boundary:      ^threading.Thread_Dispatcher_Boundary,
	entered:       sync.Futex,
	release:       sync.Futex,
	status:        threading.Threading_Status,
	worker_calls:  i32,
}

fast_dispatch_wait_for_futex :: proc "contextless" (value: ^sync.Futex, expected: sync.Futex)
{
	for
	{
		observed := sync.atomic_load_explicit(value, .Acquire);
		if observed == expected
		{
			return;
		}
		sync.futex_wait(value, u32(observed));
	}
}

fast_dispatch_release_race :: proc "contextless" (state: ^Fast_Dispatch_Race_State)
{
	sync.atomic_store_explicit(&state.release, sync.Futex(1), .Release);
	sync.futex_broadcast(&state.release);
}

fast_dispatch_blocking_worker :: proc "contextless" (
	worker_index: int, dispatcher: ^threading.Thread_Dispatcher_Boundary,
)
{
	_ = worker_index;
	state := (^Fast_Dispatch_Race_State)(dispatcher.unmanaged_context);
	sync.atomic_add_explicit(&state.worker_calls, i32(1), .Relaxed);
	sync.atomic_store_explicit(&state.entered, sync.Futex(1), .Release);
	sync.futex_broadcast(&state.entered);
	fast_dispatch_wait_for_futex(&state.release, sync.Futex(1));
}

fast_dispatch_ordinary_contender :: proc(host_thread: ^thread.Thread)
{
	context = runtime.default_context();
	state := (^Fast_Dispatch_Race_State)(host_thread.data);
	state.status = state.boundary.dispatch(
		state.boundary, fast_dispatch_blocking_worker, 1, state,
	);
}

fast_dispatch_session_contender :: proc(host_thread: ^thread.Thread)
{
	context = runtime.default_context();
	state := (^Fast_Dispatch_Race_State)(host_thread.data);
	state.status = threading.thread_dispatcher_session_entry(
		state.boundary, fast_dispatch_blocking_worker,
		state.boundary.worker_count, state,
	);
}

fast_dispatch_session_unexpected_worker :: proc "contextless" (
	worker_index: int, dispatcher: ^threading.Thread_Dispatcher_Boundary,
)
{
	_ = worker_index;
	if dispatcher != nil && dispatcher.unmanaged_context != nil
	{
		state := (^Fast_Dispatch_Session_State)(dispatcher.unmanaged_context);
		sync.atomic_add_explicit(&state.unexpected_calls, i32(1), .Relaxed);
	}
}

fast_dispatch_session_phase_worker :: proc "contextless" (
	worker_index: int, dispatcher: ^threading.Thread_Dispatcher_Boundary,
)
{
	if dispatcher == nil || dispatcher.unmanaged_context == nil
	{
		return;
	}
	phase := (^Fast_Dispatch_Session_Phase)(dispatcher.unmanaged_context);
	if phase.phase_index < 0 || phase.phase_index >= len(phase.state.phase_calls) ||
		worker_index < 0 || worker_index >= len(phase.state.phase_calls[0])
	{
		return;
	}
	phase.state.phase_calls[phase.phase_index][worker_index] += 1;
	phase.state.phase_payloads[phase.phase_index][worker_index] = phase.payload;
	if phase.phase_index == 1 && worker_index == 0
	{
		phase.state.recursive_owner_status = dispatcher.dispatch(
			dispatcher, fast_dispatch_session_unexpected_worker, 1, phase.state,
		);
	}
	if phase.phase_index == 2 && worker_index == 1
	{
		phase.state.recursive_worker_status = dispatcher.dispatch(
			dispatcher, fast_dispatch_session_unexpected_worker, 1, phase.state,
		);
	}
}

fast_dispatch_session_outer_worker :: proc "contextless" (
	worker_index: int, dispatcher: ^threading.Thread_Dispatcher_Boundary,
)
{
	if worker_index != 0 || dispatcher == nil || dispatcher.unmanaged_context == nil
	{
		return;
	}
	state := (^Fast_Dispatch_Session_State)(dispatcher.unmanaged_context);
	dispatcher.unmanaged_context = nil;
	included := (^threading.Thread_Dispatcher)(dispatcher.dispatcher);
	context = runtime.default_context();
	state.recursive_session_status = threading.thread_dispatcher_session_entry(
		dispatcher, fast_dispatch_session_unexpected_worker,
		dispatcher.worker_count, state,
	);
	state.live_shutdown_status = threading.thread_dispatcher_shutdown(included);
	session := threading.thread_dispatcher_session_pointer(included);
	if session != nil
	{
		sync.futex_broadcast(&session.publication);
	}
	participant_counts: [7]int = {1, 24, 2, 10, 1, 24, 8};
	for phase_index in 0 ..< len(participant_counts)
	{
		phase: Fast_Dispatch_Session_Phase = {state, phase_index, i32(phase_index * 37 - 91)};
		state.phase_statuses[phase_index] = dispatcher.dispatch(
			dispatcher, fast_dispatch_session_phase_worker,
			participant_counts[phase_index], &phase,
		);
		if dispatcher.unmanaged_context != nil
		{
			state.context_clear_failures += 1;
		}
	}
	if session != nil
	{
		limit := threading.thread_dispatcher_session_publication(
			.Idle, threading.THREAD_DISPATCHER_SESSION_LAST_PHASE_GENERATION, 1,
		);
		sync.atomic_store_explicit(&session.publication, sync.Futex(limit), .Release);
		state.generation_limit_status = dispatcher.dispatch(
			dispatcher, fast_dispatch_session_unexpected_worker, 1, state,
		);
	}
}

fast_dispatch_session_ordinary_worker :: proc "contextless" (
	worker_index: int, dispatcher: ^threading.Thread_Dispatcher_Boundary,
)
{
	if dispatcher == nil || dispatcher.unmanaged_context == nil
	{
		return;
	}
	counts := (^[64]i32)(dispatcher.unmanaged_context);
	if worker_index >= 0 && worker_index < len(counts^)
	{
		counts[worker_index] += 1;
	}
}

Ordinary_Dispatch_Wake_State :: struct
{
	calls:            [24]i32,
	observed_payload: [24]i32,
	payload:          i32,
	caller_thread:    int,
	caller_failures:  i32,
}

ordinary_dispatch_wake_worker :: proc "contextless" (
	worker_index: int, boundary: ^threading.Thread_Dispatcher_Boundary,
)
{
	state: ^Ordinary_Dispatch_Wake_State = (^Ordinary_Dispatch_Wake_State)(boundary.unmanaged_context);
	sync.atomic_add_explicit(&state.calls[worker_index], i32(1), .Relaxed);
	sync.atomic_store_explicit(&state.observed_payload[worker_index], state.payload, .Relaxed);
	if worker_index == 0 && sync.current_thread_id() != state.caller_thread
	{
		state.caller_failures += 1;
	}
}

@(test)
ordinary_dispatch_preserves_wake_permits_context_and_shutdown :: proc(t: ^testing.T)
{
	participant_counts: [8]int = {24, 1, 10, 2, 24, 8, 16, 3};
	shutdown_idles: [2]time.Duration = {0, 2 * time.Millisecond};
	for shutdown_idle in shutdown_idles
	{
		dispatcher: threading.Thread_Dispatcher;
		if !testing.expect_value(t, threading.thread_dispatcher_initialize(&dispatcher, 24), threading.Threading_Status.Ok)
		{
			return;
		}
		boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&dispatcher);
		state: Ordinary_Dispatch_Wake_State = {caller_thread=sync.current_thread_id()};
		expected_calls, expected_payload: [24]i32;
		for iteration in 0 ..< 96
		{
			// consecutive calls and deliberate idle opportunities exercise wake reuse.
			// this does not identify an exact polling-to-park race or OS wait state
			if iteration % 16 == 15
			{
				time.sleep(2 * time.Millisecond);
			}
			participants: int = participant_counts[iteration % len(participant_counts)];
			state.payload = i32(iteration + 1);
			testing.expect_value(
				t, boundary.dispatch(boundary, ordinary_dispatch_wake_worker, participants, &state),
				threading.Threading_Status.Ok,
			);
			for index in 0 ..< participants
			{
				expected_calls[index] += 1;
				expected_payload[index] = state.payload;
			}
			for index in 0 ..< len(expected_calls)
			{
				testing.expect_value(t, sync.atomic_load_explicit(&state.calls[index], .Relaxed), expected_calls[index]);
				testing.expect_value(t, sync.atomic_load_explicit(&state.observed_payload[index], .Relaxed), expected_payload[index]);
			}
			testing.expect_value(t, state.caller_failures, i32(0));
			testing.expect_value(t, boundary.unmanaged_context, rawptr(nil));
		}
		if shutdown_idle > 0
		{
			time.sleep(shutdown_idle);
		}
		testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
		for index in 0 ..< len(expected_calls)
		{
			testing.expect_value(t, state.calls[index], expected_calls[index]);
		}
	}
}

@(test)
fast_dispatch_session_preserves_phase_order_varying_participants_errors_and_reentry :: proc(t: ^testing.T)
{
	allocation_worker_counts := [3]int{1, 2, 64};
	for worker_count in allocation_worker_counts
	{
		dispatcher: threading.Thread_Dispatcher;
		if !testing.expect_value(
			t, threading.thread_dispatcher_initialize(&dispatcher, worker_count),
			threading.Threading_Status.Ok,
		)
		{
			return;
		}
		expected_allocator_calls := u64(2);
		if worker_count == 1
		{
			expected_allocator_calls = 1;
		}
		testing.expect_value(t, dispatcher.general_allocator_call_count, expected_allocator_calls);
		session := threading.thread_dispatcher_session_pointer(&dispatcher);
		if worker_count < threading.THREAD_DISPATCHER_SESSION_MINIMUM_WORKERS
		{
			testing.expect_value(t, session, (^threading.Thread_Dispatcher_Session)(nil));
		}
		else
		{
			testing.expect(t, session != nil);
			if session != nil
			{
				testing.expect_value(t, uintptr(session) & 127, uintptr(0));
			}
		}
		ordinary_counts: [64]i32;
		boundary := threading.thread_dispatcher_boundary(&dispatcher);
		testing.expect_value(
			t, boundary.dispatch(
			boundary, fast_dispatch_session_ordinary_worker,
			worker_count, &ordinary_counts,
		),
			threading.Threading_Status.Ok,
		);
		for worker_index in 0 ..< worker_count
		{
			testing.expect_value(t, ordinary_counts[worker_index], i32(1));
		}
		testing.expect_value(
			t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok,
		);
	}

	dispatcher: threading.Thread_Dispatcher;
	if !testing.expect_value(
		t, threading.thread_dispatcher_initialize(&dispatcher, 24), threading.Threading_Status.Ok,
	)
	{
		return;
	}
	boundary := threading.thread_dispatcher_boundary(&dispatcher);
	general_allocations := dispatcher.general_allocator_call_count;
	state: Fast_Dispatch_Session_State;
	state.recursive_owner_status = .Ok;
	state.recursive_worker_status = .Ok;
	state.recursive_session_status = .Ok;
	state.live_shutdown_status = .Ok;
	state.generation_limit_status = .Ok;
	testing.expect_value(
		t, threading.thread_dispatcher_session_entry(
		boundary, fast_dispatch_session_unexpected_worker, 23, &state,
	),
		threading.Threading_Status.Invalid_Argument,
	);
	testing.expect_value(t, state.unexpected_calls, i32(0));
	copied_boundary := boundary^;
	testing.expect_value(
		t, threading.thread_dispatcher_session_entry(
		&copied_boundary, fast_dispatch_session_outer_worker, 24, &state,
	),
		threading.Threading_Status.Invalid_Argument,
	);
	testing.expect_value(t, state.phase_calls, [7][24]i32{});
	ordinary_race := Fast_Dispatch_Race_State{boundary=boundary, status=.Ok};
	ordinary_contender := thread.create(fast_dispatch_ordinary_contender);
	if !testing.expect(t, ordinary_contender != nil)
	{
		return;
	}
	ordinary_contender.data = &ordinary_race;
	thread.start(ordinary_contender);
	fast_dispatch_wait_for_futex(&ordinary_race.entered, sync.Futex(1));
	testing.expect_value(
		t, threading.thread_dispatcher_session_entry(
		boundary, fast_dispatch_session_unexpected_worker, 24, &state,
	),
		threading.Threading_Status.Already_Running,
	);
	testing.expect_value(t, state.unexpected_calls, i32(0));
	fast_dispatch_release_race(&ordinary_race);
	thread.join(ordinary_contender);
	thread.destroy(ordinary_contender);
	testing.expect_value(t, ordinary_race.status, threading.Threading_Status.Ok);
	testing.expect_value(t, ordinary_race.worker_calls, i32(1));

	session_race := Fast_Dispatch_Race_State{boundary=boundary, status=.Ok};
	session_contender := thread.create(fast_dispatch_session_contender);
	if !testing.expect(t, session_contender != nil)
	{
		return;
	}
	session_contender.data = &session_race;
	thread.start(session_contender);
	fast_dispatch_wait_for_futex(&session_race.entered, sync.Futex(1));
	losing_counts: [24]i32;
	testing.expect_value(
		t, boundary.dispatch(
		boundary, fast_dispatch_session_ordinary_worker, 1, &losing_counts,
	),
		threading.Threading_Status.Already_Running,
	);
	testing.expect_value(t, losing_counts, [24]i32{});
	fast_dispatch_release_race(&session_race);
	thread.join(session_contender);
	thread.destroy(session_contender);
	testing.expect_value(t, session_race.status, threading.Threading_Status.Ok);
	testing.expect_value(t, session_race.worker_calls, i32(1));

	for _ in 0 ..< 3
	{
		state = {};
		testing.expect_value(
			t, threading.thread_dispatcher_session_entry(
			boundary, fast_dispatch_session_outer_worker, 24, &state,
		),
			threading.Threading_Status.Ok,
		);
		participant_counts: [7]int = {1, 24, 2, 10, 1, 24, 8};
		for phase_index in 0 ..< len(participant_counts)
		{
			testing.expect_value(t, state.phase_statuses[phase_index], threading.Threading_Status.Ok);
			for worker_index in 0 ..< 24
			{
				expected := i32(0);
				if worker_index < participant_counts[phase_index]
				{
					expected = 1;
				}
				testing.expect_value(t, state.phase_calls[phase_index][worker_index], expected);
				expected_payload: i32;
				if expected != 0
				{
					expected_payload = i32(phase_index * 37 - 91);
				}
				testing.expect_value(t, state.phase_payloads[phase_index][worker_index], expected_payload);
			}
		}
		testing.expect_value(t, state.recursive_owner_status, threading.Threading_Status.Already_Running);
		testing.expect_value(t, state.recursive_worker_status, threading.Threading_Status.Already_Running);
		testing.expect_value(t, state.recursive_session_status, threading.Threading_Status.Already_Running);
		testing.expect_value(t, state.live_shutdown_status, threading.Threading_Status.Already_Running);
		testing.expect_value(t, state.generation_limit_status, threading.Threading_Status.Capacity_Missing);
		testing.expect_value(t, state.context_clear_failures, i32(0));
		testing.expect_value(t, state.unexpected_calls, i32(0));
		testing.expect_value(t, boundary.unmanaged_context, rawptr(nil));
		testing.expect_value(t, dispatcher.general_allocator_call_count, general_allocations);
	}
	empty_counts: [24]i32;
	for _ in 0 ..< 3
	{
		testing.expect_value(t, threading.thread_dispatcher_session_entry(
			boundary, fast_dispatch_session_ordinary_worker, 24, &empty_counts,
		), threading.Threading_Status.Ok);
	}
	testing.expect_value(t, empty_counts[0], i32(3));
	for worker_index in 1 ..< len(empty_counts)
	{
		testing.expect_value(t, empty_counts[worker_index], i32(0));
	}
	ordinary_counts: [24]i32;
	testing.expect_value(
		t, boundary.dispatch(boundary, fast_dispatch_session_ordinary_worker, 24, &ordinary_counts),
		threading.Threading_Status.Ok,
	);
	for worker_index in 0 ..< len(ordinary_counts)
	{
		testing.expect_value(t, ordinary_counts[worker_index], i32(1));
	}
	testing.expect_value(
		t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok,
	);
}
