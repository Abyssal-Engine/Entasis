package destruction_prefractured

import "base:runtime"
import "core:mem"
import "core:sync"
import "core:time"
import physics "entasis:physics"

Phase :: enum u8
{
	Setup,
	Contact_Input,
	Damage_Graph,
	Prepare_Commit,
	Physics,
	Shutdown,
}

Phase_Metrics :: struct
{
	nanoseconds: i64,
	calls, requests, requested_bytes: u64,
}

Allocation_Observer :: struct
{
	backing: mem.Allocator,
	requests, requested_bytes: u64,
}

Phase_Start :: struct
{
	tick: time.Tick,
	requests, requested_bytes: u64,
}

case_allocator :: proc (
	data: rawptr, mode: mem.Allocator_Mode, size, alignment: int,
	old_memory: rawptr, old_size: int,
	location: runtime.Source_Code_Location = #caller_location,
) -> ([]byte, mem.Allocator_Error)
{
	observer: ^Allocation_Observer = (^Allocation_Observer)(data);
	if mode == .Alloc || mode == .Alloc_Non_Zeroed || mode == .Resize || mode == .Resize_Non_Zeroed
	{
		_ = sync.atomic_add(&observer.requests, u64(1));
		_ = sync.atomic_add(&observer.requested_bytes, u64(max(size, 0)));
	}
	return observer.backing.procedure(observer.backing.data, mode, size, alignment, old_memory, old_size, location);
}

case_phase_begin :: proc (c: ^Case) -> Phase_Start
{
	return {time.tick_now(), sync.atomic_load(&c.observer.requests), sync.atomic_load(&c.observer.requested_bytes)};
}

case_phase_end :: proc (c: ^Case, phase: Phase, start: Phase_Start)
{
	metric: ^Phase_Metrics = &c.metrics[phase];
	metric.nanoseconds += i64(time.tick_since(start.tick));
	metric.calls += 1;
	metric.requests += sync.atomic_load(&c.observer.requests) - start.requests;
	metric.requested_bytes += sync.atomic_load(&c.observer.requested_bytes) - start.requested_bytes;
}

case_failure :: proc (c: ^Case, operation: string, code: int) -> physics.Status
{
	c.error_operation = operation;
	c.error_code = code;
	return .Invalid_Argument;
}
