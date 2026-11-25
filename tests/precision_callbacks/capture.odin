package precision_callbacks_tests

import math "entasis:math"
import wide "entasis:internal/wide"

import physics "entasis:physics"
import sim "entasis:internal/simulation"
import "core:simd"

Capture_Mode :: enum u8
{
	Observe,
	Position_Acceleration,
}

Capture :: struct
{
	simulation: ^sim.Simulation,
	origin: physics.Global_Position,
	mode: Capture_Mode,
	initialize_status, prepare_status: physics.Status,
	initializations, preparations, disposals: int,
	counts: [256]int,
	positions: [256][8]physics.Global_Position,
	last: [256]physics.Global_Position,
	worker_calls: [64]int,
	invalid_lanes: [64]int,
}

capture_initialize :: proc "contextless" (user_context: rawptr, simulation_value: ^sim.Simulation) -> physics.Status
{
	value: ^Capture = (^Capture)(user_context);
	value.simulation = simulation_value;
	value.initializations += 1;
	return value.initialize_status;
}

capture_prepare :: proc "contextless" (user_context: rawptr, dt: f32) -> physics.Status
{
	_ = dt;
	value: ^Capture = (^Capture)(user_context);
	value.preparations += 1;
	return value.prepare_status;
}

capture_dispose :: proc "contextless" (user_context: rawptr)
{
	value: ^Capture = (^Capture)(user_context);
	value.disposals += 1;
	value.simulation = nil;
}

capture_global :: proc "contextless" (
	user_context: rawptr, indices: wide.I32x8, positions: ^physics.Global_Position_Bundle,
	orientation: wide.Quaternion_Wide, inertia: sim.Body_Inertia_Wide,
	mask: wide.I32x8, worker: int, dt: wide.F32x8, velocity: ^sim.Body_Velocity_Wide,
)
{
	_, _ = orientation, inertia;
	value: ^Capture = (^Capture)(user_context);
	value.worker_calls[worker] += 1;
	active: ^sim.Body_Set = &value.simulation.bodies.sets.memory[sim.BODIES_ACTIVE_SET_INDEX];
	for lane in 0 ..< 8
	{
		if simd.extract(mask, lane) == 0
		{
			continue;
		}
		index: i32 = simd.extract(indices, lane);
		if index < 0 || int(index) >= active.count
		{
			value.invalid_lanes[worker] += 1;
			continue;
		}
		handle: i32 = active.index_to_handle.memory[index].value;
		count: int = value.counts[handle];
		if count < 8
		{
			value.positions[handle][count] = positions[lane];
		}
		value.counts[handle] += 1;
		value.last[handle] = positions[lane];
		if value.mode == .Position_Acceleration
		{
			linear: math.Vector3 = wide.vector3_wide_read_slot(velocity.linear, lane);
			linear.x += f32(positions[lane].x - value.origin.x) * simd.extract(dt, lane);
			wide.vector3_wide_write_slot(&velocity.linear, lane, linear);
		}
	}
}

capture_legacy :: proc "contextless" (
	user_context: rawptr, indices: wide.I32x8, positions: wide.Vector3_Wide,
	orientation: wide.Quaternion_Wide, inertia: sim.Body_Inertia_Wide,
	mask: wide.I32x8, worker: int, dt: wide.F32x8, velocity: ^sim.Body_Velocity_Wide,
)
{
	bundle: physics.Global_Position_Bundle;
	for lane in 0 ..< 8
	{
		bundle[lane] = sim.world_precision_position_from_float(wide.vector3_wide_read_slot(positions, lane));
	}
	capture_global(user_context, indices, &bundle, orientation, inertia, mask, worker, dt, velocity);
}

capture_callbacks :: proc "contextless" (value: ^Capture) -> physics.Pose_Callbacks
{
	return {
		initialize=capture_initialize, prepare_for_integration=capture_prepare,
		integrate_velocity_global=capture_global, dispose=capture_dispose,
		allow_substeps_for_unconstrained=.Enabled, user_context=value,
	};
}
