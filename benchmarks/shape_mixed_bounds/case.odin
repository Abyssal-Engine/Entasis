package shape_mixed_bounds

import physics "entasis:physics"

BODY_COUNT :: 9 * 1024;
SHAPE_TYPE_COUNT :: 9;
WARMUP_STEP_COUNT :: 30;
MEASURED_STEP_COUNT :: 3000;
TIMESTEP_DURATION :: f32(1.0 / 60.0);
MAXIMUM_WORKER_COUNT :: physics.MAXIMUM_WORKER_COUNT;
WORKER_POOL_BLOCK_SIZE :: 65536;
POOL_MINIMUM_BLOCK_SIZE :: 65536;
BOUND_TOLERANCE :: f32(2e-4);
PINNED_FALLBACK_BATCH_INDEX :: 64;

SPHERE_SLOT :: 0;
CAPSULE_SLOT :: 1;
BOX_SLOT :: 2;
TRIANGLE_SLOT :: 3;
CYLINDER_SLOT :: 4;
CONVEX_HULL_SLOT :: 5;
COMPOUND_SLOT :: 6;
BIG_COMPOUND_SLOT :: 7;
MESH_SLOT :: 8;

#assert(SHAPE_TYPE_COUNT == 9);
#assert(MESH_SLOT + 1 == SHAPE_TYPE_COUNT);

Case_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Allocation_Failed,
	Creation_Failed,
	Fixture_Failed,
	Step_Failed,
	Validation_Failed,
	Release_Failed,
}

Benchmark_Step_Phase :: enum u8
{
	None,
	Warmup,
	Measured,
}

Bounds_Layout :: enum u8
{
	Round_Robin,
	Clustered,
}

Benchmark_Run_Result :: struct
{
	status:         Case_Status,
	physics_status: physics.Status,
	step_phase:     Benchmark_Step_Phase,
	failed_step:    int,
	layout:         Bounds_Layout,
}

Owner_State :: enum u8
{
	Empty,
	Ready,
	Released,
}

Benchmark_Simulation_Owner :: struct
{
	world:  physics.World,
	shapes: [SHAPE_TYPE_COUNT]physics.Shape_Handle,
	state:  Owner_State,
	layout: Bounds_Layout,
	body_count: int,
}

Bounds_Counters :: struct
{
	body_count:              int,
	shape_type_mask:         u32,
	invalid_bounds_count:    int,
	mismatched_bounds_count: int,
}

benchmark_owner_predict :: #force_inline proc(
	owner: ^Benchmark_Simulation_Owner,
	step_count: int,
	phase: Benchmark_Step_Phase,
) -> Benchmark_Run_Result
{
	if owner == nil || owner.state != .Ready || step_count <= 0 || phase == .None
	{
		return {status=.Invalid_Argument, physics_status=.Invalid_Argument, step_phase=phase};
	}
	for step_index in 0 ..< step_count
	{
		step_status := physics.world_stage_predict_bounds(&owner.world, TIMESTEP_DURATION);
		if step_status != .Ok
		{
			return {
				status=.Step_Failed,
				physics_status=step_status,
				step_phase=phase,
				failed_step=step_index + 1,
			};
		}
	}
	return {status=.Ok, physics_status=.Ok, step_phase=phase};
}
