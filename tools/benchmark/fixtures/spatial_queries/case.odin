package spatial_queries

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"

import physics "entasis:physics"
import sim "entasis:internal/simulation"

CASE_ID :: "spatial_query_trace";
STATIC_GRID_X :: 25;
STATIC_GRID_Y :: 16;
STATIC_GRID_Z :: 25;
STATIC_BODY_COUNT :: STATIC_GRID_X * STATIC_GRID_Y * STATIC_GRID_Z;
RAY_QUERY_COUNT :: 50_000;
SPHERE_CAST_QUERY_COUNT :: 25_000;
OVERLAP_QUERY_COUNT :: 25_000;
QUERY_COUNT_PER_BATCH :: RAY_QUERY_COUNT + SPHERE_CAST_QUERY_COUNT + OVERLAP_QUERY_COUNT;
WARMUP_BATCH_COUNT :: 10;
MEASURED_BATCH_COUNT :: 100;
STATIC_HALF_EXTENT :: f32(0.5);
STATIC_SPACING :: f32(2.0);
STATIC_BASE_CENTER_X :: f32(0.0);
STATIC_BASE_CENTER_Y :: f32(0.0);
STATIC_BASE_CENTER_Z :: f32(0.0);
SPHERE_CAST_RADIUS :: f32(0.5);
OVERLAP_HALF_EXTENT :: f32(0.25);
QUERY_DISTANCE :: f32(64.0);
MISS_OFFSET :: f32(4.0);
POOL_MINIMUM_BLOCK_SIZE :: 65_536;
WORKER_POOL_BLOCK_SIZE :: 65_536;
SHAPES_PER_TYPE :: 4;
EXPECTED_RAY_HITS :: RAY_QUERY_COUNT / 2;
EXPECTED_SPHERE_CAST_HITS :: SPHERE_CAST_QUERY_COUNT / 2;
EXPECTED_OVERLAP_HITS :: OVERLAP_QUERY_COUNT / 2;
MAXIMUM_WORKER_COUNT :: physics.MAXIMUM_WORKER_COUNT;

#assert(STATIC_BODY_COUNT == 10_000);
#assert(QUERY_COUNT_PER_BATCH == 100_000);
#assert(RAY_QUERY_COUNT % 2 == 0);
#assert(SPHERE_CAST_QUERY_COUNT % 2 == 0);
#assert(OVERLAP_QUERY_COUNT % 2 == 0);

Case_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Allocation_Failed,
	Creation_Failed,
	Fixture_Failed,
	Query_Failed,
	Validation_Failed,
	Release_Failed,
}

Owner_State :: enum u8
{
	Empty,
	Ready,
	Released,
}

Ray_Pattern :: enum u8
{
	Axial,
	Oblique,
}

ray_pattern_name :: proc "contextless" (pattern: Ray_Pattern) -> string
{
	switch pattern
	{
	case .Axial: return "axial";
	case .Oblique: return "oblique";
	}
	unreachable();
}

Query_Family :: enum u8
{
	Ray,
	Sphere_Cast,
	Overlap,
}

Execution_Mode :: enum u8
{
	Timed,
	Validate,
}

Ray_Input :: struct
{
	ray: sim.Tree_Ray,
}

Sphere_Cast_Input :: struct
{
	pose:     sim.Rigid_Pose,
	velocity: sim.Body_Velocity,
}

Overlap_Input :: struct
{
	bounds: math.Bounding_Box,
}

Lane_Result :: struct #align(128)
{
	hit_count: u64,
	checksum:  u64,
	status:    sim.Physics_Status,
}

#assert(align_of(Lane_Result) == 128);
#assert(size_of(Lane_Result) == 128);

Family_Result :: struct
{
	hit_count: u64,
	checksum:  u64,
	status:    sim.Physics_Status,
}

Batch_Result :: struct
{
	ray_hits:            u64,
	sphere_cast_hits:    u64,
	overlap_hits:        u64,
	ray_checksum:        u64,
	sphere_cast_checksum: u64,
	overlap_checksum:    u64,
	ray_nanoseconds:     u64,
	sphere_nanoseconds:  u64,
	overlap_nanoseconds: u64,
	status:              Case_Status,
	physics_status:      sim.Physics_Status,
}

Benchmark_Owner :: struct
{
	world:              physics.World,
	state:              Owner_State,
	worker_count:       int,
	simulation:         ^sim.Simulation,
	owner_pool:         ^memory.Buffer_Pool,
	dispatcher:         ^threading.Thread_Dispatcher_Boundary,
	sphere_shape:       sim.Typed_Index,
	ray_inputs:         []Ray_Input,
	sphere_cast_inputs: []Sphere_Cast_Input,
	overlap_inputs:     []Overlap_Input,
	lanes:              [MAXIMUM_WORKER_COUNT]Lane_Result,
}
